use crate::multiphysics;
use crate::state::{
    AppState, Tab, compute_sheet_unfold_for_doc, export_ap242_for_doc, export_mesh_to_path,
    load_doc_from_path, resolve_existing_path, sheet_spec_for_doc, urdf_joints_for_doc,
};
use crate::theme::ThemePreset;
use crate::ui;
use parts_fab::{
    DrawingOptions, DrawingPaperSize, InfillPattern, MouseEarDisk, OrientationRecommendation,
    PrinterFlavor, PrinterTarget, ProjectionAngle, PurgeReport, SeamStyle, SheetMaterial,
    SliceOptions, SupportStyle, WarpCompensationReport,
};
use parts_geom::{BoreDrift, SceneMesh, StepFeatureReport, SurfaceKind};
use parts_lang::{ModelKind, PartDoc, SidecarView};
use parts_proof::{
    BoreCalibration, CalibrationProfile, CncDfmConfig, CncMachineMode, CncMaterial, ProofOptions,
    Severity, SpoolStrengthMeasurement, StrengthCouponSpec,
};
use parts_sim::{FeaConfig, FeaResult, FilamentKind, MfgFilter, PrintOrientation, SimInputs};
use parts_view::{
    CadCompositor, CaliperKind, CaliperMeasurement, HeadlessRenderOpts, RenderMode, SectionAxis,
    ViewPreset,
};
use rune::compose::{Compositor, Frame};
use rune::render::{Gpu, OFFSCREEN_FORMAT, Offscreen, Renderer};
use rune::{AppSpec, Env, Runtime, Tx};
use serde::Serialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

const VERSION: &str = env!("CARGO_PKG_VERSION");

pub(crate) const FEA_PROVENANCE_NOTE: &str =
    "estimated — linear orthotropic H8 PCG; verify load-bearing parts physically";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum OrientationArg {
    Single(PrintOrientation),
    Compare,
}

const HELP_TEXT: &str = "\
parts — calm Omarchy-native CAD review studio & verification CLI

USAGE:
  parts [file] [--theme omarchy|graphite|gruvbox|latte|rose-pine]
  parts check <file> [--strict] [--cal <cal.toml>] [--require-exact] [--json] [--param k=v ...]
  parts try <file> [--test all] [--load <N>] [--latch <deg>] [--creep-hours <H>]
                   [--material pla|petg|asa|pa12cf] [--orientation upright|flat-x|flat-y|compare]
                   [--infill <0..1>] [--walls <N>] [--fea] [--toolpath-exact] [--nonlinear]
                   [--warp] [--gradients] [--thermal] [--cfd] [--magnet] [--modal]
                   [--drop <m>] [--montecarlo <N>] [--param k=v ...] [--json] [-o <out.png>]
  parts optimize <file> [--vol-frac 0.45] [--overhang 45|--cnc-3axis|--free] [--param k=v ...] [--json]
  parts guide <file> [--format md|pdf] [--param k=v ...] [-o <path>]
  parts drawing <file> [--paper a3|a4] [--projection third|first] [--rev A] [--no-hidden]
                       [--param k=v ...] [-o <sheet.pdf>] [--json]
  parts measure <file> <face_a> <face_b> [--param k=v ...] [--views iso|quad|front|right|top]
                       [--theme <preset>] [-o <measure.png>] [--json]
  parts inspect <file> [face] [--features] [--json]
  parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [--json] [-o <diff.png>]
  parts notes <file> [--json]
  parts render <file> [options] -o <out.png>
  parts build <file> --format step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam [--param k=v ...] [-o <out>]
  parts cam <file> [--post grbl|linuxcnc|haas|fanuc] [--step 0.0..1.0] [--out <file.nc>]
                   [--setup-sheet <file.md>] [--param k=v ...] [--json]
  parts solve <file> [--objective mass|cost|sf|balanced] [--max-evals N] [--write] [--json]
  parts decompile <file.step> [-o <out.parts>] [--title <name>] [--material <mat>] [--json]
  parts board <file> [--min-creepage 2.5] [--json]
  parts harness <file> [--cut-list <file.csv>] [--param k=v ...] [--json]
  parts cnc <file> [--mode 3axis|3axis-flip|3plus2|5axis]
                   [--material al6061|al7075|ss304|steel1018|brass360|delrin]
                   [--tool-d <mm>] [--fit <face:diam:spec> ...] [--param k=v ...] [--json]
  parts fit <nominal_mm> <spec> [--hole <mm>] [--shaft <mm>] [--json]
  parts unfold <file> [--material al5052|al6061|steel|ss304|brass|copper]
                      [--thickness <mm>] [--k <factor>] [--format dxf|pdf|both]
                      [--param k=v ...] [-o <path>] [--json]
  parts urdf <file> [--param k=v ...] [-o <dir>] [--json]
  parts calibrate generate|record|show|strength [options]
  parts slice <file> [--infill gyroid|grid] [--density 0.20] [--walls 3] [--layer 0.20]
                     [--supports|--no-supports] [--support-style grid|tree]
                     [--seam-style aligned|scarf] [--scarf-len 8.0] [--seam-away <face>...]
                     [--reinforce-fea] [--auto-orient] [--pre-warp] [--mouse-ears]
                     [--multi-material <N>] [--printer bambu|klipper] [--cal <cal.toml>]
                     [--param k=v ...] [--json] [-o <out.gcode>]
  parts bom <file> [--format toml|csv|md] [--param k=v ...] [-o <path>]
  parts dispatch <file> (--bambu <host> --access-code <code> --serial <sn> | --klipper <url> [--api-key <key>])
                        [--start] [--dry-run] [--infill gyroid|grid] [--json]
  parts bundle <file> [--cal <cal.toml>] [--param k=v ...] [-o <out_dir>] [--json]
  parts packs [--dir <path>] [--json]
  parts snap [file] [options] -o <app.png>
  parts skill --install [--target repo|claude|codex|opencode|cursor|all] | --tokens | --print
  parts mcp
  parts --help | --version

BUILT-IN MODELS (usable as <file>):
  bearing-block          608-2RS Bearing Block
  cable-clip             PETG Desk Cable Clip
  electronics-enclosure  ESP32 Sensor Enclosure
  geared-latch           Geared Compliant Latch
  servo-bracket          Precision CNC Servo Bracket (6061-T6 + 5052-H32 + NURBS)
  actuator-pod           Forced-Air Robotic Actuator Pod (v2.0 Multi-Physics)
  rover-actuator         Rover Joint Actuator v3 (v3.0 CAM + KiCad PCB + Harness + TPMS)

CALIBRATE SUBCOMMANDS:
  parts calibrate generate [--printer <name>] [--material <mat>] [--nozzle <mm>]
                           [--format 3mf|step|stl|gcode] [-o <path>]
  parts calibrate record   --printer <name> --material <mat> [--nozzle 0.4] [--layer 0.20]
                           --vertical-undersize <mm> [--vertical-rep 0.04]
                           [--horizontal-undersize <mm>] [--horizontal-rep 0.06]
                           [--angled-undersize <mm>] [--angled-rep 0.05]
                           [--outer-offset 0.04] [--date YYYY-MM-DD] [-o <cal.toml>]
  parts calibrate show     [<cal.toml>] [--json]
  parts calibrate strength generate [--format step|3mf] [-o <path>]
  parts calibrate strength record   --printer <p> --material <m> --xy-n <F> --z-n <F>
                                    [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]

DIFF OPTIONS:
  --against <path|HEAD>              Baseline .parts/.part/.step/.3mf/.stl file or Git HEAD
  --param k=v                        Override bounded parameter on target (repeatable)
  --views quad|iso|front|right|top   Camera preset for diff PNG (default: iso)
  --theme <preset>                   omarchy | graphite | gruvbox | latte | rose-pine
  --width <px> --height <px>         Diff PNG dimensions (default: 1280x840)
  --json                             Machine-readable spatial diff JSON
  -o, --out <diff.png>               Render green/red/amber SpatialDiff PNG

RENDER OPTIONS:
  --views quad|iso|front|right|top   Camera preset or 2x2 quad view (default: iso)
  --dfm                              Overhang / DFM heatmap mode
  --changes                          3D spatial diff mode (added green / removed red / shifted amber)
  --fea                              3D orthotropic H8 FEA von Mises stress heatmap
  --toolpath-fea                     3D toolpath-exact seam-aware anisotropic H8 FEA heatmap
  --optimize | --topo                3D overhang-aware SIMP topology load-path density heatmap
  --thermal                          3D CHT temperature heatmap
  --flow | --cfd                     3D D3Q19 LBM airflow velocity heatmap
  --modal                            3D fundamental Lanczos vibration mode shape
  --cam-sim [0.0..1.0]               3D CNC dexel stock removal & colored toolpaths (default: 0.65)
  --measure <face_a> <face_b>        Overlay live 3D amber caliper dimension line between faces
  --latch <deg>                      Articulation angle in degrees (cable-clip / geared-latch)
  --section none|x|y|z               Cross-section plane axis
  --section-frac <0..1>              Section plane position (default: 0.52)
  --explode <0..1>                   Exploded assembly factor (default: 0.0)
  --param k=v                        Override bounded parameter (repeatable)
  --select <face.path>               Highlight a named face
  --theme <preset>                   omarchy | graphite | gruvbox | latte | rose-pine
  --width <px> --height <px>         Output dimensions (default: 1280x840)
  -o, --out <path>                   Output PNG path

SNAP OPTIONS (headless full-window Rune screenshot):
  --tab view|code|try|build          Active tab (default: view)
  --theme <preset>                   Theme preset (default: graphite)
  --dfm | --diff | --fea             Viewport overlay mode
  --optimize | --topo                3D SIMP topology optimization load-path density mode
  --toolpath-fea                     Toolpath-exact seam-aware FEA heatmap mode
  --thermal | --flow | --modal       v2.0 multi-physics colormap overlay mode
  --cam-sim [0.0..1.0]               3D CNC dexel stock removal & colored toolpath simulation
  --solve                            Run autonomous multi-objective parametric solver & Pareto panel
  --measure <face_a> <face_b>        Overlay 3D caliper dimension line & readout pill
  --latch <deg>                      Articulation angle in degrees (cable-clip / geared-latch)
  --support-style grid|tree          Support style in Build It tab
  --seam-style aligned|scarf         Seam style in Build It tab
  --reinforce-fea                    Enable FEA stress-zone reinforcement in Build It tab
  --guide-step <N>                   Highlight assembly guide step N in Build It tab
  --section none|x|y|z               Section cut axis
  --explode <0..1>                   Explode factor
  --param k=v                        Parameter override (repeatable)
  --select <face.path>               Select face before snap
  --code-diff                        Open the Code tab on its changes (unsaved, or against HEAD)
  --width <px> --height <px>         Window dimensions (default: 1280x800)
  -o, --out <path>                   Output PNG path
";

#[derive(Debug, Clone)]
pub struct SnapOpts {
    pub file: Option<String>,
    pub tab: Tab,
    pub theme: ThemePreset,
    pub mode: RenderMode,
    pub section: SectionAxis,
    pub section_frac: f32,
    pub explode: f32,
    pub latch_angle_deg: Option<f32>,
    pub support_style: Option<SupportStyle>,
    pub seam_style: Option<SeamStyle>,
    pub reinforce_fea: bool,
    pub guide_step: Option<usize>,
    pub params: BTreeMap<String, f32>,
    pub select_face: Option<String>,
    pub measure_faces: Option<(String, String)>,
    pub toolpath_fea: bool,
    pub cam_sim: Option<f32>,
    pub solve: bool,
    pub code_diff: bool,
    pub width: u32,
    pub height: u32,
    pub out_path: PathBuf,
}

impl Default for SnapOpts {
    fn default() -> Self {
        Self {
            file: None,
            tab: Tab::View,
            theme: ThemePreset::Graphite,
            mode: RenderMode::Shaded,
            section: SectionAxis::None,
            section_frac: 0.52,
            explode: 0.0,
            latch_angle_deg: None,
            support_style: None,
            seam_style: None,
            reinforce_fea: false,
            guide_step: None,
            params: BTreeMap::new(),
            select_face: None,
            measure_faces: None,
            toolpath_fea: false,
            cam_sim: None,
            solve: false,
            code_diff: false,
            width: 1280,
            height: 800,
            out_path: PathBuf::from("app.png"),
        }
    }
}

/// Executes the CLI and returns the desired process exit code:
/// `0` = pass/success, `1` = proof/check failure, `2` = usage/parse/runtime error.
pub fn run_from_args<I, S>(args: I) -> i32
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let raw: Vec<String> = args.into_iter().map(Into::into).collect();
    let tail = if raw.len() > 1 { &raw[1..] } else { &[] };

    if tail.is_empty() {
        return launch_desktop(None, ThemePreset::Omarchy);
    }

    match tail[0].as_str() {
        "-h" | "--help" | "help" => {
            print!("{HELP_TEXT}");
            0
        }
        "-V" | "--version" | "version" => {
            println!("parts {VERSION}");
            0
        }
        "check" => cmd_check(&tail[1..]),
        "try" => cmd_try(&tail[1..]),
        "optimize" => cmd_optimize(&tail[1..]),
        "guide" => cmd_guide(&tail[1..]),
        "drawing" => cmd_drawing(&tail[1..]),
        "measure" => cmd_measure(&tail[1..]),
        "inspect" => cmd_inspect(&tail[1..]),
        "diff" => cmd_diff(&tail[1..]),
        "notes" => cmd_notes(&tail[1..]),
        "render" => cmd_render(&tail[1..]),
        "build" => cmd_build(&tail[1..]),
        "cam" => cmd_cam(&tail[1..]),
        "solve" => cmd_solve(&tail[1..]),
        "decompile" => cmd_decompile(&tail[1..]),
        "board" => cmd_board(&tail[1..]),
        "harness" => cmd_harness(&tail[1..]),
        "cnc" => cmd_cnc(&tail[1..]),
        "fit" => cmd_fit(&tail[1..]),
        "unfold" => cmd_unfold(&tail[1..]),
        "urdf" => cmd_urdf(&tail[1..]),
        "calibrate" => cmd_calibrate(&tail[1..]),
        "slice" => cmd_slice(&tail[1..]),
        "bom" => cmd_bom(&tail[1..]),
        "dispatch" => cmd_dispatch(&tail[1..]),
        "bundle" => cmd_bundle(&tail[1..]),
        "packs" => cmd_packs(&tail[1..]),
        "snap" => cmd_snap(&tail[1..]),
        "skill" => crate::skill::run_skill_command(&tail[1..]),
        "mcp" => crate::mcp::serve_stdio(),
        _ => cmd_desktop(tail),
    }
}

fn cmd_desktop(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut theme = ThemePreset::Omarchy;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--theme" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --theme requires a value");
                    return 2;
                };
                let Some(preset) = ThemePreset::from_str_name(v) else {
                    eprintln!("error: unknown theme '{v}'");
                    return 2;
                };
                theme = preset;
                i += 2;
            }
            "-h" | "--help" => {
                print!("{HELP_TEXT}");
                return 0;
            }
            arg if arg.starts_with('-') => {
                eprintln!("error: unknown option '{arg}'");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected extra argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }
    launch_desktop(file.as_deref(), theme)
}

fn launch_desktop(target: Option<&str>, theme: ThemePreset) -> i32 {
    let state = match AppState::from_target(target, theme) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };
    let shared_vp = state.viewport.clone();
    let title = format!("parts — {}", state.doc.title);

    let spec = AppSpec {
        min_size: Some((960.0, 640.0)),
        poll: Some(poll_app),
        on_key: Some(ui::handle_key),
        ..AppSpec::without_init(title, (1280.0, 800.0), ui::view)
    };

    let app = spec
        .with_state(state)
        .args(std::iter::empty::<String>())
        .compositor(CadCompositor::new(shared_vp));

    if let Err(e) = app.try_run() {
        eprintln!("error: {e}");
        return 2;
    }
    0
}

fn poll_app(s: &mut AppState, now_secs: f64, tx: &mut Tx) -> bool {
    let mut changed = s.poll_watchers(now_secs);
    if s.joint_playing {
        let dt = if s.last_play_secs > 0.0 {
            (now_secs - s.last_play_secs).clamp(0.005, 0.25) as f32
        } else {
            0.033
        };
        s.last_play_secs = now_secs;
        s.step_joint_playback(dt);
        changed = true;
        tx.wake_after(Duration::from_millis(33));
    } else {
        s.last_play_secs = 0.0;
        tx.wake_after(Duration::from_millis(400));
    }
    changed
}

pub(crate) fn resolve_model_disk_path(file: &str) -> Option<PathBuf> {
    let direct = Path::new(file);
    if direct.is_file() {
        return Some(direct.to_path_buf());
    }
    let in_samples = Path::new("samples").join(file);
    if in_samples.is_file() {
        return Some(in_samples);
    }
    let lower = file.to_ascii_lowercase();
    let sample_name = match lower.as_str() {
        "bearing-block" | "bearing-block.parts" => Some("samples/bearing-block.parts"),
        "cable-clip" | "cable-clip.parts" => Some("samples/cable-clip.parts"),
        "electronics-enclosure" | "electronics-enclosure.parts" => {
            Some("samples/electronics-enclosure.parts")
        }
        "geared-latch" | "geared-latch.parts" => Some("samples/geared-latch.parts"),
        "servo-bracket" | "servo-bracket.parts" | "cnc-bracket" | "cnc-bracket.parts" => {
            Some("samples/servo-bracket.parts")
        }
        "actuator-pod" | "actuator-pod.parts" | "pod" => Some("samples/actuator-pod.parts"),
        "rover-actuator" | "rover-actuator.parts" | "rover" => {
            Some("samples/rover-actuator/rover-actuator.parts")
        }
        _ => None,
    };
    sample_name.and_then(|s| {
        let p = PathBuf::from(s);
        if p.is_file() {
            Some(p)
        } else {
            let repo_p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../..")
                .join(s);
            repo_p.is_file().then_some(repo_p)
        }
    })
}

pub(crate) fn load_model_for_cli(
    file: &str,
    overrides: &BTreeMap<String, f32>,
) -> Result<(PartDoc, SceneMesh, SidecarView), String> {
    load_model_for_cli_at(file, overrides, 0.0)
}

pub(crate) fn load_model_for_cli_at(
    file: &str,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> Result<(PartDoc, SceneMesh, SidecarView), String> {
    let lower = file.to_ascii_lowercase();
    let (mut doc, sidecar) = if Path::new(file).is_file() {
        let (d, s, _) = load_doc_from_path(Path::new(file))?;
        (d, s)
    } else if Path::new("samples").join(file).is_file() {
        let p = Path::new("samples").join(file);
        let (d, s, _) = load_doc_from_path(&p)?;
        (d, s)
    } else if lower == "bearing-block" || lower == "bearing-block.parts" {
        let p = Path::new("samples/bearing-block.parts");
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(parts_lang::sample_bearing_block_source(), None)?;
            (d, SidecarView::default())
        }
    } else if lower == "cable-clip" || lower == "cable-clip.parts" {
        let p = Path::new("samples/cable-clip.parts");
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(parts_lang::sample_cable_clip_source(), None)?;
            (d, SidecarView::default())
        }
    } else if lower == "electronics-enclosure" || lower == "electronics-enclosure.parts" {
        let p = Path::new("samples/electronics-enclosure.parts");
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(parts_lang::sample_electronics_enclosure_source(), None)?;
            (d, SidecarView::default())
        }
    } else if lower == "geared-latch" || lower == "geared-latch.parts" {
        let p = Path::new("samples/geared-latch.parts");
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(parts_lang::sample_geared_latch_source(), None)?;
            (d, SidecarView::default())
        }
    } else if lower == "servo-bracket"
        || lower == "servo-bracket.parts"
        || lower == "cnc-bracket"
        || lower == "cnc-bracket.parts"
    {
        let p = Path::new("samples/servo-bracket.parts");
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(parts_lang::sample_servo_bracket_source(), None)?;
            (d, SidecarView::default())
        }
    } else if lower == "actuator-pod" || lower == "actuator-pod.parts" || lower == "pod" {
        let p = Path::new("samples/actuator-pod.parts");
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(parts_lang::sample_actuator_pod_source(), None)?;
            (d, SidecarView::default())
        }
    } else if lower == "rover-actuator" || lower == "rover-actuator.parts" || lower == "rover" {
        let p = resolve_model_disk_path("rover-actuator")
            .unwrap_or_else(|| PathBuf::from("samples/rover-actuator/rover-actuator.parts"));
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(&p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(
                include_str!("../../../samples/rover-actuator/rover-actuator.parts"),
                None,
            )?;
            (d, SidecarView::default())
        }
    } else {
        let path = resolve_existing_path(file)?;
        let (d, s, _) = load_doc_from_path(&path)?;
        (d, s)
    };

    if (lower == "electronics-enclosure"
        || lower == "electronics-enclosure.parts"
        || lower.ends_with("/electronics-enclosure.parts"))
        && let ModelKind::External(ref p) = doc.model_kind
        && !p.is_file()
    {
        doc.model_kind = ModelKind::ElectronicsEnclosure;
    }
    if (lower == "geared-latch"
        || lower == "geared-latch.parts"
        || lower.ends_with("/geared-latch.parts"))
        && let ModelKind::External(ref p) = doc.model_kind
        && !p.is_file()
    {
        doc.model_kind = ModelKind::GearedLatch;
    }
    if (lower == "servo-bracket"
        || lower == "servo-bracket.parts"
        || lower.ends_with("/servo-bracket.parts"))
        && let ModelKind::External(ref p) = doc.model_kind
        && !p.is_file()
    {
        doc.model_kind = ModelKind::ServoBracket;
    }
    if (lower == "actuator-pod"
        || lower == "actuator-pod.parts"
        || lower.ends_with("/actuator-pod.parts"))
        && let ModelKind::External(ref p) = doc.model_kind
        && !p.is_file()
    {
        doc.model_kind = ModelKind::ActuatorPod;
    }

    let mesh = match &doc.model_kind {
        ModelKind::External(path) => parts_geom::load_external_cad(path)?,
        _ => parts_lang::build_scene_for_doc(&doc, overrides, latch_deg)?,
    };
    Ok((doc, mesh, sidecar))
}

pub(crate) fn load_git_head_mesh(path: &Path) -> Result<(String, SceneMesh), String> {
    let abs_path = std::fs::canonicalize(path)
        .map_err(|e| format!("failed to resolve {}: {e}", path.display()))?;
    let dir = abs_path
        .parent()
        .ok_or_else(|| format!("cannot determine directory for {}", abs_path.display()))?;

    let top_out = Command::new("git")
        .current_dir(dir)
        .args(["rev-parse", "--show-toplevel"])
        .output()
        .map_err(|e| format!("failed to invoke git: {e}"))?;
    if !top_out.status.success() {
        return Err(format!(
            "{} is not inside a Git repository",
            path.display()
        ));
    }
    let repo_root_raw = String::from_utf8_lossy(&top_out.stdout).trim().to_string();
    let repo_root = std::fs::canonicalize(&repo_root_raw)
        .unwrap_or_else(|_| PathBuf::from(&repo_root_raw));
    let rel = abs_path
        .strip_prefix(&repo_root)
        .map_err(|_| format!("{} is outside git root {}", abs_path.display(), repo_root.display()))?;
    let rel_posix = rel
        .components()
        .map(|c| c.as_os_str().to_string_lossy().to_string())
        .collect::<Vec<_>>()
        .join("/");
    let spec = format!("HEAD:{rel_posix}");

    let show_out = Command::new("git")
        .current_dir(&repo_root)
        .args(["show", &spec])
        .output()
        .map_err(|e| format!("failed to run git show {spec}: {e}"))?;
    if !show_out.status.success() {
        let stderr = String::from_utf8_lossy(&show_out.stderr).trim().to_string();
        return Err(format!("git show {spec} failed: {stderr}"));
    }

    let ext = abs_path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "stl" || ext == "3mf" || ext == "step" || ext == "stp" {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let tmp = std::env::temp_dir().join(format!(
            "parts_git_head_{}_{}.{}",
            std::process::id(),
            nanos,
            ext
        ));
        std::fs::write(&tmp, &show_out.stdout)
            .map_err(|e| format!("failed to write temp HEAD file: {e}"))?;
        let res = parts_geom::load_external_cad(&tmp);
        let _ = std::fs::remove_file(&tmp);
        let mesh = res?;
        return Ok((spec, mesh));
    }

    let src = String::from_utf8(show_out.stdout)
        .map_err(|e| format!("HEAD revision {spec} is not valid UTF-8: {e}"))?;
    let mut doc = if ext == "part" || parts_lang::is_partdown_source(&src, Some(&abs_path)) {
        parts_lang::parse_partdown2(&src, Some(&abs_path))?
    } else {
        parts_lang::parse_parts(&src, Some(&abs_path))?
    };
    if abs_path
        .file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|n| n.eq_ignore_ascii_case("electronics-enclosure.parts"))
        && let ModelKind::External(ref p) = doc.model_kind
        && !p.is_file()
    {
        doc.model_kind = ModelKind::ElectronicsEnclosure;
    }
    let mesh = match &doc.model_kind {
        ModelKind::External(p) => parts_geom::load_external_cad(p)?,
        _ => parts_lang::build_scene_for_doc(&doc, &BTreeMap::new(), 0.0)?,
    };
    Ok((spec, mesh))
}

fn parse_param_kv(raw: &str) -> Result<(String, f32), String> {
    let (k, v) = raw
        .split_once('=')
        .ok_or_else(|| format!("invalid --param '{raw}' (expected key=value)"))?;
    let val: f32 = v
        .trim()
        .parse()
        .map_err(|_| format!("invalid numeric value in --param '{raw}'"))?;
    Ok((k.trim().to_string(), val))
}

fn cmd_check(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut strict = false;
    let mut require_exact = false;
    let mut cal_path: Option<PathBuf> = None;
    let mut json = false;
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--cal=") {
            cal_path = Some(PathBuf::from(val));
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--param=") {
            match parse_param_kv(val) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                println!(
                    "usage: parts check <file> [--strict] [--cal <cal.toml>] [--require-exact] [--json] [--param k=v ...]"
                );
                return 0;
            }
            "--strict" => {
                strict = true;
                i += 1;
            }
            "--require-exact" => {
                require_exact = true;
                i += 1;
            }
            "--cal" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --cal requires a path to a calibration TOML file");
                    return 2;
                };
                cal_path = Some(PathBuf::from(v));
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        overrides.insert(k, v);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            arg if arg.starts_with('-') => {
                eprintln!("error: unknown option '{arg}' for check");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts check <file> [--strict] [--cal <cal.toml>] [--require-exact] [--json] [--param k=v ...]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let cal = match cal_path {
        Some(ref p) => match parts_proof::load_calibration(p) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        },
        None => parts_proof::default_calibration(),
    };
    let proof_opts = ProofOptions {
        require_exact_brep: require_exact,
        ..ProofOptions::default()
    };
    let report = parts_proof::evaluate_with_options(&doc, &mesh, &effective, &cal, &proof_opts);

    if json {
        match serde_json::to_string_pretty(&report) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "{}  [{}]",
            report.model_name, report.calibration.name
        );
        println!(
            "{:<11} {:<6} {:<26} {:<16} {:<18} {:<16} EVIDENCE",
            "CODE", "STATE", "CHECK", "FACE", "MEASURED", "LIMIT"
        );
        println!("{}", "-".repeat(104));
        for c in &report.checks {
            let st = match c.severity {
                Severity::Pass => "PASS",
                Severity::Warn => "WARN",
                Severity::Fail => "FAIL",
            };
            println!(
                "{:<11} {:<6} {:<26} {:<16} {:<18} {:<16} {}",
                c.code.as_str(),
                st,
                truncate_str(&c.title, 26),
                truncate_str(c.face.as_deref().unwrap_or("—"), 16),
                truncate_str(&c.measured, 18),
                truncate_str(&c.limit, 16),
                c.evidence.as_str()
            );
        }
        println!(
            "\nSummary: {} pass · {} warn · {} fail  (watertight: {}, mass: {:.1} g)",
            report.pass_count,
            report.warn_count,
            report.fail_count,
            report.watertight,
            mesh.total_mass_g
        );
    }

    let failed = report.fail_count > 0 || !report.passed || (strict && report.warn_count > 0);
    if failed { 1 } else { 0 }
}

#[derive(Serialize)]
struct InspectSummary<'a> {
    name: &'a str,
    title: &'a str,
    watertight: bool,
    total_mass_g: f32,
    bounds_mm: [f32; 3],
    part_count: usize,
    face_count: usize,
    faces: &'a [parts_geom::FaceMeta],
    #[serde(skip_serializing_if = "Option::is_none")]
    recognized_features: Option<StepFeatureReport>,
}

fn cmd_inspect(args: &[String]) -> i32 {
    let mut positional = Vec::new();
    let mut json = false;
    let mut features = false;
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--param=") {
            match parse_param_kv(v) {
                Ok((k, val)) => {
                    overrides.insert(k, val);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        match raw_arg {
            "-h" | "--help" => {
                println!("usage: parts inspect <file> [face] [--features] [--param k=v ...] [--json]");
                return 0;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--features" => {
                features = true;
                i += 1;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        overrides.insert(k, v);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for inspect");
                return 2;
            }
            p => {
                positional.push(p.to_string());
                i += 1;
            }
        }
    }

    let Some(file) = positional.first() else {
        eprintln!("usage: parts inspect <file> [face] [--features] [--json]");
        return 2;
    };
    let face_query = positional.get(1);

    let (doc, mesh, _) = match load_model_for_cli(file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let is_external_step = matches!(&doc.model_kind, ModelKind::External(p)
        if p.extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp")));
    let recognized_features = (features || is_external_step)
        .then(|| parts_geom::inspect_step_features(&mesh));

    if let Some(query) = face_query {
        let found = mesh
            .face_by_path(query)
            .or_else(|| mesh.faces.iter().find(|f| f.path.contains(query.as_str())));
        let Some(face) = found else {
            eprintln!("error: face '{query}' not found in {}", doc.title);
            return 1;
        };
        if json {
            match serde_json::to_string_pretty(face) {
                Ok(s) => println!("{s}"),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
        } else {
            println!("Face:      {}", face.path);
            println!("Face ID:   {}", face.face_id);
            println!("Part:      {}", face.part_name);
            println!("Surface:   {}", format_surface_kind(face.kind));
            println!("Area:      {:.2} mm²", face.area_mm2);
            println!("Overhang:  {:.1}°", face.overhang_deg);
            println!(
                "Centroid:  ({:.2}, {:.2}, {:.2}) mm",
                face.centroid.x, face.centroid.y, face.centroid.z
            );
            println!(
                "Normal:    ({:.3}, {:.3}, {:.3})",
                face.normal.x, face.normal.y, face.normal.z
            );
            if let Some(w) = face.min_wall_mm {
                println!("Min Wall:  {w:.2} mm");
            }
        }
        return 0;
    }

    let sz = mesh.bounds.size();
    if json {
        let summary = InspectSummary {
            name: &mesh.name,
            title: &doc.title,
            watertight: mesh.watertight,
            total_mass_g: mesh.total_mass_g,
            bounds_mm: [sz.x, sz.y, sz.z],
            part_count: mesh.parts.len(),
            face_count: mesh.faces.len(),
            faces: &mesh.faces,
            recognized_features,
        };
        match serde_json::to_string_pretty(&summary) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "{}  ({:.1} × {:.1} × {:.1} mm · {:.1} g · {} parts · {} faces)",
            doc.title,
            sz.x,
            sz.y,
            sz.z,
            mesh.total_mass_g,
            mesh.parts.len(),
            mesh.faces.len()
        );
        println!(
            "{:<24} {:<16} {:<18} {:>10} {:>9}",
            "FACE", "PART", "SURFACE", "AREA", "OVERHANG"
        );
        println!("{}", "-".repeat(82));
        for f in &mesh.faces {
            println!(
                "{:<24} {:<16} {:<18} {:>7.1} mm² {:>7.1}°",
                truncate_str(&f.path, 24),
                truncate_str(&f.part_name, 16),
                truncate_str(&format_surface_kind(f.kind), 18),
                f.area_mm2,
                f.overhang_deg
            );
        }
        if let Some(ref feat) = recognized_features {
            println!(
                "\nRecognized Features ({} total · {} bores · {} counterbores · {} bosses · {} datums · {} pockets):",
                feat.features.len(),
                feat.bores,
                feat.counterbores,
                feat.bosses,
                feat.datums,
                feat.pockets
            );
            for rf in &feat.features {
                let mut detail = Vec::new();
                if let Some(d) = rf.diameter_mm {
                    detail.push(format!("Ø{d:.2} mm"));
                }
                if let Some(cb) = rf.counterbore_diameter_mm {
                    detail.push(format!("CB Ø{cb:.2} mm"));
                }
                if let Some(depth) = rf.depth_mm {
                    detail.push(format!("depth {depth:.1} mm"));
                }
                if let Some(ref hint) = rf.metric_thread_hint {
                    detail.push(hint.clone());
                }
                println!(
                    "  {:<13} {:<26} {}",
                    format!("{:?}", rf.kind),
                    rf.path,
                    detail.join(" · ")
                );
            }
        }
    }
    0
}

#[derive(Serialize)]
struct DiffCliJson<'a> {
    file: &'a str,
    baseline: &'a str,
    volumetric_iou: f32,
    volumetric_iou_pct: f32,
    volume_delta_mm3: f32,
    bbox_delta_mm: [f32; 3],
    added_faces: &'a [String],
    removed_faces: &'a [String],
    shifted_faces: &'a [String],
    bore_drifts: &'a [BoreDrift],
    out: Option<String>,
}

fn cmd_diff(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut against: Option<String> = None;
    let mut overrides = BTreeMap::new();
    let mut theme = ThemePreset::Graphite;
    let mut width: u32 = 1280;
    let mut height: u32 = 840;
    let mut quad = false;
    let mut preset = ViewPreset::Iso;
    let mut json = false;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--against=") {
            against = Some(val.to_string());
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--param=") {
            match parse_param_kv(val) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--theme=") {
            let Some(p) = ThemePreset::from_str_name(val) else {
                eprintln!("error: unknown theme '{val}'");
                return 2;
            };
            theme = p;
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(val));
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                println!(
                    "usage: parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [--theme <preset>] [--width <px>] [--height <px>] [--json] [-o <diff.png>]"
                );
                return 0;
            }
            "--against" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --against requires a baseline path or HEAD");
                    return 2;
                };
                against = Some(v.clone());
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        overrides.insert(k, v);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--views" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --views requires quad|iso|front|right|top");
                    return 2;
                };
                match v.to_ascii_lowercase().as_str() {
                    "quad" => quad = true,
                    "iso" => {
                        quad = false;
                        preset = ViewPreset::Iso;
                    }
                    "front" => {
                        quad = false;
                        preset = ViewPreset::Front;
                    }
                    "right" => {
                        quad = false;
                        preset = ViewPreset::Right;
                    }
                    "top" => {
                        quad = false;
                        preset = ViewPreset::Top;
                    }
                    other => {
                        eprintln!("error: unknown --views '{other}'");
                        return 2;
                    }
                }
                i += 2;
            }
            "--theme" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --theme requires a value");
                    return 2;
                };
                let Some(p) = ThemePreset::from_str_name(v) else {
                    eprintln!("error: unknown theme '{v}'");
                    return 2;
                };
                theme = p;
                i += 2;
            }
            "--width" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    eprintln!("error: --width requires an integer");
                    return 2;
                };
                width = v.clamp(128, 4096);
                i += 2;
            }
            "--height" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    eprintln!("error: --height requires an integer");
                    return 2;
                };
                height = v.clamp(128, 4096);
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: -o requires an output path");
                    return 2;
                };
                out_path = Some(PathBuf::from(v));
                i += 2;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for diff");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else if against.is_none() {
                    // Allow convenient two-positional syntax: `parts diff v2.step v1.step`
                    against = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [--json] [-o <diff.png>]"
        );
        return 2;
    };

    let (_, current_mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let (baseline_label, baseline_mesh) = match against.as_deref() {
        Some(target) if target.eq_ignore_ascii_case("HEAD") => {
            let Some(disk_path) = resolve_model_disk_path(&file) else {
                eprintln!("error: --against HEAD requires a file on disk (could not find '{file}')");
                return 2;
            };
            match load_git_head_mesh(&disk_path) {
                Ok(pair) => pair,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
        }
        Some(other_path) => match load_model_for_cli(other_path, &BTreeMap::new()) {
            Ok((_, mesh, _)) => (other_path.to_string(), mesh),
            Err(e) => {
                eprintln!("error: failed to load baseline '{other_path}': {e}");
                return 2;
            }
        },
        None if !overrides.is_empty() => match load_model_for_cli(&file, &BTreeMap::new()) {
            Ok((_, mesh, _)) => (format!("{file} (defaults)"), mesh),
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        },
        None => {
            if let Some(disk_path) = resolve_model_disk_path(&file)
                && let Ok(pair) = load_git_head_mesh(&disk_path)
            {
                pair
            } else {
                match load_model_for_cli(&file, &BTreeMap::new()) {
                    Ok((_, mesh, _)) => (format!("{file} (defaults)"), mesh),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
        }
    };

    let report = parts_geom::compute_spatial_diff(&current_mesh, &baseline_mesh);

    let mut rendered_info: Option<(String, usize)> = None;
    if let Some(ref png_path) = out_path {
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width,
            height,
            quad,
            preset,
            mode: RenderMode::SpatialDiff,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            ..HeadlessRenderOpts::default()
        };
        let png = match parts_view::render_mesh_png(&report.diff_mesh, &opts) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("error: diff render failed: {e}");
                return 2;
            }
        };
        if let Err(e) = write_output_file(png_path, &png) {
            eprintln!("error: {e}");
            return 2;
        }
        rendered_info = Some((png_path.display().to_string(), png.len()));
    }

    if json {
        let payload = DiffCliJson {
            file: &file,
            baseline: &baseline_label,
            volumetric_iou: report.volumetric_iou,
            volumetric_iou_pct: report.volumetric_iou * 100.0,
            volume_delta_mm3: report.volume_delta_mm3,
            bbox_delta_mm: report.bbox_delta_mm,
            added_faces: &report.added_faces,
            removed_faces: &report.removed_faces,
            shifted_faces: &report.shifted_faces,
            bore_drifts: &report.bore_drifts,
            out: rendered_info.as_ref().map(|(p, _)| p.clone()),
        };
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize diff report: {e}");
                return 2;
            }
        }
    } else {
        println!("Spatial Diff: {file}  vs  {baseline_label}");
        println!("{}", "-".repeat(72));
        println!("Volumetric IoU:  {:.1}%", report.volumetric_iou * 100.0);
        println!("Volume Delta:    {:+.2} mm³", report.volume_delta_mm3);
        println!(
            "BBox Delta:      ΔX {:+.2} mm · ΔY {:+.2} mm · ΔZ {:+.2} mm",
            report.bbox_delta_mm[0], report.bbox_delta_mm[1], report.bbox_delta_mm[2]
        );
        if !report.bore_drifts.is_empty() {
            println!("\nBore Drifts ({}):", report.bore_drifts.len());
            for bd in &report.bore_drifts {
                let d_delta = bd.new_diameter_mm - bd.old_diameter_mm;
                println!(
                    "  {:<26} Ø{:.2} -> Ø{:.2} mm ({:+.2} mm) · center shift {:.2} mm",
                    bd.face_path,
                    bd.old_diameter_mm,
                    bd.new_diameter_mm,
                    d_delta,
                    bd.center_shift_mm
                );
            }
        }
        println!(
            "\nAdded ({}):   {}",
            report.added_faces.len(),
            format_face_list(&report.added_faces)
        );
        println!(
            "Removed ({}): {}",
            report.removed_faces.len(),
            format_face_list(&report.removed_faces)
        );
        println!(
            "Shifted ({}): {}",
            report.shifted_faces.len(),
            format_face_list(&report.shifted_faces)
        );
        if let Some((path_str, bytes)) = rendered_info {
            println!("\nRendered diff PNG: {path_str} ({width}×{height}, {bytes} bytes)");
        }
    }

    0
}

fn format_face_list(faces: &[String]) -> String {
    if faces.is_empty() {
        "none".into()
    } else {
        faces.join(", ")
    }
}

fn cmd_notes(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut json = false;

    for arg in args {
        match arg.as_str() {
            "--json" => json = true,
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for notes");
                return 2;
            }
            p => {
                if file.is_none() {
                    file = Some(p.to_string());
                } else {
                    eprintln!("error: unexpected argument '{p}'");
                    return 2;
                }
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts notes <file> [--json]");
        return 2;
    };

    let (doc, _, sidecar) = match load_model_for_cli(&file, &BTreeMap::new()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    if json {
        match serde_json::to_string_pretty(&sidecar.pins) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        }
    } else if sidecar.pins.is_empty() {
        println!("{}: no review pins in .view.toml", doc.title);
    } else {
        println!("{} — {} review pin(s):", doc.title, sidecar.pins.len());
        for pin in &sidecar.pins {
            let st = if pin.resolved { "resolved" } else { "open" };
            println!(
                "  #{} [{}] @{} ({}): {}",
                pin.id, st, pin.face, pin.author, pin.text
            );
        }
    }
    0
}

fn cmd_render(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut opts = HeadlessRenderOpts {
        width: 1280,
        height: 840,
        ..HeadlessRenderOpts::default()
    };
    let mut theme = ThemePreset::Graphite;
    let mut overrides = BTreeMap::new();
    let mut select_face: Option<String> = None;
    let mut measure_faces: Option<(String, String)> = None;
    let mut toolpath_fea = false;
    let mut cam_sim_step: Option<f32> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut latch_deg: f32 = 0.0;
    let mut fea_load_n: f32 = 35.0;
    let mut fea_orientation = PrintOrientation::UprightZ;
    let mut fea_creep_hours: f32 = 0.0;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "--views" => match take_val("--views", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "quad" => opts.quad = true,
                    "iso" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Iso;
                    }
                    "front" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Front;
                    }
                    "right" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Right;
                    }
                    "top" => {
                        opts.quad = false;
                        opts.preset = ViewPreset::Top;
                    }
                    other => {
                        eprintln!("error: unknown --views '{other}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--dfm" => {
                opts.mode = RenderMode::DfmOverhang;
                i += 1;
            }
            "--changes" | "--diff" => {
                opts.mode = RenderMode::SpatialDiff;
                i += 1;
            }
            "--fea" => {
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--toolpath-fea" => {
                toolpath_fea = true;
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--optimize" | "--topo" => {
                opts.mode = RenderMode::TopoDensity;
                i += 1;
            }
            "--measure" => {
                let (Some(fa), Some(fb)) = (args.get(i + 1), args.get(i + 2)) else {
                    eprintln!("error: --measure requires two face selectors (<face_a> <face_b>)");
                    return 2;
                };
                measure_faces = Some((fa.clone(), fb.clone()));
                i += 3;
            }
            "--thermal" => {
                opts.mode = RenderMode::Thermal;
                i += 1;
            }
            "--flow" | "--cfd" => {
                opts.mode = RenderMode::FlowVelocity;
                i += 1;
            }
            "--modal" => {
                opts.mode = RenderMode::ModalMode;
                i += 1;
            }
            "--cam-sim" => {
                let step = if let Some(v) = inline_val {
                    match v.parse::<f32>() {
                        Ok(s) if s.is_finite() => {
                            i += 1;
                            s.clamp(0.0, 1.0)
                        }
                        _ => {
                            eprintln!("error: invalid --cam-sim '{v}' (expected 0.0..1.0)");
                            return 2;
                        }
                    }
                } else if let Some(next) = args.get(i + 1)
                    && !next.starts_with('-')
                    && let Ok(s) = next.parse::<f32>()
                    && s.is_finite()
                {
                    i += 2;
                    s.clamp(0.0, 1.0)
                } else {
                    i += 1;
                    0.65
                };
                cam_sim_step = Some(step);
                opts.mode = RenderMode::CamStock;
            }
            "--latch" => match take_val("--latch", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(d) if d.is_finite() => latch_deg = d.clamp(0.0, 115.0),
                    _ => {
                        eprintln!("error: invalid --latch '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--load" => match take_val("--load", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(n) if n.is_finite() && n > 0.0 => fea_load_n = n,
                    _ => {
                        eprintln!("error: invalid --load '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--creep-hours" => match take_val("--creep-hours", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(h) if h.is_finite() && h >= 0.0 => fea_creep_hours = h,
                    _ => {
                        eprintln!("error: invalid --creep-hours '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--orientation" => match take_val("--orientation", &mut i)
                .and_then(|v| parse_print_orientation(&v))
            {
                Ok(OrientationArg::Single(o)) => fea_orientation = o,
                Ok(OrientationArg::Compare) => {
                    eprintln!("error: --orientation compare is supported on `parts try`, not `parts render`");
                    return 2;
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--section" => match take_val("--section", &mut i) {
                Ok(v) => {
                    let Some(axis) = parse_section_axis(&v) else {
                        eprintln!("error: unknown --section '{v}'");
                        return 2;
                    };
                    opts.section_axis = axis;
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--section-frac" => match take_val("--section-frac", &mut i) {
                Ok(v) => {
                    let Ok(f) = v.parse::<f32>() else {
                        eprintln!("error: invalid --section-frac '{v}'");
                        return 2;
                    };
                    opts.section_frac = f.clamp(0.05, 0.95);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--explode" => match take_val("--explode", &mut i) {
                Ok(v) => {
                    let Ok(f) = v.parse::<f32>() else {
                        eprintln!("error: invalid --explode '{v}'");
                        return 2;
                    };
                    opts.explode = f.clamp(0.0, 2.0);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--select" => match take_val("--select", &mut i) {
                Ok(v) => select_face = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--theme" => match take_val("--theme", &mut i) {
                Ok(v) => {
                    let Some(preset) = ThemePreset::from_str_name(&v) else {
                        eprintln!("error: unknown theme '{v}'");
                        return 2;
                    };
                    theme = preset;
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--width" => match take_val("--width", &mut i) {
                Ok(v) => {
                    let Ok(n) = v.parse::<u32>() else {
                        eprintln!("error: --width requires an integer");
                        return 2;
                    };
                    opts.width = n.clamp(128, 4096);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--height" => match take_val("--height", &mut i) {
                Ok(v) => {
                    let Ok(n) = v.parse::<u32>() else {
                        eprintln!("error: --height requires an integer");
                        return 2;
                    };
                    opts.height = n.clamp(128, 4096);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            arg if arg.starts_with('-') => {
                eprintln!("error: unknown option '{arg}' for render");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts render <file> [options] -o <out.png>");
        return 2;
    };
    let out_path = out_path.unwrap_or_else(|| PathBuf::from("render.png"));

    let (doc, mesh, _) = match load_model_for_cli_at(&file, &overrides, latch_deg) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    match opts.mode {
        RenderMode::FeaStress => {
            if toolpath_fea {
                let bundle = multiphysics::run_toolpath_exact_fea(&doc, &mesh, fea_load_n);
                opts.stress_values = Some(Arc::new(
                    bundle.result.per_vertex_stress.vertex_stress_01,
                ));
            } else {
                let fea_cfg = FeaConfig {
                    material: FilamentKind::from_material_str(&doc.material),
                    orientation: fea_orientation,
                    creep_hours: fea_creep_hours,
                    load_n: fea_load_n,
                    ..FeaConfig::default()
                };
                let fea = parts_sim::solve_h8_mesh_fea(&doc, &mesh, &fea_cfg);
                opts.stress_values = Some(Arc::new(fea.stress_field.vertex_stress_01));
            }
        }
        RenderMode::TopoDensity => {
            let rep = parts_sim::optimize_part_for_doc(
                &doc,
                &mesh,
                0.45,
                MfgFilter::PrintOverhang {
                    max_angle_deg: 45.0,
                },
            );
            let field = multiphysics::project_topo_density_to_field(&rep, &mesh);
            opts.stress_values = Some(Arc::new(field.vertex_stress_01));
        }
        RenderMode::Thermal => {
            let bundle = multiphysics::run_thermal_and_cfd(&doc, &mesh, &overrides);
            opts.stress_values = Some(Arc::new(bundle.cht.thermal_field.vertex_stress_01));
        }
        RenderMode::FlowVelocity => {
            let bundle = multiphysics::run_thermal_and_cfd(&doc, &mesh, &overrides);
            opts.stress_values = Some(Arc::new(bundle.cfd.velocity_field.vertex_stress_01));
        }
        RenderMode::ModalMode => {
            let modal = multiphysics::run_modal(&doc, &mesh);
            opts.stress_values = Some(Arc::new(modal.mode_field.vertex_stress_01));
        }
        RenderMode::CamStock => {
            let bundle = multiphysics::run_cam_suite(&doc, &mesh, None);
            let overlay = multiphysics::build_cam_preview_overlay(
                &bundle.program,
                cam_sim_step.unwrap_or(0.65),
            );
            opts.cam_preview = Some(Arc::new(overlay));
        }
        _ => {}
    }

    if let Some((ref fa, ref fb)) = measure_faces {
        match parts_view::measure_face_paths(&mesh, fa, fb) {
            Ok(m) => {
                opts.set_caliper(Some(m));
            }
            Err(e) => {
                eprintln!("error: #REF! --measure failed: {e}");
                return 1;
            }
        }
    }

    let pal = theme.resolve();
    let (bg, grid, edge, accent) = pal.to_viewport_colors();
    opts.bg_color = bg;
    opts.grid_color = grid;
    opts.edge_color = edge;
    opts.accent_color = accent;
    if let Some(ref face_path) = select_face {
        opts.selected_face = mesh.face_by_path(face_path).map(|f| f.face_id);
    }

    let png = match parts_view::render_mesh_png(&mesh, &opts) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("error: render failed: {e}");
            return 2;
        }
    };

    if let Err(e) = write_output_file(&out_path, &png) {
        eprintln!("error: {e}");
        return 2;
    }
    println!(
        "Rendered {} ({}×{}, {} bytes)",
        out_path.display(),
        opts.width,
        opts.height,
        png.len()
    );
    0
}

fn cmd_build(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--format=") {
            format = Some(v.to_ascii_lowercase());
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--param=") {
            match parse_param_kv(v) {
                Ok((k, val)) => {
                    overrides.insert(k, val);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }
        match raw_arg {
            "-h" | "--help" => {
                println!(
                    "usage: parts build <file> --format step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam [--param k=v ...] [-o <out>]"
                );
                return 0;
            }
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --format requires step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam");
                    return 2;
                };
                format = Some(v.to_ascii_lowercase());
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        overrides.insert(k, v);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: -o requires an output path");
                    return 2;
                };
                out_path = Some(PathBuf::from(v));
                i += 2;
            }
            arg if arg.starts_with('-') => {
                eprintln!("error: unknown option '{arg}' for build");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts build <file> --format step|ap242|3mf|stl|dxf|cut-pdf|urdf [--param k=v ...] [-o <out>]"
        );
        return 2;
    };
    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "step".into());

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    match fmt.as_str() {
        "ap242" | "step-ap242" => {
            let out_p =
                out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-ap242.step")));
            if let Err(e) = export_ap242_for_doc(&doc, &mesh, &overrides, &out_p) {
                eprintln!("error: AP242 export failed: {e}");
                return 2;
            }
            println!(
                "Built {} (AP242 · {:.1} g) -> {}",
                doc.title,
                mesh.total_mass_g,
                out_p.display()
            );
            0
        }
        "dxf" => {
            let out_p =
                out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-flat.dxf")));
            let rep = compute_sheet_unfold_for_doc(&doc, &mesh, &effective);
            if let Err(e) = parts_fab::write_flat_pattern_dxf(&rep, &out_p) {
                eprintln!("error: DXF export failed: {e}");
                return 2;
            }
            println!(
                "Built {} (DXF R12 · {:.1}×{:.1} mm flat) -> {}",
                doc.title,
                rep.flat_width_mm,
                rep.flat_length_mm,
                out_p.display()
            );
            0
        }
        "cut-pdf" | "cut_pdf" | "pdf" => {
            let out_p = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-cut-1to1.pdf")));
            let rep = compute_sheet_unfold_for_doc(&doc, &mesh, &effective);
            if let Err(e) = parts_fab::write_cut_template_pdf(&rep, &out_p) {
                eprintln!("error: 1:1 cut PDF export failed: {e}");
                return 2;
            }
            println!(
                "Built {} (1:1 CUT PDF · {:.1}×{:.1} mm flat) -> {}",
                doc.title,
                rep.flat_width_mm,
                rep.flat_length_mm,
                out_p.display()
            );
            0
        }
        "drawing" | "drawing-pdf" | "blueprint" => {
            let out_p = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-drawing.pdf")));
            let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
            let d_opts = DrawingOptions::default();
            match parts_fab::write_engineering_drawing_pdf(&out_p, &doc, &mesh, &fab, &d_opts) {
                Ok(rep) => {
                    let kb = (rep.pdf_bytes as f64 / 1024.0).max(0.1);
                    println!(
                        "Built {} (DRAWING PDF · {} · {} vis/{} hid · {kb:.1} KB) -> {}",
                        doc.title,
                        rep.scale_label,
                        rep.visible_edges,
                        rep.hidden_edges,
                        out_p.display()
                    );
                    0
                }
                Err(e) => {
                    eprintln!("error: drawing PDF export failed: {e}");
                    2
                }
            }
        }
        "cam" | "nc" | "cnc" => {
            let bundle = multiphysics::run_cam_suite(&doc, &mesh, None);
            let post_slug = multiphysics::cam_post_label(bundle.program.post);
            let out_nc = out_path
                .unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-{post_slug}.nc")));
            if let Some(parent) = out_nc.parent()
                && !parent.as_os_str().is_empty()
                && let Err(e) = std::fs::create_dir_all(parent)
            {
                eprintln!("error: failed to create {}: {e}", parent.display());
                return 2;
            }
            if let Err(e) = parts_fab::write_cnc_gcode(&out_nc, &bundle.program) {
                eprintln!("error: CAM G-code export failed: {e}");
                return 2;
            }
            let setup_path = out_nc.with_extension("setup.md");
            if let Err(e) = std::fs::write(&setup_path, bundle.program.setup_sheet_md.as_bytes()) {
                eprintln!("error: failed to write setup sheet: {e}");
                return 2;
            }
            println!(
                "Built {} (CAM {} · {} ops · {:.2} min · {:.2} cm³) -> {} (+ {})",
                doc.title,
                multiphysics::cam_post_display(bundle.program.post),
                bundle.program.operations.len(),
                bundle.program.total_time_min,
                bundle.program.total_removed_cm3,
                out_nc.display(),
                setup_path.display()
            );
            if bundle.passed { 0 } else { 1 }
        }
        "urdf" => {
            let out_dir =
                out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-urdf")));
            let joints = urdf_joints_for_doc(&doc, stem, &mesh);
            match parts_fab::write_urdf_bundle(&out_dir, stem, &mesh, &joints) {
                Ok(rep) => {
                    println!(
                        "Built {} (URDF · {} links · {} joints · {:.3} kg) -> {}",
                        doc.title,
                        rep.validation.link_count,
                        rep.validation.joint_count,
                        rep.validation.total_mass_kg,
                        rep.urdf_path.display()
                    );
                    0
                }
                Err(e) => {
                    eprintln!("error: URDF export failed: {e}");
                    2
                }
            }
        }
        _ => {
            let out_p =
                out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}.{fmt}")));
            if let Err(e) = export_mesh_to_path(&mesh, &fmt, &out_p) {
                eprintln!("error: export failed: {e}");
                return 2;
            }
            println!(
                "Built {} ({} · {:.1} g) -> {}",
                doc.title,
                fmt.to_ascii_uppercase(),
                mesh.total_mass_g,
                out_p.display()
            );
            0
        }
    }
}

fn cmd_snap(args: &[String]) -> i32 {
    let mut opts = SnapOpts::default();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--tab" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --tab requires view|code|try|build");
                    return 2;
                };
                let Some(tab) = Tab::from_str_name(v) else {
                    eprintln!("error: unknown --tab '{v}'");
                    return 2;
                };
                opts.tab = tab;
                i += 2;
            }
            "--theme" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --theme requires a value");
                    return 2;
                };
                let Some(preset) = ThemePreset::from_str_name(v) else {
                    eprintln!("error: unknown --theme '{v}'");
                    return 2;
                };
                opts.theme = preset;
                i += 2;
            }
            "--dfm" => {
                opts.mode = RenderMode::DfmOverhang;
                i += 1;
            }
            "--diff" | "--changes" => {
                opts.mode = RenderMode::SpatialDiff;
                i += 1;
            }
            "--fea" => {
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--toolpath-fea" => {
                opts.toolpath_fea = true;
                opts.mode = RenderMode::FeaStress;
                i += 1;
            }
            "--optimize" | "--topo" => {
                opts.mode = RenderMode::TopoDensity;
                i += 1;
            }
            "--measure" => {
                let (Some(fa), Some(fb)) = (args.get(i + 1), args.get(i + 2)) else {
                    eprintln!("error: --measure requires two face selectors (<face_a> <face_b>)");
                    return 2;
                };
                opts.measure_faces = Some((fa.clone(), fb.clone()));
                i += 3;
            }
            "--thermal" => {
                opts.mode = RenderMode::Thermal;
                i += 1;
            }
            "--flow" | "--cfd" => {
                opts.mode = RenderMode::FlowVelocity;
                i += 1;
            }
            "--modal" => {
                opts.mode = RenderMode::ModalMode;
                i += 1;
            }
            arg if arg == "--cam-sim" || arg.starts_with("--cam-sim=") => {
                let step = if let Some(v) = arg.strip_prefix("--cam-sim=") {
                    match v.parse::<f32>() {
                        Ok(s) if s.is_finite() => {
                            i += 1;
                            s.clamp(0.0, 1.0)
                        }
                        _ => {
                            eprintln!("error: invalid --cam-sim '{v}'");
                            return 2;
                        }
                    }
                } else if let Some(next) = args.get(i + 1)
                    && !next.starts_with('-')
                    && let Ok(s) = next.parse::<f32>()
                    && s.is_finite()
                {
                    i += 2;
                    s.clamp(0.0, 1.0)
                } else {
                    i += 1;
                    0.65
                };
                opts.cam_sim = Some(step);
                opts.mode = RenderMode::CamStock;
            }
            "--solve" => {
                opts.solve = true;
                i += 1;
            }
            "--latch" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<f32>().ok()) else {
                    eprintln!("error: --latch requires a numeric angle in degrees");
                    return 2;
                };
                opts.latch_angle_deg = Some(v.clamp(0.0, 95.0));
                i += 2;
            }
            "--support-style" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --support-style requires grid|tree");
                    return 2;
                };
                match parse_support_style(v) {
                    Ok(s) => opts.support_style = Some(s),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--seam-style" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --seam-style requires aligned|scarf");
                    return 2;
                };
                match parse_seam_style(v) {
                    Ok(s) => opts.seam_style = Some(s),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--reinforce-fea" => {
                opts.reinforce_fea = true;
                i += 1;
            }
            "--guide-step" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<usize>().ok()) else {
                    eprintln!("error: --guide-step requires a step number");
                    return 2;
                };
                opts.guide_step = Some(v);
                i += 2;
            }
            "--code-diff" => {
                opts.code_diff = true;
                opts.tab = Tab::Code;
                i += 1;
            }
            "--section" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --section requires none|x|y|z");
                    return 2;
                };
                let Some(axis) = parse_section_axis(v) else {
                    eprintln!("error: unknown --section '{v}'");
                    return 2;
                };
                opts.section = axis;
                i += 2;
            }
            "--section-frac" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<f32>().ok()) else {
                    eprintln!("error: --section-frac requires a number");
                    return 2;
                };
                opts.section_frac = v.clamp(0.05, 0.95);
                i += 2;
            }
            "--explode" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<f32>().ok()) else {
                    eprintln!("error: --explode requires a number");
                    return 2;
                };
                opts.explode = v.clamp(0.0, 2.0);
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        opts.params.insert(k, v);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "--select" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --select requires a face path");
                    return 2;
                };
                opts.select_face = Some(v.clone());
                i += 2;
            }
            "--width" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    eprintln!("error: --width requires an integer");
                    return 2;
                };
                opts.width = v.clamp(640, 3840);
                i += 2;
            }
            "--height" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    eprintln!("error: --height requires an integer");
                    return 2;
                };
                opts.height = v.clamp(480, 2400);
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: -o requires an output path");
                    return 2;
                };
                opts.out_path = PathBuf::from(v);
                i += 2;
            }
            arg if arg.starts_with('-') => {
                eprintln!("error: unknown option '{arg}' for snap");
                return 2;
            }
            pos => {
                if opts.file.is_none() {
                    opts.file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let png = match snap_to_png_bytes(&opts) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("error: snap failed: {e}");
            return 2;
        }
    };

    if let Err(e) = write_output_file(&opts.out_path, &png) {
        eprintln!("error: {e}");
        return 2;
    }
    println!(
        "Snapped {} ({}×{}, {} bytes)",
        opts.out_path.display(),
        opts.width,
        opts.height,
        png.len()
    );
    0
}

/// Renders a full headless Rune desktop window screenshot into PNG bytes.
pub fn snap_to_png_bytes(opts: &SnapOpts) -> Result<Vec<u8>, String> {
    let mut state = AppState::from_target(opts.file.as_deref(), opts.theme)?;
    for (k, v) in &opts.params {
        state.set_param_exact(k, *v);
    }
    if let Some(deg) = opts.latch_angle_deg {
        state.set_latch_angle(deg);
    }
    if let Some(style) = opts.support_style {
        state.slice_options.supports = true;
        state.set_support_style(style);
    }
    if let Some(style) = opts.seam_style {
        state.set_seam_style(style);
    }
    state.set_tab(opts.tab);
    if opts.reinforce_fea && !state.fea_reinforce_enabled {
        state.toggle_fea_reinforce();
    }
    if opts.toolpath_fea {
        state.run_toolpath_fea();
    } else if opts.cam_sim.is_some() || opts.mode == RenderMode::CamStock {
        state.enter_cam_stock_preview(opts.cam_sim);
    } else {
        state.set_render_mode(opts.mode);
        if opts.mode == RenderMode::FeaStress || opts.tab == Tab::TryIt {
            state.refresh_fea();
        }
    }
    if opts.tab == Tab::TryIt {
        state.refresh_try_it();
    }
    if opts.solve {
        state.run_autonomous_solve();
    }
    if opts.tab == Tab::BuildIt {
        state.refresh_slicer_preview();
        state.refresh_guide();
        if let Some(step_num) = opts.guide_step
            && let Some(guide) = state.assembly_guide.as_ref()
            && !guide.steps.is_empty()
        {
            let idx = step_num.saturating_sub(1).min(guide.steps.len() - 1);
            state.active_guide_step = Some(idx);
        }
    }
    if let Ok(mut vp) = state.viewport.lock() {
        vp.section_axis = opts.section;
        vp.section_frac = opts.section_frac;
        vp.explode = opts.explode;
        vp.dirty = true;
    }
    if let Some(face) = &opts.select_face {
        state.select_face_by_path(face);
    }
    if let Some((ref fa, ref fb)) = opts.measure_faces {
        state.measure_face_paths(fa, fb)?;
    }
    state.show_code_diff(opts.code_diff);

    snap_state_to_png_bytes(state, opts.width, opts.height)
}

/// Renders an already-constructed `AppState` into headless Rune desktop window PNG bytes.
pub fn snap_state_to_png_bytes(
    state: AppState,
    width: u32,
    height: u32,
) -> Result<Vec<u8>, String> {
    let is_dark = state.palette.is_dark;
    let shared_vp = state.viewport.clone();
    let mut compositor = CadCompositor::<AppState>::new(shared_vp);

    let gpu = Gpu::try_with_features(Gpu::instance(), None, compositor.features())
        .or_else(|_| Gpu::try_with_features(Gpu::instance(), None, rune_gpu::Features::empty()))
        .map_err(|e| format!("failed to create headless GPU: {e:?}"))?;

    let w = width.max(640);
    let h = height.max(480);
    let mut rt = Runtime::new(
        state,
        ui::view,
        (w as f32, h as f32),
        Env::new(is_dark, 1.0),
    );
    let mut renderer = Renderer::new(&gpu.device, OFFSCREEN_FORMAT);
    renderer.attach_text(&mut rt.text.atlas);
    let off = Offscreen::new(&gpu.device, w, h);

    // Frame 1: settles layout and captures exact viewport rect.
    run_offscreen_frame(&mut compositor, &mut rt, &gpu, &mut renderer, &off, 0.0, false);
    let settled_rect = rt
        .presented("cad_viewport")
        .map(|(r, _)| r)
        .or_else(|| {
            rt.state
                .viewport
                .lock()
                .ok()
                .map(|vp| vp.last_viewport_rect)
                .filter(|r| r[2] > 1.0 && r[3] > 1.0)
        });
    if let Some(rect) = settled_rect {
        rt.update(|s, tx| {
            s.set_viewport_rect(rect);
            tx.settle();
        });
    }

    // Frame 2: paints full Rune UI + 3D viewport at settled rect + projected pins.
    let rgba = run_offscreen_frame(
        &mut compositor,
        &mut rt,
        &gpu,
        &mut renderer,
        &off,
        0.016,
        true,
    )
    .ok_or_else(|| "missing offscreen readback".to_string())?;

    parts_view::encode_png(w, h, &rgba)
}

fn run_offscreen_frame(
    compositor: &mut CadCompositor<AppState>,
    rt: &mut Runtime<AppState>,
    gpu: &Gpu,
    ui_renderer: &mut Renderer,
    off: &Offscreen,
    dt: f64,
    readback: bool,
) -> Option<Vec<u8>> {
    rt.frame(dt);
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    let mut frame = Frame {
        device: &gpu.device,
        queue: &gpu.queue,
        encoder: &mut encoder,
        target: &off.view,
        format: OFFSCREEN_FORMAT,
        size: (off.width, off.height),
        dt,
        update_ms: 0.0,
        rt,
        ui: ui_renderer,
    };
    compositor.render(&mut frame);
    if readback {
        off.copy(&mut encoder);
    }
    ui_renderer.submit(&gpu.queue, encoder);
    if readback {
        Some(off.read(&gpu.device))
    } else {
        None
    }
}

fn parse_section_axis(v: &str) -> Option<SectionAxis> {
    match v.trim().to_ascii_lowercase().as_str() {
        "none" | "off" => Some(SectionAxis::None),
        "x" => Some(SectionAxis::X),
        "y" => Some(SectionAxis::Y),
        "z" => Some(SectionAxis::Z),
        _ => None,
    }
}

fn format_surface_kind(kind: SurfaceKind) -> String {
    match kind {
        SurfaceKind::Plane => "Plane".into(),
        SurfaceKind::Cylinder { radius, .. } => format!("Cylinder Ø{:.2}mm", radius * 2.0),
        SurfaceKind::Cone => "Cone".into(),
        SurfaceKind::Sphere { radius } => format!("Sphere Ø{:.2}mm", radius * 2.0),
        SurfaceKind::Torus {
            major_radius,
            minor_radius,
            ..
        } => format!("Torus R{:.2}/r{:.2}mm", major_radius, minor_radius),
        SurfaceKind::Freeform => "Freeform".into(),
    }
}

fn truncate_str(s: &str, max_chars: usize) -> String {
    let count = s.chars().count();
    if count <= max_chars {
        s.to_string()
    } else if max_chars <= 1 {
        "…".into()
    } else {
        let mut out: String = s.chars().take(max_chars - 1).collect();
        out.push('…');
        out
    }
}

fn write_output_file(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create {}: {e}", parent.display()))?;
    }
    std::fs::write(path, bytes).map_err(|e| format!("failed to write {}: {e}", path.display()))
}

// ============================================================================
// Phase 2 Fabrication & Calibration CLI Subcommands
// ============================================================================

fn parse_infill_pattern(raw: &str) -> Result<InfillPattern, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "gyroid" => Ok(InfillPattern::Gyroid),
        "grid" => Ok(InfillPattern::Grid),
        other => Err(format!(
            "unknown --infill '{other}' (expected gyroid|grid)"
        )),
    }
}

fn parse_printer_flavor(raw: &str) -> Result<PrinterFlavor, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "bambu" | "bambu-p1s" | "p1s" => Ok(PrinterFlavor::BambuP1S),
        "klipper" | "moonraker" | "voron" => Ok(PrinterFlavor::Klipper),
        other => Err(format!(
            "unknown --printer '{other}' (expected bambu|klipper)"
        )),
    }
}

fn infill_label(pattern: InfillPattern) -> &'static str {
    match pattern {
        InfillPattern::Gyroid => "gyroid",
        InfillPattern::Grid => "grid",
    }
}

fn flavor_label(flavor: PrinterFlavor) -> &'static str {
    match flavor {
        PrinterFlavor::BambuP1S => "bambu",
        PrinterFlavor::Klipper => "klipper",
    }
}

fn apply_cal_to_slice_options(opts: &mut SliceOptions, cal: &CalibrationProfile) {
    opts.nozzle_mm = cal.nozzle_mm.clamp(0.2, 1.2);
    opts.layer_height_mm = cal.layer_mm.clamp(0.05, 0.6);
    opts.vertical_bore_undersize_mm = cal
        .vertical_bore
        .map(|b| b.undersize_mm)
        .unwrap_or(cal.xy_hole_shrink_mm);
}

fn today_iso_date() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    // Howard Hinnant civil-from-days algorithm (UTC, zero external dependencies).
    let z = secs.div_euclid(86_400) + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };
    format!("{year:04}-{m:02}-{d:02}")
}

fn slugify_coupon_token(s: &str) -> String {
    let mut out = String::new();
    let mut prev_dash = false;
    for ch in s.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_dash = false;
        } else if !prev_dash && !out.is_empty() {
            out.push('-');
            prev_dash = true;
        }
    }
    out.trim_end_matches('-').to_string()
}

fn coupon_part_doc(printer: &str, material: &str, nozzle_mm: f32) -> PartDoc {
    PartDoc {
        source_path: None,
        title: format!("5-Minute Calibration Coupon ({printer})"),
        model_kind: ModelKind::Declarative,
        source: format!(
            "parts 1\nname = \"5-Minute Calibration Coupon\"\nprinter = \"{printer}\"\nmaterial = \"{material}\"\nnozzle = {nozzle_mm:.2} mm\nlayer = 0.20 mm\n"
        ),
        params: Vec::new(),
        bought: Vec::new(),
        must_rules: Vec::new(),
        printer_profile: printer.to_string(),
        material: material.to_string(),
        nozzle_mm,
        layer_mm: 0.20,
        face_source_lines: BTreeMap::new(),
        unit_errors: Vec::new(),
        ref_errors: Vec::new(),
        heat_sources: Vec::new(),
        fans: Vec::new(),
        magnets: Vec::new(),
        motors: Vec::new(),
        sheet_decls: Vec::new(),
        joints: Vec::new(),
        ..PartDoc::default()
    }
}

fn cmd_calibrate(args: &[String]) -> i32 {
    let Some(sub) = args.first().map(String::as_str) else {
        eprintln!("usage: parts calibrate generate|record|show|strength [options]");
        return 2;
    };
    match sub {
        "-h" | "--help" => {
            println!(
                "usage:\n  parts calibrate generate [--printer <name>] [--material <mat>] [--nozzle <mm>] [--format 3mf|step|stl|gcode] [-o <path>]\n  parts calibrate record --printer <name> --material <mat> [--nozzle 0.4] [--layer 0.20] --vertical-undersize <mm> [--vertical-rep 0.04] [--horizontal-undersize <mm>] [--horizontal-rep 0.06] [--angled-undersize <mm>] [--angled-rep 0.05] [--outer-offset 0.04] [--date YYYY-MM-DD] [-o <cal.toml>]\n  parts calibrate show [<cal.toml>] [--json]\n  parts calibrate strength generate [--format step|3mf] [-o <path>]\n  parts calibrate strength record --printer <p> --material <m> --xy-n <F> --z-n <F> [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]"
            );
            0
        }
        "generate" => cmd_calibrate_generate(&args[1..]),
        "record" => cmd_calibrate_record(&args[1..]),
        "show" => cmd_calibrate_show(&args[1..]),
        "strength" => cmd_calibrate_strength(&args[1..]),
        other => {
            eprintln!(
                "error: unknown calibrate subcommand '{other}' (expected generate|record|show|strength)"
            );
            2
        }
    }
}

fn cmd_calibrate_generate(args: &[String]) -> i32 {
    let mut printer = "Bambu Lab P1S".to_string();
    let mut material = "PETG".to_string();
    let mut nozzle_mm = 0.4_f32;
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(v) = arg.strip_prefix("--printer=") {
            printer = v.to_string();
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--material=") {
            material = v.to_string();
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--nozzle=") {
            match v.parse::<f32>() {
                Ok(n) if n.is_finite() && n > 0.1 => nozzle_mm = n,
                _ => {
                    eprintln!("error: invalid --nozzle '{v}'");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--format=") {
            format = Some(v.to_ascii_lowercase());
            i += 1;
            continue;
        }
        if let Some(v) = arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                println!(
                    "usage: parts calibrate generate [--printer <name>] [--material <mat>] [--nozzle <mm>] [--format 3mf|step|stl|gcode] [-o <path>]"
                );
                return 0;
            }
            "--printer" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --printer requires a value");
                    return 2;
                };
                printer = v.clone();
                i += 2;
            }
            "--material" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --material requires a value");
                    return 2;
                };
                material = v.clone();
                i += 2;
            }
            "--nozzle" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --nozzle requires a float in mm");
                    return 2;
                };
                match v.parse::<f32>() {
                    Ok(n) if n.is_finite() && n > 0.1 => nozzle_mm = n,
                    _ => {
                        eprintln!("error: invalid --nozzle '{v}'");
                        return 2;
                    }
                }
                i += 2;
            }
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --format requires 3mf|step|stl|gcode");
                    return 2;
                };
                format = Some(v.to_ascii_lowercase());
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: -o requires an output path");
                    return 2;
                };
                out_path = Some(PathBuf::from(v));
                i += 2;
            }
            other => {
                eprintln!("error: unknown option '{other}' for calibrate generate");
                return 2;
            }
        }
    }

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "3mf".into());

    let out_path = out_path.unwrap_or_else(|| {
        PathBuf::from("exports").join(format!("calibration-coupon.{fmt}"))
    });

    let mesh = parts_proof::build_calibration_coupon(&printer, nozzle_mm);

    if fmt == "gcode" {
        let doc = coupon_part_doc(&printer, &material, nozzle_mm);
        let mut opts = SliceOptions::for_doc(&doc);
        opts.nozzle_mm = nozzle_mm.clamp(0.2, 1.2);
        opts.supports = false; // Calibration coupon tests native 14 mm bridging support-free
        let build = parts_fab::slice_model(&doc, &mesh, &opts);
        if let Err(e) = write_output_file(&out_path, build.gcode.as_bytes()) {
            eprintln!("error: {e}");
            return 2;
        }
        println!(
            "Generated calibration coupon G-code ({printer} · {material} · {nozzle_mm:.2} mm) -> {}",
            out_path.display()
        );
        println!(
            "  {} layers · {} G2/G3 arcs · arc err {:.5} mm · {:.1} g · oracle: {}",
            build.total_layers,
            build.oracle.g2_g3_arcs,
            build.oracle.max_arc_error_mm,
            build.total_mass_g,
            if build.oracle.passed { "PASS" } else { "FAIL" }
        );
        return if build.oracle.passed { 0 } else { 1 };
    }

    if let Err(e) = export_mesh_to_path(&mesh, &fmt, &out_path) {
        eprintln!("error: failed to export calibration coupon: {e}");
        return 2;
    }
    println!(
        "Generated calibration coupon ({printer} · {material} · {nozzle_mm:.2} mm · {}) -> {}",
        fmt.to_ascii_uppercase(),
        out_path.display()
    );
    0
}

fn cmd_calibrate_record(args: &[String]) -> i32 {
    let mut printer: Option<String> = None;
    let mut material: Option<String> = None;
    let mut nozzle_mm = 0.4_f32;
    let mut layer_mm = 0.20_f32;
    let mut vertical_undersize: Option<f32> = None;
    let mut vertical_rep = 0.04_f32;
    let mut horizontal_undersize: Option<f32> = None;
    let mut horizontal_rep = 0.06_f32;
    let mut angled_undersize: Option<f32> = None;
    let mut angled_rep = 0.05_f32;
    let mut outer_offset = 0.04_f32;
    let mut date: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut json = false;

    let parse_f32_flag = |flag: &str, raw: &str| -> Result<f32, String> {
        let v = raw
            .parse::<f32>()
            .map_err(|_| format!("invalid float '{raw}' for {flag}"))?;
        if !v.is_finite() {
            return Err(format!("non-finite float '{raw}' for {flag}"));
        }
        Ok(v)
    };

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };

        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts calibrate record --printer <name> --material <mat> [--nozzle 0.4] [--layer 0.20] --vertical-undersize <mm> [--vertical-rep 0.04] [--horizontal-undersize <mm>] [--horizontal-rep 0.06] [--angled-undersize <mm>] [--angled-rep 0.05] [--outer-offset 0.04] [--date YYYY-MM-DD] [-o <cal.toml>]"
                );
                return 0;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--printer" => match take_val("--printer", &mut i) {
                Ok(v) => printer = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--material" => match take_val("--material", &mut i) {
                Ok(v) => material = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--nozzle" => match take_val("--nozzle", &mut i)
                .and_then(|v| parse_f32_flag("--nozzle", &v))
            {
                Ok(v) => nozzle_mm = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--layer" => match take_val("--layer", &mut i)
                .and_then(|v| parse_f32_flag("--layer", &v))
            {
                Ok(v) => layer_mm = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--vertical-undersize" => match take_val("--vertical-undersize", &mut i)
                .and_then(|v| parse_f32_flag("--vertical-undersize", &v))
            {
                Ok(v) => vertical_undersize = Some(v.abs()),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--vertical-rep" => match take_val("--vertical-rep", &mut i)
                .and_then(|v| parse_f32_flag("--vertical-rep", &v))
            {
                Ok(v) => vertical_rep = v.abs(),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--horizontal-undersize" => match take_val("--horizontal-undersize", &mut i)
                .and_then(|v| parse_f32_flag("--horizontal-undersize", &v))
            {
                Ok(v) => horizontal_undersize = Some(v.abs()),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--horizontal-rep" => match take_val("--horizontal-rep", &mut i)
                .and_then(|v| parse_f32_flag("--horizontal-rep", &v))
            {
                Ok(v) => horizontal_rep = v.abs(),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--angled-undersize" => match take_val("--angled-undersize", &mut i)
                .and_then(|v| parse_f32_flag("--angled-undersize", &v))
            {
                Ok(v) => angled_undersize = Some(v.abs()),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--angled-rep" => match take_val("--angled-rep", &mut i)
                .and_then(|v| parse_f32_flag("--angled-rep", &v))
            {
                Ok(v) => angled_rep = v.abs(),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--outer-offset" => match take_val("--outer-offset", &mut i)
                .and_then(|v| parse_f32_flag("--outer-offset", &v))
            {
                Ok(v) => outer_offset = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--date" => match take_val("--date", &mut i) {
                Ok(v) => date = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            other => {
                eprintln!("error: unknown option '{other}' for calibrate record");
                return 2;
            }
        }
    }

    let Some(printer) = printer else {
        eprintln!("error: --printer is required for `parts calibrate record`");
        return 2;
    };
    let Some(material) = material else {
        eprintln!("error: --material is required for `parts calibrate record`");
        return 2;
    };
    let Some(v_under) = vertical_undersize else {
        eprintln!("error: --vertical-undersize is required for `parts calibrate record`");
        return 2;
    };

    let calibrated_date = date.unwrap_or_else(today_iso_date);
    let nozzle_code = (nozzle_mm * 10.0).round() as u32;
    let date_compact: String = calibrated_date.chars().filter(char::is_ascii_digit).collect();
    let coupon_id = format!(
        "{}-{}-{:02}-{}",
        slugify_coupon_token(&printer),
        slugify_coupon_token(&material),
        nozzle_code,
        date_compact
    );

    // Strict non-inheritance: horizontal_bore & angled_bore remain `None` unless explicitly recorded!
    let cal = CalibrationProfile {
        name: format!("{printer} · {material} · {nozzle_mm:.2} mm"),
        printer,
        material,
        nozzle_mm,
        layer_mm,
        xy_hole_shrink_mm: v_under,
        xy_outer_growth_mm: outer_offset,
        z_layer_step_mm: layer_mm,
        min_wall_mm: (nozzle_mm * 4.0).max(1.2),
        max_overhang_deg: 48.0,
        calibrated_date,
        vertical_bore: Some(BoreCalibration::new(v_under, vertical_rep)),
        horizontal_bore: horizontal_undersize.map(|u| BoreCalibration::new(u, horizontal_rep)),
        angled_bore: angled_undersize.map(|u| BoreCalibration::new(u, angled_rep)),
        coupon_id,
    };

    let out_path = out_path.unwrap_or_else(|| PathBuf::from("calibration.toml"));
    if let Err(e) = parts_proof::save_calibration(&cal, &out_path) {
        eprintln!("error: {e}");
        return 2;
    }

    if json {
        match serde_json::to_string_pretty(&cal) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize calibration: {e}");
                return 2;
            }
        }
    } else {
        println!("Recorded calibration coupon -> {}", out_path.display());
        print_calibration_summary(&cal);
    }
    0
}

fn cmd_calibrate_show(args: &[String]) -> i32 {
    let mut path: Option<PathBuf> = None;
    let mut json = false;

    for arg in args {
        match arg.as_str() {
            "-h" | "--help" => {
                println!("usage: parts calibrate show [<cal.toml>] [--json]");
                return 0;
            }
            "--json" => json = true,
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for calibrate show");
                return 2;
            }
            pos => {
                if path.is_none() {
                    path = Some(PathBuf::from(pos));
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
            }
        }
    }

    let cal = match path {
        Some(ref p) => match parts_proof::load_calibration(p) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        },
        None => parts_proof::default_calibration(),
    };

    if json {
        match serde_json::to_string_pretty(&cal) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize calibration: {e}");
                return 2;
            }
        }
    } else {
        print_calibration_summary(&cal);
    }
    0
}

fn print_calibration_summary(cal: &CalibrationProfile) {
    let fmt_bore = |b: Option<BoreCalibration>| -> String {
        match b {
            Some(c) => format!("-{:.3} mm (±{:.3} mm)", c.undersize_mm, c.repeatability_mm),
            None => "not calibrated (strict: no cross-orientation inheritance)".into(),
        }
    };
    println!("Profile:         {}", cal.name);
    if !cal.coupon_id.is_empty() {
        println!("Coupon ID:       {}", cal.coupon_id);
    }
    println!(
        "Machine:         {} · {} · Ø{:.2} mm nozzle · {:.2} mm layer",
        cal.printer, cal.material, cal.nozzle_mm, cal.layer_mm
    );
    println!("Measured Date:   {}", cal.calibrated_date);
    println!("Vertical Bore:   {}", fmt_bore(cal.vertical_bore));
    println!("Horizontal Bore: {}", fmt_bore(cal.horizontal_bore));
    println!("Angled Bore:     {}", fmt_bore(cal.angled_bore));
    println!("Outer XY Offset: {:+.3} mm", cal.xy_outer_growth_mm);
    println!(
        "Print Limits:    min wall ≥ {:.2} mm · max overhang ≤ {:.0}°",
        cal.min_wall_mm, cal.max_overhang_deg
    );
}

#[derive(Serialize)]
struct SliceCliJson<'a> {
    file: &'a str,
    title: &'a str,
    out: Option<String>,
    infill_pattern: &'static str,
    infill_density: f32,
    wall_loops: usize,
    layer_height_mm: f32,
    supports: bool,
    support_style: &'static str,
    seam_style: &'static str,
    scarf_length_mm: f32,
    reinforce_fea: bool,
    stress_zone_count: usize,
    printer_flavor: &'static str,
    total_layers: usize,
    plate_count: usize,
    plates: &'a [parts_fab::PlateLayout],
    total_arcs: usize,
    g2_g3_arcs: usize,
    max_arc_error_mm: f32,
    peak_flow_mm3_s: f32,
    total_mass_g: f32,
    est_print_time_sec: f32,
    total_reinforced_moves: usize,
    scarf_seams: usize,
    tree_branch_count: usize,
    purge: &'a PurgeReport,
    auto_orient: Option<&'a OrientationRecommendation>,
    pre_warp_applied: bool,
    warp_max_corner_lift_mm: Option<f32>,
    prewarp_comp: Option<&'a WarpCompensationReport>,
    mouse_ear_count: usize,
    mouse_ears: &'a [MouseEarDisk],
    gcode_bytes: usize,
    passed: bool,
    oracle: &'a parts_fab::GcodeOracleReport,
}

fn cmd_slice(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut infill: Option<InfillPattern> = None;
    let mut density: Option<f32> = None;
    let mut walls: Option<usize> = None;
    let mut layer: Option<f32> = None;
    let mut supports: Option<bool> = None;
    let mut support_style: Option<SupportStyle> = None;
    let mut seam_style: Option<SeamStyle> = None;
    let mut scarf_len: Option<f32> = None;
    let mut reinforce_fea = false;
    let mut auto_orient = false;
    let mut pre_warp = false;
    let mut mouse_ears = false;
    let mut multi_material: Option<usize> = None;
    let mut seam_away: Vec<String> = Vec::new();
    let mut printer_flavor: Option<PrinterFlavor> = None;
    let mut cal_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut json = false;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts slice <file> [--infill gyroid|grid] [--density 0.20] [--walls 3] [--layer 0.20] [--supports|--no-supports] [--support-style grid|tree] [--seam-style aligned|scarf] [--scarf-len 8.0] [--seam-away <face>...] [--reinforce-fea] [--auto-orient] [--multi-material <N>] [--printer bambu|klipper] [--cal <cal.toml>] [--param k=v ...] [--json] [-o <out.gcode>]"
                );
                return 0;
            }
            "--infill" => match take_val("--infill", &mut i).and_then(|v| parse_infill_pattern(&v))
            {
                Ok(p) => infill = Some(p),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--density" => match take_val("--density", &mut i) {
                Ok(v) => {
                    let cleaned = v.trim().trim_end_matches('%');
                    match cleaned.parse::<f32>() {
                        Ok(d) if d.is_finite() && d >= 0.0 => {
                            let frac = if v.trim().ends_with('%') || d > 1.0 {
                                d / 100.0
                            } else {
                                d
                            };
                            density = Some(frac.clamp(0.0, 1.0));
                        }
                        _ => {
                            eprintln!("error: invalid --density '{v}'");
                            return 2;
                        }
                    }
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--walls" => match take_val("--walls", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(w) if w >= 1 => walls = Some(w),
                    _ => {
                        eprintln!("error: invalid --walls '{v}' (expected positive integer)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--layer" => match take_val("--layer", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(l) if l.is_finite() && l >= 0.05 => layer = Some(l.clamp(0.05, 0.6)),
                    _ => {
                        eprintln!("error: invalid --layer '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--supports" => {
                supports = Some(true);
                i += 1;
            }
            "--no-supports" => {
                supports = Some(false);
                i += 1;
            }
            "--support-style" => {
                match take_val("--support-style", &mut i).and_then(|v| parse_support_style(&v)) {
                    Ok(s) => support_style = Some(s),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--seam-style" => {
                match take_val("--seam-style", &mut i).and_then(|v| parse_seam_style(&v)) {
                    Ok(s) => seam_style = Some(s),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--scarf-len" => match take_val("--scarf-len", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(len) if len.is_finite() && len > 0.5 => {
                        scarf_len = Some(len.clamp(2.0, 25.0));
                    }
                    _ => {
                        eprintln!("error: invalid --scarf-len '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--reinforce-fea" => {
                reinforce_fea = true;
                i += 1;
            }
            "--auto-orient" => {
                auto_orient = true;
                i += 1;
            }
            "--pre-warp" => {
                pre_warp = true;
                i += 1;
            }
            "--mouse-ears" => {
                mouse_ears = true;
                i += 1;
            }
            "--multi-material" => match take_val("--multi-material", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(n) if (1..=8).contains(&n) => multi_material = Some(n),
                    _ => {
                        eprintln!("error: invalid --multi-material '{v}' (expected integer 1..8)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--seam-away" => match take_val("--seam-away", &mut i) {
                Ok(v) => seam_away.push(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--printer" => {
                match take_val("--printer", &mut i).and_then(|v| parse_printer_flavor(&v)) {
                    Ok(f) => printer_flavor = Some(f),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--cal" => match take_val("--cal", &mut i) {
                Ok(v) => cal_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for slice");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts slice <file> [--infill gyroid|grid] [--density 0.20] [--walls 3] [--layer 0.20] [--supports|--no-supports] [--support-style grid|tree] [--seam-style aligned|scarf] [--scarf-len 8.0] [--seam-away <face>...] [--reinforce-fea] [--auto-orient] [--multi-material <N>] [--printer bambu|klipper] [--cal <cal.toml>] [--param k=v ...] [--json] [-o <out.gcode>]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let mut opts = SliceOptions::for_doc(&doc);
    if let Some(ref cp) = cal_path {
        let cal = match parts_proof::load_calibration(cp) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        };
        apply_cal_to_slice_options(&mut opts, &cal);
    }
    if let Some(p) = infill {
        opts.infill_pattern = p;
    }
    if let Some(d) = density {
        opts.infill_density = d;
    }
    if let Some(w) = walls {
        opts.wall_loops = w;
    }
    if let Some(l) = layer {
        opts.layer_height_mm = l;
    }
    if let Some(s) = supports {
        opts.supports = s;
    }
    if let Some(ss) = support_style {
        opts.support_style = ss;
        if supports.is_none() && ss == SupportStyle::Tree {
            opts.supports = true;
        }
    }
    if let Some(ss) = seam_style {
        opts.seam_style = ss;
    }
    if let Some(len) = scarf_len {
        opts.scarf_length_mm = len;
    }
    if let Some(n) = multi_material {
        opts.multi_material_colors = n;
    }
    if let Some(f) = printer_flavor {
        opts.printer_flavor = f;
    }
    for face in seam_away {
        if !opts
            .protected_seam_faces
            .iter()
            .any(|existing| existing.eq_ignore_ascii_case(&face))
        {
            opts.protected_seam_faces.push(face);
        }
    }

    let fea_zones = if reinforce_fea || auto_orient {
        let fea_cfg = FeaConfig {
            material: FilamentKind::from_material_str(&doc.material),
            wall_loops: opts.wall_loops.max(1) as u32,
            infill_density: opts.infill_density.clamp(0.15, 1.0),
            ..FeaConfig::default()
        };
        let fea = parts_sim::solve_h8_mesh_fea(&doc, &mesh, &fea_cfg);
        fea.stress_field.zones
    } else {
        Vec::new()
    };

    if reinforce_fea {
        opts.stress_zones = fea_zones.clone();
    }
    let orient_rec = auto_orient.then(|| parts_fab::recommend_orientation(&mesh, &fea_zones));

    let (working_mesh, warp_lift_mm, prewarp_comp): (
        SceneMesh,
        Option<f32>,
        Option<WarpCompensationReport>,
    ) = if pre_warp {
        let warp = multiphysics::run_warpage(&doc, &mesh);
        let samples = multiphysics::warp_report_to_fab_samples(&warp);
        let (comp_mesh, comp_rep) = parts_fab::apply_inverse_prewarp_to_mesh(&mesh, &samples, 1.5);
        (comp_mesh, Some(warp.max_corner_lift_mm), Some(comp_rep))
    } else {
        (mesh.clone(), None, None)
    };

    let mut build = parts_fab::slice_model(&doc, &working_mesh, &opts);

    let mut placed_ears: Vec<MouseEarDisk> = Vec::new();
    if mouse_ears {
        let mut raw_ears =
            parts_fab::generate_anti_warp_mouse_ears(&working_mesh, 115.0, 6.0, opts.layer_height_mm);
        if raw_ears.is_empty() {
            // Rounded corners (e.g. R3.5 mm base flange fillets) use a slightly wider corner threshold
            raw_ears = parts_fab::generate_anti_warp_mouse_ears(
                &working_mesh,
                165.0,
                6.0,
                opts.layer_height_mm,
            );
        }
        let first_plate = build.plates.first();
        for mut ear in raw_ears {
            if let Some(plate) = first_plate {
                let offset = plate
                    .placements
                    .iter()
                    .find(|pl| pl.part_id == ear.part_id || pl.part_name == ear.part_name)
                    .or_else(|| plate.placements.first())
                    .map(|pl| pl.offset_xy)
                    .unwrap_or([plate.plate_mm[0] * 0.5, plate.plate_mm[1] * 0.5]);
                ear.center_xy[0] = (ear.center_xy[0] + offset[0]).clamp(8.0, plate.plate_mm[0] - 8.0);
                ear.center_xy[1] = (ear.center_xy[1] + offset[1]).clamp(8.0, plate.plate_mm[1] - 8.0);
            }
            placed_ears.push(ear);
        }
        if !placed_ears.is_empty() {
            let ears_gcode =
                parts_fab::mouse_ears_to_gcode(&placed_ears, opts.nozzle_mm, 1200.0);
            if let Some(pos) = build.gcode.find("; LAYER:0") {
                build.gcode.insert_str(pos, &ears_gcode);
            } else {
                build.gcode.push_str(&ears_gcode);
            }
        }
    }

    if let Some(ref out_p) = out_path
        && let Err(e) = write_output_file(out_p, build.gcode.as_bytes())
    {
        eprintln!("error: {e}");
        return 2;
    }

    if json {
        let payload = SliceCliJson {
            file: &file,
            title: &doc.title,
            out: out_path.as_ref().map(|p| p.display().to_string()),
            infill_pattern: infill_label(opts.infill_pattern),
            infill_density: opts.infill_density,
            wall_loops: opts.wall_loops,
            layer_height_mm: opts.layer_height_mm,
            supports: opts.supports,
            support_style: support_style_label(opts.support_style),
            seam_style: seam_style_label(opts.seam_style),
            scarf_length_mm: opts.scarf_length_mm,
            reinforce_fea,
            stress_zone_count: opts.stress_zones.len(),
            printer_flavor: flavor_label(opts.printer_flavor),
            total_layers: build.total_layers,
            plate_count: build.plates.len(),
            plates: &build.plates,
            total_arcs: build.total_arcs,
            g2_g3_arcs: build.oracle.g2_g3_arcs,
            max_arc_error_mm: build.oracle.max_arc_error_mm,
            peak_flow_mm3_s: build.oracle.peak_flow_mm3_s,
            total_mass_g: build.total_mass_g,
            est_print_time_sec: build.est_print_time_sec,
            total_reinforced_moves: build.total_reinforced_moves,
            scarf_seams: build.oracle.scarf_seams,
            tree_branch_count: build.tree_branch_count,
            purge: &build.purge,
            auto_orient: orient_rec.as_ref(),
            pre_warp_applied: pre_warp,
            warp_max_corner_lift_mm: warp_lift_mm,
            prewarp_comp: prewarp_comp.as_ref(),
            mouse_ear_count: placed_ears.len(),
            mouse_ears: &placed_ears,
            gcode_bytes: build.gcode.len(),
            passed: build.oracle.passed,
            oracle: &build.oracle,
        };
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize slice report: {e}");
                return 2;
            }
        }
    } else {
        let mins = (build.est_print_time_sec / 60.0).round() as u32;
        println!(
            "Sliced {} ({} · {} · {:.0}% infill · {} walls · {} supports · {} seams)",
            doc.title,
            flavor_label(opts.printer_flavor),
            infill_label(opts.infill_pattern),
            opts.infill_density * 100.0,
            opts.wall_loops,
            support_style_label(opts.support_style),
            seam_style_label(opts.seam_style)
        );
        println!(
            "  Layers:           {} ({:.2} mm) across {} plate(s)",
            build.total_layers,
            opts.layer_height_mm,
            build.plates.len()
        );
        println!(
            "  Arcs:             {} G2/G3 arcs (max radial error {:.5} mm)",
            build.oracle.g2_g3_arcs, build.oracle.max_arc_error_mm
        );
        println!(
            "  Flow/Mass:        peak {:.2} mm³/s · {:.1} g · ~{} min ({:.0} s)",
            build.oracle.peak_flow_mm3_s, build.total_mass_g, mins, build.est_print_time_sec
        );
        println!("  Reinforced moves: {}", build.total_reinforced_moves);
        println!("  Scarf seams:      {}", build.oracle.scarf_seams);
        println!("  Tree branches:    {}", build.tree_branch_count);
        println!(
            "  Purge waste (g):  {:.2} ({} tool(s), {} swap(s))",
            build.purge.total_purge_g, build.purge.tool_count, build.purge.tool_swaps
        );
        if let Some(ref rec) = orient_rec {
            println!("  Auto-Orient:      {}", rec.summary);
        }
        if let Some(ref comp) = prewarp_comp {
            println!(
                "  Inverse Pre-Warp: applied (predicted lift {:.3} mm · max Z comp {:.3} mm · {} verts)",
                warp_lift_mm.unwrap_or(0.0),
                comp.max_applied_z_comp_mm,
                comp.compensated_vertices
            );
        }
        if mouse_ears {
            println!("  Anti-Warp Ears:   {} corner mouse-ear disk(s)", placed_ears.len());
        }
        println!(
            "  Oracle:           {} (bounds={}, exclusion={}, flow={}, seam={})",
            if build.oracle.passed { "PASS" } else { "FAIL" },
            build.oracle.bed_bounds_violations,
            build.oracle.exclusion_zone_violations,
            build.oracle.flow_violations,
            build.oracle.protected_seam_violations
        );
        if !build.oracle.errors.is_empty() {
            for err in build.oracle.errors.iter().take(8) {
                eprintln!("  oracle error: {err}");
            }
        }
        if let Some(ref out_p) = out_path {
            println!("  Output:           {} ({} bytes)", out_p.display(), build.gcode.len());
        }
    }

    if build.oracle.passed { 0 } else { 1 }
}

fn cmd_bom(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut format: Option<String> = None;
    let mut overrides = BTreeMap::new();
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--format=") {
            format = Some(v.to_ascii_lowercase());
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--param=") {
            match parse_param_kv(v) {
                Ok((k, val)) => {
                    overrides.insert(k, val);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }

        match raw_arg {
            "-h" | "--help" => {
                println!("usage: parts bom <file> [--format toml|csv|md] [--param k=v ...] [-o <path>]");
                return 0;
            }
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --format requires toml|csv|md");
                    return 2;
                };
                format = Some(v.to_ascii_lowercase());
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, val)) => {
                        overrides.insert(k, val);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: -o requires an output path");
                    return 2;
                };
                out_path = Some(PathBuf::from(v));
                i += 2;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for bom");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts bom <file> [--format toml|csv|md] [--param k=v ...] [-o <path>]");
        return 2;
    };

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "toml".into());

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let body = match fmt.as_str() {
        "toml" => parts_fab::export_bom_toml(&fab, &doc),
        "csv" => parts_fab::export_bom_csv(&fab),
        "md" | "markdown" => parts_fab::export_bom_markdown(&fab, &doc),
        other => {
            eprintln!("error: unsupported BOM format '{other}' (expected toml|csv|md)");
            return 2;
        }
    };

    if let Some(ref out_p) = out_path {
        if let Err(e) = write_output_file(out_p, body.as_bytes()) {
            eprintln!("error: {e}");
            return 2;
        }
        println!(
            "Wrote BOM ({} · {} items · €{:.2}) -> {}",
            fmt.to_ascii_uppercase(),
            fab.bom.len(),
            fab.total_cost_eur,
            out_p.display()
        );
    } else {
        print!("{body}");
    }
    0
}

fn cmd_dispatch(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut bambu_host: Option<String> = None;
    let mut access_code: Option<String> = None;
    let mut serial: Option<String> = None;
    let mut klipper_url: Option<String> = None;
    let mut api_key: Option<String> = None;
    let mut start_print = false;
    let mut dry_run = false;
    let mut infill: Option<InfillPattern> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts dispatch <file> (--bambu <host> --access-code <code> --serial <sn> | --klipper <url> [--api-key <key>]) [--start] [--dry-run] [--infill gyroid|grid] [--json]"
                );
                return 0;
            }
            "--bambu" => match take_val("--bambu", &mut i) {
                Ok(v) => bambu_host = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--access-code" => match take_val("--access-code", &mut i) {
                Ok(v) => access_code = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--serial" => match take_val("--serial", &mut i) {
                Ok(v) => serial = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--klipper" => match take_val("--klipper", &mut i) {
                Ok(v) => klipper_url = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--api-key" => match take_val("--api-key", &mut i) {
                Ok(v) => api_key = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--start" => {
                start_print = true;
                i += 1;
            }
            "--dry-run" => {
                dry_run = true;
                i += 1;
            }
            "--infill" => match take_val("--infill", &mut i).and_then(|v| parse_infill_pattern(&v))
            {
                Ok(p) => infill = Some(p),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for dispatch");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts dispatch <file> (--bambu <host> --access-code <code> --serial <sn> | --klipper <url> [--api-key <key>]) [--start] [--dry-run] [--infill gyroid|grid] [--json]"
        );
        return 2;
    };

    let target = match (bambu_host, klipper_url) {
        (Some(_), Some(_)) => {
            eprintln!("error: specify either --bambu or --klipper, not both");
            return 2;
        }
        (Some(host), None) => {
            let Some(code) = access_code else {
                eprintln!("error: --bambu requires --access-code <code>");
                return 2;
            };
            let Some(sn) = serial else {
                eprintln!("error: --bambu requires --serial <sn>");
                return 2;
            };
            PrinterTarget::BambuLan {
                host,
                access_code: code,
                serial: sn,
            }
        }
        (None, Some(base_url)) => PrinterTarget::KlipperMoonraker { base_url, api_key },
        (None, None) => {
            eprintln!("error: dispatch requires either --bambu <host> or --klipper <url>");
            return 2;
        }
    };

    let (filename, gcode) = if file.to_ascii_lowercase().ends_with(".gcode") {
        let content = match std::fs::read_to_string(&file) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("error: failed to read G-code file '{file}': {e}");
                return 2;
            }
        };
        let fname = Path::new(&file)
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("model.gcode")
            .to_string();
        (fname, content)
    } else {
        let (doc, mesh, _) = match load_model_for_cli(&file, &BTreeMap::new()) {
            Ok(x) => x,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        };
        let mut opts = SliceOptions::for_doc(&doc);
        opts.printer_flavor = match &target {
            PrinterTarget::BambuLan { .. } => PrinterFlavor::BambuP1S,
            PrinterTarget::KlipperMoonraker { .. } => PrinterFlavor::Klipper,
        };
        if let Some(p) = infill {
            opts.infill_pattern = p;
        }
        let build = parts_fab::slice_model(&doc, &mesh, &opts);
        if !build.oracle.passed {
            if json {
                let payload = serde_json::json!({
                    "dispatched": false,
                    "oracle_passed": false,
                    "errors": build.oracle.errors,
                });
                if let Ok(s) = serde_json::to_string_pretty(&payload) {
                    println!("{s}");
                }
            } else {
                eprintln!(
                    "error: G-code oracle failed ({} error(s)); aborting dispatch",
                    build.oracle.errors.len()
                );
                for err in build.oracle.errors.iter().take(6) {
                    eprintln!("  {err}");
                }
            }
            return 1;
        }
        let stem = Path::new(&file)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model");
        (format!("{stem}.gcode"), build.gcode)
    };

    let result = match parts_fab::dispatch_gcode(&target, &filename, &gcode, start_print, dry_run) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("error: dispatch failed: {e}");
            return 1;
        }
    };

    if json {
        match serde_json::to_string_pretty(&result) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize dispatch result: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Dispatched {} -> {} ({})",
            result.filename, result.endpoint, result.target_kind
        );
        println!(
            "  bytes={} · dry_run={} · status={}",
            result.bytes_sent, result.dry_run, result.status
        );
    }
    0
}

#[derive(Serialize)]
struct BundleCliJson {
    out_dir: String,
    #[serde(flatten)]
    manifest: parts_fab::BuildBundleManifest,
}

fn cmd_bundle(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut cal_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut out_dir: Option<PathBuf> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--cal=") {
            cal_path = Some(PathBuf::from(v));
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--param=") {
            match parse_param_kv(v) {
                Ok((k, val)) => {
                    overrides.insert(k, val);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            }
            i += 1;
            continue;
        }
        if let Some(v) = raw_arg.strip_prefix("--out=") {
            out_dir = Some(PathBuf::from(v));
            i += 1;
            continue;
        }

        match raw_arg {
            "-h" | "--help" => {
                println!(
                    "usage: parts bundle <file> [--cal <cal.toml>] [--param k=v ...] [-o <out_dir>] [--json]"
                );
                return 0;
            }
            "--cal" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --cal requires a path");
                    return 2;
                };
                cal_path = Some(PathBuf::from(v));
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    eprintln!("error: --param requires k=v");
                    return 2;
                };
                match parse_param_kv(kv) {
                    Ok((k, val)) => {
                        overrides.insert(k, val);
                    }
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
                i += 2;
            }
            "-o" | "--out" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: -o requires an output directory");
                    return 2;
                };
                out_dir = Some(PathBuf::from(v));
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for bundle");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts bundle <file> [--cal <cal.toml>] [--param k=v ...] [-o <out_dir>] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let cal = match cal_path {
        Some(ref cp) => match parts_proof::load_calibration(cp) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        },
        None => parts_proof::default_calibration(),
    };

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }
    let proof = parts_proof::evaluate(&doc, &mesh, &effective, &cal);
    let proof_json = match serde_json::to_string_pretty(&proof) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error: failed to serialize proof report: {e}");
            return 2;
        }
    };

    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let mut opts = SliceOptions::for_doc(&doc);
    apply_cal_to_slice_options(&mut opts, &cal);
    let build = parts_fab::slice_model(&doc, &mesh, &opts);

    let out_dir = out_dir.unwrap_or_else(|| {
        let stem = Path::new(&file)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model");
        PathBuf::from("exports").join(format!("{stem}-bundle"))
    });

    let manifest =
        match parts_fab::export_build_bundle(&out_dir, &doc, &mesh, &fab, &build, &proof_json) {
            Ok(m) => m,
            Err(e) => {
                eprintln!("error: bundle export failed: {e}");
                return 2;
            }
        };

    if json {
        let payload = BundleCliJson {
            out_dir: out_dir.display().to_string(),
            manifest,
        };
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize bundle manifest: {e}");
                return 2;
            }
        }
        return if payload.manifest.proof_passed && payload.manifest.gcode_oracle_passed {
            0
        } else {
            1
        };
    }

    println!(
        "Exported offline {} bundle -> {}",
        manifest.schema,
        out_dir.display()
    );
    println!("  Model:  {}", manifest.model_title);
    println!("  Files:  {}", manifest.files.join(", "));
    println!(
        "  Totals: {:.1} g · €{:.2} · proof={} · gcode_oracle={}",
        manifest.total_mass_g,
        manifest.total_cost_eur,
        if manifest.proof_passed { "PASS" } else { "FAIL" },
        if manifest.gcode_oracle_passed { "PASS" } else { "FAIL" }
    );
    if manifest.proof_passed && manifest.gcode_oracle_passed {
        0
    } else {
        1
    }
}

fn cmd_packs(args: &[String]) -> i32 {
    let mut dir: Option<PathBuf> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        if let Some(v) = raw_arg.strip_prefix("--dir=") {
            dir = Some(PathBuf::from(v));
            i += 1;
            continue;
        }
        match raw_arg {
            "-h" | "--help" => {
                println!("usage: parts packs [--dir <path>] [--json]");
                return 0;
            }
            "--dir" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --dir requires a directory path");
                    return 2;
                };
                dir = Some(PathBuf::from(v));
                i += 2;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for packs");
                return 2;
            }
            other => {
                eprintln!("error: unexpected argument '{other}'");
                return 2;
            }
        }
    }

    let mut entries = parts_lang::hardware::load_all_hardware_packs(dir.as_deref());
    if let Some(ref custom_dir) = dir {
        if !custom_dir.exists() {
            eprintln!("error: hardware pack directory does not exist: {}", custom_dir.display());
            return 2;
        }
        // Also support passing a pack directory directly (not only a parent containing `hardware-packs/`).
        if !custom_dir.join("hardware-packs").is_dir()
            && let Ok(direct_entries) = parts_lang::hardware::load_hardware_pack_dir(custom_dir)
            && !direct_entries.is_empty()
        {
            let mut merged: BTreeMap<String, parts_lang::hardware::HardwarePackEntry> = entries
                .into_iter()
                .map(|e| (e.sku.clone(), e))
                .collect();
            for entry in direct_entries {
                merged.insert(entry.sku.clone(), entry);
            }
            entries = merged.into_values().collect();
        }
    }

    if json {
        match serde_json::to_string_pretty(&entries) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize hardware packs: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Open Hardware Packs ({} · {} SKUs)",
            parts_lang::hardware::HARDWARE_PACK_SCHEMA,
            entries.len()
        );
        println!(
            "{:<22} {:<9} {:<20} {:<22} {:<15} LABEL",
            "SKU", "CATEGORY", "OD TOL (mm)", "FDM BORE (mm)", "FIT CLASS"
        );
        println!("{}", "-".repeat(118));
        for e in &entries {
            let od_s = format!(
                "{:.2} [{:.3}..{:.3}]",
                e.od_mm.nominal, e.od_mm.min, e.od_mm.max
            );
            let bore_s = format!(
                "{:.2} [{:.2}..{:.2}]",
                e.fdm_bore.recommended_bore_mm.nominal,
                e.fdm_bore.recommended_bore_mm.min,
                e.fdm_bore.recommended_bore_mm.max
            );
            println!(
                "{:<22} {:<9} {:<20} {:<22} {:<15} {}",
                truncate_str(&e.sku, 22),
                truncate_str(&e.category, 9),
                truncate_str(&od_s, 20),
                truncate_str(&bore_s, 22),
                truncate_str(&e.fdm_bore.fit_class, 15),
                e.label
            );
        }
    }
    0
}

// ============================================================================
// Phase 3 Simulation, Orthotropic H8 FEA & Assembly Guide Subcommands
// ============================================================================

pub(crate) fn parse_filament_kind(raw: &str) -> Result<FilamentKind, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "pla" => Ok(FilamentKind::Pla),
        "petg" => Ok(FilamentKind::Petg),
        "asa" | "abs" => Ok(FilamentKind::Asa),
        "pa12cf" | "pa12-cf" | "pa12_cf" | "nylon-cf" => Ok(FilamentKind::Pa12Cf),
        "al6061" | "6061" | "6061-t6" | "aluminum" | "aluminium" => Ok(FilamentKind::Aluminum6061),
        other => Err(format!(
            "unknown --material '{other}' (expected pla|petg|asa|pa12cf|al6061)"
        )),
    }
}

pub(crate) fn parse_print_orientation(raw: &str) -> Result<OrientationArg, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "upright" | "upright-z" | "uprightz" | "z" => {
            Ok(OrientationArg::Single(PrintOrientation::UprightZ))
        }
        "flat-x" | "flatx" | "flat-on-side-x" | "side-x" | "x" => {
            Ok(OrientationArg::Single(PrintOrientation::FlatOnSideX))
        }
        "flat-y" | "flaty" | "flat-on-side-y" | "side-y" | "y" => {
            Ok(OrientationArg::Single(PrintOrientation::FlatOnSideY))
        }
        "compare" | "all" => Ok(OrientationArg::Compare),
        other => Err(format!(
            "unknown --orientation '{other}' (expected upright|flat-x|flat-y|compare)"
        )),
    }
}

fn parse_support_style(raw: &str) -> Result<SupportStyle, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "grid" | "normal" => Ok(SupportStyle::Grid),
        "tree" | "organic" => Ok(SupportStyle::Tree),
        other => Err(format!(
            "unknown --support-style '{other}' (expected grid|tree)"
        )),
    }
}

fn parse_seam_style(raw: &str) -> Result<SeamStyle, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "aligned" | "standard" => Ok(SeamStyle::Aligned),
        "scarf" => Ok(SeamStyle::Scarf),
        other => Err(format!(
            "unknown --seam-style '{other}' (expected aligned|scarf)"
        )),
    }
}

fn support_style_label(style: SupportStyle) -> &'static str {
    match style {
        SupportStyle::Grid => "grid",
        SupportStyle::Tree => "tree",
    }
}

fn seam_style_label(style: SeamStyle) -> &'static str {
    match style {
        SeamStyle::Aligned => "aligned",
        SeamStyle::Scarf => "scarf",
    }
}

pub(crate) fn fea_summary_json(res: &FeaResult) -> serde_json::Value {
    serde_json::json!({
        "element_count": res.element_count,
        "dof_count": res.dof_count,
        "pcg_iterations": res.pcg_iterations,
        "residual": res.residual,
        "peak_von_mises_mpa": res.peak_von_mises_mpa,
        "peak_interlayer_tension_mpa": res.peak_interlayer_tension_mpa,
        "max_deflection_mm": res.max_deflection_mm,
        "safety_factor_xy": res.safety_factor_xy,
        "safety_factor_z": res.safety_factor_z,
        "orientation": res.orientation.as_str(),
        "passed": res.passed,
        "critical_face": res.critical_face,
        "provenance": FEA_PROVENANCE_NOTE,
        "solver_provenance": res.provenance,
        "stress_zone_count": res.stress_field.zones.len(),
        "stress_zones": res.stress_field.zones,
        "vertex_stress_count": res.stress_field.vertex_stress_01.len(),
    })
}

fn cmd_try(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut test_mode: Option<String> = None;
    let mut load_n_opt: Option<f32> = None;
    let mut latch_deg: f32 = 0.0;
    let mut creep_hours: f32 = 0.0;
    let mut material_override: Option<FilamentKind> = None;
    let mut orientation = OrientationArg::Single(PrintOrientation::UprightZ);
    let mut infill: Option<f32> = None;
    let mut walls: Option<u32> = None;
    let mut _fea_flag = false;
    let mut do_toolpath_exact = false;
    let mut do_nonlinear = false;
    let mut do_warp = false;
    let mut do_gradients = false;
    let mut do_thermal = false;
    let mut do_cfd = false;
    let mut heat_w_opt: Option<f64> = None;
    let mut do_magnet = false;
    let mut do_modal = false;
    let mut drop_m: Option<f64> = None;
    let mut montecarlo_n: Option<usize> = None;
    let mut overrides = BTreeMap::new();
    let mut theme = ThemePreset::Graphite;
    let mut width: u32 = 1280;
    let mut height: u32 = 840;
    let mut json = false;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts try <file> [--test all] [--load <N>] [--latch <deg>] [--creep-hours <H>] [--material pla|petg|asa|pa12cf] [--orientation upright|flat-x|flat-y|compare] [--infill <0..1>] [--walls <N>] [--fea] [--toolpath-exact] [--nonlinear] [--warp] [--gradients] [--thermal] [--heat-w <W>] [--cfd] [--magnet] [--modal] [--drop <m>] [--montecarlo <N>] [--param k=v ...] [--theme <preset>] [--width <px>] [--height <px>] [--json] [-o <fea.png>]"
                );
                return 0;
            }
            "--test" => match take_val("--test", &mut i) {
                Ok(v) => {
                    let lower = v.to_ascii_lowercase();
                    if !matches!(lower.as_str(), "all" | "xpbd" | "fea") {
                        eprintln!("error: unknown --test '{v}' (expected all|xpbd|fea)");
                        return 2;
                    }
                    test_mode = Some(lower);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--load" => match take_val("--load", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(n) if n.is_finite() && n > 0.0 => load_n_opt = Some(n),
                    _ => {
                        eprintln!("error: invalid --load '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--latch" => match take_val("--latch", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(deg) if deg.is_finite() => latch_deg = deg.clamp(0.0, 115.0),
                    _ => {
                        eprintln!("error: invalid --latch '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--creep-hours" => match take_val("--creep-hours", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(h) if h.is_finite() && h >= 0.0 => creep_hours = h,
                    _ => {
                        eprintln!("error: invalid --creep-hours '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--material" => {
                match take_val("--material", &mut i).and_then(|v| parse_filament_kind(&v)) {
                    Ok(m) => material_override = Some(m),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--orientation" => {
                match take_val("--orientation", &mut i).and_then(|v| parse_print_orientation(&v)) {
                    Ok(o) => orientation = o,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--infill" => match take_val("--infill", &mut i) {
                Ok(v) => {
                    let cleaned = v.trim().trim_end_matches('%');
                    match cleaned.parse::<f32>() {
                        Ok(d) if d.is_finite() && d >= 0.0 => {
                            let frac = if v.trim().ends_with('%') || d > 1.0 {
                                d / 100.0
                            } else {
                                d
                            };
                            infill = Some(frac.clamp(0.0, 1.0));
                        }
                        _ => {
                            eprintln!("error: invalid --infill '{v}'");
                            return 2;
                        }
                    }
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--walls" => match take_val("--walls", &mut i) {
                Ok(v) => match v.parse::<u32>() {
                    Ok(w) if w >= 1 => walls = Some(w),
                    _ => {
                        eprintln!("error: invalid --walls '{v}' (expected positive integer)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--fea" => {
                _fea_flag = true;
                i += 1;
            }
            "--toolpath-exact" => {
                do_toolpath_exact = true;
                i += 1;
            }
            "--nonlinear" => {
                do_nonlinear = true;
                i += 1;
            }
            "--warp" => {
                do_warp = true;
                i += 1;
            }
            "--gradients" => {
                do_gradients = true;
                i += 1;
            }
            "--thermal" => {
                do_thermal = true;
                i += 1;
            }
            "--heat-w" => match take_val("--heat-w", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(w) if w.is_finite() && w > 0.0 => {
                        heat_w_opt = Some(w.clamp(0.1, 5_000.0));
                        do_thermal = true;
                    }
                    _ => {
                        eprintln!("error: invalid --heat-w '{v}' (expected positive watts)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--cfd" | "--flow" => {
                do_cfd = true;
                i += 1;
            }
            "--magnet" => {
                do_magnet = true;
                i += 1;
            }
            "--modal" => {
                do_modal = true;
                i += 1;
            }
            "--drop" => match take_val("--drop", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(h) if h.is_finite() && h > 0.0 => drop_m = Some(h.clamp(0.1, 10.0)),
                    _ => {
                        eprintln!("error: invalid --drop '{v}' (expected positive meters)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--montecarlo" => match take_val("--montecarlo", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(n) if n >= 100 => montecarlo_n = Some(n.clamp(100, 100_000)),
                    _ => {
                        eprintln!("error: invalid --montecarlo '{v}' (expected integer >= 100)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--theme" => match take_val("--theme", &mut i) {
                Ok(v) => {
                    let Some(p) = ThemePreset::from_str_name(&v) else {
                        eprintln!("error: unknown theme '{v}'");
                        return 2;
                    };
                    theme = p;
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--width" => match take_val("--width", &mut i) {
                Ok(v) => {
                    let Ok(n) = v.parse::<u32>() else {
                        eprintln!("error: --width requires an integer");
                        return 2;
                    };
                    width = n.clamp(128, 4096);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--height" => match take_val("--height", &mut i) {
                Ok(v) => {
                    let Ok(n) = v.parse::<u32>() else {
                        eprintln!("error: --height requires an integer");
                        return 2;
                    };
                    height = n.clamp(128, 4096);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for try");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts try <file> [--test all] [--load <N>] [--latch <deg>] [--creep-hours <H>] [--material pla|petg|asa|pa12cf] [--orientation upright|flat-x|flat-y|compare] [--infill <0..1>] [--walls <N>] [--fea] [--param k=v ...] [--json] [-o <fea.png>]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli_at(&file, &overrides, latch_deg) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let load_n = load_n_opt.unwrap_or_else(|| {
        parts_proof::extract_must_hold_rules(&doc)
            .first()
            .map(|r| r.force_n)
            .unwrap_or(35.0)
    });

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    let sim_inputs = SimInputs {
        load_n,
        latch_angle_deg: latch_deg,
        ..SimInputs::default()
    };
    let try_it = parts_sim::run_try_it_suite(&doc, &mesh, &effective, &sim_inputs);

    let material = material_override.unwrap_or_else(|| FilamentKind::from_material_str(&doc.material));
    let base_fea_cfg = FeaConfig {
        material,
        orientation: match orientation {
            OrientationArg::Single(o) => o,
            OrientationArg::Compare => PrintOrientation::UprightZ,
        },
        wall_loops: walls.unwrap_or(FeaConfig::default().wall_loops),
        infill_density: infill.unwrap_or(FeaConfig::default().infill_density),
        creep_hours,
        load_n,
        ..FeaConfig::default()
    };

    let (fea, comparisons): (FeaResult, Option<Vec<FeaResult>>) = match orientation {
        OrientationArg::Single(_) => (
            parts_sim::solve_h8_mesh_fea(&doc, &mesh, &base_fea_cfg),
            None,
        ),
        OrientationArg::Compare => {
            let results = parts_sim::compare_orientations_fea(&doc, &mesh, &base_fea_cfg);
            let best = results
                .iter()
                .max_by(|a, b| {
                    let sa = a.safety_factor_xy.min(a.safety_factor_z);
                    let sb = b.safety_factor_xy.min(b.safety_factor_z);
                    sa.total_cmp(&sb)
                })
                .cloned()
                .unwrap_or_else(|| parts_sim::solve_h8_mesh_fea(&doc, &mesh, &base_fea_cfg));
            (best, Some(results))
        }
    };

    let toolpath_exact = do_toolpath_exact
        .then(|| multiphysics::run_toolpath_exact_fea(&doc, &mesh, load_n));
    let nonlinear =
        do_nonlinear.then(|| multiphysics::run_nonlinear_suite(&doc, &mesh, &effective, load_n));
    let warp_rep = do_warp.then(|| multiphysics::run_warpage(&doc, &mesh));
    let gradients_rep = do_gradients.then(|| multiphysics::run_gradients(&doc, &mesh, load_n));
    let synthetic_thermal =
        (do_thermal || do_cfd) && !multiphysics::doc_has_thermal_source(&doc);
    let thermal_power_override = heat_w_opt.or_else(|| synthetic_thermal.then_some(10.0));
    let thermal_cfd = (do_thermal || do_cfd).then(|| {
        multiphysics::run_thermal_and_cfd_with_power(
            &doc,
            &mesh,
            &effective,
            thermal_power_override,
        )
    });
    let magnet_rep = do_magnet.then(|| multiphysics::run_magnetics(&doc, &effective));
    let modal_rep = do_modal.then(|| multiphysics::run_modal(&doc, &mesh));
    let drop_rep = drop_m.map(|h| multiphysics::run_drop_test(&doc, &mesh, &effective, h));
    let cal_default = parts_proof::default_calibration();
    let montecarlo_rep =
        montecarlo_n.map(|n| multiphysics::run_montecarlo(&doc, &effective, &cal_default, n));

    let mut rendered_info: Option<(String, usize)> = None;
    if let Some(ref png_path) = out_path {
        let (render_mode, scalar_vals) = if do_thermal
            && let Some(ref tc) = thermal_cfd
        {
            (RenderMode::Thermal, tc.cht.thermal_field.vertex_stress_01.clone())
        } else if do_cfd
            && let Some(ref tc) = thermal_cfd
        {
            (RenderMode::FlowVelocity, tc.cfd.velocity_field.vertex_stress_01.clone())
        } else if do_modal
            && let Some(ref mr) = modal_rep
        {
            (RenderMode::ModalMode, mr.mode_field.vertex_stress_01.clone())
        } else if let Some(ref tp) = toolpath_exact {
            (RenderMode::FeaStress, tp.result.per_vertex_stress.vertex_stress_01.clone())
        } else {
            (RenderMode::FeaStress, fea.stress_field.vertex_stress_01.clone())
        };
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let render_opts = HeadlessRenderOpts {
            width,
            height,
            quad: false,
            preset: ViewPreset::Iso,
            mode: render_mode,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            stress_values: Some(Arc::new(scalar_vals)),
            ..HeadlessRenderOpts::default()
        };
        let png = match parts_view::render_mesh_png(&mesh, &render_opts) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("error: Try It heatmap render failed: {e}");
                return 2;
            }
        };
        if let Err(e) = write_output_file(png_path, &png) {
            eprintln!("error: {e}");
            return 2;
        }
        rendered_info = Some((png_path.display().to_string(), png.len()));
    }

    let xpbd_passed = try_it.passed;
    let fea_passed = match &comparisons {
        Some(list) => list.iter().any(|r| r.passed),
        None => fea.passed,
    };
    let multiphysics_passed = thermal_cfd.as_ref().is_none_or(|t| t.passed)
        && magnet_rep.as_ref().is_none_or(|m| m.passed)
        && modal_rep.as_ref().is_none_or(|m| m.passed)
        && montecarlo_rep.as_ref().is_none_or(|m| m.passed);
    let all_passed = xpbd_passed && fea_passed && multiphysics_passed;

    if json {
        let comp_json = comparisons
            .as_ref()
            .map(|list| list.iter().map(fea_summary_json).collect::<Vec<_>>());
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "passed": all_passed,
            "xpbd_passed": xpbd_passed,
            "fea_passed": fea_passed,
            "multiphysics_passed": multiphysics_passed,
            "provenance": FEA_PROVENANCE_NOTE,
            "config": {
                "load_n": load_n,
                "latch_angle_deg": latch_deg,
                "creep_hours": creep_hours,
                "material": material.as_str(),
                "orientation": match orientation {
                    OrientationArg::Single(o) => o.as_str(),
                    OrientationArg::Compare => "compare",
                },
                "infill_density": base_fea_cfg.infill_density,
                "wall_loops": base_fea_cfg.wall_loops,
            },
            "try_it": try_it,
            "fea": fea_summary_json(&fea),
            "orientation_comparison": comp_json,
            "toolpath_exact": toolpath_exact,
            "nonlinear": nonlinear,
            "warp": warp_rep,
            "gradients": gradients_rep,
            "thermal": thermal_cfd.as_ref().map(|t| serde_json::json!({
                "compute_backend": t.compute_backend,
                "compute_adapter": t.compute_adapter,
                "gpu_thermal_max_c": t.gpu_thermal_max_c,
                "synthetic_test_load": synthetic_thermal,
                "cht": t.cht,
            })),
            "cfd": thermal_cfd.as_ref().map(|t| serde_json::json!({
                "compute_backend": t.compute_backend,
                "gpu_lbm_max_speed_mps": t.gpu_lbm_max_speed_mps,
                "lbm": t.cfd,
            })),
            "magnet": magnet_rep,
            "modal": modal_rep,
            "drop": drop_rep,
            "montecarlo": montecarlo_rep,
            "out": rendered_info.as_ref().map(|(p, _)| p.clone()),
            "bytes": rendered_info.as_ref().map(|(_, b)| *b),
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize try report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Try It: {}  ({} · {:.0} N · latch {:.0}° · creep {:.0} h)",
            doc.title,
            material.as_str(),
            load_n,
            latch_deg,
            creep_hours
        );
        println!("{}", "-".repeat(88));
        println!(
            "XPBD Mechanism Suite ({} Hz · {} frames): {}",
            try_it.dt_hz,
            try_it.frames_simulated,
            if xpbd_passed { "PASS" } else { "FAIL" }
        );
        for a in &try_it.assertions {
            println!(
                "  [{:<4}] {:<26} {}  (expected: {})",
                if a.passed { "PASS" } else { "FAIL" },
                a.name,
                a.measured,
                a.expected
            );
        }
        println!(
            "  Tipping:   crit {:.1}° · margin {:.2} mm · CoM ({:.1}, {:.1}, {:.1}) mm",
            try_it.tipping.critical_tilt_deg,
            try_it.tipping.support_margin_mm,
            try_it.tipping.com_mm.x,
            try_it.tipping.com_mm.y,
            try_it.tipping.com_mm.z
        );
        if let Some(ref snap) = try_it.snap_fit {
            println!(
                "  Snap-Fit:  insert {:.1} N · hold {:.1} N · strain {:.2}% / {:.2}% ({})",
                snap.peak_insertion_n,
                snap.retention_n,
                snap.max_strain_pct,
                snap.allowable_strain_pct,
                if snap.passes_strain { "PASS" } else { "FAIL" }
            );
        }

        println!(
            "\nOrthotropic H8 FEA ({} · {}): {}",
            material.as_str(),
            fea.orientation.as_str(),
            if fea.passed { "PASS" } else { "FAIL" }
        );
        println!(
            "  Mesh/PCG:  {} elements · {} DOFs · {} iters · residual {:.2e}",
            fea.element_count, fea.dof_count, fea.pcg_iterations, fea.residual
        );
        println!(
            "  Stress:    peak von Mises {:.2} MPa · interlayer Z tension {:.2} MPa · critical {}",
            fea.peak_von_mises_mpa, fea.peak_interlayer_tension_mpa, fea.critical_face
        );
        println!(
            "  Safety:    SF_XY {:.2}× · SF_Z {:.2}× · deflection {:.4} mm",
            fea.safety_factor_xy, fea.safety_factor_z, fea.max_deflection_mm
        );
        println!("  Provenance: {FEA_PROVENANCE_NOTE}");

        if let Some(ref list) = comparisons {
            println!("\nOrientation Comparison:");
            println!(
                "  {:<13} {:>10} {:>10} {:>8} {:>8} {:>9} {:<6}",
                "ORIENTATION", "VM (MPa)", "Z-TENS", "SF_XY", "SF_Z", "DEFL mm", "STATE"
            );
            for r in list {
                println!(
                    "  {:<13} {:>10.2} {:>10.2} {:>7.2}× {:>7.2}× {:>9.4} {:<6}",
                    r.orientation.as_str(),
                    r.peak_von_mises_mpa,
                    r.peak_interlayer_tension_mpa,
                    r.safety_factor_xy,
                    r.safety_factor_z,
                    r.max_deflection_mm,
                    if r.passed { "PASS" } else { "FAIL" }
                );
            }
        }
        if let Some(ref tp) = toolpath_exact {
            println!(
                "\nToolpath-Exact Anisotropic H8 FEA ({} layers · {} roads · {} seams): {}",
                tp.sliced_layers,
                tp.exported_roads,
                tp.exported_seams,
                if tp.passed { "PASS" } else { "FAIL" }
            );
            println!(
                "  Stress:    peak {:.2} MPa · seam {:.2} MPa (SF_seam {:.2}× · SF_XY {:.2}× · SF_Z {:.2}×)",
                tp.result.peak_von_mises_mpa,
                tp.result.peak_seam_stress_mpa,
                tp.result.seam_safety_factor,
                tp.result.xy_safety_factor,
                tp.result.z_safety_factor
            );
        }
        if let Some(ref nl) = nonlinear {
            println!("\nNonlinear Solid Mechanics & Contact:\n  {}", nl.summary);
        }
        if let Some(ref w) = warp_rep {
            println!(
                "\nPrint Thermal Warpage ({:?}): max corner lift {:.3} mm ({})",
                w.material,
                w.max_corner_lift_mm,
                if w.warp_passed { "PASS" } else { "WARN/FAIL" }
            );
        }
        if let Some(ref g) = gradients_rep {
            println!("\nAdjoint Parametric Gradients:\n  {}", g.summary);
            for row in g.gradients.iter().take(5) {
                println!(
                    "  {:<14} dSF/dp={:+.4}  dMass/dp={:+.3} g  SF/g={:.3}  suggest {:+.2} {}",
                    row.param_name,
                    row.d_sf_dp,
                    row.d_mass_dp,
                    row.sf_per_gram,
                    row.suggested_delta,
                    row.unit
                );
            }
        }
        if let Some(ref tc) = thermal_cfd {
            let synthetic_note = if synthetic_thermal {
                " (synthetic test load — no heat decl in file)"
            } else {
                ""
            };
            println!(
                "\nThermal & LBM CFD [{} · {}]: {}{}",
                tc.compute_backend,
                tc.compute_adapter,
                if tc.passed { "PASS" } else { "FAIL" },
                synthetic_note
            );
            println!("  CHT: {}", tc.cht.summary);
            println!("  CFD: {}", tc.cfd.summary);
        }
        if let Some(ref m) = magnet_rep {
            println!(
                "\nMagnetostatics ({} on {}): {} (Hall 5 mT trigger @ {:.2} mm)",
                m.spec,
                m.target_face,
                m.pull.summary,
                m.hall_trigger_5mt_mm
            );
        }
        if let Some(ref mo) = modal_rep {
            println!("\nModal Vibration:\n  {}", mo.summary);
        }
        if let Some(ref dr) = drop_rep {
            println!("\n14-Orientation Drop Test:\n  {}", dr.summary);
        }
        if let Some(ref mc) = montecarlo_rep {
            println!("\nMonte Carlo Tolerance Stackup:\n  {}", mc.summary);
        }
        if let Some((path_str, bytes)) = rendered_info {
            println!(
                "\nRendered heatmap PNG: {path_str} ({width}×{height}, {bytes} bytes)"
            );
        }
    }

    match test_mode.as_deref() {
        Some("all") if !all_passed => 1,
        Some("xpbd") if !xpbd_passed => 1,
        Some("fea") if !fea_passed => 1,
        _ => 0,
    }
}

fn cmd_guide(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut format: Option<String> = None;
    let mut overrides = BTreeMap::new();
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!("usage: parts guide <file> [--format md|pdf] [--param k=v ...] [-o <path>]");
                return 0;
            }
            "--format" | "-f" => match take_val("--format", &mut i) {
                Ok(v) => format = Some(v.to_ascii_lowercase()),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for guide");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts guide <file> [--format md|pdf] [--param k=v ...] [-o <path>]");
        return 2;
    };

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "md".into());

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let fea_cfg = FeaConfig {
        material: FilamentKind::from_material_str(&doc.material),
        ..FeaConfig::default()
    };
    let fea = parts_sim::solve_h8_mesh_fea(&doc, &mesh, &fea_cfg);
    let orient = parts_fab::recommend_orientation(&mesh, &fea.stress_field.zones);
    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let guide = parts_fab::build_assembly_guide(&doc, &mesh, &fab, Some(&orient));

    match fmt.as_str() {
        "md" | "markdown" => {
            let md = parts_fab::export_guide_markdown(&guide);
            if let Some(ref out_p) = out_path {
                if let Err(e) = write_output_file(out_p, md.as_bytes()) {
                    eprintln!("error: {e}");
                    return 2;
                }
                println!(
                    "Wrote Assembly Guide (MD · {} steps · {} BOM items · {} bytes) -> {}",
                    guide.steps.len(),
                    guide.bom.len(),
                    md.len(),
                    out_p.display()
                );
            } else {
                print!("{md}");
            }
            0
        }
        "pdf" => {
            let pdf_bytes = parts_fab::export_guide_pdf(&guide, &mesh);
            let out_p = out_path.unwrap_or_else(|| {
                let stem = Path::new(&file)
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("model");
                PathBuf::from("exports").join(format!("{stem}-guide.pdf"))
            });
            if let Err(e) = write_output_file(&out_p, &pdf_bytes) {
                eprintln!("error: {e}");
                return 2;
            }
            println!(
                "Wrote Assembly Guide (PDF · {} steps · {} BOM items · {} bytes) -> {}",
                guide.steps.len(),
                guide.bom.len(),
                pdf_bytes.len(),
                out_p.display()
            );
            0
        }
        other => {
            eprintln!("error: unsupported guide format '{other}' (expected md|pdf)");
            2
        }
    }
}

// ============================================================================
// Phase 4 v1.0 CLI Subcommands: `cnc`, `fit`, `unfold`, `urdf`
// ============================================================================

pub(crate) fn parse_cnc_mode(raw: &str) -> Result<CncMachineMode, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "3axis" | "3-axis" | "3axis-top" => Ok(CncMachineMode::ThreeAxisTop),
        "3axis-flip" | "3-axis-flip" | "flip" => Ok(CncMachineMode::ThreeAxisFlip),
        "3plus2" | "3+2" | "indexed" => Ok(CncMachineMode::Indexed3Plus2),
        "5axis" | "5-axis" | "5axis-continuous" => Ok(CncMachineMode::FiveAxisContinuous),
        other => Err(format!(
            "unknown --mode '{other}' (expected 3axis|3axis-flip|3plus2|5axis)"
        )),
    }
}

pub(crate) fn parse_cnc_material(raw: &str) -> Result<CncMaterial, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "al6061" | "6061" | "6061-t6" | "aluminum" => Ok(CncMaterial::Aluminum6061),
        "al7075" | "7075" | "7075-t6" => Ok(CncMaterial::Aluminum7075),
        "ss304" | "304" | "stainless" | "stainless304" => Ok(CncMaterial::Stainless304),
        "steel1018" | "1018" | "steel" | "mild-steel" => Ok(CncMaterial::MildSteel1018),
        "brass360" | "360" | "brass" => Ok(CncMaterial::Brass360),
        "delrin" | "acetal" | "pom" => Ok(CncMaterial::DelrinAcetal),
        other => Err(format!(
            "unknown --material '{other}' (expected al6061|al7075|ss304|steel1018|brass360|delrin)"
        )),
    }
}

pub(crate) fn parse_sheet_material(raw: &str) -> Result<SheetMaterial, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "al5052" | "5052" | "5052-h32" | "al" | "aluminum" | "aluminium" => {
            Ok(SheetMaterial::Al5052H32)
        }
        "al6061" | "6061" | "6061-t6" => Ok(SheetMaterial::Al6061T6),
        "steel" | "steel1008" | "1008" | "1018" | "mild-steel" => Ok(SheetMaterial::MildSteel1008),
        "ss304" | "304" | "stainless" | "ss" => Ok(SheetMaterial::Stainless304),
        "brass" | "brass260" | "260" => Ok(SheetMaterial::Brass260),
        "copper" | "cu110" | "110" | "cu" => Ok(SheetMaterial::Copper110),
        other => Err(format!(
            "unknown --material '{other}' (expected al5052|al6061|steel|ss304|brass|copper)"
        )),
    }
}

pub(crate) fn parse_cnc_fit_arg(raw: &str) -> Result<(String, f64, String), String> {
    let parts: Vec<&str> = raw.split(':').collect();
    if parts.len() != 3 {
        return Err(format!(
            "invalid --fit '{raw}' (expected <face:diam_mm:spec>, e.g. cnc_base.bearing_bore:20.0:H7/g6)"
        ));
    }
    let face = parts[0].trim();
    let diam: f64 = parts[1]
        .trim()
        .parse()
        .map_err(|_| format!("invalid diameter in --fit '{raw}'"))?;
    let spec = parts[2].trim();
    if face.is_empty() || spec.is_empty() || !diam.is_finite() || diam <= 0.0 {
        return Err(format!("invalid --fit '{raw}'"));
    }
    Ok((face.to_string(), diam, spec.to_string()))
}

fn cmd_cnc(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut mode_opt: Option<CncMachineMode> = None;
    let mut material = CncMaterial::Aluminum6061;
    let mut tool_d_mm: f32 = 3.0;
    let mut fits: Vec<(String, f64, String)> = Vec::new();
    let mut overrides = BTreeMap::new();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts cnc <file> [--mode 3axis|3axis-flip|3plus2|5axis] [--material al6061|al7075|ss304|steel1018|brass360|delrin] [--tool-d <mm>] [--fit <face:diam:spec> ...] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--mode" => match take_val("--mode", &mut i).and_then(|v| parse_cnc_mode(&v)) {
                Ok(m) => mode_opt = Some(m),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--material" => {
                match take_val("--material", &mut i).and_then(|v| parse_cnc_material(&v)) {
                    Ok(m) => material = m,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--tool-d" => match take_val("--tool-d", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(d) if d.is_finite() && d > 0.2 => tool_d_mm = d,
                    _ => {
                        eprintln!("error: invalid --tool-d '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--fit" => match take_val("--fit", &mut i).and_then(|v| parse_cnc_fit_arg(&v)) {
                Ok(f) => fits.push(f),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for cnc");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts cnc <file> [--mode 3axis|3axis-flip|3plus2|5axis] [--material al6061|al7075|ss304|steel1018|brass360|delrin] [--tool-d <mm>] [--fit <face:diam:spec> ...] [--param k=v ...] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    if fits.is_empty() && matches!(doc.model_kind, ModelKind::ServoBracket) {
        fits.push(("cnc_base.bearing_bore".into(), 20.0, "H7/g6".into()));
    }
    let mode = mode_opt.unwrap_or(if matches!(doc.model_kind, ModelKind::ServoBracket) {
        CncMachineMode::Indexed3Plus2
    } else {
        CncMachineMode::ThreeAxisTop
    });

    let cfg = CncDfmConfig {
        mode,
        material,
        min_tool_diameter_mm: tool_d_mm,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: fits,
    };
    let report = parts_proof::evaluate_cnc_dfm(&doc, &mesh, &cfg);

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "passed": report.passed,
            "mode": report.mode.as_str(),
            "material": material.as_str(),
            "min_tool_diameter_mm": tool_d_mm,
            "recommended_setups": report.recommended_setups,
            "accessible_face_pct": report.accessible_face_pct,
            "undercut_faces": report.undercut_faces,
            "min_internal_radius_mm": report.min_internal_radius_mm,
            "max_pocket_ld_ratio": report.max_pocket_ld_ratio,
            "min_wall_mm": report.min_wall_mm,
            "iso286_results": report.iso286_results,
            "findings": report.findings,
            "checks": report.checks,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize CNC DFM report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "CNC DFM: {}  [{} · {} · min Ø{tool_d_mm:.1} mm]",
            doc.title,
            report.mode.as_str(),
            material.as_str()
        );
        println!("{}", "-".repeat(88));
        println!(
            "  Status:       {}  ({:.1}% accessible · setups: [{}])",
            if report.passed { "PASS" } else { "FAIL" },
            report.accessible_face_pct,
            report.recommended_setups.join(", ")
        );
        println!(
            "  Walls/Reach:  min wall {:.2} mm (limit ≥ {:.2} mm) · max pocket L/D {:.2}",
            report.min_wall_mm,
            material.min_wall_mm(),
            report.max_pocket_ld_ratio
        );
        if let Some(r_min) = report.min_internal_radius_mm {
            println!("  Min Corner R: {r_min:.2} mm");
        }
        for fit in &report.iso286_results {
            println!("  ISO 286 Fit:  {}", fit.summary);
        }
        for f in &report.findings {
            let tag = match f.severity {
                Severity::Pass => "PASS",
                Severity::Warn => "WARN",
                Severity::Fail => "FAIL",
            };
            println!("  [{tag}] {}: {}", f.measured, f.detail);
        }
    }

    if report.passed { 0 } else { 1 }
}

fn cmd_fit(args: &[String]) -> i32 {
    let mut positional: Vec<String> = Vec::new();
    let mut hole_mm: Option<f64> = None;
    let mut shaft_mm: Option<f64> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!("usage: parts fit <nominal_mm> <spec> [--hole <mm>] [--shaft <mm>] [--json]");
                return 0;
            }
            "--hole" => match take_val("--hole", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(d) if d.is_finite() && d > 0.0 => hole_mm = Some(d),
                    _ => {
                        eprintln!("error: invalid --hole '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--shaft" => match take_val("--shaft", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(d) if d.is_finite() && d > 0.0 => shaft_mm = Some(d),
                    _ => {
                        eprintln!("error: invalid --shaft '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for fit");
                return 2;
            }
            pos => {
                positional.push(pos.to_string());
                i += 1;
            }
        }
    }

    if positional.len() < 2 {
        eprintln!("usage: parts fit <nominal_mm> <spec> [--hole <mm>] [--shaft <mm>] [--json]");
        return 2;
    }

    let nominal_mm: f64 = match positional[0].parse() {
        Ok(v) if v > 0.0 => v,
        _ => {
            eprintln!("error: invalid nominal diameter '{}'", positional[0]);
            return 2;
        }
    };
    let spec_str = &positional[1];
    let spec = match parts_proof::parse_iso286_fit(spec_str) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };
    let fit = match parts_proof::evaluate_iso286_fit(nominal_mm, &spec) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let machined_check = if hole_mm.is_some() || shaft_mm.is_some() {
        let h = hole_mm.unwrap_or(0.5 * (fit.hole.min_mm + fit.hole.max_mm));
        let s = shaft_mm.unwrap_or(0.5 * (fit.shaft.min_mm + fit.shaft.max_mm));
        Some(parts_proof::check_machined_fit(nominal_mm, spec_str, h, s))
    } else {
        None
    };

    let passed = machined_check
        .as_ref()
        .is_none_or(|c| c.severity == Severity::Pass);

    if json {
        let payload = serde_json::json!({
            "nominal_mm": fit.nominal_mm,
            "spec": fit.spec.to_string(),
            "fit_class": fit.fit_class.as_str(),
            "hole": {
                "zone": fit.spec.hole.to_string(),
                "upper_dev_um": fit.hole.upper_dev_um,
                "lower_dev_um": fit.hole.lower_dev_um,
                "min_mm": fit.hole.min_mm,
                "max_mm": fit.hole.max_mm,
            },
            "shaft": {
                "zone": fit.spec.shaft.to_string(),
                "upper_dev_um": fit.shaft.upper_dev_um,
                "lower_dev_um": fit.shaft.lower_dev_um,
                "min_mm": fit.shaft.min_mm,
                "max_mm": fit.shaft.max_mm,
            },
            "min_clearance_um": fit.min_clearance_um,
            "max_clearance_um": fit.max_clearance_um,
            "summary": fit.summary,
            "machined_check": machined_check,
            "passed": passed,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize ISO 286 fit: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "ISO 286-2 Fit: Ø{:.2} {}  ({})",
            fit.nominal_mm, fit.spec, fit.fit_class
        );
        println!(
            "  Hole  {:<4}: [{:+.1}, {:+.1} µm]  ->  Ø{:.4} .. Ø{:.4} mm",
            fit.spec.hole,
            fit.hole.lower_dev_um,
            fit.hole.upper_dev_um,
            fit.hole.min_mm,
            fit.hole.max_mm
        );
        println!(
            "  Shaft {:<4}: [{:+.1}, {:+.1} µm]  ->  Ø{:.4} .. Ø{:.4} mm",
            fit.spec.shaft,
            fit.shaft.lower_dev_um,
            fit.shaft.upper_dev_um,
            fit.shaft.min_mm,
            fit.shaft.max_mm
        );
        println!(
            "  Clearance : [{:+.1}, {:+.1} µm]  ({:+.4} .. {:+.4} mm)",
            fit.min_clearance_um,
            fit.max_clearance_um,
            fit.min_clearance_um * 1e-3,
            fit.max_clearance_um * 1e-3
        );
        if let Some(ref chk) = machined_check {
            println!(
                "  Measured  : [{}] {}",
                if chk.severity == Severity::Pass {
                    "PASS"
                } else {
                    "FAIL"
                },
                chk.detail
            );
        }
    }

    if passed { 0 } else { 1 }
}

fn cmd_unfold(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut material_opt: Option<SheetMaterial> = None;
    let mut thickness_opt: Option<f64> = None;
    let mut k_opt: Option<f64> = None;
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts unfold <file> [--material al5052|al6061|steel|ss304|brass|copper] [--thickness <mm>] [--k <factor>] [--format dxf|pdf|both] [--param k=v ...] [-o <path>] [--json]"
                );
                return 0;
            }
            "--material" => {
                match take_val("--material", &mut i).and_then(|v| parse_sheet_material(&v)) {
                    Ok(m) => material_opt = Some(m),
                    Err(e) => {
                        eprintln!("error: {e}");
                        return 2;
                    }
                }
            }
            "--thickness" => match take_val("--thickness", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(t) if t.is_finite() && t > 0.1 => thickness_opt = Some(t),
                    _ => {
                        eprintln!("error: invalid --thickness '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--k" => match take_val("--k", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(k) if k.is_finite() && (0.1..=0.9).contains(&k) => k_opt = Some(k),
                    _ => {
                        eprintln!("error: invalid --k '{v}' (expected 0.1..0.9)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--format" | "-f" => match take_val("--format", &mut i) {
                Ok(v) => {
                    let low = v.to_ascii_lowercase();
                    if !matches!(low.as_str(), "dxf" | "pdf" | "both") {
                        eprintln!("error: unknown --format '{v}' (expected dxf|pdf|both)");
                        return 2;
                    }
                    format = Some(low);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for unfold");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts unfold <file> [--material al5052|al6061|steel|ss304|brass|copper] [--thickness <mm>] [--k <factor>] [--format dxf|pdf|both] [--param k=v ...] [-o <path>] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let mut effective = doc.current_params();
    for (k, v) in &overrides {
        effective.insert(k.clone(), *v);
    }

    let mut spec = sheet_spec_for_doc(&doc, stem, &mesh, &effective);
    if let Some(m) = material_opt {
        spec.material = m;
    }
    if let Some(t) = thickness_opt {
        spec.thickness_mm = t;
    }
    if let Some(k) = k_opt {
        spec.k_factor_override = Some(k);
    }

    let report = parts_fab::unfold_sheet_metal(&spec);
    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
                .filter(|s| matches!(s.as_str(), "dxf" | "pdf"))
        })
        .unwrap_or_else(|| "both".into());

    let (dxf_path, pdf_path) = match fmt.as_str() {
        "dxf" => {
            let p = out_path.unwrap_or_else(|| {
                std::env::temp_dir().join(format!("parts_unfold_{stem}.dxf"))
            });
            if let Err(e) = parts_fab::write_flat_pattern_dxf(&report, &p) {
                eprintln!("error: failed to write DXF: {e}");
                return 2;
            }
            (Some(p), None)
        }
        "pdf" => {
            let p = out_path.unwrap_or_else(|| {
                std::env::temp_dir().join(format!("parts_unfold_{stem}_1to1.pdf"))
            });
            if let Err(e) = parts_fab::write_cut_template_pdf(&report, &p) {
                eprintln!("error: failed to write 1:1 PDF: {e}");
                return 2;
            }
            (None, Some(p))
        }
        _ => {
            let (dp, pp) = match out_path {
                Some(ref base) if base.is_dir() => (
                    base.join(format!("{stem}-flat.dxf")),
                    base.join(format!("{stem}-cut-1to1.pdf")),
                ),
                Some(ref base) => (base.with_extension("dxf"), base.with_extension("pdf")),
                None => (
                    std::env::temp_dir().join(format!("parts_unfold_{stem}.dxf")),
                    std::env::temp_dir().join(format!("parts_unfold_{stem}_1to1.pdf")),
                ),
            };
            if let Err(e) = parts_fab::write_flat_pattern_dxf(&report, &dp) {
                eprintln!("error: failed to write DXF: {e}");
                return 2;
            }
            if let Err(e) = parts_fab::write_cut_template_pdf(&report, &pp) {
                eprintln!("error: failed to write 1:1 PDF: {e}");
                return 2;
            }
            (Some(dp), Some(pp))
        }
    };

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "dfm_passed": report.dfm_passed,
            "material": report.material.name(),
            "thickness_mm": report.thickness_mm,
            "k_factor": report.k_factor,
            "flat_width_mm": report.flat_width_mm,
            "flat_length_mm": report.flat_length_mm,
            "flat_area_mm2": report.flat_area_mm2,
            "mass_g": report.mass_g,
            "bend_count": report.bend_lines.len(),
            "hole_count": report.holes.len(),
            "bend_lines": report.bend_lines,
            "holes": report.holes,
            "dfm_findings": report.findings,
            "dxf_path": dxf_path.as_ref().map(|p| p.display().to_string()),
            "pdf_path": pdf_path.as_ref().map(|p| p.display().to_string()),
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize unfold report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Sheet Unfold: {}  [{} · T={:.2} mm · K={:.2}]",
            doc.title,
            report.material.name(),
            report.thickness_mm,
            report.k_factor
        );
        println!("{}", "-".repeat(88));
        println!(
            "  DFM Status:   {}  ({} bends · {} holes · {:.1} g)",
            if report.dfm_passed { "PASS" } else { "FAIL" },
            report.bend_lines.len(),
            report.holes.len(),
            report.mass_g
        );
        println!(
            "  Flat Blank:   {:.2} × {:.2} mm  ({:.1} mm²)",
            report.flat_width_mm, report.flat_length_mm, report.flat_area_mm2
        );
        for b in &report.bend_lines {
            println!(
                "  Bend {:<14}: {} {:.0}° R{:.2} mm · BA={:.3} mm · BD={:.3} mm",
                b.flange_name,
                b.direction.as_str(),
                b.angle_deg,
                b.inner_radius_mm,
                b.bend_allowance_mm,
                b.bend_deduction_mm
            );
        }
        for f in &report.findings {
            println!("  [{}] {}: {}", f.severity.as_str(), f.code, f.message);
        }
        if let Some(ref dp) = dxf_path {
            println!("  DXF Output:   {}", dp.display());
        }
        if let Some(ref pp) = pdf_path {
            println!("  1:1 PDF:      {}", pp.display());
        }
    }

    if report.dfm_passed { 0 } else { 1 }
}

fn cmd_urdf(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut out_dir: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!("usage: parts urdf <file> [--param k=v ...] [-o <dir>] [--json]");
                return 0;
            }
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_dir = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for urdf");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts urdf <file> [--param k=v ...] [-o <dir>] [--json]");
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");

    let out_dir = out_dir.unwrap_or_else(|| {
        std::env::temp_dir().join(format!("parts_urdf_{stem}"))
    });
    let joints = urdf_joints_for_doc(&doc, stem, &mesh);
    let bundle = match parts_fab::write_urdf_bundle(&out_dir, stem, &mesh, &joints) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("error: URDF export failed: {e}");
            return 1;
        }
    };

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "valid": true,
            "out_dir": out_dir.display().to_string(),
            "urdf_path": bundle.urdf_path.display().to_string(),
            "assembly_3mf_path": bundle.assembly_3mf_path.display().to_string(),
            "mesh_stl_paths": bundle.mesh_stl_paths.iter().map(|p| p.display().to_string()).collect::<Vec<_>>(),
            "validation": bundle.validation,
            "joints": joints,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize URDF report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "URDF Bundle: {}  [robot: {} · root: {}]",
            doc.title, bundle.validation.robot_name, bundle.validation.root_link
        );
        println!(
            "  Links/Joints: {} links · {} joints (rev={}, cont={}, pris={}, fixed={})",
            bundle.validation.link_count,
            bundle.validation.joint_count,
            bundle.validation.revolute_joints,
            bundle.validation.continuous_joints,
            bundle.validation.prismatic_joints,
            bundle.validation.fixed_joints
        );
        println!(
            "  Total Mass:   {:.4} kg ({:.1} g)",
            bundle.validation.total_mass_kg,
            bundle.validation.total_mass_kg * 1000.0
        );
        println!("  URDF File:    {}", bundle.urdf_path.display());
        println!(
            "  Link STLs:    {} files under {}/meshes/",
            bundle.mesh_stl_paths.len(),
            out_dir.display()
        );
    }

    0
}

fn cmd_optimize(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut vol_frac: f64 = 0.45;
    let mut mfg_filter = MfgFilter::PrintOverhang {
        max_angle_deg: 45.0,
    };
    let mut overrides = BTreeMap::new();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts optimize <file> [--vol-frac 0.45] [--overhang 45|--cnc-3axis|--free] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--vol-frac" => match take_val("--vol-frac", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(vf) if vf.is_finite() && vf > 0.1 && vf <= 0.95 => vol_frac = vf,
                    _ => {
                        eprintln!("error: invalid --vol-frac '{v}' (expected 0.15..0.90)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--overhang" => match take_val("--overhang", &mut i) {
                Ok(v) => match v.parse::<f64>() {
                    Ok(deg) if deg.is_finite() && (15.0..=80.0).contains(&deg) => {
                        mfg_filter = MfgFilter::PrintOverhang { max_angle_deg: deg };
                    }
                    _ => {
                        eprintln!("error: invalid --overhang '{v}' (expected angle in 15..80 deg)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--cnc-3axis" => {
                mfg_filter = MfgFilter::CncThreeAxisTop;
                i += 1;
            }
            "--free" => {
                mfg_filter = MfgFilter::None;
                i += 1;
            }
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for optimize");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts optimize <file> [--vol-frac 0.45] [--overhang 45|--cnc-3axis|--free] [--param k=v ...] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let rep = parts_sim::optimize_part_for_doc(&doc, &mesh, vol_frac, mfg_filter);

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "mfg_filter": rep.mfg_filter_name,
            "nx": rep.nx,
            "ny": rep.ny,
            "nz": rep.nz,
            "initial_compliance": rep.initial_compliance,
            "final_compliance": rep.final_compliance,
            "compliance_reduction_pct": rep.compliance_reduction_pct,
            "target_vol_frac": vol_frac,
            "achieved_vol_frac": rep.achieved_vol_frac,
            "overhang_violation_pct": rep.overhang_violation_pct,
            "iterations": rep.iterations,
            "graded_infill_count": rep.graded_infill.len(),
            "recommended_rib_params": rep.recommended_rib_params,
            "passed": rep.passed,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize optimize report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "SIMP Topology Optimization: {} [{} · {}×{}×{}]",
            doc.title, rep.mfg_filter_name, rep.nx, rep.ny, rep.nz
        );
        println!(
            "  Compliance:    {:.2} -> {:.2} ({:.1}% reduction in {} iters)",
            rep.initial_compliance, rep.final_compliance, rep.compliance_reduction_pct, rep.iterations
        );
        println!(
            "  Volume Frac:   {:.3} (target {:.3}) · Overhang violations: {:.1}%",
            rep.achieved_vol_frac, vol_frac, rep.overhang_violation_pct
        );
        println!("  Graded Infill: {} active cells", rep.graded_infill.len());
        if !rep.recommended_rib_params.is_empty() {
            println!("  Parametric Rib Recommendations:");
            for hint in &rep.recommended_rib_params {
                println!("    - {hint}");
            }
        }
        println!("  Status:        {}", if rep.passed { "PASS" } else { "FAIL" });
    }

    if rep.passed { 0 } else { 1 }
}

fn cmd_calibrate_strength(args: &[String]) -> i32 {
    let Some(sub) = args.first().map(String::as_str) else {
        eprintln!(
            "usage:\n  parts calibrate strength generate [--format step|3mf] [-o <path>]\n  parts calibrate strength record --printer <p> --material <m> --xy-n <F> --z-n <F> [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]"
        );
        return 2;
    };
    match sub {
        "-h" | "--help" => {
            println!(
                "usage:\n  parts calibrate strength generate [--format step|3mf] [-o <path>]\n  parts calibrate strength record --printer <p> --material <m> --xy-n <F> --z-n <F> [--xy-def <mm>] [--z-def <mm>] [--json] [-o <spool.toml>]"
            );
            0
        }
        "generate" => cmd_calibrate_strength_generate(&args[1..]),
        "record" => cmd_calibrate_strength_record(&args[1..]),
        other => {
            eprintln!(
                "error: unknown calibrate strength subcommand '{other}' (expected generate|record)"
            );
            2
        }
    }
}

fn cmd_calibrate_strength_generate(args: &[String]) -> i32 {
    let mut format: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };
        match flag {
            "--format" | "-f" => match take_val("--format", &mut i) {
                Ok(v) => format = Some(v.to_ascii_lowercase()),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            other => {
                eprintln!("error: unknown option '{other}' for calibrate strength generate");
                return 2;
            }
        }
    }

    let fmt = format
        .or_else(|| {
            out_path
                .as_ref()
                .and_then(|p| p.extension())
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
        })
        .unwrap_or_else(|| "step".into());
    let out_path = out_path.unwrap_or_else(|| {
        PathBuf::from("exports").join(format!("strength-coupons.{fmt}"))
    });
    if let Some(parent) = out_path.parent()
        && !parent.as_os_str().is_empty()
        && let Err(e) = std::fs::create_dir_all(parent)
    {
        eprintln!("error: failed to create output dir: {e}");
        return 2;
    }

    let spec = StrengthCouponSpec::default();
    let res = match fmt.as_str() {
        "step" | "stp" => {
            let solids = parts_proof::build_strength_coupon_brep(&spec);
            parts_geom::export_brep_step(&solids, &out_path)
        }
        "3mf" | "stl" => {
            let mesh = parts_proof::build_strength_coupon_scene(&spec);
            export_mesh_to_path(&mesh, &fmt, &out_path)
        }
        other => Err(format!(
            "unsupported strength coupon format '{other}' (expected step|3mf|stl)"
        )),
    };
    if let Err(e) = res {
        eprintln!("error: {e}");
        return 2;
    }
    println!(
        "Generated 3-point bend strength coupons (XY flat + Z upright, span {:.0}×{:.0}×{:.1} mm, {}) -> {}",
        spec.span_mm,
        spec.width_mm,
        spec.thickness_mm,
        fmt.to_ascii_uppercase(),
        out_path.display()
    );
    0
}

fn cmd_calibrate_strength_record(args: &[String]) -> i32 {
    let mut printer = "Bambu Lab P1S".to_string();
    let mut material = "PETG".to_string();
    let mut spool_id = "spool-01".to_string();
    let mut nozzle_mm = 0.4_f64;
    let mut layer_mm = 0.20_f64;
    let mut temp_c = 240.0_f64;
    let mut date = "2026-12-28".to_string();
    let mut xy_n: Option<f64> = None;
    let mut z_n: Option<f64> = None;
    let mut xy_def: Option<f64> = None;
    let mut z_def: Option<f64> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };
        let parse_pos = |flag_name: &str, v: &str| -> Result<f64, String> {
            match v.parse::<f64>() {
                Ok(n) if n.is_finite() && n > 0.0 => Ok(n),
                _ => Err(format!("invalid {flag_name} '{v}' (expected positive float)")),
            }
        };

        match flag {
            "--printer" => match take_val("--printer", &mut i) {
                Ok(v) => printer = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--material" => match take_val("--material", &mut i) {
                Ok(v) => material = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--spool" => match take_val("--spool", &mut i) {
                Ok(v) => spool_id = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--nozzle" => match take_val("--nozzle", &mut i).and_then(|v| parse_pos("--nozzle", &v)) {
                Ok(v) => nozzle_mm = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--layer" => match take_val("--layer", &mut i).and_then(|v| parse_pos("--layer", &v)) {
                Ok(v) => layer_mm = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--temp" => match take_val("--temp", &mut i).and_then(|v| parse_pos("--temp", &v)) {
                Ok(v) => temp_c = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--date" => match take_val("--date", &mut i) {
                Ok(v) => date = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--xy-n" => match take_val("--xy-n", &mut i).and_then(|v| parse_pos("--xy-n", &v)) {
                Ok(v) => xy_n = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--z-n" => match take_val("--z-n", &mut i).and_then(|v| parse_pos("--z-n", &v)) {
                Ok(v) => z_n = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--xy-def" => match take_val("--xy-def", &mut i).and_then(|v| parse_pos("--xy-def", &v)) {
                Ok(v) => xy_def = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--z-def" => match take_val("--z-def", &mut i).and_then(|v| parse_pos("--z-def", &v)) {
                Ok(v) => z_def = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            other => {
                eprintln!("error: unknown option '{other}' for calibrate strength record");
                return 2;
            }
        }
    }

    let (Some(xy_break_n), Some(z_break_n)) = (xy_n, z_n) else {
        eprintln!(
            "error: --xy-n <F> and --z-n <F> are required for `parts calibrate strength record`"
        );
        return 2;
    };

    let meas = SpoolStrengthMeasurement {
        printer,
        material,
        spool_id,
        nozzle_mm,
        layer_mm,
        temp_c,
        measured_date: date,
        xy_break_n,
        z_break_n,
        xy_deflection_mm: xy_def,
        z_deflection_mm: z_def,
        coupon: StrengthCouponSpec::default(),
    };
    let cal = match parts_proof::fit_spool_strength(&meas) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    if let Some(ref out_p) = out_path
        && let Err(e) = parts_proof::save_strength_calibration(&cal, out_p)
    {
        eprintln!("error: {e}");
        return 2;
    }

    if json {
        match serde_json::to_string_pretty(&cal) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Fitted Spool Strength Calibration [{} · {} · {}]",
            cal.printer, cal.material, cal.spool_id
        );
        println!(
            "  3-Pt Bend:  XY {:.1} N -> σ_xy = {:.2} MPa · Z {:.1} N -> σ_z = {:.2} MPa",
            cal.xy_break_n, cal.yield_xy_mpa, cal.z_break_n, cal.yield_z_mpa
        );
        println!(
            "  Modulus:    E_xy = {:.0} MPa · E_z = {:.0} MPa · z/xy ratio = {:.3}",
            cal.e_xy_mpa, cal.e_z_mpa, cal.anisotropy_ratio_z_over_xy
        );
        for w in &cal.warnings {
            println!("  Warning:    {w}");
        }
        if let Some(ref out_p) = out_path {
            println!("  Saved:      {}", out_p.display());
        }
    }

    0
}

pub(crate) fn caliper_kind_str(kind: CaliperKind) -> &'static str {
    match kind {
        CaliperKind::PlaneToPlane => "plane_to_plane",
        CaliperKind::CylinderToCylinder => "cylinder_to_cylinder",
        CaliperKind::CylinderToPlane => "cylinder_to_plane",
        CaliperKind::SurfaceToSurface => "surface_to_surface",
    }
}

pub(crate) fn caliper_measurement_json(m: &CaliperMeasurement) -> serde_json::Value {
    serde_json::json!({
        "face_id_a": m.face_id_a,
        "face_id_b": m.face_id_b,
        "face_a": m.face_a,
        "face_b": m.face_b,
        "kind": caliper_kind_str(m.kind),
        "point_a": [m.point_a.x, m.point_a.y, m.point_a.z],
        "point_b": [m.point_b.x, m.point_b.y, m.point_b.z],
        "primary_mm": m.primary_mm,
        "primary_label": m.primary_label,
        "angle_deg": m.angle_deg,
        "coaxiality_mm": m.coaxiality_mm,
        "bore_diameters_mm": m.bore_diameters_mm.map(|(a, b)| [a, b]),
        "wall_clearance_mm": m.wall_clearance_mm,
        "delta_xyz_mm": m.delta_xyz_mm,
        "min_surface_gap_mm": m.min_surface_gap_mm,
        "summary": m.summary,
        "agent_snippet": m.agent_snippet,
    })
}

fn cmd_drawing(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut paper = DrawingPaperSize::A3Landscape;
    let mut projection = ProjectionAngle::ThirdAngle;
    let mut rev = "A".to_string();
    let mut include_hidden_lines = true;
    let mut overrides = BTreeMap::new();
    let mut out_path: Option<PathBuf> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts drawing <file> [--paper a3|a4] [--projection third|first] [--rev A] [--no-hidden] [--param k=v ...] [-o <sheet.pdf>] [--json]"
                );
                return 0;
            }
            "--paper" => match take_val("--paper", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "a3" | "a3-landscape" => paper = DrawingPaperSize::A3Landscape,
                    "a4" | "a4-landscape" => paper = DrawingPaperSize::A4Landscape,
                    other => {
                        eprintln!("error: unknown --paper '{other}' (expected a3|a4)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--projection" => match take_val("--projection", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "third" | "third-angle" | "asme" => projection = ProjectionAngle::ThirdAngle,
                    "first" | "first-angle" | "iso" => projection = ProjectionAngle::FirstAngle,
                    other => {
                        eprintln!("error: unknown --projection '{other}' (expected third|first)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--rev" => match take_val("--rev", &mut i) {
                Ok(v) => rev = v,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--no-hidden" => {
                include_hidden_lines = false;
                i += 1;
            }
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for drawing");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts drawing <file> [--paper a3|a4] [--projection third|first] [--rev A] [--no-hidden] [--param k=v ...] [-o <sheet.pdf>] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let stem = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model");
    let out_p = out_path.unwrap_or_else(|| PathBuf::from("exports").join(format!("{stem}-drawing.pdf")));
    let fab = parts_fab::plan_build(&doc, &mesh, 0.5);
    let opts = DrawingOptions {
        paper,
        projection,
        revision: rev.clone(),
        include_hidden_lines,
        ..DrawingOptions::default()
    };

    let report = match parts_fab::write_engineering_drawing_pdf(&out_p, &doc, &mesh, &fab, &opts) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };
    let kb = (report.pdf_bytes as f64 / 1024.0).max(0.1);

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "out": out_p.display().to_string(),
            "paper": paper.code(),
            "projection": projection.label(),
            "revision": rev,
            "include_hidden_lines": include_hidden_lines,
            "scale_label": report.scale_label,
            "scale_ratio": report.scale_ratio,
            "visible_edges": report.visible_edges,
            "hidden_edges": report.hidden_edges,
            "outer_dims_mm": report.outer_dims_mm,
            "bore_callouts": report.bore_callouts,
            "datum_count": report.datum_count,
            "bom_rows": report.bom_rows,
            "pdf_bytes": report.pdf_bytes,
            "pdf_kb": (kb * 10.0).round() / 10.0,
            "report": report,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize drawing report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Engineering Shop Drawing: {} [{} · {} · Rev {} · Scale {}]",
            doc.title,
            paper.code(),
            projection.label(),
            rev,
            report.scale_label
        );
        println!(
            "  Envelope:     {:.1} × {:.1} × {:.1} mm",
            report.outer_dims_mm[0], report.outer_dims_mm[1], report.outer_dims_mm[2]
        );
        println!(
            "  HLR Edges:    {} visible · {} hidden",
            report.visible_edges, report.hidden_edges
        );
        println!(
            "  Annotations:  {} bore callout(s) · {} datum(s) · {} BOM row(s)",
            report.bore_callouts.len(),
            report.datum_count,
            report.bom_rows
        );
        if !report.bore_callouts.is_empty() {
            println!("  Bores:        {}", report.bore_callouts.join(" | "));
        }
        println!("  Saved PDF:    {} ({kb:.1} KB)", out_p.display());
    }

    0
}

fn cmd_measure(args: &[String]) -> i32 {
    let mut positional: Vec<String> = Vec::new();
    let mut overrides = BTreeMap::new();
    let mut quad = false;
    let mut preset = ViewPreset::Iso;
    let mut theme = ThemePreset::Graphite;
    let mut width: u32 = 1280;
    let mut height: u32 = 840;
    let mut latch_deg: f32 = 0.0;
    let mut out_path: Option<PathBuf> = None;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts measure <file> <face_a> <face_b> [--param k=v ...] [--views iso|quad|front|right|top] [--theme <preset>] [-o <measure.png>] [--json]"
                );
                return 0;
            }
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--views" => match take_val("--views", &mut i) {
                Ok(v) => match v.to_ascii_lowercase().as_str() {
                    "quad" => quad = true,
                    "iso" => {
                        quad = false;
                        preset = ViewPreset::Iso;
                    }
                    "front" => {
                        quad = false;
                        preset = ViewPreset::Front;
                    }
                    "right" => {
                        quad = false;
                        preset = ViewPreset::Right;
                    }
                    "top" => {
                        quad = false;
                        preset = ViewPreset::Top;
                    }
                    other => {
                        eprintln!("error: unknown --views '{other}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--theme" => match take_val("--theme", &mut i) {
                Ok(v) => {
                    let Some(p) = ThemePreset::from_str_name(&v) else {
                        eprintln!("error: unknown theme '{v}'");
                        return 2;
                    };
                    theme = p;
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--width" => match take_val("--width", &mut i) {
                Ok(v) => match v.parse::<u32>() {
                    Ok(n) => width = n.clamp(128, 4096),
                    Err(_) => {
                        eprintln!("error: --width requires an integer");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--height" => match take_val("--height", &mut i) {
                Ok(v) => match v.parse::<u32>() {
                    Ok(n) => height = n.clamp(128, 4096),
                    Err(_) => {
                        eprintln!("error: --height requires an integer");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--latch" => match take_val("--latch", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(d) if d.is_finite() => latch_deg = d.clamp(0.0, 115.0),
                    _ => {
                        eprintln!("error: invalid --latch '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for measure");
                return 2;
            }
            pos => {
                positional.push(pos.to_string());
                i += 1;
            }
        }
    }

    if positional.len() < 3 {
        eprintln!(
            "usage: parts measure <file> <face_a> <face_b> [--param k=v ...] [--views iso|quad|front|right|top] [--theme <preset>] [-o <measure.png>] [--json]"
        );
        return 2;
    }
    let file = &positional[0];
    let face_a = &positional[1];
    let face_b = &positional[2];

    let (doc, mesh, _) = match load_model_for_cli_at(file, &overrides, latch_deg) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let m = match parts_view::measure_face_paths(&mesh, face_a, face_b) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("error: #REF! {e}");
            return 1;
        }
    };

    let (rendered_out, rendered_bytes) = if let Some(ref out_p) = out_path {
        let pal = theme.resolve();
        let (bg, grid, edge, accent) = pal.to_viewport_colors();
        let opts = HeadlessRenderOpts {
            width,
            height,
            quad,
            preset,
            bg_color: bg,
            grid_color: grid,
            edge_color: edge,
            accent_color: accent,
            ..HeadlessRenderOpts::default()
        }
        .with_caliper(m.clone());
        let png = match parts_view::render_mesh_png(&mesh, &opts) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("error: caliper render failed: {e}");
                return 2;
            }
        };
        if let Err(e) = write_output_file(out_p, &png) {
            eprintln!("error: {e}");
            return 2;
        }
        (Some(out_p.display().to_string()), Some(png.len()))
    } else {
        (None, None)
    };

    if json {
        let mut payload = caliper_measurement_json(&m);
        if let Some(obj) = payload.as_object_mut() {
            obj.insert("file".into(), serde_json::json!(file));
            obj.insert("title".into(), serde_json::json!(doc.title));
            obj.insert("out".into(), serde_json::json!(rendered_out));
            obj.insert("bytes".into(), serde_json::json!(rendered_bytes));
        }
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize measurement: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "3D Caliper: {} — {} ↔ {} [{}]",
            doc.title,
            m.face_a,
            m.face_b,
            caliper_kind_str(m.kind)
        );
        println!("  {:<18} {:.3} mm", format!("{}:", m.primary_label), m.primary_mm);
        if let Some(ang) = m.angle_deg {
            println!("  Angle:             {ang:.2}°");
        }
        if let Some(coax) = m.coaxiality_mm {
            println!("  Coaxiality:        {coax:.3} mm");
        }
        if let Some((da, db)) = m.bore_diameters_mm {
            println!("  Bore Diameters:    Ø{da:.3} mm / Ø{db:.3} mm");
        }
        if let Some(wall) = m.wall_clearance_mm {
            println!("  Wall Clearance:    {wall:.3} mm");
        }
        println!("  Min Surface Gap:   {:.3} mm", m.min_surface_gap_mm);
        println!(
            "  Delta XYZ:         ({:+.3}, {:+.3}, {:+.3}) mm",
            m.delta_xyz_mm[0], m.delta_xyz_mm[1], m.delta_xyz_mm[2]
        );
        println!("  Agent Snippet:     {}", m.agent_snippet);
        if let (Some(out), Some(bytes)) = (rendered_out, rendered_bytes) {
            println!("  Rendered PNG:      {out} ({width}×{height}, {bytes} bytes)");
        }
    }

    0
}


// ============================================================================
// v3.0.0 CLI Subcommands: cam, solve, decompile, board, harness
// ============================================================================

fn cam_op_kind_label(kind: parts_fab::CamOpKind) -> &'static str {
    match kind {
        parts_fab::CamOpKind::Facing => "Facing",
        parts_fab::CamOpKind::AdaptivePocket => "AdaptivePocket",
        parts_fab::CamOpKind::ContourFinish => "ContourFinish",
        parts_fab::CamOpKind::HelicalBore => "HelicalBore",
        parts_fab::CamOpKind::PeckDrill => "PeckDrill",
        parts_fab::CamOpKind::EdgeChamfer => "EdgeChamfer",
    }
}

fn cmd_cam(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut post_override: Option<parts_fab::CncPostProcessor> = None;
    let mut step_frac: Option<f32> = None;
    let mut out_nc: Option<PathBuf> = None;
    let mut setup_sheet_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts cam <file> [--post grbl|linuxcnc|haas|fanuc] [--step 0.0..1.0] [--out <file.nc>] [--setup-sheet <file.md>] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--post" => match take_val("--post", &mut i).and_then(|v| multiphysics::parse_cnc_post(&v))
            {
                Ok(p) => post_override = Some(p),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--step" => match take_val("--step", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(s) if s.is_finite() => step_frac = Some(s.clamp(0.0, 1.0)),
                    _ => {
                        eprintln!("error: invalid --step '{v}' (expected 0.0..1.0)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "-o" | "--out" => match take_val("--out", &mut i) {
                Ok(v) => out_nc = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--setup-sheet" => match take_val("--setup-sheet", &mut i) {
                Ok(v) => setup_sheet_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for cam");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts cam <file> [--post grbl|linuxcnc|haas|fanuc] [--step 0.0..1.0] [--out <file.nc>] [--setup-sheet <file.md>] [--json]"
        );
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let bundle = multiphysics::run_cam_suite(&doc, &mesh, post_override);
    let prog = &bundle.program;
    let ver = &prog.verification;
    let phys = &bundle.milling_physics;

    let step_snapshot = step_frac.map(|f| {
        let g = parts_fab::simulate_dexel_stock(prog, f);
        serde_json::json!({
            "step": f,
            "removed_cm3": g.removed_volume_cm3(),
            "rest_material_cm3": g.rest_material_volume_cm3(),
            "max_gouge_mm": g.max_gouge_mm(),
            "clamp_collisions": g.clamp_collision_count,
        })
    });

    if let Some(ref p) = out_nc {
        if let Some(parent) = p.parent()
            && !parent.as_os_str().is_empty()
            && let Err(e) = std::fs::create_dir_all(parent)
        {
            eprintln!("error: failed to create {}: {e}", parent.display());
            return 2;
        }
        if let Err(e) = parts_fab::write_cnc_gcode(p, prog) {
            eprintln!("error: failed to write G-code: {e}");
            return 2;
        }
    }
    if let Some(ref sp) = setup_sheet_path
        && let Err(e) = write_output_file(sp, prog.setup_sheet_md.as_bytes())
    {
        eprintln!("error: {e}");
        return 2;
    }

    let passed = ver.gouge_free && ver.clamp_clear && !prog.operations.is_empty();

    if json {
        let ops_json: Vec<serde_json::Value> = prog
            .operations
            .iter()
            .map(|op| {
                serde_json::json!({
                    "index": op.index,
                    "name": op.name,
                    "kind": cam_op_kind_label(op.kind),
                    "tool_number": op.tool.number,
                    "tool_name": op.tool.name,
                    "tool_diameter_mm": op.tool.diameter_mm,
                    "rpm": op.rpm,
                    "feed_mm_min": op.feed_mm_min,
                    "mrr_cm3_min": op.mrr_cm3_min,
                    "spindle_power_kw": op.spindle_power_kw,
                    "tool_deflection_um": op.tool_deflection_um,
                    "est_time_sec": op.est_time_sec,
                    "move_count": op.moves.len(),
                })
            })
            .collect();

        let payload = serde_json::json!({
            "file": file,
            "title": prog.part_title,
            "post": multiphysics::cam_post_label(prog.post),
            "passed": passed,
            "gouge_free": ver.gouge_free,
            "max_gouge_mm": ver.max_gouge_mm,
            "clamp_clear": ver.clamp_clear,
            "clamp_collisions": ver.clamp_collisions,
            "max_deflection_um": ver.max_deflection_um,
            "peak_spindle_kw": ver.peak_spindle_kw,
            "total_time_min": prog.total_time_min,
            "total_removed_cm3": prog.total_removed_cm3,
            "rest_material_cm3": prog.dexel.rest_material_volume_cm3(),
            "stock_bounds_min": prog.stock_bounds_min,
            "stock_bounds_max": prog.stock_bounds_max,
            "operations": ops_json,
            "diagnostics": ver.diagnostics,
            "milling_physics": {
                "analyzed_operation": bundle.analyzed_operation,
                "chipload_mm": phys.chipload_mm,
                "effective_chipload_mm": phys.effective_chipload_mm,
                "mrr_cm3_min": phys.mrr_cm3_min,
                "tangential_force_n": phys.tangential_force_n,
                "radial_force_n": phys.radial_force_n,
                "spindle_power_kw": phys.spindle_power_kw,
                "spindle_torque_nm": phys.spindle_torque_nm,
                "endmill_deflection_um": phys.endmill_deflection_um,
                "thin_wall_deflection_um": phys.thin_wall_deflection_um,
                "critical_ap_lim_mm": phys.critical_ap_lim_mm,
                "chatter_margin": phys.chatter_margin,
                "chatter_risk": phys.chatter_risk,
                "recommended_rpm": phys.recommended_rpm,
                "diagnostic": phys.diagnostic,
            },
            "step_snapshot": step_snapshot,
            "gcode_lines": prog.gcode.lines().count(),
            "out": out_nc.as_ref().map(|p| p.display().to_string()),
            "setup_sheet": setup_sheet_path.as_ref().map(|p| p.display().to_string()),
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize CAM report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "CNC CAM: {} [post: {}]",
            prog.part_title,
            multiphysics::cam_post_display(prog.post)
        );
        println!(
            "{:<4} {:<15} {:<24} {:>6} {:>7} {:>7} {:>8} {:>7}",
            "OP", "KIND", "TOOL", "RPM", "FEED", "MRR", "DEFLECT", "TIME"
        );
        println!("{}", "-".repeat(86));
        for op in &prog.operations {
            println!(
                "{:<4} {:<15} {:<24} {:>6} {:>7.0} {:>7.2} {:>6.1}µm {:>6.1}s",
                op.index + 1,
                cam_op_kind_label(op.kind),
                truncate_str(&format!("T{} {}", op.tool.number, op.tool.name), 24),
                op.rpm,
                op.feed_mm_min,
                op.mrr_cm3_min,
                op.tool_deflection_um,
                op.est_time_sec,
            );
        }
        println!(
            "\nTotal: {:.2} min · Removed: {:.2} cm³ · Max deflection: {:.1} µm · Peak power: {:.3} kW",
            prog.total_time_min,
            prog.total_removed_cm3,
            ver.max_deflection_um.max(phys.endmill_deflection_um),
            ver.peak_spindle_kw
        );
        println!(
            "Chatter ({}): margin {:.2}× (ap_lim {:.2} mm, endmill {:.1} µm, wall {:.1} µm) {}",
            bundle.analyzed_operation,
            phys.chatter_margin,
            phys.critical_ap_lim_mm,
            phys.endmill_deflection_um,
            phys.thin_wall_deflection_um,
            phys.diagnostic.as_deref().unwrap_or("STABLE")
        );
        let gouge_tag = if ver.gouge_free {
            "PASS (0.000 mm)".to_string()
        } else {
            format!("#GOUGE! ({:.3} mm)", ver.max_gouge_mm)
        };
        let clamp_tag = if ver.clamp_clear {
            "PASS (0 collisions)".to_string()
        } else {
            format!("#CLAMP! ({} collisions)", ver.clamp_collisions)
        };
        println!("Verification: Gouge {gouge_tag} · Clamp {clamp_tag}");
        if let Some(ref p) = out_nc {
            println!(
                "G-code: {} ({} lines)",
                p.display(),
                prog.gcode.lines().count()
            );
        }
        if let Some(ref sp) = setup_sheet_path {
            println!("Setup sheet: {}", sp.display());
        }
    }

    if passed { 0 } else { 1 }
}

fn cmd_solve(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut objective = parts_sim::SolveObjective::MinimizeMass;
    let mut max_evals: usize = 80;
    let mut write_back = false;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts solve <file> [--objective mass|cost|sf|balanced] [--max-evals N] [--write] [--json]"
                );
                return 0;
            }
            "--objective" => match take_val("--objective", &mut i)
                .and_then(|v| multiphysics::parse_solve_objective(&v))
            {
                Ok(o) => objective = o,
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--max-evals" => match take_val("--max-evals", &mut i) {
                Ok(v) => match v.parse::<usize>() {
                    Ok(n) if n >= 4 => max_evals = n.clamp(4, 250),
                    _ => {
                        eprintln!("error: invalid --max-evals '{v}' (expected integer >= 4)");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--write" => {
                write_back = true;
                i += 1;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for solve");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts solve <file> [--objective mass|cost|sf|balanced] [--max-evals N] [--write] [--json]"
        );
        return 2;
    };

    let (doc, _, _) = match load_model_for_cli(&file, &BTreeMap::new()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let report = match multiphysics::run_parametric_solve(&doc, objective, max_evals) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let mut written_path: Option<String> = None;
    if write_back && report.converged {
        let Some(disk_path) = doc
            .source_path
            .clone()
            .or_else(|| resolve_model_disk_path(&file))
        else {
            eprintln!("error: --write requires a writable `.parts` file on disk");
            return 2;
        };
        let raw_src = match std::fs::read_to_string(&disk_path) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("error: failed to read {}: {e}", disk_path.display());
                return 2;
            }
        };
        let updated = match multiphysics::apply_solve_params_to_source(
            &raw_src,
            &report.best_param_map,
        ) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("error: failed to update parameters: {e}");
                return 2;
            }
        };
        if let Err(e) = std::fs::write(&disk_path, updated.as_bytes()) {
            eprintln!("error: failed to write {}: {e}", disk_path.display());
            return 2;
        }
        written_path = Some(disk_path.display().to_string());
    }

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "objective": multiphysics::solve_objective_label(objective),
            "written": written_path,
            "converged": report.converged,
            "mass_delta_pct": report.mass_delta_pct,
            "sf_delta_pct": report.sf_delta_pct,
            "constraints_fixed": report.constraints_fixed,
            "evaluations_used": report.evaluations_used,
            "best_param_map": report.best_param_map,
            "initial": report.initial,
            "best": report.best,
            "pareto_frontier": report.pareto_frontier,
            "summary": report.summary,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize solve report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Autonomous Solve: {} [objective: {}, evals: {}]",
            doc.title,
            multiphysics::solve_objective_label(objective),
            report.evaluations_used
        );
        println!(
            "  Initial -> Best: mass {:.2} g -> {:.2} g ({:+.1}%) · SF {:.2}× -> {:.2}× ({:+.1}%) · {} constraint(s) fixed",
            report.initial.mass_g,
            report.best.mass_g,
            report.mass_delta_pct,
            report.initial.min_sf,
            report.best.min_sf,
            report.sf_delta_pct,
            report.constraints_fixed
        );
        println!("  Winning parameters:");
        for (k, v) in &report.best_param_map {
            println!("    {k} = {v:.4}");
        }
        println!("\nPareto Frontier:\n{}", parts_sim::format_pareto_ascii(&report));
        if let Some(ref wp) = written_path {
            println!("Wrote winning parameters to {wp}");
        }
    }

    if report.converged { 0 } else { 1 }
}

fn cmd_decompile(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut opts = parts_lang::DecompileOptions::default();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts decompile <file.step> [-o <out.parts>] [--title \"...\"] [--material \"...\"] [--printer \"...\"] [--json]"
                );
                return 0;
            }
            "-o" | "--out" => match take_val("-o", &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--title" => match take_val("--title", &mut i) {
                Ok(v) => opts.title = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--material" => match take_val("--material", &mut i) {
                Ok(v) => opts.material = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--printer" => match take_val("--printer", &mut i) {
                Ok(v) => opts.printer = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for decompile");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: parts decompile <file.step> [-o <out.parts>] [--title \"...\"] [--material \"...\"] [--json]"
        );
        return 2;
    };
    let step_path = Path::new(&file);
    if !step_path.is_file() {
        eprintln!("error: STEP file not found: {file}");
        return 2;
    }

    let report = match parts_lang::decompile_step_file(step_path, &opts) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("error: decompile failed: {e}");
            return if e.starts_with('#') { 1 } else { 2 };
        }
    };

    // Re-parse generated `.parts` source to extract exact recognized parameter & feature counts
    let parsed = parts_lang::parse_parts(&report.source, None);
    let verified_compile = parsed.is_ok();
    let param_count = parsed.as_ref().map_or(0, |d| d.params.len());
    let sz = report.bounds.size();

    let step_features = parts_geom::load_external_cad(step_path)
        .ok()
        .map(|m| parts_geom::inspect_step_features(&m));
    let bores = step_features.as_ref().map_or(0, |f| f.bores);
    let bosses = step_features.as_ref().map_or(0, |f| f.bosses);
    let pockets = step_features.as_ref().map_or(0, |f| f.pockets);

    if let Some(ref p) = out_path
        && let Err(e) = write_output_file(p, report.source.as_bytes())
    {
        eprintln!("error: {e}");
        return 2;
    }

    if json {
        let payload = serde_json::json!({
            "file": file,
            "out": out_path.as_ref().map(|p| p.display().to_string()),
            "verified_compile": verified_compile,
            "envelope_mm": [sz.x, sz.y, sz.z],
            "recognized_features": report.recognized_features,
            "bores": bores,
            "bosses": bosses,
            "pockets": pockets,
            "param_count": param_count,
            "warnings": report.warnings,
            "source": report.source,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize decompile report: {e}");
                return 2;
            }
        }
    } else if let Some(ref p) = out_path {
        println!(
            "Decompiled {} -> {} ({:.1}×{:.1}×{:.1} mm · {} features: {} bores, {} bosses, {} pockets · {} params · verified={})",
            file,
            p.display(),
            sz.x,
            sz.y,
            sz.z,
            report.recognized_features,
            bores,
            bosses,
            pockets,
            param_count,
            verified_compile
        );
    } else {
        print!("{}", report.source);
    }

    if verified_compile { 0 } else { 1 }
}

fn cmd_board(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut min_creepage_mm: f32 = 2.5;
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!("usage: parts board <file> [--min-creepage 2.5] [--json]");
                return 0;
            }
            "--min-creepage" => match take_val("--min-creepage", &mut i) {
                Ok(v) => match v.parse::<f32>() {
                    Ok(mm) if mm.is_finite() && mm > 0.0 => min_creepage_mm = mm,
                    _ => {
                        eprintln!("error: invalid --min-creepage '{v}'");
                        return 2;
                    }
                },
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for board");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts board <file> [--min-creepage 2.5] [--json]");
        return 2;
    };

    let is_raw_pcb = Path::new(&file)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("kicad_pcb"));

    let report = if is_raw_pcb {
        match multiphysics::inspect_boards_from_doc_or_pcb(&file, None, min_creepage_mm) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        }
    } else {
        let (doc, _, _) = match load_model_for_cli(&file, &BTreeMap::new()) {
            Ok(x) => x,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        };
        let base_dir = doc.source_path.as_deref().and_then(Path::parent);
        match multiphysics::inspect_boards_from_doc_or_pcb(&file, Some((&doc, base_dir)), min_creepage_mm)
        {
            Ok(r) => r,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        }
    };

    if json {
        match serde_json::to_string_pretty(&report) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize board report: {e}");
                return 2;
            }
        }
    } else {
        for b in &report.boards {
            println!(
                "ECAD Board: {} ({}) — {:.1}×{:.1}×{:.2} mm (KiCad {})",
                b.alias, b.source, b.width_mm, b.height_mm, b.thickness_mm, b.version
            );
            println!(
                "  Mounting holes: {} · Components: {} · Pads: {}",
                b.mounting_hole_count, b.component_count, b.pad_count
            );
            if !b.ports.is_empty() {
                println!("  External ports ({}):", b.ports.len());
                for port in &b.ports {
                    println!(
                        "    {} ({:?}) — cutout {:.1}×{:.1} mm, plug depth {:.1} mm",
                        port.refdes,
                        port.port_kind,
                        port.cutout_width_mm,
                        port.cutout_height_mm,
                        port.plug_clearance_depth_mm
                    );
                }
            }
            if !b.thermal_sources.is_empty() {
                println!("  Thermal ICs ({}):", b.thermal_sources.len());
                for ts in &b.thermal_sources {
                    println!(
                        "    {} ({}) — {:.2} W ({:.1} mm²)",
                        ts.refdes, ts.value, ts.power_watts, ts.footprint_area_mm2
                    );
                }
            }
            let creep_status = if b.creepage.passed {
                format!(
                    "PASS (min {:.2} mm >= {:.2} mm, {} pairs)",
                    b.creepage.min_measured_mm,
                    b.creepage.min_required_mm,
                    b.creepage.checked_pairs
                )
            } else {
                format!(
                    "#CREEPAGE! FAIL (min {:.2} mm < {:.2} mm, {} violation(s))",
                    b.creepage.min_measured_mm,
                    b.creepage.min_required_mm,
                    b.creepage.violations.len()
                )
            };
            println!("  Creepage: {creep_status}");
        }
    }

    if report.passed { 0 } else { 1 }
}

fn cmd_harness(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut cut_list_path: Option<PathBuf> = None;
    let mut overrides = BTreeMap::new();
    let mut json = false;

    let mut i = 0;
    while i < args.len() {
        let raw_arg = args[i].as_str();
        let (flag, inline_val) = match raw_arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (raw_arg, None),
        };
        let take_val = |flag_name: &str, idx: &mut usize| -> Result<String, String> {
            if let Some(v) = inline_val {
                *idx += 1;
                Ok(v.to_string())
            } else {
                let Some(v) = args.get(*idx + 1) else {
                    return Err(format!("{flag_name} requires a value"));
                };
                *idx += 2;
                Ok(v.clone())
            }
        };

        match flag {
            "-h" | "--help" => {
                println!(
                    "usage: parts harness <file> [--cut-list <file.csv>] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--cut-list" => match take_val("--cut-list", &mut i) {
                Ok(v) => cut_list_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--param" => match take_val("--param", &mut i).and_then(|kv| parse_param_kv(&kv)) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => {
                    eprintln!("error: {e}");
                    return 2;
                }
            },
            "--json" => {
                json = true;
                i += 1;
            }
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for harness");
                return 2;
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    eprintln!("error: unexpected argument '{pos}'");
                    return 2;
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: parts harness <file> [--cut-list <file.csv>] [--param k=v ...] [--json]");
        return 2;
    };

    let (doc, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

    let Some(report) = parts_lang::evaluate_doc_harness(&doc, &mesh) else {
        eprintln!("error: no `route wire` declarations found in '{file}'");
        return 2;
    };

    if let Some(ref csv_path) = cut_list_path {
        let csv = multiphysics::harness_cut_list_csv(&report);
        if let Err(e) = write_output_file(csv_path, csv.as_bytes()) {
            eprintln!("error: {e}");
            return 2;
        }
    }

    if json {
        let payload = serde_json::json!({
            "file": file,
            "title": doc.title,
            "all_ok": report.all_ok,
            "wire_count": report.wires.len(),
            "total_length_mm": report.total_length_mm,
            "total_mass_g": report.total_mass_g,
            "total_cost_eur": report.total_cost_eur,
            "cut_list": cut_list_path.as_ref().map(|p| p.display().to_string()),
            "wires": report.wires.iter().map(|w| serde_json::json!({
                "name": w.spec.name,
                "from": w.spec.from_label,
                "to": w.spec.to_label,
                "awg": w.spec.awg,
                "waypoint_count": w.waypoints.len(),
                "cut_length_mm": w.cut_length_mm,
                "min_bend_limit_mm": w.spec.min_bend_radius_mm,
                "min_achieved_bend_radius_mm": w.min_achieved_bend_radius_mm,
                "bend_ok": w.bend_ok,
                "clearance_ok": w.clearance_ok,
                "min_obstacle_clearance_mm": w.min_obstacle_clearance_mm,
                "mass_g": w.mass_g,
                "est_cost_eur": w.est_cost_eur,
                "diagnostic": w.diagnostic,
            })).collect::<Vec<_>>(),
            "bom": report.bom,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize harness report: {e}");
                return 2;
            }
        }
    } else {
        println!(
            "Wire Harness: {} ({} wire(s))",
            doc.title,
            report.wires.len()
        );
        println!(
            "{:<14} {:<6} {:>4} {:>9} {:>14} {:>10} {:>7} STATUS",
            "WIRE", "AWG", "PTS", "CUT LEN", "BEND (MIN/LIM)", "CLEARANCE", "MASS"
        );
        println!("{}", "-".repeat(84));
        for w in &report.wires {
            let status = if w.bend_ok && w.clearance_ok {
                "PASS"
            } else if !w.bend_ok {
                "#BEND!"
            } else {
                "#CLASH!"
            };
            println!(
                "{:<14} {:<6} {:>4} {:>7.1}mm {:>6.1}/{:<5.1}mm {:>8.2}mm {:>5.2}g {}",
                truncate_str(&w.spec.name, 14),
                format!("{} AWG", w.spec.awg),
                w.waypoints.len(),
                w.cut_length_mm,
                w.min_achieved_bend_radius_mm,
                w.spec.min_bend_radius_mm,
                w.min_obstacle_clearance_mm,
                w.mass_g,
                status
            );
        }
        println!(
            "\nTotal: {:.1} mm · {:.2} g · €{:.2} · {}",
            report.total_length_mm,
            report.total_mass_g,
            report.total_cost_eur,
            if report.all_ok { "PASS" } else { "FAIL" }
        );
        if let Some(ref csv_path) = cut_list_path {
            println!("Cut-list CSV: {}", csv_path.display());
        }
    }

    if report.all_ok { 0 } else { 1 }
}
