#![forbid(unsafe_code)]

//! Verification CLI, agent-first compound verbs, headless renderer, and Studio launcher.

pub(crate) mod agent;
mod calibrate;
pub(crate) mod continuum_v8;
mod fab;
pub(crate) mod frontier_v6;
pub(crate) mod hand_xr;
mod inspect;
pub(crate) mod lab_sim_v4;
pub(crate) mod lifecycle_v7;
pub(crate) mod output;
pub(crate) mod physics_factory_v4;
mod print_ops;
mod render;
pub(crate) mod schema;
pub(crate) mod tooling_v4;
mod verify;

pub use render::{SnapOpts, snap_state_to_png_bytes, snap_to_png_bytes};

use crate::state::{load_doc_from_path, resolve_existing_path};
use crate::theme::ThemePreset;
use output::{out, outln};
use parts_fab::{
    InfillPattern, PrinterFlavor, SeamStyle, SheetMaterial, SliceOptions, SupportStyle,
};
use parts_geom::{SceneMesh, SurfaceKind};
use parts_lang::{ModelKind, PartDoc, SidecarView};
use parts_proof::{CalibrationProfile, CncMachineMode, CncMaterial};
use parts_sim::{FeaResult, FilamentKind, PrintOrientation};
use parts_view::{CaliperKind, CaliperMeasurement, SectionAxis};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

const VERSION: &str = env!("CARGO_PKG_VERSION");

pub(crate) const FEA_PROVENANCE_NOTE: &str =
    "estimated — linear orthotropic H8 PCG; verify load-bearing parts physically";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum OrientationArg {
    Single(PrintOrientation),
    Compare,
}

const HELP_TEXT: &str = "\
parts — calm Omarchy-native CAD review studio & agent-first verification CLI

ENVIRONMENT:
  PARTS_JSON=1              Auto-enable structured --json output & JSON error envelopes

REVIEW & INSPECT:
  parts review <file>       One-shot agent briefing (pins, proofs, params, diff, levers, next_actions)
  parts inspect <file> [f]  Exact named faces, bores, mass, bounds & recognized features
  parts measure <f> <a> <b> Exact 3D caliper distance, pitch, coaxiality & amber overlay PNG
  parts diff <file>         Spatial 3D diff against baseline file or Git HEAD
  parts notes <file>        List named-face 3D viewport review pins from <stem>.view.toml
  parts board <file>        Inspect KiCad .kicad_pcb / board declarations & #CREEPAGE!
  parts harness <file>      Verify 3D wire harness (#BEND!, clearance) & export cut-list CSV
  parts decompile <f.step>  Decompile external STEP AP214/AP242 into parametric .parts 3

SAFE PARAM EDITS:
  parts set <file> k=v ...  Surgical param edit with #REF!/#UNIT!/#RANGE! checks (--force --check)
  parts init <path.parts>   Scaffold a verified .parts file (--template bracket|enclosure|mechanism|cnc|mechatronic)

VERIFY & SIMULATE:
  parts check <file>        Run calibrated physical proofs (#SOLID!, #FIT!, #CAL!, #WALL!, #CLASH!)
  parts try <file>          Run orthotropic H8 FEA, XPBD, adjoint gradients, thermal, CFD, modal & drop
  parts optimize <file>     Overhang- or CNC-aware SIMP topology & graded-infill optimization
  parts solve <file>        Autonomous multi-objective parametric solver (--objective mass|cost|sf|balanced --write)
  parts cnc <file>          3-axis / 3+2 / 5-axis CNC DFM & ISO 286 hole/shaft fit checks
  parts fit <mm> <spec>     Exact ISO 286-1/2 tolerance limits (e.g. `parts fit 20 H7/g6`)
  parts calibrate <subcmd>  generate | record | show | strength (dated metrology & spool coupons)

FABRICATE & EXPORT:
  parts build <file>        Export step|ap242|3mf|stl|dxf|cut-pdf|drawing|urdf|cam
  parts drawing <file>      ISO 128 / ASME Y14.5 dimensioned multi-view engineering drawing PDF
  parts cam <file>          CNC CAM toolpaths, dexel gouge/clamp check, Altintas-Budak chatter & G-code
  parts slice <file>        Slice to Bambu/Klipper G-code (gyroid, tree supports, scarf seams, pre-warp)
  parts unfold <file>       Sheet-metal flat pattern (DXF R12 & 1:1 Cut PDF)
  parts urdf <file>         Export URDF robotics package with exact link inertials & joints
  parts guide|bom|bundle|dispatch|packs <file>

TOOLING, LAB & FACTORY:
  parts mold <file>         Core, cavity, cooling and fill (#DRAFT!)
  parts cam5x <file>        Swarf or flowline RTCP toolpaths and holder checks
  parts lathe <file>        Turning cycles and metric threads
  parts scan-diff <file> <scan|--synthetic>   ICP and GD&T (#METROLOGY!)
  parts lab <file> --caliper <csv|text>       Compare readings with nominal dimensions
  parts test <suite.parttest>                 Hardware matrix and JUnit XML
  parts circuit <file>      Battery, harness and motor power (#AMPACITY!)
  parts sim <file>          Closed-loop dynamics, fatigue, ZMP, MJCF/USD/SDF
  parts aero <file>         Rotor loads, flutter and acoustics
  parts optics <file>       Field of view and light pipe (#FOV_CLIP!)
  parts rf <file>           Antenna keepout (#RF_BLOCKED!)
  parts factory <file>      Batch economics, manual and factory manifest
  parts pr-pack <file>      Interactive 3D review against --base <file|HEAD>
  render/snap overlays      --metrology-sim | --mold-fill | --optics-rf

FRONTIER PHYSICS:
  parts em <file>                 Enclosure EMI and optional reference Qi coils
  parts mpm <file>                Impact damage and optional tank slosh
  parts multiphase <file>         Immersion seal and cold plate cooling
  parts battery <file>            Cell discharge, runaway containment and swelling
  parts iga <file>                Local NURBS stress concentration
  parts compressible <file>       Nozzle or prescribed inlet Mach flow
  parts durability <file>         Fatigue duty, laminate reserve and ten-year moisture
  parts train-surrogate <file>    Train and checksum a local physics surrogate
  render/snap overlays      --em-field | --mpm-damage | --multiphase | --battery-thermal | --mach | --durability

Product lifecycle (v7)
  parts comply <target>  Screen accessible surfaces and material declarations
  parts feel <target>  Predict force, travel and modal sound
  parts ergo <target>  Audit hand fit, wrist torque and tool clearance
  parts env <target>  Screen galvanic couples, chemical attack and UV exposure
  parts pack <target>  Size a carton and foam cradle and check transit shocks
  parts metal-fab <target>  Screen casting, weld distortion or powder bed fusion
  parts linkage <target_or_preset>  Synthesize a planar linkage or flexure from a design or preset
  parts repair <target>  Plan teardown and estimate repairability
  parts lca <target>  Estimate cradle-to-gate CO2e and freight
  parts meta <kind>  Generate an auxetic, phononic or thermal unit cell array
  parts clone <scan.ply|scan.xyz|preset>  Reconstruct a gear or bracket from a scan or demo-broken-gear / demo-broken-bracket
  render/snap overlays      --overlay compliance|corrosion|metal-fab

Continuum physics (v8)
  parts buckle <target>  Member buckling and rotor separation (alias rotor)
  parts dem <target>  Wheel sinkage, traction or hopper flow
  parts tribology <target>  Contact film, gear stress, wear and bearing life
  parts vibe <target>  Random vibration fatigue and shock response
  parts rad <target>  Orbital radiation and eclipse temperature extremes
  parts mag <target>  Nonlinear magnetic field and eddy heating
  parts wave-optics <target>  Pupil diffraction, thin films and thermal lensing
  parts plasma <target>  Ion grid lifetime, toroidal confinement or rarefied flow
  parts frontiers-verify [--dir path]  Compile and screen all ten Frontier assemblies
  render/snap overlays      --overlay buckle|tribology|radiation|magneto

AGENT & STUDIO:
  parts [file] [--theme ..] Launch the calm Omarchy-native 3D Review Studio
  parts schema [cmd]        Offline self-describing CLI & 70-code physical diagnostic catalog
  parts render <file>       Headless wgpu PNG (--views quad --changes --dfm --fea --thermal --cam-sim)
  parts hand status|setup|mode <spatial|desktop|off>  Holos gestures and local ONNX models
  parts xr status|recenter  Inspect glasses or reset relative pose
  parts snap [file]         Headless full-window Rune Studio screenshot (--tab view|code|try|build --hand-demo)
  parts skill --install     Install or inspect the <2,000-token coding-agent SKILL.md (--tokens|--print)
  parts mcp                 Run the 53-tool stdio JSON-RPC 2.0 MCP server
  parts --help | --version

BUILT-IN MODELS (usable as <file>):
  bearing-block          608-2RS Bearing Block
  cable-clip             PETG Desk Cable Clip
  electronics-enclosure  ESP32 Sensor Enclosure
  geared-latch           Geared Compliant Latch
  servo-bracket          Precision CNC Servo Bracket (6061-T6 + 5052-H32 + NURBS)
  actuator-pod           Forced-Air Robotic Actuator Pod (v2.0 Multi-Physics)
  field-synth            Field Synth v7
  ev-battery-module      EV Battery Module v6
  aerospike-thruster     Aerospike Thruster
  quad-drone-pod         Quad Drone Pod v4
  rover-actuator         Rover Joint Actuator v3 (v3.0 CAM + KiCad PCB + Harness + TPMS)
";

/// Entry point reading process arguments from [`std::env::args`].
pub fn run_cli() -> i32 {
    run_from_args(std::env::args())
}

/// Executes the CLI with an explicit argument slice (excluding `argv[0]`).
pub fn run_cli_with_args(tail: &[String]) -> i32 {
    if tail.is_empty() {
        return render::launch_desktop(None, ThemePreset::Omarchy);
    }

    let _json_guard = output::JsonModeGuard::enter(output::has_json_flag(tail));

    match tail[0].as_str() {
        "-h" | "--help" | "help" => {
            out!("{HELP_TEXT}");
            0
        }
        "-V" | "--version" | "version" => {
            outln!("parts {VERSION}");
            0
        }
        "review" => agent::cmd_review(&tail[1..]),
        "set" => agent::cmd_set(&tail[1..]),
        "schema" => schema::cmd_schema(&tail[1..]),
        "init" => schema::cmd_init(&tail[1..]),
        "check" => verify::cmd_check(&tail[1..]),
        "try" => verify::cmd_try(&tail[1..]),
        "optimize" => verify::cmd_optimize(&tail[1..]),
        "solve" => verify::cmd_solve(&tail[1..]),
        "inspect" => inspect::cmd_inspect(&tail[1..]),
        "measure" => inspect::cmd_measure(&tail[1..]),
        "diff" => inspect::cmd_diff(&tail[1..]),
        "notes" => inspect::cmd_notes(&tail[1..]),
        "board" => inspect::cmd_board(&tail[1..]),
        "harness" => inspect::cmd_harness(&tail[1..]),
        "decompile" => inspect::cmd_decompile(&tail[1..]),
        "calibrate" => calibrate::cmd_calibrate(&tail[1..]),
        "cnc" => calibrate::cmd_cnc(&tail[1..]),
        "fit" => calibrate::cmd_fit(&tail[1..]),
        "build" => fab::cmd_build(&tail[1..]),
        "drawing" => fab::cmd_drawing(&tail[1..]),
        "cam" => fab::cmd_cam(&tail[1..]),
        "unfold" => fab::cmd_unfold(&tail[1..]),
        "urdf" => fab::cmd_urdf(&tail[1..]),
        "slice" => print_ops::cmd_slice(&tail[1..]),
        "bom" => print_ops::cmd_bom(&tail[1..]),
        "dispatch" => print_ops::cmd_dispatch(&tail[1..]),
        "bundle" => print_ops::cmd_bundle(&tail[1..]),
        "packs" => print_ops::cmd_packs(&tail[1..]),
        "guide" => print_ops::cmd_guide(&tail[1..]),
        "render" => render::cmd_render(&tail[1..]),
        "snap" => render::cmd_snap(&tail[1..]),
        "skill" => crate::skill::run_skill_command(&tail[1..]),
        "mcp" => crate::mcp::serve_stdio(),
        "hand" | "xr" => hand_xr::run(&tail[0], &tail[1..]),
        "rotor" => cmd_v4("buckle", &tail[1..]),
        verb if schema::v4_command(verb).is_some() => cmd_v4(verb, &tail[1..]),
        _ => render::cmd_desktop(tail),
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
    run_cli_with_args(tail)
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
        "field-synth" | "field-synth.parts" => Some("samples/field-synth/field-synth.parts"),
        "ev-battery-module" | "ev-battery-module.parts" => {
            Some("samples/ev-battery-module/ev-battery-module.parts")
        }
        "aerospike-thruster" | "aerospike-thruster.parts" => {
            Some("samples/frontiers/aerospike-thruster.parts")
        }
        "quad-drone-pod" | "quad-drone-pod.parts" => {
            Some("samples/quad-drone-pod/quad-drone-pod.parts")
        }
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
            let d =
                parts_lang::parse_parts(parts_lang::sample_electronics_enclosure_source(), None)?;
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
    } else if matches!(lower.as_str(), "field-synth" | "field-synth.parts")
        && resolve_model_disk_path(file).is_none()
    {
        (
            parts_lang::parse_parts(
                include_str!("../../../../samples/field-synth/field-synth.parts"),
                None,
            )?,
            SidecarView::default(),
        )
    } else if lower == "rover-actuator" || lower == "rover-actuator.parts" || lower == "rover" {
        let p = resolve_model_disk_path("rover-actuator")
            .unwrap_or_else(|| PathBuf::from("samples/rover-actuator/rover-actuator.parts"));
        if p.is_file() {
            let (d, s, _) = load_doc_from_path(&p)?;
            (d, s)
        } else {
            let d = parts_lang::parse_parts(
                include_str!("../../../../samples/rover-actuator/rover-actuator.parts"),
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
    load_git_head_model(path).map(|(label, _, mesh)| (label, mesh))
}

fn load_git_head_model(path: &Path) -> Result<(String, Option<PartDoc>, SceneMesh), String> {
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
        return Err(format!("{} is not inside a Git repository", path.display()));
    }
    let repo_root_raw = String::from_utf8_lossy(&top_out.stdout).trim().to_string();
    let repo_root =
        std::fs::canonicalize(&repo_root_raw).unwrap_or_else(|_| PathBuf::from(&repo_root_raw));
    let rel = abs_path.strip_prefix(&repo_root).map_err(|_| {
        format!(
            "{} is outside git root {}",
            abs_path.display(),
            repo_root.display()
        )
    })?;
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
        return Ok((spec, None, mesh));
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
    Ok((spec, Some(doc), mesh))
}

pub(super) fn parse_param_kv(raw: &str) -> Result<(String, f32), String> {
    let (k, v) = raw
        .split_once('=')
        .ok_or_else(|| format!("invalid --param '{raw}' (expected key=value)"))?;
    let val: f32 = v
        .trim()
        .parse()
        .map_err(|_| format!("invalid numeric value in --param '{raw}'"))?;
    Ok((k.trim().to_string(), val))
}

pub(super) fn parse_section_axis(v: &str) -> Option<SectionAxis> {
    match v.trim().to_ascii_lowercase().as_str() {
        "none" | "off" => Some(SectionAxis::None),
        "x" => Some(SectionAxis::X),
        "y" => Some(SectionAxis::Y),
        "z" => Some(SectionAxis::Z),
        _ => None,
    }
}

pub(super) fn format_surface_kind(kind: SurfaceKind) -> String {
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

pub(super) fn truncate_str(s: &str, max_chars: usize) -> String {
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

pub(super) fn write_output_file(path: &Path, bytes: &[u8]) -> Result<(), String> {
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

pub(super) fn parse_infill_pattern(raw: &str) -> Result<InfillPattern, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "gyroid" => Ok(InfillPattern::Gyroid),
        "grid" => Ok(InfillPattern::Grid),
        other => Err(format!("unknown --infill '{other}' (expected gyroid|grid)")),
    }
}

pub(super) fn parse_printer_flavor(raw: &str) -> Result<PrinterFlavor, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "bambu" | "bambu-p1s" | "p1s" => Ok(PrinterFlavor::BambuP1S),
        "klipper" | "moonraker" | "voron" => Ok(PrinterFlavor::Klipper),
        other => Err(format!(
            "unknown --printer '{other}' (expected bambu|klipper)"
        )),
    }
}

pub(super) fn infill_label(pattern: InfillPattern) -> &'static str {
    match pattern {
        InfillPattern::Gyroid => "gyroid",
        InfillPattern::Grid => "grid",
    }
}

pub(super) fn flavor_label(flavor: PrinterFlavor) -> &'static str {
    match flavor {
        PrinterFlavor::BambuP1S => "bambu",
        PrinterFlavor::Klipper => "klipper",
    }
}

pub(super) fn apply_cal_to_slice_options(opts: &mut SliceOptions, cal: &CalibrationProfile) {
    opts.nozzle_mm = cal.nozzle_mm.clamp(0.2, 1.2);
    opts.layer_height_mm = cal.layer_mm.clamp(0.05, 0.6);
    opts.vertical_bore_undersize_mm = cal
        .vertical_bore
        .map(|b| b.undersize_mm)
        .unwrap_or(cal.xy_hole_shrink_mm);
}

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

pub(super) fn parse_support_style(raw: &str) -> Result<SupportStyle, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "grid" | "normal" => Ok(SupportStyle::Grid),
        "tree" | "organic" => Ok(SupportStyle::Tree),
        other => Err(format!(
            "unknown --support-style '{other}' (expected grid|tree)"
        )),
    }
}

pub(super) fn parse_seam_style(raw: &str) -> Result<SeamStyle, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "aligned" | "standard" => Ok(SeamStyle::Aligned),
        "scarf" => Ok(SeamStyle::Scarf),
        other => Err(format!(
            "unknown --seam-style '{other}' (expected aligned|scarf)"
        )),
    }
}

pub(super) fn support_style_label(style: SupportStyle) -> &'static str {
    match style {
        SupportStyle::Grid => "grid",
        SupportStyle::Tree => "tree",
    }
}

pub(super) fn seam_style_label(style: SeamStyle) -> &'static str {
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

use serde_json::Value;

#[derive(Default)]
pub(crate) struct V4Args {
    file: String,
    scan: Option<String>,
    options: BTreeMap<String, String>,
}

impl V4Args {
    fn get(&self, key: &str) -> Option<&str> {
        self.options.get(key).map(String::as_str)
    }
    fn number(&self, key: &str, default: f64) -> Result<f64, String> {
        let value = match self.get(key) {
            None => default,
            Some(v) => v.parse().map_err(|_| format!("invalid {key}: {v}"))?,
        };
        if !value.is_finite() || value < 0. || value > f32::MAX as f64 {
            return Err(format!("{key} must be finite and non-negative"));
        }
        Ok(value)
    }
    fn write(&self, key: &str, text: &str) -> Result<(), String> {
        if let Some(path) = self.get(key) {
            write_output_file(Path::new(path), text.as_bytes())?;
        }
        Ok(())
    }
    fn parse(spec: &schema::V4Command, args: &[String]) -> Result<Self, String> {
        let mut parsed = Self::default();
        let mut iter = args.iter();
        while let Some(arg) = iter.next() {
            if arg == "--json" {
                continue;
            }
            if !arg.starts_with('-') {
                if parsed.file.is_empty() {
                    parsed.file = arg.clone();
                } else if spec.name == "scan-diff" && parsed.scan.is_none() {
                    parsed.scan = Some(arg.clone());
                } else {
                    return Err(format!("unexpected argument {arg}"));
                }
                continue;
            }
            let (flag, inline) = arg
                .split_once('=')
                .map_or((arg.as_str(), None), |(k, v)| (k, Some(v)));
            let flag = if flag == "-o" { "--out" } else { flag };
            if !spec.flags.iter().any(|(f, _)| *f == flag) {
                return Err(format!("unknown option {flag}"));
            }
            let value = if matches!(
                flag,
                "--synthetic" | "--ip67" | "--ip68" | "--qi" | "--slosh" | "--reinforce"
            ) {
                if inline.is_some() {
                    return Err(format!("{flag} takes no value"));
                }
                "true"
            } else {
                inline
                    .or_else(|| iter.next().map(String::as_str))
                    .filter(|v| !v.is_empty() && !v.starts_with("--"))
                    .ok_or_else(|| format!("{flag} requires a value"))?
            };
            if parsed.options.insert(flag.into(), value.into()).is_some() {
                return Err(format!("duplicate {flag}"));
            }
        }
        if spec.name == "frontiers-verify" {
            if !parsed.file.is_empty() {
                return Err("use --dir to select the Frontier directory".into());
            }
            parsed.file = parsed
                .get("--dir")
                .unwrap_or("samples/frontiers")
                .to_owned();
        } else if parsed.file.is_empty() {
            return Err("missing file".into());
        }
        if spec.name == "scan-diff" && parsed.scan.is_some() == parsed.get("--synthetic").is_some()
        {
            return Err("provide either a scan file or --synthetic".into());
        }
        if spec.name == "lab" && parsed.get("--caliper").is_none() {
            return Err("missing --caliper".into());
        }
        Ok(parsed)
    }
}

pub(crate) struct V4Output {
    data: Value,
    text: String,
    failed: bool,
}
impl V4Output {
    fn new(data: Value, text: String, failed: bool) -> Self {
        Self { data, text, failed }
    }
    fn payload(mut self, file: &str) -> Value {
        self.data["file"] = file.into();
        self.data["exit_code"] = i32::from(self.failed).into();
        self.data["ok"] = (!self.failed).into();
        self.data
    }
}
type V4Result = Result<V4Output, String>;

fn declarations(doc: &PartDoc) -> Result<parts_lang::V4Declarations, String> {
    let d = parts_lang::parse_v4_declarations(&doc.source);
    if d.errors.is_empty() {
        Ok(d)
    } else {
        Err(d.errors.join("\n"))
    }
}

fn run_v4(verb: &str, args: &V4Args) -> V4Result {
    if schema::is_continuum(verb) {
        return continuum_v8::run(verb, args);
    }
    if schema::is_lifecycle(verb) {
        return lifecycle_v7::run(verb, args);
    }
    if verb == "test" {
        return lab_sim_v4::test(args);
    }
    let (doc, mesh, view) = load_model_for_cli(&args.file, &BTreeMap::new())?;
    match verb {
        "mold" => tooling_v4::mold(args, &doc, &mesh),
        "cam5x" => tooling_v4::cam5x(args, &mesh),
        "lathe" => tooling_v4::lathe(args, &mesh),
        "scan-diff" => lab_sim_v4::scan(args, &mesh),
        "lab" => lab_sim_v4::lab(args, &doc, &mesh),
        "circuit" => lab_sim_v4::circuit(args, &doc, &mesh),
        "sim" => lab_sim_v4::sim(args, &doc, &mesh),
        "aero" => physics_factory_v4::aero(args, &mesh),
        "optics" => physics_factory_v4::optics(args, &doc, &mesh),
        "rf" => physics_factory_v4::rf(args, &doc, &mesh),
        "factory" => physics_factory_v4::factory(args, &doc, &mesh),
        "pr-pack" => physics_factory_v4::pr_pack(args, &doc, mesh, view),
        _ => frontier_v6::run(verb, args, &doc, &mesh),
    }
}
fn cmd_v4(verb: &str, args: &[String]) -> i32 {
    let json = output::has_json_flag(args);
    let spec = schema::v4_command(verb).unwrap();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        outln!("{}", spec.usage);
        return 0;
    }
    let args = match V4Args::parse(spec, args) {
        Ok(args) => args,
        Err(e) => return output::emit_usage_error(json, &e, Some(spec.usage)),
    };
    match run_v4(verb, &args) {
        Ok(result) => {
            let code = i32::from(result.failed);
            if json {
                output::emit_json(&result.payload(&args.file)).max(code)
            } else {
                outln!("{}", result.text);
                code
            }
        }
        Err(e) => output::emit_load_error(json, &args.file, &e),
    }
}

pub(crate) fn v4_payload(spec: &schema::V4Command, tail: &[String]) -> Result<Value, String> {
    let args = V4Args::parse(spec, tail)?;
    Ok(run_v4(spec.name, &args)?.payload(&args.file))
}
