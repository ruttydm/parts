use crate::state::{
    AppState, Tab, export_mesh_to_path, load_doc_from_path, resolve_existing_path,
};
use crate::theme::ThemePreset;
use crate::ui;
use parts_geom::{BoreDrift, SceneMesh, SurfaceKind};
use parts_lang::{ModelKind, PartDoc, SidecarView};
use parts_proof::Severity;
use parts_view::{
    CadCompositor, HeadlessRenderOpts, RenderMode, SectionAxis, ViewPreset,
};
use rune::compose::{Compositor, Frame};
use rune::render::{Gpu, OFFSCREEN_FORMAT, Offscreen, Renderer};
use rune::{AppSpec, Env, Runtime, Tx};
use serde::Serialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

const VERSION: &str = env!("CARGO_PKG_VERSION");

const HELP_TEXT: &str = "\
parts — calm Omarchy-native CAD review studio & verification CLI

USAGE:
  parts [file] [--theme omarchy|graphite|gruvbox|latte|rose-pine]
  parts check <file> [--strict] [--json] [--param k=v ...]
  parts inspect <file> [face] [--json]
  parts diff <file> [--against <baseline|HEAD>] [--param k=v ...] [--json] [-o <diff.png>]
  parts notes <file> [--json]
  parts render <file> [options] -o <out.png>
  parts build <file> --format step|3mf|stl [--param k=v ...] [-o <out>]
  parts snap [file] [options] -o <app.png>
  parts skill --install [--target repo|claude|codex|opencode|cursor|all] | --tokens | --print
  parts mcp
  parts --help | --version

BUILT-IN MODELS (usable as <file>):
  bearing-block          608-2RS Bearing Block
  cable-clip             PETG Desk Cable Clip
  electronics-enclosure  ESP32 Sensor Enclosure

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
  --dfm | --diff                     Viewport overlay mode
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
    pub params: BTreeMap<String, f32>,
    pub select_face: Option<String>,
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
            params: BTreeMap::new(),
            select_face: None,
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
        "inspect" => cmd_inspect(&tail[1..]),
        "diff" => cmd_diff(&tail[1..]),
        "notes" => cmd_notes(&tail[1..]),
        "render" => cmd_render(&tail[1..]),
        "build" => cmd_build(&tail[1..]),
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
    let changed = s.poll_watchers(now_secs);
    tx.wake_after(Duration::from_millis(400));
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
        _ => None,
    };
    sample_name
        .map(PathBuf::from)
        .filter(|p| p.is_file())
}

pub(crate) fn load_model_for_cli(
    file: &str,
    overrides: &BTreeMap<String, f32>,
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
    } else {
        let path = resolve_existing_path(file)?;
        let (d, s, _) = load_doc_from_path(&path)?;
        (d, s)
    };

    if (lower == "electronics-enclosure" || lower == "electronics-enclosure.parts")
        && let ModelKind::External(ref p) = doc.model_kind
        && !p.is_file()
    {
        doc.model_kind = ModelKind::ElectronicsEnclosure;
    }

    let mesh = match &doc.model_kind {
        ModelKind::External(path) => parts_geom::load_external_cad(path)?,
        _ => parts_lang::build_scene_for_doc(&doc, overrides, 0.0)?,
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
    let mut json = false;
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--strict" => {
                strict = true;
                i += 1;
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
        eprintln!("usage: parts check <file> [--strict] [--json] [--param k=v ...]");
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
    let cal = parts_proof::default_calibration();
    let report = parts_proof::evaluate(&doc, &mesh, &effective, &cal);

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
}

fn cmd_inspect(args: &[String]) -> i32 {
    let mut positional = Vec::new();
    let mut json = false;

    for arg in args {
        match arg.as_str() {
            "--json" => json = true,
            a if a.starts_with('-') => {
                eprintln!("error: unknown option '{a}' for inspect");
                return 2;
            }
            p => positional.push(p.to_string()),
        }
    }

    let Some(file) = positional.first() else {
        eprintln!("usage: parts inspect <file> [face] [--json]");
        return 2;
    };
    let face_query = positional.get(1);

    let (doc, mesh, _) = match load_model_for_cli(file, &BTreeMap::new()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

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
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--views" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --views requires a value");
                    return 2;
                };
                match v.to_ascii_lowercase().as_str() {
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
                }
                i += 2;
            }
            "--dfm" => {
                opts.mode = RenderMode::DfmOverhang;
                i += 1;
            }
            "--changes" | "--diff" => {
                opts.mode = RenderMode::SpatialDiff;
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
                opts.section_axis = axis;
                i += 2;
            }
            "--section-frac" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --section-frac requires a number");
                    return 2;
                };
                let Ok(f) = v.parse::<f32>() else {
                    eprintln!("error: invalid --section-frac '{v}'");
                    return 2;
                };
                opts.section_frac = f.clamp(0.05, 0.95);
                i += 2;
            }
            "--explode" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --explode requires a number");
                    return 2;
                };
                let Ok(f) = v.parse::<f32>() else {
                    eprintln!("error: invalid --explode '{v}'");
                    return 2;
                };
                opts.explode = f.clamp(0.0, 2.0);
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
            "--select" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --select requires a face path");
                    return 2;
                };
                select_face = Some(v.clone());
                i += 2;
            }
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
            "--width" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    eprintln!("error: --width requires an integer");
                    return 2;
                };
                opts.width = v.clamp(128, 4096);
                i += 2;
            }
            "--height" => {
                let Some(v) = args.get(i + 1).and_then(|s| s.parse::<u32>().ok()) else {
                    eprintln!("error: --height requires an integer");
                    return 2;
                };
                opts.height = v.clamp(128, 4096);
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

    let (_, mesh, _) = match load_model_for_cli(&file, &overrides) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };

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
        match args[i].as_str() {
            "--format" | "-f" => {
                let Some(v) = args.get(i + 1) else {
                    eprintln!("error: --format requires step|3mf|stl");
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
        eprintln!("usage: parts build <file> --format step|3mf|stl [--param k=v ...] -o <out>");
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

    let out_path = out_path.unwrap_or_else(|| {
        let stem = Path::new(&file)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model");
        PathBuf::from("exports").join(format!("{stem}.{fmt}"))
    });

    if let Err(e) = export_mesh_to_path(&mesh, &fmt, &out_path) {
        eprintln!("error: export failed: {e}");
        return 2;
    }
    println!(
        "Built {} ({} · {:.1} g) -> {}",
        doc.title,
        fmt.to_ascii_uppercase(),
        mesh.total_mass_g,
        out_path.display()
    );
    0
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
    state.tab = opts.tab;
    for (k, v) in &opts.params {
        state.set_param_exact(k, *v);
    }
    state.set_render_mode(opts.mode);
    if let Ok(mut vp) = state.viewport.lock() {
        vp.section_axis = opts.section;
        vp.section_frac = opts.section_frac;
        vp.explode = opts.explode;
        vp.dirty = true;
    }
    if let Some(face) = &opts.select_face {
        state.select_face_by_path(face);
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
