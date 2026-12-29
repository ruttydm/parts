#![forbid(unsafe_code)]

//! Phase 6 Wave 3 (`P6.3` / `GIN-5854`) — 20-Design Unseen Declarative Hardware Gauntlet.
//!
//! Proves that `parts 2.1.0` compiles, verifies (`parts check --strict`), simulates
//! (modal, drop, magnetics, CHT thermal, LBM CFD, nonlinear, adjoint DAG gradients),
//! slices, CNC-checks, unfolds (DXF R12 + 1:1 Cut PDF), exports (STEP AP242 + URDF),
//! and headlessly renders 20 diverse real-world mechanical designs authored in 100% pure
//! declarative `.parts 1` with ZERO `model = ...` built-in shortcuts.

use parts_geom::check_part_interference;
use parts_lang::{ModelKind, build_scene_for_doc, parse_parts};
use serde_json::Value;
use std::collections::{BTreeMap, HashSet};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

static TMP_SEQ: AtomicUsize = AtomicUsize::new(1);

fn parts_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_parts"))
}

fn temp_dir(tag: &str) -> PathBuf {
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "parts-gauntlet20-{tag}-{}-{seq}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    ));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn write_design(dir: &Path, filename: &str, src: &str) -> PathBuf {
    let path = dir.join(filename);
    std::fs::write(&path, src).expect("write .parts file");
    path
}

fn run_parts(args: &[&str]) -> std::process::Output {
    Command::new(parts_bin())
        .args(args)
        .output()
        .unwrap_or_else(|e| panic!("failed to invoke parts {:?}: {e}", args))
}

fn assert_declarative_watertight_and_strict_check(
    id: usize,
    name: &str,
    src: &str,
    dir: &Path,
) -> (PathBuf, parts_lang::PartDoc, parts_geom::SceneMesh, Value) {
    assert!(
        !src.contains("model =") && !src.contains("model="),
        "Design #{id:02} ({name}) MUST NOT use built-in `model = ...` shortcuts"
    );

    let file = write_design(dir, &format!("design_{id:02}.parts"), src);
    let doc = parse_parts(src, Some(&file))
        .unwrap_or_else(|e| panic!("Design #{id:02} ({name}) parse failed: {e}"));
    assert_eq!(
        doc.model_kind,
        ModelKind::Declarative,
        "Design #{id:02} ({name}) must parse as ModelKind::Declarative"
    );
    assert!(
        doc.unit_errors.is_empty(),
        "Design #{id:02} ({name}) #UNIT! errors: {:?}",
        doc.unit_errors
    );
    assert!(
        doc.ref_errors.is_empty(),
        "Design #{id:02} ({name}) #REF! errors: {:?}",
        doc.ref_errors
    );

    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0)
        .unwrap_or_else(|e| panic!("Design #{id:02} ({name}) scene build failed: {e}"));
    assert!(
        mesh.watertight && !mesh.parts.is_empty() && !mesh.vertices.is_empty(),
        "Design #{id:02} ({name}) scene must be watertight and non-empty"
    );
    for p in &mesh.parts {
        assert!(
            p.watertight && p.volume_mm3 > 1.0 && p.volume_mm3.is_finite(),
            "Design #{id:02} ({name}) part '{}' invalid (watertight={}, vol={})",
            p.name,
            p.watertight,
            p.volume_mm3
        );
    }
    let clashes = check_part_interference(&mesh);
    assert!(
        clashes.is_empty(),
        "Design #{id:02} ({name}) BVH interference detected: {clashes:?}"
    );

    let out = run_parts(&["check", file.to_str().unwrap(), "--strict", "--json"]);
    assert!(
        out.status.success(),
        "Design #{id:02} ({name}) failed `parts check --strict`:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let check_json: Value = serde_json::from_slice(&out.stdout).expect("valid check json");
    assert_eq!(
        check_json["passed"], true,
        "Design #{id:02} check json: {check_json}"
    );
    assert_eq!(
        check_json["fail_count"], 0,
        "Design #{id:02} fails: {check_json}"
    );
    assert_eq!(
        check_json["warn_count"], 0,
        "Design #{id:02} warns: {check_json}"
    );
    assert_eq!(check_json["watertight"], true);
    assert_eq!(check_json["clash_count"], 0);

    (file, doc, mesh, check_json)
}

fn assert_valid_non_blank_png(png_bytes: &[u8], min_colors: usize) {
    assert!(
        png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "invalid PNG signature"
    );
    let decoder = png::Decoder::new(std::io::Cursor::new(png_bytes));
    let mut reader = decoder.read_info().expect("decode PNG info");
    let mut buf = vec![0u8; reader.output_buffer_size().expect("png buf size")];
    let info = reader.next_frame(&mut buf).expect("decode PNG frame");
    assert!(
        info.width >= 320 && info.height >= 240,
        "unexpected PNG size {}x{}",
        info.width,
        info.height
    );

    let mut colors: HashSet<[u8; 3]> = HashSet::new();
    for px in buf[..info.buffer_size()]
        .as_chunks::<4>()
        .0
        .iter()
        .step_by(23)
    {
        colors.insert([px[0], px[1], px[2]]);
        if colors.len() >= min_colors {
            break;
        }
    }
    assert!(
        colors.len() >= min_colors,
        "PNG appears blank (only {} distinct sampled colors)",
        colors.len()
    );
}

fn assert_valid_ap242_step(path: &Path) {
    let txt = std::fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("failed to read AP242 STEP {}: {e}", path.display()));
    assert!(txt.contains("ISO-10303-21;"), "missing ISO-10303-21 header");
    assert!(txt.contains("AP242"), "missing AP242 schema marker");
    assert!(txt.contains("CLOSED_SHELL"), "missing CLOSED_SHELL entity");
    assert!(txt.contains("END-ISO-10303-21;"), "missing STEP terminator");
}

fn assert_valid_dxf_and_pdf(dxf_path: &Path, pdf_path: &Path) {
    let dxf = std::fs::read_to_string(dxf_path)
        .unwrap_or_else(|e| panic!("failed to read DXF {}: {e}", dxf_path.display()));
    assert!(dxf.contains("SECTION"), "invalid DXF missing SECTION");
    assert!(dxf.contains("ENTITIES"), "invalid DXF missing ENTITIES");
    assert!(dxf.contains("EOF"), "invalid DXF missing EOF");

    let pdf = std::fs::read(pdf_path)
        .unwrap_or_else(|e| panic!("failed to read PDF {}: {e}", pdf_path.display()));
    assert!(pdf.starts_with(b"%PDF-"), "invalid PDF header");
    assert!(
        pdf.len() > 400,
        "unexpectedly tiny PDF ({} bytes)",
        pdf.len()
    );
}

// ============================================================================
// 20 Pure-Declarative Real-World Mechanical Hardware Designs (`.parts 1`)
// ============================================================================

const DESIGN_01_FPV_MOTOR_ARM: &str = r##"parts 1
name = "FPV Quadcopter Motor Arm"
printer = "Bambu Lab P1S"
material = "PA12-CF"
nozzle = 0.4 mm
layer = 0.20 mm

param arm_len = 76.0 mm in 64.0..108.0 step 2.0 "Arm length"
param arm_w   = 28.0 mm in 22.0..38.0  step 1.0 "Arm width"
param arm_t   = 11.0 mm in 7.0..16.0   step 0.5 "Arm thickness"
param bolt_r  = 8.0 mm  in 6.0..10.0   step 0.5 "Motor bolt circle radius"

let tip_x = arm_len / 2 - 14 mm
let m_dx  = bolt_r * cos(45 deg)
let m_dy  = bolt_r * sin(45 deg)

part motor_arm {
  process = "print"
  material = "PA12-CF"
  color = "#2f363d"
  made by print(walls: 4, infill: 40%, supports: false)
  profile = rounded_rect(arm_len, arm_w, 12 mm)
  solid = extrude(profile, arm_t)
    |> pocket(slot(22 mm, 10 mm) |> translate(-8 mm, 0 mm), depth: 4.0 mm)
    |> bore(8.0 mm, at: (tip_x, 0 mm), depth: through)
    |> bore(3.3 mm, at: (tip_x + m_dx,  m_dy), depth: through)
    |> bore(3.3 mm, at: (tip_x - m_dx,  m_dy), depth: through)
    |> bore(3.3 mm, at: (tip_x - m_dx, -m_dy), depth: through)
    |> bore(3.3 mm, at: (tip_x + m_dx, -m_dy), depth: through)
    |> bore(3.4 mm, at: (-arm_len / 2 + 10 mm,  7 mm), depth: through)
    |> bore(3.4 mm, at: (-arm_len / 2 + 10 mm, -7 mm), depth: through)
  seam away from motor_arm.outer[0]
}

must watertight(motor_arm)
must wall >= 2.0 mm
must hold 35 N on motor_arm.top, safety_factor: 2.0
must resonate above 180 Hz
"##;

const DESIGN_02_BIKE_LIGHT_MOUNT: &str = r##"parts 1
name = "Handlebar Bike Light Quick-Release Mount"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param bar_d = 31.8 mm in 22.0..35.0 step 0.2 "Handlebar diameter"
param wall  = 5.0 mm  in 3.5..7.5   step 0.5 "Clamp wall"
param width = 22.0 mm in 16.0..32.0 step 1.0 "Mount width"

part handlebar_clamp {
  process = "print"
  material = "PETG"
  color = "#3b6e8c"
  jaw = c_jaw(bar_d, 26 mm, wall)
  solid = extrude(jaw, width)
}

part light_rail {
  process = "print"
  material = "PETG"
  color = "#d97736"
  rail_prof = rounded_rect(26 mm, 20 mm, 3 mm)
  solid = extrude(rail_prof, 8 mm)
    |> pocket(rect(12 mm, 10 mm), depth: 3.5 mm)
    |> translate(-10 mm, bar_d / 2 + wall, 0 mm)
}

assembly bike_mount {
  place handlebar_clamp at (0 mm, 0 mm, 0 mm)
  mate light_rail.bottom to handlebar_clamp.top gap: 0.2 mm
}

must watertight(handlebar_clamp, light_rail)
must no_clash(bike_mount)
must wall >= 2.0 mm
must hold 25 N on light_rail.top, safety_factor: 2.0
must survive drop 1.5 m onto concrete
"##;

const DESIGN_03_DIN_RAIL_CLIP: &str = r##"parts 1
name = "35mm DIN-Rail Industrial Relay Clip"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param clip_h = 20.0 mm in 12.0..36.0 step 1.0 "Clip extrusion height"

part din_clip {
  process = "print"
  material = "PETG"
  color = "#4f7d99"
  prof = polygon([
    (-24 mm, 0 mm),
    ( 24 mm, 0 mm),
    ( 24 mm, 18 mm),
    ( 15 mm, 18 mm),
    ( 15 mm, 14 mm),
    ( 17.8 mm, 14 mm),
    ( 17.8 mm, 9 mm),
    (-17.8 mm, 9 mm),
    (-17.8 mm, 14 mm),
    (-15 mm, 14 mm),
    (-15 mm, 18 mm),
    (-24 mm, 18 mm)
  ])
  solid = extrude(prof, clip_h)
    |> fillet(0.8 mm)
    |> bore(3.4 mm, at: (-10 mm, 4.5 mm), depth: through)
    |> bore(3.4 mm, at: ( 10 mm, 4.5 mm), depth: through)
}

must watertight(din_clip)
must wall >= 1.8 mm
"##;

const DESIGN_04_ESPRESSO_FUNNEL: &str = r##"parts 1
name = "Espresso 58mm Portafilter Dosing Funnel"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param basket_r   = 29.0 mm in 25.0..31.0 step 0.2 "Portafilter inner radius"
param magnet_gap = 0.40 mm in 0.10..1.50 step 0.05 "Magnet air gap"

part dosing_funnel {
  process = "print"
  material = "PETG"
  color = "#3a3f47"
  solid = revolve([
    (basket_r, 0 mm),
    (basket_r + 6.5 mm, 0 mm),
    (basket_r + 6.5 mm, 6 mm),
    (basket_r + 12.5 mm, 20 mm),
    (basket_r + 6.0 mm, 20 mm),
    (basket_r, 6 mm)
  ], 360 deg)
}

magnet "N52 6x3" in dosing_funnel.revolve[0]

must watertight(dosing_funnel)
must wall >= 2.0 mm
must hold 5 N on dosing_funnel.revolve[0], safety_factor: 1.5
must pull 2.0 N on dosing_funnel.revolve[0]
"##;

const DESIGN_05_RPI5_FORCED_AIR_CASE: &str = r##"parts 1
name = "Raspberry Pi 5 Forced-Air Aluminum/PETG Case"
printer = "Bambu Lab P1S + 3-Axis CNC"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param wall       = 3.0 mm  in 2.4..5.0  step 0.2 "PETG shell wall"
param fin_count  = 6 fins  in 3..10     step 1   "Heatsink fin count"
param fin_height = 14.0 mm in 8.0..20.0 step 1.0 "Heatsink fin height"
param fan_cfm    = 5.5 cfm in 2.0..10.0 step 0.5 "3010 cooling fan airflow"

part rpi_shell {
  process = "print"
  material = "PETG"
  color = "#49708a"
  solid = box(92 mm, 64 mm, 24 mm)
    |> shell(wall, wall)
}

part rpi5_pcb {
  process = "pcb"
  color = "#2f7d4d"
  solid = box(80 mm, 52 mm, 1.6 mm)
}

part al_heatsink {
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#b8c2cc"
  solid = box(40 mm, 36 mm, 10 mm)
}

assembly rpi5_unit {
  place rpi_shell at (0 mm, 0 mm, 0 mm)
  place rpi5_pcb at (0 mm, 0 mm, 4.0 mm)
  mate al_heatsink.bottom to rpi5_pcb.top gap: 0.4 mm
}

heat 12 W on rpi5_pcb.top
fan 3010 on rpi_shell.front, flow: 5.5 cfm

must watertight(rpi_shell, rpi5_pcb, al_heatsink)
must no_clash(rpi5_unit)
must wall >= 2.0 mm
must keep rpi5_pcb.top below 70 C
must keep rpi_shell.front below 55 C
"##;

const DESIGN_06_PLANETARY_GEAR_STAGE: &str = r##"parts 1
name = "Planetary 3:1 Involute Gear Reducer Stage"
printer = "Bambu Lab P1S"
material = "PA12-CF"
nozzle = 0.4 mm
layer = 0.20 mm

part sun_gear {
  process = "sheet"
  material = "5052-H32 Aluminum Sheet"
  color = "#b5bec7"
  solid = extrude(gear(teeth: 18, module: 1.5 mm, bore: 6 mm), 10 mm)
}

part carrier_plate {
  process = "print"
  material = "PA12-CF"
  color = "#3d5a80"
  solid = extrude(circle(54 mm) - circle(6.4 mm), 6 mm)
    |> bore(4.4 mm, at: (18 mm, 0 mm), depth: through)
    |> bore(4.4 mm, at: (-9 mm, 15.588 mm), depth: through)
    |> bore(4.4 mm, at: (-9 mm, -15.588 mm), depth: through)
}

assembly reducer_stage {
  place carrier_plate at (0 mm, 0 mm, 0 mm)
  mate sun_gear.bottom to carrier_plate.top gap: 0.4 mm
}

must watertight(sun_gear, carrier_plate)
must no_clash(reducer_stage)
must wall >= 2.0 mm
"##;

const DESIGN_07_OPTICAL_LENS_ADAPTER: &str = r##"parts 1
name = "M20x2.5 Optical Lens Adapter Ring"
printer = "Bambu Lab P1S"
material = "PA12-CF"
nozzle = 0.4 mm
layer = 0.20 mm

part lens_flange {
  process = "print"
  material = "PA12-CF"
  color = "#2b3036"
  solid = extrude(circle(38 mm) - circle(14 mm), 5 mm)
    |> bore(3.4 mm, at: (13 mm, 0 mm), depth: through)
    |> bore(3.4 mm, at: (-13 mm, 0 mm), depth: through)
}

part m20_barrel {
  process = "sheet"
  material = "5052-H32 Aluminum Sheet"
  color = "#c2c9d1"
  solid = thread(major_d: 20 mm, pitch: 2.5 mm, length: 10 mm)
}

assembly lens_adapter {
  place lens_flange at (0 mm, 0 mm, 0 mm)
  mate m20_barrel.bottom to lens_flange.top gap: 0.2 mm
}

must watertight(lens_flange, m20_barrel)
must no_clash(lens_adapter)
must wall >= 2.0 mm
"##;

const DESIGN_08_NEMA23_SHEET_BRACKET: &str = r##"parts 1
name = "Sheet-Metal 90 deg NEMA 23 Stepper L-Bracket"
material = "5052-H32 Aluminum Sheet"

param sheet_t = 2.0 mm in 1.5..3.0 step 0.2 "Sheet thickness"

part nema23_bracket {
  process = "sheet"
  color = "#9aa7b4"
  solid = sheet_bracket(w: 60 mm, base_l: 60 mm, flange_h: 57 mm, thickness: sheet_t, bend_r: 2.5 mm, angle: 90 deg, k_factor: 0.40, material: "5052-H32")
}

must watertight(nema23_bracket)
must wall >= 1.5 mm
"##;

const DESIGN_09_CNC_CAMERA_CHEESEPLATE: &str = r##"parts 1
name = "CNC 6061-T6 Camera Cage Cheeseplate"
material = "6061-T6 Aluminum"

param plate_w = 108.0 mm in 84.0..140.0 step 2.0 "Cheeseplate length"
param plate_d = 46.0 mm  in 36.0..64.0  step 2.0 "Cheeseplate width"
param plate_t = 10.0 mm  in 8.0..16.0   step 1.0 "Plate thickness"

part cheeseplate {
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#7c8894"
  m4_row = cylinder(4.5 mm, plate_t + 4 mm)
    |> translate(-36 mm, -14 mm, -2 mm)
    |> pattern_linear(5, 18 mm, 0 mm, 0 mm)
  m4_row2 = cylinder(4.5 mm, plate_t + 4 mm)
    |> translate(-36 mm, 14 mm, -2 mm)
    |> pattern_linear(5, 18 mm, 0 mm, 0 mm)
  solid = extrude(rounded_rect(plate_w, plate_d, 6 mm), plate_t)
    |> pocket(rounded_rect(26 mm, 14 mm, 4 mm) |> translate(-24 mm, 0 mm), depth: 4 mm)
    |> pocket(rounded_rect(26 mm, 14 mm, 4 mm) |> translate( 24 mm, 0 mm), depth: 4 mm)
    |> subtract(m4_row)
    |> subtract(m4_row2)
}

must watertight(cheeseplate)
must wall >= 2.0 mm
"##;

const DESIGN_10_NURBS_DRONE_CANOPY: &str = r##"parts 1
name = "Ergonomic Trimmed-NURBS Drone Battery Canopy"
material = "5052-H32 Aluminum Sheet"

param crown_h = 12.0 mm in 8.0..18.0 step 0.5 "Canopy crown height"

part battery_canopy {
  process = "sheet"
  color = "#5fa39c"
  solid = nurbs_canopy(w: 44 mm, d: 34 mm, crown_h: crown_h, thickness: 2.4 mm, port_d: 10 mm)
}

must watertight(battery_canopy)
must wall >= 1.6 mm
"##;

const DESIGN_11_HELICAL_SPRING_GUIDE: &str = r##"parts 1
name = "Helical Compression Spring and Guide Rod"
material = "6061-T6 Aluminum"

param coil_r = 7.0 mm in 5.0..12.0 step 0.5 "Spring coil radius"
param wire_d = 1.6 mm in 1.0..2.4  step 0.1 "Spring wire diameter"

part guide_base {
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#4b6b84"
  solid = cylinder(28 mm, 6 mm)
}

part guide_rod {
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#7a95ab"
  solid = cylinder(9.6 mm, 26 mm)
}

part coil_spring {
  process = "sheet"
  material = "5052-H32 Aluminum Sheet"
  color = "#c4ccd4"
  solid = sweep_helix(radius: coil_r, pitch: 4.5 mm, turns: 5, wire_d: wire_d)
}

assembly spring_assembly {
  place guide_base at (0 mm, 0 mm, 0 mm)
  mate guide_rod.bottom to guide_base.top gap: 0.2 mm
  place coil_spring at (0 mm, 0 mm, 6.2 mm)
}

must watertight(guide_base, guide_rod, coil_spring)
must no_clash(spring_assembly)
must wall >= 1.0 mm
"##;

const DESIGN_12_LOFTED_FAN_DUCT: &str = r##"parts 1
name = "Lofted 40mm to 60mm Cooling Fan Duct Adapter"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param duct_h  = 34.0 mm in 24.0..54.0 step 2.0 "Adapter height"
param wall    = 2.8 mm  in 2.0..4.5   step 0.2 "Duct wall"
param fan_cfm = 8.0 cfm in 3.0..15.0  step 0.5 "Cooling airflow"

part fan_duct {
  process = "print"
  material = "PETG"
  color = "#548c7e"
  solid = loft([
    (rounded_rect(60 mm, 60 mm, 6 mm), 0 mm),
    (rounded_rect(50 mm, 50 mm, 12 mm), duct_h / 2),
    (circle(40 mm), duct_h)
  ]) |> shell(wall)
}

fan 4010 on fan_duct.top, flow: 8.0 cfm

must watertight(fan_duct)
must wall >= 2.0 mm
"##;

const DESIGN_13_GIMBAL_PITCH_YOKE: &str = r##"parts 1
name = "2-Axis Gimbal Pitch Yoke Assembly"
printer = "Bambu Lab P1S"
material = "PA12-CF"
nozzle = 0.4 mm
layer = 0.20 mm

param yoke_w = 54.0 mm in 42.0..72.0 step 2.0 "Yoke span"

part gimbal_base {
  process = "print"
  material = "PA12-CF"
  color = "#3b4754"
  solid = extrude(rounded_rect(44 mm, 44 mm, 6 mm), 10 mm)
    |> bore(6.2 mm, at: (0 mm, 0 mm), depth: through)
}

part pitch_yoke {
  process = "print"
  material = "PA12-CF"
  color = "#527a96"
  yoke_prof = polygon([
    (-yoke_w / 2, 0 mm),
    ( yoke_w / 2, 0 mm),
    ( yoke_w / 2, 36 mm),
    ( yoke_w / 2 - 8 mm, 36 mm),
    ( yoke_w / 2 - 8 mm, 8 mm),
    (-(yoke_w / 2 - 8 mm), 8 mm),
    (-(yoke_w / 2 - 8 mm), 36 mm),
    (-yoke_w / 2, 36 mm)
  ])
  solid = extrude(yoke_prof, 20 mm)
    |> rotate(90 deg, 0 deg, 0 deg)
    |> translate(0 mm, 10 mm, 0 mm)
}

part camera_cradle {
  process = "print"
  material = "PA12-CF"
  color = "#d67b3e"
  solid = box(32 mm, 18 mm, 18 mm)
}

assembly gimbal_asm {
  place gimbal_base at (0 mm, 0 mm, 0 mm)
  mate pitch_yoke.outer[0] to gimbal_base.top gap: 0.4 mm
  place camera_cradle at (0 mm, 0 mm, 24 mm)
  joint yaw = revolute(gimbal_base, pitch_yoke, axis: z, origin: (0 mm, 0 mm, 10.2 mm), range: -90 deg..90 deg)
  joint pitch = revolute(pitch_yoke, camera_cradle, axis: x, origin: (0 mm, 0 mm, 33 mm), range: -45 deg..45 deg)
}

must watertight(gimbal_base, pitch_yoke, camera_cradle)
must no_clash(gimbal_asm)
must wall >= 2.0 mm
"##;

const DESIGN_14_IP65_JUNCTION_BOX: &str = r##"parts 1
name = "Bolted Waterproof IP65 Sensor Junction Box"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param box_w = 76.0 mm in 60.0..110.0 step 2.0 "Box length"
param box_d = 56.0 mm in 44.0..84.0  step 2.0 "Box width"
param box_h = 26.0 mm in 18.0..44.0  step 2.0 "Box height"
param wall  = 3.0 mm  in 2.2..5.0    step 0.2 "Shell wall"

part junction_body {
  process = "print"
  material = "PETG"
  color = "#4b6d85"
  solid = box(box_w, box_d, box_h)
    |> shell(wall, wall)
    |> boss(at: (-29 mm, -19 mm), od: 9.0 mm, bore: 3.4 mm, h: 16 mm)
    |> boss(at: ( 29 mm, -19 mm), od: 9.0 mm, bore: 3.4 mm, h: 16 mm)
    |> boss(at: (-29 mm,  19 mm), od: 9.0 mm, bore: 3.4 mm, h: 16 mm)
    |> boss(at: ( 29 mm,  19 mm), od: 9.0 mm, bore: 3.4 mm, h: 16 mm)
}

part gasket_lid {
  process = "print"
  material = "PETG"
  color = "#7798b0"
  solid = box(box_w, box_d, 4.5 mm)
    |> bore(3.4 mm, at: (-29 mm, -19 mm), depth: through)
    |> bore(3.4 mm, at: ( 29 mm, -19 mm), depth: through)
    |> bore(3.4 mm, at: (-29 mm,  19 mm), depth: through)
    |> bore(3.4 mm, at: ( 29 mm,  19 mm), depth: through)
}

assembly ip65_box {
  place junction_body at (0 mm, 0 mm, 0 mm)
  mate gasket_lid.bottom to junction_body.rim gap: 0.2 mm
}

must watertight(junction_body, gasket_lid)
must no_clash(ip65_box)
must wall >= 2.0 mm
"##;

const DESIGN_15_MGN12H_CARRIAGE_PLATE: &str = r##"parts 1
name = "Linear Rail MGN12H Carriage Adapter Plate"
material = "6061-T6 Aluminum"

param plate_w = 46.0 mm in 36.0..68.0 step 2.0 "Adapter width"
param plate_d = 46.0 mm in 36.0..68.0 step 2.0 "Adapter length"
param plate_t = 10.0 mm in 8.0..16.0  step 1.0 "Plate thickness"

part carriage_plate {
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#8694a3"
  solid = extrude(rounded_rect(plate_w, plate_d, 4 mm), plate_t)
    |> bore(3.4 mm, at: (-10 mm, -10 mm), depth: through, counterbore: (6.0 mm, 3.2 mm))
    |> bore(3.4 mm, at: ( 10 mm, -10 mm), depth: through, counterbore: (6.0 mm, 3.2 mm))
    |> bore(3.4 mm, at: (-10 mm,  10 mm), depth: through, counterbore: (6.0 mm, 3.2 mm))
    |> bore(3.4 mm, at: ( 10 mm,  10 mm), depth: through, counterbore: (6.0 mm, 3.2 mm))
    |> bore(3.0 mm, at: (  0 mm,   0 mm), depth: through)
}

must watertight(carriage_plate)
must wall >= 2.0 mm
"##;

const DESIGN_16_DRAFTED_BATTERY_DOOR: &str = r##"parts 1
name = "Drafted Injection-Moldable Battery Door"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param door_w = 56.0 mm in 42.0..74.0 step 2.0 "Door length"
param door_d = 38.0 mm in 28.0..52.0 step 2.0 "Door width"

part battery_door {
  process = "print"
  material = "PETG"
  color = "#5c6f7e"
  door = draft(rounded_rect(door_w, door_d, 5 mm), 6 mm, 2.5 deg)
  stiffener = rib(w: 22 mm, d: 4 mm, h: 8 mm, r_start: 1.2 mm, r_end: 3.0 mm)
    |> translate(0 mm, 0 mm, 5.5 mm)
  solid = door |> union(stiffener)
}

must watertight(battery_door)
must wall >= 2.0 mm
"##;

const DESIGN_17_DESK_GROMMET: &str = r##"parts 1
name = "Desk Grommet Cable Organizer"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param outer_w = 64.0 mm in 48.0..88.0 step 2.0 "Grommet width"
param outer_d = 42.0 mm in 30.0..60.0 step 2.0 "Grommet depth"
param height  = 16.0 mm in 10.0..28.0 step 1.0 "Grommet height"
param wall    = 4.0 mm  in 2.4..6.5   step 0.5 "Rim wall"

part desk_grommet {
  process = "print"
  material = "PETG"
  color = "#606c38"
  cut_slot = extrude(slot(outer_w - 2 * wall - 14 mm, 12 mm), height + 4 mm)
    |> translate(0 mm, 0 mm, -2 mm)
  solid = extrude(rounded_rect(outer_w, outer_d, 8 mm), height)
    |> fillet(1.5 mm)
    |> subtract(cut_slot)
}

must watertight(desk_grommet)
must wall >= 2.0 mm
"##;

const DESIGN_18_SPLIT_SHAFT_COLLAR: &str = r##"parts 1
name = "2-Piece Split Shaft Collar 16mm"
printer = "Bambu Lab P1S"
material = "PA12-CF"
nozzle = 0.4 mm
layer = 0.20 mm

param shaft_d  = 16.2 mm in 12.0..24.0 step 0.2 "Shaft bore diameter"
param collar_h = 14.0 mm in 10.0..22.0 step 1.0 "Collar height"

part collar_upper {
  process = "print"
  material = "PA12-CF"
  color = "#43505c"
  ring = extrude(circle(36 mm) - circle(shaft_d), collar_h)
  ear_r = box(14 mm, 12 mm, collar_h) |> translate(19 mm, 6 mm, 0 mm)
  ear_l = ear_r |> mirror(x)
  split_half = box(80 mm, 40 mm, collar_h + 4 mm) |> translate(0 mm, -19.4 mm, -2 mm)
  bolt_r = cylinder(3.4 mm, collar_h + 4 mm) |> translate(20 mm, 6 mm, -2 mm)
  bolt_l = bolt_r |> mirror(x)
  solid = ring
    |> union(ear_r)
    |> union(ear_l)
    |> subtract(split_half)
    |> subtract(bolt_r)
    |> subtract(bolt_l)
}

part collar_lower {
  process = "print"
  material = "PA12-CF"
  color = "#5d6f80"
  ring = extrude(circle(36 mm) - circle(shaft_d), collar_h)
  ear_r = box(14 mm, 12 mm, collar_h) |> translate(19 mm, 6 mm, 0 mm)
  ear_l = ear_r |> mirror(x)
  split_half = box(80 mm, 40 mm, collar_h + 4 mm) |> translate(0 mm, -19.4 mm, -2 mm)
  bolt_r = cylinder(3.4 mm, collar_h + 4 mm) |> translate(20 mm, 6 mm, -2 mm)
  bolt_l = bolt_r |> mirror(x)
  solid = ring
    |> union(ear_r)
    |> union(ear_l)
    |> subtract(split_half)
    |> subtract(bolt_r)
    |> subtract(bolt_l)
    |> mirror(y)
}

assembly split_collar {
  place collar_upper at (0 mm, 0 mm, 0 mm)
  place collar_lower at (0 mm, 0 mm, 0 mm)
}

must watertight(collar_upper, collar_lower)
must no_clash(split_collar)
must wall >= 2.0 mm
"##;

const DESIGN_19_HALL_ENDSTOP_MOUNT: &str = r##"parts 1
name = "Magnetic Hall-Effect Endstop Sensor Mount"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

param mount_w    = 52.0 mm in 40.0..72.0 step 2.0 "Mount length"
param magnet_gap = 0.40 mm in 0.10..1.50 step 0.05 "Magnet air gap"

part endstop_mount {
  process = "print"
  material = "PETG"
  color = "#457b9d"
  s_l = slot(12 mm, 3.6 mm) |> translate(-15 mm, 0 mm)
  s_r = slot(12 mm, 3.6 mm) |> translate( 15 mm, 0 mm)
  prof = rounded_rect(mount_w, 26 mm, 4 mm) - s_l - s_r
  solid = extrude(prof, 8 mm)
    |> bore(6.24 mm, at: (0 mm, 0 mm), depth: 3.5 mm)
}

magnet "N52 6x3" in endstop_mount.bore_0

must watertight(endstop_mount)
must wall >= 2.0 mm
must pull 2.0 N on endstop_mount.bore_0
"##;

const DESIGN_20_HYBRID_WRIST_BRACKET: &str = r##"parts 1
name = "Multi-Process Hybrid Robotic Wrist Bracket"
printer = "3-Axis CNC + Press Brake + PA12-CF"
material = "PA12-CF"
nozzle = 0.4 mm
layer = 0.20 mm

param base_t  = 12.0 mm in 10.0..18.0 step 1.0 "CNC base thickness"
param sheet_t = 2.0 mm  in 1.5..3.0   step 0.2 "Sheet gusset thickness"
param crown_h = 10.0 mm in 8.0..15.0  step 0.5 "Cable guide crown"

part cnc_base {
  process = "cnc"
  material = "6061-T6 Aluminum"
  color = "#8c9aa8"
  solid = extrude(rounded_rect(76 mm, 52 mm, 6 mm), base_t)
    |> pocket(rounded_rect(26 mm, 16 mm, 4 mm) |> translate(-18 mm, 0 mm), depth: 4 mm)
    |> bore(20.0 mm, at: (16 mm, 0 mm), depth: through)
    |> bore(4.5 mm, at: (-30 mm, -18 mm), depth: through)
    |> bore(4.5 mm, at: (-30 mm,  18 mm), depth: through)
}

part sheet_gusset {
  process = "sheet"
  color = "#b8c4cf"
  solid = sheet_bracket(w: 44 mm, base_l: 42 mm, flange_h: 34 mm, thickness: sheet_t, bend_r: 2.5 mm, angle: 90 deg, k_factor: 0.40, material: "5052-H32")
}

part cable_guide {
  process = "print"
  material = "PA12-CF"
  color = "#4ea38a"
  solid = nurbs_canopy(w: 36 mm, d: 28 mm, crown_h: crown_h, thickness: 2.4 mm)
    |> rotate(90 deg, 0 deg, 0 deg)
    |> translate(0 mm, 0 mm, 14 mm)
}

part encoder_pcb {
  process = "pcb"
  color = "#2f7d4d"
  solid = box(28 mm, 24 mm, 1.6 mm)
}

assembly wrist_assembly {
  place cnc_base at (0 mm, 0 mm, 0 mm)
  mate sheet_gusset.base_bottom to cnc_base.top gap: 0.3 mm
  place cable_guide at (-58 mm, 0 mm, 0 mm)
  place encoder_pcb at (0 mm, 46 mm, 0 mm)
  joint wrist = revolute(cnc_base, sheet_gusset, axis: z, origin: (16 mm, 0 mm, base_t), range: -90 deg..90 deg)
  joint guide_fix = fixed(cnc_base, cable_guide)
  joint pcb_fix = fixed(cnc_base, encoder_pcb)
}

must watertight(cnc_base, sheet_gusset, cable_guide, encoder_pcb)
must no_clash(wrist_assembly)
must wall >= 1.8 mm
"##;

// ============================================================================
// Individual Gauntlet Tests (01..20)
// ============================================================================

#[test]
fn gauntlet_01_fpv_quadcopter_motor_arm() {
    let dir = temp_dir("01-fpv");
    let (file, _, _, _) = assert_declarative_watertight_and_strict_check(
        1,
        "FPV Quadcopter Motor Arm",
        DESIGN_01_FPV_MOTOR_ARM,
        &dir,
    );

    let out = run_parts(&[
        "try",
        file.to_str().unwrap(),
        "--modal",
        "--gradients",
        "--json",
    ]);
    assert!(
        out.status.success(),
        "01 parts try failed:\n{}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true, "01 try failed: {body}");
    assert_eq!(body["modal"]["passed"], true);
    assert!(
        body["modal"]["fundamental_hz"].as_f64().unwrap() > 180.0,
        "expected modal f1 > 180 Hz, got {}",
        body["modal"]["fundamental_hz"]
    );
    let grads = body["gradients"]["gradients"].as_array().unwrap();
    assert!(!grads.is_empty(), "expected non-empty gradients");
    assert!(
        grads
            .iter()
            .any(|g| g["d_sf_dp"].as_f64().unwrap().abs() > 1e-5
                && g["d_mass_dp"].as_f64().unwrap().abs() > 1e-4),
        "expected real non-zero dSF/dp and dMass/dp gradients: {grads:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_02_handlebar_bike_light_quick_release_mount() {
    let dir = temp_dir("02-bike");
    let (file, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        2,
        "Handlebar Bike Light Quick-Release Mount",
        DESIGN_02_BIKE_LIGHT_MOUNT,
        &dir,
    );

    let clamp = mesh
        .parts
        .iter()
        .find(|p| p.name == "handlebar_clamp")
        .unwrap();
    let rail = mesh.parts.iter().find(|p| p.name == "light_rail").unwrap();
    assert!(
        (rail.bounds.min.z - (clamp.bounds.max.z + 0.2)).abs() < 0.05,
        "light_rail did not mate to handlebar_clamp.top + 0.2 mm: rail.min.z={} clamp.max.z={}",
        rail.bounds.min.z,
        clamp.bounds.max.z
    );

    let out = run_parts(&["try", file.to_str().unwrap(), "--drop", "1.5", "--json"]);
    assert!(out.status.success(), "02 drop try failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert_eq!(body["drop"]["passed"], true);
    assert_eq!(body["drop"]["orientations"].as_array().unwrap().len(), 14);
    assert!(body["drop"]["peak_deceleration_g"].as_f64().unwrap() > 10.0);
    assert!(body["drop"]["boss_shear_sf"].as_f64().unwrap() >= 1.5);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_03_din_rail_industrial_relay_clip() {
    let dir = temp_dir("03-din");
    let (file, _, _, _) = assert_declarative_watertight_and_strict_check(
        3,
        "35mm DIN-Rail Industrial Relay Clip",
        DESIGN_03_DIN_RAIL_CLIP,
        &dir,
    );

    let gcode_path = dir.join("din_clip.gcode");
    let out = run_parts(&[
        "slice",
        file.to_str().unwrap(),
        "--json",
        "-o",
        gcode_path.to_str().unwrap(),
    ]);
    assert!(out.status.success(), "03 slice failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert!(body["total_layers"].as_u64().unwrap() >= 50);
    assert!(body["g2_g3_arcs"].as_u64().unwrap() > 0);
    let gcode = std::fs::read_to_string(&gcode_path).expect("read gcode");
    assert!(gcode.contains("G1 "));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_04_espresso_portafilter_dosing_funnel() {
    let dir = temp_dir("04-espresso");
    let (file, doc, _, _) = assert_declarative_watertight_and_strict_check(
        4,
        "Espresso 58mm Portafilter Dosing Funnel",
        DESIGN_04_ESPRESSO_FUNNEL,
        &dir,
    );
    assert_eq!(doc.magnets.len(), 1);

    let out = run_parts(&["try", file.to_str().unwrap(), "--magnet", "--json"]);
    assert!(out.status.success(), "04 try --magnet failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert_eq!(body["magnet"]["passed"], true);
    assert!(body["magnet"]["pull"]["pull_force_n"].as_f64().unwrap() >= 2.0);
    assert!(body["magnet"]["hall_trigger_5mt_mm"].as_f64().unwrap() > 1.0);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_05_raspberry_pi_5_forced_air_case() {
    let dir = temp_dir("05-rpi5");
    let (file, doc, mesh, _) = assert_declarative_watertight_and_strict_check(
        5,
        "Raspberry Pi 5 Forced-Air Aluminum/PETG Case",
        DESIGN_05_RPI5_FORCED_AIR_CASE,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 3);
    assert_eq!(doc.heat_sources.len(), 1);
    assert_eq!(doc.fans.len(), 1);

    let out = run_parts(&[
        "try",
        file.to_str().unwrap(),
        "--thermal",
        "--cfd",
        "--json",
    ]);
    assert!(out.status.success(), "05 try --thermal --cfd failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    let cht = &body["thermal"]["cht"];
    assert_eq!(cht["passed"], true);
    let max_soc_c = cht["max_soc_c"].as_f64().unwrap();
    assert!(
        max_soc_c > 25.0 && max_soc_c < 70.0,
        "expected RPi5 SoC temp < 70 C, got {max_soc_c}"
    );
    let lbm = &body["cfd"]["lbm"];
    assert_eq!(lbm["converged"], true);
    assert!(lbm["mean_velocity_mps"].as_f64().unwrap() > 0.1);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_06_planetary_3to1_involute_gear_reducer_stage() {
    let dir = temp_dir("06-gear");
    let (_, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        6,
        "Planetary 3:1 Involute Gear Reducer Stage",
        DESIGN_06_PLANETARY_GEAR_STAGE,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 2);
    let carrier = mesh
        .parts
        .iter()
        .find(|p| p.name == "carrier_plate")
        .unwrap();
    let sun = mesh.parts.iter().find(|p| p.name == "sun_gear").unwrap();
    assert!(
        (sun.bounds.min.z - (carrier.bounds.max.z + 0.4)).abs() < 0.05,
        "sun_gear did not mate to carrier_plate.top + 0.4 mm"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_07_m20_optical_lens_adapter_ring() {
    let dir = temp_dir("07-lens");
    let (_, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        7,
        "M20x2.5 Optical Lens Adapter Ring",
        DESIGN_07_OPTICAL_LENS_ADAPTER,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 2);
    let flange = mesh.parts.iter().find(|p| p.name == "lens_flange").unwrap();
    let barrel = mesh.parts.iter().find(|p| p.name == "m20_barrel").unwrap();
    assert!(
        (barrel.bounds.min.z - (flange.bounds.max.z + 0.2)).abs() < 0.05,
        "m20_barrel did not mate to lens_flange.top + 0.2 mm"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_08_sheet_metal_nema23_stepper_l_bracket() {
    let dir = temp_dir("08-sheet");
    let (file, doc, _, _) = assert_declarative_watertight_and_strict_check(
        8,
        "Sheet-Metal 90 deg NEMA 23 Stepper L-Bracket",
        DESIGN_08_NEMA23_SHEET_BRACKET,
        &dir,
    );
    assert_eq!(doc.sheet_decls.len(), 1);

    let out_base = dir.join("nema23_flat");
    let out = run_parts(&[
        "unfold",
        file.to_str().unwrap(),
        "--format",
        "both",
        "-o",
        out_base.to_str().unwrap(),
        "--json",
    ]);
    assert!(out.status.success(), "08 unfold failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["dfm_passed"], true);
    assert_eq!(body["bend_count"], 1);
    let flat_w = body["flat_width_mm"].as_f64().unwrap();
    let flat_l = body["flat_length_mm"].as_f64().unwrap();
    assert!(
        (flat_w - 60.0).abs() < 0.1,
        "expected 60 mm flat width, got {flat_w}"
    );
    // Analytical K=0.40 bend deduction: 60 + 57 - (2*(2.5+2.0) - pi/2*(2.5+0.40*2.0)) = 113.1836 mm
    assert!(
        (flat_l - 113.1836).abs() < 0.1,
        "expected ~113.18 mm flat length, got {flat_l}"
    );
    let dxf_path = PathBuf::from(body["dxf_path"].as_str().unwrap());
    let pdf_path = PathBuf::from(body["pdf_path"].as_str().unwrap());
    assert_valid_dxf_and_pdf(&dxf_path, &pdf_path);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_09_cnc_6061_camera_cage_cheeseplate() {
    let dir = temp_dir("09-cnc-cage");
    let (file, _, _, _) = assert_declarative_watertight_and_strict_check(
        9,
        "CNC 6061-T6 Camera Cage Cheeseplate",
        DESIGN_09_CNC_CAMERA_CHEESEPLATE,
        &dir,
    );

    let out = run_parts(&[
        "cnc",
        file.to_str().unwrap(),
        "--mode",
        "3axis",
        "--material",
        "al6061",
        "--json",
    ]);
    assert!(out.status.success(), "09 cnc 3axis failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert!(body["accessible_face_pct"].as_f64().unwrap() >= 99.9);
    assert!(body["undercut_faces"].as_array().unwrap().is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_10_trimmed_nurbs_drone_battery_canopy() {
    let dir = temp_dir("10-nurbs");
    let (file, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        10,
        "Ergonomic Trimmed-NURBS Drone Battery Canopy",
        DESIGN_10_NURBS_DRONE_CANOPY,
        &dir,
    );
    assert!(mesh.face_by_path("battery_canopy.skin").is_some());
    assert!(mesh.face_by_path("battery_canopy.inner_skin").is_some());
    assert!(mesh.face_by_path("battery_canopy.port").is_some());

    let step_path = dir.join("canopy_ap242.step");
    let out = run_parts(&[
        "build",
        file.to_str().unwrap(),
        "--format",
        "ap242",
        "-o",
        step_path.to_str().unwrap(),
    ]);
    assert!(out.status.success(), "10 build ap242 failed");
    assert_valid_ap242_step(&step_path);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_11_helical_compression_spring_and_guide_rod() {
    let dir = temp_dir("11-spring");
    let (_, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        11,
        "Helical Compression Spring and Guide Rod",
        DESIGN_11_HELICAL_SPRING_GUIDE,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 3);
    assert!(mesh.face_by_path("coil_spring.helix").is_some());
    let base = mesh.parts.iter().find(|p| p.name == "guide_base").unwrap();
    let rod = mesh.parts.iter().find(|p| p.name == "guide_rod").unwrap();
    assert!(
        (rod.bounds.min.z - (base.bounds.max.z + 0.2)).abs() < 0.05,
        "guide_rod did not mate onto guide_base.top + 0.2 mm"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_12_lofted_cooling_fan_duct_adapter() {
    let dir = temp_dir("12-duct");
    let (file, _, _, _) = assert_declarative_watertight_and_strict_check(
        12,
        "Lofted 40mm to 60mm Cooling Fan Duct Adapter",
        DESIGN_12_LOFTED_FAN_DUCT,
        &dir,
    );

    let out = run_parts(&["try", file.to_str().unwrap(), "--cfd", "--json"]);
    assert!(out.status.success(), "12 try --cfd failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert_eq!(body["cfd"]["lbm"]["converged"], true);
    assert!(body["cfd"]["lbm"]["mean_velocity_mps"].as_f64().unwrap() > 0.1);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_13_two_axis_gimbal_pitch_yoke_assembly() {
    let dir = temp_dir("13-gimbal");
    let (file, doc, mesh, _) = assert_declarative_watertight_and_strict_check(
        13,
        "2-Axis Gimbal Pitch Yoke Assembly",
        DESIGN_13_GIMBAL_PITCH_YOKE,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 3);
    assert_eq!(doc.joints.len(), 2);

    let urdf_dir = dir.join("gimbal_urdf");
    let out = run_parts(&[
        "urdf",
        file.to_str().unwrap(),
        "-o",
        urdf_dir.to_str().unwrap(),
        "--json",
    ]);
    assert!(out.status.success(), "13 urdf failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["valid"], true);
    assert_eq!(body["validation"]["link_count"], 3);
    assert_eq!(body["validation"]["revolute_joints"], 2);
    let joints = body["joints"].as_array().unwrap();
    assert!(
        joints
            .iter()
            .any(|j| j["name"] == "pitch" && j["joint_type"] == "Revolute"),
        "expected custom `pitch` revolute joint in URDF: {joints:?}"
    );
    let urdf_xml =
        std::fs::read_to_string(body["urdf_path"].as_str().unwrap()).expect("read urdf xml");
    let val = parts_fab::validate_urdf(&urdf_xml).expect("strict validate_urdf");
    assert_eq!(val.revolute_joints, 2);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_14_bolted_waterproof_ip65_junction_box() {
    let dir = temp_dir("14-ip65");
    let (file, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        14,
        "Bolted Waterproof IP65 Sensor Junction Box",
        DESIGN_14_IP65_JUNCTION_BOX,
        &dir,
    );
    let body_p = mesh
        .parts
        .iter()
        .find(|p| p.name == "junction_body")
        .unwrap();
    let lid_p = mesh.parts.iter().find(|p| p.name == "gasket_lid").unwrap();
    assert!(
        (lid_p.bounds.min.z - (body_p.bounds.max.z + 0.2)).abs() < 0.05,
        "gasket_lid did not mate to junction_body.rim + 0.2 mm"
    );

    let out = run_parts(&["try", file.to_str().unwrap(), "--nonlinear", "--json"]);
    assert!(out.status.success(), "14 try --nonlinear failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    let nl = &body["nonlinear"];
    assert_eq!(nl["passed"], true);
    assert!(nl["bolted_flange"]["preload_per_bolt_n"].as_f64().unwrap() > 500.0);
    assert!(nl["buckling"]["critical_load_n"].as_f64().unwrap() > 100.0);
    assert!(nl["snap_fit"]["peak_insertion_force_n"].as_f64().unwrap() > 0.0);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_15_linear_rail_mgn12h_carriage_adapter_plate() {
    let dir = temp_dir("15-mgn12h");
    let (file, _, _, _) = assert_declarative_watertight_and_strict_check(
        15,
        "Linear Rail MGN12H Carriage Adapter Plate",
        DESIGN_15_MGN12H_CARRIAGE_PLATE,
        &dir,
    );

    let out = run_parts(&["cnc", file.to_str().unwrap(), "--json"]);
    assert!(out.status.success(), "15 cnc failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert!(body["accessible_face_pct"].as_f64().unwrap() >= 99.9);
    assert!(body["undercut_faces"].as_array().unwrap().is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_16_drafted_injection_moldable_battery_door() {
    let dir = temp_dir("16-door");
    let (_, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        16,
        "Drafted Injection-Moldable Battery Door",
        DESIGN_16_DRAFTED_BATTERY_DOOR,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 1);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_17_desk_grommet_cable_organizer() {
    let dir = temp_dir("17-grommet");
    let (file, _, _, _) = assert_declarative_watertight_and_strict_check(
        17,
        "Desk Grommet Cable Organizer",
        DESIGN_17_DESK_GROMMET,
        &dir,
    );

    let out = run_parts(&["try", file.to_str().unwrap(), "--gradients", "--json"]);
    assert!(out.status.success(), "17 try --gradients failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    let grads = body["gradients"]["gradients"].as_array().unwrap();
    assert!(
        grads.len() >= 2,
        "expected >= 2 geometric parameter gradients, got {grads:?}"
    );
    assert!(
        body["gradients"]["best_pareto_param"].as_str().is_some(),
        "expected best_pareto_param"
    );
    assert!(
        grads
            .iter()
            .any(|g| g["d_sf_dp"].as_f64().unwrap().abs() > 1e-3
                && g["d_mass_dp"].as_f64().unwrap().abs() > 1e-3),
        "expected real non-zero dSF/dparam and dMass/dparam: {grads:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_18_two_piece_split_shaft_collar_16mm() {
    let dir = temp_dir("18-collar");
    let (file, _, mesh, _) = assert_declarative_watertight_and_strict_check(
        18,
        "2-Piece Split Shaft Collar 16mm",
        DESIGN_18_SPLIT_SHAFT_COLLAR,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 2);

    let gcode_path = dir.join("split_collar.gcode");
    let out = run_parts(&[
        "slice",
        file.to_str().unwrap(),
        "--json",
        "-o",
        gcode_path.to_str().unwrap(),
    ]);
    assert!(out.status.success(), "18 slice failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert!(body["total_layers"].as_u64().unwrap() >= 50);
    let gcode = std::fs::read_to_string(&gcode_path).expect("read gcode");
    assert!(gcode.contains("G1 "));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_19_magnetic_hall_effect_endstop_sensor_mount() {
    let dir = temp_dir("19-hall");
    let (file, doc, _, _) = assert_declarative_watertight_and_strict_check(
        19,
        "Magnetic Hall-Effect Endstop Sensor Mount",
        DESIGN_19_HALL_ENDSTOP_MOUNT,
        &dir,
    );
    assert_eq!(doc.magnets.len(), 1);

    let out = run_parts(&["try", file.to_str().unwrap(), "--magnet", "--json"]);
    assert!(out.status.success(), "19 try --magnet failed");
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid json");
    assert_eq!(body["passed"], true);
    assert_eq!(body["magnet"]["passed"], true);
    assert!(body["magnet"]["pull"]["pull_force_n"].as_f64().unwrap() >= 2.0);
    assert!(body["magnet"]["hall_trigger_5mt_mm"].as_f64().unwrap() > 1.0);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gauntlet_20_multi_process_hybrid_robotic_wrist_bracket() {
    let dir = temp_dir("20-wrist");
    let (file, doc, mesh, _) = assert_declarative_watertight_and_strict_check(
        20,
        "Multi-Process Hybrid Robotic Wrist Bracket",
        DESIGN_20_HYBRID_WRIST_BRACKET,
        &dir,
    );
    assert_eq!(mesh.parts.len(), 4);
    assert_eq!(doc.sheet_decls.len(), 1);
    assert_eq!(doc.joints.len(), 3);

    // 1. Real 3D mate verification: sheet_gusset mated to cnc_base.top + 0.3 mm
    let base = mesh.parts.iter().find(|p| p.name == "cnc_base").unwrap();
    let gusset = mesh
        .parts
        .iter()
        .find(|p| p.name == "sheet_gusset")
        .unwrap();
    assert!(
        (gusset.bounds.min.z - (base.bounds.max.z + 0.3)).abs() < 0.05,
        "sheet_gusset did not mate cleanly onto cnc_base.top + 0.3 mm"
    );

    // 2. Sheet-metal unfold -> DXF R12 + 1:1 Cut PDF
    let unfold_base = dir.join("wrist_gusset");
    let unf_out = run_parts(&[
        "unfold",
        file.to_str().unwrap(),
        "--format",
        "both",
        "-o",
        unfold_base.to_str().unwrap(),
        "--json",
    ]);
    assert!(unf_out.status.success(), "20 unfold failed");
    let unf_json: Value = serde_json::from_slice(&unf_out.stdout).expect("valid unfold json");
    assert_eq!(unf_json["dfm_passed"], true);
    assert_valid_dxf_and_pdf(
        &PathBuf::from(unf_json["dxf_path"].as_str().unwrap()),
        &PathBuf::from(unf_json["pdf_path"].as_str().unwrap()),
    );

    // 3. URDF bundle export & strict validator check with custom `wrist` revolute joint
    let urdf_dir = dir.join("wrist_urdf");
    let urdf_out = run_parts(&[
        "urdf",
        file.to_str().unwrap(),
        "-o",
        urdf_dir.to_str().unwrap(),
        "--json",
    ]);
    assert!(urdf_out.status.success(), "20 urdf failed");
    let urdf_json: Value = serde_json::from_slice(&urdf_out.stdout).expect("valid urdf json");
    assert_eq!(urdf_json["valid"], true);
    assert_eq!(urdf_json["validation"]["link_count"], 4);
    assert_eq!(urdf_json["validation"]["revolute_joints"], 1);
    assert!(
        urdf_json["joints"]
            .as_array()
            .unwrap()
            .iter()
            .any(|j| j["name"] == "wrist" && j["joint_type"] == "Revolute"),
        "expected custom `wrist` revolute joint in URDF"
    );
    let urdf_xml =
        std::fs::read_to_string(urdf_json["urdf_path"].as_str().unwrap()).expect("read urdf");
    parts_fab::validate_urdf(&urdf_xml).expect("validate_urdf pass");

    // 4. STEP AP242 export
    let step_path = dir.join("wrist_ap242.step");
    let ap_out = run_parts(&[
        "build",
        file.to_str().unwrap(),
        "--format",
        "ap242",
        "-o",
        step_path.to_str().unwrap(),
    ]);
    assert!(ap_out.status.success(), "20 build ap242 failed");
    assert_valid_ap242_step(&step_path);

    // 5. Headless quad-view PNG render
    let png_path = dir.join("wrist_quad.png");
    let ren_out = run_parts(&[
        "render",
        file.to_str().unwrap(),
        "--views",
        "quad",
        "--width",
        "1280",
        "--height",
        "840",
        "-o",
        png_path.to_str().unwrap(),
    ]);
    assert!(ren_out.status.success(), "20 render --views quad failed");
    let png_bytes = std::fs::read(&png_path).expect("read quad png");
    assert_valid_non_blank_png(&png_bytes, 16);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// Regression test for eval bugfix: `|> subtract(...) |> bore(...)` stays watertight
// ============================================================================

#[test]
fn regression_post_boolean_bore_stays_watertight() {
    let dir = temp_dir("reg-bool-bore");
    let src = r#"parts 1
name = "Post-Boolean Bore Regression"
material = "PETG"
part plate {
  process = "print"
  slot_l = extrude(slot(12 mm, 3.6 mm), 12 mm) |> translate(-15 mm, 0 mm, -2 mm)
  slot_r = extrude(slot(12 mm, 3.6 mm), 12 mm) |> translate( 15 mm, 0 mm, -2 mm)
  solid = extrude(rounded_rect(52 mm, 26 mm, 4 mm), 8 mm)
    |> subtract(slot_l)
    |> subtract(slot_r)
    |> bore(6.24 mm, at: (0 mm, 0 mm), depth: 3.5 mm)
}
must watertight(plate)
must wall >= 2.0 mm
"#;
    let (_, _, _, _) = assert_declarative_watertight_and_strict_check(
        99,
        "Post-Boolean Bore Regression",
        src,
        &dir,
    );
    let _ = std::fs::remove_dir_all(&dir);
}
