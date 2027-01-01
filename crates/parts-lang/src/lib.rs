#![forbid(unsafe_code)]

pub mod ast;
pub mod dag;
pub mod decompile;
pub mod eval;
pub mod factory;
pub mod hardware;
pub mod modules;
pub mod partdown;
pub mod stdlib;
pub mod units;
pub mod v4_dsl;
pub mod v6_dsl;
pub mod v7_dsl;
pub mod v8_dsl;

pub use ast::{FanDecl, HeatDecl, JointDecl, MagnetDecl, MotorDecl, SheetDecl, SheetFlangeDecl};
pub use dag::{DagCache, DagStats, FeatureGraph, FeatureNode};
pub use decompile::{
    DecompileOptions, DecompileReport, decompile_step_features, decompile_step_file,
};
pub use factory::*;
pub use hardware::{HardwareSpec, all_hardware_specs, lookup_sku};
pub use modules::{
    BoardDecl, CamDecl, HardwarePackItem, HardwarePackManifest, LatticeDecl, ResolvedProject,
    SketchConstraint, SketchDecl, SketchEntity, UseDecl, UseTarget, WireRouteDecl,
    evaluate_doc_harness, evaluate_doc_sketches, load_doc_boards, parse_pack_toml,
    resolve_project_imports,
};
pub use partdown::{is_partdown_source, parse_partdown2};
pub use stdlib::{
    StdHardwareCatalog, StdMatingFrame, StdPartSpec, list_std_parts, resolve_std_part,
};
pub use units::{Quantity, UnitDim, UnitEnv, closest_match, eval_expr, levenshtein};
pub use v4_dsl::*;
pub use v6_dsl::*;
pub use v7_dsl::*;
pub use v8_dsl::*;

use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use toml_edit::{ArrayOfTables, DocumentMut, Item, Table, value};

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ModelKind {
    BearingBlock,
    CableClip,
    ElectronicsEnclosure,
    GearedLatch,
    ServoBracket,
    ActuatorPod,
    #[default]
    Declarative,
    External(PathBuf),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamSpec {
    pub name: String,
    pub value: f32,
    pub default: f32,
    pub min: f32,
    pub max: f32,
    pub step: f32,
    pub unit: String,
    pub label: String,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoughtSku {
    pub name: String,
    pub sku: String,
    pub label: String,
    pub qty: u32,
    pub unit_cost_eur: f32,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MustRule {
    pub raw: String,
    pub line: usize,
    pub summary: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PartDoc {
    pub source_path: Option<PathBuf>,
    pub title: String,
    pub model_kind: ModelKind,
    pub source: String,
    pub params: Vec<ParamSpec>,
    pub bought: Vec<BoughtSku>,
    pub must_rules: Vec<MustRule>,
    pub printer_profile: String,
    pub material: String,
    pub nozzle_mm: f32,
    pub layer_mm: f32,
    #[serde(default)]
    pub face_source_lines: BTreeMap<String, usize>,
    #[serde(default)]
    pub unit_errors: Vec<String>,
    #[serde(default)]
    pub ref_errors: Vec<String>,
    #[serde(default)]
    pub heat_sources: Vec<HeatDecl>,
    #[serde(default)]
    pub fans: Vec<FanDecl>,
    #[serde(default)]
    pub magnets: Vec<MagnetDecl>,
    #[serde(default)]
    pub motors: Vec<MotorDecl>,
    #[serde(default)]
    pub sheet_decls: Vec<SheetDecl>,
    #[serde(default)]
    pub joints: Vec<JointDecl>,
    #[serde(default)]
    pub uses: Vec<UseDecl>,
    #[serde(default)]
    pub boards: Vec<BoardDecl>,
    #[serde(default)]
    pub wires: Vec<WireRouteDecl>,
    #[serde(default)]
    pub lattices: Vec<LatticeDecl>,
    #[serde(default)]
    pub sketches: Vec<SketchDecl>,
    #[serde(default)]
    pub cam_setup: Option<CamDecl>,
}

impl PartDoc {
    pub fn default_params(&self) -> BTreeMap<String, f32> {
        self.params
            .iter()
            .map(|p| (p.name.clone(), p.default))
            .collect()
    }

    pub fn current_params(&self) -> BTreeMap<String, f32> {
        self.params
            .iter()
            .map(|p| (p.name.clone(), p.value))
            .collect()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReviewPin {
    pub id: String,
    pub face: String,
    pub author: String,
    pub text: String,
    pub resolved: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SidecarView {
    pub camera_yaw: Option<f32>,
    pub camera_pitch: Option<f32>,
    pub camera_distance: Option<f32>,
    pub pins: Vec<ReviewPin>,
}

const SAMPLE_BEARING_BLOCK: &str = r#"parts 0.1

# 608-2RS Pillow-Block Bearing Housing
name     = "608-2RS Bearing Block"
model    = "bearing_block"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric dimensions (live sliders; Keep surgically rewrites one token)
param bore_d = 22.20 mm in 21.80..23.00 step 0.02 "Bearing seat Ø"
param pitch  = 54.0 mm  in 32.0..72.0   step 1.0  "Bolt pitch"
param wall   = 5.0 mm   in 1.4..9.0     step 0.5  "Tower wall"
param height = 32.0 mm  in 24.0..48.0   step 1.0  "Center height"
param depth  = 18.0 mm  in 12.0..30.0   step 1.0  "Block depth"

# Off-the-shelf bought hardware (exact solids + BOM costing)
buy bearing = "skf/608-2rs"  x 1 @ 2.40 "SKF 608-2RS Bearing"
buy bolts   = "din912/m4x12" x 2 @ 0.18 "M4×12 Socket Head Cap Screw"

# Inline physical proofs (checked by `parts check`)
must watertight(housing)
must fit(bearing in housing.seat, gap: 0.04..0.24 mm)
must no_clash(housing, bolts)
must wall >= 1.6 mm
must hold 35 N radial on housing.seat, safety_factor: 2.0
"#;

const SAMPLE_CABLE_CLIP: &str = r#"parts 0.1

# Hinged PETG Desk Cable Clip with M3 Heat-Set Insert
name     = "PETG Desk Cable Clip"
model    = "cable_clip"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric dimensions (live sliders; Keep surgically rewrites one token)
param desk  = 26.0 mm in 18.0..38.0 step 0.5 "Desk thickness"
param cable = 6.5 mm  in 3.5..10.5  step 0.5 "Cable diameter"
param wall  = 4.0 mm  in 1.4..7.0   step 0.5 "Clamp wall"
param width = 18.0 mm in 12.0..28.0 step 1.0 "Clip width"

# Off-the-shelf bought hardware (exact solids + BOM costing)
buy insert = "ruthex/rx-m3x5.7" x 1 @ 0.22 "Ruthex M3×5.7 Heat-Set Insert"
buy pin    = "din912/m3x20"     x 1 @ 0.14 "M3×20 Steel Hinge Pin"

# Inline physical proofs (checked by `parts check`)
must watertight(clamp, latch)
must fit(insert in clamp.insert_bore)
must swing_clear(latch, 0..115 deg)
must wall >= 1.6 mm
must hold 18 N snap on latch.lip, safety_factor: 1.8
"#;

const SAMPLE_ELECTRONICS_ENCLOSURE: &str = r#"parts 1

# Parametric PETG ESP32 Sensor Enclosure with Ruthex M3 Inserts & Vented Lid
name     = "ESP32 Sensor Enclosure"
model    = "electronics_enclosure"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric dimensions (live sliders; Keep surgically rewrites one token)
param length   = 78.0 mm in 48.0..180.0 step 1.0 "Enclosure length"
param width    = 52.0 mm in 36.0..140.0 step 1.0 "Enclosure width"
param height   = 26.0 mm in 16.0..80.0  step 1.0 "Total height"
param wall     = 2.8 mm  in 1.6..6.0    step 0.2 "Shell wall"
param corner_r = 6.0 mm  in 2.4..14.0   step 0.5 "Corner radius"

# Off-the-shelf bought hardware (exact solids + BOM costing)
buy inserts = "ruthex/rx-m3x5.7" x 4 @ 0.14 "Ruthex M3×5.7 Heat-Set Insert"
buy screws  = "din912/m3x10"     x 4 @ 0.12 "M3×10 Socket Head Cap Screw"

# Inline physical proofs (checked by `parts check`)
must watertight(enclosure_body, enclosure_lid)
must no_clash(enclosure_body, enclosure_lid, screws, inserts)
must wall >= 1.8 mm
must fit(inserts in body.boss[0])
must printable(overhang <= 48 deg)
"#;

const SAMPLE_GEARED_LATCH: &str = r#"parts 1

# Articulated Geared Compliant Latch Mechanism (involute cam gear + pinion + spring pawl)
name     = "Geared Compliant Latch"
model    = "geared_latch"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric dimensions (live sliders; Keep surgically rewrites one token)
param gear_module = 1.6 mm  in 1.2..2.4  step 0.1  "Gear module"
param teeth       = 14 t    in 10..20    step 1    "Cam teeth"
param wall        = 3.6 mm  in 2.0..6.0  step 0.2  "Housing wall"
param clearance   = 0.25 mm in 0.10..0.50 step 0.05 "Tooth clearance"
param width       = 16.0 mm in 12.0..24.0 step 1.0  "Mechanism width"

# Off-the-shelf hardware (exact solids + BOM costing)
buy pins   = "din6325/d3x16-steel" x 2 @ 0.22 "DIN 6325 Ø3×16 Hardened Dowel Pin"
buy screws = "din912/m3x10"        x 2 @ 0.12 "M3×10 Socket Head Cap Screw"

# Inline physical proofs (checked by `parts check` & `parts try --test all`)
must watertight(latch_body, cam_gear, drive_knob)
must no_clash(latch_body, cam_gear, drive_knob, pins, screws)
must wall >= 1.8 mm
must fit(pins in body.pivot_cam)
must hold 20 N on cam.hook, safety_factor: 1.8

build geared_latch {
  step "Press pivot dowel pins"  install pins   into body.pivot_cam  tool: "arbor press / pliers"
  step "Mesh cam & pinion gears" install cam_gear into body.pivot_cam tool: "by hand"
  step "Fasten housing mounts"   fasten  screws into body.mount_l    tool: "2.5 mm hex key"
}
"#;

const SAMPLE_SERVO_BRACKET: &str = r#"parts 1

# Precision CNC 6061-T6 + 5052-H32 Sheet-Metal + Trimmed-NURBS Servo Bracket (v1.0 Flagship)
name     = "Precision CNC Servo Bracket"
model    = "servo_bracket"
printer  = "3-Axis CNC + Press Brake + PA12-CF"
material = "6061-T6 Aluminum"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric engineering dimensions (live sliders; Keep surgically rewrites one token)
param base_length    = 84.0 mm in 72.0..120.0 step 1.0  "Base length"
param base_width     = 56.0 mm in 48.0..80.0  step 1.0  "Base width"
param base_thickness = 14.0 mm in 10.0..24.0  step 1.0  "Base thickness"
param bore_d         = 20.0 mm in 16.0..26.0  step 0.05 "H7/g6 bearing bore Ø"
param pocket_depth   = 6.0 mm  in 3.0..10.0   step 0.5  "CNC pocket depth"
param pocket_r       = 4.0 mm  in 2.0..5.5    step 0.5  "Pocket corner R"
param sheet_t        = 2.0 mm  in 1.2..3.5    step 0.2  "5052-H32 sheet thickness"
param bend_r         = 2.5 mm  in 1.5..5.0    step 0.5  "Inside bend radius"
param rib_r_start    = 1.5 mm  in 1.0..3.5    step 0.25 "Rib fillet start R"
param rib_r_end      = 4.0 mm  in 1.5..5.0    step 0.25 "Rib fillet end R"
param port_d         = 10.0 mm in 6.0..16.0   step 0.5  "NURBS cable port Ø"

# Off-the-shelf hardware (exact solids + BOM costing)
buy bearing = "skf/608-2rs"  x 1 @ 3.80 "Precision Sealed Servo Bearing (Ø20 g6)"
buy bolts   = "din912/m4x12" x 4 @ 0.18 "M4×12 12.9 Socket Head Cap Screw"

# Inline physical & manufacturing proofs (checked by `parts check` & exported as AP242 PMI)
must watertight(cnc_base, sheet_gusset, nurbs_shroud)
must no_clash(cnc_base, sheet_gusset, nurbs_shroud, bearing, bolts)
must fit(bearing in cnc_base.bearing_bore, gap: 0.00..0.04 mm)
must wall >= 2.0 mm
must hold 120 N radial on cnc_base.bearing_bore, safety_factor: 2.5

build servo_bracket {
  step "Ream Ø20 H7 bearing bore"  machine cnc_base.bearing_bore   tool: "Ø20 H7 carbide reamer"
  step "Bend 5052-H32 L-gusset"    bend    sheet_gusset.bend_line  tool: "R2.5 V-die press brake"
  step "Press servo bearing"       install bearing into cnc_base.bearing_bore tool: "arbor press"
  step "Fasten gusset & base"      fasten  bolts   into sheet_gusset.flange_top tool: "3 mm hex key"
}
"#;

const SAMPLE_ACTUATOR_POD: &str = r#"parts 1

# Forced-Air Cooled Robotic Actuator Pod (v2.0 Multi-Physics Flagship)
name     = "Forced-Air Robotic Actuator Pod"
model    = "actuator_pod"
printer  = "Bambu Lab P1S + 3-Axis CNC"
material = "PA12-CF"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric engineering dimensions (live sliders; Keep surgically rewrites one token)
param wall        = 3.2 mm   in 2.0..5.5   step 0.2  "Housing wall"
param fin_count   = 6 fins   in 3..12      step 1    "Heatsink fins"
param fin_height  = 14.0 mm  in 6.0..18.0  step 1.0  "Fin height"
param fan_cfm     = 6.5 cfm  in 2.0..12.0  step 0.5  "4010 fan airflow"
param magnet_gap  = 0.40 mm  in 0.10..2.00 step 0.05 "Magnet air gap"
param flange_t    = 4.5 mm   in 2.5..8.0   step 0.5  "Mounting flange"
param load_torque = 0.45 N*m in 0.10..2.00 step 0.05 "Actuator torque"

# Off-the-shelf hardware (exact solids + BOM costing)
buy fan    = "sunon/mf40101v1" x 1 @ 4.80 "Sunon 4010 Axial Cooling Fan"
buy magnet = "kj/d42-n52"      x 1 @ 0.65 "K&J N52 Ø6×3 mm Neodymium Magnet"
buy bolts  = "din912/m3x10"    x 4 @ 0.12 "M3×10 Socket Head Cap Screw"

# v2.0 Multi-Physics boundary declarations (CFD/CHT, Magnetics, Drivetrain)
heat   15 W on pcb_soc.die
fan    4010 on pod_housing.intake, flow: 6.5 cfm
magnet "N52 6x3" in mag_lid.magnet
motor  "NEMA17-42mm" on pod_housing.flange, torque: 0.45 N*m

# Multi-physics physical & manufacturing proofs
must watertight(pod_housing, al_heatsink, pcb_soc, mag_lid)
must no_clash(pod_housing, al_heatsink, pcb_soc, intake_fan, mag_lid, lid_magnet, bolts)
must wall >= 2.0 mm
must hold 45 N radial on pod_housing.flange, safety_factor: 2.0
must keep pcb_soc.die below 75 C
must keep pod_housing.wall below 60 C
must keep warp below 0.25 mm
must resonate above 180 Hz
must survive drop 1.5 m onto concrete
must pull 2.0 N on mag_lid.magnet
must assemble 99.5% across 15..55 C

build actuator_pod {
  step "Seat 15 W control PCB"    install pcb_soc     into pod_housing.inner  tool: "by hand"
  step "Bond 6061-T6 heatsink"    install al_heatsink into pcb_soc.die        tool: "thermal pad"
  step "Mount 4010 cooling fan"   install fan         into pod_housing.intake tool: "2.5 mm hex key"
  step "Press N52 latch magnet"   install magnet      into mag_lid.magnet     tool: "arbor press"
  step "Fasten pod to actuator"   fasten  bolts       into pod_housing.flange tool: "2.5 mm hex key"
}
"#;

pub fn sample_bearing_block_source() -> &'static str {
    SAMPLE_BEARING_BLOCK
}

pub fn sample_cable_clip_source() -> &'static str {
    SAMPLE_CABLE_CLIP
}

pub fn sample_electronics_enclosure_source() -> &'static str {
    SAMPLE_ELECTRONICS_ENCLOSURE
}

/// Parse a `.parts` (0.1 / 1 / 3) or Partdown 2 (`.part`) source into a `PartDoc`.
/// Automatically delegates to `parse_partdown2` when `is_partdown_source(source, path)` is true.
pub fn parse_parts(source: &str, path: Option<&Path>) -> Result<PartDoc, String> {
    if is_partdown_source(source, path) {
        return parse_partdown2(source, path);
    }
    parse_parts_inner(source, path, false)
}

pub(crate) fn parse_parts_inner(
    source: &str,
    path: Option<&Path>,
    allow_partdown: bool,
) -> Result<PartDoc, String> {
    let (mut prog, v3) = modules::parse(source, allow_partdown, &BTreeMap::new())?;

    let title = prog.title.clone().unwrap_or_else(|| {
        path.and_then(|p| p.file_stem())
            .and_then(|s| s.to_str())
            .unwrap_or("Untitled Part")
            .to_string()
    });

    let model_kind = if !prog.parts.is_empty()
        || !prog.imports.is_empty()
        || prog.is_partdown
        || (v3.any() && prog.model_name.is_none())
    {
        ModelKind::Declarative
    } else {
        match prog.model_name.as_deref().map(|s| s.to_ascii_lowercase()) {
            Some(ref m) if m == "bearing_block" || m == "bearing-block" => ModelKind::BearingBlock,
            Some(ref m) if m == "cable_clip" || m == "cable-clip" => ModelKind::CableClip,
            Some(ref m) if m == "electronics_enclosure" || m == "electronics-enclosure" => {
                ModelKind::ElectronicsEnclosure
            }
            Some(ref m) if m == "geared_latch" || m == "geared-latch" => ModelKind::GearedLatch,
            Some(ref m)
                if m == "servo_bracket"
                    || m == "servo-bracket"
                    || m == "cnc-bracket"
                    || m == "cnc_bracket" =>
            {
                ModelKind::ServoBracket
            }
            Some(ref m) if m == "actuator_pod" || m == "actuator-pod" || m == "pod" => {
                ModelKind::ActuatorPod
            }
            Some(other) => {
                let p = other.strip_prefix("external:").unwrap_or(&other);
                let pb = PathBuf::from(p);
                if pb.is_relative()
                    && let Some(src_dir) = path.and_then(|sp| sp.parent())
                {
                    ModelKind::External(src_dir.join(pb))
                } else {
                    ModelKind::External(pb)
                }
            }
            None => {
                let lower_t = title.to_ascii_lowercase();
                if lower_t.contains("actuator") || lower_t.contains("pod") {
                    ModelKind::ActuatorPod
                } else if lower_t.contains("servo") || lower_t.contains("cnc") {
                    ModelKind::ServoBracket
                } else if lower_t.contains("geared") || lower_t.contains("latch") {
                    ModelKind::GearedLatch
                } else if lower_t.contains("enclosure") || lower_t.contains("esp32") {
                    ModelKind::ElectronicsEnclosure
                } else if lower_t.contains("cable") || lower_t.contains("clip") {
                    ModelKind::CableClip
                } else {
                    ModelKind::BearingBlock
                }
            }
        }
    };

    let mut face_source_lines = BTreeMap::new();
    let mut ref_errors = Vec::new();
    let mut sheet_decls = Vec::new();
    let unit_errors = prog.unit_errors.clone();

    match &model_kind {
        ModelKind::Declarative => {
            // Compile once at default params to enforce dimensional `#UNIT!` checking,
            // populate exact `face_source_lines`, capture any `#REF!` errors, and collect `sheet_decls`!
            let evaluated = eval::eval_program(&prog, &BTreeMap::new(), path)?;
            face_source_lines = evaluated.face_source_lines;
            ref_errors = evaluated.ref_errors;
            sheet_decls = evaluated.sheet_decls;
        }
        ModelKind::BearingBlock => {
            populate_bearing_block_source_lines(&prog, &mut face_source_lines);
        }
        ModelKind::CableClip => {
            populate_cable_clip_source_lines(&prog, &mut face_source_lines);
        }
        ModelKind::ElectronicsEnclosure => {
            populate_enclosure_source_lines(&prog, &mut face_source_lines);
        }
        ModelKind::GearedLatch => {
            populate_geared_latch_source_lines(&prog, &mut face_source_lines);
        }
        ModelKind::ServoBracket => {
            populate_servo_bracket_source_lines(&prog, &mut face_source_lines);
        }
        ModelKind::ActuatorPod => {
            populate_actuator_pod_source_lines(&prog, &mut face_source_lines);
        }
        ModelKind::External(_) => {}
    }

    // A standalone parse supplies BOM and face provenance without reading
    // external module files. Project resolution refreshes these for overrides.
    for u in &v3.uses {
        if let UseTarget::Std(name) = &u.target {
            let (solid, spec) = resolve_std_part(name, &u.overrides)
                .map_err(|e| format!("line {}: {e}", u.line))?;
            for face in solid.faces {
                face_source_lines.insert(face.path.replacen(name, &u.alias, 1), u.line);
            }
            prog.bought.push(BoughtSku {
                name: u.alias.clone(),
                sku: spec.sku,
                label: spec.name,
                qty: 1,
                unit_cost_eur: spec.unit_cost_eur,
                line: u.line,
            });
        }
    }
    for b in &v3.boards {
        modules::register_board_face_source_lines(&mut face_source_lines, &b.alias, b.line);
    }

    let mut joints = prog.joints;
    if let Some(ref asm) = prog.assembly {
        joints.extend(asm.joints.clone());
    }

    Ok(PartDoc {
        source_path: path.map(Path::to_path_buf),
        title,
        model_kind,
        source: source.to_string(),
        params: prog.params,
        bought: prog.bought,
        must_rules: prog.must_rules,
        printer_profile: prog
            .printer_profile
            .unwrap_or_else(|| "Bambu Lab P1S".into()),
        material: prog
            .material
            .or_else(|| prog.parts.iter().find_map(|p| p.material.clone()))
            .unwrap_or_else(|| "PETG".into()),
        nozzle_mm: prog.nozzle_mm.unwrap_or(0.4),
        layer_mm: prog.layer_mm.unwrap_or(0.20),
        face_source_lines,
        unit_errors,
        ref_errors,
        heat_sources: prog.heat_sources,
        fans: prog.fans,
        magnets: prog.magnets,
        motors: prog.motors,
        sheet_decls,
        joints,
        uses: v3.uses,
        boards: v3.boards,
        wires: v3.wires,
        lattices: v3.lattices,
        sketches: v3.sketches,
        cam_setup: v3.cam_setup,
    })
}

fn param_line(prog: &ast::PartsProgram, name: &str) -> Option<usize> {
    prog.params.iter().find(|p| p.name == name).map(|p| p.line)
}

fn buy_line(prog: &ast::PartsProgram, name: &str) -> Option<usize> {
    prog.bought.iter().find(|b| b.name == name).map(|b| b.line)
}

fn populate_bearing_block_source_lines(
    prog: &ast::PartsProgram,
    map: &mut BTreeMap<String, usize>,
) {
    if let Some(l) = param_line(prog, "bore_d") {
        map.insert("housing.seat".into(), l);
        map.insert("housing.seat_rim_front".into(), l);
        map.insert("housing.seat_rim_back".into(), l);
    }
    if let Some(l) = param_line(prog, "pitch") {
        map.insert("housing.mounts[left]".into(), l);
        map.insert("housing.mounts[right]".into(), l);
    }
    if let Some(l) = param_line(prog, "wall") {
        map.insert("housing".into(), l);
        map.insert("housing.tower".into(), l);
        map.insert("housing.rib_left".into(), l);
        map.insert("housing.rib_right".into(), l);
    }
    if let Some(l) = param_line(prog, "height") {
        map.insert("housing.base_top".into(), l);
        map.insert("housing.base_bottom".into(), l);
        map.insert("housing.base_side".into(), l);
    }
    if let Some(l) = param_line(prog, "depth") {
        map.insert("housing.tower_front".into(), l);
        map.insert("housing.tower_back".into(), l);
    }
    if let Some(l) = buy_line(prog, "bearing") {
        map.insert("bearing".into(), l);
        map.insert("bearing.outer_race".into(), l);
        map.insert("bearing.inner_race".into(), l);
        map.insert("bearing.seal_front".into(), l);
        map.insert("bearing.seal_back".into(), l);
    }
    if let Some(l) = buy_line(prog, "bolts") {
        map.insert("bolt_left".into(), l);
        map.insert("bolt_right".into(), l);
        map.insert("bolt_left.head".into(), l);
        map.insert("bolt_right.head".into(), l);
    }
}

fn populate_cable_clip_source_lines(prog: &ast::PartsProgram, map: &mut BTreeMap<String, usize>) {
    if let Some(l) = param_line(prog, "wall") {
        map.insert("clamp".into(), l);
        map.insert("clamp.neck".into(), l);
    }
    if let Some(l) = param_line(prog, "desk") {
        map.insert("clamp.top".into(), l);
        map.insert("clamp.bottom".into(), l);
    }
    if let Some(l) = param_line(prog, "cable") {
        map.insert("clamp.cradle".into(), l);
        map.insert("latch.lip".into(), l);
    }
    if let Some(l) = param_line(prog, "width") {
        map.insert("clamp.side".into(), l);
        map.insert("latch".into(), l);
    }
    if let Some(l) = buy_line(prog, "insert") {
        map.insert("clamp.insert_bore".into(), l);
        map.insert("insert_m3".into(), l);
        map.insert("insert_m3.outer".into(), l);
    }
    if let Some(l) = buy_line(prog, "pin") {
        map.insert("clamp.hinge_bore".into(), l);
        map.insert("latch.pivot_bore".into(), l);
        map.insert("pin_m3".into(), l);
        map.insert("pin_m3.shaft".into(), l);
    }
}

fn populate_enclosure_source_lines(prog: &ast::PartsProgram, map: &mut BTreeMap<String, usize>) {
    if let Some(l) = param_line(prog, "wall") {
        map.insert("enclosure_body".into(), l);
        map.insert("body.outer".into(), l);
        map.insert("body.inner".into(), l);
        map.insert("body.rim".into(), l);
        map.insert("body.floor".into(), l);
        map.insert("body.bottom".into(), l);
    }
    if let Some(l) = param_line(prog, "length") {
        map.insert("enclosure_lid".into(), l);
        map.insert("lid.top".into(), l);
        map.insert("lid.bottom".into(), l);
    }
    if let Some(l) = param_line(prog, "height").or_else(|| param_line(prog, "wall")) {
        map.insert("body.usbc_port".into(), l);
        for i in 0..4 {
            map.insert(format!("body.standoff[{i}]"), l);
            map.insert(format!("body.standoff[{i}]_outer"), l);
            map.insert(format!("body.standoff[{i}]_top"), l);
        }
    }
    if let Some(l) = buy_line(prog, "inserts") {
        for i in 0..4 {
            map.insert(format!("body.boss[{i}]"), l);
            map.insert(format!("body.boss[{i}]_outer"), l);
            map.insert(format!("body.boss[{i}]_top"), l);
        }
        for tag in ["fl", "fr", "rl", "rr"] {
            map.insert(format!("insert_{tag}"), l);
        }
    }
    if let Some(l) = buy_line(prog, "screws") {
        for i in 0..4 {
            map.insert(format!("lid.mount[{i}]"), l);
        }
        for tag in ["fl", "fr", "rl", "rr"] {
            map.insert(format!("screw_{tag}"), l);
        }
    }
}

fn populate_geared_latch_source_lines(prog: &ast::PartsProgram, map: &mut BTreeMap<String, usize>) {
    if let Some(l) = param_line(prog, "gear_module") {
        map.insert("cam_gear".into(), l);
        map.insert("cam.hook".into(), l);
        map.insert("cam.teeth".into(), l);
        map.insert("cam.hub".into(), l);
        map.insert("cam.rear_face".into(), l);
        map.insert("cam.step_face".into(), l);
        map.insert("cam.front_face".into(), l);
    }
    if let Some(l) = param_line(prog, "teeth").or_else(|| param_line(prog, "gear_module")) {
        map.insert("drive_knob".into(), l);
        map.insert("knob.teeth".into(), l);
        map.insert("knob.grip".into(), l);
        map.insert("knob.rear_face".into(), l);
        map.insert("knob.step_face".into(), l);
        map.insert("knob.front_face".into(), l);
    }
    if let Some(l) = param_line(prog, "wall") {
        map.insert("latch_body".into(), l);
        map.insert("body.housing".into(), l);
        map.insert("body.pawl".into(), l);
        map.insert("body.base_bottom".into(), l);
    }
    if let Some(l) = param_line(prog, "clearance").or_else(|| buy_line(prog, "pins")) {
        map.insert("cam.pivot_bore".into(), l);
        map.insert("knob.pivot_bore".into(), l);
    }
    if let Some(l) = buy_line(prog, "pins") {
        map.insert("body.pivot_cam".into(), l);
        map.insert("body.pivot_knob".into(), l);
        map.insert("pin_cam".into(), l);
        map.insert("pin_cam.shaft".into(), l);
        map.insert("pin_knob".into(), l);
        map.insert("pin_knob.shaft".into(), l);
    }
    if let Some(l) = buy_line(prog, "screws") {
        map.insert("body.mount_l".into(), l);
        map.insert("body.mount_r".into(), l);
        map.insert("screw_l".into(), l);
        map.insert("screw_l.head".into(), l);
        map.insert("screw_l.shank".into(), l);
        map.insert("screw_r".into(), l);
        map.insert("screw_r.head".into(), l);
        map.insert("screw_r.shank".into(), l);
    }
}

fn populate_servo_bracket_source_lines(
    prog: &ast::PartsProgram,
    map: &mut BTreeMap<String, usize>,
) {
    if let Some(l) = param_line(prog, "base_length") {
        map.insert("cnc_base".into(), l);
        map.insert("cnc_base.outer".into(), l);
    }
    if let Some(l) = param_line(prog, "base_thickness").or_else(|| param_line(prog, "base_width")) {
        map.insert("cnc_base.top".into(), l);
        map.insert("cnc_base.bottom".into(), l);
    }
    if let Some(l) = param_line(prog, "bore_d") {
        map.insert("cnc_base.bearing_bore".into(), l);
        map.insert("cnc_base.bearing_chamfer".into(), l);
    }
    if let Some(l) = param_line(prog, "pocket_depth").or_else(|| param_line(prog, "pocket_r")) {
        map.insert("cnc_base.pocket_left".into(), l);
        map.insert("cnc_base.pocket_right".into(), l);
    }
    if let Some(l) = param_line(prog, "rib_r_start").or_else(|| param_line(prog, "rib_r_end")) {
        map.insert("cnc_base.rib_fillet".into(), l);
        map.insert("cnc_base.rib".into(), l);
    }
    if let Some(l) = param_line(prog, "sheet_t") {
        map.insert("sheet_gusset".into(), l);
        map.insert("sheet_gusset.flange_top".into(), l);
        map.insert("sheet_gusset.flange_bottom".into(), l);
        map.insert("sheet_gusset.wall_front".into(), l);
        map.insert("sheet_gusset.wall_back".into(), l);
        map.insert("sheet_gusset.hole".into(), l);
        map.insert("sheet_gusset.edge".into(), l);
    }
    if let Some(l) = param_line(prog, "bend_r").or_else(|| param_line(prog, "sheet_t")) {
        map.insert("sheet_gusset.bend_line".into(), l);
        map.insert("sheet_gusset.bend_outer".into(), l);
    }
    if let Some(l) = param_line(prog, "port_d") {
        map.insert("nurbs_shroud".into(), l);
        map.insert("nurbs_shroud.skin".into(), l);
        map.insert("nurbs_shroud.inner_skin".into(), l);
        map.insert("nurbs_shroud.rim".into(), l);
        map.insert("nurbs_shroud.port".into(), l);
    }
    if let Some(l) = buy_line(prog, "bearing") {
        map.insert("bearing".into(), l);
        map.insert("bearing.outer_race".into(), l);
        map.insert("bearing.inner_race".into(), l);
        map.insert("bearing.seal_top".into(), l);
        map.insert("bearing.seal_bottom".into(), l);
    }
    if let Some(l) = buy_line(prog, "bolts") {
        for tag in ["fl", "fr", "rl", "rr"] {
            map.insert(format!("cnc_base.mount_{tag}"), l);
            map.insert(format!("bolt_{tag}"), l);
            map.insert(format!("bolt_{tag}.head"), l);
            map.insert(format!("bolt_{tag}.shank"), l);
        }
    }
}

fn populate_actuator_pod_source_lines(prog: &ast::PartsProgram, map: &mut BTreeMap<String, usize>) {
    if let Some(l) = param_line(prog, "wall") {
        map.insert("pod_housing".into(), l);
        map.insert("pod_housing.wall".into(), l);
        map.insert("pod_housing.bottom".into(), l);
        map.insert("pod_housing.inner".into(), l);
        map.insert("pod_housing.exhaust".into(), l);
    }
    if let Some(l) = param_line(prog, "flange_t").or_else(|| param_line(prog, "load_torque")) {
        map.insert("pod_housing.flange".into(), l);
    }
    if let Some(l) = param_line(prog, "fin_count").or_else(|| param_line(prog, "fin_height")) {
        map.insert("al_heatsink".into(), l);
        map.insert("al_heatsink.fins".into(), l);
        map.insert("al_heatsink.base".into(), l);
    }
    if let Some(l) = prog
        .heat_sources
        .first()
        .map(|h| h.line)
        .or_else(|| param_line(prog, "wall"))
    {
        map.insert("pcb_soc".into(), l);
        map.insert("pcb_soc.die".into(), l);
        map.insert("pcb_soc.board".into(), l);
    }
    if let Some(l) = buy_line(prog, "fan").or_else(|| param_line(prog, "fan_cfm")) {
        map.insert("pod_housing.intake".into(), l);
        map.insert("intake_fan".into(), l);
        map.insert("intake_fan.shroud".into(), l);
        map.insert("intake_fan.bore".into(), l);
        map.insert("intake_fan.hub".into(), l);
    }
    if let Some(l) = buy_line(prog, "magnet").or_else(|| param_line(prog, "magnet_gap")) {
        map.insert("mag_lid".into(), l);
        map.insert("mag_lid.top".into(), l);
        map.insert("mag_lid.bottom".into(), l);
        map.insert("mag_lid.side".into(), l);
        map.insert("mag_lid.snap_lip".into(), l);
        map.insert("mag_lid.magnet".into(), l);
        map.insert("lid_magnet".into(), l);
        map.insert("lid_magnet.outer".into(), l);
        map.insert("lid_magnet.pole_top".into(), l);
        map.insert("lid_magnet.pole_bottom".into(), l);
    }
    if let Some(l) = buy_line(prog, "bolts") {
        for tag in ["fl", "fr", "rl", "rr"] {
            map.insert(format!("pod_housing.mount[{tag}]"), l);
            map.insert(format!("bolt_{tag}"), l);
            map.insert(format!("bolt_{tag}.head"), l);
            map.insert(format!("bolt_{tag}.shank"), l);
        }
    }
}

pub fn rewrite_param_in_source(source: &str, name: &str, new_value: f32) -> Result<String, String> {
    let mut out = String::with_capacity(source.len() + 16);
    let mut replaced = false;

    for chunk in source.split_inclusive('\n') {
        let (line_body, line_ending) = if let Some(stripped) = chunk.strip_suffix("\r\n") {
            (stripped, "\r\n")
        } else if let Some(stripped) = chunk.strip_suffix('\n') {
            (stripped, "\n")
        } else {
            (chunk, "")
        };

        if !replaced && let Some(updated) = try_rewrite_param_line(line_body, name, new_value) {
            out.push_str(&updated);
            out.push_str(line_ending);
            replaced = true;
            continue;
        }
        out.push_str(chunk);
    }

    if !replaced {
        return Err(format!("parameter `{name}` not found in `.parts` source"));
    }
    Ok(out)
}

fn try_rewrite_param_line(line: &str, target_name: &str, new_value: f32) -> Option<String> {
    let bytes = line.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;

    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    if !line[i..].starts_with("param") {
        return None;
    }
    i += "param".len();
    if i >= len || !bytes[i].is_ascii_whitespace() {
        return None;
    }
    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }

    let id_start = i;
    while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
        i += 1;
    }
    if &line[id_start..i] != target_name {
        return None;
    }

    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    if i >= len || bytes[i] != b'=' {
        return None;
    }
    i += 1;
    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }

    let num_start = i;
    if i < len && (bytes[i] == b'+' || bytes[i] == b'-') {
        i += 1;
    }
    let mut saw_digit = false;
    while i < len && bytes[i].is_ascii_digit() {
        saw_digit = true;
        i += 1;
    }
    if i < len && bytes[i] == b'.' {
        i += 1;
        while i < len && bytes[i].is_ascii_digit() {
            saw_digit = true;
            i += 1;
        }
    }
    if !saw_digit {
        return None;
    }
    let old_token = &line[num_start..i];
    let formatted = format_matching_precision(new_value, old_token);

    let mut rebuilt = String::with_capacity(line.len() + 8);
    rebuilt.push_str(&line[..num_start]);
    rebuilt.push_str(&formatted);
    rebuilt.push_str(&line[i..]);
    Some(rebuilt)
}

fn format_matching_precision(val: f32, old_token: &str) -> String {
    let old_dec = old_token
        .split_once('.')
        .map(|(_, frac)| frac.len())
        .unwrap_or(0);
    for dec in old_dec..=3 {
        let s = format!("{val:.dec$}");
        if let Ok(parsed) = s.parse::<f32>()
            && (parsed - val).abs() < 5e-4
        {
            return s;
        }
    }
    format!("{val:.3}")
}

fn sidecar_path_for(model_path: &Path) -> PathBuf {
    model_path.with_extension("view.toml")
}

fn default_pins_for(model_path: &Path) -> SidecarView {
    let lower = model_path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if lower.contains("bearing") {
        SidecarView {
            camera_yaw: Some(0.72),
            camera_pitch: Some(0.44),
            camera_distance: Some(132.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "housing.seat".into(),
                    author: "Rutger".into(),
                    text: "Verify 608-2RS press clearance (+0.06 mm printed gap after 0.14 mm PETG shrink).".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "housing.mounts[left]".into(),
                    author: "Rutger".into(),
                    text: "Confirm M4 DIN 912 socket head clears tower outer wall + 3 mm hex key access.".into(),
                    resolved: false,
                },
            ],
        }
    } else if lower.contains("cable") || lower.contains("clip") {
        SidecarView {
            camera_yaw: Some(0.68),
            camera_pitch: Some(0.42),
            camera_distance: Some(115.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "clamp.insert_bore".into(),
                    author: "Rutger".into(),
                    text: "Drawn Ø4.14 mm pilot yields printed Ø4.00 mm for Ruthex M3x5.7 heat-set insert.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "latch.lip".into(),
                    author: "Rutger".into(),
                    text: "Check snap-fit retention overhang and PETG Z-layer safety factor under 18 N pull.".into(),
                    resolved: false,
                },
            ],
        }
    } else if lower.contains("enclosure") || lower.contains("electronics") {
        SidecarView {
            camera_yaw: Some(0.78),
            camera_pitch: Some(0.46),
            camera_distance: Some(148.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "body.usbc_port".into(),
                    author: "Rutger".into(),
                    text: "Verify USB-C shroud clearance (9.4×3.8 mm slot) aligns with ESP32 board on 5 mm standoffs.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "body.boss[0]".into(),
                    author: "Rutger".into(),
                    text: "Confirm Ruthex M3×5.7 brass heat-set insert pilot (Ø4.14 mm drawn → Ø4.00 mm printed) seats flush.".into(),
                    resolved: false,
                },
            ],
        }
    } else if lower.contains("geared") || lower.contains("latch") {
        SidecarView {
            camera_yaw: Some(0.66),
            camera_pitch: Some(0.36),
            camera_distance: Some(128.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "cam.hook".into(),
                    author: "Rutger".into(),
                    text: "Verify 20 N latch-hook pull load keeps PETG cam root above SF 1.8 and swings clear across 0..95 deg.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "body.pawl".into(),
                    author: "Rutger".into(),
                    text: "Confirm compliant cantilever spring pawl engages cam gear cleanly with +0.25 mm clearance and zero clash.".into(),
                    resolved: false,
                },
            ],
        }
    } else if lower.contains("servo") || lower.contains("cnc-bracket") {
        SidecarView {
            camera_yaw: Some(0.72),
            camera_pitch: Some(0.42),
            camera_distance: Some(142.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "cnc_base.bearing_bore".into(),
                    author: "Rutger".into(),
                    text: "Verify Ø20.00 H7/g6 bearing bore (+0.021 / 0.000 mm, Ra 0.8 um, perpendicularity 0.02 mm to Datum A).".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "sheet_gusset.bend_line".into(),
                    author: "Rutger".into(),
                    text: "Confirm 2.0 mm 5052-H32 90 deg bend (R2.5 inside radius, K=0.40) clears rear M4 SHCS heads with relief notches.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-3".into(),
                    face: "nurbs_shroud.port".into(),
                    author: "Rutger".into(),
                    text: "Check trimmed-NURBS lofted cable shroud Ø10 mm pass-through cutout clears servo harness smoothly.".into(),
                    resolved: false,
                },
            ],
        }
    } else if lower.starts_with("actuator-pod") || lower.starts_with("actuator_pod") {
        SidecarView {
            camera_yaw: Some(0.68),
            camera_pitch: Some(0.42),
            camera_distance: Some(158.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "pcb_soc.die".into(),
                    author: "Rutger".into(),
                    text: "Verify 15 W SoC die stays strictly below 75 C under 6.5 CFM 4010 forced-air cooling across 6× 6061-T6 heatsink fins.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "mag_lid.magnet".into(),
                    author: "Rutger".into(),
                    text: "Confirm N52 Ø6×3 mm recessed magnet pocket holds >= 2.0 N keeper pull force across 0.40 mm air gap with snap-lip latch retention.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-3".into(),
                    face: "pod_housing.flange".into(),
                    author: "Rutger".into(),
                    text: "Check 4× M3×10 bolted mounting tabs clear PA12-CF sidewalls, carry 0.45 N*m NEMA 17 torque, and survive 1.5 m concrete drop.".into(),
                    resolved: false,
                },
            ],
        }
    } else {
        SidecarView::default()
    }
}

pub fn load_sidecar(model_path: &Path) -> SidecarView {
    let sp = sidecar_path_for(model_path);
    let Ok(raw) = fs::read_to_string(&sp) else {
        return default_pins_for(model_path);
    };
    let Ok(doc) = raw.parse::<DocumentMut>() else {
        return default_pins_for(model_path);
    };

    let mut view = SidecarView::default();
    if let Some(cam) = doc.get("camera").and_then(Item::as_table) {
        view.camera_yaw = cam.get("yaw").and_then(toml_f32);
        view.camera_pitch = cam.get("pitch").and_then(toml_f32);
        view.camera_distance = cam.get("distance").and_then(toml_f32);
    }
    if let Some(pins) = doc.get("pins").and_then(Item::as_array_of_tables) {
        for tbl in pins.iter() {
            let id = tbl
                .get("id")
                .and_then(Item::as_str)
                .unwrap_or("pin")
                .to_string();
            let face = tbl
                .get("face")
                .and_then(Item::as_str)
                .unwrap_or("")
                .to_string();
            let author = tbl
                .get("author")
                .and_then(Item::as_str)
                .unwrap_or("reviewer")
                .to_string();
            let text = tbl
                .get("text")
                .and_then(Item::as_str)
                .unwrap_or("")
                .to_string();
            let resolved = tbl.get("resolved").and_then(Item::as_bool).unwrap_or(false);
            if !face.is_empty() || !text.is_empty() {
                view.pins.push(ReviewPin {
                    id,
                    face,
                    author,
                    text,
                    resolved,
                });
            }
        }
    }
    view
}

pub fn save_sidecar(model_path: &Path, sidecar: &SidecarView) -> Result<(), String> {
    let sp = sidecar_path_for(model_path);
    let mut doc = DocumentMut::new();

    if sidecar.camera_yaw.is_some()
        || sidecar.camera_pitch.is_some()
        || sidecar.camera_distance.is_some()
    {
        let mut cam = Table::new();
        if let Some(y) = sidecar.camera_yaw {
            cam["yaw"] = value(f64::from(y));
        }
        if let Some(p) = sidecar.camera_pitch {
            cam["pitch"] = value(f64::from(p));
        }
        if let Some(d) = sidecar.camera_distance {
            cam["distance"] = value(f64::from(d));
        }
        doc["camera"] = Item::Table(cam);
    }

    if !sidecar.pins.is_empty() {
        let mut arr = ArrayOfTables::new();
        for pin in &sidecar.pins {
            let mut tbl = Table::new();
            tbl["id"] = value(pin.id.as_str());
            tbl["face"] = value(pin.face.as_str());
            tbl["author"] = value(pin.author.as_str());
            tbl["text"] = value(pin.text.as_str());
            tbl["resolved"] = value(pin.resolved);
            arr.push(tbl);
        }
        doc["pins"] = Item::ArrayOfTables(arr);
    }

    if let Some(parent) = sp.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create sidecar dir: {e}"))?;
    }
    fs::write(&sp, doc.to_string())
        .map_err(|e| format!("failed to write sidecar '{}': {e}", sp.display()))
}

/// Build with the current parameter values and zero joint displacement.
pub fn build_scene(doc: &PartDoc) -> Result<SceneMesh, String> {
    build_scene_for_doc(doc, &BTreeMap::new(), 0.)
}

pub fn build_scene_from_path(path: &Path) -> Result<SceneMesh, String> {
    let source = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    build_scene(&parse_parts(&source, Some(path))?)
}

pub fn build_scene_incremental(
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
    cache: &mut DagCache,
) -> Result<(SceneMesh, DagStats), String> {
    // External files can change without changing the importing source. Never
    // reuse the v2 root hash for a v3 module tree.
    if doc.uses.is_empty()
        && doc.boards.is_empty()
        && doc.wires.is_empty()
        && doc.lattices.is_empty()
        && doc.sketches.is_empty()
        && doc.cam_setup.is_none()
        && !doc.source.contains("part \"")
    {
        return dag::build_scene_incremental(doc, overrides, latch_deg, cache);
    }
    let start = std::time::Instant::now();
    let mesh = build_scene_for_doc(doc, overrides, latch_deg)?;
    Ok((
        mesh,
        DagStats {
            total_nodes: 1,
            cache_hits: 0,
            cache_misses: 1,
            rebuild_ms: start.elapsed().as_secs_f32() * 1000.,
        },
    ))
}

pub fn build_scene_for_doc(
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> Result<SceneMesh, String> {
    if doc.uses.is_empty() {
        let base_mesh = build_local_scene(doc, overrides, latch_deg)?;
        if doc.boards.is_empty() && doc.lattices.is_empty() && doc.wires.is_empty() {
            return Ok(base_mesh);
        }
        let eff_doc = if !overrides.is_empty() && !doc.source.is_empty() {
            let mut merged = doc.current_params();
            for (k, v) in overrides {
                merged.insert(k.clone(), *v);
            }
            let is_pd = is_partdown_source(&doc.source, doc.source_path.as_deref());
            let mut cloned = doc.clone();
            if let Ok((_, decls)) = modules::parse(&doc.source, is_pd, &merged) {
                cloned.boards = decls.boards;
                cloned.wires = decls.wires;
                cloned.lattices = decls.lattices;
                cloned.sketches = decls.sketches;
                cloned.cam_setup = decls.cam_setup;
            }
            std::borrow::Cow::Owned(cloned)
        } else {
            std::borrow::Cow::Borrowed(doc)
        };
        let base_dir = eff_doc.source_path.as_deref().and_then(Path::parent);
        return Ok(modules::augment_scene_with_v3_decls(
            &eff_doc, base_dir, base_mesh,
        ));
    }
    let path = doc
        .source_path
        .as_deref()
        .unwrap_or(Path::new("untitled.parts"));
    Ok(modules::resolve(path, doc, overrides, latch_deg)?.mesh)
}

fn build_local_scene(
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> Result<SceneMesh, String> {
    let mut merged = doc.current_params();
    for (k, v) in overrides {
        merged.insert(k.clone(), *v);
    }
    let baseline = doc.default_params();

    match &doc.model_kind {
        ModelKind::BearingBlock => Ok(parts_geom::build_bearing_block(&merged, Some(&baseline))),
        ModelKind::CableClip => Ok(parts_geom::build_cable_clip(
            &merged,
            latch_deg,
            Some(&baseline),
        )),
        ModelKind::ElectronicsEnclosure => Ok(parts_geom::build_electronics_enclosure(
            &merged,
            Some(&baseline),
        )),
        ModelKind::GearedLatch => Ok(parts_geom::build_geared_latch(
            &merged,
            latch_deg,
            Some(&baseline),
        )),
        ModelKind::ServoBracket => {
            let sp = servo_bracket_params_from_map(&merged);
            Ok(parts_geom::build_servo_bracket(&sp))
        }
        ModelKind::ActuatorPod => {
            let ap = actuator_pod_params_from_map(&merged);
            Ok(parts_geom::build_actuator_pod(&ap))
        }
        ModelKind::Declarative => {
            let is_pd = is_partdown_source(&doc.source, doc.source_path.as_deref());
            let (prog, _) = modules::parse(&doc.source, is_pd, &merged)?;
            let mut evaluated = eval::eval_program(&prog, &merged, doc.source_path.as_deref())?;
            if latch_deg.abs() > 1e-4 && !doc.joints.is_empty() {
                apply_declarative_joints(&mut evaluated.mesh, &doc.joints, latch_deg);
            }
            Ok(evaluated.mesh)
        }
        ModelKind::External(path) => parts_geom::load_external_cad(path),
    }
}

/// Transform child part geometry for declarative `joint` declarations (`revolute`, `prismatic`,
/// `helical`) so custom `.parts` assemblies articulate live in 3D when `joint_value != 0`.
pub fn apply_declarative_joints(mesh: &mut SceneMesh, joints: &[ast::JointDecl], joint_value: f32) {
    if joint_value.abs() <= 1e-4 || joints.is_empty() {
        return;
    }

    let rotate_vec = |v: parts_geom::Vec3, axis: parts_geom::Vec3, rad: f32| -> parts_geom::Vec3 {
        let (s, c) = rad.sin_cos();
        let k_dot_v = axis.dot(v);
        let k_cross_v = axis.cross(v);
        v.scale(c)
            .add(k_cross_v.scale(s))
            .add(axis.scale(k_dot_v * (1.0 - c)))
    };

    let mut any_transformed = false;
    for joint in joints {
        let kind_l = joint.kind.to_ascii_lowercase();
        if kind_l == "fixed" {
            continue;
        }
        let child_ids: Vec<u32> = mesh
            .parts
            .iter()
            .filter(|p| p.name == joint.child)
            .map(|p| p.part_id)
            .collect();
        if child_ids.is_empty() {
            continue;
        }

        let raw_axis = parts_geom::Vec3::from_array(joint.axis);
        let axis = if raw_axis.len_sq() > 1e-8 {
            raw_axis.normalize()
        } else {
            parts_geom::Vec3::Z
        };
        let origin = parts_geom::Vec3::from_array(joint.origin_mm);
        let val = if (joint.range_max - joint.range_min).abs() > 1e-4 {
            joint_value.clamp(joint.range_min, joint.range_max)
        } else {
            joint_value
        };

        let xform_pt = |p: parts_geom::Vec3| -> parts_geom::Vec3 {
            match kind_l.as_str() {
                "prismatic" => p.add(axis.scale(val)),
                "helical" => {
                    let rad = val.to_radians();
                    let rel = p.sub(origin);
                    origin
                        .add(rotate_vec(rel, axis, rad))
                        .add(axis.scale(val * 0.05))
                }
                _ => {
                    // revolute (default)
                    let rad = val.to_radians();
                    let rel = p.sub(origin);
                    origin.add(rotate_vec(rel, axis, rad))
                }
            }
        };

        let xform_dir = |d: parts_geom::Vec3| -> parts_geom::Vec3 {
            match kind_l.as_str() {
                "prismatic" => d,
                _ => rotate_vec(d, axis, val.to_radians()).normalize(),
            }
        };

        any_transformed = true;
        for v in &mut mesh.vertices {
            if child_ids.contains(&v.part_id) {
                v.pos = xform_pt(parts_geom::Vec3::from_array(v.pos)).to_array();
                v.normal = xform_dir(parts_geom::Vec3::from_array(v.normal)).to_array();
            }
        }
        for e in &mut mesh.edges {
            if child_ids.contains(&e.part_id) {
                e.a = xform_pt(parts_geom::Vec3::from_array(e.a)).to_array();
                e.b = xform_pt(parts_geom::Vec3::from_array(e.b)).to_array();
            }
        }
        for f in &mut mesh.faces {
            if child_ids.contains(&f.part_id) {
                f.centroid = xform_pt(f.centroid);
                f.normal = xform_dir(f.normal);
                f.kind = match f.kind {
                    parts_geom::SurfaceKind::Cylinder { radius, axis: ca } => {
                        parts_geom::SurfaceKind::Cylinder {
                            radius,
                            axis: xform_dir(ca),
                        }
                    }
                    parts_geom::SurfaceKind::Torus {
                        major_radius,
                        minor_radius,
                        axis: ta,
                    } => parts_geom::SurfaceKind::Torus {
                        major_radius,
                        minor_radius,
                        axis: xform_dir(ta),
                    },
                    other => other,
                };
            }
        }
        for p in &mut mesh.parts {
            if child_ids.contains(&p.part_id) {
                let mut pb = parts_geom::Aabb::EMPTY;
                for v in &mesh.vertices {
                    if v.part_id == p.part_id {
                        pb.include_point(parts_geom::Vec3::from_array(v.pos));
                    }
                }
                if pb.is_valid() {
                    p.bounds = pb;
                }
            }
        }
    }

    if any_transformed {
        let mut all = parts_geom::Aabb::EMPTY;
        for p in &mesh.parts {
            all.include_aabb(p.bounds);
        }
        if all.is_valid() {
            mesh.bounds = all;
        }
    }
}

pub fn servo_bracket_params_from_map(
    params: &BTreeMap<String, f32>,
) -> parts_geom::ServoBracketParams {
    let d = parts_geom::ServoBracketParams::default();
    let get = |k: &str, fallback: f32| params.get(k).copied().unwrap_or(fallback);
    parts_geom::ServoBracketParams {
        base_length_mm: get("base_length", d.base_length_mm).clamp(72.0, 120.0),
        base_width_mm: get("base_width", d.base_width_mm).clamp(48.0, 80.0),
        base_thickness_mm: get("base_thickness", d.base_thickness_mm).clamp(10.0, 24.0),
        bore_diameter_mm: get("bore_d", d.bore_diameter_mm).clamp(16.0, 26.0),
        pocket_depth_mm: get("pocket_depth", d.pocket_depth_mm).clamp(3.0, 10.0),
        pocket_corner_r_mm: get("pocket_r", d.pocket_corner_r_mm).clamp(2.0, 5.5),
        sheet_thickness_mm: get("sheet_t", d.sheet_thickness_mm).clamp(1.2, 3.5),
        bend_radius_mm: get("bend_r", d.bend_radius_mm).clamp(1.5, 5.0),
        rib_fillet_r_start_mm: get("rib_r_start", d.rib_fillet_r_start_mm).clamp(1.0, 3.5),
        rib_fillet_r_end_mm: get("rib_r_end", d.rib_fillet_r_end_mm).clamp(1.5, 5.0),
        shroud_port_d_mm: get("port_d", d.shroud_port_d_mm).clamp(6.0, 16.0),
    }
}

pub fn actuator_pod_params_from_map(
    params: &BTreeMap<String, f32>,
) -> parts_geom::ActuatorPodParams {
    let d = parts_geom::ActuatorPodParams::default();
    let get = |k: &str, fallback: f32| params.get(k).copied().unwrap_or(fallback);
    parts_geom::ActuatorPodParams {
        wall_mm: get("wall", d.wall_mm).clamp(2.0, 5.5),
        fin_count: get("fin_count", d.fin_count as f32)
            .round()
            .clamp(3.0, 12.0) as u32,
        fin_height_mm: get("fin_height", d.fin_height_mm).clamp(6.0, 18.0),
        fan_cfm: get("fan_cfm", d.fan_cfm).clamp(2.0, 12.0),
        magnet_gap_mm: get("magnet_gap", d.magnet_gap_mm).clamp(0.10, 2.0),
        flange_t_mm: get("flange_t", d.flange_t_mm).clamp(2.5, 8.0),
        load_torque_nm: get("load_torque", d.load_torque_nm).clamp(0.10, 2.0),
    }
}

pub fn sample_geared_latch_source() -> &'static str {
    SAMPLE_GEARED_LATCH
}

pub fn sample_servo_bracket_source() -> &'static str {
    SAMPLE_SERVO_BRACKET
}

pub fn sample_actuator_pod_source() -> &'static str {
    SAMPLE_ACTUATOR_POD
}

/// Built-in sample lookup by name or alias (e.g. `"servo-bracket"`, `"actuator-pod"`).
pub fn builtin_sample_source(name: &str) -> Option<&'static str> {
    let key = name
        .trim()
        .to_ascii_lowercase()
        .strip_suffix(".parts")
        .unwrap_or(&name.trim().to_ascii_lowercase())
        .to_string();
    match key.as_str() {
        "bearing-block" | "bearing_block" => Some(SAMPLE_BEARING_BLOCK),
        "cable-clip" | "cable_clip" => Some(SAMPLE_CABLE_CLIP),
        "electronics-enclosure" | "electronics_enclosure" => Some(SAMPLE_ELECTRONICS_ENCLOSURE),
        "geared-latch" | "geared_latch" => Some(SAMPLE_GEARED_LATCH),
        "servo-bracket" | "servo_bracket" | "cnc-bracket" | "cnc_bracket" => {
            Some(SAMPLE_SERVO_BRACKET)
        }
        "actuator-pod" | "actuator_pod" | "pod" => Some(SAMPLE_ACTUATOR_POD),
        _ => None,
    }
}

fn toml_f32(item: &Item) -> Option<f32> {
    item.as_float()
        .map(|f| f as f32)
        .or_else(|| item.as_integer().map(|i| i as f32))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn tmp_path(name: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("parts_lang_{nanos}_{name}"))
    }

    #[test]
    fn parse_embedded_samples_and_build_scenes() {
        let bdoc = parse_parts(sample_bearing_block_source(), None).expect("parse bearing");
        assert_eq!(bdoc.model_kind, ModelKind::BearingBlock);
        assert_eq!(bdoc.params.len(), 5);
        assert_eq!(bdoc.bought.len(), 2);
        assert_eq!(bdoc.must_rules.len(), 5);
        assert!(bdoc.face_source_lines.contains_key("housing.seat"));
        assert!(bdoc.face_source_lines.contains_key("housing.mounts[left]"));
        assert!(bdoc.face_source_lines.contains_key("housing.tower"));
        let bmesh = build_scene_for_doc(&bdoc, &BTreeMap::new(), 0.0).expect("build bearing");
        assert!(bmesh.watertight);
        assert_eq!(bmesh.parts.len(), 4);

        let cdoc = parse_parts(sample_cable_clip_source(), None).expect("parse cable clip");
        assert_eq!(cdoc.model_kind, ModelKind::CableClip);
        assert_eq!(cdoc.params.len(), 4);
        assert_eq!(cdoc.bought.len(), 2);
        assert!(cdoc.face_source_lines.contains_key("clamp.insert_bore"));
        let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 35.0).expect("build clip");
        assert!(cmesh.watertight);
        assert_eq!(cmesh.parts.len(), 4);

        let edoc =
            parse_parts(sample_electronics_enclosure_source(), None).expect("parse enclosure");
        assert_eq!(edoc.model_kind, ModelKind::ElectronicsEnclosure);
        assert_eq!(edoc.params.len(), 5);
        assert_eq!(edoc.bought.len(), 2);
        assert_eq!(edoc.must_rules.len(), 5);
        assert!(edoc.face_source_lines.contains_key("enclosure_body"));
        assert!(edoc.face_source_lines.contains_key("body.boss[0]"));
        assert!(edoc.face_source_lines.contains_key("body.usbc_port"));
        let emesh = build_scene_for_doc(&edoc, &BTreeMap::new(), 0.0).expect("build enclosure");
        assert!(emesh.watertight);
        assert_eq!(emesh.parts.len(), 10);

        let gdoc = parse_parts(sample_geared_latch_source(), None).expect("parse geared latch");
        assert_eq!(gdoc.model_kind, ModelKind::GearedLatch);
        assert_eq!(gdoc.params.len(), 5);
        assert_eq!(gdoc.bought.len(), 2);
        assert_eq!(gdoc.must_rules.len(), 5);
        assert!(
            gdoc.unit_errors.is_empty(),
            "unit_errors: {:?}",
            gdoc.unit_errors
        );
        for key in [
            "cam.hook",
            "cam.teeth",
            "cam.pivot_bore",
            "knob.teeth",
            "knob.grip",
            "body.pawl",
            "body.housing",
            "body.pivot_cam",
            "body.pivot_knob",
            "body.mount_l",
            "body.mount_r",
            "pin_cam.shaft",
            "screw_l.head",
        ] {
            assert!(
                gdoc.face_source_lines.contains_key(key),
                "missing geared latch face_source_lines entry `{key}`"
            );
        }
        let gmesh = build_scene_for_doc(&gdoc, &BTreeMap::new(), 25.0).expect("build geared latch");
        assert!(gmesh.watertight);
        assert_eq!(gmesh.parts.len(), 7);
    }

    #[test]
    fn surgical_param_rewrite_preserves_comments_and_other_lines() {
        let src = sample_bearing_block_source();
        let rewritten = rewrite_param_in_source(src, "bore_d", 22.34).expect("rewrite bore_d");
        assert!(
            rewritten
                .contains("param bore_d = 22.34 mm in 21.80..23.00 step 0.02 \"Bearing seat Ø\"")
        );
        assert!(rewritten.contains("# Parametric dimensions"));
        assert!(rewritten.contains("param pitch  = 54.0 mm"));

        let diffs: Vec<_> = src
            .lines()
            .zip(rewritten.lines())
            .filter(|(a, b)| a != b)
            .collect();
        assert_eq!(diffs.len(), 1);

        let doc = parse_parts(&rewritten, None).expect("reparse rewritten");
        let bore = doc.params.iter().find(|p| p.name == "bore_d").unwrap();
        assert!((bore.value - 22.34).abs() < 1e-4);
    }

    #[test]
    fn missing_unit_and_dimensional_mismatches_raise_unit_diagnostic() {
        // 1. Missing unit on param
        let bad_param = "parts 1\nparam bore_d = 22.2 in 21..23 \"Seat\"\n";
        let err = parse_parts(bad_param, None).unwrap_err();
        assert!(err.contains("#UNIT!"), "expected #UNIT! error, got: {err}");

        // 2. Missing unit on length argument in extrude(rect(20, 10), 5)
        let bad_geom = "parts 1\npart p {\n  extrude(rect(20, 10), 5)\n}\n";
        let err = parse_parts(bad_geom, None).unwrap_err();
        assert!(err.contains("#UNIT!"), "expected #UNIT! error, got: {err}");

        // 3. Length + Angle, Length + Force, Length + Scalar in unit evaluator
        let env = UnitEnv::new();
        let e1 = eval_expr("10 mm + 45 deg", &env, 3).unwrap_err();
        assert!(
            e1.contains("#UNIT!") && e1.contains("Length") && e1.contains("Angle"),
            "{e1}"
        );
        let e2 = eval_expr("10 mm + 20 N", &env, 4).unwrap_err();
        assert!(e2.contains("#UNIT!") && e2.contains("Force"), "{e2}");
        let e3 = eval_expr("10 mm + 5", &env, 5).unwrap_err();
        assert!(e3.contains("#UNIT!") && e3.contains("Scalar"), "{e3}");

        // 4. Unit conversions: cm, in, rad, kgf, %
        assert!((eval_expr("2.5 cm", &env, 1).unwrap().value - 25.0).abs() < 1e-4);
        assert!((eval_expr("1 in", &env, 1).unwrap().value - 25.4).abs() < 1e-4);
        assert!((eval_expr("3.14159265 rad", &env, 1).unwrap().value - 180.0).abs() < 1e-2);
        assert!((eval_expr("2 kgf", &env, 1).unwrap().value - 19.6133).abs() < 1e-3);
        assert!((eval_expr("50%", &env, 1).unwrap().value - 0.5).abs() < 1e-4);
        assert!((eval_expr("min(12 mm, 1 cm)", &env, 1).unwrap().value - 10.0).abs() < 1e-4);
        assert!((eval_expr("max(10 mm, 0.5 in)", &env, 1).unwrap().value - 12.7).abs() < 1e-3);
    }

    #[test]
    fn open_hardware_pack_catalog_and_property_lookup() {
        let skus = [
            "skf/608-2rs",
            "ruthex/rx-m3x5.7",
            "ruthex/rx-m2.5x4",
            "din912/m4x12",
            "din912/m3x10",
            "din912/m3x20",
            "din6325/d3x16-steel",
        ];
        for sku in skus {
            let spec = lookup_sku(sku).unwrap_or_else(|| panic!("missing SKU {sku}"));
            let solid = spec.build_brep_solid("hw", parts_geom::Vec3::ZERO, parts_geom::Vec3::Z);
            let topo = solid.validate_topology();
            assert!(
                topo.valid && topo.watertight,
                "SKU `{sku}` solid not watertight: {:?}",
                topo.errors
            );
        }

        let mut env = UnitEnv::new();
        env.insert_bought("bearing", "skf/608-2rs");
        env.insert_bought("insert", "ruthex/rx-m3x5.7");
        env.insert_bought("screw", "din912/m3x10");
        assert!((eval_expr("bearing.od + 0.2 mm", &env, 1).unwrap().value - 22.2).abs() < 1e-4);
        assert!((eval_expr("insert.pilot_d", &env, 1).unwrap().value - 4.14).abs() < 1e-4);
        assert!((eval_expr("screw.clearance", &env, 1).unwrap().value - 3.4).abs() < 1e-4);
    }

    #[test]
    fn declarative_parts_bracket_flange_shell_revolve_patterns_seat_and_split() {
        // 1. Bracket + counterbored/chamfered bores + 2D profile booleans + hardware lookup
        let bracket = r##"parts 1
name = "Motor Flange Bracket"
param w = 60.0 mm in 40.0..100.0 step 1.0 "Width"
param h = 8.0 mm  in 4.0..20.0   step 0.5 "Thickness"
buy bearing = "skf/608-2rs" x 1
buy bolts   = "din912/m4x12" x 2

part flange {
    material "PETG"
    color "#e87036"
    explode (0 mm, 0 mm, 10 mm)
    made by print(material: "PETG", layer: 0.20 mm)

    let outer = rounded_rect(w, 38 mm, 5 mm) - circle(bearing.od + 0.2 mm)
    extrude(outer, h) |> chamfer(0.6 mm)

    mount_l = bore(bolts.clearance, at: (-22 mm, 0 mm), depth: through, counterbore: (bolts.head_d + 1 mm, 3.2 mm), chamfer: 0.4 mm)
    mount_r = bore(bolts.clearance, at: (22 mm, 0 mm), depth: through)
    bed on flange.bottom
    seam away from flange.hole[0]
    reinforce around flange.mount_l, walls: 5
}
must watertight(flange)
must wall >= 1.6 mm
"##;
        let doc = parse_parts(bracket, None).expect("parse bracket");
        assert_eq!(doc.model_kind, ModelKind::Declarative);
        assert!(
            doc.ref_errors.is_empty(),
            "ref_errors: {:?}",
            doc.ref_errors
        );
        assert!(doc.face_source_lines.contains_key("flange.mount_l"));
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build bracket");
        assert!(mesh.watertight, "flange must be watertight");
        assert!(mesh.face_by_path("flange.mount_l").is_some());
        assert!(mesh.face_by_path("flange.mount_r").is_some());

        // 2. Shelled enclosure + bosses + pocket
        let shelled = r#"parts 1
name = "Mini Shelled Box"
param wall = 2.6 mm in 1.6..5.0 step 0.2 "Wall"
part tray {
    box(50 mm, 36 mm, 18 mm) |> fillet(4 mm) |> shell(wall, wall)
    boss_a = boss(at: (-14 mm, -10 mm), od: 7.4 mm, bore: 4.14 mm, h: 10 mm)
    boss_b = boss(at: (14 mm, 10 mm), od: 7.4 mm, bore: 4.14 mm, h: 10 mm)
}
"#;
        let sdoc = parse_parts(shelled, None).expect("parse shelled");
        let smesh = build_scene_for_doc(&sdoc, &BTreeMap::new(), 0.0).expect("build shelled");
        assert!(smesh.watertight);
        assert!(smesh.face_by_path("tray.boss_a").is_some());
        assert!(smesh.face_by_path("tray.rim").is_some());

        // 3. Revolved bushing
        let bushing = r#"parts 1
name = "Stepped Bushing"
part bush {
    revolve([(4 mm, 0 mm), (12 mm, 0 mm), (12 mm, 4 mm), (8 mm, 4 mm), (8 mm, 14 mm), (4 mm, 14 mm)], 360 deg)
}
"#;
        let rdoc = parse_parts(bushing, None).expect("parse bushing");
        let rmesh = build_scene_for_doc(&rdoc, &BTreeMap::new(), 0.0).expect("build bushing");
        assert!(rmesh.watertight);

        // 4. Linear & radial patterned parts
        let patterned = r#"parts 1
name = "Pattern Demo"
part pegs {
    cylinder(6 mm, 10 mm) |> pattern_linear(3, 14 mm, 0 mm, 0 mm)
}
part ring {
    box(6 mm, 4 mm, 8 mm) |> pattern_radial(4, 24 mm)
}
"#;
        let pdoc = parse_parts(patterned, None).expect("parse patterns");
        let pmesh = build_scene_for_doc(&pdoc, &BTreeMap::new(), 0.0).expect("build patterns");
        assert!(pmesh.watertight);
        assert_eq!(pmesh.parts.len(), 7); // 3 + 4

        // 5. `seat` hardware SKU auto-cuts pilot bore + adds bought solid cleanly
        let seated = r#"parts 1
name = "Insert Test Block"
buy insert = "ruthex/rx-m3x5.7" x 1
part block {
    box(28 mm, 24 mm, 12 mm)
    seat insert in block.top at(0 mm, 0 mm)
}
"#;
        let seat_doc = parse_parts(seated, None).expect("parse seat");
        assert!(seat_doc.ref_errors.is_empty());
        let seat_mesh = build_scene_for_doc(&seat_doc, &BTreeMap::new(), 0.0).expect("build seat");
        assert!(seat_mesh.watertight);
        assert_eq!(seat_mesh.parts.len(), 2); // block + bought brass insert
        assert!(parts_geom::check_part_interference(&seat_mesh).is_empty());

        // 6. `split(...)` triggers `#REF!` ambiguity when subsequent op references original face
        let split_bad = r#"parts 1
name = "Split Ambiguity"
part plate {
    box(40 mm, 20 mm, 8 mm) |> split(plate.top, x, 0 mm)
    notch = pocket(rect(6 mm, 6 mm), 2 mm, on: plate.top)
}
"#;
        let sp_doc = parse_parts(split_bad, None).expect("parse split doc");
        assert!(
            sp_doc
                .ref_errors
                .iter()
                .any(|e| e.contains("#REF!") && e.contains("ambiguous")),
            "expected #REF! ambiguity error, got: {:?}",
            sp_doc.ref_errors
        );
    }

    #[test]
    fn hybrid_import_assembly_loads_step_alongside_declarative_part() {
        let step_path = tmp_path("imported_pin.step");
        let pin = parts_geom::cylinder_solid(8.0, 14.0, "steel_pin").unwrap();
        parts_geom::export_brep_step(&[pin], &step_path).expect("export step");

        let src = format!(
            "parts 1\nname = \"Hybrid\"\nuse ext_pin = import(\"{}\")\npart base {{\n  box(30 mm, 20 mm, 6 mm)\n}}\nassembly {{\n  place base at (0 mm, 0 mm, 0 mm)\n  place ext_pin at (0 mm, 0 mm, 10 mm)\n}}\n",
            step_path.display()
        );
        let doc = parse_parts(&src, None).expect("parse hybrid");
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build hybrid");
        let _ = fs::remove_file(&step_path);

        assert_eq!(mesh.parts.len(), 2);
        assert!(mesh.watertight);
        assert!(parts_geom::check_part_interference(&mesh).is_empty());
    }

    #[test]
    fn incremental_dag_cache_rebuilds_only_affected_part_under_20ms() {
        let src = r##"parts 1
name = "Two-Part Incremental Assembly"
param width_a = 40.0 mm in 20.0..80.0 step 1.0 "Part A Width"
param width_b = 36.0 mm in 20.0..80.0 step 1.0 "Part B Width"

part part_a {
    color "#e87036"
    box(width_a, 24 mm, 8 mm) |> chamfer(0.6 mm)
    hole_a = bore(6 mm, at: (0 mm, 0 mm), depth: through)
}

part part_b {
    color "#4a8fc7"
    box(width_b, 22 mm, 8 mm) |> translate(0 mm, 40 mm, 0 mm)
    hole_b = bore(5 mm, at: (0 mm, 40 mm), depth: through)
}
"##;
        let doc = parse_parts(src, None).expect("parse 2-part");
        let cache_dir = tmp_path("dag_cache");
        let mut cache = DagCache::with_disk_dir(&cache_dir);

        // Cold build: all nodes miss
        let (m1, s1) =
            build_scene_incremental(&doc, &BTreeMap::new(), 0.0, &mut cache).expect("cold build");
        assert!(m1.watertight);
        assert_eq!(m1.parts.len(), 2);
        assert_eq!(s1.total_nodes, 3);
        assert_eq!(s1.cache_hits, 0);
        assert_eq!(s1.cache_misses, 3);

        // Unchanged rebuild: 100% cache hit!
        let (_m2, s2) =
            build_scene_incremental(&doc, &BTreeMap::new(), 0.0, &mut cache).expect("warm build");
        assert_eq!(s2.cache_hits, s2.total_nodes);
        assert_eq!(s2.cache_misses, 0);
        let warm_limit_ms = if cfg!(debug_assertions) { 50.0 } else { 5.0 };
        assert!(
            s2.rebuild_ms < warm_limit_ms,
            "warm rebuild took {} ms (limit {} ms)",
            s2.rebuild_ms,
            warm_limit_ms
        );

        // Mutate ONLY width_a -> part_b MUST HIT cache while part_a rebuilds!
        let mut ov = BTreeMap::new();
        ov.insert("width_a".into(), 52.0);
        let (m3, s3) = build_scene_incremental(&doc, &ov, 0.0, &mut cache).expect("incr build");
        assert!(m3.watertight);
        assert_eq!(m3.parts.len(), 2);
        assert!(
            s3.cache_hits >= 1 && s3.cache_misses >= 1,
            "expected partial incremental hit: {s3:?}"
        );
        let incr_limit_ms = if cfg!(debug_assertions) { 150.0 } else { 20.0 };
        assert!(
            s3.rebuild_ms < incr_limit_ms,
            "incremental rebuild exceeded {} ms: {} ms",
            incr_limit_ms,
            s3.rebuild_ms
        );

        let _ = fs::remove_dir_all(&cache_dir);
    }

    #[test]
    fn all_2d_profiles_3d_primitives_build_block_and_exact_face_source_lines() {
        let src = r##"parts 1
name = "Full DSL Showcase"
param jaw_open = 24.0 mm in 16.0..40.0 step 1.0 "Jaw Opening"
build {
    printer = "Bambu Lab P1S"
    material = "PETG"
    nozzle = 0.4 mm
    layer = 0.20 mm
}

part clip_profile {
    let p0 = c_jaw(jaw_open, 20 mm, 4 mm) |> round(1 mm) |> offset(0.5 mm) |> translate(0 mm, 0 mm) |> rotate(0 deg)
    extrude(p0, 10 mm)
}

part arch_body {
    let a = (arch_profile(24 mm, 16 mm, 12 mm) + rect(28 mm, 8 mm)) & rect(40 mm, 40 mm)
    extrude(a |> chamfer(0.5 mm), 8 mm) |> translate(50 mm, 0 mm, 0 mm) |> mirror(x)
}

part primitives {
    cone(14 mm, 6 mm, 12 mm) |> translate(0 mm, 40 mm, 0 mm) |> rotate(0 deg, 0 deg, 15 deg)
}

part ball {
    sphere(12 mm) |> translate(25 mm, 40 mm, 6 mm)
}

part ring {
    torus(20 mm, 5 mm) |> translate(55 mm, 40 mm, 5 mm)
}
"##;
        let doc = parse_parts(src, None).expect("parse full showcase");
        assert_eq!(doc.model_kind, ModelKind::Declarative);
        assert_eq!(doc.printer_profile, "Bambu Lab P1S");
        assert_eq!(doc.face_source_lines.get("clip_profile").copied(), Some(11));
        assert_eq!(doc.face_source_lines.get("arch_body").copied(), Some(16));

        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build full showcase");
        assert!(mesh.watertight);
        assert_eq!(mesh.parts.len(), 5);

        // Verify Partdown 2 functional subtract(box, cylinder) + translate
        let pd_sub = r#"partdown 2
param w = 36 mm
part block {
    subtract(box(w, 24 mm, 8 mm), cylinder(6 mm, 10 mm) |> translate(6 mm, 0 mm, 0 mm))
}
"#;
        let pdoc = parse_parts(pd_sub, None).expect("parse pd subtract");
        let pmesh = build_scene_for_doc(&pdoc, &BTreeMap::new(), 0.0).expect("build pd subtract");
        assert!(pmesh.watertight);
        assert!(pmesh.faces.iter().any(|f| f.path.contains("cut_bore")));
    }

    #[test]
    fn partdown2_front_end_parses_and_compiles_through_same_dag() {
        let pd = r##"partdown 2
// Native Partdown 2 mounting plate
name = "Partdown Mount Plate"
param w = 44 mm

part plate {
    material "PETG";
    color "#e87036";
    box(w, 24 mm, 6 mm) |> bore(6 mm, at: (0 mm, 0 mm))
}

part boss_ring {
    material "PETG";
    extrude(subtract(circle(18 mm), circle(8 mm)), 8 mm) |> translate(0 mm, 32 mm, 0 mm)
}

must watertight(plate, boss_ring)
must wall >= 1.6 mm
"##;
        assert!(is_partdown_source(pd, None));
        let doc = parse_parts(pd, Some(Path::new("mount.part"))).expect("parse partdown2");
        assert_eq!(doc.model_kind, ModelKind::Declarative);
        assert_eq!(doc.params.len(), 1);

        let mut cache = DagCache::new();
        let (mesh, stats) =
            build_scene_incremental(&doc, &BTreeMap::new(), 0.0, &mut cache).expect("build pd2");
        assert!(mesh.watertight);
        assert_eq!(mesh.parts.len(), 2);
        assert_eq!(stats.total_nodes, 3);
    }

    #[test]
    fn sidecar_save_and_load_roundtrip() {
        let model_path = tmp_path("test.parts");
        let sidecar = SidecarView {
            camera_yaw: Some(1.1),
            camera_pitch: Some(0.5),
            camera_distance: Some(140.0),
            pins: vec![ReviewPin {
                id: "pin-9".into(),
                face: "housing.seat".into(),
                author: "Tester".into(),
                text: "Check press fit".into(),
                resolved: false,
            }],
        };
        save_sidecar(&model_path, &sidecar).expect("save_sidecar");
        let loaded = load_sidecar(&model_path);
        let _ = fs::remove_file(model_path.with_extension("view.toml"));

        assert!((loaded.camera_yaw.unwrap() - 1.1).abs() < 1e-4);
        assert_eq!(loaded.pins.len(), 1);
        assert_eq!(loaded.pins[0].face, "housing.seat");
        assert_eq!(loaded.pins[0].text, "Check press fit");

        // In-memory default pins for electronics-enclosure
        let enc_default = load_sidecar(Path::new("/nonexistent/electronics-enclosure.parts"));
        assert_eq!(enc_default.pins.len(), 2);
        assert_eq!(enc_default.pins[0].face, "body.usbc_port");
        assert_eq!(enc_default.pins[1].face, "body.boss[0]");
    }

    #[test]
    fn samples_on_disk_match_embedded_and_load_sidecars() {
        let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let samples_dir = manifest_dir.join("../../samples");

        let b_path = samples_dir.join("bearing-block.parts");
        let b_src = fs::read_to_string(&b_path).expect("read bearing-block.parts");
        assert_eq!(b_src, sample_bearing_block_source());
        let b_doc = parse_parts(&b_src, Some(&b_path)).expect("parse bearing-block.parts");
        assert_eq!(b_doc.model_kind, ModelKind::BearingBlock);
        let b_sidecar = load_sidecar(&b_path);
        assert_eq!(b_sidecar.pins.len(), 2);
        assert_eq!(b_sidecar.pins[0].face, "housing.seat");

        let c_path = samples_dir.join("cable-clip.parts");
        let c_src = fs::read_to_string(&c_path).expect("read cable-clip.parts");
        assert_eq!(c_src, sample_cable_clip_source());
        let c_doc = parse_parts(&c_src, Some(&c_path)).expect("parse cable-clip.parts");
        assert_eq!(c_doc.model_kind, ModelKind::CableClip);
        let c_sidecar = load_sidecar(&c_path);
        assert_eq!(c_sidecar.pins.len(), 2);
        assert_eq!(c_sidecar.pins[0].face, "clamp.insert_bore");

        let e_path = samples_dir.join("electronics-enclosure.parts");
        let e_src = fs::read_to_string(&e_path).expect("read electronics-enclosure.parts");
        assert_eq!(e_src, sample_electronics_enclosure_source());
        let e_doc = parse_parts(&e_src, Some(&e_path)).expect("parse electronics-enclosure.parts");
        assert_eq!(e_doc.model_kind, ModelKind::ElectronicsEnclosure);
        let e_sidecar = load_sidecar(&e_path);
        assert_eq!(e_sidecar.pins.len(), 2);
        assert_eq!(e_sidecar.pins[0].face, "body.usbc_port");
        assert_eq!(e_sidecar.pins[1].face, "body.boss[0]");

        let g_path = samples_dir.join("geared-latch.parts");
        let g_src = fs::read_to_string(&g_path).expect("read geared-latch.parts");
        assert_eq!(g_src, sample_geared_latch_source());
        let g_doc = parse_parts(&g_src, Some(&g_path)).expect("parse geared-latch.parts");
        assert_eq!(g_doc.model_kind, ModelKind::GearedLatch);
        assert!(g_doc.unit_errors.is_empty());
        let g_sidecar = load_sidecar(&g_path);
        assert_eq!(g_sidecar.pins.len(), 2);
        assert_eq!(g_sidecar.pins[0].face, "cam.hook");
        assert_eq!(g_sidecar.pins[1].face, "body.pawl");

        let g_default = load_sidecar(Path::new("/nonexistent/geared-latch.parts"));
        assert_eq!(g_default.pins.len(), 2);
        assert_eq!(g_default.pins[0].face, "cam.hook");
        assert_eq!(g_default.pins[1].face, "body.pawl");

        let s_path = samples_dir.join("servo-bracket.parts");
        let s_src = fs::read_to_string(&s_path).expect("read servo-bracket.parts");
        assert_eq!(s_src.trim_end(), sample_servo_bracket_source().trim_end());
        let s_doc = parse_parts(&s_src, Some(&s_path)).expect("parse servo-bracket.parts");
        assert_eq!(s_doc.model_kind, ModelKind::ServoBracket);
        assert_eq!(s_doc.params.len(), 11);
        assert_eq!(s_doc.bought.len(), 2);
        assert_eq!(s_doc.must_rules.len(), 5);
        assert!(s_doc.unit_errors.is_empty());
        assert_eq!(
            builtin_sample_source("servo-bracket"),
            Some(sample_servo_bracket_source())
        );
        assert_eq!(
            builtin_sample_source("cnc-bracket"),
            Some(sample_servo_bracket_source())
        );
        let s_mesh = build_scene_for_doc(&s_doc, &BTreeMap::new(), 0.0).expect("build servo");
        assert!(s_mesh.watertight);
        assert_eq!(s_mesh.parts.len(), 8);
        let s_sidecar = load_sidecar(&s_path);
        assert_eq!(s_sidecar.pins.len(), 3);
        assert_eq!(s_sidecar.pins[0].face, "cnc_base.bearing_bore");
    }

    #[test]
    fn phase3_dsl_ops_gear_draft_thread_loft_booleans_and_variable_fillet() {
        // 1. Declarative gear(...) + draft(...) + thread(...) + loft(...) + variable_fillet(...)
        let adv_src = r##"parts 1
name = "Phase 3 Advanced Ops Showcase"
param teeth = 14 t in 10..24 step 1 "Gear teeth"
param mod_m = 1.6 mm in 1.0..2.5 step 0.1 "Gear module"

part spur_gear {
    color "#e87036"
    let g = gear(teeth, mod_m, 4.0 mm)
    extrude(g, 8 mm)
}

part drafted_cup {
    color "#4a8fc7"
    draft(rounded_rect(32 mm, 24 mm, 4 mm), 14 mm, 5 deg) |> translate(55 mm, 0 mm, 0 mm)
}

part metric_stud {
    color "#7a8594"
    thread(10 mm, 1.5 mm, 12 mm) |> translate(0 mm, 45 mm, 0 mm)
}

part transition_duct {
    color "#58a882"
    loft((rect(24 mm, 20 mm), 0 mm), (rounded_rect(18 mm, 16 mm, 4 mm), 10 mm), (circle(14 mm), 20 mm)) |> translate(55 mm, 45 mm, 0 mm)
}

part filleted_block {
    color "#c99f4c"
    box(26 mm, 20 mm, 12 mm) |> variable_fillet(2.5 mm, 1.0 mm) |> translate(110 mm, 0 mm, 0 mm)
}
"##;
        let adv_doc = parse_parts(adv_src, None).expect("parse phase3 ops");
        assert_eq!(adv_doc.model_kind, ModelKind::Declarative);
        assert!(adv_doc.unit_errors.is_empty());
        assert!(adv_doc.ref_errors.is_empty());
        let adv_mesh =
            build_scene_for_doc(&adv_doc, &BTreeMap::new(), 0.0).expect("build phase3 ops");
        assert!(
            adv_mesh.watertight,
            "all Phase 3 advanced op parts must be watertight"
        );
        assert_eq!(adv_mesh.parts.len(), 5);

        // 2. Declarative 3D CSG booleans: subtract(box, cylinder), union, intersect!
        let bool_src = r##"parts 1
name = "Phase 3 3D Booleans"
part drilled_plate {
    subtract(box(32 mm, 24 mm, 10 mm), cylinder(8 mm, 14 mm))
}

part union_step {
    let a = box(20 mm, 16 mm, 8 mm)
    let b = cylinder(12 mm, 14 mm) |> translate(4 mm, 0 mm, 0 mm)
    union(a, b) |> translate(50 mm, 0 mm, 0 mm)
}

part intersect_lens {
    intersect(
        box(18 mm, 18 mm, 12 mm),
        cylinder(20 mm, 12 mm)
    ) |> translate(100 mm, 0 mm, 0 mm)
}
"##;
        let bool_doc = parse_parts(bool_src, None).expect("parse 3d booleans");
        assert_eq!(bool_doc.model_kind, ModelKind::Declarative);
        let bool_mesh =
            build_scene_for_doc(&bool_doc, &BTreeMap::new(), 0.0).expect("build 3d booleans");
        assert!(
            bool_mesh.watertight,
            "all 3D boolean parts must be watertight"
        );
        assert_eq!(bool_mesh.parts.len(), 3);
        for p in &bool_mesh.parts {
            assert!(
                p.watertight && p.volume_mm3 > 100.0,
                "boolean part '{}' invalid (watertight={}, vol={})",
                p.name,
                p.watertight,
                p.volume_mm3
            );
        }
    }

    #[test]
    fn actuator_pod_v20_multiphysics_dsl_parses_and_matches_disk_sample() {
        let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let p_path = manifest_dir.join("../../samples/actuator-pod.parts");
        let disk_src = fs::read_to_string(&p_path).expect("read samples/actuator-pod.parts");
        assert_eq!(disk_src, sample_actuator_pod_source());

        let doc = parse_parts(&disk_src, Some(&p_path)).expect("parse actuator-pod");
        assert_eq!(doc.model_kind, ModelKind::ActuatorPod);
        assert_eq!(doc.params.len(), 7);
        assert_eq!(doc.bought.len(), 3);
        assert!(
            doc.unit_errors.is_empty(),
            "unit_errors: {:?}",
            doc.unit_errors
        );
        assert!(
            doc.ref_errors.is_empty(),
            "ref_errors: {:?}",
            doc.ref_errors
        );

        assert_eq!(doc.heat_sources.len(), 1);
        assert!((doc.heat_sources[0].power_w - 15.0).abs() < 1e-4);
        assert_eq!(doc.heat_sources[0].target_face, "pcb_soc.die");

        assert_eq!(doc.fans.len(), 1);
        assert_eq!(doc.fans[0].spec, "4010");
        assert_eq!(doc.fans[0].target_face, "pod_housing.intake");
        assert!((doc.fans[0].flow_cfm - 6.5).abs() < 1e-4);

        assert_eq!(doc.magnets.len(), 1);
        assert_eq!(doc.magnets[0].spec, "N52 6x3");
        assert_eq!(doc.magnets[0].target_face, "mag_lid.magnet");

        assert_eq!(doc.motors.len(), 1);
        assert_eq!(doc.motors[0].spec, "NEMA17-42mm");
        assert_eq!(doc.motors[0].target_face, "pod_housing.flange");
        assert!((doc.motors[0].torque_nm - 0.45).abs() < 1e-4);

        assert!(doc.must_rules.len() >= 10);
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build actuator-pod");
        assert!(mesh.watertight);
        assert_eq!(mesh.parts.len(), 10);

        let sidecar = load_sidecar(&p_path);
        assert_eq!(sidecar.pins.len(), 3);
        assert_eq!(sidecar.pins[0].face, "pcb_soc.die");
        assert_eq!(sidecar.pins[1].face, "mag_lid.magnet");
        assert_eq!(sidecar.pins[2].face, "pod_housing.flange");
    }
}
