use parts_fab::{InfillPattern, SliceOptions, slice_model};
use parts_geom::SceneMesh;
use parts_lang::{ModelKind, PartDoc, build_scene_for_doc, parse_parts};
use parts_proof::{CalibrationProfile, build_calibration_coupon, default_calibration, evaluate};
use std::collections::BTreeMap;

struct FabGateBuild {
    index: usize,
    name: &'static str,
    source: BuildSource,
    infill: InfillPattern,
    supports: bool,
    protected_seam: &'static str,
}

enum BuildSource {
    Parts(&'static str),
    CalibrationCoupon,
}

const BUILD_04_NEMA17: &str = r##"parts 1
name = "NEMA 17 Faceplate"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m3x5.7" x 4 @ 0.14 "Ruthex M3x5.7 Insert"

part faceplate {
  material "PETG"
  color "#4e8a84"
  solid = box(x: 46 mm, y: 46 mm, z: 10 mm)
  pilot = bore(d: 22.4 mm, at: (0 mm, 0 mm))
  seat inserts in faceplate.top at (-15.5 mm, -15.5 mm)
  seat inserts in faceplate.top at (15.5 mm, -15.5 mm)
  seat inserts in faceplate.top at (-15.5 mm, 15.5 mm)
  seat inserts in faceplate.top at (15.5 mm, 15.5 mm)
  seam away from faceplate.front
}

must watertight(faceplate)
must wall >= 1.6 mm
"##;

const BUILD_05_DUAL_608: &str = r##"parts 1
name = "Dual-608 Idler Block"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy bearings = "skf/608-2rs"  x 2 @ 2.40 "SKF 608-2RS Bearing"
buy bolts    = "din912/m4x12" x 2 @ 0.18 "M4x12 SHCS"

part idler_block {
  material "PETG"
  color "#d67a3e"
  solid = box(x: 90 mm, y: 34 mm, z: 10 mm)
  seat bearings in idler_block.top at (-18 mm, 0 mm)
  seat bearings in idler_block.top at (18 mm, 0 mm)
  seat bolts in idler_block.top at (-38 mm, 0 mm)
  seat bolts in idler_block.top at (38 mm, 0 mm)
  seam away from idler_block.front
}

must watertight(idler_block)
must wall >= 1.6 mm
"##;

const BUILD_06_MAG_CASE: &str = r##"parts 1
name = "Magnetic Sensor Case"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy magnets = "magnet/n52-6x3" x 4 @ 0.25 "N52 6x3 Disc Magnet"

part case_base {
  material "PETG"
  color "#557a95"
  solid = box(x: 58 mm, y: 42 mm, z: 10 mm)
    |> pocket(rect(26 mm, 16 mm), depth: 6 mm)
  seat magnets in case_base.top at (-21 mm, -14 mm)
  seat magnets in case_base.top at (21 mm, 14 mm)
  seam away from case_base.front
}

part case_lid {
  material "PETG"
  color "#7395ae"
  solid = box(x: 58 mm, y: 42 mm, z: 6 mm)
  seat magnets in case_lid.top at (-21 mm, -14 mm)
  seat magnets in case_lid.top at (21 mm, 14 mm)
  seam away from case_lid.front
}

assembly mag_case {
  place case_base at (0 mm, 0 mm, 0 mm)
  place case_lid  at (0 mm, 52 mm, 0 mm)
}

must watertight(case_base)
must wall >= 1.6 mm
"##;

const BUILD_07_DIN_RELAY: &str = r##"parts 1
name = "DIN-Rail Relay Box"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m3x5.7" x 4 @ 0.14 "Ruthex M3x5.7 Insert"
buy screws  = "din912/m3x10"     x 4 @ 0.12 "M3x10 SHCS"

part relay_box {
  material "PETG"
  color "#4f7d99"
  solid = box(x: 68 mm, y: 52 mm, z: 14 mm)
    |> pocket(rect(40 mm, 24 mm), depth: 10 mm)
  seat inserts in relay_box.top at (-27 mm, -19 mm)
  seat inserts in relay_box.top at (27 mm, -19 mm)
  seat inserts in relay_box.top at (-27 mm, 19 mm)
  seat inserts in relay_box.top at (27 mm, 19 mm)
  seam away from relay_box.front
}

part relay_lid {
  material "PETG"
  color "#7a9fb5"
  solid = box(x: 68 mm, y: 52 mm, z: 4 mm)
  seat screws in relay_lid.top at (-27 mm, -19 mm)
  seat screws in relay_lid.top at (27 mm, -19 mm)
  seat screws in relay_lid.top at (-27 mm, 19 mm)
  seat screws in relay_lid.top at (27 mm, 19 mm)
  seam away from relay_lid.front
}

assembly din_relay {
  place relay_box at (0 mm, 0 mm, 0 mm)
  place relay_lid at (0 mm, 64 mm, 0 mm)
}

must watertight(relay_box)
must wall >= 1.6 mm
"##;

const BUILD_08_623_CARRIAGE: &str = r##"parts 1
name = "623-2RS Linear Carriage"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy bearings = "skf/623-2rs"  x 2 @ 1.80 "SKF 623-2RS Bearing"
buy bolts    = "din912/m3x20" x 2 @ 0.14 "M3x20 SHCS"

part carriage {
  material "PETG"
  color "#6c8c6e"
  solid = box(x: 52 mm, y: 32 mm, z: 8 mm)
  seat bearings in carriage.top at (-14 mm, 0 mm)
  seat bearings in carriage.top at (14 mm, 0 mm)
  seat bolts in carriage.top at (0 mm, -9 mm)
  seat bolts in carriage.top at (0 mm, 9 mm)
  seam away from carriage.front
}

must watertight(carriage)
must wall >= 1.6 mm
"##;

const BUILD_09_M4_GUSSET: &str = r##"parts 1
name = "M4 Corner Gusset Bracket"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy bolts   = "din912/m4x12"    x 2 @ 0.18 "M4x12 SHCS"
buy inserts = "ruthex/rx-m4x8.1" x 2 @ 0.19 "Ruthex M4x8.1 Insert"

part gusset {
  material "PETG"
  color "#5a8f8a"
  solid = box(x: 64 mm, y: 34 mm, z: 12 mm)
  seat bolts in gusset.top at (-22 mm, 0 mm)
  seat bolts in gusset.top at (22 mm, 0 mm)
  seat inserts in gusset.top at (-8 mm, 0 mm)
  seat inserts in gusset.top at (8 mm, 0 mm)
  seam away from gusset.front
}

must watertight(gusset)
must wall >= 1.6 mm
"##;

const BUILD_10_TRIPOD_QR: &str = r##"parts 1
name = "Quick-Release Tripod Base"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m4x8.1" x 2 @ 0.19 "Ruthex M4x8.1 Insert"
buy screws  = "din912/m4x12"     x 2 @ 0.18 "M4x12 SHCS"

part qr_base {
  material "PETG"
  color "#8a6d5a"
  solid = box(x: 56 mm, y: 44 mm, z: 12 mm)
  seat inserts in qr_base.top at (-14 mm, 0 mm)
  seat inserts in qr_base.top at (14 mm, 0 mm)
  seam away from qr_base.front
}

part qr_plate {
  material "PETG"
  color "#a3836d"
  solid = box(x: 56 mm, y: 44 mm, z: 6 mm)
  seat screws in qr_plate.top at (-14 mm, 0 mm)
  seat screws in qr_plate.top at (14 mm, 0 mm)
  seam away from qr_plate.front
}

assembly tripod_qr {
  place qr_base  at (0 mm, 0 mm, 0 mm)
  place qr_plate at (0 mm, 56 mm, 0 mm)
}

must watertight(qr_base)
must wall >= 1.6 mm
"##;

const BUILD_11_DOWEL_JIG: &str = r##"parts 1
name = "Dowel Alignment Jig"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy pins   = "din6325/d3x16-steel" x 2 @ 0.16 "DIN 6325 3x16 Dowel Pin"
buy screws = "din912/m3x10"        x 2 @ 0.12 "M3x10 SHCS"

part jig_base {
  material "PETG"
  color "#c47e45"
  solid = box(x: 62 mm, y: 32 mm, z: 10 mm)
  seat pins in jig_base.top at (-20 mm, 0 mm)
  seat pins in jig_base.top at (20 mm, 0 mm)
  seat screws in jig_base.top at (-7 mm, 0 mm)
  seat screws in jig_base.top at (7 mm, 0 mm)
  seam away from jig_base.front
}

must watertight(jig_base)
must wall >= 1.6 mm
"##;

const BUILD_12_TOF_LIDAR: &str = r##"parts 1
name = "ToF Lidar Mount"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m2.5x4" x 2 @ 0.12 "Ruthex M2.5x4 Insert"
buy screws  = "din912/m3x10"     x 2 @ 0.12 "M3x10 SHCS"

part lidar_mount {
  material "PETG"
  color "#4a7c59"
  solid = box(x: 48 mm, y: 30 mm, z: 8 mm)
  seat inserts in lidar_mount.top at (-9 mm, 0 mm)
  seat inserts in lidar_mount.top at (9 mm, 0 mm)
  seat screws in lidar_mount.top at (-18 mm, 0 mm)
  seat screws in lidar_mount.top at (18 mm, 0 mm)
  seam away from lidar_mount.front
}

must watertight(lidar_mount)
must wall >= 1.6 mm
"##;

const BUILD_13_WHEEL_SPACER: &str = r##"parts 1
name = "Flanged Wheel Spacer"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy bearing = "skf/608-2rs"  x 1 @ 2.40 "SKF 608-2RS Bearing"
buy screws  = "din912/m3x10" x 4 @ 0.12 "M3x10 SHCS"

part wheel_hub {
  material "PETG"
  color "#6b705c"
  solid = box(x: 46 mm, y: 46 mm, z: 10 mm)
  seat bearing in wheel_hub.top at (0 mm, 0 mm)
  seat screws in wheel_hub.top at (-16 mm, -16 mm)
  seat screws in wheel_hub.top at (16 mm, -16 mm)
  seat screws in wheel_hub.top at (-16 mm, 16 mm)
  seat screws in wheel_hub.top at (16 mm, 16 mm)
  seam away from wheel_hub.front
}

must watertight(wheel_hub)
must wall >= 1.6 mm
"##;

const BUILD_14_MAG_DOCK: &str = r##"parts 1
name = "Magnetic Tool Dock"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy magnets = "magnet/n52-8x3" x 3 @ 0.35 "N52 8x3 Disc Magnet"
buy bolts   = "din912/m4x12"   x 2 @ 0.18 "M4x12 SHCS"

part tool_dock {
  material "PETG"
  color "#7d5a50"
  solid = box(x: 84 mm, y: 28 mm, z: 8 mm)
  seat magnets in tool_dock.top at (-20 mm, 0 mm)
  seat magnets in tool_dock.top at (0 mm, 0 mm)
  seat magnets in tool_dock.top at (20 mm, 0 mm)
  seat bolts in tool_dock.top at (-34 mm, 0 mm)
  seat bolts in tool_dock.top at (34 mm, 0 mm)
  seam away from tool_dock.front
}

must watertight(tool_dock)
must wall >= 1.6 mm
"##;

const BUILD_15_VESA_PLATE: &str = r##"parts 1
name = "VESA Adapter Plate"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy bolts   = "din912/m4x12"     x 4 @ 0.18 "M4x12 SHCS"
buy inserts = "ruthex/rx-m4x8.1" x 4 @ 0.19 "Ruthex M4x8.1 Insert"

part vesa_plate {
  material "PETG"
  color "#52658f"
  solid = box(x: 100 mm, y: 100 mm, z: 12 mm)
  seat bolts in vesa_plate.top at (-37.5 mm, -37.5 mm)
  seat bolts in vesa_plate.top at (37.5 mm, -37.5 mm)
  seat bolts in vesa_plate.top at (-37.5 mm, 37.5 mm)
  seat bolts in vesa_plate.top at (37.5 mm, 37.5 mm)
  seat inserts in vesa_plate.top at (-20 mm, -20 mm)
  seat inserts in vesa_plate.top at (20 mm, -20 mm)
  seat inserts in vesa_plate.top at (-20 mm, 20 mm)
  seat inserts in vesa_plate.top at (20 mm, 20 mm)
  seam away from vesa_plate.front
}

must watertight(vesa_plate)
must wall >= 1.6 mm
"##;

const BUILD_16_M5_WALL_MOUNT: &str = r##"parts 1
name = "M5 Heavy Wall Mount"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m5x9.5" x 2 @ 0.24 "Ruthex M5x9.5 Insert"
buy bolts   = "din912/m5x16"     x 2 @ 0.22 "M5x16 SHCS"

part wall_mount {
  material "PETG"
  color "#8c4a4a"
  solid = box(x: 78 mm, y: 34 mm, z: 14 mm)
  seat inserts in wall_mount.top at (-14 mm, 0 mm)
  seat inserts in wall_mount.top at (14 mm, 0 mm)
  seat bolts in wall_mount.top at (-30 mm, 0 mm)
  seat bolts in wall_mount.top at (30 mm, 0 mm)
  seam away from wall_mount.front
}

must watertight(wall_mount)
must wall >= 1.6 mm
"##;

const BUILD_17_ENDSTOP: &str = r##"parts 1
name = "Endstop Switch Carrier"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m2x4" x 2 @ 0.11 "Ruthex M2x4 Insert"
buy screws  = "din912/m3x10"   x 2 @ 0.12 "M3x10 SHCS"

part endstop_carrier {
  material "PETG"
  color "#457b9d"
  solid = box(x: 42 mm, y: 24 mm, z: 8 mm)
  seat inserts in endstop_carrier.top at (-6 mm, 0 mm)
  seat inserts in endstop_carrier.top at (6 mm, 0 mm)
  seat screws in endstop_carrier.top at (-15 mm, 0 mm)
  seat screws in endstop_carrier.top at (15 mm, 0 mm)
  seam away from endstop_carrier.front
}

must watertight(endstop_carrier)
must wall >= 1.6 mm
"##;

const BUILD_18_MANIFOLD: &str = r##"parts 1
name = "Pneumatic Distribution Manifold"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy bolts   = "din912/m4x12"     x 2 @ 0.18 "M4x12 SHCS"
buy inserts = "ruthex/rx-m5x9.5" x 3 @ 0.24 "Ruthex M5x9.5 Insert"

part manifold {
  material "PETG"
  color "#3d5a80"
  solid = box(x: 88 mm, y: 30 mm, z: 14 mm)
  seat inserts in manifold.top at (-20 mm, 0 mm)
  seat inserts in manifold.top at (0 mm, 0 mm)
  seat inserts in manifold.top at (20 mm, 0 mm)
  seat bolts in manifold.top at (-35 mm, 0 mm)
  seat bolts in manifold.top at (35 mm, 0 mm)
  seam away from manifold.front
}

must watertight(manifold)
must wall >= 1.6 mm
"##;

const BUILD_19_GROMMET: &str = r##"parts 1
name = "Shouldered Cable Grommet"
printer = "Bambu Lab P1S"
material = "PETG"
nozzle = 0.4 mm
layer = 0.20 mm

buy inserts = "ruthex/rx-m3x5.7" x 2 @ 0.14 "Ruthex M3x5.7 Insert"
buy screws  = "din912/m3x10"     x 2 @ 0.12 "M3x10 SHCS"

part grommet_base {
  material "PETG"
  color "#606c38"
  solid = box(x: 46 mm, y: 28 mm, z: 10 mm)
  cable_pass = bore(d: 10.0 mm, at: (0 mm, 0 mm))
  seat inserts in grommet_base.top at (-16 mm, 0 mm)
  seat inserts in grommet_base.top at (16 mm, 0 mm)
  seam away from grommet_base.front
}

part grommet_collar {
  material "PETG"
  color "#8a9a5b"
  solid = box(x: 46 mm, y: 28 mm, z: 5 mm)
  cable_pass = bore(d: 10.0 mm, at: (0 mm, 0 mm))
  seat screws in grommet_collar.top at (-16 mm, 0 mm)
  seat screws in grommet_collar.top at (16 mm, 0 mm)
  seam away from grommet_collar.front
}

assembly grommet_asm {
  place grommet_base   at (0 mm, 0 mm, 0 mm)
  place grommet_collar at (0 mm, 38 mm, 0 mm)
}

must watertight(grommet_base)
must wall >= 1.6 mm
"##;

fn build_coupon_doc_and_mesh() -> (PartDoc, SceneMesh) {
    let mesh = build_calibration_coupon("Bambu Lab P1S", 0.4);
    let doc = PartDoc {
        source_path: None,
        title: "5-Minute Calibration Coupon".into(),
        model_kind: ModelKind::Declarative,
        source: "parts 1\nname = \"5-Minute Calibration Coupon\"\n".into(),
        params: Vec::new(),
        bought: Vec::new(),
        must_rules: Vec::new(),
        printer_profile: "Bambu Lab P1S".into(),
        material: "PETG".into(),
        nozzle_mm: 0.4,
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
    };
    (doc, mesh)
}

fn all_20_builds() -> Vec<FabGateBuild> {
    vec![
        FabGateBuild {
            index: 1,
            name: "ESP32 Sensor Enclosure",
            source: BuildSource::Parts(parts_lang::sample_electronics_enclosure_source()),
            infill: InfillPattern::Gyroid,
            supports: true,
            protected_seam: "body.outer",
        },
        FabGateBuild {
            index: 2,
            name: "608-2RS Bearing Block",
            source: BuildSource::Parts(parts_lang::sample_bearing_block_source()),
            infill: InfillPattern::Gyroid,
            supports: true,
            protected_seam: "housing.front",
        },
        FabGateBuild {
            index: 3,
            name: "PETG Desk Cable Clip",
            source: BuildSource::Parts(parts_lang::sample_cable_clip_source()),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "clamp.front",
        },
        FabGateBuild {
            index: 4,
            name: "NEMA 17 Faceplate + M3 Inserts",
            source: BuildSource::Parts(BUILD_04_NEMA17),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "faceplate.front",
        },
        FabGateBuild {
            index: 5,
            name: "Dual-608 Idler Block",
            source: BuildSource::Parts(BUILD_05_DUAL_608),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "idler_block.front",
        },
        FabGateBuild {
            index: 6,
            name: "Magnetic Sensor Case (N52 6x3)",
            source: BuildSource::Parts(BUILD_06_MAG_CASE),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "case_base.front",
        },
        FabGateBuild {
            index: 7,
            name: "DIN-Rail Relay Box",
            source: BuildSource::Parts(BUILD_07_DIN_RELAY),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "relay_box.front",
        },
        FabGateBuild {
            index: 8,
            name: "623-2RS Linear Carriage",
            source: BuildSource::Parts(BUILD_08_623_CARRIAGE),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "carriage.front",
        },
        FabGateBuild {
            index: 9,
            name: "M4 Corner Gusset Bracket",
            source: BuildSource::Parts(BUILD_09_M4_GUSSET),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "gusset.front",
        },
        FabGateBuild {
            index: 10,
            name: "Quick-Release Tripod Base",
            source: BuildSource::Parts(BUILD_10_TRIPOD_QR),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "qr_base.front",
        },
        FabGateBuild {
            index: 11,
            name: "Dowel Alignment Jig (DIN 6325)",
            source: BuildSource::Parts(BUILD_11_DOWEL_JIG),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "jig_base.front",
        },
        FabGateBuild {
            index: 12,
            name: "ToF Lidar Mount (M2.5 Inserts)",
            source: BuildSource::Parts(BUILD_12_TOF_LIDAR),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "lidar_mount.front",
        },
        FabGateBuild {
            index: 13,
            name: "Flanged Wheel Spacer",
            source: BuildSource::Parts(BUILD_13_WHEEL_SPACER),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "wheel_hub.front",
        },
        FabGateBuild {
            index: 14,
            name: "Magnetic Tool Dock (N52 8x3)",
            source: BuildSource::Parts(BUILD_14_MAG_DOCK),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "tool_dock.front",
        },
        FabGateBuild {
            index: 15,
            name: "VESA Adapter Plate",
            source: BuildSource::Parts(BUILD_15_VESA_PLATE),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "vesa_plate.front",
        },
        FabGateBuild {
            index: 16,
            name: "M5 Heavy Wall Mount",
            source: BuildSource::Parts(BUILD_16_M5_WALL_MOUNT),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "wall_mount.front",
        },
        FabGateBuild {
            index: 17,
            name: "Endstop Switch Carrier",
            source: BuildSource::Parts(BUILD_17_ENDSTOP),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "endstop_carrier.front",
        },
        FabGateBuild {
            index: 18,
            name: "Pneumatic Distribution Manifold",
            source: BuildSource::Parts(BUILD_18_MANIFOLD),
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "manifold.front",
        },
        FabGateBuild {
            index: 19,
            name: "Shouldered Cable Grommet",
            source: BuildSource::Parts(BUILD_19_GROMMET),
            infill: InfillPattern::Grid,
            supports: false,
            protected_seam: "grommet_base.front",
        },
        FabGateBuild {
            index: 20,
            name: "5-Minute Calibration Coupon",
            source: BuildSource::CalibrationCoupon,
            infill: InfillPattern::Gyroid,
            supports: false,
            protected_seam: "coupon.side[0]",
        },
    ]
}

#[test]
fn fab_gate_20_real_multipart_hardware_builds_pass_proof_and_gcode_oracle() {
    let builds = all_20_builds();
    assert_eq!(builds.len(), 20);

    let cal: CalibrationProfile = default_calibration();

    println!(
        "\n{:<3} {:<32} {:>5} {:>6} {:>10} {:>10} {:>7} {:>8}",
        "#", "BUILD", "PARTS", "LAYERS", "G2/G3 ARCS", "ARC ERR", "MASS", "ORACLE"
    );
    println!("{}", "-".repeat(90));

    let mut gyroid_count = 0usize;
    let mut grid_count = 0usize;
    let mut total_arcs = 0usize;

    for b in &builds {
        let (doc, mesh) = match b.source {
            BuildSource::Parts(src) => {
                let d = parse_parts(src, None).unwrap_or_else(|e| {
                    panic!("build #{} ({}) parse failed: {e}", b.index, b.name)
                });
                let m = build_scene_for_doc(&d, &BTreeMap::new(), 0.0).unwrap_or_else(|e| {
                    panic!("build #{} ({}) scene build failed: {e}", b.index, b.name)
                });
                (d, m)
            }
            BuildSource::CalibrationCoupon => build_coupon_doc_and_mesh(),
        };

        assert!(
            mesh.watertight,
            "build #{} ({}) mesh is not watertight",
            b.index, b.name
        );

        let proof = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);
        let failed_checks: Vec<String> = proof
            .checks
            .iter()
            .filter(|c| c.severity == parts_proof::Severity::Fail)
            .map(|c| format!("{} {}: {}", c.code.as_str(), c.title, c.detail))
            .collect();
        assert!(
            proof.passed && proof.fail_count == 0 && proof.watertight && proof.clash_count == 0,
            "build #{} ({}) failed proof verification (passed={}, fails={}, watertight={}, clashes={}):\n  {}",
            b.index,
            b.name,
            proof.passed,
            proof.fail_count,
            proof.watertight,
            proof.clash_count,
            failed_checks.join("\n  ")
        );

        let mut opts = SliceOptions::for_doc(&doc);
        opts.infill_pattern = b.infill;
        opts.infill_density = 0.20;
        opts.supports = b.supports;
        if !opts
            .protected_seam_faces
            .iter()
            .any(|f| f.eq_ignore_ascii_case(b.protected_seam))
        {
            opts.protected_seam_faces.push(b.protected_seam.to_string());
        }

        let sliced = slice_model(&doc, &mesh, &opts);
        assert!(
            sliced.oracle.passed,
            "build #{} ({}) failed G-code oracle: {:?}",
            b.index, b.name, sliced.oracle.errors
        );
        assert_eq!(
            sliced.oracle.bed_bounds_violations, 0,
            "build #{} ({}) had bed bounds violations",
            b.index, b.name
        );
        assert_eq!(
            sliced.oracle.exclusion_zone_violations, 0,
            "build #{} ({}) had exclusion zone violations",
            b.index, b.name
        );
        assert_eq!(
            sliced.oracle.flow_violations, 0,
            "build #{} ({}) had flow violations",
            b.index, b.name
        );
        assert_eq!(
            sliced.oracle.protected_seam_violations, 0,
            "build #{} ({}) had protected seam violations",
            b.index, b.name
        );
        assert!(
            sliced.oracle.max_arc_error_mm <= 0.005,
            "build #{} ({}) arc error {:.6} mm > 0.005 mm",
            b.index,
            b.name,
            sliced.oracle.max_arc_error_mm
        );
        assert!(
            sliced.oracle.g2_g3_arcs > 0,
            "build #{} ({}) emitted zero G2/G3 analytic bore arcs",
            b.index,
            b.name
        );

        match b.infill {
            InfillPattern::Gyroid => gyroid_count += 1,
            InfillPattern::Grid => grid_count += 1,
        }
        total_arcs += sliced.oracle.g2_g3_arcs;

        println!(
            "{:<3} {:<32} {:>5} {:>6} {:>10} {:>8.5}mm {:>6.1}g {:>8}",
            b.index,
            b.name,
            mesh.parts.len(),
            sliced.total_layers,
            sliced.oracle.g2_g3_arcs,
            sliced.oracle.max_arc_error_mm,
            sliced.total_mass_g,
            if sliced.oracle.passed { "PASS" } else { "FAIL" }
        );
    }

    println!("{}", "-".repeat(90));
    println!(
        "20/20 builds PASS · Gyroid={gyroid_count} · Grid={grid_count} · Total G2/G3 arcs={total_arcs}"
    );
    assert!(gyroid_count >= 8 && grid_count >= 8);
}
