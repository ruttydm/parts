#![forbid(unsafe_code)]

use parts_lang::ast::parse_program;
use parts_lang::eval::eval_program;
use parts_lang::{
    DagCache, ModelKind, UnitDim, UnitEnv, build_scene_for_doc, build_scene_incremental,
    closest_match, eval_expr, parse_parts,
};
use std::collections::BTreeMap;

fn assert_scene_clean_and_watertight(mesh: &parts_geom::SceneMesh, label: &str) {
    assert!(
        mesh.watertight,
        "{label}: expected watertight scene mesh (parts: {:?})",
        mesh.parts
            .iter()
            .map(|p| (&p.name, p.watertight, p.volume_mm3))
            .collect::<Vec<_>>()
    );
    assert!(!mesh.vertices.is_empty(), "{label}: empty mesh vertices");
    assert!(!mesh.indices.is_empty(), "{label}: empty mesh indices");
    for v in &mesh.vertices {
        assert!(
            v.pos.iter().all(|c| c.is_finite()) && v.normal.iter().all(|c| c.is_finite()),
            "{label}: non-finite vertex pos/normal: {v:?}"
        );
    }
    for p in &mesh.parts {
        assert!(
            p.watertight && p.volume_mm3 > 1.0 && p.volume_mm3.is_finite(),
            "{label}: part '{}' invalid (watertight={}, vol={})",
            p.name,
            p.watertight,
            p.volume_mm3
        );
    }
}

#[test]
fn extended_math_functions_preserve_units_and_reject_mismatches() {
    let mut env = UnitEnv::new();
    env.insert_var("wall", parts_lang::Quantity::mm(2.4));

    // clamp: Length & Scalar, plus swapped bounds safety
    let c_len = eval_expr("clamp(15 mm, 4 mm, 10 mm)", &env, 1).expect("clamp len");
    assert_eq!(c_len.dim, UnitDim::Length);
    assert!((c_len.value - 10.0).abs() < 1e-4);

    let c_in = eval_expr("clamp(1 cm, 4 mm, 12 mm)", &env, 1).expect("clamp cm/mm");
    assert_eq!(c_in.dim, UnitDim::Length);
    assert!((c_in.value - 10.0).abs() < 1e-4);

    let c_sc = eval_expr("clamp(-5, 0, 10)", &env, 1).expect("clamp scalar");
    assert_eq!(c_sc.dim, UnitDim::Scalar);
    assert!((c_sc.value - 0.0).abs() < 1e-4);

    let c_bad = eval_expr("clamp(5 mm, 0, 10 mm)", &env, 2).unwrap_err();
    assert!(
        c_bad.contains("#UNIT!"),
        "expected #UNIT! on clamp mismatch: {c_bad}"
    );

    // floor / ceil / round with strict unit preservation
    let fl = eval_expr("floor(12.8 mm)", &env, 1).expect("floor mm");
    assert_eq!(fl.dim, UnitDim::Length);
    assert!((fl.value - 12.0).abs() < 1e-4);

    let cl = eval_expr("ceil(2.1)", &env, 1).expect("ceil scalar");
    assert_eq!(cl.dim, UnitDim::Scalar);
    assert!((cl.value - 3.0).abs() < 1e-4);

    let rd = eval_expr("round(45.6 deg)", &env, 1).expect("round deg");
    assert_eq!(rd.dim, UnitDim::Angle);
    assert!((rd.value - 46.0).abs() < 1e-4);

    // hypot: Length & Scalar, rejects unit mismatches & non-linear dims
    let hy_len = eval_expr("hypot(3 mm, 4 mm)", &env, 1).expect("hypot mm");
    assert_eq!(hy_len.dim, UnitDim::Length);
    assert!((hy_len.value - 5.0).abs() < 1e-4);

    let hy_sc = eval_expr("hypot(5, 12)", &env, 1).expect("hypot scalar");
    assert_eq!(hy_sc.dim, UnitDim::Scalar);
    assert!((hy_sc.value - 13.0).abs() < 1e-4);

    let hy_bad = eval_expr("hypot(3 mm, 4)", &env, 3).unwrap_err();
    assert!(
        hy_bad.contains("#UNIT!"),
        "expected #UNIT! on hypot mismatch: {hy_bad}"
    );

    // atan2: returns Angle in degrees for matching units, rejects mismatches
    let at_mm = eval_expr("atan2(10 mm, 10 mm)", &env, 1).expect("atan2 mm");
    assert_eq!(at_mm.dim, UnitDim::Angle);
    assert!((at_mm.value - 45.0).abs() < 1e-3);

    let at_sc = eval_expr("atan2(1, 0)", &env, 1).expect("atan2 scalar");
    assert_eq!(at_sc.dim, UnitDim::Angle);
    assert!((at_sc.value - 90.0).abs() < 1e-3);

    let at_bad = eval_expr("atan2(10 mm, 10)", &env, 4).unwrap_err();
    assert!(
        at_bad.contains("#UNIT!"),
        "expected #UNIT! on atan2 mismatch: {at_bad}"
    );

    // End-to-end usage inside a .parts file
    let src = r#"parts 1
name = "Math Functions Part"
param span = 30.0 mm in 10.0..60.0 step 1.0 "Span"
let diag = hypot(span, 40 mm)
let safe_h = clamp(round(diag / 5), 6 mm, 12 mm)
let slope = atan2(10 mm, 10 mm)
part block {
    box(diag, floor(22.9 mm), ceil(safe_h - 0.1 mm)) |> rotate(0 deg, 0 deg, slope)
}
"#;
    let doc = parse_parts(src, None).expect("parse math .parts");
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build math .parts");
    assert_scene_clean_and_watertight(&mesh, "math functions part");
}

#[test]
fn levenshtein_closest_match_and_self_teaching_diagnostics() {
    // Direct closest_match helper checks
    assert_eq!(
        closest_match(
            "housing.topp",
            ["housing.top", "housing.bottom", "housing.left"]
        ),
        Some("housing.top".into())
    );
    assert_eq!(
        closest_match("bor_d", ["bore_d", "width", "height"]),
        Some("bore_d".into())
    );
    assert_eq!(
        closest_match("totally_unrelated_xyz", ["wall", "height", "bore_d"]),
        None
    );

    // 1. Misspelled parameter identifier
    let mut env = UnitEnv::new();
    env.insert_var("bore_d", parts_lang::Quantity::mm(22.2));
    env.insert_var("wall_thick", parts_lang::Quantity::mm(3.0));
    env.insert_bought("bearing", "skf/608-2rs");

    let err_var = eval_expr("bor_d + 1 mm", &env, 7).unwrap_err();
    assert!(
        err_var.contains("did you mean `bore_d`"),
        "expected Levenshtein var hint, got: {err_var}"
    );

    // 2. Misspelled hardware object & field
    let err_hw_obj = eval_expr("bearng.od", &env, 8).unwrap_err();
    assert!(
        err_hw_obj.contains("did you mean `bearing`"),
        "expected Levenshtein hardware object hint, got: {err_hw_obj}"
    );

    let err_hw_field = eval_expr("bearing.pilott_d", &env, 9).unwrap_err();
    assert!(
        err_hw_field.contains("did you mean `bearing.pilot_d`"),
        "expected Levenshtein hardware field hint, got: {err_hw_field}"
    );

    // 3. Misspelled math function
    let err_fn = eval_expr("clmp(5 mm, 1 mm, 10 mm)", &env, 10).unwrap_err();
    assert!(
        err_fn.contains("did you mean `clamp()`"),
        "expected Levenshtein math fn hint, got: {err_fn}"
    );

    // 4. Misspelled parser solid op & pipe modifier
    let bad_solid = "parts 1\npart p {\n  extrud(rect(20 mm, 10 mm), 5 mm)\n}\n";
    let err_solid = parse_parts(bad_solid, None).unwrap_err();
    assert!(
        err_solid.contains("did you mean `extrude(...)`"),
        "expected Levenshtein solid op hint, got: {err_solid}"
    );

    let bad_pipe = "parts 1\npart p {\n  box(20 mm, 10 mm, 5 mm) |> chmafer(1 mm)\n}\n";
    let err_pipe = parse_parts(bad_pipe, None).unwrap_err();
    assert!(
        err_pipe.contains("did you mean `chamfer(...)`"),
        "expected Levenshtein pipe op hint, got: {err_pipe}"
    );

    // 5. Misspelled #REF! face path in seat & assembly mate
    let bad_ref = r#"parts 1
name = "Bad Face Ref"
part housing {
    box(40 mm, 30 mm, 12 mm)
    bed on housing.topp
}
"#;
    let doc = parse_parts(bad_ref, None).expect("parse bad ref doc");
    assert!(
        doc.ref_errors.iter().any(|e| {
            e.contains("#REF!")
                && e.contains("housing.topp")
                && e.contains("did you mean 'housing.top'")
        }),
        "expected #REF! Levenshtein suggestion, got: {:?}",
        doc.ref_errors
    );

    let bad_mate_ref = r#"parts 1
name = "Bad Mate Face Ref"
part base { box(40 mm, 30 mm, 10 mm) }
part lid  { box(40 mm, 30 mm, 4 mm) }
assembly {
    mate lid.botom to base.top
}
"#;
    let mate_doc = parse_parts(bad_mate_ref, None).expect("parse bad mate ref doc");
    assert!(
        mate_doc.ref_errors.iter().any(|e| {
            e.contains("#REF!")
                && e.contains("lid.botom")
                && e.contains("did you mean 'lid.bottom'")
        }),
        "expected #REF! Levenshtein mate suggestion, got: {:?}",
        mate_doc.ref_errors
    );
}

#[test]
fn per_part_process_metadata_and_material_density_defaults() {
    let src = r#"parts 1
name = "Multi-Process Assembly"
material = "PA12-CF"

part milled_plate {
    process = "cnc"
    box(40 mm, 30 mm, 10 mm)
}

part bent_tab {
    process: sheet
    box(30 mm, 20 mm, 2 mm) |> translate(50 mm, 0 mm, 0 mm)
}

part ctrl_board {
    made_by = "pcb"
    box(35 mm, 25 mm, 1.6 mm) |> translate(0 mm, 40 mm, 0 mm)
}

part printed_cover {
    process = "print"
    box(42 mm, 32 mm, 6 mm) |> translate(50 mm, 40 mm, 0 mm)
}

part titanium_boss {
    process = "cnc"
    material = "Ti-6Al-4V Titanium"
    cylinder(16 mm, 12 mm) |> translate(100 mm, 0 mm, 0 mm)
}
"#;

    let prog = parse_program(src, false).expect("parse multi-process");
    assert_eq!(prog.parts[0].process.as_deref(), Some("cnc"));
    assert_eq!(prog.parts[1].process.as_deref(), Some("sheet"));
    assert_eq!(prog.parts[2].process.as_deref(), Some("pcb"));
    assert_eq!(prog.parts[3].process.as_deref(), Some("print"));
    assert_eq!(prog.parts[4].process.as_deref(), Some("cnc"));

    let eval = eval_program(&prog, &BTreeMap::new(), None).expect("eval multi-process");
    assert_scene_clean_and_watertight(&eval.mesh, "multi-process");

    let by_name = |name: &str| {
        eval.solids
            .iter()
            .find(|s| s.name == name)
            .unwrap_or_else(|| panic!("missing solid `{name}`"))
    };

    let cnc = by_name("milled_plate");
    assert_eq!(cnc.metadata.get("process").map(String::as_str), Some("cnc"));
    assert_eq!(cnc.material, "6061-T6 Aluminum");
    assert!((cnc.density_g_cm3 - 2.70).abs() < 1e-3);

    let sheet = by_name("bent_tab");
    assert_eq!(
        sheet.metadata.get("process").map(String::as_str),
        Some("sheet")
    );
    assert_eq!(sheet.material, "5052-H32 Aluminum Sheet");
    assert!((sheet.density_g_cm3 - 2.68).abs() < 1e-3);

    let pcb = by_name("ctrl_board");
    assert_eq!(pcb.metadata.get("process").map(String::as_str), Some("pcb"));
    assert_eq!(pcb.material, "FR4 PCB");
    assert!((pcb.density_g_cm3 - 1.85).abs() < 1e-3);

    let print = by_name("printed_cover");
    assert_eq!(
        print.metadata.get("process").map(String::as_str),
        Some("print")
    );
    assert_eq!(print.material, "PA12-CF");

    // Explicit material overrides process default while preserving process tag
    let ti = by_name("titanium_boss");
    assert_eq!(ti.metadata.get("process").map(String::as_str), Some("cnc"));
    assert_eq!(ti.material, "Ti-6Al-4V Titanium");
    assert!((ti.density_g_cm3 - 4.43).abs() < 1e-3);
}

#[test]
fn sweep_helix_builds_watertight_coil_spring_with_exact_height_and_radius() {
    let src = r#"parts 1
name = "Helical Compression Springs"
param coil_r = 8.0 mm in 4.0..20.0 step 0.5 "Coil radius"
param wire_d = 1.6 mm in 0.8..3.0  step 0.1 "Wire diameter"

part rh_spring {
    process = "cnc"
    sweep_helix(radius: coil_r, pitch: 4 mm, turns: 5, wire_d: wire_d)
}

part lh_spring {
    sweep_helix(radius: 6 mm, pitch: 3.5 mm, turns: 4, wire_d: 1.2 mm, left_hand: true, segments_per_turn: 18)
        |> translate(30 mm, 0 mm, 0 mm)
}
"#;
    let doc = parse_parts(src, None).expect("parse helix");
    assert!(
        doc.ref_errors.is_empty(),
        "ref_errors: {:?}",
        doc.ref_errors
    );

    let prog = parse_program(src, false).expect("parse prog");
    let eval = eval_program(&prog, &BTreeMap::new(), None).expect("eval helix");
    assert_scene_clean_and_watertight(&eval.mesh, "sweep_helix");

    let rh = eval.solids.iter().find(|s| s.name == "rh_spring").unwrap();
    let topo = rh.validate_topology();
    assert!(
        topo.valid && topo.watertight,
        "rh_spring topology errors: {:?}",
        topo.errors
    );
    assert!(eval.mesh.face_by_path("rh_spring.helix").is_some());

    let b = rh.bounds();
    let height = b.max.z - b.min.z;
    let outer_rx = (b.max.x - b.min.x) * 0.5;
    assert!(
        (height - 21.6).abs() < 0.25,
        "expected spring height ~21.6 mm (5*4 + 1.6), got {height}"
    );
    assert!(
        (outer_rx - 8.8).abs() < 0.25,
        "expected spring outer radius ~8.8 mm (8 + 0.8), got {outer_rx}"
    );

    let lh = eval.solids.iter().find(|s| s.name == "lh_spring").unwrap();
    let lh_topo = lh.validate_topology();
    assert!(
        lh_topo.valid && lh_topo.watertight,
        "lh_spring topology errors: {:?}",
        lh_topo.errors
    );
}

#[test]
fn nurbs_canopy_and_trim_hole_produce_watertight_shell_with_named_faces() {
    let src = r#"parts 1
name = "Trimmed NURBS Canopy Showcase"

part shroud_piped {
    nurbs_canopy(w: 44 mm, d: 30 mm, crown_h: 12 mm, thickness: 2.4 mm)
        |> trim_hole(u: 0.5, v: 0.5, d: 10 mm)
}

part shroud_inline {
    nurbs_loft(w: 36 mm, d: 24 mm, crown_h: 10 mm, thickness: 2.0 mm, port_d: 8 mm)
        |> translate(60 mm, 0 mm, 0 mm)
}

part regular_box_trimmed {
    box(30 mm, 20 mm, 8 mm)
        |> trim_hole(u: 0.5, v: 0.5, d: 6 mm)
        |> translate(0 mm, 45 mm, 0 mm)
}
"#;
    let doc = parse_parts(src, None).expect("parse nurbs canopy");
    assert!(
        doc.ref_errors.is_empty(),
        "ref_errors: {:?}",
        doc.ref_errors
    );

    let prog = parse_program(src, false).expect("parse prog");
    let eval = eval_program(&prog, &BTreeMap::new(), None).expect("eval nurbs canopy");
    assert_scene_clean_and_watertight(&eval.mesh, "nurbs_canopy");

    for s in &eval.solids {
        let topo = s.validate_topology();
        assert!(
            topo.valid && topo.watertight,
            "solid '{}' failed topology check: {:?}",
            s.name,
            topo.errors
        );
    }

    assert!(eval.mesh.face_by_path("shroud_piped.skin").is_some());
    assert!(eval.mesh.face_by_path("shroud_piped.inner_skin").is_some());
    assert!(eval.mesh.face_by_path("shroud_piped.port").is_some());
    assert!(eval.mesh.face_by_path("shroud_inline.skin").is_some());
    assert!(eval.mesh.face_by_path("shroud_inline.port").is_some());
    assert!(eval.mesh.face_by_path("regular_box_trimmed.port").is_some());
}

#[test]
fn sheet_bracket_builds_3d_bent_solid_and_populates_sheet_decls() {
    let src = r#"parts 1
name = "Sheet Metal Brackets"
param thick = 2.0 mm in 1.2..3.5 step 0.2 "Sheet thickness"

part mount_l {
    sheet_bracket(w: 60 mm, base_l: 45 mm, flange_h: 35 mm, thickness: thick, bend_r: 2.5 mm, angle: 90 deg, k_factor: 0.40, material: "5052-H32")
}

part channel_u {
    sheet_flange(w: 50 mm, base_l: 40 mm, flange_h: 22 mm, thickness: 1.5 mm, bend_r: 2.0 mm, angle: 90 deg, k_factor: 0.42, material: "6061-T6", u_channel: true)
        |> translate(80 mm, 0 mm, 0 mm)
}
"#;
    let doc = parse_parts(src, None).expect("parse sheet_bracket");
    assert!(
        doc.ref_errors.is_empty(),
        "ref_errors: {:?}",
        doc.ref_errors
    );
    assert_eq!(doc.sheet_decls.len(), 2);

    let d0 = &doc.sheet_decls[0];
    assert_eq!(d0.part_name, "mount_l");
    assert!((d0.width_mm - 60.0).abs() < 1e-3);
    assert!((d0.base_length_mm - 45.0).abs() < 1e-3);
    assert!((d0.flange_height_mm - 35.0).abs() < 1e-3);
    assert!((d0.thickness_mm - 2.0).abs() < 1e-3);
    assert!((d0.bend_radius_mm - 2.5).abs() < 1e-3);
    assert!((d0.bend_angle_deg - 90.0).abs() < 1e-3);
    assert!((d0.k_factor - 0.40).abs() < 1e-3);
    assert_eq!(d0.material, "5052-H32");
    assert!(!d0.u_channel);

    let d1 = &doc.sheet_decls[1];
    assert_eq!(d1.part_name, "channel_u");
    assert!(d1.u_channel);
    assert!((d1.k_factor - 0.42).abs() < 1e-3);

    let prog = parse_program(src, false).expect("parse prog");
    let eval = eval_program(&prog, &BTreeMap::new(), None).expect("eval sheet");
    assert_scene_clean_and_watertight(&eval.mesh, "sheet_bracket");

    let mount_s = eval.solids.iter().find(|s| s.name == "mount_l").unwrap();
    let topo = mount_s.validate_topology();
    assert!(
        topo.valid && topo.watertight,
        "mount_l topology: {:?}",
        topo.errors
    );
    assert_eq!(
        mount_s.metadata.get("process").map(String::as_str),
        Some("sheet")
    );
    assert_eq!(mount_s.material, "5052-H32 Aluminum Sheet");
    assert!((mount_s.density_g_cm3 - 2.68).abs() < 1e-3);

    assert!(eval.mesh.face_by_path("mount_l.base").is_some());
    assert!(eval.mesh.face_by_path("mount_l.flange").is_some());
    assert!(eval.mesh.face_by_path("mount_l.bend_line").is_some());
    assert!(eval.mesh.face_by_path("channel_u.base").is_some());
    assert!(eval.mesh.face_by_path("channel_u.flange").is_some());
    assert!(eval.mesh.face_by_path("channel_u.bend_line").is_some());
}

#[test]
fn variable_fillet_rib_evaluates_watertight_with_named_rib_fillet_face() {
    let src = r#"parts 1
name = "Variable Fillet Structural Rib"

part gusset_rib {
    process = "cnc"
    rib(w: 24 mm, d: 5 mm, h: 10 mm, r_start: 1.5 mm, r_end: 4.0 mm)
}
"#;
    let doc = parse_parts(src, None).expect("parse rib");
    assert!(doc.ref_errors.is_empty());

    let prog = parse_program(src, false).expect("parse prog");
    let eval = eval_program(&prog, &BTreeMap::new(), None).expect("eval rib");
    assert_scene_clean_and_watertight(&eval.mesh, "rib");

    let rib = &eval.solids[0];
    let topo = rib.validate_topology();
    assert!(
        topo.valid && topo.watertight,
        "rib topology errors: {:?}",
        topo.errors
    );
    assert!(eval.mesh.face_by_path("gusset_rib.rib_fillet").is_some());

    let b = rib.bounds();
    assert!(
        (b.size().x - 24.0).abs() < 0.1,
        "rib width x={}",
        b.size().x
    );
    assert!(
        (b.size().z - 10.0).abs() < 0.1,
        "rib height z={}",
        b.size().z
    );
    // Max Y extent includes wall half-thickness (2.5 mm) + max fillet radius (4.0 mm) = 6.5 mm
    assert!((b.max.y - 6.5).abs() < 0.15, "rib max y={}", b.max.y);
}

#[test]
fn real_3d_assembly_mates_and_kinematic_joints() {
    let src = r#"parts 1
name = "Hinged Box with Mates and Joints"
param base_h = 12.0 mm in 8.0..30.0 step 1.0 "Base height"
param lid_gap = 0.2 mm in 0.0..2.0  step 0.1 "Lid clearance"

part base {
    box(50 mm, 40 mm, base_h)
    bore_seat = bore(8 mm, at: (10 mm, 5 mm), depth: through)
}

part lid {
    box(50 mm, 40 mm, 4 mm)
}

part pin {
    cylinder(7.6 mm, 16 mm) |> translate(-15 mm, -12 mm, 0 mm)
}

part side_tab {
    box(10 mm, 20 mm, 8 mm)
}

joint slider = prismatic(base, side_tab, axis: y, origin: (25 mm, 0 mm, 4 mm), range: 0 mm..20 mm)

assembly {
    place base at (0 mm, 0 mm, 0 mm)
    place lid at (0 mm, 0 mm, 0 mm)
    place pin at (0 mm, 0 mm, 0 mm)
    place side_tab at (0 mm, 0 mm, 0 mm)
    mate lid.bottom to base.top gap: lid_gap
    mate pin.outer to base.bore_seat
    mate side_tab.left to base.right gap: 0.5 mm
    joint hinge = revolute(base, lid, axis: x, origin: (0 mm, 20 mm, base_h), range: 0 deg..110 deg)
}
"#;

    let doc = parse_parts(src, None).expect("parse assembly mates & joints");
    assert_eq!(doc.model_kind, ModelKind::Declarative);
    assert!(
        doc.ref_errors.is_empty(),
        "ref_errors: {:?}",
        doc.ref_errors
    );

    // Verify both top-level and assembly-block kinematic joints populate doc.joints!
    assert_eq!(doc.joints.len(), 2);
    let slider = doc
        .joints
        .iter()
        .find(|j| j.name == "slider")
        .expect("slider joint");
    assert_eq!(slider.kind, "prismatic");
    assert_eq!(slider.parent, "base");
    assert_eq!(slider.child, "side_tab");
    assert_eq!(slider.axis, [0.0, 1.0, 0.0]);
    assert_eq!(slider.origin_mm, [25.0, 0.0, 4.0]);
    assert!((slider.range_min - 0.0).abs() < 1e-4);
    assert!((slider.range_max - 20.0).abs() < 1e-4);

    let hinge = doc
        .joints
        .iter()
        .find(|j| j.name == "hinge")
        .expect("hinge joint");
    assert_eq!(hinge.kind, "revolute");
    assert_eq!(hinge.parent, "base");
    assert_eq!(hinge.child, "lid");
    assert_eq!(hinge.axis, [1.0, 0.0, 0.0]);
    assert_eq!(hinge.origin_mm, [0.0, 20.0, 12.0]);
    assert!((hinge.range_min - 0.0).abs() < 1e-4);
    assert!((hinge.range_max - 110.0).abs() < 1e-4);

    // Verify real 3D physical mate translation!
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build mated assembly");
    assert_scene_clean_and_watertight(&mesh, "mated assembly");

    let base_p = mesh.parts.iter().find(|p| p.name == "base").unwrap();
    let lid_p = mesh.parts.iter().find(|p| p.name == "lid").unwrap();
    let pin_p = mesh.parts.iter().find(|p| p.name == "pin").unwrap();
    let tab_p = mesh.parts.iter().find(|p| p.name == "side_tab").unwrap();

    // 1. Planar +Z mate: lid.bounds.min.z == base.bounds.max.z + 0.2 mm (within < 0.05 mm!)
    assert!(
        (lid_p.bounds.min.z - (base_p.bounds.max.z + 0.2)).abs() < 0.05,
        "lid did not mate cleanly onto base.top + 0.2 mm: lid.min.z={} base.max.z={}",
        lid_p.bounds.min.z,
        base_p.bounds.max.z
    );

    // 2. Coaxial cylindrical mate: pin XY center snaps onto bore_seat at (10 mm, 5 mm)!
    let pin_c = pin_p.bounds.center();
    assert!(
        (pin_c.x - 10.0).abs() < 0.05 && (pin_c.y - 5.0).abs() < 0.05,
        "pin did not align coaxially with base.bore_seat (10, 5): pin center=({:.3}, {:.3})",
        pin_c.x,
        pin_c.y
    );

    // 3. Planar +X side mate: side_tab.min.x == base.max.x + 0.5 mm!
    assert!(
        (tab_p.bounds.min.x - (base_p.bounds.max.x + 0.5)).abs() < 0.05,
        "side_tab did not mate onto base.right + 0.5 mm: tab.min.x={} base.max.x={}",
        tab_p.bounds.min.x,
        base_p.bounds.max.x
    );

    // 4. Parametric override updates mate position dynamically through incremental DAG cache!
    let mut cache = DagCache::new();
    let mut ov = BTreeMap::new();
    ov.insert("base_h".into(), 20.0);
    let (m_ov, _) = build_scene_incremental(&doc, &ov, 0.0, &mut cache).expect("dag override");
    let base_ov = m_ov.parts.iter().find(|p| p.name == "base").unwrap();
    let lid_ov = m_ov.parts.iter().find(|p| p.name == "lid").unwrap();
    assert!(
        (lid_ov.bounds.min.z - (base_ov.bounds.max.z + 0.2)).abs() < 0.05
            && (base_ov.bounds.max.z - 20.0).abs() < 0.05,
        "parametric mate override failed: base.max.z={} lid.min.z={}",
        base_ov.bounds.max.z,
        lid_ov.bounds.min.z
    );
}

#[test]
fn full_v21_kernel_ops_matrix_watertight_and_incremental_dag() {
    let src = r#"parts 1
name = "Full v2.1 Kernel Matrix"
param spring_r = 7.0 mm in 4.0..14.0 step 0.5 "Spring radius"

part cyl_fillet {
    cylinder(20 mm, 14 mm) |> fillet(1.5 mm)
}

part var_fillet_perim {
    box(28 mm, 22 mm, 12 mm) |> variable_fillet(r_start: 1.0 mm, r_end: 3.0 mm) |> translate(35 mm, 0 mm, 0 mm)
}

part helical_spring {
    sweep_helix(radius: spring_r, pitch: 3.5 mm, turns: 4, wire_d: 1.4 mm) |> translate(75 mm, 0 mm, 0 mm)
}

part canopy_shell {
    nurbs_canopy(w: 38 mm, d: 26 mm, crown_h: 10 mm, thickness: 2.2 mm)
        |> trim_hole(u: 0.5, v: 0.5, d: 8 mm)
        |> translate(0 mm, 45 mm, 0 mm)
}

part sheet_l {
    sheet_bracket(w: 44 mm, base_l: 30 mm, flange_h: 24 mm, thickness: 2.0 mm, bend_r: 2.5 mm, angle: 60 deg, k_factor: 0.40)
        |> translate(60 mm, 45 mm, 0 mm)
}

part stiff_rib {
    rib(w: 22 mm, d: 4 mm, h: 9 mm, r_start: 1.2 mm, r_end: 3.2 mm) |> translate(110 mm, 45 mm, 0 mm)
}
"#;
    let doc = parse_parts(src, None).expect("parse full matrix");
    assert_eq!(doc.sheet_decls.len(), 1);
    assert!((doc.sheet_decls[0].bend_angle_deg - 60.0).abs() < 1e-3);

    let mut cache = DagCache::new();
    let (m1, s1) =
        build_scene_incremental(&doc, &BTreeMap::new(), 0.0, &mut cache).expect("cold matrix");
    assert_scene_clean_and_watertight(&m1, "full v2.1 matrix");
    assert_eq!(m1.parts.len(), 6);
    assert_eq!(s1.cache_hits, 0);

    // Mutate only spring_r -> other 5 parts MUST hit cache!
    let mut ov = BTreeMap::new();
    ov.insert("spring_r".into(), 9.0);
    let (m2, s2) = build_scene_incremental(&doc, &ov, 0.0, &mut cache).expect("warm matrix");
    assert_scene_clean_and_watertight(&m2, "full v2.1 matrix override");
    assert_eq!(
        s2.cache_hits, 5,
        "expected 5 untouched parts to hit DAG cache: {s2:?}"
    );
    assert_eq!(
        s2.cache_misses, 2,
        "expected spring + assembly.root to rebuild: {s2:?}"
    );
}

#[test]
fn multi_hole_nurbs_zero_place_mate_all_joint_kinds_and_shell_fallback() {
    // 1. Two trimmed holes on one NURBS canopy + shell fallback on drafted solid
    let multi_src = r#"parts 1
name = "Edge Cases"

part dual_port_canopy {
    nurbs_canopy(w: 52 mm, d: 34 mm, crown_h: 13 mm, thickness: 2.2 mm)
        |> trim_hole(u: 0.34, v: 0.5, d: 6 mm)
        |> trim_hole(u: 0.66, v: 0.5, d: 6 mm)
}

part drafted_shell {
    draft(rounded_rect(32 mm, 24 mm, 4 mm), 14 mm, 4 deg)
        |> shell(2.0 mm)
        |> translate(70 mm, 0 mm, 0 mm)
}
"#;
    let mdoc = parse_parts(multi_src, None).expect("parse multi-hole + drafted shell");
    let mmesh = build_scene_for_doc(&mdoc, &BTreeMap::new(), 0.0).expect("build edge cases");
    assert_scene_clean_and_watertight(&mmesh, "multi-hole nurbs & drafted shell");
    assert!(mmesh.face_by_path("dual_port_canopy.skin").is_some());
    assert!(mmesh.face_by_path("dual_port_canopy.port").is_some());

    // 2. Assembly mate WITHOUT explicit `place` statements + all 4 joint kinds (incl. shorthand range)
    let mech_src = r#"parts 1
name = "Zero-Place Mate & All Joints"

part base { box(40 mm, 30 mm, 12 mm) }
part lid  { box(40 mm, 30 mm, 4 mm) }
part screw { cylinder(8 mm, 14 mm) |> translate(0 mm, 0 mm, 20 mm) }
part cap   { box(12 mm, 12 mm, 3 mm) |> translate(0 mm, 0 mm, 40 mm) }

assembly {
    mate lid.bottom to base.top gap: 0.2 mm
    joint hinge = revolute(base, lid, axis: x, origin: (0 mm, 15 mm, 12 mm), range: 0..110 deg)
    joint lead  = helical(lid, screw, axis: z, origin: (0 mm, 0 mm, 16 mm), range: 0 deg..720 deg)
    joint lock  = fixed(screw, cap)
}
"#;
    let mech_doc = parse_parts(mech_src, None).expect("parse zero-place mate");
    assert!(
        mech_doc.ref_errors.is_empty(),
        "ref_errors: {:?}",
        mech_doc.ref_errors
    );
    assert_eq!(mech_doc.joints.len(), 3);
    assert_eq!(mech_doc.joints[0].kind, "revolute");
    assert!((mech_doc.joints[0].range_max - 110.0).abs() < 1e-4);
    assert_eq!(mech_doc.joints[1].kind, "helical");
    assert!((mech_doc.joints[1].range_max - 720.0).abs() < 1e-4);
    assert_eq!(mech_doc.joints[2].kind, "fixed");

    let mech_mesh =
        build_scene_for_doc(&mech_doc, &BTreeMap::new(), 0.0).expect("build zero-place");
    assert_scene_clean_and_watertight(&mech_mesh, "zero-place mate");
    let b = mech_mesh.parts.iter().find(|p| p.name == "base").unwrap();
    let l = mech_mesh.parts.iter().find(|p| p.name == "lid").unwrap();
    assert!(
        (l.bounds.min.z - (b.bounds.max.z + 0.2)).abs() < 0.05,
        "zero-place mate failed: lid.min.z={} base.max.z={}",
        l.bounds.min.z,
        b.bounds.max.z
    );
}

#[test]
fn cold_start_regressions_chamfer_pocket_deterministic_outer_and_material_inheritance() {
    // 1. Single-part material inheritance when top-level `material` is omitted, PLUS `|> pocket |> chamfer` preservation
    let arm_src = r#"parts 1
name = "Cold-Start Regression Arm"

part arm {
    material = "PA12-CF"
    base = rounded_rect(80 mm, 20 mm, 4 mm)
    cut  = slot(32 mm, 6 mm)
    solid = extrude(base, 6 mm) |> pocket(cut, depth: 2.5 mm) |> chamfer(0.4 mm)
}
"#;
    let arm_doc = parse_parts(arm_src, None).expect("parse arm");
    assert_eq!(
        arm_doc.material, "PA12-CF",
        "single-part material must inherit onto doc.material when top-level material is omitted"
    );
    let arm_mesh = build_scene_for_doc(&arm_doc, &BTreeMap::new(), 0.0).expect("build arm");
    assert_scene_clean_and_watertight(&arm_mesh, "chamfer-after-pocket");
    let has_pocket_face = arm_mesh.faces.iter().any(|f| f.path.contains("pocket"));
    assert!(
        has_pocket_face,
        "chamfer_top_bottom must preserve blind pockets; faces={:?}",
        arm_mesh.faces.iter().map(|f| &f.path).collect::<Vec<_>>()
    );

    // 2. Deterministic 2D boolean outer[i] face ordering across repeated runs
    let yoke_src = r#"parts 1
name = "Deterministic 2D Boolean"

part yoke {
    outer  = rect(60 mm, 40 mm)
    cutout = rect(36 mm, 28 mm) |> translate(0 mm, 10 mm)
    prof   = outer - cutout
    solid  = extrude(prof, 12 mm)
}
"#;
    let first_doc = parse_parts(yoke_src, None).expect("parse yoke");
    let first_mesh = build_scene_for_doc(&first_doc, &BTreeMap::new(), 0.0).expect("build yoke 0");
    let expected_order: Vec<(String, [i32; 3])> = first_mesh
        .faces
        .iter()
        .filter(|f| f.path.starts_with("yoke.outer["))
        .map(|f| {
            (
                f.path.clone(),
                [
                    (f.normal.x * 1000.0).round() as i32,
                    (f.normal.y * 1000.0).round() as i32,
                    (f.normal.z * 1000.0).round() as i32,
                ],
            )
        })
        .collect();
    assert!(expected_order.len() >= 6);
    for run in 0..8 {
        let m = build_scene_for_doc(&first_doc, &BTreeMap::new(), 0.0).expect("build yoke repeat");
        let order: Vec<(String, [i32; 3])> = m
            .faces
            .iter()
            .filter(|f| f.path.starts_with("yoke.outer["))
            .map(|f| {
                (
                    f.path.clone(),
                    [
                        (f.normal.x * 1000.0).round() as i32,
                        (f.normal.y * 1000.0).round() as i32,
                        (f.normal.z * 1000.0).round() as i32,
                    ],
                )
            })
            .collect();
        assert_eq!(
            order, expected_order,
            "outer[i] face ordering drifted on run {run}"
        );
    }
}
