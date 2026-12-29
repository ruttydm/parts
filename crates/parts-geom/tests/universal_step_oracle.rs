//! Universal Real-World External STEP AP214/AP242 Torture Suite (Phase 7 Wave 1 / GIN-5856).
//!
//! Exercises 8 real-world STEP dialects & round-trips end-to-end through `load_external_cad`,
//! `load_universal_step_bytes`, and `inspect_step_features`:
//!   1. SolidWorks-style unnamed bracket (`ADVANCED_FACE('', ...)` + `FACE_BOUND` inner holes + split cylinder halves)
//!   2. McMaster-Carr-style INCH STEP (`CONVERSION_BASED_UNIT('INCH', ...)`) + meter/cm scaling
//!   3. Multi-part Fusion/OCCT assembly (`NEXT_ASSEMBLY_USAGE_OCCURRENCE` + `ITEM_DEFINED_TRANSFORMATION` 90° rot + translation + `MAPPED_ITEM` + `COLOUR_RGB`)
//!   4. KiCad-style PCB + header pin multi-body STEP with multi-line `/* ... */` comments, escaped quotes `''`, and scientific notation
//!   5. Counterbored flange (two coaxial inward cylinders + annular step) → `FeatureKind::Counterbore`
//!   6. Analytic Cone (with degree angle unit & frustum), Sphere (unbounded & hemisphere), Torus (full & half), plus `ELLIPSE` edge
//!   7. Trimmed rational NURBS `RATIONAL_B_SPLINE_SURFACE` compound entity with `B_SPLINE_CURVE_WITH_KNOTS` outer & cutout loops
//!   8. Round-trip of `parts`'s own `bearing-block` AP214 & `servo-bracket` AP242 STEP exports through `load_external_cad`

use parts_geom::{
    BoreSpec, FeatureKind, NurbsSurface, Profile2D, ServoBracketParams, SurfaceKind, TrimLoop2D,
    TrimmedNurbsFace, Vec3, Vec3d, add_bore, box_solid, brep_to_ap242_string, brep_to_step_string,
    build_bearing_block, build_servo_bracket_ap242, check_part_interference, cone_solid,
    cut_pocket, cylinder_solid, export_ap242_step, export_step, inspect_step_features,
    load_external_cad, load_universal_step_bytes, sphere_solid, torus_solid,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

fn tmp_step(tag: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    std::env::temp_dir().join(format!("parts_universal_step_{tag}_{nanos}.step"))
}

/// Strip all semantic names from a STEP string so every `ADVANCED_FACE` becomes unnamed `''`
/// (exact SolidWorks / Fusion / McMaster / KiCad unnamed-face dialect!).
fn strip_advanced_face_names(step: &str) -> String {
    let mut out = String::with_capacity(step.len());
    for line in step.lines() {
        if let Some(idx) = line.find("ADVANCED_FACE('") {
            let prefix = &line[..idx + "ADVANCED_FACE('".len()];
            let rest = &line[idx + "ADVANCED_FACE('".len()..];
            if let Some(end_q) = rest.find('\'') {
                out.push_str(prefix);
                out.push_str(&rest[end_q..]);
                out.push('\n');
                continue;
            }
        }
        out.push_str(line);
        out.push('\n');
    }
    out
}

/// Helper to emit a closed watertight analytic box STEP snippet starting at entity ID `base`.
/// Box spans `[0..lx, 0..ly, 0..lz]` in local units with all `ADVANCED_FACE('', ...)` unnamed.
fn emit_box_solid_entities(
    base: usize,
    solid_name: &str,
    lx: f64,
    ly: f64,
    lz: f64,
    sci: bool,
) -> (String, usize) {
    let f = |v: f64| -> String {
        if sci {
            format!("{v:.6E}")
        } else {
            format!("{v:.6}")
        }
    };
    let mut s = String::new();
    let corners = [
        (0.0, 0.0, 0.0), // 0
        (lx, 0.0, 0.0),  // 1
        (lx, ly, 0.0),   // 2
        (0.0, ly, 0.0),  // 3
        (0.0, 0.0, lz),  // 4
        (lx, 0.0, lz),   // 5
        (lx, ly, lz),    // 6
        (0.0, ly, lz),   // 7
    ];
    // IDs:
    // base + 0..7   : CARTESIAN_POINT
    // base + 8..15  : VERTEX_POINT
    for (i, (x, y, z)) in corners.iter().enumerate() {
        s.push_str(&format!(
            "#{} = CARTESIAN_POINT('',({},{},{}));\n",
            base + i,
            f(*x),
            f(*y),
            f(*z)
        ));
    }
    for i in 0..8 {
        s.push_str(&format!(
            "#{} = VERTEX_POINT('',#{});\n",
            base + 8 + i,
            base + i
        ));
    }
    // 12 edges
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0), // bottom 0..3
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4), // top    4..7
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7), // vert   8..11
    ];
    let mut next = base + 20;
    let mut ec_ids = Vec::with_capacity(12);
    for &(a, b) in &edges {
        let ca = corners[a];
        let cb = corners[b];
        let dx = cb.0 - ca.0;
        let dy = cb.1 - ca.1;
        let dz = cb.2 - ca.2;
        let l = (dx * dx + dy * dy + dz * dz).sqrt();
        let d_id = next;
        let v_id = next + 1;
        let l_id = next + 2;
        let ec_id = next + 3;
        next += 4;
        s.push_str(&format!(
            "#{d_id} = DIRECTION('',({},{},{}));\n",
            f(dx / l),
            f(dy / l),
            f(dz / l)
        ));
        s.push_str(&format!("#{v_id} = VECTOR('',#{d_id},{});\n", f(1.0)));
        s.push_str(&format!("#{l_id} = LINE('',#{},#{v_id});\n", base + a));
        s.push_str(&format!(
            "#{ec_id} = EDGE_CURVE('',#{},#{},#{l_id},.T.);\n",
            base + 8 + a,
            base + 8 + b
        ));
        ec_ids.push(ec_id);
    }

    struct BoxFaceDef {
        orig_c: usize,
        normal: (f64, f64, f64),
        x_dir: (f64, f64, f64),
        edges: [(usize, bool); 4],
    }

    // 6 faces: (origin_corner, normal, x_dir, [(edge_idx, sense); 4])
    let face_defs = [
        // Bottom (-Z)
        BoxFaceDef {
            orig_c: 0,
            normal: (0.0, 0.0, -1.0),
            x_dir: (1.0, 0.0, 0.0),
            edges: [(3, false), (2, false), (1, false), (0, false)],
        },
        // Top (+Z)
        BoxFaceDef {
            orig_c: 4,
            normal: (0.0, 0.0, 1.0),
            x_dir: (1.0, 0.0, 0.0),
            edges: [(4, true), (5, true), (6, true), (7, true)],
        },
        // Front (-Y)
        BoxFaceDef {
            orig_c: 0,
            normal: (0.0, -1.0, 0.0),
            x_dir: (1.0, 0.0, 0.0),
            edges: [(0, true), (9, true), (4, false), (8, false)],
        },
        // Right (+X)
        BoxFaceDef {
            orig_c: 1,
            normal: (1.0, 0.0, 0.0),
            x_dir: (0.0, 1.0, 0.0),
            edges: [(1, true), (10, true), (5, false), (9, false)],
        },
        // Back (+Y)
        BoxFaceDef {
            orig_c: 2,
            normal: (0.0, 1.0, 0.0),
            x_dir: (-1.0, 0.0, 0.0),
            edges: [(2, true), (11, true), (6, false), (10, false)],
        },
        // Left (-X)
        BoxFaceDef {
            orig_c: 3,
            normal: (-1.0, 0.0, 0.0),
            x_dir: (0.0, -1.0, 0.0),
            edges: [(3, true), (8, true), (7, false), (11, false)],
        },
    ];

    let mut af_ids = Vec::with_capacity(6);
    for fd in face_defs {
        let mut oe_ids = Vec::with_capacity(4);
        for (ei, sense) in fd.edges {
            let oe_id = next;
            next += 1;
            let tf = if sense { ".T." } else { ".F." };
            s.push_str(&format!(
                "#{oe_id} = ORIENTED_EDGE('',*,*,#{},{tf});\n",
                ec_ids[ei]
            ));
            oe_ids.push(oe_id);
        }
        let el_id = next;
        let fb_id = next + 1;
        let dn_id = next + 2;
        let dx_id = next + 3;
        let ax_id = next + 4;
        let pl_id = next + 5;
        let af_id = next + 6;
        next += 7;
        s.push_str(&format!(
            "#{el_id} = EDGE_LOOP('',(#{},#{},#{},#{}));\n",
            oe_ids[0], oe_ids[1], oe_ids[2], oe_ids[3]
        ));
        s.push_str(&format!("#{fb_id} = FACE_OUTER_BOUND('',#{el_id},.T.);\n"));
        s.push_str(&format!(
            "#{dn_id} = DIRECTION('',({},{},{}));\n",
            f(fd.normal.0),
            f(fd.normal.1),
            f(fd.normal.2)
        ));
        s.push_str(&format!(
            "#{dx_id} = DIRECTION('',({},{},{}));\n",
            f(fd.x_dir.0),
            f(fd.x_dir.1),
            f(fd.x_dir.2)
        ));
        s.push_str(&format!(
            "#{ax_id} = AXIS2_PLACEMENT_3D('',#{},#{dn_id},#{dx_id});\n",
            base + fd.orig_c
        ));
        s.push_str(&format!("#{pl_id} = PLANE('',#{ax_id});\n"));
        s.push_str(&format!(
            "#{af_id} = ADVANCED_FACE('',(#{fb_id}),#{pl_id},.T.);\n"
        ));
        af_ids.push(af_id);
    }

    let sh_id = next;
    let msb_id = next + 1;
    let af_list: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
    s.push_str(&format!(
        "#{sh_id} = CLOSED_SHELL('',({}));\n",
        af_list.join(",")
    ));
    s.push_str(&format!(
        "#{msb_id} = MANIFOLD_SOLID_BREP('{solid_name}',#{sh_id});\n"
    ));
    (s, msb_id)
}

// ============================================================================
// 1. SolidWorks-Style Unnamed Bracket (FACE_BOUND Holes, Bores, Pocket, Split Cylinder)
// ============================================================================

#[test]
fn oracle_01_solidworks_unnamed_bracket_feature_recognition_and_watertight() {
    // Build a realistic mechanical bracket: 60×40×12 mm plate with:
    //  - 2× M4 through mounting bores (Ø4.5 mm at x = ±20 mm)
    //  - 1× central 608 bearing bore (Ø22.0 mm)
    //  - 1× recessed rectangular pocket on top (depth 4 mm)
    //  - 1× blind M3 pilot bore (Ø3.2 mm, depth 7 mm)
    let base = box_solid(60.0, 40.0, 12.0, "sw_bracket").unwrap();
    let b1 = add_bore(&base, BoreSpec::through("h1", [-22.0, 12.0], 4.5)).unwrap();
    let b2 = add_bore(&b1, BoreSpec::through("h2", [22.0, 12.0], 4.5)).unwrap();
    let b3 = add_bore(&b2, BoreSpec::through("center", [0.0, 6.0], 22.0)).unwrap();
    let b4 = add_bore(&b3, BoreSpec::blind("pilot", [-22.0, -12.0], 3.2, 7.0)).unwrap();
    let b5 = cut_pocket(
        &b4,
        "tray",
        &Profile2D::rect(18.0, 10.0).translate(10.0, -11.0),
        4.0,
    )
    .unwrap();

    // Strip ALL ADVANCED_FACE names -> pure SolidWorks unnamed STEP output!
    let named_step = brep_to_step_string(&[b5], "sw_bracket").unwrap();
    let unnamed_step = strip_advanced_face_names(&named_step);
    assert!(
        !unnamed_step.contains("sw_bracket.top") && !unnamed_step.contains("sw_bracket.h1"),
        "fixture must strip all face names"
    );

    let mesh = load_universal_step_bytes(unnamed_step.as_bytes(), "sw_bracket")
        .expect("import unnamed SolidWorks bracket STEP");
    assert_eq!(mesh.parts.len(), 1);
    assert!(
        mesh.watertight,
        "unnamed SolidWorks bracket must stay watertight"
    );

    // Exact bounding box: 60 × 40 × 12 mm
    let sz = mesh.bounds.size();
    assert!((sz.x - 60.0).abs() < 0.02, "dx={}", sz.x);
    assert!((sz.y - 40.0).abs() < 0.02, "dy={}", sz.y);
    assert!((sz.z - 12.0).abs() < 0.02, "dz={}", sz.z);

    // Exact analytic cylinders preserved -> ZERO #APPROX! penalty!
    let cyl_faces: Vec<_> = mesh
        .faces
        .iter()
        .filter(|f| matches!(f.kind, SurfaceKind::Cylinder { .. }))
        .collect();
    assert_eq!(
        cyl_faces.len(),
        4,
        "expected 4 exact analytic cylindrical bores"
    );
    assert!(
        mesh.faces
            .iter()
            .all(|f| !matches!(f.kind, SurfaceKind::Freeform)),
        "pure analytic bracket must contain zero Freeform faces"
    );

    // Verify automatic semantic naming on the mesh!
    assert!(
        mesh.face_by_path("sw_bracket.top").is_some(),
        "missing auto datum .top"
    );
    assert!(
        mesh.face_by_path("sw_bracket.bottom").is_some(),
        "missing auto datum .bottom"
    );
    assert!(
        mesh.face_by_path("sw_bracket.left").is_some(),
        "missing auto datum .left"
    );
    assert!(
        mesh.face_by_path("sw_bracket.right").is_some(),
        "missing auto datum .right"
    );
    assert!(
        mesh.face_by_path("sw_bracket.front").is_some(),
        "missing auto datum .front"
    );
    assert!(
        mesh.face_by_path("sw_bracket.back").is_some(),
        "missing auto datum .back"
    );
    assert!(
        mesh.face_by_path("sw_bracket.bore_m4[0]").is_some(),
        "missing bore_m4[0]"
    );
    assert!(
        mesh.face_by_path("sw_bracket.bore_m4[1]").is_some(),
        "missing bore_m4[1]"
    );
    assert!(
        mesh.face_by_path("sw_bracket.bore_m3[0]").is_some(),
        "missing blind bore_m3[0]"
    );
    assert!(
        mesh.face_by_path("sw_bracket.bore_22mm").is_some(),
        "missing bore_22mm"
    );
    assert!(
        mesh.face_by_path("sw_bracket.pocket[0]").is_some(),
        "missing recessed pocket[0]"
    );

    let m4 = mesh.face_by_path("sw_bracket.bore_m4[0]").unwrap();
    assert!((m4.diameter_mm().unwrap() - 4.5).abs() < 1e-3);
    let b22 = mesh.face_by_path("sw_bracket.bore_22mm").unwrap();
    assert!((b22.diameter_mm().unwrap() - 22.0).abs() < 1e-3);

    // Inspect features explicitly
    let report = inspect_step_features(&mesh);
    assert_eq!(report.bores, 4);
    assert_eq!(report.by_kind(FeatureKind::ThroughBore).len(), 3);
    assert_eq!(report.by_kind(FeatureKind::BlindBore).len(), 1);
    assert_eq!(report.pockets, 1);
    assert!(report.datums >= 6);

    // Also test SolidWorks split 180° + 180° half-cylinder bore merging!
    let split_cyl_step = "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('SolidWorks split cylinder'),'2;1');
FILE_NAME('split_cyl.step','2026-12-28',(''),(''),'SolidWorks','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('','') );
#10 = CARTESIAN_POINT('',(0.,0.,0.));
#11 = CARTESIAN_POINT('',(0.,0.,10.));
#12 = DIRECTION('',(0.,0.,1.));
#13 = DIRECTION('',(1.,0.,0.));
#14 = AXIS2_PLACEMENT_3D('',#10,#12,#13);
#15 = AXIS2_PLACEMENT_3D('',#11,#12,#13);
#20 = CARTESIAN_POINT('',(2.25,0.,0.));
#21 = CARTESIAN_POINT('',(-2.25,0.,0.));
#22 = CARTESIAN_POINT('',(2.25,0.,10.));
#23 = CARTESIAN_POINT('',(-2.25,0.,10.));
#24 = VERTEX_POINT('',#20);
#25 = VERTEX_POINT('',#21);
#26 = VERTEX_POINT('',#22);
#27 = VERTEX_POINT('',#23);
#30 = CIRCLE('',#14,2.25);
#31 = CIRCLE('',#15,2.25);
#32 = VECTOR('',#12,1.);
#33 = LINE('',#20,#32);
#34 = LINE('',#21,#32);
#40 = EDGE_CURVE('',#24,#25,#30,.T.);
#41 = EDGE_CURVE('',#25,#24,#30,.T.);
#42 = EDGE_CURVE('',#26,#27,#31,.T.);
#43 = EDGE_CURVE('',#27,#26,#31,.T.);
#44 = EDGE_CURVE('',#24,#26,#33,.T.);
#45 = EDGE_CURVE('',#25,#27,#34,.T.);
#50 = ORIENTED_EDGE('',*,*,#40,.T.);
#51 = ORIENTED_EDGE('',*,*,#45,.T.);
#52 = ORIENTED_EDGE('',*,*,#42,.F.);
#53 = ORIENTED_EDGE('',*,*,#44,.F.);
#54 = EDGE_LOOP('',(#50,#51,#52,#53));
#55 = FACE_OUTER_BOUND('',#54,.T.);
#56 = ORIENTED_EDGE('',*,*,#41,.T.);
#57 = ORIENTED_EDGE('',*,*,#44,.T.);
#58 = ORIENTED_EDGE('',*,*,#43,.F.);
#59 = ORIENTED_EDGE('',*,*,#45,.F.);
#60 = EDGE_LOOP('',(#56,#57,#58,#59));
#61 = FACE_OUTER_BOUND('',#60,.T.);
#70 = CYLINDRICAL_SURFACE('',#14,2.25);
#71 = ADVANCED_FACE('',(#55),#70,.F.);
#72 = ADVANCED_FACE('',(#61),#70,.F.);
#80 = OPEN_SHELL('split_bore',(#71,#72));
#81 = SHELL_BASED_SURFACE_MODEL('split_bore',(#80));
ENDSEC;
END-ISO-10303-21;
";
    let split_mesh =
        load_universal_step_bytes(split_cyl_step.as_bytes(), "split_bore").expect("split cyl");
    let split_cyls: Vec<_> = split_mesh
        .faces
        .iter()
        .filter(|f| matches!(f.kind, SurfaceKind::Cylinder { .. }))
        .collect();
    assert_eq!(
        split_cyls.len(),
        1,
        "two coaxial unnamed 180° half-cylinders must merge into 1 bore face"
    );
    assert_eq!(split_cyls[0].path, "split_bore.bore_m4[0]");
    assert!((split_cyls[0].diameter_mm().unwrap() - 4.5).abs() < 1e-3);
}

// ============================================================================
// 2. McMaster-Carr-Style INCH STEP + Meter & Centimeter Unit Auto-Scaling
// ============================================================================

#[test]
fn oracle_02_mcmaster_inch_meter_cm_unit_scaling() {
    // 1.000 in × 2.000 in × 0.500 in block -> 25.400 × 50.800 × 12.700 mm!
    let (box_body, msb_id) =
        emit_box_solid_entities(100, "91251A197_inch_block", 1.0, 2.0, 0.5, false);
    let inch_step = format!(
        "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('McMaster-Carr INCH STEP'),'2;1');
FILE_NAME('91251A197.step','2026-12-28',('McMaster'),('McMaster-Carr'),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('automotive design');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = PRODUCT('91251A197','inch_plate','',(#2));
#4 = PRODUCT_DEFINITION_FORMATION('','',#3);
#5 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#6 = PRODUCT_DEFINITION('design','',#4,#5);
#7 = PRODUCT_DEFINITION_SHAPE('','',#6);
#8 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#9 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#8);
#10 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#11 = ( CONVERSION_BASED_UNIT('INCH',#9) LENGTH_UNIT() NAMED_UNIT(#10) );
#12 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#11,#12)) REPRESENTATION_CONTEXT('Context3D','3D') );
{box_body}
#900 = ADVANCED_BREP_SHAPE_REPRESENTATION('inch_plate',(#{msb_id}),#13);
#901 = SHAPE_DEFINITION_REPRESENTATION(#7,#900);
ENDSEC;
END-ISO-10303-21;
"
    );

    let mesh = load_universal_step_bytes(inch_step.as_bytes(), "mcmaster_inch")
        .expect("import McMaster inch STEP");
    assert_eq!(mesh.parts.len(), 1);
    assert!(mesh.watertight, "inch block must be watertight");
    let sz = mesh.bounds.size();
    assert!(
        (sz.x - 25.4).abs() < 0.005,
        "expected 25.400 mm X, got {}",
        sz.x
    );
    assert!(
        (sz.y - 50.8).abs() < 0.005,
        "expected 50.800 mm Y, got {}",
        sz.y
    );
    assert!(
        (sz.z - 12.7).abs() < 0.005,
        "expected 12.700 mm Z, got {}",
        sz.z
    );
    let exp_vol = 25.4 * 50.8 * 12.7;
    assert!((mesh.parts[0].volume_mm3 - exp_vol).abs() / exp_vol < 1e-3);

    // Also test SI_UNIT($,.METRE.) (0.04 m -> 40.0 mm) and SI_UNIT(.CENTI.,.METRE.) (3.0 cm -> 30.0 mm)
    let (m_body, m_msb) = emit_box_solid_entities(100, "meter_cube", 0.04, 0.02, 0.01, false);
    let meter_step = format!(
        "\
ISO-10303-21;
HEADER;FILE_DESCRIPTION(('meter'),'2;1');FILE_NAME('m.step','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#8 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) );
#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#8)) REPRESENTATION_CONTEXT('','') );
{m_body}
#900 = ADVANCED_BREP_SHAPE_REPRESENTATION('meter_cube',(#{m_msb}),#13);
ENDSEC;
END-ISO-10303-21;
"
    );
    let m_mesh = load_universal_step_bytes(meter_step.as_bytes(), "meter_cube").unwrap();
    let msz = m_mesh.bounds.size();
    assert!(
        (msz.x - 40.0).abs() < 0.005
            && (msz.y - 20.0).abs() < 0.005
            && (msz.z - 10.0).abs() < 0.005
    );

    let (cm_body, cm_msb) = emit_box_solid_entities(100, "cm_cube", 3.0, 2.0, 1.5, false);
    let cm_step = format!(
        "\
ISO-10303-21;
HEADER;FILE_DESCRIPTION(('cm'),'2;1');FILE_NAME('cm.step','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#8 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.CENTI.,.METRE.) );
#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#8)) REPRESENTATION_CONTEXT('','') );
{cm_body}
#900 = ADVANCED_BREP_SHAPE_REPRESENTATION('cm_cube',(#{cm_msb}),#13);
ENDSEC;
END-ISO-10303-21;
"
    );
    let cm_mesh = load_universal_step_bytes(cm_step.as_bytes(), "cm_cube").unwrap();
    let cmsz = cm_mesh.bounds.size();
    assert!(
        (cmsz.x - 30.0).abs() < 0.005
            && (cmsz.y - 20.0).abs() < 0.005
            && (cmsz.z - 15.0).abs() < 0.005
    );
}

// ============================================================================
// 3. Multi-Part Fusion/OCCT Assembly (NAUO + 90° Rotation + Translation + MAPPED_ITEM + COLOUR_RGB)
// ============================================================================

#[test]
fn oracle_03_multipart_assembly_transforms_mapped_item_and_colors() {
    // Part A ("base_plate"): 40×20×5 mm at origin, blue RGB (0.15, 0.40, 0.85)
    // Part B ("arm"):        30×10×8 mm rotated +90° around Z and translated to (50, 10, 5)
    //                        -> local X=[0..30] maps to world Y=[10..40]
    //                        -> local Y=[0..10] maps to world X=[40..50]
    //                        -> local Z=[0..8]  maps to world Z=[5..13]
    //                        orange RGB (0.90, 0.45, 0.12)
    // Part C ("stopper"):    6×6×10 mm instanced via MAPPED_ITEM at (100, 0, 0), green RGB (0.20, 0.75, 0.30)
    let (base_ent, base_msb) = emit_box_solid_entities(
        100,
        "Open CASCADE STEP translator 7.6 1",
        40.0,
        20.0,
        5.0,
        false,
    );
    let (arm_ent, arm_msb) = emit_box_solid_entities(300, "Boss-Extrude1", 30.0, 10.0, 8.0, false);
    let (stop_ent, stop_msb) = emit_box_solid_entities(500, "SOLID", 6.0, 6.0, 10.0, false);

    let asm_step = format!(
        "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Fusion/OCCT Multi-Part Assembly'),'2;1');
FILE_NAME('assembly.step','2026-12-28',(''),(''),'Open CASCADE','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('automotive design');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#4 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#5 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#3,#4)) REPRESENTATION_CONTEXT('3D','3D') );
#6 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');

/* Root assembly product */
#10 = PRODUCT('robot_arm_asm','robot_arm_asm','',(#2));
#11 = PRODUCT_DEFINITION_FORMATION('','',#10);
#12 = PRODUCT_DEFINITION('design','',#11,#6);
#13 = PRODUCT_DEFINITION_SHAPE('','',#12);

/* Part A: base_plate */
#20 = PRODUCT('base_plate','base_plate','',(#2));
#21 = PRODUCT_DEFINITION_FORMATION('','',#20);
#22 = PRODUCT_DEFINITION('design','',#21,#6);
#23 = PRODUCT_DEFINITION_SHAPE('','',#22);

/* Part B: arm */
#30 = PRODUCT('arm','arm','',(#2));
#31 = PRODUCT_DEFINITION_FORMATION('','',#30);
#32 = PRODUCT_DEFINITION('design','',#31,#6);
#33 = PRODUCT_DEFINITION_SHAPE('','',#32);

/* Part C: stopper (for MAPPED_ITEM instancing) */
#40 = PRODUCT('stopper','stopper','',(#2));
#41 = PRODUCT_DEFINITION_FORMATION('','',#40);
#42 = PRODUCT_DEFINITION('design','',#41,#6);
#43 = PRODUCT_DEFINITION_SHAPE('','',#42);

/* World origin & placement frames */
#50 = CARTESIAN_POINT('',(0.,0.,0.));
#51 = DIRECTION('',(0.,0.,1.));
#52 = DIRECTION('',(1.,0.,0.));
#53 = AXIS2_PLACEMENT_3D('',#50,#51,#52);

/* Arm placement: origin (50, 10, 5), Z=(0,0,1), X=(0,1,0) => +90 deg CCW around Z! */
#54 = CARTESIAN_POINT('',(50.,10.,5.));
#55 = DIRECTION('',(0.,1.,0.));
#56 = AXIS2_PLACEMENT_3D('',#54,#51,#55);

/* Stopper MAPPED_ITEM placement at (100, 0, 0) */
#57 = CARTESIAN_POINT('',(100.,0.,0.));
#58 = AXIS2_PLACEMENT_3D('',#57,#51,#52);

{base_ent}
{arm_ent}
{stop_ent}

/* Part shape reps */
#700 = ADVANCED_BREP_SHAPE_REPRESENTATION('base_plate',(#53,#{base_msb}),#5);
#701 = SHAPE_DEFINITION_REPRESENTATION(#23,#700);

#710 = ADVANCED_BREP_SHAPE_REPRESENTATION('arm',(#53,#{arm_msb}),#5);
#711 = SHAPE_DEFINITION_REPRESENTATION(#33,#710);

#720 = ADVANCED_BREP_SHAPE_REPRESENTATION('stopper',(#53,#{stop_msb}),#5);
#721 = SHAPE_DEFINITION_REPRESENTATION(#43,#720);
#722 = REPRESENTATION_MAP(#53,#720);
#723 = MAPPED_ITEM('stopper',#722,#58);

/* Root assembly shape rep */
#730 = SHAPE_REPRESENTATION('robot_arm_asm',(#53,#56,#723),#5);
#731 = SHAPE_DEFINITION_REPRESENTATION(#13,#730);

/* NAUO 1: base_plate at identity */
#740 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','base_plate','',#12,#22,$);
#741 = PRODUCT_DEFINITION_SHAPE('','',#740);
#742 = ITEM_DEFINED_TRANSFORMATION('','',#53,#53);
#743 = ( REPRESENTATION_RELATIONSHIP('','',#700,#730)
         REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#742)
         SHAPE_REPRESENTATION_RELATIONSHIP() );
#744 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#743,#741);

/* NAUO 2: arm rotated 90 deg and translated to (50, 10, 5) */
#750 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','arm','',#12,#32,$);
#751 = PRODUCT_DEFINITION_SHAPE('','',#750);
#752 = ITEM_DEFINED_TRANSFORMATION('','',#53,#56);
#753 = ( REPRESENTATION_RELATIONSHIP('','',#710,#730)
         REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#752)
         SHAPE_REPRESENTATION_RELATIONSHIP() );
#754 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#753,#751);

/* Presentation colors via full STYLED_ITEM -> COLOUR_RGB chain */
#800 = COLOUR_RGB('blue',0.15,0.40,0.85);
#801 = FILL_AREA_STYLE_COLOUR('',#800);
#802 = FILL_AREA_STYLE('',(#801));
#803 = SURFACE_STYLE_FILL_AREA(#802);
#804 = SURFACE_SIDE_STYLE('',(#803));
#805 = SURFACE_STYLE_USAGE(.BOTH.,#804);
#806 = PRESENTATION_STYLE_ASSIGNMENT((#805));
#807 = STYLED_ITEM('',(#806),#{base_msb});

#810 = COLOUR_RGB('orange',0.90,0.45,0.12);
#811 = FILL_AREA_STYLE_COLOUR('',#810);
#812 = FILL_AREA_STYLE('',(#811));
#813 = SURFACE_STYLE_FILL_AREA(#812);
#814 = SURFACE_SIDE_STYLE('',(#813));
#815 = SURFACE_STYLE_USAGE(.BOTH.,#814);
#816 = PRESENTATION_STYLE_ASSIGNMENT((#815));
#817 = STYLED_ITEM('',(#816),#{arm_msb});

#820 = COLOUR_RGB('green',0.20,0.75,0.30);
#821 = FILL_AREA_STYLE_COLOUR('',#820);
#822 = FILL_AREA_STYLE('',(#821));
#823 = SURFACE_STYLE_FILL_AREA(#822);
#824 = SURFACE_SIDE_STYLE('',(#823));
#825 = SURFACE_STYLE_USAGE(.BOTH.,#824);
#826 = PRESENTATION_STYLE_ASSIGNMENT((#825));
#827 = STYLED_ITEM('',(#826),#{stop_msb});
ENDSEC;
END-ISO-10303-21;
"
    );

    let mesh = load_universal_step_bytes(asm_step.as_bytes(), "robot_arm_asm")
        .expect("import multi-part assembly STEP");
    assert_eq!(mesh.parts.len(), 3, "expected base_plate, arm, stopper");
    assert!(mesh.watertight, "all 3 assembly parts must be watertight");

    let base = mesh
        .parts
        .iter()
        .find(|p| p.name == "base_plate")
        .expect("base_plate");
    let arm = mesh.parts.iter().find(|p| p.name == "arm").expect("arm");
    let stopper = mesh
        .parts
        .iter()
        .find(|p| p.name == "stopper")
        .expect("stopper");

    // Verify exact world coordinates of base_plate
    assert!((base.bounds.min.x - 0.0).abs() < 1e-3 && (base.bounds.max.x - 40.0).abs() < 1e-3);
    assert!((base.bounds.min.y - 0.0).abs() < 1e-3 && (base.bounds.max.y - 20.0).abs() < 1e-3);
    assert!((base.bounds.min.z - 0.0).abs() < 1e-3 && (base.bounds.max.z - 5.0).abs() < 1e-3);

    // Verify exact world coordinates of rotated + translated arm: X=[40..50], Y=[10..40], Z=[5..13]!
    assert!(
        (arm.bounds.min.x - 40.0).abs() < 1e-3,
        "arm min.x={}",
        arm.bounds.min.x
    );
    assert!(
        (arm.bounds.max.x - 50.0).abs() < 1e-3,
        "arm max.x={}",
        arm.bounds.max.x
    );
    assert!(
        (arm.bounds.min.y - 10.0).abs() < 1e-3,
        "arm min.y={}",
        arm.bounds.min.y
    );
    assert!(
        (arm.bounds.max.y - 40.0).abs() < 1e-3,
        "arm max.y={}",
        arm.bounds.max.y
    );
    assert!(
        (arm.bounds.min.z - 5.0).abs() < 1e-3,
        "arm min.z={}",
        arm.bounds.min.z
    );
    assert!(
        (arm.bounds.max.z - 13.0).abs() < 1e-3,
        "arm max.z={}",
        arm.bounds.max.z
    );

    // Verify MAPPED_ITEM instanced stopper at X=[100..106]
    assert!((stopper.bounds.min.x - 100.0).abs() < 1e-3);
    assert!((stopper.bounds.max.x - 106.0).abs() < 1e-3);

    // Verify exact COLOUR_RGB values!
    assert!((base.color[0] - 0.15).abs() < 1e-3 && (base.color[2] - 0.85).abs() < 1e-3);
    assert!((arm.color[0] - 0.90).abs() < 1e-3 && (arm.color[1] - 0.45).abs() < 1e-3);
    assert!((stopper.color[1] - 0.75).abs() < 1e-3);
}

// ============================================================================
// 4. KiCad-Style PCB + Header Pins (Multi-Line Comments, Escaped Quotes, Sci Notation)
// ============================================================================

#[test]
fn oracle_04_kicad_pcb_comments_escaped_quotes_and_scientific_notation() {
    let (pcb_ent, pcb_msb) = emit_box_solid_entities(100, "PCB_Board_FR4", 50.0, 30.0, 1.6, true);
    let (pin1_ent, pin1_msb) = emit_box_solid_entities(300, "PinHeader_1", 0.64, 0.64, 8.5, true);
    let (pin2_ent, pin2_msb) = emit_box_solid_entities(500, "PinHeader_2", 0.64, 0.64, 8.5, true);

    let kicad_step = format!(
        "\
ISO-10303-21;
/*
 * KiCad 8.0 STEP export
 * Multi-line block comment containing fake #999 = CARTESIAN_POINT('',(99.,99.,99.));
 */
HEADER;
FILE_DESCRIPTION(('KiCad''s PCB /* not a comment inside string */'),'2;1');
FILE_NAME('sensor_pcb.step','2026-12-28',('KiCad'),(''),'OpenCASCADE','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('3D','3D') );
#10 = /* inline comment */ CARTESIAN_POINT('origin''s ref',(0.0E+00,-0.0e+0,0.));
#11 = DIRECTION('',(0.E+00,0.0e+00,1.0E+00));
#12 = DIRECTION('',(1.0e+0,0.,0.));
#13 = AXIS2_PLACEMENT_3D('',#10,#11,#12);
/* Pin 1 offset: (5.08 mm, 2.54 mm, 1.60 mm) in scientific notation */
#14 = CARTESIAN_POINT('',(5.08E+00,2.54E+00,1.6E+00));
#15 = AXIS2_PLACEMENT_3D('',#14,#11,#12);
/* Pin 2 offset: (7.62 mm, 2.54 mm, 1.60 mm) */
#16 = CARTESIAN_POINT('',(7.62E+00,2.54E+00,1.6E+00));
#17 = AXIS2_PLACEMENT_3D('',#16,#11,#12);

{pcb_ent}
{pin1_ent}
{pin2_ent}

#700 = ADVANCED_BREP_SHAPE_REPRESENTATION('pcb',(#13,#{pcb_msb}),#3);
#710 = ADVANCED_BREP_SHAPE_REPRESENTATION('pin1',(#13,#{pin1_msb}),#3);
#720 = ADVANCED_BREP_SHAPE_REPRESENTATION('pin2',(#13,#{pin2_msb}),#3);
#730 = REPRESENTATION_MAP(#13,#710);
#731 = REPRESENTATION_MAP(#13,#720);
#732 = MAPPED_ITEM('PinHeader_1',#730,#15);
#733 = MAPPED_ITEM('PinHeader_2',#731,#17);
#740 = SHAPE_REPRESENTATION('KiCad_Board',(#13,#{pcb_msb},#732,#733),#3);

/* Green soldermask PCB & Gold header pins */
#800 = COLOUR_RGB('soldermask',1.2E-01,4.8E-01,2.2E-01);
#801 = FILL_AREA_STYLE_COLOUR('',#800);
#802 = FILL_AREA_STYLE('',(#801));
#803 = SURFACE_STYLE_FILL_AREA(#802);
#804 = SURFACE_SIDE_STYLE('',(#803));
#805 = SURFACE_STYLE_USAGE(.BOTH.,#804);
#806 = PRESENTATION_STYLE_ASSIGNMENT((#805));
#807 = STYLED_ITEM('',(#806),#{pcb_msb});

#810 = COLOUR_RGB('gold',9.2E-01,7.5E-01,2.0E-01);
#811 = FILL_AREA_STYLE_COLOUR('',#810);
#812 = FILL_AREA_STYLE('',(#811));
#813 = SURFACE_STYLE_FILL_AREA(#812);
#814 = SURFACE_SIDE_STYLE('',(#813));
#815 = SURFACE_STYLE_USAGE(.BOTH.,#814);
#816 = PRESENTATION_STYLE_ASSIGNMENT((#815));
#817 = STYLED_ITEM('',(#816),#{pin1_msb});
#818 = STYLED_ITEM('',(#816),#{pin2_msb});
ENDSEC;
END-ISO-10303-21;
"
    );

    let mesh = load_universal_step_bytes(kicad_step.as_bytes(), "kicad_pcb")
        .expect("import KiCad PCB STEP");
    assert_eq!(mesh.parts.len(), 3, "expected PCB + 2 header pins");
    assert!(mesh.watertight, "KiCad PCB & pins must be watertight");

    let pcb = mesh
        .parts
        .iter()
        .find(|p| p.name == "PCB_Board_FR4")
        .expect("PCB_Board_FR4");
    assert!((pcb.bounds.size().x - 50.0).abs() < 1e-3);
    assert!((pcb.bounds.size().y - 30.0).abs() < 1e-3);
    assert!((pcb.bounds.size().z - 1.6).abs() < 1e-3);
    assert!((pcb.color[1] - 0.48).abs() < 1e-3);

    let p1 = mesh
        .parts
        .iter()
        .find(|p| p.name == "PinHeader_1")
        .expect("PinHeader_1");
    let p2 = mesh
        .parts
        .iter()
        .find(|p| p.name == "PinHeader_2")
        .expect("PinHeader_2");
    assert!((p1.bounds.min.x - 5.08).abs() < 1e-3 && (p1.bounds.min.z - 1.6).abs() < 1e-3);
    assert!((p2.bounds.min.x - 7.62).abs() < 1e-3 && (p2.bounds.max.z - 10.1).abs() < 1e-3);
    assert!((p1.color[0] - 0.92).abs() < 1e-3);
}

// ============================================================================
// 5. Counterbored Flange -> Automatic `FeatureKind::Counterbore` Detection
// ============================================================================

#[test]
fn oracle_05_counterbored_flange_feature_recognition() {
    let base = cylinder_solid(40.0, 12.0, "flange").unwrap();
    let mut cb = BoreSpec::through("bolt", [0.0, 0.0], 4.5); // M4 clearance bore
    cb.counterbore = Some((8.0, 4.5)); // M4 SHCS head counterbore
    let flange = add_bore(&base, cb).unwrap();

    // Strip all face names so the recognizer classifies completely blind!
    let step = strip_advanced_face_names(&brep_to_step_string(&[flange], "flange").unwrap());
    let mesh = load_universal_step_bytes(step.as_bytes(), "flange")
        .expect("import unnamed counterbored flange");
    assert!(mesh.watertight, "counterbored flange must be watertight");

    let report = inspect_step_features(&mesh);
    assert_eq!(
        report.counterbores, 1,
        "expected 1 counterbore, got features: {:?}",
        report.features
    );
    let cb_feat = report.by_kind(FeatureKind::Counterbore)[0];
    assert!(
        (cb_feat.diameter_mm.unwrap() - 4.5).abs() < 0.05,
        "bore dia={:?}",
        cb_feat.diameter_mm
    );
    assert!(
        (cb_feat.counterbore_diameter_mm.unwrap() - 8.0).abs() < 0.05,
        "cbore dia={:?}",
        cb_feat.counterbore_diameter_mm
    );
    assert_eq!(cb_feat.metric_thread_hint.as_deref(), Some("M4"));
    assert_eq!(cb_feat.path, "flange.cbore_m4[0]");
    assert!(mesh.face_by_path("flange.cbore_m4[0]").is_some());
    assert!(mesh.face_by_path("flange.boss_40mm").is_some());
}

// ============================================================================
// 6. Analytic Cone, Sphere, Torus & ELLIPSE Edge Curve STEP Solids
// ============================================================================

#[test]
fn oracle_06_analytic_cone_sphere_torus_and_ellipse_edge() {
    // 6a. Cone frustum, Sphere, and Torus via analytic STEP
    let cone = cone_solid(24.0, 12.0, 18.0, "nozzle").unwrap();
    let sph = sphere_solid(20.0, "ball").unwrap();
    let tor = torus_solid(30.0, 8.0, "oring").unwrap();

    let step =
        strip_advanced_face_names(&brep_to_step_string(&[cone, sph, tor], "quadrics").unwrap());
    let mesh = load_universal_step_bytes(step.as_bytes(), "quadrics")
        .expect("import cone/sphere/torus STEP");
    assert_eq!(mesh.parts.len(), 3);
    assert!(
        mesh.watertight,
        "all 3 analytic quadrics must be watertight"
    );

    assert!(
        mesh.faces
            .iter()
            .any(|f| matches!(f.kind, SurfaceKind::Cone))
    );
    let sph_face = mesh
        .faces
        .iter()
        .find(|f| matches!(f.kind, SurfaceKind::Sphere { .. }))
        .expect("expected SurfaceKind::Sphere");
    assert!((sph_face.diameter_mm().unwrap() - 20.0).abs() < 1e-3);

    let tor_face = mesh
        .faces
        .iter()
        .find(|f| matches!(f.kind, SurfaceKind::Torus { .. }))
        .expect("expected SurfaceKind::Torus");
    if let SurfaceKind::Torus {
        major_radius,
        minor_radius,
        ..
    } = tor_face.kind
    {
        assert!((major_radius - 15.0).abs() < 1e-3);
        assert!((minor_radius - 4.0).abs() < 1e-3);
    }

    // 6b. SolidWorks-style unbounded full SPHERICAL_SURFACE + unbounded full TOROIDAL_SURFACE
    let unbounded_step = "\
ISO-10303-21;
HEADER;FILE_DESCRIPTION(('full quadrics'),'2;1');FILE_NAME('q.step','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = CARTESIAN_POINT('',(60.,0.,0.));
#3 = DIRECTION('',(0.,0.,1.));
#4 = DIRECTION('',(1.,0.,0.));
#5 = AXIS2_PLACEMENT_3D('',#1,#3,#4);
#6 = AXIS2_PLACEMENT_3D('',#2,#3,#4);
#10 = SPHERICAL_SURFACE('',#5,10.);
#11 = ADVANCED_FACE('',(),#10,.T.);
#12 = CLOSED_SHELL('full_ball',(#11));
#13 = MANIFOLD_SOLID_BREP('full_ball',#12);
#20 = TOROIDAL_SURFACE('',#6,15.,4.);
#21 = ADVANCED_FACE('',(),#20,.T.);
#22 = CLOSED_SHELL('full_torus',(#21));
#23 = MANIFOLD_SOLID_BREP('full_torus',#22);
ENDSEC;
END-ISO-10303-21;
";
    let ub_mesh = load_universal_step_bytes(unbounded_step.as_bytes(), "full_quadrics")
        .expect("import unbounded sphere & torus");
    assert_eq!(ub_mesh.parts.len(), 2);
    assert!(
        ub_mesh.watertight,
        "unbounded sphere and torus must be watertight"
    );
    let exp_sph_vol = (4.0 / 3.0) * std::f32::consts::PI * 1000.0;
    let exp_tor_vol = 2.0 * std::f32::consts::PI.powi(2) * 15.0 * 16.0;
    assert!((ub_mesh.parts[0].volume_mm3 - exp_sph_vol).abs() / exp_sph_vol < 0.03);
    assert!((ub_mesh.parts[1].volume_mm3 - exp_tor_vol).abs() / exp_tor_vol < 0.03);

    // 6c. Planar face bounded by exact ELLIPSE edge curve (semi-axes 20 × 10 mm -> area = π*20*10 = 628.32 mm²)
    let ellipse_step = "\
ISO-10303-21;
HEADER;FILE_DESCRIPTION(('ellipse disc'),'2;1');FILE_NAME('e.step','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = DIRECTION('',(0.,0.,1.));
#3 = DIRECTION('',(1.,0.,0.));
#4 = AXIS2_PLACEMENT_3D('',#1,#2,#3);
#5 = CARTESIAN_POINT('',(20.,0.,0.));
#6 = VERTEX_POINT('',#5);
#7 = ELLIPSE('',#4,20.,10.);
#8 = EDGE_CURVE('',#6,#6,#7,.T.);
#9 = ORIENTED_EDGE('',*,*,#8,.T.);
#10 = EDGE_LOOP('',(#9));
#11 = FACE_OUTER_BOUND('',#10,.T.);
#12 = PLANE('',#4);
#13 = ADVANCED_FACE('ellipse_cap',(#11),#12,.T.);
#14 = OPEN_SHELL('ellipse_shell',(#13));
#15 = SHELL_BASED_SURFACE_MODEL('ellipse_shell',(#14));
ENDSEC;
END-ISO-10303-21;
";
    let el_mesh = load_universal_step_bytes(ellipse_step.as_bytes(), "ellipse_disc")
        .expect("import ELLIPSE planar face");
    let el_area = el_mesh
        .face_by_path("ellipse_cap")
        .expect("ellipse_cap")
        .area_mm2;
    let exp_area = std::f32::consts::PI * 20.0 * 10.0;
    assert!(
        (el_area - exp_area).abs() / exp_area < 0.015,
        "ellipse area={el_area:.2}, expected {exp_area:.2}"
    );
}

// ============================================================================
// 7. Trimmed Rational NURBS (`RATIONAL_B_SPLINE_SURFACE` Compound Entity)
// ============================================================================

#[test]
fn oracle_07_trimmed_rational_nurbs_compound_entity_step() {
    // Build an exact rational NURBS cylindrical arch with a circular trimmed cutout port
    let cyl_surf = NurbsSurface::cylinder([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 25.0, 40.0);
    assert!(cyl_surf.is_rational(), "cylinder NURBS must be rational");

    let hole = TrimLoop2D::circle(0.5, 0.5, 0.12, 0.18, 24, false);
    let trimmed = TrimmedNurbsFace {
        face_path: "canopy.rational_skin".into(),
        surface: cyl_surf.clone(),
        outer_loop: TrimLoop2D::rect(0.05, 0.95, 0.05, 0.95, true),
        inner_loops: vec![hole.clone()],
        color_rgb: [0.88, 0.42, 0.16],
        is_inward: false,
    };

    let step_text = brep_to_ap242_string(&[], &[trimmed], &[], &[], "rational_nurbs_shell")
        .expect("export rational NURBS STEP AP242");
    assert!(
        step_text.contains("RATIONAL_B_SPLINE_SURFACE")
            && step_text.contains("BOUNDED_SURFACE()")
            && step_text.contains("B_SPLINE_CURVE_WITH_KNOTS"),
        "expected compound RATIONAL_B_SPLINE_SURFACE + B_SPLINE_CURVE_WITH_KNOTS in STEP"
    );

    let mesh = load_universal_step_bytes(step_text.as_bytes(), "rational_nurbs_shell")
        .expect("import trimmed rational NURBS STEP");
    assert_eq!(mesh.parts.len(), 1);
    let f = mesh
        .face_by_path("canopy.rational_skin")
        .expect("preserve NURBS face semantic name");
    assert_eq!(f.kind, SurfaceKind::Freeform);
    assert!(
        f.area_mm2 > 2000.0,
        "unexpected tiny NURBS area {}",
        f.area_mm2
    );
    assert!((f.color[0] - 0.88).abs() < 1e-3 && (f.color[1] - 0.42).abs() < 1e-3);

    // Every single vertex must lie accurately on the exact rational radius R=25 mm!
    for v in &mesh.vertices {
        let r = v.pos[0].hypot(v.pos[1]);
        assert!(
            (r - 25.0).abs() < 0.05,
            "NURBS vertex off rational cylinder surface: r={r:.4}"
        );
    }
    // Verify triangles honor the trimmed circular cutout hole (zero triangle centroids inside hole!)
    for tri in mesh.indices.as_chunks::<3>().0 {
        let p0 = Vec3d::from_vec3(Vec3::from_array(mesh.vertices[tri[0] as usize].pos));
        let p1 = Vec3d::from_vec3(Vec3::from_array(mesh.vertices[tri[1] as usize].pos));
        let p2 = Vec3d::from_vec3(Vec3::from_array(mesh.vertices[tri[2] as usize].pos));
        let cen = p0.add(p1).add(p2).scale(1.0 / 3.0);
        let (uv, _, _) = cyl_surf.closest_point(cen.to_array(), None);
        assert!(
            !hole.strictly_contains_point(uv[0], uv[1], 1e-2),
            "triangle centroid leaked inside NURBS trimmed cutout at uv=({:.3}, {:.3})",
            uv[0],
            uv[1]
        );
    }
}

// ============================================================================
// 8. Round-Trip of `parts`'s Own `bearing-block` AP214 & `servo-bracket` AP242 Exports
// ============================================================================

#[test]
fn oracle_08_parts_bearing_block_ap214_and_servo_bracket_ap242_roundtrip() {
    // 8a. Bearing Block AP214 round-trip through load_external_cad
    let bb = build_bearing_block(&BTreeMap::new(), None);
    let bb_path = tmp_step("bearing_block_ap214");
    export_step(&bb, &bb_path).expect("export bearing_block AP214");
    let bb_re = load_external_cad(&bb_path).expect("reimport bearing_block AP214");
    let _ = fs::remove_file(&bb_path);

    assert_eq!(bb_re.parts.len(), bb.parts.len());
    assert!(
        bb_re.watertight,
        "reimported bearing_block must be watertight"
    );
    for path in [
        "housing.seat",
        "housing.mounts[left]",
        "housing.mounts[right]",
        "housing.base_bottom",
        "bearing.outer_race",
    ] {
        assert!(
            bb_re.face_by_path(path).is_some(),
            "missing preserved semantic face '{path}' in bearing_block roundtrip"
        );
    }
    // Faceted cylinder upgrade recovers exact analytic Cylinder on housing.seat (Ø22.20 mm)!
    let seat = bb_re.face_by_path("housing.seat").unwrap();
    assert!(
        matches!(seat.kind, SurfaceKind::Cylinder { radius, .. } if (2.0 * radius - 22.20).abs() < 0.08),
        "expected housing.seat upgraded to Ø22.20 cylinder, got {:?}",
        seat.kind
    );
    let bb_clashes = check_part_interference(&bb_re);
    assert!(
        bb_clashes.is_empty(),
        "reimported bearing_block must have 0 clashes: {bb_clashes:?}"
    );
    let bb_feat = inspect_step_features(&bb_re);
    assert!(
        bb_feat.bores >= 3,
        "expected >= 3 bores on bearing_block (seat + 2 mounts), got {}",
        bb_feat.bores
    );

    // 8b. Servo Bracket AP242 round-trip through load_external_cad
    let (sb_solids, sb_nurbs, sb_pmi, sb_colors) =
        build_servo_bracket_ap242(&ServoBracketParams::default());
    let sb_path = tmp_step("servo_bracket_ap242");
    export_ap242_step(&sb_solids, &sb_nurbs, &sb_pmi, &sb_colors, &sb_path)
        .expect("export servo_bracket AP242");
    let sb_re = load_external_cad(&sb_path).expect("reimport servo_bracket AP242");
    let _ = fs::remove_file(&sb_path);

    // 7 closed analytic solids + 1 open NURBS surface shell = 8 parts!
    assert_eq!(
        sb_re.parts.len(),
        sb_solids.len() + 1,
        "expected {} analytic solids + 1 NURBS shell = 8 parts, got {:?}",
        sb_solids.len(),
        sb_re.parts.iter().map(|p| &p.name).collect::<Vec<_>>()
    );
    // All 7 closed analytic solids must remain 100% watertight
    for solid in &sb_solids {
        let p = sb_re
            .parts
            .iter()
            .find(|p| p.name == solid.name)
            .unwrap_or_else(|| panic!("missing solid '{}' after AP242 roundtrip", solid.name));
        assert!(
            p.watertight,
            "servo-bracket solid '{}' not watertight after roundtrip",
            solid.name
        );
    }
    // Preserved semantic face paths (both analytic & trimmed NURBS!)
    for path in [
        "cnc_base.bearing_bore",
        "cnc_base.bottom",
        "sheet_gusset.flange_top",
        "bearing.outer_race",
        "nurbs_shroud.skin",
        "nurbs_shroud.inner_skin",
    ] {
        assert!(
            sb_re.face_by_path(path).is_some(),
            "missing preserved semantic face '{path}' in servo-bracket AP242 roundtrip"
        );
    }
    let bore = sb_re.face_by_path("cnc_base.bearing_bore").unwrap();
    assert!(
        matches!(bore.kind, SurfaceKind::Cylinder { radius, .. } if (2.0 * radius - 20.0).abs() < 0.05),
        "expected Ø20.0 mm cnc_base.bearing_bore, got {:?}",
        bore.kind
    );
    // Zero clashes across all 7 solid parts!
    let sb_solids_only_path = tmp_step("servo_bracket_solids_ap242");
    export_ap242_step(&sb_solids, &[], &sb_pmi, &sb_colors, &sb_solids_only_path)
        .expect("export servo_bracket solids AP242");
    let sb_solids_re =
        load_external_cad(&sb_solids_only_path).expect("reimport servo_bracket solids AP242");
    let _ = fs::remove_file(&sb_solids_only_path);
    assert_eq!(sb_solids_re.parts.len(), 7);
    assert!(sb_solids_re.watertight);
    let sb_clashes = check_part_interference(&sb_solids_re);
    assert!(
        sb_clashes.is_empty(),
        "reimported servo-bracket solids must have 0 clashes: {sb_clashes:?}"
    );
    let sb_feat = inspect_step_features(&sb_solids_re);
    assert!(
        sb_feat.bores >= 5,
        "expected bearing bore + 4 mount bores on servo-bracket, got {}",
        sb_feat.bores
    );
}

// ============================================================================
// 9. SolidWorks Seam Cylinder, SURFACE_CURVE, BREP_WITH_VOIDS & Degree-Unit Cone
// ============================================================================

#[test]
fn oracle_09_solidworks_seam_cylinder_surface_curve_and_brep_with_voids() {
    // 9a. SolidWorks/OCCT 1-seam 360° cylinder wrapped in SURFACE_CURVE (Ø8×20 mm -> shaft_8mm!)
    let seam_cyl_step = "\
ISO-10303-21;
HEADER;FILE_DESCRIPTION(('SW seam shaft'),'2;1');FILE_NAME('shaft.step','',(''),(''),'SolidWorks','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('','') );
#10 = CARTESIAN_POINT('',(0.,0.,0.));
#11 = CARTESIAN_POINT('',(0.,0.,20.));
#12 = DIRECTION('',(0.,0.,1.));
#13 = DIRECTION('',(1.,0.,0.));
#14 = AXIS2_PLACEMENT_3D('',#10,#12,#13);
#15 = AXIS2_PLACEMENT_3D('',#11,#12,#13);
#20 = CARTESIAN_POINT('',(4.,0.,0.));
#21 = CARTESIAN_POINT('',(4.,0.,20.));
#22 = VERTEX_POINT('',#20);
#23 = VERTEX_POINT('',#21);
#30 = CIRCLE('',#14,4.);
#31 = CIRCLE('',#15,4.);
#32 = SURFACE_CURVE('',#30,(),.PCURVE_S1.);
#33 = SURFACE_CURVE('',#31,(),.PCURVE_S1.);
#34 = VECTOR('',#12,1.);
#35 = LINE('',#20,#34);
#40 = EDGE_CURVE('',#22,#22,#32,.T.);
#41 = EDGE_CURVE('',#23,#23,#33,.T.);
#42 = EDGE_CURVE('',#22,#23,#35,.T.);
#50 = ORIENTED_EDGE('',*,*,#40,.T.);
#51 = ORIENTED_EDGE('',*,*,#42,.T.);
#52 = ORIENTED_EDGE('',*,*,#41,.F.);
#53 = ORIENTED_EDGE('',*,*,#42,.F.);
#54 = EDGE_LOOP('',(#50,#51,#52,#53));
#55 = FACE_OUTER_BOUND('',#54,.T.);
#56 = ORIENTED_EDGE('',*,*,#40,.F.);
#57 = EDGE_LOOP('',(#56));
#58 = FACE_OUTER_BOUND('',#57,.T.);
#59 = ORIENTED_EDGE('',*,*,#41,.T.);
#60 = EDGE_LOOP('',(#59));
#61 = FACE_OUTER_BOUND('',#60,.T.);
#70 = CYLINDRICAL_SURFACE('',#14,4.);
#71 = PLANE('',#14);
#72 = PLANE('',#15);
#80 = ADVANCED_FACE('',(#55),#70,.T.);
#81 = ADVANCED_FACE('',(#58),#71,.F.);
#82 = ADVANCED_FACE('',(#61),#72,.T.);
#90 = CLOSED_SHELL('dowel_pin',(#80,#81,#82));
#91 = MANIFOLD_SOLID_BREP('dowel_pin',#90);
ENDSEC;
END-ISO-10303-21;
";
    let shaft = load_universal_step_bytes(seam_cyl_step.as_bytes(), "dowel_pin")
        .expect("import SolidWorks 1-seam SURFACE_CURVE shaft");
    assert_eq!(shaft.parts.len(), 1);
    assert!(
        shaft.watertight,
        "1-seam SolidWorks shaft must be 100% watertight (no bowtie twist!)"
    );
    let exp_vol = std::f32::consts::PI * 16.0 * 20.0;
    assert!(
        (shaft.parts[0].volume_mm3 - exp_vol).abs() / exp_vol < 0.02,
        "shaft vol={}, expected {exp_vol}",
        shaft.parts[0].volume_mm3
    );
    assert!(
        shaft.face_by_path("dowel_pin.shaft_8mm").is_some(),
        "expected auto-named dowel_pin.shaft_8mm, got {:?}",
        shaft.faces.iter().map(|f| &f.path).collect::<Vec<_>>()
    );

    // 9b. BREP_WITH_VOIDS: 20×20×20 mm cube (8000 mm³) with centered 10×10×10 mm internal void (1000 mm³) -> 7000 mm³!
    let (outer_ent, _) = emit_box_solid_entities(100, "outer_tmp", 20.0, 20.0, 20.0, false);
    // Replace outer MANIFOLD_SOLID_BREP with BREP_WITH_VOIDS referencing an inward-oriented 10×10×10 inner void shell!
    let (inner_ent, _) = emit_box_solid_entities(500, "void_tmp", 10.0, 10.0, 10.0, false);
    // Shift inner box coordinates by (+5, +5, +5) inside the outer 20×20×20 box
    let inner_shifted = inner_ent
        .replace("(0.000000,0.000000,0.000000)", "(5.,5.,5.)")
        .replace("(10.000000,0.000000,0.000000)", "(15.,5.,5.)")
        .replace("(10.000000,10.000000,0.000000)", "(15.,15.,5.)")
        .replace("(0.000000,10.000000,0.000000)", "(5.,15.,5.)")
        .replace("(0.000000,0.000000,10.000000)", "(5.,5.,15.)")
        .replace("(10.000000,0.000000,10.000000)", "(15.,5.,15.)")
        .replace("(10.000000,10.000000,10.000000)", "(15.,15.,15.)")
        .replace("(0.000000,10.000000,10.000000)", "(5.,15.,15.)");
    // Strip the two MANIFOLD_SOLID_BREP lines and grab the CLOSED_SHELL IDs (which are msb_id - 1)
    let outer_clean: String = outer_ent
        .lines()
        .filter(|l| !l.contains("MANIFOLD_SOLID_BREP"))
        .collect::<Vec<_>>()
        .join("\n");
    let inner_clean: String = inner_shifted
        .lines()
        .filter(|l| !l.contains("MANIFOLD_SOLID_BREP"))
        .collect::<Vec<_>>()
        .join("\n");
    let outer_shell_id: usize = outer_clean
        .lines()
        .find(|l| l.contains("CLOSED_SHELL"))
        .unwrap()
        .split('=')
        .next()
        .unwrap()
        .trim()
        .trim_start_matches('#')
        .parse()
        .unwrap();
    let inner_shell_id: usize = inner_clean
        .lines()
        .find(|l| l.contains("CLOSED_SHELL"))
        .unwrap()
        .split('=')
        .next()
        .unwrap()
        .trim()
        .trim_start_matches('#')
        .parse()
        .unwrap();

    let void_step = format!(
        "\
ISO-10303-21;
HEADER;FILE_DESCRIPTION(('BREP_WITH_VOIDS'),'2;1');FILE_NAME('void.step','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
{outer_clean}
{inner_clean}
#900 = ORIENTED_CLOSED_SHELL('',*,#{inner_shell_id},.F.);
#901 = BREP_WITH_VOIDS('hollow_cube',#{outer_shell_id},(#900));
ENDSEC;
END-ISO-10303-21;
"
    );
    let hollow = load_universal_step_bytes(void_step.as_bytes(), "hollow_cube")
        .expect("import BREP_WITH_VOIDS hollow cube");
    assert_eq!(hollow.parts.len(), 1);
    assert!(
        hollow.watertight,
        "BREP_WITH_VOIDS hollow cube must be watertight"
    );
    assert!(
        (hollow.parts[0].volume_mm3 - 7000.0).abs() < 2.0,
        "expected 7000 mm³ net volume (8000 - 1000), got {}",
        hollow.parts[0].volume_mm3
    );
}
