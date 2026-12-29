use parts_fab::dxf::{
    PT_PER_MM, PdfOrientation, compute_pdf_tile_layout, export_cut_template_pdf,
    export_flat_pattern_dxf, parse_and_verify_dxf, write_cut_template_pdf, write_flat_pattern_dxf,
};
use parts_fab::sheet_metal::{
    BendDirection, DfmSeverity, FlangeEdge, SheetFlange, SheetHole, SheetMaterial, SheetPartSpec,
    bend_allowance_mm, bend_deduction_mm, default_sheet_spec_for_scene, neutral_axis_radius_mm,
    outside_setback_mm, unfold_sheet_metal,
};
use parts_fab::urdf::{
    UrdfJointType, compute_mesh_inertia_kg_m2, export_urdf, infer_urdf_joints, validate_urdf,
    write_urdf_bundle,
};
use parts_geom::{BRepAssembly, box_solid, cylinder_solid, sphere_solid, translate};
use parts_lang::{
    build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
    sample_electronics_enclosure_source, sample_geared_latch_source,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

fn tmp_dir(tag: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    std::env::temp_dir().join(format!("parts_fab_p4_{nanos}_{tag}"))
}

fn compliant_al5052_bracket() -> SheetPartSpec {
    SheetPartSpec {
        name: "Servo Mount Bracket".into(),
        material: SheetMaterial::Al5052H32,
        thickness_mm: 2.0,
        k_factor_override: None,
        base_width_mm: 80.0,
        base_length_mm: 54.0,
        base_holes: vec![
            SheetHole {
                name: "base_l".into(),
                center_xy: [28.0, 27.0],
                diameter_mm: 4.5,
            },
            SheetHole {
                name: "base_r".into(),
                center_xy: [52.0, 27.0],
                diameter_mm: 4.5,
            },
        ],
        flanges: vec![
            SheetFlange {
                name: "flange_left".into(),
                length_mm: 28.0,
                width_mm: 54.0,
                bend_angle_deg: 90.0,
                inner_radius_mm: 2.5,
                direction: BendDirection::Up,
                attached_edge: FlangeEdge::Left,
                relief_width_mm: 2.5,
                relief_depth_mm: 5.0,
                holes: vec![SheetHole {
                    name: "ear_left_m4".into(),
                    center_xy: [27.0, 18.0],
                    diameter_mm: 4.5,
                }],
            },
            SheetFlange {
                name: "flange_right".into(),
                length_mm: 28.0,
                width_mm: 54.0,
                bend_angle_deg: 90.0,
                inner_radius_mm: 2.5,
                direction: BendDirection::Up,
                attached_edge: FlangeEdge::Right,
                relief_width_mm: 2.5,
                relief_depth_mm: 5.0,
                holes: vec![SheetHole {
                    name: "ear_right_m4".into(),
                    center_xy: [27.0, 18.0],
                    diameter_mm: 4.5,
                }],
            },
            SheetFlange {
                name: "rear_tab".into(),
                length_mm: 24.0,
                width_mm: 36.0,
                bend_angle_deg: 90.0,
                inner_radius_mm: 2.5,
                direction: BendDirection::Down,
                attached_edge: FlangeEdge::Top,
                relief_width_mm: 2.5,
                relief_depth_mm: 5.0,
                holes: vec![SheetHole {
                    name: "tab_hole".into(),
                    center_xy: [18.0, 15.0],
                    diameter_mm: 5.0,
                }],
            },
        ],
    }
}

#[test]
fn analytical_bend_math_matches_hand_calculated_oracle() {
    // Hand-calculated oracle: 90 deg, T = 2.0 mm, R = 2.5 mm, K = 0.40
    let rn = neutral_axis_radius_mm(2.5, 2.0, 0.40);
    let ba = bend_allowance_mm(90.0, 2.5, 2.0, 0.40);
    let ossb = outside_setback_mm(90.0, 2.5, 2.0);
    let bd = bend_deduction_mm(90.0, 2.5, 2.0, 0.40);

    assert!((rn - 3.3000).abs() < 1e-12, "Rn = {rn}");
    assert!((ba - 5.183627878423159).abs() < 1e-9, "BA = {ba}");
    assert!((ba - 5.1836).abs() < 1e-4, "BA = {ba}");
    assert!((ossb - 4.5000).abs() < 1e-9, "OSSB = {ossb}");
    assert!((bd - 3.816372121576841).abs() < 1e-9, "BD = {bd}");
    assert!((bd - 3.8164).abs() < 1e-4, "BD = {bd}");

    // Non-90 degree bend check (60 deg, T=1.5 mm, R=2.0 mm, K=0.44)
    let ba60 = bend_allowance_mm(60.0, 2.0, 1.5, 0.44);
    let expected_ba60 = (PI / 3.0) * (2.0 + 0.44 * 1.5);
    assert!((ba60 - expected_ba60).abs() < 1e-12);
    let ossb60 = outside_setback_mm(60.0, 2.0, 1.5);
    let expected_ossb60 = (PI / 6.0).tan() * 3.5;
    assert!((ossb60 - expected_ossb60).abs() < 1e-12);
    let bd60 = bend_deduction_mm(60.0, 2.0, 1.5, 0.44);
    assert!((bd60 - (2.0 * expected_ossb60 - expected_ba60)).abs() < 1e-12);

    // Verify all 6 shop material specs match SendCutSend / Protolabs industrial tables
    assert_eq!(SheetMaterial::Al5052H32.default_k_factor(), 0.40);
    assert_eq!(SheetMaterial::Al5052H32.min_bend_radius_mm(2.0), 2.0);
    assert_eq!(SheetMaterial::Al5052H32.yield_mpa(), 193.0);
    assert_eq!(SheetMaterial::Al5052H32.density_g_cm3(), 2.68);

    assert_eq!(SheetMaterial::Al6061T6.default_k_factor(), 0.42);
    assert_eq!(SheetMaterial::Al6061T6.min_bend_radius_mm(2.0), 4.0);
    assert_eq!(SheetMaterial::Al6061T6.yield_mpa(), 276.0);
    assert_eq!(SheetMaterial::Al6061T6.density_g_cm3(), 2.70);

    assert_eq!(SheetMaterial::MildSteel1008.default_k_factor(), 0.44);
    assert_eq!(SheetMaterial::MildSteel1008.yield_mpa(), 285.0);
    assert_eq!(SheetMaterial::MildSteel1008.density_g_cm3(), 7.87);

    assert_eq!(SheetMaterial::Stainless304.default_k_factor(), 0.45);
    assert!((SheetMaterial::Stainless304.min_bend_radius_mm(2.0) - 2.4).abs() < 1e-9);
    assert!((SheetMaterial::Stainless304.min_hole_diam_mm(2.0) - 2.4).abs() < 1e-9);
    assert_eq!(SheetMaterial::Stainless304.yield_mpa(), 215.0);
    assert_eq!(SheetMaterial::Stainless304.density_g_cm3(), 8.00);

    assert_eq!(SheetMaterial::Brass260.default_k_factor(), 0.38);
    assert_eq!(SheetMaterial::Brass260.density_g_cm3(), 8.53);

    assert_eq!(SheetMaterial::Copper110.default_k_factor(), 0.36);
    assert!((SheetMaterial::Copper110.min_bend_radius_mm(2.0) - 1.6).abs() < 1e-9);
    assert_eq!(SheetMaterial::Copper110.density_g_cm3(), 8.94);

    // Verify developed length formula on U-channel: W_flat = base + L1 + L2 - BD1 - BD2
    let u_spec = SheetPartSpec {
        name: "U-Channel Oracle".into(),
        material: SheetMaterial::Al5052H32,
        thickness_mm: 2.0,
        k_factor_override: None,
        base_width_mm: 60.0,
        base_length_mm: 40.0,
        base_holes: Vec::new(),
        flanges: vec![
            SheetFlange {
                name: "left".into(),
                length_mm: 25.0,
                width_mm: 40.0,
                bend_angle_deg: 90.0,
                inner_radius_mm: 2.5,
                direction: BendDirection::Up,
                attached_edge: FlangeEdge::Left,
                relief_width_mm: 0.0,
                relief_depth_mm: 0.0,
                holes: Vec::new(),
            },
            SheetFlange {
                name: "right".into(),
                length_mm: 25.0,
                width_mm: 40.0,
                bend_angle_deg: 90.0,
                inner_radius_mm: 2.5,
                direction: BendDirection::Up,
                attached_edge: FlangeEdge::Right,
                relief_width_mm: 0.0,
                relief_depth_mm: 0.0,
                holes: Vec::new(),
            },
        ],
    };
    let u_rep = unfold_sheet_metal(&u_spec);
    let expected_flat_w = 60.0 + 25.0 + 25.0 - 2.0 * bd;
    assert!(
        (u_rep.flat_width_mm - expected_flat_w).abs() < 1e-6,
        "expected flat width {expected_flat_w:.6}, got {:.6}",
        u_rep.flat_width_mm
    );
    assert!((u_rep.developed_length_mm - expected_flat_w).abs() < 1e-6);
    assert!((u_rep.flat_length_mm - 40.0).abs() < 1e-6);
    assert!(u_rep.dfm_passed);
}

#[test]
fn sendcutsend_dfm_oracle_catches_every_failure_class_and_passes_compliant_bracket() {
    // 1. Compliant Al 5052-H32 bracket with partial-width tab & reliefs passes cleanly
    let good = compliant_al5052_bracket();
    let rep_good = unfold_sheet_metal(&good);
    assert!(
        rep_good.dfm_passed && rep_good.dfm_fail_count == 0 && rep_good.dfm_warn_count == 0,
        "compliant Al5052 bracket must pass cleanly, got findings: {:?}",
        rep_good.findings
    );
    assert_eq!(rep_good.bend_lines.len(), 3);
    assert_eq!(rep_good.holes.len(), 5);
    assert!(rep_good.mass_g > 20.0);

    // 2. Sharp Al 6061-T6 bend (R=2.5 < 2.0*T = 4.0 mm) -> FAIL (cracking risk!)
    let mut bad_6061 = compliant_al5052_bracket();
    bad_6061.material = SheetMaterial::Al6061T6;
    let rep_6061 = unfold_sheet_metal(&bad_6061);
    assert!(!rep_6061.dfm_passed);
    assert!(
        rep_6061
            .findings
            .iter()
            .any(|f| f.code == "MIN_BEND_RADIUS" && f.severity == DfmSeverity::Fail),
        "expected MIN_BEND_RADIUS fail for sharp Al6061T6 bend: {:?}",
        rep_6061.findings
    );

    // 3. Hole too close to bend line (< 2.5*T + R = 7.5 mm) -> FAIL
    let mut bad_hole_dist = compliant_al5052_bracket();
    bad_hole_dist.flanges[0].holes[0].center_xy = [27.0, 6.0];
    let rep_hdist = unfold_sheet_metal(&bad_hole_dist);
    assert!(!rep_hdist.dfm_passed);
    assert!(
        rep_hdist
            .findings
            .iter()
            .any(|f| f.code == "HOLE_TO_BEND_DIST" && f.severity == DfmSeverity::Fail),
        "expected HOLE_TO_BEND_DIST fail: {:?}",
        rep_hdist.findings
    );

    // 4. Flange too short for press-brake die (< max(4T+R, 12.7) = 12.7 mm) -> FAIL
    let mut bad_short = compliant_al5052_bracket();
    bad_short.flanges[0].length_mm = 10.0;
    bad_short.flanges[0].holes.clear();
    let rep_short = unfold_sheet_metal(&bad_short);
    assert!(!rep_short.dfm_passed);
    assert!(
        rep_short
            .findings
            .iter()
            .any(|f| f.code == "MIN_FLANGE_LENGTH" && f.severity == DfmSeverity::Fail),
        "expected MIN_FLANGE_LENGTH fail: {:?}",
        rep_short.findings
    );

    // 5. Hole smaller than laser-piercing limit in Stainless 304 (< 1.2 * T = 2.4 mm) -> FAIL
    let mut bad_small_hole = compliant_al5052_bracket();
    bad_small_hole.material = SheetMaterial::Stainless304;
    bad_small_hole.base_holes[0].diameter_mm = 1.8;
    let rep_shole = unfold_sheet_metal(&bad_small_hole);
    assert!(!rep_shole.dfm_passed);
    assert!(
        rep_shole
            .findings
            .iter()
            .any(|f| f.code == "MIN_HOLE_DIAMETER" && f.severity == DfmSeverity::Fail)
    );

    // 6. Partial-width flange missing corner bend reliefs -> FAIL
    let mut bad_relief = compliant_al5052_bracket();
    bad_relief.flanges[2].relief_width_mm = 0.0;
    bad_relief.flanges[2].relief_depth_mm = 0.0;
    let rep_relief = unfold_sheet_metal(&bad_relief);
    assert!(!rep_relief.dfm_passed);
    assert!(
        rep_relief
            .findings
            .iter()
            .any(|f| f.code == "BEND_RELIEF_MISSING" && f.severity == DfmSeverity::Fail)
    );

    // 7. Flat-pattern self-overlap between two unfolded flanges on the same edge -> FAIL
    let mut bad_overlap = compliant_al5052_bracket();
    let dup = bad_overlap.flanges[0].clone();
    bad_overlap.flanges.push(SheetFlange {
        name: "flange_left_dup".into(),
        ..dup
    });
    let rep_ov = unfold_sheet_metal(&bad_overlap);
    assert!(!rep_ov.dfm_passed);
    assert!(
        rep_ov
            .findings
            .iter()
            .any(|f| f.code == "FLAT_SELF_OVERLAP" && f.severity == DfmSeverity::Fail)
    );

    // 8. default_sheet_spec_for_scene yields DFM-passing specs across all showcase models
    for (name, src) in [
        ("bearing_block", sample_bearing_block_source()),
        ("cable_clip", sample_cable_clip_source()),
        (
            "electronics_enclosure",
            sample_electronics_enclosure_source(),
        ),
        ("geared_latch", sample_geared_latch_source()),
        ("servo_bracket", sample_bearing_block_source()),
    ] {
        let doc = parse_parts(src, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let spec = default_sheet_spec_for_scene(name, &mesh);
        let rep = unfold_sheet_metal(&spec);
        assert!(
            rep.dfm_passed,
            "default_sheet_spec_for_scene(`{name}`) failed DFM: {:?}",
            rep.findings
        );
        assert!(!rep.bend_lines.is_empty());
        assert!(rep.mass_g > 1.0);
    }
}

#[test]
fn dxf_r12_export_and_strict_parser_verification() {
    let spec = compliant_al5052_bracket();
    let rep = unfold_sheet_metal(&spec);
    let dxf = export_flat_pattern_dxf(&rep);

    let ver = parse_and_verify_dxf(&dxf).expect("valid R12 DXF must pass strict verification");
    assert_eq!(ver.acad_version, "AC1009");
    assert_eq!(ver.insunits, Some(4));
    assert!(ver.ltypes.contains(&"CONTINUOUS".to_string()));
    assert!(ver.ltypes.contains(&"DASHED".to_string()));
    for req_layer in [
        "OUTER_CUT",
        "INNER_CUT",
        "BEND_UP",
        "BEND_DOWN",
        "ETCH_TEXT",
    ] {
        assert!(
            ver.layers.iter().any(|l| l == req_layer),
            "missing DXF layer `{req_layer}`"
        );
    }
    assert!(ver.outer_contour_closed);
    assert!(
        ver.max_endpoint_gap_mm < 1e-4,
        "max gap {:.6} mm >= 1e-4 mm",
        ver.max_endpoint_gap_mm
    );
    assert_eq!(ver.circle_count, 5);
    let mut diams = ver.circle_diameters_mm.clone();
    diams.sort_by(|a, b| a.total_cmp(b));
    let expected = [4.5, 4.5, 4.5, 4.5, 5.0];
    for (got, exp) in diams.iter().zip(expected.iter()) {
        assert!(
            (got - exp).abs() < 1e-5,
            "circle diameter mismatch: got {got}, expected {exp}"
        );
    }
    assert_eq!(ver.bend_up_count, 2);
    assert_eq!(ver.bend_down_count, 1);
    assert!(ver.text_count >= 4);
    assert!(dxf.contains("UP 90deg R2.5 K0.40"));
    assert!(dxf.contains("DOWN 90deg R2.5 K0.40"));

    // Negative check: breaking one OUTER_CUT segment must fail closure verification!
    let broken = dxf.replacen("8\nOUTER_CUT\n", "8\nETCH_TEXT\n", 1);
    assert!(
        parse_and_verify_dxf(&broken).is_err(),
        "open outer contour DXF must fail verification"
    );

    // Disk round-trip check
    let dir = tmp_dir("dxf");
    let dxf_path = dir.join("servo_bracket_flat.dxf");
    write_flat_pattern_dxf(&rep, &dxf_path).expect("write DXF");
    let disk_dxf = fs::read_to_string(&dxf_path).expect("read DXF");
    assert!(parse_and_verify_dxf(&disk_dxf).is_ok());
    let _ = fs::remove_dir_all(&dir);

    // 4-flange box chassis with square corner reliefs closes cleanly with zero gap
    let enc_doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let enc_mesh = build_scene_for_doc(&enc_doc, &BTreeMap::new(), 0.0).unwrap();
    let box_spec = default_sheet_spec_for_scene("electronics_enclosure", &enc_mesh);
    let box_rep = unfold_sheet_metal(&box_spec);
    let box_dxf = export_flat_pattern_dxf(&box_rep);
    let box_ver = parse_and_verify_dxf(&box_dxf).expect("4-flange chassis DXF must validate");
    assert!(box_ver.outer_contour_closed);
    assert!(box_ver.max_endpoint_gap_mm < 1e-5);
    assert_eq!(box_ver.outer_cut_segments, 12);
    assert_eq!(box_ver.bend_up_count, 4);
    assert_eq!(box_ver.circle_count, 4);
}

#[test]
fn pdf_1_to_1_cut_template_scale_bar_orientation_and_multipage_tiling() {
    // 1. Standard compliant bracket fits on 1 A4 sheet with exact 283.46 pt (100 mm) scale bar
    let rep = unfold_sheet_metal(&compliant_al5052_bracket());
    let layout = compute_pdf_tile_layout(&rep);
    assert_eq!(layout.total_pages, 1);
    assert!(!layout.is_tiled);

    let pdf_bytes = export_cut_template_pdf(&rep);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.starts_with("%PDF-1.4\n"));
    assert!(pdf_str.trim_end().ends_with("%%EOF"));
    assert!(pdf_str.contains("xref\n"));
    assert!(pdf_str.contains("startxref\n"));
    assert!(pdf_str.contains("/Count 1"));

    // Verify exact 100.0 mm scale bar width = 100 * (72 / 25.4) = 283.46 pt
    let expected_100mm_pt = 100.0 * PT_PER_MM;
    assert!((expected_100mm_pt - 283.4645669).abs() < 1e-4);
    assert!(
        pdf_str.contains("283.46 22.68 re S"),
        "expected exact 100.0 x 8.0 mm calibration bar (283.46 x 22.68 pt)"
    );
    assert!(pdf_str.contains("VERIFY 1:1 SCALE = 100.0 mm BEFORE CUTTING"));
    assert!(pdf_str.contains("DFM PASS"));
    assert!(pdf_str.contains("[5 3] 0 d"), "expected dashed bend lines");
    assert!(
        pdf_str.contains(" c\n"),
        "expected cubic Bezier exact hole circles"
    );

    // 2. Wide flat part (220 x 110 mm) automatically chooses A4 Landscape (1 page)
    let wide_spec = SheetPartSpec {
        name: "Wide Rail Plate".into(),
        material: SheetMaterial::MildSteel1008,
        thickness_mm: 2.0,
        k_factor_override: None,
        base_width_mm: 220.0,
        base_length_mm: 110.0,
        base_holes: vec![SheetHole {
            name: "center".into(),
            center_xy: [110.0, 55.0],
            diameter_mm: 8.0,
        }],
        flanges: Vec::new(),
    };
    let wide_rep = unfold_sheet_metal(&wide_spec);
    let wide_layout = compute_pdf_tile_layout(&wide_rep);
    assert_eq!(wide_layout.orientation, PdfOrientation::A4Landscape);
    assert_eq!(wide_layout.total_pages, 1);
    assert!(!wide_layout.is_tiled);

    // 3. Oversized 320 x 240 mm flat pattern cleanly triggers multi-page A4 tiling with registration targets!
    let big_spec = SheetPartSpec {
        name: "Oversized Chassis Panel".into(),
        material: SheetMaterial::Al5052H32,
        thickness_mm: 2.0,
        k_factor_override: None,
        base_width_mm: 320.0,
        base_length_mm: 240.0,
        base_holes: vec![
            SheetHole {
                name: "corner_a".into(),
                center_xy: [30.0, 30.0],
                diameter_mm: 6.0,
            },
            SheetHole {
                name: "corner_b".into(),
                center_xy: [290.0, 210.0],
                diameter_mm: 6.0,
            },
        ],
        flanges: Vec::new(),
    };
    let big_rep = unfold_sheet_metal(&big_spec);
    let big_layout = compute_pdf_tile_layout(&big_rep);
    assert!(
        big_layout.is_tiled,
        "320x240 mm part must trigger multi-page tiling"
    );
    assert!(
        big_layout.total_pages >= 4 && big_layout.cols >= 2 && big_layout.rows >= 2,
        "expected >= 2x2 tile grid for 320x240 mm, got {:?}",
        big_layout
    );

    let big_pdf = export_cut_template_pdf(&big_rep);
    let big_str = String::from_utf8_lossy(&big_pdf);
    assert!(big_str.starts_with("%PDF-1.4\n"));
    assert!(big_str.trim_end().ends_with("%%EOF"));
    assert!(big_str.contains(&format!("/Count {}", big_layout.total_pages)));
    assert!(big_str.contains("283.46 22.68 re S"));
    assert!(big_str.contains("REG C1R1"));
    assert!(big_str.contains("REG C2R2"));

    // Verify exact byte-offset integrity of PDF xref table & startxref pointer
    let startxref_pos = big_str.rfind("startxref\n").expect("startxref present");
    let xref_declared: usize = big_str[startxref_pos + "startxref\n".len()..]
        .lines()
        .next()
        .unwrap()
        .trim()
        .parse()
        .expect("numeric startxref offset");
    assert_eq!(&big_pdf[xref_declared..xref_declared + 5], b"xref\n");

    let dir = tmp_dir("pdf");
    let pdf_path = dir.join("oversized_cut_template.pdf");
    write_cut_template_pdf(&big_rep, &pdf_path).expect("write PDF");
    assert_eq!(fs::read(&pdf_path).unwrap(), big_pdf);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn tetrahedral_inertia_matches_analytical_box_cylinder_and_sphere() {
    let rho = 2700.0_f64; // kg/m^3 (Al 6061)

    // 1. Rectangular box: 60 x 40 x 20 mm shifted far off-origin (+125, -40, +80 mm)
    let raw_box = box_solid(60.0, 40.0, 20.0, "test_box").unwrap();
    let shifted_box = translate(&raw_box, 125.0, -40.0, 80.0);
    let box_mesh = BRepAssembly::to_scene_mesh("Box", &[shifted_box], 0.05);
    let in_box = compute_mesh_inertia_kg_m2(&box_mesh, box_mesh.parts[0].part_id, rho);

    let (a, b, c) = (0.060_f64, 0.040_f64, 0.020_f64);
    let m_box = rho * a * b * c;
    let ixx_box = m_box * (b * b + c * c) / 12.0;
    let iyy_box = m_box * (a * a + c * c) / 12.0;
    let izz_box = m_box * (a * a + b * b) / 12.0;

    assert!((in_box.mass_kg - m_box).abs() / m_box < 1e-5);
    assert!((in_box.com_m[0] - 0.125).abs() < 1e-5);
    assert!((in_box.com_m[1] - (-0.040)).abs() < 1e-5);
    assert!((in_box.com_m[2] - 0.090).abs() < 1e-5); // box_solid z in [0, 20] + 80 -> center 90 mm
    assert!((in_box.ixx - ixx_box).abs() / ixx_box < 1e-4);
    assert!((in_box.iyy - iyy_box).abs() / iyy_box < 1e-4);
    assert!((in_box.izz - izz_box).abs() / izz_box < 1e-4);
    assert!(in_box.ixy.abs() < 1e-10 && in_box.ixz.abs() < 1e-10 && in_box.iyz.abs() < 1e-10);
    assert!(in_box.is_positive_definite());

    // 2. Solid cylinder: diameter 40 mm (r = 0.020 m), height 80 mm (h = 0.080 m)
    let cyl = cylinder_solid(40.0, 80.0, "test_cyl").unwrap();
    let cyl_mesh = BRepAssembly::to_scene_mesh("Cylinder", &[cyl], 0.01);
    let in_cyl = compute_mesh_inertia_kg_m2(&cyl_mesh, cyl_mesh.parts[0].part_id, rho);

    let (r_c, h_c) = (0.020_f64, 0.080_f64);
    let m_cyl = rho * PI * r_c * r_c * h_c;
    let izz_cyl = 0.5 * m_cyl * r_c * r_c;
    let ixx_cyl = m_cyl * (3.0 * r_c * r_c + h_c * h_c) / 12.0;

    assert!(
        (in_cyl.mass_kg - m_cyl).abs() / m_cyl < 0.01,
        "cyl mass err: got {} vs {}",
        in_cyl.mass_kg,
        m_cyl
    );
    assert!(
        (in_cyl.izz - izz_cyl).abs() / izz_cyl < 0.01,
        "cyl Izz err: got {:.6e} vs {:.6e}",
        in_cyl.izz,
        izz_cyl
    );
    assert!(
        (in_cyl.ixx - ixx_cyl).abs() / ixx_cyl < 0.01,
        "cyl Ixx err: got {:.6e} vs {:.6e}",
        in_cyl.ixx,
        ixx_cyl
    );
    assert!(
        (in_cyl.iyy - ixx_cyl).abs() / ixx_cyl < 0.01,
        "cyl Iyy err: got {:.6e} vs {:.6e}",
        in_cyl.iyy,
        ixx_cyl
    );
    assert!(in_cyl.is_positive_definite());

    // 3. Solid sphere: diameter 50 mm (r = 0.025 m) -> I = (2/5) * m * r^2
    let sph = sphere_solid(50.0, "test_sphere").unwrap();
    let sph_mesh = BRepAssembly::to_scene_mesh("Sphere", &[sph], 0.01);
    let in_sph = compute_mesh_inertia_kg_m2(&sph_mesh, sph_mesh.parts[0].part_id, rho);

    let r_s = 0.025_f64;
    let m_sph = rho * (4.0 / 3.0) * PI * r_s * r_s * r_s;
    let i_sph = 0.4 * m_sph * r_s * r_s;

    assert!(
        (in_sph.mass_kg - m_sph).abs() / m_sph < 0.015,
        "sphere mass err: got {} vs {}",
        in_sph.mass_kg,
        m_sph
    );
    for (axis, got) in [
        ("ixx", in_sph.ixx),
        ("iyy", in_sph.iyy),
        ("izz", in_sph.izz),
    ] {
        let rel = (got - i_sph).abs() / i_sph;
        assert!(
            rel < 0.015,
            "sphere {axis} relative error {:.4}% exceeded 1.5% (got {got:.6e}, expected {i_sph:.6e})",
            rel * 100.0
        );
    }
    assert!(in_sph.is_positive_definite());
}

#[test]
fn urdf_export_and_strict_validation_geared_latch_cable_clip_and_negative_cases() {
    // 1. Geared Latch: latch_body base -> drive_knob (continuous) + cam_gear (revolute 0..95 deg) + 4 fixed hardware links
    let gdoc = parse_parts(sample_geared_latch_source(), None).unwrap();
    let gmesh = build_scene_for_doc(&gdoc, &BTreeMap::new(), 0.0).unwrap();
    let gjoints = infer_urdf_joints("geared_latch", &gmesh);
    let gpkg = export_urdf("geared_latch", &gmesh, &gjoints, "meshes");
    let gval = validate_urdf(&gpkg.urdf_xml).expect("geared-latch URDF must validate");

    assert_eq!(gval.root_link, "latch_body");
    assert_eq!(gval.link_count, 7);
    assert_eq!(gval.joint_count, 6);
    assert_eq!(gval.continuous_joints, 1);
    assert_eq!(gval.revolute_joints, 1);
    assert_eq!(gval.fixed_joints, 4);
    assert!(gval.total_mass_kg > 0.005);

    let cam_joint = gpkg
        .joints
        .iter()
        .find(|j| j.joint_type == UrdfJointType::Revolute)
        .expect("cam revolute joint");
    let lim = cam_joint.limit.expect("cam revolute limits");
    assert!((lim.lower - 0.0).abs() < 1e-6);
    assert!((lim.upper - 95.0_f64.to_radians()).abs() < 1e-5);

    // Bundle write to disk: <robot>.urdf + 7 binary STLs + assembly 3MF
    let out_dir = tmp_dir("urdf_geared_latch");
    let bundle = write_urdf_bundle(&out_dir, "geared_latch", &gmesh, &gjoints)
        .expect("write geared-latch URDF bundle");
    assert!(bundle.urdf_path.is_file());
    assert_eq!(bundle.mesh_stl_paths.len(), 7);
    for stl_p in &bundle.mesh_stl_paths {
        let bytes = fs::read(stl_p).expect("read link STL");
        assert!(bytes.len() > 84, "STL `{}` too small", stl_p.display());
        let tri_count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        assert_eq!(bytes.len(), 84 + tri_count * 50, "exact binary STL framing");
    }
    assert!(bundle.assembly_3mf_path.is_file());
    let _ = fs::remove_dir_all(&out_dir);

    // 2. Cable Clip: clamp base -> latch revolute hinge (0..115 deg) + 2 fixed hardware links
    let cdoc = parse_parts(sample_cable_clip_source(), None).unwrap();
    let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 0.0).unwrap();
    let cjoints = infer_urdf_joints("cable_clip", &cmesh);
    let cpkg = export_urdf("cable_clip", &cmesh, &cjoints, "meshes");
    let cval = validate_urdf(&cpkg.urdf_xml).expect("cable-clip URDF must validate");
    assert_eq!(cval.root_link, "clamp");
    assert_eq!(cval.link_count, 4);
    assert_eq!(cval.joint_count, 3);
    assert_eq!(cval.revolute_joints, 1);
    assert_eq!(cval.fixed_joints, 2);

    // 3. Bearing Block & Electronics Enclosure also export and validate cleanly
    for (name, src) in [
        ("bearing_block", sample_bearing_block_source()),
        (
            "electronics_enclosure",
            sample_electronics_enclosure_source(),
        ),
    ] {
        let doc = parse_parts(src, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let joints = infer_urdf_joints(name, &mesh);
        let pkg = export_urdf(name, &mesh, &joints, "meshes");
        let val = validate_urdf(&pkg.urdf_xml)
            .unwrap_or_else(|e| panic!("URDF validation failed for `{name}`: {e}"));
        assert_eq!(val.link_count, mesh.parts.len());
        assert_eq!(val.joint_count, mesh.parts.len() - 1);
    }

    // 4. Negative validate_urdf oracle checks
    // (a) Triangle inequality violation (izz > ixx + iyy)
    let bad_inertia = r#"<?xml version="1.0"?>
<robot name="bad">
  <link name="base">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.50"/>
    </inertial>
  </link>
</robot>"#;
    assert!(validate_urdf(bad_inertia).is_err());

    // (b) Cycle A -> B -> A
    let cyclic = r#"<?xml version="1.0"?>
<robot name="cycle">
  <link name="a"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="b"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint>
  <joint name="j2" type="fixed"><parent link="b"/><child link="a"/></joint>
</robot>"#;
    assert!(validate_urdf(cyclic).is_err());

    // (c) Disconnected two-root robot
    let disconnected = r#"<?xml version="1.0"?>
<robot name="two_roots">
  <link name="a"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="b"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
</robot>"#;
    assert!(validate_urdf(disconnected).is_err());

    // (d) Revolute joint with inverted limits
    let bad_limits = r#"<?xml version="1.0"?>
<robot name="bad_lim">
  <link name="a"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="b"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <joint name="j1" type="revolute">
    <parent link="a"/><child link="b"/>
    <axis xyz="0 0 1"/>
    <limit lower="2.0" upper="1.0" effort="5" velocity="2"/>
  </joint>
</robot>"#;
    assert!(validate_urdf(bad_limits).is_err());

    // (e) Unbalanced XML closing tag
    let bad_xml = "<robot name=\"x\"><link name=\"a\"></robot>";
    assert!(validate_urdf(bad_xml).is_err());

    // (f) Non-positive-definite inertia (passes triangle inequality, fails Sylvester det > 0)
    let bad_det = r#"<?xml version="1.0"?>
<robot name="bad_det">
  <link name="base">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="1.0" ixy="1.5" ixz="0" iyy="1.0" iyz="0" izz="1.0"/>
    </inertial>
  </link>
</robot>"#;
    assert!(validate_urdf(bad_det).is_err());

    // (g) Zero mass link
    let zero_mass = r#"<?xml version="1.0"?>
<robot name="zero_m">
  <link name="base">
    <inertial>
      <mass value="0.0"/>
      <inertia ixx="1.0" ixy="0" ixz="0" iyy="1.0" iyz="0" izz="1.0"/>
    </inertial>
  </link>
</robot>"#;
    assert!(validate_urdf(zero_mass).is_err());

    // (h) Revolute joint missing <limit>
    let missing_limit = r#"<?xml version="1.0"?>
<robot name="no_lim">
  <link name="a"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="b"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <joint name="j1" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>
</robot>"#;
    assert!(validate_urdf(missing_limit).is_err());
}
