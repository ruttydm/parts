//! End-to-end proof, calibration and diagnostic regression tests.

use super::*;
use parts_geom::{SurfaceKind, Vec3};
use parts_lang::{
    ModelKind, build_scene_for_doc, parse_parts, sample_bearing_block_source,
    sample_cable_clip_source, sample_electronics_enclosure_source, sample_geared_latch_source,
};

#[test]
fn v6_diagnostic_codes_have_stable_labels() {
    for (code, label) in [
        (DiagnosticCode::EmiLeak, "#EMI_LEAK!"),
        (DiagnosticCode::Vswr, "#VSWR!"),
        (DiagnosticCode::Shatter, "#SHATTER!"),
        (DiagnosticCode::IpLeak, "#IP_LEAK!"),
        (DiagnosticCode::Runaway, "#RUNAWAY!"),
        (DiagnosticCode::Swell, "#SWELL!"),
        (DiagnosticCode::Choked, "#CHOKED!"),
        (DiagnosticCode::Shock, "#SHOCK!"),
        (DiagnosticCode::FatigueLife, "#FATIGUE_LIFE!"),
        (DiagnosticCode::Delam, "#DELAM!"),
        (DiagnosticCode::Moisture, "#MOISTURE!"),
        (DiagnosticCode::SurrogateOod, "#SURROGATE_OOD!"),
    ] {
        assert_eq!(code.as_str(), label);
    }
}

#[test]
fn default_samples_pass_physical_proof() {
    let cal = default_calibration();

    let bdoc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let bparams = bdoc.current_params();
    let bmesh = build_scene_for_doc(&bdoc, &BTreeMap::new(), 0.0).unwrap();
    let brep = evaluate(&bdoc, &bmesh, &bparams, &cal);
    assert!(
        brep.passed,
        "default bearing block should pass: {:?}",
        brep.checks
    );
    assert_eq!(brep.fail_count, 0);
    assert!(brep.watertight);
    assert_eq!(brep.clash_count, 0);

    let cdoc = parse_parts(sample_cable_clip_source(), None).unwrap();
    let cparams = cdoc.current_params();
    let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 0.0).unwrap();
    let crep = evaluate(&cdoc, &cmesh, &cparams, &cal);
    assert!(
        crep.passed,
        "default cable clip should pass: {:?}",
        crep.checks
    );
    assert_eq!(crep.fail_count, 0);

    let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let eparams = edoc.current_params();
    let emesh = build_scene_for_doc(&edoc, &BTreeMap::new(), 0.0).unwrap();
    let erep = evaluate(&edoc, &emesh, &eparams, &cal);
    assert!(
        erep.passed,
        "default electronics enclosure should pass: {:?}",
        erep.checks
    );
    assert_eq!(erep.fail_count, 0);
    assert!(erep.watertight);
    assert_eq!(erep.clash_count, 0);
    assert!(erep.checks.iter().any(|c| c.code == DiagnosticCode::Fit));
}

#[test]
fn tight_bore_triggers_fit_failure() {
    let cal = default_calibration();
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mut params = doc.current_params();
    params.insert("bore_d".into(), 22.05);
    let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
    let rep = evaluate(&doc, &mesh, &params, &cal);

    assert!(!rep.passed);
    let fit = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Fit)
        .unwrap();
    assert_eq!(fit.severity, Severity::Fail);
    assert_eq!(fit.face.as_deref(), Some("housing.seat"));
}

#[test]
fn narrow_pitch_triggers_clash_failure() {
    let cal = default_calibration();
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mut params = doc.current_params();
    params.insert("pitch".into(), 36.0);
    let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
    let rep = evaluate(&doc, &mesh, &params, &cal);

    assert!(!rep.passed);
    assert!(rep.clash_count > 0);
    let clash = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Clash)
        .unwrap();
    assert_eq!(clash.severity, Severity::Fail);
}

#[test]
fn thin_wall_triggers_wall_failure() {
    let cal = default_calibration();
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mut params = doc.current_params();
    params.insert("wall".into(), 1.2);
    let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
    let rep = evaluate(&doc, &mesh, &params, &cal);

    assert!(!rep.passed);
    let wall = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Wall)
        .unwrap();
    assert_eq!(wall.severity, Severity::Fail);
}

#[test]
fn missing_or_stale_calibration_and_loose_bore_fail_honestly() {
    let mut bad_cal = default_calibration();
    bad_cal.calibrated_date.clear();
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mut params = doc.current_params();
    params.insert("bore_d".into(), 22.80);
    let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
    let rep = evaluate(&doc, &mesh, &params, &bad_cal);
    assert!(!rep.passed);
    assert_eq!(
        rep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Cal)
            .unwrap()
            .severity,
        Severity::Fail
    );
    assert_eq!(
        rep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Fit)
            .unwrap()
            .severity,
        Severity::Fail
    );
    let json = serde_json::to_string(&rep).expect("serialize proof json");
    assert!(json.contains("housing.seat"));

    // Stale calibration date (>180 days old) must also fail #CAL!
    let mut stale_cal = default_calibration();
    stale_cal.calibrated_date = "2025-01-10".into();
    let stale_rep = evaluate(&doc, &mesh, &doc.current_params(), &stale_cal);
    assert!(!stale_rep.passed);
    assert_eq!(
        stale_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Cal)
            .unwrap()
            .severity,
        Severity::Fail
    );
}

#[test]
fn unknown_never_becomes_pass_invariants_across_declarative_and_broken_meshes() {
    let cal = default_calibration();

    // 1. Open / broken triangle mesh (even if `mesh.watertight` flag is lying!) MUST fail #SOLID!
    let doc = parse_parts(
        "parts 1\nname = \"Box\"\npart b {\n  box(20 mm, 20 mm, 10 mm)\n}\n",
        None,
    )
    .unwrap();
    let mut broken_mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    assert!(broken_mesh.watertight);
    // Drop one triangle without updating flags -> non-destructive check MUST catch open edges!
    broken_mesh.indices.truncate(broken_mesh.indices.len() - 3);
    let rep = evaluate(&doc, &broken_mesh, &BTreeMap::new(), &cal);
    assert!(!rep.passed);
    assert!(!rep.watertight);
    assert_eq!(
        rep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Solid)
            .unwrap()
            .severity,
        Severity::Fail
    );

    // 2. Overlapping declarative parts MUST fail #CLASH! via real BVH
    let clash_src = r#"parts 1
name = "Clashing Blocks"
part a {
    box(20 mm, 20 mm, 10 mm)
}
part b {
    box(20 mm, 20 mm, 10 mm) |> translate(8 mm, 0 mm, 0 mm)
}
"#;
    let cdoc = parse_parts(clash_src, None).unwrap();
    let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 0.0).unwrap();
    let crep = evaluate(&cdoc, &cmesh, &BTreeMap::new(), &cal);
    assert!(!crep.passed);
    assert!(crep.clash_count > 0);
    let clash_chk = crep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Clash)
        .unwrap();
    assert_eq!(clash_chk.severity, Severity::Fail);
    assert!(clash_chk.detail.contains("a × b"));

    // 3. Thin declarative shell wall (1.0 mm) MUST fail #WALL! via BVH ray-cast
    let thin_src = r#"parts 1
name = "Thin Shell"
part tray {
    box(40 mm, 30 mm, 16 mm) |> shell(1.0 mm, 1.0 mm)
}
"#;
    let tdoc = parse_parts(thin_src, None).unwrap();
    let tmesh = build_scene_for_doc(&tdoc, &BTreeMap::new(), 0.0).unwrap();
    let trep = evaluate(&tdoc, &tmesh, &BTreeMap::new(), &cal);
    assert!(!trep.passed);
    assert!(
        trep.min_wall_mm < 1.3,
        "expected ~1.0 mm, got {}",
        trep.min_wall_mm
    );
    assert_eq!(
        trep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Wall)
            .unwrap()
            .severity,
        Severity::Fail
    );

    // 4. Bad face ref in `must` MUST fail #REF! listing closest candidate faces
    let bad_ref_src = r#"parts 1
name = "Bad Ref"
part plate {
    box(40 mm, 20 mm, 6 mm)
    mount = bore(4.5 mm, at: (0 mm, 0 mm), depth: through)
}
must wall_around(plate.moun_typo) >= 1.6 mm
"#;
    let rdoc = parse_parts(bad_ref_src, None).unwrap();
    let rmesh = build_scene_for_doc(&rdoc, &BTreeMap::new(), 0.0).unwrap();
    let rrep = evaluate(&rdoc, &rmesh, &BTreeMap::new(), &cal);
    assert!(!rrep.passed);
    let ref_chk = rrep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Ref)
        .unwrap();
    assert_eq!(ref_chk.severity, Severity::Fail);
    assert!(
        ref_chk.detail.contains("plate.mount"),
        "expected closest candidate `plate.mount` in: {}",
        ref_chk.detail
    );

    // 5. Bad unit in `must` MUST fail #UNIT!
    let bad_unit_src = r#"parts 1
name = "Bad Unit"
part plate {
    box(30 mm, 20 mm, 6 mm)
}
must wall >= 2 deg
"#;
    let udoc = parse_parts(bad_unit_src, None).unwrap();
    assert!(!udoc.unit_errors.is_empty());
    let umesh = build_scene_for_doc(&udoc, &BTreeMap::new(), 0.0).unwrap();
    let urep = evaluate(&udoc, &umesh, &BTreeMap::new(), &cal);
    assert!(!urep.passed);
    assert_eq!(
        urep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Unit)
            .unwrap()
            .severity,
        Severity::Fail
    );

    // 6. Partdown 2 (`.part`) passes full `parts-proof` evaluation & reports overhang area
    let pd_src = r##"partdown 2
name = "PD2 Bracket"
param w = 40 mm
part plate {
    material "PETG";
    color "#e87036";
    box(w, 24 mm, 6 mm) |> bore(6 mm, at: (0 mm, 0 mm))
}
must watertight(plate)
must wall >= 1.6 mm
"##;
    let pddoc = parse_parts(pd_src, None).unwrap();
    let pdmesh = build_scene_for_doc(&pddoc, &BTreeMap::new(), 0.0).unwrap();
    let pdrep = evaluate(&pddoc, &pdmesh, &pddoc.current_params(), &cal);
    assert!(pdrep.passed, "PD2 bracket should pass: {:?}", pdrep.checks);
    let ov_chk = pdrep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Overhang)
        .unwrap();
    assert!(ov_chk.measured.contains("mm²"));
}

#[test]
fn declarative_fit_rule_evaluates_against_xy_hole_shrink() {
    let cal = default_calibration();
    // Bearing OD = 22.00 mm; bore drawn at 22.05 mm -> printed 21.91 mm -> binds (-0.09 mm)!
    let tight = r#"parts 1
name = "Tight Flange"
buy bearing = "skf/608-2rs" x 1
part plate {
    box(44 mm, 44 mm, 8 mm)
    seat = bore(22.05 mm, at: (0 mm, 0 mm), depth: through)
}
must fit(bearing in plate.seat, gap: 0.04..0.24 mm)
"#;
    let doc = parse_parts(tight, None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let rep = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);
    assert!(!rep.passed);
    assert_eq!(
        rep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Fit)
            .unwrap()
            .severity,
        Severity::Fail
    );

    // Properly compensated Ø22.20 mm bore -> printed Ø22.06 mm (+0.06 mm gap) -> PASS!
    let nominal = tight.replace("22.05 mm", "22.20 mm");
    let ok_doc = parse_parts(&nominal, None).unwrap();
    let ok_mesh = build_scene_for_doc(&ok_doc, &BTreeMap::new(), 0.0).unwrap();
    let ok_rep = evaluate(&ok_doc, &ok_mesh, &BTreeMap::new(), &cal);
    assert!(
        ok_rep.passed,
        "compensated bore should pass: {:?}",
        ok_rep.checks
    );

    // Split ambiguity surfaces as #REF! Fail in parts-proof!
    let split_src = r#"parts 1
name = "Split Ref"
part plate {
    box(40 mm, 20 mm, 8 mm) |> split(plate.top, x, 0 mm)
}
must wall_around(plate.top) >= 1.6 mm
"#;
    let sp_doc = parse_parts(split_src, None).unwrap();
    let sp_mesh = build_scene_for_doc(&sp_doc, &BTreeMap::new(), 0.0).unwrap();
    let sp_rep = evaluate(&sp_doc, &sp_mesh, &BTreeMap::new(), &cal);
    assert!(!sp_rep.passed);
    let sp_ref = sp_rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Ref)
        .unwrap();
    assert_eq!(sp_ref.severity, Severity::Fail);
    assert!(sp_ref.detail.contains("plate.top#0") && sp_ref.detail.contains("plate.top#1"));

    // Thin wall on electronics enclosure fails #WALL!
    let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let mut thin_enc = edoc.current_params();
    thin_enc.insert("wall".into(), 1.4);
    let emesh = build_scene_for_doc(&edoc, &thin_enc, 0.0).unwrap();
    let erep = evaluate(&edoc, &emesh, &thin_enc, &cal);
    assert!(!erep.passed);
    assert_eq!(
        erep.checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Wall)
            .unwrap()
            .severity,
        Severity::Fail
    );

    // Empty scene MUST fail #SOLID!
    let empty_rep = evaluate(&edoc, &SceneMesh::default(), &BTreeMap::new(), &cal);
    assert!(!empty_rep.passed);
    assert_eq!(
        empty_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Solid)
            .unwrap()
            .severity,
        Severity::Fail
    );
}

#[test]
fn bore_orientation_classifier_and_strict_non_inheritance() {
    assert_eq!(
        classify_bore_orientation(Vec3::Z),
        BoreOrientation::Vertical
    );
    assert_eq!(
        classify_bore_orientation(Vec3::new(0.0, 0.0, -1.0)),
        BoreOrientation::Vertical
    );
    assert_eq!(
        classify_bore_orientation(Vec3::Y),
        BoreOrientation::Horizontal
    );
    assert_eq!(
        classify_bore_orientation(Vec3::X),
        BoreOrientation::Horizontal
    );
    assert_eq!(
        classify_bore_orientation(Vec3::new(0.707, 0.0, 0.707)),
        BoreOrientation::Angled
    );

    let mut vert_only = default_calibration();
    vert_only.horizontal_bore = None;
    vert_only.angled_bore = None;
    assert!(
        vert_only
            .bore_calibration_for(BoreOrientation::Vertical)
            .is_some()
    );
    assert!(
        vert_only
            .bore_calibration_for(BoreOrientation::Horizontal)
            .is_none()
    );
    assert!(
        vert_only
            .bore_calibration_for(BoreOrientation::Angled)
            .is_none()
    );

    // BearingBlock has a horizontal bearing seat -> MUST fail #CAL! when horizontal_bore is None
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let params = doc.current_params();
    let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
    let rep = evaluate(&doc, &mesh, &params, &vert_only);
    assert!(!rep.passed);
    let cal_fail = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Cal && c.severity == Severity::Fail)
        .expect("missing horizontal bore must emit #CAL! Fail");
    assert!(
        cal_fail.detail.to_ascii_lowercase().contains("horizontal")
            && cal_fail
                .detail
                .to_ascii_lowercase()
                .contains("cannot inherit"),
        "unexpected #CAL! detail: {}",
        cal_fail.detail
    );
}

#[test]
fn worst_case_interval_bore_fit_and_suggested_diameter() {
    let bcal = BoreCalibration::new(0.14, 0.05);
    // Nominal printed = 22.20 - 0.14 = 22.06 (+0.06 nominal),
    // but worst-case tightest = 22.20 - 0.14 - 0.05 - 22.00 = +0.01 < +0.04 -> FAIL!
    let fail_out = evaluate_bore_fit(
        "608-2RS",
        BoreOrientation::Horizontal,
        22.20,
        bcal,
        (21.991, 22.000),
        (0.04, 0.24),
    );
    assert_eq!(fail_out.severity, Severity::Fail);
    assert!((fail_out.gap_min_mm - 0.01).abs() < 1e-3);
    assert!(fail_out.detail.contains("Suggested drawn Ø:"));

    // Using the suggested drawn Ø centers the worst-case interval inside target -> PASS!
    let pass_out = evaluate_bore_fit(
        "608-2RS",
        BoreOrientation::Horizontal,
        fail_out.suggested_drawn_d_mm,
        bcal,
        (21.991, 22.000),
        (0.04, 0.24),
    );
    assert_eq!(pass_out.severity, Severity::Pass, "{}", pass_out.detail);
}

#[test]
fn calibration_toml_roundtrip_and_disk_persistence() {
    let mut cal = default_calibration();
    cal.angled_bore = None; // verify None orientation stays None across TOML round-trip
    let toml_str = cal.to_toml();
    assert!(toml_str.contains("vertical_bore_undersize_mm"));
    assert!(toml_str.contains("horizontal_bore_undersize_mm"));
    assert!(!toml_str.contains("angled_bore_undersize_mm"));

    let parsed = CalibrationProfile::from_toml(&toml_str).unwrap();
    assert_eq!(parsed.printer, cal.printer);
    assert_eq!(parsed.material, cal.material);
    assert_eq!(parsed.calibrated_date, cal.calibrated_date);
    assert_eq!(parsed.vertical_bore, cal.vertical_bore);
    assert_eq!(parsed.horizontal_bore, cal.horizontal_bore);
    assert_eq!(parsed.angled_bore, None);

    // Also parse docs/04-physical-proof-and-try-it.md format (negative undersize + unquoted date + comments)
    let doc_toml = r#"
# ~/.config/parts/calibrations/bambu-p1s-petg-04.toml
printer = "bambu-p1s"
material = "petg"
nozzle_mm = 0.40
layer_mm = 0.20
measured_date = 2026-12-28
xy_outer_offset_mm = +0.04
vertical_bore_undersize_mm = -0.14   # ±0.04 mm repeatability
vertical_repeatability_mm = 0.04
horizontal_bore_undersize_mm = -0.22 # ±0.06 mm repeatability
horizontal_repeatability_mm = 0.06
"#;
    let doc_cal = CalibrationProfile::from_toml(doc_toml).unwrap();
    assert_eq!(doc_cal.calibrated_date, "2026-12-28");
    assert!((doc_cal.vertical_bore.unwrap().undersize_mm - 0.14).abs() < 1e-4);
    assert!((doc_cal.horizontal_bore.unwrap().undersize_mm - 0.22).abs() < 1e-4);
    assert!(doc_cal.angled_bore.is_none());

    // Disk save/load round-trip
    let tmp_path = std::env::temp_dir().join("parts_proof_cal_roundtrip_test.toml");
    save_calibration(&doc_cal, &tmp_path).unwrap();
    let reloaded = load_calibration(&tmp_path).unwrap();
    let _ = std::fs::remove_file(&tmp_path);
    assert_eq!(reloaded.printer, "bambu-p1s");
    assert_eq!(reloaded.horizontal_bore, doc_cal.horizontal_bore);
}

#[test]
fn calibration_coupon_is_watertight_with_all_named_features_and_passes_proof() {
    let coupon = build_calibration_coupon("Bambu Lab P1S", 0.4);
    assert!(coupon.watertight, "coupon must be watertight");
    let sz = coupon.bounds.size();
    assert!((50.0..=60.0).contains(&sz.x), "coupon X size: {}", sz.x);
    assert!((24.0..=32.0).contains(&sz.y), "coupon Y size: {}", sz.y);
    assert!((10.0..=14.0).contains(&sz.z), "coupon Z size: {}", sz.z);

    let expected_cyls = [
        ("coupon.v_bore_32", 3.2_f32, BoreOrientation::Vertical),
        ("coupon.v_bore_40", 4.0, BoreOrientation::Vertical),
        ("coupon.v_bore_50", 5.0, BoreOrientation::Vertical),
        ("coupon.v_bore_80", 8.0, BoreOrientation::Vertical),
        ("coupon.h_bore_40", 4.0, BoreOrientation::Horizontal),
        ("coupon.h_bore_80", 8.0, BoreOrientation::Horizontal),
        ("coupon.outer_boss_10", 10.0, BoreOrientation::Vertical),
    ];
    for (path, dia, orient) in expected_cyls {
        let f = coupon
            .face_by_path(path)
            .unwrap_or_else(|| panic!("missing coupon face `{path}`"));
        match f.kind {
            SurfaceKind::Cylinder { radius, axis } => {
                assert!(
                    (2.0 * radius - dia).abs() < 0.05,
                    "face {path} expected Ø{dia}, got Ø{}",
                    2.0 * radius
                );
                assert_eq!(
                    classify_bore_orientation(axis),
                    orient,
                    "face {path} orientation"
                );
            }
            other => panic!("expected Cylinder for {path}, got {other:?}"),
        }
    }

    // Layer-contour & bridge analysis: 0 floating islands, 0 excessive bridges, valid 14 mm bridge
    let cal = default_calibration();
    let ib = analyze_layers_and_bridges(&coupon, &cal);
    assert!(
        ib.floating_islands.is_empty(),
        "coupon islands: {:?}",
        ib.floating_islands
    );
    assert!(
        ib.excessive_bridges.is_empty(),
        "coupon excessive bridges: {:?}",
        ib.excessive_bridges
    );
    assert!(
        ib.valid_bridges
            .iter()
            .any(|b| (b.span_mm - 14.0).abs() < 1.0),
        "expected ~14 mm calibration bridge arch, got {:?}",
        ib.valid_bridges
    );

    // Coupon itself passes full parts-proof evaluation!
    let doc = PartDoc {
        source_path: None,
        title: "5-Minute Calibration Coupon".into(),
        model_kind: ModelKind::Declarative,
        source: String::new(),
        params: Vec::new(),
        bought: Vec::new(),
        must_rules: Vec::new(),
        printer_profile: cal.printer.clone(),
        material: cal.material.clone(),
        nozzle_mm: cal.nozzle_mm,
        layer_mm: cal.layer_mm,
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
    let rep = evaluate(&doc, &coupon, &BTreeMap::new(), &cal);
    assert!(
        rep.passed,
        "calibration coupon should pass proof: {:?}",
        rep.checks
    );
}

#[test]
fn one_to_one_bore_metrology_prevents_duplicate_matching() {
    let cal = default_calibration();
    let one_bore_two_bearings = r#"parts 1
name = "Double Claim Test"
buy bearings = "skf/608-2rs" x 2
part plate {
    box(60 mm, 44 mm, 8 mm)
    seat = bore(22.20 mm, at: (0 mm, 0 mm), depth: through)
}
"#;
    let doc = parse_parts(one_bore_two_bearings, None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let metrology = match_hardware_bores_1to1(&doc, &mesh);
    assert_eq!(metrology.matches.len(), 1);
    assert_eq!(metrology.unmatched_requirements.len(), 1);
    assert_eq!(metrology.unmatched_requirements[0].2, 1);

    let rep = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);
    assert!(!rep.passed);
    assert!(rep.checks.iter().any(|c| c.code == DiagnosticCode::Fit
        && c.severity == Severity::Fail
        && c.detail.contains("1-to-1")));
}

#[test]
fn approx_and_stale_diagnostics_behave_honestly() {
    let cal = default_calibration();
    let base_doc = parse_parts(
        "parts 1\nname = \"Box\"\npart b {\n  box(20 mm, 20 mm, 10 mm)\n}\n",
        None,
    )
    .unwrap();
    let mesh = build_scene_for_doc(&base_doc, &BTreeMap::new(), 0.0).unwrap();

    let mut ext_doc = base_doc.clone();
    ext_doc.model_kind = ModelKind::External(std::path::PathBuf::from("bracket.stl"));

    // Default: mesh-only STL emits #APPROX! Warn (never silently Pass!)
    let warn_rep = evaluate(&ext_doc, &mesh, &BTreeMap::new(), &cal);
    let approx_warn = warn_rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Approx)
        .expect("expected #APPROX! check");
    assert_eq!(approx_warn.severity, Severity::Warn);

    // Strict exact B-rep requested: emits #APPROX! Fail + #STALE! Warn on hash mismatch
    let strict_opts = ProofOptions {
        require_exact_brep: true,
        expected_graph_hash: Some(0x1111_2222_3333_4444),
        actual_graph_hash: Some(0xAAAA_BBBB_CCCC_DDDD),
    };
    let strict_rep = evaluate_with_options(&ext_doc, &mesh, &BTreeMap::new(), &cal, &strict_opts);
    assert!(!strict_rep.passed);
    assert_eq!(
        strict_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Approx)
            .unwrap()
            .severity,
        Severity::Fail
    );
    assert_eq!(
        strict_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Stale)
            .unwrap()
            .severity,
        Severity::Warn
    );

    // External analytic STEP (.step / .stp) with planar and/or NURBS faces passes `--require-exact`
    // with ZERO #APPROX! warning or failure!
    let mut step_doc = base_doc.clone();
    step_doc.model_kind = ModelKind::External(std::path::PathBuf::from("solidworks_bracket.step"));
    let step_opts = ProofOptions {
        require_exact_brep: true,
        ..ProofOptions::default()
    };
    let step_rep = evaluate_with_options(&step_doc, &mesh, &BTreeMap::new(), &cal, &step_opts);
    assert!(
        step_rep.passed && step_rep.warn_count == 0 && step_rep.fail_count == 0,
        "analytic external STEP must pass --require-exact with 0 warns/fails: {:?}",
        step_rep.checks
    );
    assert_eq!(
        step_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Approx)
            .unwrap()
            .severity,
        Severity::Pass
    );

    // External STEP containing NURBS Freeform surfaces also passes --require-exact!
    let mut nurbs_mesh = mesh.clone();
    if let Some(first_face) = nurbs_mesh.faces.first_mut() {
        first_face.kind = SurfaceKind::Freeform;
    }
    let nurbs_rep =
        evaluate_with_options(&step_doc, &nurbs_mesh, &BTreeMap::new(), &cal, &step_opts);
    assert!(
        nurbs_rep.passed && nurbs_rep.warn_count == 0 && nurbs_rep.fail_count == 0,
        "NURBS external STEP must pass --require-exact: {:?}",
        nurbs_rep.checks
    );

    // External 3MF still flags #APPROX! Fail under --require-exact
    let mut tmf_doc = base_doc;
    tmf_doc.model_kind = ModelKind::External(std::path::PathBuf::from("bracket.3mf"));
    let tmf_rep = evaluate_with_options(&tmf_doc, &mesh, &BTreeMap::new(), &cal, &step_opts);
    assert!(!tmf_rep.passed);
    assert_eq!(
        tmf_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Approx)
            .unwrap()
            .severity,
        Severity::Fail
    );
}

#[test]
fn default_geared_latch_passes_physical_proof_and_respects_bore_calibration() {
    let cal = default_calibration();
    let doc = parse_parts(sample_geared_latch_source(), None).expect("parse geared latch");
    assert_eq!(doc.model_kind, ModelKind::GearedLatch);
    let params = doc.current_params();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build geared latch");
    let rep = evaluate(&doc, &mesh, &params, &cal);

    assert!(
        rep.passed,
        "default geared-latch.parts must pass parts_proof::evaluate with 0 failures: {:?}",
        rep.checks
    );
    assert_eq!(rep.fail_count, 0);
    assert!(rep.watertight);
    assert_eq!(rep.clash_count, 0);
    assert!(
        rep.checks.iter().any(|c| c.code == DiagnosticCode::Fit
            && c.face.as_deref() == Some("body.pivot_cam")
            && c.severity == Severity::Pass),
        "expected passing horizontal pin bore fit on body.pivot_cam: {:?}",
        rep.checks
    );
    assert!(
        rep.checks.iter().any(|c| c.code == DiagnosticCode::Fit
            && c.face.as_deref() == Some("body.mount_l")
            && c.severity == Severity::Pass),
        "expected passing vertical M3 mount bore fit on body.mount_l: {:?}",
        rep.checks
    );
    assert!(
        rep.checks
            .iter()
            .any(|c| c.code == DiagnosticCode::Overhang && c.severity != Severity::Fail),
        "expected non-failing overhang check on geared latch: {:?}",
        rep.checks
    );

    // Strict horizontal bore non-inheritance: removing horizontal_bore MUST fail #CAL!
    let mut vert_only = cal.clone();
    vert_only.horizontal_bore = None;
    let cal_rep = evaluate(&doc, &mesh, &params, &vert_only);
    assert!(!cal_rep.passed);
    assert!(
        cal_rep.checks.iter().any(|c| {
            c.code == DiagnosticCode::Cal
                && c.severity == Severity::Fail
                && c.face.as_deref() == Some("body.pivot_cam")
        }),
        "missing horizontal bore calibration must fail #CAL! on body.pivot_cam: {:?}",
        cal_rep.checks
    );

    // Lowering `wall` param below `must wall >= 1.8 mm` MUST fail #WALL! honestly
    let mut thin_params = params.clone();
    thin_params.insert("wall".into(), 1.4);
    let thin_mesh = build_scene_for_doc(&doc, &thin_params, 0.0).expect("build thin latch");
    let thin_rep = evaluate(&doc, &thin_mesh, &thin_params, &cal);
    assert!(!thin_rep.passed);
    assert!(
        thin_rep
            .checks
            .iter()
            .any(|c| c.code == DiagnosticCode::Wall && c.severity == Severity::Fail),
        "thin wall param must fail #WALL!: {:?}",
        thin_rep.checks
    );
}

#[test]
fn declarative_multiphysics_cnc_and_montecarlo_proofs() {
    let cal = default_calibration();
    let src = r#"parts 1
name = "Declarative Multi-Physics Module"
material = "PA12-CF"
param wall = 3.0 mm in 2.0..5.0 step 0.2 "Housing wall"
param fan_cfm = 6.5 cfm in 2.0..12.0 step 0.5 "Cooling airflow"
param magnet_gap = 0.40 mm in 0.1..2.0 step 0.05 "Magnet gap"

part housing {
    process = "print"
    box(70 mm, 50 mm, 24 mm) |> shell(wall, wall)
}

part heatsink {
    process = "cnc"
    box(36 mm, 36 mm, 10 mm) |> translate(90 mm, 0 mm, 0 mm)
}

part ctrl_pcb {
    process = "pcb"
    box(40 mm, 30 mm, 1.6 mm) |> translate(0 mm, 60 mm, 0 mm)
}

heat 15 W on ctrl_pcb.top
fan 4010 on housing.front, flow: 6.5 cfm
magnet "N52 6x3" in housing.floor

must watertight(housing, heatsink, ctrl_pcb)
must wall >= 2.5 mm
must keep ctrl_pcb.top below 75 C
must keep housing.front below 60 C
must pull 2.0 N on housing.floor
must assemble 99.5% across 15..55 C
"#;
    let doc = parse_parts(src, None).expect("parse declarative multiphysics");
    assert_eq!(doc.model_kind, ModelKind::Declarative);
    let params = doc.current_params();
    let mesh = build_scene_for_doc(&doc, &params, 0.0).expect("build declarative multiphysics");
    let rep = evaluate(&doc, &mesh, &params, &cal);
    assert!(
        rep.passed,
        "declarative multi-physics module should pass all proofs: {:?}",
        rep.checks
    );
    assert!(
        rep.checks
            .iter()
            .any(|c| c.calibration.contains("forced-air CHT") && c.severity == Severity::Pass),
        "expected forced-air CHT thermal check: {:?}",
        rep.checks
    );
    assert!(
        rep.checks
            .iter()
            .any(|c| c.calibration.contains("N52 magnetostatics") && c.severity == Severity::Pass),
        "expected N52 magnetostatics check: {:?}",
        rep.checks
    );
    assert!(
        rep.checks
            .iter()
            .any(|c| c.title.contains("Monte Carlo") && c.severity == Severity::Pass),
        "expected Monte Carlo stackup check: {:?}",
        rep.checks
    );
    assert!(
        rep.checks
            .iter()
            .any(|c| c.calibration.contains("Aluminum 6061-T6") && c.severity == Severity::Pass),
        "expected CNC DFM check for CNC metal part: {:?}",
        rep.checks
    );

    // Violating `must wall >= 2.5 mm`, overheating, and excessive magnet gap MUST fail!
    let bad_src = src
        .replace("param wall = 3.0 mm", "param wall = 2.0 mm")
        .replace("heat 15 W", "heat 95 W")
        .replace("param magnet_gap = 0.40 mm", "param magnet_gap = 4.00 mm");
    let bad_doc = parse_parts(&bad_src, None).expect("parse failing declarative");
    let bad_params = bad_doc.current_params();
    let bad_mesh = build_scene_for_doc(&bad_doc, &bad_params, 0.0).expect("build failing");
    let bad_rep = evaluate(&bad_doc, &bad_mesh, &bad_params, &cal);
    assert!(!bad_rep.passed);
    assert!(
        bad_rep
            .checks
            .iter()
            .any(|c| c.code == DiagnosticCode::Wall && c.severity == Severity::Fail),
        "2.0 mm wall must fail `must wall >= 2.5 mm`"
    );
    assert!(
        bad_rep
            .checks
            .iter()
            .any(|c| c.calibration.contains("CHT") && c.severity == Severity::Fail),
        "95 W load must fail `< 75 C` thermal limit"
    );
    assert!(
        bad_rep
            .checks
            .iter()
            .any(|c| c.calibration.contains("magnetostatics") && c.severity == Severity::Fail),
        "4.0 mm air gap must fail `>= 2.0 N` pull limit"
    );
}

#[test]
fn v30_diagnostic_codes_and_creepage_harness_sketch_proofs() {
    // 1. Exact v3.0 diagnostic code strings
    assert_eq!(DiagnosticCode::Bend.as_str(), "#BEND!");
    assert_eq!(DiagnosticCode::Creepage.as_str(), "#CREEPAGE!");
    assert_eq!(DiagnosticCode::SketchDof.as_str(), "#SKETCH!");
    assert_eq!(DiagnosticCode::Gouge.as_str(), "#GOUGE!");
    assert_eq!(DiagnosticCode::Clamp.as_str(), "#CLAMP!");
    assert_eq!(DiagnosticCode::Chatter.as_str(), "#CHATTER!");

    let cal = default_calibration();

    // 2. Passing v3.0 mechatronic design: FOC PCB (>= 2.0 mm creepage), routed wire,
    //    fully-constrained 2D sketch, and TPMS lattice
    let pass_src = r##"parts 3
part "V3 Proof Pass"
part core {
    box(36 mm, 28 mm, 14 mm) |> translate(0 mm, -48 mm, 0 mm)
}
use "std/nema17" as motor, at: (48 mm, 0 mm, 0 mm)
board "foc-controller.kicad_pcb" as ctrl, at: (-24 mm, 0 mm, 4 mm), heat: 6.2 W
route wire "can_bus" from ctrl.jst to motor.rear, gauge: 22 AWG, min_bend: 6 mm, color: "#3b82f6"
lattice gyroid in core, cell: 8 mm, density: 0.20..0.50, stress_graded: true, skin: 1.2 mm
sketch "bracket_2d" {
    point p0 = (0 mm, 0 mm)
    point p1 = (32 mm, 1 mm)
    point p2 = (30 mm, 22 mm)
    point p3 = (-1 mm, 20 mm)
    line l0 = (p0, p1)
    line l1 = (p1, p2)
    line l2 = (p2, p3)
    line l3 = (p3, p0)
    fixed(p0, 0 mm, 0 mm)
    horizontal(p0, p1)
    vertical(p1, p2)
    horizontal(p2, p3)
    vertical(p3, p0)
    distance(p0, p1, 30 mm)
    distance(p1, p2, 20 mm)
}
must keep creepage above 2.0 mm
must keep bend_radius above 6.0 mm
"##;
    let doc = parse_parts(pass_src, None).expect("parse v3 pass doc");
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build v3 pass mesh");
    let rep = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);

    let creep_chk = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Creepage)
        .expect("expected #CREEPAGE! check");
    assert_eq!(
        creep_chk.severity,
        Severity::Pass,
        "creepage: {creep_chk:?}"
    );

    let bend_chk = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Bend)
        .expect("expected #BEND! check");
    assert_eq!(bend_chk.severity, Severity::Pass, "bend: {bend_chk:?}");

    let sketch_chk = rep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::SketchDof)
        .expect("expected #SKETCH! check");
    assert_eq!(
        sketch_chk.severity,
        Severity::Pass,
        "sketch: {sketch_chk:?}"
    );

    // 3. Failing v3.0 checks: tight creepage (3.0 mm > 2.4 mm C1 spacing -> #CREEPAGE!),
    //    under-constrained sketch (-> #SKETCH!), and impossible bend radius (-> #BEND!)
    let fail_src = r##"parts 3
part "V3 Proof Fail"
board "foc-controller.kicad_pcb" as ctrl, at: (-24 mm, 0 mm, 4 mm), heat: 6.2 W
use "std/nema17" as motor, at: (48 mm, 24 mm, 0 mm)
route wire "stiff" from ctrl.jst to motor.top, gauge: 16 AWG, min_bend: 120 mm, color: "#e03131"
sketch "loose_2d" {
    point a = (0 mm, 0 mm)
    point b = (10 mm, 0 mm)
    line ab = (a, b)
    distance(a, b, 10 mm)
}
must keep creepage above 3.0 mm
must keep bend_radius above 120 mm
"##;
    let fdoc = parse_parts(fail_src, None).expect("parse v3 fail doc");
    let fmesh = build_scene_for_doc(&fdoc, &BTreeMap::new(), 0.0).expect("build v3 fail mesh");
    let frep = evaluate(&fdoc, &fmesh, &BTreeMap::new(), &cal);
    assert!(!frep.passed);

    let f_creep = frep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Creepage)
        .expect("missing creepage check");
    assert_eq!(f_creep.severity, Severity::Fail);
    assert!(f_creep.detail.contains("#CREEPAGE!"), "{}", f_creep.detail);

    let f_bend = frep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::Bend)
        .expect("missing bend check");
    assert_eq!(f_bend.severity, Severity::Fail);
    assert!(f_bend.detail.contains("#BEND!"), "{}", f_bend.detail);

    let f_sketch = frep
        .checks
        .iter()
        .find(|c| c.code == DiagnosticCode::SketchDof)
        .expect("missing sketch check");
    assert_eq!(f_sketch.severity, Severity::Fail);
    assert!(f_sketch.detail.contains("#SKETCH!"), "{}", f_sketch.detail);
}
