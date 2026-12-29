#![forbid(unsafe_code)]

//! Oracle verification tests for ISO 286-1/2 metal tolerance tables, CNC 3-axis / 3+2 / 5-axis
//! tool-accessibility DFM, and `must hold` structural rule parsing.

use parts_geom::{BRepAssembly, Profile2D, boolean_subtract, box_solid, extrude, translate};
use parts_lang::{
    ModelKind, PartDoc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
    sample_geared_latch_source,
};
use parts_proof::{
    CncDfmConfig, CncFindingKind, CncMachineMode, CncMaterial, DiagnosticCode, EndmillLibrary,
    Iso286FitClass, Severity, check_machined_fit, evaluate_cnc_dfm, evaluate_iso286_fit,
    evaluate_iso286_zone, extract_must_hold_rules, parse_iso286_fit, parse_iso286_zone,
    parse_must_hold_rule, standard_tolerance_um,
};
use std::collections::BTreeMap;

fn dummy_doc(name: &str) -> PartDoc {
    PartDoc {
        source_path: None,
        title: name.into(),
        model_kind: ModelKind::Declarative,
        source: String::new(),
        params: Vec::new(),
        bought: Vec::new(),
        must_rules: Vec::new(),
        printer_profile: "CNC Mill".into(),
        material: "Aluminum 6061-T6".into(),
        nozzle_mm: 0.4,
        layer_mm: 0.2,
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

#[test]
fn iso286_1_standard_it_grades_exact_across_all_13_diameter_steps() {
    // Verified directly against ISO 286-1:2010 Table 1 (IT5..IT11 in micrometers)
    let expected: [(f64, [f64; 7]); 13] = [
        (2.0, [4.0, 6.0, 10.0, 14.0, 25.0, 40.0, 60.0]), // (1, 3]
        (5.0, [5.0, 8.0, 12.0, 18.0, 30.0, 48.0, 75.0]), // (3, 6]
        (8.0, [6.0, 9.0, 15.0, 22.0, 36.0, 58.0, 90.0]), // (6, 10]
        (14.0, [8.0, 11.0, 18.0, 27.0, 43.0, 70.0, 110.0]), // (10, 18]
        (20.0, [9.0, 13.0, 21.0, 33.0, 52.0, 84.0, 130.0]), // (18, 30]
        (50.0, [11.0, 16.0, 25.0, 39.0, 62.0, 100.0, 160.0]), // (30, 50]
        (60.0, [13.0, 19.0, 30.0, 46.0, 74.0, 120.0, 190.0]), // (50, 80]
        (100.0, [15.0, 22.0, 35.0, 54.0, 87.0, 140.0, 220.0]), // (80, 120]
        (150.0, [18.0, 25.0, 40.0, 63.0, 100.0, 160.0, 250.0]), // (120, 180]
        (200.0, [20.0, 29.0, 46.0, 72.0, 115.0, 185.0, 290.0]), // (180, 250]
        (280.0, [23.0, 32.0, 52.0, 81.0, 130.0, 210.0, 320.0]), // (250, 315]
        (400.0, [25.0, 36.0, 57.0, 89.0, 140.0, 230.0, 360.0]), // (315, 400]
        (500.0, [27.0, 40.0, 63.0, 97.0, 155.0, 250.0, 400.0]), // (400, 500]
    ];

    for (d, grades) in expected {
        for (i, &want) in grades.iter().enumerate() {
            let grade = (i + 5) as u8;
            let got = standard_tolerance_um(d, grade).unwrap();
            assert_eq!(
                got, want,
                "ISO 286-1 Table 1 mismatch at Ø{d} IT{grade}: got {got}, want {want}"
            );
        }
    }

    assert!(
        standard_tolerance_um(1.0, 7).is_err(),
        "D <= 1 mm must be rejected"
    );
    assert!(
        standard_tolerance_um(500.1, 7).is_err(),
        "D > 500 mm must be rejected"
    );
}

#[test]
fn iso286_2_textbook_fits_exact_to_zero_micrometers() {
    // (nominal_mm, fit_spec, hole_es, hole_ei, shaft_es, shaft_ei, min_clr, max_clr, class)
    type FitCase = (
        f64,
        &'static str,
        f64,
        f64,
        f64,
        f64,
        f64,
        f64,
        Iso286FitClass,
    );
    let cases: &[FitCase] = &[
        // Ø4 mm (step 3..6: IT6=8, IT7=12)
        (
            4.0,
            "H7/g6",
            12.0,
            0.0,
            -4.0,
            -12.0,
            4.0,
            24.0,
            Iso286FitClass::Clearance,
        ),
        (
            4.0,
            "H7/f7",
            12.0,
            0.0,
            -10.0,
            -22.0,
            10.0,
            34.0,
            Iso286FitClass::Clearance,
        ),
        (
            4.0,
            "H7/h6",
            12.0,
            0.0,
            0.0,
            -8.0,
            0.0,
            20.0,
            Iso286FitClass::Clearance,
        ),
        (
            4.0,
            "H7/js6",
            12.0,
            0.0,
            4.0,
            -4.0,
            -4.0,
            16.0,
            Iso286FitClass::Transition,
        ),
        (
            4.0,
            "H7/k6",
            12.0,
            0.0,
            9.0,
            1.0,
            -9.0,
            11.0,
            Iso286FitClass::Transition,
        ),
        (
            4.0,
            "H7/m6",
            12.0,
            0.0,
            12.0,
            4.0,
            -12.0,
            8.0,
            Iso286FitClass::Transition,
        ),
        (
            4.0,
            "H7/p6",
            12.0,
            0.0,
            20.0,
            12.0,
            -20.0,
            0.0,
            Iso286FitClass::Interference,
        ),
        (
            4.0,
            "H7/s6",
            12.0,
            0.0,
            27.0,
            19.0,
            -27.0,
            -7.0,
            Iso286FitClass::Interference,
        ),
        // Ø10 mm (step 6..10: IT6=9, IT7=15)
        (
            10.0,
            "H7/h6",
            15.0,
            0.0,
            0.0,
            -9.0,
            0.0,
            24.0,
            Iso286FitClass::Clearance,
        ),
        (
            10.0,
            "H7/g6",
            15.0,
            0.0,
            -5.0,
            -14.0,
            5.0,
            29.0,
            Iso286FitClass::Clearance,
        ),
        (
            10.0,
            "H7/s6",
            15.0,
            0.0,
            32.0,
            23.0,
            -32.0,
            -8.0,
            Iso286FitClass::Interference,
        ),
        // Ø20 mm (step 18..30: IT6=13, IT7=21)
        (
            20.0,
            "H7/g6",
            21.0,
            0.0,
            -7.0,
            -20.0,
            7.0,
            41.0,
            Iso286FitClass::Clearance,
        ),
        (
            20.0,
            "H7/f7",
            21.0,
            0.0,
            -20.0,
            -41.0,
            20.0,
            62.0,
            Iso286FitClass::Clearance,
        ),
        (
            20.0,
            "H7/h6",
            21.0,
            0.0,
            0.0,
            -13.0,
            0.0,
            34.0,
            Iso286FitClass::Clearance,
        ),
        (
            20.0,
            "H7/js6",
            21.0,
            0.0,
            6.5,
            -6.5,
            -6.5,
            27.5,
            Iso286FitClass::Transition,
        ),
        (
            20.0,
            "H7/k6",
            21.0,
            0.0,
            15.0,
            2.0,
            -15.0,
            19.0,
            Iso286FitClass::Transition,
        ),
        (
            20.0,
            "H7/m6",
            21.0,
            0.0,
            21.0,
            8.0,
            -21.0,
            13.0,
            Iso286FitClass::Transition,
        ),
        (
            20.0,
            "H7/n6",
            21.0,
            0.0,
            28.0,
            15.0,
            -28.0,
            6.0,
            Iso286FitClass::Transition,
        ),
        (
            20.0,
            "H7/p6",
            21.0,
            0.0,
            35.0,
            22.0,
            -35.0,
            -1.0,
            Iso286FitClass::Interference,
        ),
        (
            20.0,
            "H7/s6",
            21.0,
            0.0,
            48.0,
            35.0,
            -48.0,
            -14.0,
            Iso286FitClass::Interference,
        ),
        // Ø50 mm (step 30..50: IT6=16, IT7=25)
        (
            50.0,
            "H7/f7",
            25.0,
            0.0,
            -25.0,
            -50.0,
            25.0,
            75.0,
            Iso286FitClass::Clearance,
        ),
        (
            50.0,
            "H7/g6",
            25.0,
            0.0,
            -9.0,
            -25.0,
            9.0,
            50.0,
            Iso286FitClass::Clearance,
        ),
        (
            50.0,
            "H7/p6",
            25.0,
            0.0,
            42.0,
            26.0,
            -42.0,
            -1.0,
            Iso286FitClass::Interference,
        ),
        (
            50.0,
            "H7/s6",
            25.0,
            0.0,
            59.0,
            43.0,
            -59.0,
            -18.0,
            Iso286FitClass::Interference,
        ),
        // Ø100 mm (step 80..120: IT6=22, IT7=35; s sub-step 80..100: ei=+71)
        (
            100.0,
            "H7/g6",
            35.0,
            0.0,
            -12.0,
            -34.0,
            12.0,
            69.0,
            Iso286FitClass::Clearance,
        ),
        (
            100.0,
            "H7/k6",
            35.0,
            0.0,
            25.0,
            3.0,
            -25.0,
            32.0,
            Iso286FitClass::Transition,
        ),
        (
            100.0,
            "H7/m6",
            35.0,
            0.0,
            35.0,
            13.0,
            -35.0,
            22.0,
            Iso286FitClass::Transition,
        ),
        (
            100.0,
            "H7/p6",
            35.0,
            0.0,
            59.0,
            37.0,
            -59.0,
            -2.0,
            Iso286FitClass::Interference,
        ),
        (
            100.0,
            "H7/s6",
            35.0,
            0.0,
            93.0,
            71.0,
            -93.0,
            -36.0,
            Iso286FitClass::Interference,
        ),
        // Ø200 mm (step 180..250: IT6=29, IT7=46; s sub-step 180..200: ei=+122)
        (
            200.0,
            "H7/g6",
            46.0,
            0.0,
            -15.0,
            -44.0,
            15.0,
            90.0,
            Iso286FitClass::Clearance,
        ),
        (
            200.0,
            "H7/js6",
            46.0,
            0.0,
            14.5,
            -14.5,
            -14.5,
            60.5,
            Iso286FitClass::Transition,
        ),
        (
            200.0,
            "H7/p6",
            46.0,
            0.0,
            79.0,
            50.0,
            -79.0,
            -4.0,
            Iso286FitClass::Interference,
        ),
        (
            200.0,
            "H7/s6",
            46.0,
            0.0,
            151.0,
            122.0,
            -151.0,
            -76.0,
            Iso286FitClass::Interference,
        ),
        // Ø400 mm (step 315..400: IT6=36, IT7=57; s sub-step 355..400: ei=+208)
        (
            400.0,
            "H7/g6",
            57.0,
            0.0,
            -18.0,
            -54.0,
            18.0,
            111.0,
            Iso286FitClass::Clearance,
        ),
        (
            400.0,
            "H7/f7",
            57.0,
            0.0,
            -62.0,
            -119.0,
            62.0,
            176.0,
            Iso286FitClass::Clearance,
        ),
        (
            400.0,
            "H7/h6",
            57.0,
            0.0,
            0.0,
            -36.0,
            0.0,
            93.0,
            Iso286FitClass::Clearance,
        ),
        (
            400.0,
            "H7/k6",
            57.0,
            0.0,
            40.0,
            4.0,
            -40.0,
            53.0,
            Iso286FitClass::Transition,
        ),
        (
            400.0,
            "H7/m6",
            57.0,
            0.0,
            57.0,
            21.0,
            -57.0,
            36.0,
            Iso286FitClass::Transition,
        ),
        (
            400.0,
            "H7/p6",
            57.0,
            0.0,
            98.0,
            62.0,
            -98.0,
            -5.0,
            Iso286FitClass::Interference,
        ),
        (
            400.0,
            "H7/s6",
            57.0,
            0.0,
            244.0,
            208.0,
            -244.0,
            -151.0,
            Iso286FitClass::Interference,
        ),
    ];

    for &(d, spec_str, hes, hei, ses, sei, min_c, max_c, cls) in cases {
        let spec = parse_iso286_fit(spec_str).unwrap();
        let res = evaluate_iso286_fit(d, &spec).unwrap();
        assert_eq!(res.hole.upper_dev_um, hes, "Ø{d} {spec_str} hole ES");
        assert_eq!(res.hole.lower_dev_um, hei, "Ø{d} {spec_str} hole EI");
        assert_eq!(res.shaft.upper_dev_um, ses, "Ø{d} {spec_str} shaft es");
        assert_eq!(res.shaft.lower_dev_um, sei, "Ø{d} {spec_str} shaft ei");
        assert_eq!(res.min_clearance_um, min_c, "Ø{d} {spec_str} min_clearance");
        assert_eq!(res.max_clearance_um, max_c, "Ø{d} {spec_str} max_clearance");
        assert_eq!(res.fit_class, cls, "Ø{d} {spec_str} fit_class");
    }

    // Verify hole K7/M7/N7/P7 delta-shifted values at Ø20 and Ø50 (ISO 286-2 Table)
    let k7_20 = evaluate_iso286_zone(20.0, &parse_iso286_zone("K7").unwrap()).unwrap();
    assert_eq!((k7_20.upper_dev_um, k7_20.lower_dev_um), (6.0, -15.0));
    let m7_20 = evaluate_iso286_zone(20.0, &parse_iso286_zone("M7").unwrap()).unwrap();
    assert_eq!((m7_20.upper_dev_um, m7_20.lower_dev_um), (0.0, -21.0));
    let n7_20 = evaluate_iso286_zone(20.0, &parse_iso286_zone("N7").unwrap()).unwrap();
    assert_eq!((n7_20.upper_dev_um, n7_20.lower_dev_um), (-7.0, -28.0));
    let p7_50 = evaluate_iso286_zone(50.0, &parse_iso286_zone("P7").unwrap()).unwrap();
    assert_eq!((p7_50.upper_dev_um, p7_50.lower_dev_um), (-17.0, -42.0));

    // Verify shaft-basis e8 & check_machined_fit
    let e8_20 = evaluate_iso286_zone(20.0, &parse_iso286_zone("e8").unwrap()).unwrap();
    assert_eq!((e8_20.upper_dev_um, e8_20.lower_dev_um), (-40.0, -73.0));

    let chk_ok = check_machined_fit(20.0, "H7/g6", 20.015, 19.990);
    assert_eq!(chk_ok.code, DiagnosticCode::Fit);
    assert_eq!(chk_ok.severity, Severity::Pass);

    let chk_bad = check_machined_fit(20.0, "H7/g6", 20.015, 20.002);
    assert_eq!(chk_bad.code, DiagnosticCode::Fit);
    assert_eq!(chk_bad.severity, Severity::Fail);
}

#[test]
fn cnc_bottom_overhang_pocket_fails_3axis_top_and_passes_3axis_flip() {
    let block = box_solid(50.0, 40.0, 16.0, "plate").unwrap();
    let pocket_prof = Profile2D::rounded_rect(24.0, 20.0, 3.0);
    let cutter = translate(&extrude(&pocket_prof, 9.0, "cut").unwrap(), 0.0, 0.0, -1.0);
    let solid = boolean_subtract(&block, &cutter, "bottom_pocket_plate").unwrap();
    let mesh = BRepAssembly::to_scene_mesh("Bottom Pocket Plate", &[solid], 0.08);
    let doc = dummy_doc("Bottom Pocket Plate");

    // 1. Fails ThreeAxisTop (+Z only) with Undercut advising 2-setup flip
    let top_cfg = CncDfmConfig {
        mode: CncMachineMode::ThreeAxisTop,
        material: CncMaterial::Aluminum6061,
        min_tool_diameter_mm: 3.0,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: vec![("bore.main".into(), 20.0, "H7/g6".into())],
    };
    let top_rep = evaluate_cnc_dfm(&doc, &mesh, &top_cfg);
    println!(
        "Bottom pocket 3-axis top: passed={}, acc={:.1}%, undercuts={:?}, findings={:?}",
        top_rep.passed, top_rep.accessible_face_pct, top_rep.undercut_faces, top_rep.findings
    );
    assert!(!top_rep.passed, "bottom pocket must fail ThreeAxisTop");
    assert!(!top_rep.undercut_faces.is_empty());
    assert!(
        top_rep
            .findings
            .iter()
            .any(|f| f.kind == CncFindingKind::Undercut && f.detail.contains("ThreeAxisFlip")),
        "expected Undercut finding recommending ThreeAxisFlip: {:?}",
        top_rep.findings
    );
    assert_eq!(top_rep.iso286_results.len(), 1);
    assert_eq!(top_rep.iso286_results[0].min_clearance_um, 7.0);

    // 2. Passes ThreeAxisFlip (+Z and -Z) cleanly with 2 setups
    let flip_cfg = CncDfmConfig {
        mode: CncMachineMode::ThreeAxisFlip,
        ..top_cfg
    };
    let flip_rep = evaluate_cnc_dfm(&doc, &mesh, &flip_cfg);
    println!(
        "Bottom pocket 3-axis flip: passed={}, acc={:.1}%, setups={:?}, undercuts={:?}",
        flip_rep.passed,
        flip_rep.accessible_face_pct,
        flip_rep.recommended_setups,
        flip_rep.undercut_faces
    );
    assert!(
        flip_rep.passed,
        "bottom pocket with R=3 mm corners must pass ThreeAxisFlip: {:?}",
        flip_rep.findings
    );
    assert!(flip_rep.undercut_faces.is_empty());
    assert!(flip_rep.accessible_face_pct >= 99.0);
    assert!(flip_rep.recommended_setups.contains(&"+Z".to_string()));
    assert!(flip_rep.recommended_setups.contains(&"-Z".to_string()));
}

#[test]
fn cnc_tslot_undercut_fails_indexed_3plus2_and_flags_tslot_or_5axis() {
    // Closed-end interior T-slot cavity: narrow upper slot (y in [-4,4], z in [13,23])
    // widening underneath into a wider chamber (y in [-9,9], z in [5,13]) inside a 50x40x22 block.
    let block = box_solid(50.0, 40.0, 22.0, "tslot_block").unwrap();
    let neck = translate(&box_solid(24.0, 8.0, 10.0, "neck").unwrap(), 0.0, 0.0, 13.0);
    let chamber = translate(
        &box_solid(24.0, 18.0, 8.0, "chamber").unwrap(),
        0.0,
        0.0,
        5.0,
    );
    let step1 = boolean_subtract(&block, &neck, "step1").unwrap();
    let solid = boolean_subtract(&step1, &chamber, "tslot_part").unwrap();
    let mesh = BRepAssembly::to_scene_mesh("T-Slot Block", &[solid], 0.08);
    let doc = dummy_doc("T-Slot Block");

    let cfg = CncDfmConfig {
        mode: CncMachineMode::Indexed3Plus2,
        material: CncMaterial::Aluminum6061,
        min_tool_diameter_mm: 3.0,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: Vec::new(),
    };
    let rep = evaluate_cnc_dfm(&doc, &mesh, &cfg);
    println!(
        "T-slot 3+2 indexed: passed={}, acc={:.1}%, undercuts={:?}, findings={:?}",
        rep.passed, rep.accessible_face_pct, rep.undercut_faces, rep.findings
    );
    assert!(
        !rep.passed,
        "closed interior T-slot must fail Indexed3Plus2"
    );
    assert!(
        !rep.undercut_faces.is_empty(),
        "expected interior T-slot roof faces in undercut_faces"
    );
    assert!(
        rep.findings.iter().any(|f| {
            f.kind == CncFindingKind::Undercut
                && f.severity == Severity::Fail
                && (f.detail.contains("T-slot") || f.detail.contains("5-axis"))
        }),
        "expected Undercut finding flagging T-slot / 5-axis: {:?}",
        rep.findings
    );
}

#[test]
fn cnc_deep_narrow_pocket_ld_7_fails_deep_pocket_aspect() {
    // 50 x 40 x 36 mm block with a rounded top slot 4.02 mm wide (R = 2.0 mm -> Ø4 mm endmill)
    // and 28.0 mm deep (z = 8..36 mm) => L/D = 28 / 4 = 7.0 > 6.0 -> FAIL DeepPocketAspect!
    let block = box_solid(50.0, 40.0, 36.0, "deep_block").unwrap();
    let slot_prof = Profile2D::rounded_rect(24.0, 4.02, 2.0);
    let cutter = translate(&extrude(&slot_prof, 29.0, "slot").unwrap(), 0.0, 0.0, 8.0);
    let solid = boolean_subtract(&block, &cutter, "deep_pocket_part").unwrap();
    let mesh = BRepAssembly::to_scene_mesh("Deep Narrow Pocket", &[solid], 0.08);
    let doc = dummy_doc("Deep Narrow Pocket");

    let cfg = CncDfmConfig {
        mode: CncMachineMode::ThreeAxisTop,
        material: CncMaterial::Aluminum6061,
        min_tool_diameter_mm: 3.0,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: Vec::new(),
    };
    let rep = evaluate_cnc_dfm(&doc, &mesh, &cfg);
    println!(
        "Deep narrow pocket: passed={}, max_ld={:.2}, min_r={:?}, findings={:?}",
        rep.passed, rep.max_pocket_ld_ratio, rep.min_internal_radius_mm, rep.findings
    );
    assert!(!rep.passed, "L/D = 7 pocket must fail CNC DFM");
    assert!(
        rep.max_pocket_ld_ratio >= 6.5,
        "expected L/D ≈ 7.0, got {:.2}",
        rep.max_pocket_ld_ratio
    );
    assert!(
        rep.findings
            .iter()
            .any(|f| f.kind == CncFindingKind::DeepPocketAspect && f.severity == Severity::Fail),
        "expected DeepPocketAspect failure: {:?}",
        rep.findings
    );
}

#[test]
fn cnc_sharp_internal_corner_flags_sharp_internal_corner() {
    // Sharp 90° rectangular top pocket (R = 0.0 mm vertical internal corners)
    let block = box_solid(50.0, 40.0, 16.0, "sharp_block").unwrap();
    let pocket = translate(
        &box_solid(22.0, 18.0, 10.0, "rect_pocket").unwrap(),
        0.0,
        0.0,
        7.0,
    );
    let solid = boolean_subtract(&block, &pocket, "sharp_pocket_part").unwrap();
    let mesh = BRepAssembly::to_scene_mesh("Sharp Pocket", &[solid], 0.08);
    let doc = dummy_doc("Sharp Pocket");

    let cfg = CncDfmConfig::default();
    let rep = evaluate_cnc_dfm(&doc, &mesh, &cfg);
    println!(
        "Sharp pocket: passed={}, min_r={:?}, findings={:?}",
        rep.passed, rep.min_internal_radius_mm, rep.findings
    );
    assert!(
        !rep.passed,
        "sharp R=0 internal pocket corner must fail CNC DFM"
    );
    assert_eq!(rep.min_internal_radius_mm, Some(0.0));
    assert!(
        rep.findings
            .iter()
            .any(|f| f.kind == CncFindingKind::SharpInternalCorner && f.severity == Severity::Fail),
        "expected SharpInternalCorner failure: {:?}",
        rep.findings
    );
}

#[test]
fn cnc_thin_metal_wall_04mm_fails_and_12mm_passes_al6061() {
    let doc = dummy_doc("Thin Plate");
    let cfg = CncDfmConfig {
        mode: CncMachineMode::ThreeAxisTop,
        material: CncMaterial::Aluminum6061, // min wall = 0.8 mm
        min_tool_diameter_mm: 3.0,
        max_pocket_ld_ratio: 6.0,
        iso286_fits: Vec::new(),
    };

    // 0.4 mm thick Al 6061 plate -> FAIL ThinMetalWall
    let thin_solid = box_solid(40.0, 30.0, 0.4, "thin_plate").unwrap();
    let thin_mesh = BRepAssembly::to_scene_mesh("Thin 0.4 mm Plate", &[thin_solid], 0.08);
    let thin_rep = evaluate_cnc_dfm(&doc, &thin_mesh, &cfg);
    println!(
        "Al6061 0.4 mm plate: passed={}, min_wall={:.2} mm, findings={:?}",
        thin_rep.passed, thin_rep.min_wall_mm, thin_rep.findings
    );
    assert!(
        !thin_rep.passed,
        "0.4 mm Al6061 plate must fail ThinMetalWall"
    );
    assert!(thin_rep.min_wall_mm < 0.5);
    assert!(
        thin_rep
            .findings
            .iter()
            .any(|f| f.kind == CncFindingKind::ThinMetalWall && f.severity == Severity::Fail),
        "expected ThinMetalWall Fail: {:?}",
        thin_rep.findings
    );

    // 1.2 mm thick Al 6061 plate -> PASS
    let ok_solid = box_solid(40.0, 30.0, 1.2, "ok_plate").unwrap();
    let ok_mesh = BRepAssembly::to_scene_mesh("OK 1.2 mm Plate", &[ok_solid], 0.08);
    let ok_rep = evaluate_cnc_dfm(&doc, &ok_mesh, &cfg);
    println!(
        "Al6061 1.2 mm plate: passed={}, min_wall={:.2} mm",
        ok_rep.passed, ok_rep.min_wall_mm
    );
    assert!(
        ok_rep.passed,
        "1.2 mm Al6061 plate must pass: {:?}",
        ok_rep.findings
    );
    assert!(ok_rep.min_wall_mm >= 1.15);

    // Check EndmillLibrary standard coverage
    let lib = EndmillLibrary::standard();
    assert_eq!(lib.tools.len(), 14);
    assert_eq!(lib.largest_flat_fitting(4.0).unwrap().diameter_mm, 4.0);
    assert_eq!(lib.largest_flat_fitting(4.0).unwrap().normal_flute_mm, 16.0);
    assert_eq!(
        lib.largest_flat_fitting(4.0).unwrap().long_reach_flute_mm,
        24.0
    );
}

#[test]
fn parse_must_hold_rules_across_all_flagship_samples() {
    let r1 = parse_must_hold_rule("must hold 20 N on cam.hook, safety_factor: 1.8").unwrap();
    assert_eq!(r1.force_n, 20.0);
    assert_eq!(r1.target_face.as_deref(), Some("cam.hook"));
    assert!((r1.min_safety_factor - 1.8).abs() < 1e-5);

    let r2 =
        parse_must_hold_rule("must hold 35 N radial on housing.seat, safety_factor: 2.0").unwrap();
    assert_eq!(r2.force_n, 35.0);
    assert_eq!(r2.target_face.as_deref(), Some("housing.seat"));
    assert!((r2.min_safety_factor - 2.0).abs() < 1e-5);

    let r3 = parse_must_hold_rule("must hold 18 N snap on latch.lip, safety_factor: 1.8").unwrap();
    assert_eq!(r3.force_n, 18.0);
    assert_eq!(r3.target_face.as_deref(), Some("latch.lip"));
    assert!((r3.min_safety_factor - 1.8).abs() < 1e-5);

    let r_kn =
        parse_must_hold_rule("must hold 1.5 kN on bracket.flange, safety_factor: 2.5").unwrap();
    assert!((r_kn.force_n - 1500.0).abs() < 1e-3);
    assert_eq!(r_kn.target_face.as_deref(), Some("bracket.flange"));
    assert!((r_kn.min_safety_factor - 2.5).abs() < 1e-5);

    // Extract directly from all 3 loaded flagship docs
    let gdoc = parse_parts(sample_geared_latch_source(), None).unwrap();
    let grules = extract_must_hold_rules(&gdoc);
    assert_eq!(grules.len(), 1);
    assert_eq!(grules[0].force_n, 20.0);
    assert_eq!(grules[0].target_face.as_deref(), Some("cam.hook"));

    let bdoc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let brules = extract_must_hold_rules(&bdoc);
    assert_eq!(brules.len(), 1);
    assert_eq!(brules[0].force_n, 35.0);
    assert_eq!(brules[0].target_face.as_deref(), Some("housing.seat"));

    let cdoc = parse_parts(sample_cable_clip_source(), None).unwrap();
    let crules = extract_must_hold_rules(&cdoc);
    assert_eq!(crules.len(), 1);
    assert_eq!(crules[0].force_n, 18.0);
    assert_eq!(crules[0].target_face.as_deref(), Some("latch.lip"));
}
