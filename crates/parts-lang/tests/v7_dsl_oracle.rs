#![forbid(unsafe_code)]

use parts_lang::{ast::parse_program, *};

const V7: &str = r#"parts 7
comply { standard: "iec62368", finger_probe: "child", max_touch_temp_c: 55, flame_rating: "V-0", rohs: true, reach: false }
feel { mechanism: "snap_dome", peak_force_n: 4, min_snap_ratio: 0.25, sound_material: "aluminum", target_t60_ms: 85 }
ergo { percentile: "p5_female", min_wrench_swing_deg: 60, max_wrist_torque_nm: 2.5, tool: "hex_key" }
env { environment: "marine", uv_hours: 500, exposure: "salt_spray", max_galvanic_v: 0.25 }
pack { box_style: "fefco_0201", flute: "B", drop_height_mm: 800, max_shock_g: 50, foam: "eva_45", pallet: "euro" }
metal_fab { process: "welding", alloy: "6061-T6", max_warp_mm: 1, min_powder_hole_mm: 3, riser_modulus_ratio: 1.2 }
linkage { kind: "four_bar", min_transmission_deg: 40, target_stiffness_n_mm: 3.5, min_sf: 1.5 }
repair { min_score: 7, max_teardown_s: 120, require_non_destructive: true, target_part: "cover" }
lca { max_kg_co2e: 5, grid: "eu", recycled_pct: 75, freight: "rail", distance_km: 600 }
metamaterial { kind: "auxetic_reentrant", target_poisson: -0.3, stopband_hz: 1500, anisotropy_ratio: 2 }
param span = 60 mm in 40..80 step 1 "Cover width"
part cover {
    box(span, 40 mm, 3 mm)
}
must comply "iec62368"
must feel snap_ratio >= 0.25
must feel peak_force <= 4.0 N
must wrench_swing >= 60 deg
must galvanic <= 0.25 V
must pack_shock <= 50 g
must weld_warp <= 1.0 mm
must transmission >= 40 deg
must repair_score >= 7.0
must repair_time <= 120 s
must carbon <= 5.0 kg_co2e
"#;

#[test]
fn full_document_preserves_rules_and_builds_parametric_solid() {
    let mut doc = parse_parts(V7, None).unwrap();
    assert!(doc.unit_errors.is_empty(), "{:?}", doc.unit_errors);
    assert!(doc.ref_errors.is_empty(), "{:?}", doc.ref_errors);
    let raw: Vec<_> = V7
        .lines()
        .enumerate()
        .filter(|(_, s)| s.starts_with("must "))
        .collect();
    assert_eq!(doc.must_rules.len(), raw.len());
    for (rule, (index, text)) in doc.must_rules.iter().zip(raw) {
        assert_eq!(rule.raw, text);
        assert_eq!(rule.line, index + 1);
    }
    let v = parse_v7_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    assert_eq!(
        v.must_rules,
        [
            V7MustRule::Comply {
                standard: "iec62368".into()
            },
            V7MustRule::FeelSnapRatio { min_ratio: 0.25 },
            V7MustRule::FeelPeakForce { max_n: 4.0 },
            V7MustRule::WrenchSwing { min_deg: 60.0 },
            V7MustRule::Galvanic { max_v: 0.25 },
            V7MustRule::PackShock { max_g: 50.0 },
            V7MustRule::WeldWarp { max_mm: 1.0 },
            V7MustRule::Transmission { min_deg: 40.0 },
            V7MustRule::RepairScore { min_score: 7.0 },
            V7MustRule::RepairTime { max_s: 120.0 },
            V7MustRule::Carbon { max_kg_co2e: 5.0 },
        ]
    );
    for width in [60.0, 72.0] {
        doc.params[0].value = width;
        let mesh = build_scene(&doc).unwrap();
        assert!(mesh.watertight);
        assert_eq!(mesh.parts.len(), 1);
        assert_eq!(mesh.parts[0].name, "cover");
        assert_eq!(mesh.bounds.size().x, width);
    }
}

#[test]
fn all_fields_are_typed_and_calls_match_blocks() {
    let (blocks, geometry) = V7.split_once("param ").unwrap();
    let calls = blocks.replace(" { ", "(").replace(" }", ")");
    let source = format!("{calls}param {geometry}");
    let doc = parse_parts(&source, None).unwrap();
    let v = parse_v7_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    assert_eq!(v, parse_v7_declarations(V7));
    assert_eq!(
        v.comply.unwrap(),
        ComplyDecl {
            line: 2,
            standard: Some("iec62368".into()),
            finger_probe: Some("child".into()),
            max_touch_temp_c: Some(55.0),
            flame_rating: Some("V-0".into()),
            rohs: Some(true),
            reach: Some(false),
        }
    );
    assert_eq!(
        v.feel.unwrap(),
        FeelDecl {
            line: 3,
            mechanism: Some("snap_dome".into()),
            peak_force_n: Some(4.0),
            min_snap_ratio: Some(0.25),
            sound_material: Some("aluminum".into()),
            target_t60_ms: Some(85.0),
        }
    );
    assert_eq!(
        v.ergo.unwrap(),
        ErgoDecl {
            line: 4,
            percentile: Some("p5_female".into()),
            min_wrench_swing_deg: Some(60.0),
            max_wrist_torque_nm: Some(2.5),
            tool: Some("hex_key".into()),
        }
    );
    assert_eq!(
        v.env.unwrap(),
        EnvDecl {
            line: 5,
            environment: Some("marine".into()),
            uv_hours: Some(500.0),
            exposure: Some("salt_spray".into()),
            max_galvanic_v: Some(0.25),
        }
    );
    assert_eq!(
        v.pack.unwrap(),
        PackDecl {
            line: 6,
            box_style: Some("fefco_0201".into()),
            flute: Some("B".into()),
            drop_height_mm: Some(800.0),
            max_shock_g: Some(50.0),
            foam: Some("eva_45".into()),
            pallet: Some("euro".into()),
        }
    );
    assert_eq!(
        v.metal_fab.unwrap(),
        MetalFabDecl {
            line: 7,
            process: Some("welding".into()),
            alloy: Some("6061-T6".into()),
            max_warp_mm: Some(1.0),
            min_powder_hole_mm: Some(3.0),
            riser_modulus_ratio: Some(1.2),
        }
    );
    assert_eq!(
        v.linkage.unwrap(),
        LinkageDecl {
            line: 8,
            kind: Some("four_bar".into()),
            min_transmission_deg: Some(40.0),
            target_stiffness_n_mm: Some(3.5),
            min_sf: Some(1.5),
        }
    );
    assert_eq!(
        v.repair.unwrap(),
        RepairDecl {
            line: 9,
            min_score: Some(7.0),
            max_teardown_s: Some(120.0),
            require_non_destructive: Some(true),
            target_part: Some("cover".into()),
        }
    );
    assert_eq!(
        v.lca.unwrap(),
        LcaDecl {
            line: 10,
            max_kg_co2e: Some(5.0),
            grid: Some("eu".into()),
            recycled_pct: Some(75.0),
            freight: Some("rail".into()),
            distance_km: Some(600.0),
        }
    );
    assert_eq!(
        v.metamaterial.unwrap(),
        MetamaterialDecl {
            line: 11,
            kind: Some("auxetic_reentrant".into()),
            target_poisson: Some(-0.3),
            stopband_hz: Some(1500.0),
            anisotropy_ratio: Some(2.0),
        }
    );
}

#[test]
fn headers_preserve_earlier_declarations_and_rules() {
    let earlier = r#"rf "ant" { freq_ghz: 2.4 }
must clear rf "ant"
mpm { material: "tpu_95a", drop_height: 1.8 m }
must survive impact 1.8 m
must survive drop 1.5 m onto concrete
"#;
    let baseline = format!("{}{}", "\n".repeat(V7.lines().count()), earlier);
    assert_eq!(parse_v7_declarations(earlier), V7Declarations::default());
    for version in ["1", "3", "4", "6", "7"] {
        let source = V7.replacen("parts 7", &format!("parts {version}"), 1) + earlier;
        assert_eq!(parse_program(&source, false).unwrap().version, version);
        let doc = parse_parts(&source, None).unwrap();
        assert_eq!(doc.must_rules.len(), 14);
        assert!(doc.unit_errors.is_empty());
        assert_eq!(
            parse_v4_declarations(&doc.source),
            parse_v4_declarations(&baseline)
        );
        assert_eq!(
            parse_v6_declarations(&doc.source),
            parse_v6_declarations(&baseline)
        );
        assert_eq!(
            parse_v7_declarations(&doc.source),
            parse_v7_declarations(V7)
        );
        assert!(build_scene(&doc).unwrap().watertight);
    }
}

#[test]
fn multiline_and_partial_declarations_handle_comments_and_escapes() {
    for standard in ["iec62368", "ce", "ul94", "en71"] {
        let source = format!(
            r#"parts 7
# comply(standard: "invalid")
comply {{
    standard: "{standard}", // selected standard
    reach: false,
}}
repair(target_part: "cover, \"A\" // #1"); env {{ uv_hours: 0 }}
must comply "{standard}"
"#
        );
        let doc = parse_parts(&source, None).unwrap();
        let v = parse_v7_declarations(&doc.source);
        assert!(v.errors.is_empty(), "{:?}", v.errors);
        let comply = v.comply.unwrap();
        assert_eq!(comply.line, 3);
        assert_eq!(comply.rohs, None);
        assert_eq!(comply.reach, Some(false));
        assert_eq!(comply.standard.as_deref(), Some(standard));
        assert_eq!(
            v.repair.unwrap().target_part.as_deref(),
            Some(r#"cover, "A" // #1"#)
        );
        assert_eq!(v.env.unwrap().uv_hours, Some(0.0));
        assert_eq!(
            v.must_rules,
            [V7MustRule::Comply {
                standard: standard.into()
            }]
        );
    }
}

#[test]
fn malformed_statements_agree_with_core_parser() {
    for bad in [
        r#"comply { standard: "invalid" }"#,
        r#"comply(rohs: "true")"#,
        r#"comply { flame_rating: "V0" }"#,
        "feel { min_snap_ratio: 1.1 }",
        r#"feel(sound_material: "wood")"#,
        "ergo { min_wrench_swing_deg: 361 }",
        "ergo(tool: hex_key)",
        "env { uv_hours: NaN }",
        r#"env(exposure: "water")"#,
        "pack { drop_height_mm: -1 }",
        "pack(drop_height_mm: 1 m)",
        r#"pack(flute: "C")"#,
        "metal_fab { max_warp_mm: -0.1 }",
        r#"metal_fab(alloy: "")"#,
        "linkage(min_sf: 0)",
        "linkage { min_transmission_deg: 91 }",
        "repair(min_score: 11)",
        "repair { require_non_destructive: 1 }",
        "lca { recycled_pct: 101 }",
        "lca(distance_km: -1)",
        "metamaterial { target_poisson: inf }",
        "metamaterial(stopband_hz: 0)",
        "pack { unknown: 9 }",
        "env(uv_hours: 1, uv_hours: 2)",
        "repair {} repair()",
        "feel(peak_force_n 5)",
        "comply {",
        "lca(",
        r#"must comply "iso9001""#,
        "must feel invalid >= 1",
        "must feel snap_ratio >= -0.2",
        "must feel peak_force <= 4 kg",
        "must wrench_swing >= 60",
        "must galvanic >= 0.25 V",
        "must pack_shock <= 50 kg",
        "must weld_warp <= 1 cm",
        "must transmission >= 40 rad",
        "must repair_score >= 11",
        "must repair_time <= 60 ms",
        "must carbon <= -1 kg_co2e",
        "must carbon <= 1 kg",
        "must carbon<=1kg",
        "must feel peak_force<=4V",
    ] {
        let source = format!("parts 7\n{bad}");
        let error = parse_parts(&source, None).expect_err(bad);
        assert!(error.starts_with("line 2:"), "{bad}: {error}");
        assert_eq!(parse_v7_declarations(&source).errors, [error], "{bad}");
    }
}

#[test]
fn extraction_accumulates_diagnostics_and_only_commits_valid_statements() {
    let v = parse_v7_declarations(
        r#"parts 7
comply(standard: "unknown")
pack { drop_height_mm: -1 }
lca(recycled_pct: 101)
must galvanic <= 1 A
pack { flute: "E", typo: 5 }
pack(drop_height_mm: 250)
must galvanic <= 0.25 V
"#,
    );
    assert_eq!(v.errors.len(), 5);
    for (error, expected) in v.errors.iter().zip([
        "line 2: standard: expected one of",
        "line 3: drop_height_mm: #UNIT!",
        "line 4: recycled_pct: #UNIT!",
        "line 5: #UNIT! expected V",
        "line 6: unknown pack field 'typo'",
    ]) {
        assert!(error.starts_with(expected), "{error}");
    }
    assert!(v.comply.is_none() && v.lca.is_none());
    let pack = v.pack.unwrap();
    assert_eq!(pack.line, 7);
    assert_eq!(pack.drop_height_mm, Some(250.0));
    assert_eq!(pack.flute, None);
    assert_eq!(v.must_rules, [V7MustRule::Galvanic { max_v: 0.25 }]);
}

#[test]
fn compact_comparisons_validate_units_and_leave_other_names_alone() {
    let source = "parts 7\nmust feel peak_force<=4N\nmust galvanic<=0.25V\nmust galvanic_margin>=1";
    let doc = parse_parts(source, None).unwrap();
    assert_eq!(doc.must_rules.len(), 3);
    let v = parse_v7_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    assert_eq!(
        v.must_rules,
        [
            V7MustRule::FeelPeakForce { max_n: 4.0 },
            V7MustRule::Galvanic { max_v: 0.25 },
        ]
    );
}
