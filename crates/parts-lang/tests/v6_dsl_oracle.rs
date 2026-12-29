#![forbid(unsafe_code)]

use parts_lang::{
    V6MustRule, ast::parse_program, build_scene, parse_parts, parse_v4_declarations,
    parse_v6_declarations,
};

const V6: &str = r#"parts 6
em { freq_ghz: 2.45, standard: "cispr32_class_b", seam_gap: 0.25 mm }
mpm { drop_height: 1.8 m, material: "pla_brittle" }
multiphase {
    ip_rating: "ip68", depth_m: 3.0, gasket: "epdm", // seal
    squeeze_pct: 25, heat_w: 150,
}
battery { chemistry: "nmc811", cells: 8, barrier: "aerogel", barrier_mm: 3.0, cycles: 1000 }
iga { feature: "fillet", load_n: 120 }
compressible { mach_inlet: 0.35, area_ratio: 2.0, chamber_bar: 20.0, gas: "methalox" }
durability { years: 10.0, rh_pct: 85.0, temp_c: 40.0, cycles: 1000000, layup: "[0/45/-45/90]s" }
surrogate { samples: 24, max_ood_radius: 1.05 }
part housing {
    box(60 mm, 40 mm, 15 mm)
}
must emi below "cispr32_class_b" at 3 m
must return_loss <= -10 dB at 2.45 GHz
must survive impact 1.8 m
must seal ip68 on housing.top
must contain runaway cell 0 for 15 min
must survive swelling 1000 cycles
must nozzle_thrust >= 120 N
must durability >= 10 years at 85% RH
must fatigue_life >= 1000000 cycles
must laminate_margin >= 1.5
"#;

#[test]
fn typed_blocks_and_rules_survive_core_parsing() {
    let doc = parse_parts(V6, None).unwrap();
    assert!(doc.unit_errors.is_empty(), "{:?}", doc.unit_errors);
    assert!(doc.ref_errors.is_empty(), "{:?}", doc.ref_errors);
    assert_eq!(doc.must_rules.len(), 10);
    for (rule, (index, raw)) in doc.must_rules.iter().zip(V6.lines().enumerate().skip(15)) {
        assert_eq!(rule.raw, raw);
        assert_eq!(rule.line, index + 1);
    }
    let v = parse_v6_declarations(&doc.source);
    assert_eq!(v, parse_v6_declarations(V6));
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    let em = v.em.unwrap();
    assert_eq!(em.line, 2);
    assert_eq!(em.freq_ghz, Some(2.45));
    assert_eq!(em.standard.as_deref(), Some("cispr32_class_b"));
    assert_eq!(em.seam_gap_mm, Some(0.25));
    let mpm = v.mpm.unwrap();
    assert_eq!(mpm.material.as_deref(), Some("pla_brittle"));
    assert_eq!(mpm.drop_height_m, Some(1.8));
    let fluid = v.multiphase.unwrap();
    assert_eq!(fluid.ip_rating.as_deref(), Some("ip68"));
    assert_eq!(fluid.depth_m, Some(3.0));
    assert_eq!(fluid.gasket.as_deref(), Some("epdm"));
    assert_eq!(fluid.squeeze_pct, Some(25.0));
    assert_eq!(fluid.heat_w, Some(150.0));
    let battery = v.battery.unwrap();
    assert_eq!(battery.line, 8);
    assert_eq!(battery.chemistry.as_deref(), Some("nmc811"));
    assert_eq!(battery.cells, Some(8));
    assert_eq!(battery.barrier.as_deref(), Some("aerogel"));
    assert_eq!(battery.barrier_mm, Some(3.0));
    assert_eq!(battery.cycles, Some(1000));
    let iga = v.iga.unwrap();
    assert_eq!(iga.feature.as_deref(), Some("fillet"));
    assert_eq!(iga.load_n, Some(120.0));
    let gas = v.compressible.unwrap();
    assert_eq!(gas.gas.as_deref(), Some("methalox"));
    assert_eq!(gas.mach_inlet, Some(0.35));
    assert_eq!(gas.area_ratio, Some(2.0));
    assert_eq!(gas.chamber_bar, Some(20.0));
    let life = v.durability.unwrap();
    assert_eq!(life.years, Some(10.0));
    assert_eq!(life.rh_pct, Some(85.0));
    assert_eq!(life.temp_c, Some(40.0));
    assert_eq!(life.cycles, Some(1000000));
    assert_eq!(life.layup.as_deref(), Some("[0/45/-45/90]s"));
    let surrogate = v.surrogate.unwrap();
    assert_eq!(surrogate.samples, Some(24));
    assert_eq!(surrogate.max_ood_radius, Some(1.05));
    assert_eq!(
        v.must_rules,
        [
            V6MustRule::EmiBelow {
                standard: "cispr32_class_b".into(),
                distance_m: 3.0
            },
            V6MustRule::ReturnLoss {
                max_db: -10.0,
                freq_ghz: 2.45
            },
            V6MustRule::SurviveImpact { height_m: 1.8 },
            V6MustRule::SealIp {
                rating: "ip68".into(),
                face: "housing.top".into()
            },
            V6MustRule::ContainRunaway {
                cell: 0,
                minutes: 15.0
            },
            V6MustRule::SurviveSwelling { cycles: 1000 },
            V6MustRule::NozzleThrust { min_n: 120.0 },
            V6MustRule::DurabilityYears {
                years: 10.0,
                rh_pct: 85.0
            },
            V6MustRule::FatigueLife {
                min_cycles: 1000000
            },
            V6MustRule::LaminateMargin { min_sf: 1.5 },
        ]
    );
    let mesh = build_scene(&doc).unwrap();
    assert_eq!(mesh.parts.len(), 1);
    assert_eq!(mesh.parts[0].name, "housing");
    assert!(mesh.watertight);
}

#[test]
fn headers_and_legacy_rules_coexist() {
    for version in ["1", "3", "4", "6"] {
        let source = format!(
            "{}\nrf \"ant\" {{ freq_ghz: 2.4 }}\nmust clear rf \"ant\"\nmust survive drop 1.5 m onto concrete\n",
            V6.replacen("parts 6", &format!("parts {version}"), 1)
        );
        assert_eq!(parse_program(&source, false).unwrap().version, version);
        let doc = parse_parts(&source, None).unwrap();
        assert_eq!(doc.must_rules.len(), 12);
        assert!(doc.unit_errors.is_empty());
        assert_eq!(
            parse_v6_declarations(&doc.source),
            parse_v6_declarations(V6)
        );
        let v4 = parse_v4_declarations(&doc.source);
        assert!(v4.errors.is_empty());
        assert_eq!(v4.rf.len(), 1);
        assert_eq!(v4.must_rules.len(), 1);
        assert!(build_scene(&doc).unwrap().watertight);
    }
}

#[test]
fn partial_blocks_named_choices_and_quoted_comments() {
    for chemistry in ["lfp", "nca", "lipo"] {
        let source = format!(
            r#"parts 6
# em {{ freq_ghz: 2 }}
em {{ standard: "a,b // #1" }}; battery {{ chemistry: "{chemistry}" }}
mpm {{ material: "tpu_95a" }} multiphase {{ ip_rating: "ip67" }}
iga {{ feature: "bore" }} compressible {{ gas: "air" }}
must seal IP67 on lid.top#0
"#
        );
        let doc = parse_parts(&source, None).unwrap();
        let v = parse_v6_declarations(&doc.source);
        assert!(v.errors.is_empty());
        let em = v.em.unwrap();
        assert_eq!(em.standard.as_deref(), Some("a,b // #1"));
        assert_eq!(em.freq_ghz, None);
        assert_eq!(v.battery.unwrap().chemistry.as_deref(), Some(chemistry));
        assert_eq!(
            v.must_rules,
            [V6MustRule::SealIp {
                rating: "ip67".into(),
                face: "lid.top#0".into()
            }]
        );
    }
}

#[test]
fn malformed_statements_have_consistent_diagnostics() {
    for bad in [
        "em { freq_ghz: NaN }",
        "em { seam_gap: 0.25 }",
        "em { standard: xyz }",
        "mpm { drop_height: 1800 mm }",
        "mpm { material: \"unknown\" }",
        "multiphase { ip_rating: \"ip99\" }",
        "multiphase { squeeze_pct: -1 }",
        "battery { cells: 8.5 }",
        "battery { cycles: 1, cycles: 2 }",
        "battery { chemistry: \"coal\" }",
        "iga { features: \"bore\" }",
        "iga { load_n 120 }",
        "compressible { gas: \"steam\" }",
        "durability { rh_pct: 101 }",
        "surrogate { samples: 0 }",
        "surrogate {} surrogate {}",
        "em \"named\" {}",
        "mpm {",
        "must emi below \"test\" at 3",
        "must return_loss <= -10 V at 2.45 GHz",
        "must survive impact 1.8",
        "must seal ip67 on",
        "must contain runaway cell -1 for 5 min",
        "must survive swelling -1 cycles",
        "must nozzle_thrust <= 20 N",
        "must durability >= 1 years at 110% RH",
        "must fatigue_life >= 18446744073709551616 cycles",
        "must laminate_margin >= NaN",
    ] {
        let source = format!("parts 6\n{bad}");
        let error = parse_parts(&source, None).expect_err(bad);
        assert!(error.starts_with("line 2:"), "{bad}: {error}");
        assert_eq!(parse_v6_declarations(&source).errors, [error], "{bad}");
    }
    let error = parse_parts("parts 6\nunknown_block {}", None).unwrap_err();
    assert!(error.contains("line 2: unrecognized statement"), "{error}");
}

#[test]
fn extraction_recovers_without_publishing_invalid_fields_or_rules() {
    let v = parse_v6_declarations(
        "em {freq_ghz: 2, typo: 7}\nmust survive impact 2\nem {seam_gap: 0 mm}\nmust survive impact 2 m",
    );
    assert_eq!(v.errors.len(), 2);
    assert!(v.errors[0].contains("unknown em field 'typo'"));
    assert!(v.errors[1].contains("#UNIT!"));
    let em = v.em.unwrap();
    assert_eq!(em.line, 3);
    assert_eq!(em.freq_ghz, None);
    assert_eq!(em.seam_gap_mm, Some(0.0));
    assert_eq!(v.must_rules, [V6MustRule::SurviveImpact { height_m: 2.0 }]);
}
