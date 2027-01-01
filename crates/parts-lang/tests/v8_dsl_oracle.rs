#![forbid(unsafe_code)]

use parts_lang::{ast::parse_program, *};

const V8: &str = r#"parts 8
stability { bc: "fixed_pinned", axial_load_n: 500, shell_knockdown: true, rpm: 3600, balance_grade: "G2.5", min_separation_pct: 15 }
dem { soil: "lunar_regolith", gravity_m_s2: 1.62, wheel_load_n: 30, slip_ratio: 0.2, hopper_orifice_mm: 25, particle_dia_mm: 0.5 }
tribology { lubricant: "iso_vg68", load_n: 200, rpm: 1200, roughness_um: 0.25, target_hours: 10000, gear_module_mm: 1.5, teeth: 24 }
vibro { profile: "nasa_gevs", q_factor: 10, duration_s: 120, srs_peak_g: 800, srs_pulse_ms: 2, material: "6061-T6" }
radiation { orbit: "leo_400", beta_deg: -30, coating: "gold_mli", mli_layers: 12, internal_w: 5, min_temp_c: -20, max_temp_c: 60 }
magneto { core: "m19", ampere_turns: 450, air_gap_mm: 0.8, rpm: 1800, freq_hz: 60, coil_field_t: 1.2 }
wave_optics { wavelength_nm: 532, aperture_mm: 20, focal_mm: 50, coating: "ar_mgf2", laser_w: 0.1, substrate: "bk7" }
plasma { mode: "ion_thruster", propellant: "xe", accel_v: 1200, grid: "molybdenum", mission_hours: 15000, altitude_km: 400, mirror_ratio: 2 }
param span = 60 mm in 40..80 step 1 "Mount width"
part mount {
    box(span, 30 mm, 4 mm)
}
must buckle_sf >= 2.0
must whirl_margin >= 15 %
must sinkage_ratio <= 0.15
must ehl_lambda >= 1.5
must bearing_life >= 10000 h
must vibe_damage <= 0.5
must rad_temp in -20 C .. 60 C
must rad_max <= 60 C
must rad_min >= -20 C
must b_field <= 1.6 T
must strehl >= 0.80
must sputter_life >= 15000 h
"#;

#[test]
fn full_document_preserves_raw_rules_and_builds_parametric_geometry() {
    let mut doc = parse_parts(V8, None).unwrap();
    assert!(doc.unit_errors.is_empty(), "{:?}", doc.unit_errors);
    assert!(doc.ref_errors.is_empty(), "{:?}", doc.ref_errors);
    let raw = V8
        .lines()
        .enumerate()
        .filter(|(_, s)| s.starts_with("must "));
    assert_eq!(doc.must_rules.len(), 12);
    for (rule, (index, text)) in doc.must_rules.iter().zip(raw) {
        assert_eq!(rule.raw, text);
        assert_eq!(rule.line, index + 1);
    }
    let v = parse_v8_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    assert_eq!(
        v.must_rules,
        [
            V8MustRule::BuckleSf { min_sf: 2.0 },
            V8MustRule::WhirlMargin { min_pct: 15.0 },
            V8MustRule::SinkageRatio { max_ratio: 0.15 },
            V8MustRule::EhlLambda { min_lambda: 1.5 },
            V8MustRule::BearingLife { min_hours: 10000.0 },
            V8MustRule::VibeDamage { max_damage: 0.5 },
            V8MustRule::RadTemp {
                min_c: -20.0,
                max_c: 60.0
            },
            V8MustRule::RadMax { max_c: 60.0 },
            V8MustRule::RadMin { min_c: -20.0 },
            V8MustRule::BField { max_t: 1.6 },
            V8MustRule::Strehl { min_ratio: 0.80 },
            V8MustRule::SputterLife { min_hours: 15000.0 },
        ]
    );
    for width in [60.0, 72.0] {
        doc.params[0].value = width;
        let mesh = build_scene(&doc).unwrap();
        assert!(mesh.watertight);
        assert_eq!(mesh.parts.len(), 1);
        assert_eq!(mesh.parts[0].name, "mount");
        assert_eq!(mesh.bounds.size().x, width);
    }
}

#[test]
fn calls_match_blocks_for_every_typed_field() {
    let (blocks, rest) = V8.split_once("param ").unwrap();
    let calls = blocks.replace(" { ", "(").replace(" }", ")");
    let doc = parse_parts(&format!("{calls}param {rest}"), None).unwrap();
    let v = parse_v8_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    assert_eq!(v, parse_v8_declarations(V8));
    assert_eq!(
        v.stability.unwrap(),
        StabilityDecl {
            line: 2,
            bc: Some("fixed_pinned".into()),
            axial_load_n: Some(500.0),
            shell_knockdown: Some(true),
            rpm: Some(3600.0),
            balance_grade: Some("G2.5".into()),
            min_separation_pct: Some(15.0),
        }
    );
    assert_eq!(
        v.dem.unwrap(),
        DemDecl {
            line: 3,
            soil: Some("lunar_regolith".into()),
            gravity_m_s2: Some(1.62),
            wheel_load_n: Some(30.0),
            slip_ratio: Some(0.2),
            hopper_orifice_mm: Some(25.0),
            particle_dia_mm: Some(0.5),
        }
    );
    assert_eq!(
        v.tribology.unwrap(),
        TribologyDecl {
            line: 4,
            lubricant: Some("iso_vg68".into()),
            load_n: Some(200.0),
            rpm: Some(1200.0),
            roughness_um: Some(0.25),
            target_hours: Some(10000.0),
            gear_module_mm: Some(1.5),
            teeth: Some(24),
        }
    );
    assert_eq!(
        v.vibro.unwrap(),
        VibroDecl {
            line: 5,
            profile: Some("nasa_gevs".into()),
            q_factor: Some(10.0),
            duration_s: Some(120.0),
            srs_peak_g: Some(800.0),
            srs_pulse_ms: Some(2.0),
            material: Some("6061-T6".into()),
        }
    );
    assert_eq!(
        v.radiation.unwrap(),
        RadiationDecl {
            line: 6,
            orbit: Some("leo_400".into()),
            beta_deg: Some(-30.0),
            coating: Some("gold_mli".into()),
            mli_layers: Some(12),
            internal_w: Some(5.0),
            min_temp_c: Some(-20.0),
            max_temp_c: Some(60.0),
        }
    );
    assert_eq!(
        v.magneto.unwrap(),
        MagnetoDecl {
            line: 7,
            core: Some("m19".into()),
            ampere_turns: Some(450.0),
            air_gap_mm: Some(0.8),
            rpm: Some(1800.0),
            freq_hz: Some(60.0),
            coil_field_t: Some(1.2),
        }
    );
    assert_eq!(
        v.wave_optics.unwrap(),
        WaveOpticsDecl {
            line: 8,
            wavelength_nm: Some(532.0),
            aperture_mm: Some(20.0),
            focal_mm: Some(50.0),
            coating: Some("ar_mgf2".into()),
            laser_w: Some(0.1),
            substrate: Some("bk7".into()),
        }
    );
    assert_eq!(
        v.plasma.unwrap(),
        PlasmaDecl {
            line: 9,
            mode: Some("ion_thruster".into()),
            propellant: Some("xe".into()),
            accel_v: Some(1200.0),
            grid: Some("molybdenum".into()),
            mission_hours: Some(15000.0),
            altitude_km: Some(400.0),
            mirror_ratio: Some(2.0),
        }
    );
}

#[test]
fn every_header_preserves_v4_v6_and_v7_declarations_and_rules() {
    let earlier = r#"rf "ant" { freq_ghz: 2.4 }
must clear rf "ant"
mpm { material: "tpu_95a", drop_height: 1.8 m }
must survive impact 1.8 m
comply { standard: "ce", rohs: true }
must comply "ce"
"#;
    let baseline = "\n".repeat(V8.lines().count()) + earlier;
    assert_eq!(parse_v8_declarations(earlier), V8Declarations::default());
    for version in ["1", "3", "4", "6", "7", "8"] {
        let source = V8.replacen("parts 8", &format!("parts {version}"), 1) + earlier;
        assert_eq!(parse_program(&source, false).unwrap().version, version);
        let doc = parse_parts(&source, None).unwrap();
        assert_eq!(doc.must_rules.len(), 15);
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
            parse_v7_declarations(&baseline)
        );
        assert_eq!(
            parse_v8_declarations(&doc.source),
            parse_v8_declarations(V8)
        );
        assert!(build_scene(&doc).unwrap().watertight);
    }
}

#[test]
fn partial_blocks_handle_comments_escapes_and_compact_rules() {
    let source = r#"parts 8
# dem(slip_ratio: 2)
vibro {
    material: "Al, \"A\" // #1", // text
}
radiation(mli_layers: 0, internal_w: 0); stability(shell_knockdown: false)
must rad_temp in -20C..60C
must whirl_margin>=15%
must b_field<=1.6T
must b_field_margin>=2
"#;
    let doc = parse_parts(source, None).unwrap();
    assert_eq!(doc.must_rules.len(), 4);
    let v = parse_v8_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    assert!(v.dem.is_none());
    let vibro = v.vibro.unwrap();
    assert_eq!(vibro.line, 3);
    assert_eq!(vibro.material.as_deref(), Some(r#"Al, "A" // #1"#));
    assert_eq!(vibro.profile, None);
    assert_eq!(v.radiation.unwrap().mli_layers, Some(0));
    assert_eq!(v.stability.unwrap().shell_knockdown, Some(false));
    assert_eq!(
        v.must_rules,
        [
            V8MustRule::RadTemp {
                min_c: -20.0,
                max_c: 60.0
            },
            V8MustRule::WhirlMargin { min_pct: 15.0 },
            V8MustRule::BField { max_t: 1.6 },
        ]
    );
}

#[test]
fn invalid_statements_agree_with_core_parser() {
    for bad in [
        r#"stability(bc: "free")"#,
        r#"stability(balance_grade: "G5")"#,
        "stability(shell_knockdown: 1)",
        "stability(min_separation_pct: 101)",
        "stability(axial_load_n: 20 N)",
        r#"dem(soil: "ice")"#,
        "dem(slip_ratio: -0.1)",
        "dem(particle_dia_mm: 0)",
        r#"tribology(lubricant: "oil")"#,
        "tribology(teeth: 2.5)",
        "tribology(teeth: 0)",
        "tribology(rpm: NaN)",
        r#"vibro(profile: "truck")"#,
        r#"vibro(material: "")"#,
        "vibro(q_factor: 0)",
        r#"radiation(orbit: "leo")"#,
        r#"radiation(coating: "bare")"#,
        "radiation(beta_deg: -91)",
        "radiation(mli_layers: -1)",
        "radiation(min_temp_c: 60, max_temp_c: 5)",
        r#"magneto(core: "iron")"#,
        "magneto(air_gap_mm: -1)",
        "magneto(freq_hz: inf)",
        r#"wave_optics(coating: "gold_mli")"#,
        r#"wave_optics(substrate: "silicon")"#,
        "wave_optics(wavelength_nm: 0)",
        r#"plasma(mode: "fusion")"#,
        r#"plasma(propellant: "he")"#,
        r#"plasma(grid: "steel")"#,
        "plasma(mirror_ratio: 0.9)",
        "plasma(altitude_km: 0, altitude_km: 10)",
        "vibro { typo: 2 }",
        "dem {",
        "stability(",
        "must buckle_sf >= 0",
        "must whirl_margin >= 15",
        "must sinkage_ratio <= 1.1",
        "must ehl_lambda <= 1.5",
        "must bearing_life >= 10000 s",
        "must vibe_damage <= -0.1",
        "must rad_temp in 60 C .. -20 C",
        "must rad_temp in -20 .. 60 C",
        "must rad_temp in -20 C .. 60 F",
        "must rad_temp in -20 C",
        "must rad_max <= 60 K",
        "must rad_min >= -274 C",
        "must b_field<=1.6mT",
        "must strehl >= 1.01",
        "must sputter_life >= -1 h",
    ] {
        let source = format!("parts 8\n{bad}");
        let error = parse_parts(&source, None).expect_err(bad);
        assert!(error.starts_with("line 2:"), "{bad}: {error}");
        assert_eq!(parse_v8_declarations(&source).errors, [error], "{bad}");
    }
}

#[test]
fn extraction_accumulates_errors_and_keeps_only_valid_statements() {
    let v = parse_v8_declarations(
        r#"parts 8
stability(bc: "unknown")
dem { slip_ratio: 1.5 }
must bearing_life >= 25 min
must rad_temp in 30 C .. 0 C
dem(soil: "wet_loam", typo: 5)
dem(slip_ratio: 0.5)
dem(slip_ratio: 0.8)
must bearing_life >= 25 h
"#,
    );
    let expected = [
        "line 2: bc: expected one of",
        "line 3: slip_ratio: #UNIT!",
        "line 4: #UNIT! expected h",
        "line 5: #UNIT! minimum temperature",
        "line 6: unknown dem field 'typo'",
        "line 8: duplicate dem declaration",
    ];
    assert_eq!(v.errors.len(), expected.len(), "{:?}", v.errors);
    for (error, prefix) in v.errors.iter().zip(expected) {
        assert!(error.starts_with(prefix), "{error}");
    }
    assert!(v.stability.is_none());
    let dem = v.dem.unwrap();
    assert_eq!(dem.line, 7);
    assert_eq!(dem.slip_ratio, Some(0.5));
    assert_eq!(dem.soil, None);
    assert_eq!(v.must_rules, [V8MustRule::BearingLife { min_hours: 25.0 }]);
}

#[test]
fn all_supported_enum_spellings_are_accepted() {
    for (block, field, choices) in [
        (
            "stability",
            "bc",
            "pinned_pinned fixed_free fixed_pinned fixed_fixed",
        ),
        ("stability", "balance_grade", "G1.0 G2.5 G6.3"),
        ("dem", "soil", "lunar_regolith dry_sand loose_clay wet_loam"),
        (
            "tribology",
            "lubricant",
            "iso_vg32 iso_vg68 iso_vg220 pao46 dry",
        ),
        ("vibro", "profile", "nasa_gevs falcon9 mil810h_truck"),
        ("radiation", "orbit", "leo_400 geo lunar_surface deep_space"),
        (
            "radiation",
            "coating",
            "black_anodize white_paint gold_mli bare_aluminum solar_cell",
        ),
        ("magneto", "core", "m19 steel_1018 permendur ferrite air"),
        ("wave_optics", "coating", "bare ar_mgf2 bragg_9pair"),
        ("wave_optics", "substrate", "fused_silica bk7 znse sapphire"),
        ("plasma", "mode", "ion_thruster tokamak dsmc"),
        ("plasma", "propellant", "xe kr ar n2"),
        ("plasma", "grid", "molybdenum carbon"),
    ] {
        for value in choices.split_whitespace() {
            let text = format!(r#"{block}({field}: "{value}")"#);
            let mut v = V8Declarations::default();
            assert!(v.consume(&text, 1).unwrap(), "{text}");
        }
    }
}
