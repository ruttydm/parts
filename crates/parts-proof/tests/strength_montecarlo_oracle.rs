#![forbid(unsafe_code)]

//! Oracle verification suite for Phase 5 Wave 1 (`GIN-5846` Spool Strength Calibration
//! + `GIN-5850` Monte Carlo Tolerance-Stackup Physics).

use parts_geom::check_part_interference;
use parts_proof::{
    DEFAULT_MONTE_CARLO_SEED, DiagnosticCode, EvidenceKind, MIN_HEALTHY_ANISOTROPY_RATIO,
    MonteCarloStackSpec, Severity, SpoolStrengthMeasurement, StrengthCouponSpec,
    ToleranceContributor, build_strength_coupon_brep, build_strength_coupon_scene,
    fit_spool_strength, load_strength_calibration, montecarlo_to_check_item,
    run_monte_carlo_stackup, save_strength_calibration, stack_from_calibrated_fit,
    stack_from_iso286, strength_calibration_to_check_item,
};
use std::time::{SystemTime, UNIX_EPOCH};

fn tmp_toml_path(tag: &str) -> std::path::PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    std::env::temp_dir().join(format!("parts_proof_oracle_{nanos}_{tag}.toml"))
}

#[test]
fn strength_coupon_exact_three_point_bend_formula_and_modulus() {
    // Exact textbook check: span=40, b=10, h=4, F=64 N -> sigma = 3*64*40 / (2*10*16) = 24.000 MPa
    // Deflection check: F=64 N, span=40, b=10, h=4, delta=0.8 mm -> E = 64*40^3 / (4*10*4^3*0.8) = 2000.0 MPa
    let spec = StrengthCouponSpec {
        span_mm: 40.0,
        width_mm: 10.0,
        thickness_mm: 4.0,
        total_length_mm: 52.0,
    };
    let meas = SpoolStrengthMeasurement {
        printer: "Bambu Lab P1S".into(),
        material: "PETG".into(),
        spool_id: "petg-spool-01".into(),
        nozzle_mm: 0.4,
        layer_mm: 0.20,
        temp_c: 245.0,
        measured_date: "2026-12-28".into(),
        xy_break_n: 128.0, // 48.000 MPa exact
        z_break_n: 64.0,   // 24.000 MPa exact
        xy_deflection_mm: Some(1.6),
        z_deflection_mm: Some(0.8),
        coupon: spec,
    };

    let cal = fit_spool_strength(&meas).expect("valid strength measurement");
    assert!(
        (cal.yield_xy_mpa - 48.0).abs() < 1e-6,
        "expected yield_xy_mpa = 48.0, got {}",
        cal.yield_xy_mpa
    );
    assert!(
        (cal.yield_z_mpa - 24.0).abs() < 1e-6,
        "expected yield_z_mpa = 24.0, got {}",
        cal.yield_z_mpa
    );
    assert!(
        (cal.e_xy_mpa - 2000.0).abs() < 1e-6,
        "expected e_xy_mpa = 2000.0, got {}",
        cal.e_xy_mpa
    );
    assert!(
        (cal.e_z_mpa - 2000.0).abs() < 1e-6,
        "expected e_z_mpa = 2000.0, got {}",
        cal.e_z_mpa
    );
    assert!((cal.anisotropy_ratio_z_over_xy - 0.5).abs() < 1e-9);
    assert!(!cal.has_low_anisotropy_warning());
    assert!(cal.warnings.is_empty());
    assert_eq!(cal.evidence, EvidenceKind::Measured);
    assert!(!cal.coupon_id.is_empty());
    assert!(cal.confidence_sigma_pct > 0.0 && cal.confidence_sigma_pct <= 12.0);

    // Also verify realistic baseline modulus scaling when deflections are omitted
    let mut no_defl = meas.clone();
    no_defl.xy_deflection_mm = None;
    no_defl.z_deflection_mm = None;
    let cal_no_defl = fit_spool_strength(&no_defl).expect("valid force-only fit");
    assert!((cal_no_defl.e_xy_mpa - 2100.0).abs() < 1e-6); // PETG baseline at exact nominal yield
    assert!((cal_no_defl.e_z_mpa - 1450.0).abs() < 1e-6);
    assert!(cal_no_defl.confidence_sigma_pct > cal.confidence_sigma_pct);

    let chk = strength_calibration_to_check_item(&cal);
    assert_eq!(chk.code, DiagnosticCode::Cal);
    assert_eq!(chk.severity, Severity::Pass);
    assert_eq!(chk.evidence, EvidenceKind::Measured);
}

#[test]
fn strength_coupon_breps_are_exact_watertight_closed_solids_without_clash() {
    let spec = StrengthCouponSpec::default();
    let solids = build_strength_coupon_brep(&spec);
    assert_eq!(solids.len(), 2, "must emit both xy_bar and z_bar");
    assert_eq!(solids[0].name, "xy_bar");
    assert_eq!(solids[1].name, "z_bar");

    for solid in &solids {
        let topo = solid.validate_topology();
        assert!(
            topo.valid && topo.watertight,
            "{} topology invalid: {:?}",
            solid.name,
            topo.errors
        );
        assert_eq!(topo.open_edges, 0, "{} has open edges", solid.name);
        assert_eq!(
            topo.non_manifold_edges, 0,
            "{} has non-manifold edges",
            solid.name
        );
        assert!(
            topo.volume_mm3 > 1500.0,
            "{} volume too small: {}",
            solid.name,
            topo.volume_mm3
        );
    }

    // Verify orientation & detachable brim foot geometry:
    let xy_bounds = solids[0].bounds();
    let z_bounds = solids[1].bounds();
    // xy_bar lies flat: length ~52 mm along X, width ~10 mm along Y, thickness ~4 mm (+0.6 mm emboss) along Z
    assert!((xy_bounds.size().x - 52.0).abs() < 0.05);
    assert!((xy_bounds.size().y - 10.0).abs() < 0.05);
    assert!(xy_bounds.size().z >= 4.0 && xy_bounds.size().z <= 5.0);
    // z_bar stands upright with wide detachable foot: height > 52 mm along Z, foot wider than 4 mm thickness
    assert!(
        z_bounds.min.z.abs() < 1e-4,
        "z_bar must sit flat on bed Z=0"
    );
    assert!(
        z_bounds.size().z > 53.0,
        "z_bar must stand upright with brim foot"
    );
    assert!(
        z_bounds.size().x >= 14.0,
        "z_bar must include wide detachable brim foot, got X span {}",
        z_bounds.size().x
    );

    // Combined tessellated scene must be watertight and clash-free
    let scene = build_strength_coupon_scene(&spec);
    assert!(scene.watertight);
    assert_eq!(scene.parts.len(), 2);
    let clashes = check_part_interference(&scene);
    assert!(
        clashes.is_empty(),
        "xy_bar and z_bar must not clash on the build plate: {clashes:?}"
    );
}

#[test]
fn strength_calibration_toml_roundtrip_and_low_anisotropy_warning() {
    // Low Z/XY ratio (0.25 < 0.35): flags under-extrusion / too-low nozzle temperature!
    let weak_z = SpoolStrengthMeasurement {
        printer: "Bambu Lab P1S".into(),
        material: "PETG".into(),
        spool_id: "wet-cold-spool-99".into(),
        nozzle_mm: 0.4,
        layer_mm: 0.20,
        temp_c: 215.0,
        measured_date: "2026-12-28".into(),
        xy_break_n: 128.0, // 48.0 MPa
        z_break_n: 32.0,   // 12.0 MPa -> Z/XY = 0.25 < 0.35
        xy_deflection_mm: Some(1.6),
        z_deflection_mm: None,
        coupon: StrengthCouponSpec::default(),
    };

    let cal = fit_spool_strength(&weak_z).expect("fit weak Z spool");
    assert!((cal.anisotropy_ratio_z_over_xy - 0.25).abs() < 1e-9);
    assert!(cal.anisotropy_ratio_z_over_xy < MIN_HEALTHY_ANISOTROPY_RATIO);
    assert!(cal.has_low_anisotropy_warning());
    assert!(
        !cal.warnings.is_empty()
            && cal.warnings[0]
                .to_ascii_lowercase()
                .contains("under-extrusion")
            && cal.warnings[0]
                .to_ascii_lowercase()
                .contains("nozzle temperature"),
        "expected under-extrusion / nozzle temp warning, got {:?}",
        cal.warnings
    );

    let chk = strength_calibration_to_check_item(&cal);
    assert_eq!(chk.code, DiagnosticCode::Cal);
    assert_eq!(chk.severity, Severity::Warn);

    // TOML disk save/load round-trip
    let path = tmp_toml_path("strength_cal");
    save_strength_calibration(&cal, &path).expect("save TOML");
    let loaded = load_strength_calibration(&path).expect("load TOML");
    let _ = std::fs::remove_file(&path);

    assert_eq!(loaded.coupon_id, cal.coupon_id);
    assert_eq!(loaded.printer, cal.printer);
    assert_eq!(loaded.material, cal.material);
    assert_eq!(loaded.spool_id, cal.spool_id);
    assert_eq!(loaded.measured_date, cal.measured_date);
    assert_eq!(loaded.evidence, EvidenceKind::Measured);
    assert_eq!(loaded.warnings, cal.warnings);
    assert_eq!(loaded.coupon, cal.coupon);
    assert!((loaded.yield_xy_mpa - cal.yield_xy_mpa).abs() < 1e-5);
    assert!((loaded.yield_z_mpa - cal.yield_z_mpa).abs() < 1e-5);
    assert!((loaded.e_xy_mpa - cal.e_xy_mpa).abs() < 1e-4);
    assert!((loaded.e_z_mpa - cal.e_z_mpa).abs() < 1e-4);
    assert!((loaded.anisotropy_ratio_z_over_xy - cal.anisotropy_ratio_z_over_xy).abs() < 1e-5);
    assert_eq!(loaded.z_deflection_mm, None);
    assert!((loaded.xy_deflection_mm.unwrap() - cal.xy_deflection_mm.unwrap()).abs() < 1e-5);
}

#[test]
fn montecarlo_4000_matches_analytical_rss_and_closed_form_cpk() {
    // 3 independent Gaussian contributors: sigmas 0.012, 0.016, 0.015 mm
    // Exact RSS sigma = sqrt(0.012^2 + 0.016^2 + 0.015^2) = sqrt(0.000625) = 0.025000 mm!
    let spec = MonteCarloStackSpec {
        name: "3-Part Analytical RSS Oracle".into(),
        contributors: vec![
            ToleranceContributor {
                name: "Housing bore".into(),
                nominal_mm: 30.15,
                bias_mm: 0.01,
                sigma_mm: 0.012,
                coeff_thermal_per_k: 0.0,
                sign: 1.0,
            },
            ToleranceContributor {
                name: "Outer sleeve".into(),
                nominal_mm: 30.00,
                bias_mm: -0.01,
                sigma_mm: 0.016,
                coeff_thermal_per_k: 0.0,
                sign: -1.0,
            },
            ToleranceContributor {
                name: "Shim stack".into(),
                nominal_mm: 0.00,
                bias_mm: 0.00,
                sigma_mm: 0.015,
                coeff_thermal_per_k: 0.0,
                sign: 1.0,
            },
        ],
        min_clearance_mm: 0.05,
        max_clearance_mm: 0.29,
        temp_range_c: [22.0, 22.0],
        ref_temp_c: 22.0,
        sample_count: 4_000,
        seed: DEFAULT_MONTE_CARLO_SEED,
        required_yield_pct: 99.5,
    };

    let rep1 = run_monte_carlo_stackup(&spec);
    let rep2 = run_monte_carlo_stackup(&spec);
    assert_eq!(
        rep1, rep2,
        "Monte Carlo must be 100% deterministic across runs"
    );

    let exact_mean = (30.15 + 0.01) - (30.00 - 0.01); // 0.170 mm
    let exact_sigma = (0.012_f64.powi(2) + 0.016_f64.powi(2) + 0.015_f64.powi(2)).sqrt(); // 0.025 mm
    let exact_cpk =
        ((0.29 - exact_mean) / (3.0 * exact_sigma)).min((exact_mean - 0.05) / (3.0 * exact_sigma)); // 0.12 / 0.075 = 1.600

    let mean_err_mm = (rep1.mean_gap_mm - exact_mean).abs();
    let sigma_rel_err = (rep1.std_dev_mm - exact_sigma).abs() / exact_sigma;
    let cpk_rel_err = (rep1.cpk - exact_cpk).abs() / exact_cpk;

    assert!(
        mean_err_mm < 0.002,
        "mean error {mean_err_mm:.6} mm too large (got {}, want {exact_mean})",
        rep1.mean_gap_mm
    );
    assert!(
        sigma_rel_err < 0.04,
        "std_dev relative error {:.2}% exceeded 4% (got {:.6}, want {exact_sigma:.6})",
        sigma_rel_err * 100.0,
        rep1.std_dev_mm
    );
    assert!(
        cpk_rel_err < 0.05,
        "Cpk relative error {:.2}% exceeded 5% (got {:.4}, want {exact_cpk:.4})",
        cpk_rel_err * 100.0,
        rep1.cpk
    );
    assert!(
        rep1.min_observed_mm <= rep1.p01_mm
            && rep1.p01_mm <= rep1.p05_mm
            && rep1.p05_mm <= rep1.p50_mm
            && rep1.p50_mm <= rep1.p95_mm
            && rep1.p95_mm <= rep1.p99_mm
            && rep1.p99_mm <= rep1.max_observed_mm
    );
    assert!(rep1.passed);
    println!(
        "[MC RSS N=4000] mean={:.5} (exact {exact_mean:.5}), sigma={:.5} (exact {exact_sigma:.5}, err={:.2}%), Cpk={:.3} (exact {exact_cpk:.3}, err={:.2}%)",
        rep1.mean_gap_mm,
        rep1.std_dev_mm,
        sigma_rel_err * 100.0,
        rep1.cpk,
        cpk_rel_err * 100.0
    );
}

#[test]
fn montecarlo_608_2rs_petg_catches_cold_thermal_binding_vs_passing_bore() {
    // 608-2RS steel bearing (Ø22.0 mm, ±0.0045 mm tol) in PETG housing across -10..55°C:
    // Differential thermal contraction at -10°C vs 22°C = 22 * (60e-6 - 11.5e-6) * -32 = -0.034 mm!
    //
    // 1. Tight bore (+0.035 mm room-temp mean gap): looks fine at 22°C, BINDS when cold (-10°C)!
    let tight_spec = stack_from_calibrated_fit(
        "608-2RS tight bore (-10..55°C)",
        22.0,
        0.035,
        0.030,
        0.0045,
        [0.02, 0.24],
        [-10.0, 55.0],
        4_000,
    );
    let tight_rep = run_monte_carlo_stackup(&tight_spec);
    assert!(
        !tight_rep.passed,
        "tight PETG bore must fail across -10..55°C: {}",
        tight_rep.summary
    );
    assert!(
        tight_rep.binding_pct > 15.0,
        "expected significant cold thermal binding, got {:.2}%",
        tight_rep.binding_pct
    );
    let tight_chk = montecarlo_to_check_item(&tight_rep);
    assert_eq!(tight_chk.code, DiagnosticCode::Fit);
    assert_eq!(tight_chk.severity, Severity::Fail);

    // 2. Properly compensated bore (+0.130 mm room-temp mean gap): stays cleanly inside [0.02, 0.24] mm!
    let pass_spec = stack_from_calibrated_fit(
        "608-2RS calibrated bore (-10..55°C)",
        22.0,
        0.130,
        0.030,
        0.0045,
        [0.02, 0.24],
        [-10.0, 55.0],
        4_000,
    );
    let pass_rep = run_monte_carlo_stackup(&pass_spec);
    assert!(
        pass_rep.passed && pass_rep.assembly_yield_pct >= 99.5,
        "passing 608-2RS bore expected >= 99.5% yield, got {:.2}%: {}",
        pass_rep.assembly_yield_pct,
        pass_rep.summary
    );
    assert!(
        pass_rep.cpk > 1.0,
        "expected Cpk > 1.0, got {:.3}",
        pass_rep.cpk
    );
    let pass_chk = montecarlo_to_check_item(&pass_rep);
    assert_eq!(pass_chk.code, DiagnosticCode::Fit);
    assert_eq!(pass_chk.severity, Severity::Pass);

    println!(
        "[608-2RS -10..55°C] tight: yield={:.2}% binding={:.2}% Cpk={:.2} | passing: yield={:.2}% Cpk={:.2}",
        tight_rep.assembly_yield_pct,
        tight_rep.binding_pct,
        tight_rep.cpk,
        pass_rep.assembly_yield_pct,
        pass_rep.cpk
    );
}

#[test]
fn montecarlo_iso286_20mm_h7_g6_yields_100_pct_clearance() {
    let spec = stack_from_iso286(
        "Ø20 H7/g6 bearing journal",
        20.0,
        "H7/g6",
        [10.0, 45.0],
        4_000,
    )
    .expect("valid Ø20 H7/g6 spec");
    let rep = run_monte_carlo_stackup(&spec);

    // Every single one of 4,000 samples must exhibit positive clearance (min_observed > 0.0)!
    assert!(
        rep.min_observed_mm > 0.0,
        "Ø20 H7/g6 must yield 100% positive clearance, got min_observed = {:.6} mm",
        rep.min_observed_mm
    );
    assert!(
        rep.passed && rep.assembly_yield_pct >= 99.9,
        "Ø20 H7/g6 expected >= 99.9% ISO fit yield, got {:.2}%",
        rep.assembly_yield_pct
    );
    assert!(
        (rep.mean_gap_mm - 0.024).abs() < 0.001,
        "Ø20 H7/g6 mean clearance should be ~0.024 mm, got {:.5} mm",
        rep.mean_gap_mm
    );
    assert!(
        rep.cpk > 1.25,
        "Ø20 H7/g6 expected Cpk > 1.25, got {:.3}",
        rep.cpk
    );

    // Sanity check ISO 286 interference fit Ø20 H7/p6: 100% negative clearance (interference)!
    let press_spec = stack_from_iso286("Ø20 H7/p6 press fit", 20.0, "H7/p6", [20.0, 20.0], 2_000)
        .expect("valid Ø20 H7/p6 spec");
    let press_rep = run_monte_carlo_stackup(&press_spec);
    assert!(
        press_rep.max_observed_mm < 0.0,
        "Ø20 H7/p6 must exhibit 100% interference (< 0 mm), got max {:.6} mm",
        press_rep.max_observed_mm
    );

    println!(
        "[ISO 286 Ø20 H7/g6] N={} mean={:+.4}mm min={:+.4}mm max={:+.4}mm yield={:.2}% Cpk={:.2}",
        rep.sample_count,
        rep.mean_gap_mm,
        rep.min_observed_mm,
        rep.max_observed_mm,
        rep.assembly_yield_pct,
        rep.cpk
    );
}
