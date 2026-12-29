#![forbid(unsafe_code)]

//! Closed-form inverse design, force, deflection and stability oracles.

use parts_sim::{
    ConstraintMargin, DesignEvaluation, MillingCutSpec, ParamBound, SolveConfig, SolveObjective,
    WorkpieceAlloy, analyze_milling_cut, format_pareto_ascii, solve_cantilever_bracket_demo,
    solve_parametric_design,
};
use std::f32::consts::{PI, TAU};

fn close(value: f32, reference: f32, tolerance: f32) {
    assert!(
        (value - reference).abs() <= tolerance * reference.abs(),
        "{value} vs {reference} (relative tolerance {tolerance})"
    );
}

fn bound(name: &str, initial: f32, min: f32, max: f32, step: f32) -> ParamBound {
    ParamBound {
        name: name.into(),
        label: name.into(),
        initial,
        min,
        max,
        step,
        unit: "mm".into(),
    }
}

fn constraint(code: &str, measured: f32, limit: f32, margin: f32) -> ConstraintMargin {
    ConstraintMargin {
        code: code.into(),
        name: code.into(),
        measured,
        limit,
        margin,
        passed: margin >= 0.0,
    }
}

fn evaluate(
    x: &[f32],
    mass_g: f32,
    min_sf: f32,
    constraints: Vec<ConstraintMargin>,
) -> DesignEvaluation {
    DesignEvaluation {
        params: x.to_vec(),
        mass_g,
        est_cost_eur: mass_g * 0.1,
        min_sf,
        peak_temp_c: None,
        modal_f1_hz: None,
        all_passed: constraints.iter().all(|c| c.passed),
        constraints,
        violation_l2: 0.0,
        gradients_obj: None,
    }
}

#[test]
fn analytical_beam_repairs_stress_and_traces_strict_pareto_front() {
    // sigma = 6 F L / (b h²). Choose the tip load to start at SF 0.85.
    let (b, l, yield_mpa, density) = (16.0, 60.0, 26.0, 1.27);
    let load = yield_mpa * b * 25.0 / (6.0 * l * 0.85);
    let grams_per_mm = l * b * density / 1000.0;
    let optimum = grams_per_mm * (2.0_f32 * 6.0 * load * l / (yield_mpa * b)).sqrt();
    let bounds = [bound("wall", 5.0, 2.0, 14.0, 0.05)];
    for use_adjoint_gradients in [true, false] {
        let config = SolveConfig {
            use_adjoint_gradients,
            ..Default::default()
        };
        let report = solve_parametric_design(&bounds, &config, |x| {
            let sf = yield_mpa * b * x[0].powi(2) / (6.0 * load * l);
            let mut e = evaluate(
                x,
                grams_per_mm * x[0],
                sf,
                vec![constraint("#STRESS!", sf, 2.0, sf - 2.0)],
            );
            e.gradients_obj = Some(vec![grams_per_mm]);
            e
        });
        close(report.initial.min_sf, 0.85, 1e-5);
        assert!(!report.initial.all_passed);
        assert!(report.converged && report.best.all_passed && report.best.min_sf >= 2.0);
        assert_eq!(report.constraints_fixed, 1);
        assert!((report.best.mass_g / optimum - 1.0).abs() < 0.03);
        assert!(report.best.mass_g >= optimum);
        // Nearest rounding at the analytical optimum would yield 7.65 and fail.
        close(report.best.params[0], 7.7, 1e-5);
        assert!(report.evaluations_used <= config.max_evaluations);
        let front = &report.pareto_frontier;
        assert!(front.len() >= 3 && front.len() <= config.pareto_samples);
        assert!(front[0].is_recommended);
        assert_eq!(front[0].params, report.best.params);
        assert_eq!(front.iter().filter(|p| p.is_recommended).count(), 1);
        assert!(front.iter().all(|p| p.all_passed && p.min_sf >= 2.0));
        for w in front.windows(2) {
            assert!(w[0].mass_g < w[1].mass_g && w[0].min_sf < w[1].min_sf);
        }
        assert!(format_pareto_ascii(&report).contains("wall="));
    }
}

#[test]
fn coupled_fit_stress_thermal_repair_with_integer_fins() {
    let bounds = [
        bound("wall", 1.0, 1.0, 5.0, 0.1),
        bound("fin_count", 3.0, 2.0, 14.0, 1.0),
        bound("bore_d", 7.7, 7.6, 8.6, 0.02),
        bound("rib_h", 2.0, 1.0, 9.0, 0.1),
    ];
    let mut calls = 0;
    let report = solve_parametric_design(&bounds, &SolveConfig::default(), |x| {
        calls += 1;
        let (wall, fins, bore, rib) = (x[0], x[1], x[2], x[3]);
        assert_eq!(fins, fins.round());
        // More fin area cools the bracket. A wider bore reduces the net section.
        let sf = wall * (wall + 0.6 * rib) * (12.0 - bore) / 30.0;
        let temp = 25.0 + 850.0 / (wall + 0.5 * rib + 1.6 * fins);
        let clearance = bore - 8.0;
        let mass = 9.0 * wall + 2.0 * fins + 3.0 * rib - 0.1 * bore.powi(2);
        let mut e = evaluate(
            x,
            mass,
            sf,
            vec![
                constraint("#FIT!", clearance, 0.10, 0.045 - (clearance - 0.10).abs()),
                constraint("#STRESS!", sf, 2.0, sf - 2.0),
                constraint("#THERMAL!", temp, 75.0, 75.0 - temp),
            ],
        );
        e.peak_temp_c = Some(temp);
        e
    });
    assert_eq!(report.evaluations_used, calls);
    assert_eq!(report.history.len(), calls);
    assert!(calls < 80);
    assert!(report.initial.constraints.iter().all(|c| !c.passed));
    assert!(report.converged && report.best.all_passed);
    assert_eq!(report.constraints_fixed, 3);
    assert!(report.best.min_sf >= 2.0 && report.best.peak_temp_c.unwrap() <= 75.0);
    assert!((8.055..=8.145).contains(&report.best.params[2]));
}

#[test]
fn objective_selection_reproducibility_and_budget() {
    let bounds = [bound("width", 2.0, 1.0, 5.0, 0.1)];
    for (objective, expected) in [
        (SolveObjective::MinimizeMass, 1.0),
        (SolveObjective::MinimizeCost, 3.0),
        (SolveObjective::MaximizeSafetyFactor, 5.0),
        (SolveObjective::BalancedMassAndSf { sf_weight: 2.0 }, 5.0),
    ] {
        let config = SolveConfig {
            objective,
            seed: 0,
            ..Default::default()
        };
        let run = || {
            solve_parametric_design(&bounds, &config, |x| {
                let mut e = evaluate(x, x[0], x[0], vec![]);
                e.est_cost_eur = (x[0] - 3.0).powi(2);
                e
            })
        };
        let result = run();
        close(result.best.params[0], expected, 1e-5);
        assert_eq!(result.pareto_frontier[0].params, [1.0]);
        assert_eq!(
            result.history.iter().map(|i| &i.params).collect::<Vec<_>>(),
            run().history.iter().map(|i| &i.params).collect::<Vec<_>>()
        );
    }
    let config = SolveConfig {
        max_evaluations: 1,
        ..Default::default()
    };
    let mut calls = 0;
    let result = solve_parametric_design(&bounds, &config, |x| {
        calls += 1;
        let mut e = evaluate(
            x,
            x[0],
            x[0],
            vec![constraint("#WALL!", x[0], 6.0, x[0] - 6.0)],
        );
        e.all_passed = true;
        e.constraints[0].passed = true;
        e
    });
    assert_eq!(calls, 1);
    assert!(!result.converged && result.pareto_frontier.is_empty());
    assert_eq!(result.best.violation_l2, 4.0);
    let demo = solve_cantilever_bracket_demo();
    close(demo.initial.min_sf, 0.85, 1e-5);
    assert!(demo.converged && demo.best.min_sf >= 2.0);
    close(demo.best.params[0], 7.7, 1e-5);
}

#[test]
fn kienzle_chip_thinning_energy_and_carbide_deflection() {
    let spec = MillingCutSpec::default();
    let cut = analyze_milling_cut(&spec);
    let fz = 1800.0 / (12000.0 * 3.0);
    close(cut.chipload_mm, fz, 1e-6);
    close(cut.effective_chipload_mm, 0.6 * fz, 1e-6);
    close(cut.mrr_cm3_min, 3.6, 1e-6);
    // Independently derive Ft from specific energy times material removal rate.
    let h = fz * 0.2 / 0.8_f32.acos();
    let kc = 800.0 * h.powf(-0.23);
    let power = kc * 3600.0 / 60_000_000.0;
    let torque = power * 1000.0 / (TAU * 12000.0 / 60.0);
    let ft = torque / 0.005;
    close(cut.spindle_power_kw, power, 1e-5);
    close(cut.spindle_torque_nm, torque, 1e-5);
    close(cut.tangential_force_n, ft, 1e-5);
    close(cut.radial_force_n, ft * 0.30, 1e-5);
    let i = PI * 8.0_f32.powi(4) / 64.0;
    let expected_um = ft * 0.30 * 30.0_f32.powi(3) * 1000.0 / (3.0 * 600_000.0 * i);
    close(cut.endmill_deflection_um, expected_um, 1e-5);
    let slot = analyze_milling_cut(&MillingCutSpec {
        radial_woc_ae_mm: 10.0,
        ..spec
    });
    close(slot.effective_chipload_mm, fz, 1e-6);
}

#[test]
fn thin_wall_strip_exceeds_25_um_and_invalid_dimensions_fail_closed() {
    let spec = MillingCutSpec {
        alloy: WorkpieceAlloy::Aluminum6061T6,
        wall_thickness_mm: Some(0.8),
        wall_height_mm: Some(25.0),
        wall_length_mm: Some(40.0),
        ..Default::default()
    };
    let cut = analyze_milling_cut(&spec);
    let expected =
        4000.0 * cut.radial_force_n * 25.0_f32.powi(3) / (69_000.0 * 40.0 * 0.8_f32.powi(3));
    close(cut.thin_wall_deflection_um, expected, 1e-5);
    assert!(cut.thin_wall_deflection_um > 25.0);
    assert_eq!(cut.diagnostic.as_deref(), Some("#DEFLECT!"));
    let invalid = analyze_milling_cut(&MillingCutSpec {
        wall_height_mm: None,
        ..spec
    });
    assert_eq!(invalid.diagnostic.as_deref(), Some("#APPROX!"));
    assert!(invalid.stability_lobes.is_empty() && invalid.recommended_rpm == 0);
}

#[test]
fn stability_at_analytical_trough_and_recommended_pocket() {
    // Place the first order exactly at the minimum of -1/(2 Re G).
    let zeta = 0.03_f32;
    let r = (1.0 + 2.0 * zeta).sqrt();
    let cycles = (1.0 - (1.0 / r).atan() / PI) / r;
    let spec = MillingCutSpec {
        tool_stickout_mm: 42.0,
        axial_doc_ap_mm: 2.0,
        radial_woc_ae_mm: 10.0,
        natural_freq_hz: Some(600.0 * cycles),
        damping_ratio: zeta,
        ..Default::default()
    };
    let cut = analyze_milling_cut(&spec);
    let stiffness = 3.0 * 600_000.0 * (PI * 8.0_f32.powi(4) / 64.0) / 42.0_f32.powi(3);
    let tangent = 0.77 * 800.0 * (0.1 / PI).powf(-0.23);
    let alpha = 3.0 * 0.30 / 4.0;
    let expected = 2.0 * stiffness * zeta * (1.0 + zeta) / (alpha * tangent);
    close(cut.critical_ap_lim_mm, expected, 1e-5);
    assert!(cut.chatter_risk && cut.chatter_margin < 1.0);
    assert_eq!(cut.diagnostic.as_deref(), Some("#CHATTER!"));
    assert_eq!(cut.stability_lobes.first().unwrap().rpm, 4000);
    assert_eq!(cut.stability_lobes.last().unwrap().rpm, 24000);
    assert!(
        cut.stability_lobes
            .iter()
            .all(|p| p.ap_lim_mm.is_finite() && p.ap_lim_mm > 0.0)
    );
    assert!((4000..=24000).contains(&cut.recommended_rpm));
    let stable = analyze_milling_cut(&MillingCutSpec {
        rpm: cut.recommended_rpm,
        ..spec
    });
    assert!(!stable.chatter_risk && stable.chatter_margin >= 1.0);
    assert!(stable.critical_ap_lim_mm > cut.critical_ap_lim_mm);
    assert_eq!(stable.recommended_rpm, cut.recommended_rpm);
}

#[test]
fn missing_proofs_and_nonfinite_results_cannot_create_a_feasible_point() {
    let bounds = [bound("wall", 1.0, 1.0, 4.0, 1.0)];
    let report = solve_parametric_design(&bounds, &SolveConfig::default(), |x| {
        let sf = x[0];
        let mut e = evaluate(x, sf, sf, vec![constraint("#STRESS!", sf, 2.0, sf - 2.0)]);
        if sf == 2.0 {
            e.constraints.clear();
        } else if sf > 2.0 {
            e.peak_temp_c = Some(f32::NAN);
        }
        e
    });
    assert_eq!(report.evaluations_used, 4);
    assert!(!report.converged && report.pareto_frontier.is_empty());
    assert_eq!(report.best.params, [1.0]);
}

#[test]
fn cantilever_mode_and_no_stable_speed_fallback() {
    // For a circular section sqrt(I/A) = core diameter / 4.
    let hz = 1.875_104_f32.powi(2) * (600e9_f32 / 14_500.0).sqrt() * (0.008 / 4.0)
        / (TAU * 0.03_f32.powi(2));
    let spec = MillingCutSpec::default();
    let derived = analyze_milling_cut(&spec);
    let measured = analyze_milling_cut(&MillingCutSpec {
        natural_freq_hz: Some(hz),
        ..spec
    });
    close(
        derived.critical_ap_lim_mm,
        measured.critical_ap_lim_mm,
        1e-4,
    );
    let slender = analyze_milling_cut(&MillingCutSpec {
        tool_stickout_mm: 80.0,
        axial_doc_ap_mm: 12.0,
        radial_woc_ae_mm: 10.0,
        natural_freq_hz: Some(2000.0),
        ..spec
    });
    assert!(slender.chatter_risk);
    assert!(slender.stability_lobes.iter().all(|p| p.ap_lim_mm < 12.0));
    assert_eq!(slender.recommended_rpm, 0);
}
