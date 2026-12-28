#![forbid(unsafe_code)]

//! Mathematical CI oracle suite for Phase 5 Wave 2 Inverse Design (`GIN-5848`):
//! 1. Matrix-free discrete adjoint physics gradients (`adjoint.rs`)
//!    - Every cantilever beam adjoint derivative matches central finite differences `< 1e-4`
//!    - Variable-section element-by-element adjoint gradients match central finite differences `< 1e-5`
//!    - Model-level parametric Pareto sensitivity ranking across `.parts` assemblies
//! 2. Manufacturing-aware SIMP topology & graded infill optimization (`topo_opt.rs`)
//!    - Classical MBB beam achieves `>= 25%` compliance reduction at exact `vol_frac` (`< 0.02` error)
//!    - `MfgFilter::PrintOverhang { max_angle_deg: 45.0 }` achieves `overhang_violation_pct == 0.0`
//!      AND beats uniform baseline compliance by `>= 15%`
//!    - `MfgFilter::CncThreeAxisTop` achieves `0` vertical undercuts AND improves compliance
//!    - Cantilever bracket & `.parts` document optimization + graded infill export

use parts_lang::{
    build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
    sample_geared_latch_source, sample_servo_bracket_source,
};
use parts_sim::{
    CantileverAdjointSpec, MfgFilter, TopoOptConfig, compute_model_gradients,
    count_vertical_undercuts, optimize_cantilever_bracket, optimize_mbb_beam,
    optimize_part_for_doc, solve_cantilever_adjoint, solve_variable_beam_compliance_gradients,
};
use std::collections::BTreeMap;

fn rel_err(actual: f64, reference: f64) -> f64 {
    (actual - reference).abs() / reference.abs().max(1e-12)
}

// ============================================================================
// 1. Matrix-Free Adjoint Physics Gradients (`GIN-5848` Part A)
// ============================================================================

#[test]
fn oracle_adjoint_01_cantilever_all_derivatives_match_central_fd() {
    let cases = [
        CantileverAdjointSpec {
            length_mm: 60.0,
            width_mm: 16.0,
            height_mm: 8.0,
            load_n: 35.0,
            e_mpa: 2100.0,
            yield_mpa: 26.0,
            density_g_cm3: 1.27,
        },
        CantileverAdjointSpec {
            length_mm: 110.0,
            width_mm: 12.0,
            height_mm: 6.5,
            load_n: 80.0,
            e_mpa: 69_000.0,
            yield_mpa: 276.0,
            density_g_cm3: 2.70,
        },
    ];

    let eps = 1e-4;
    let mut worst_rel_err = 0.0_f64;

    for spec in cases {
        let res = solve_cantilever_adjoint(&spec);

        // Verify forward physics against closed-form Euler–Bernoulli formulas
        let i_sec = spec.width_mm * spec.height_mm.powi(3) / 12.0;
        let expected_tip = spec.load_n * spec.length_mm.powi(3) / (3.0 * spec.e_mpa * i_sec);
        let expected_sigma =
            6.0 * spec.load_n * spec.length_mm / (spec.width_mm * spec.height_mm.powi(2));
        assert!(
            rel_err(res.tip_deflection_mm, expected_tip) < 1e-8,
            "tip deflection mismatch: {} vs {}",
            res.tip_deflection_mm,
            expected_tip
        );
        assert!(
            rel_err(res.root_stress_mpa, expected_sigma) < 1e-8,
            "root stress mismatch: {} vs {}",
            res.root_stress_mpa,
            expected_sigma
        );

        // Central finite differences with respect to height h
        let mut ph = spec;
        ph.height_mm += eps;
        let mut mh = spec;
        mh.height_mm -= eps;
        let rph = solve_cantilever_adjoint(&ph);
        let rmh = solve_cantilever_adjoint(&mh);

        let fd_c_h = (rph.compliance_mj - rmh.compliance_mj) / (2.0 * eps);
        let fd_u_h = (rph.tip_deflection_mm - rmh.tip_deflection_mm) / (2.0 * eps);
        let fd_sf_h = (rph.safety_factor - rmh.safety_factor) / (2.0 * eps);
        let fd_m_h = (rph.mass_g - rmh.mass_g) / (2.0 * eps);

        // Central finite differences with respect to width b
        let mut pb = spec;
        pb.width_mm += eps;
        let mut mb = spec;
        mb.width_mm -= eps;
        let rpb = solve_cantilever_adjoint(&pb);
        let rmb = solve_cantilever_adjoint(&mb);

        let fd_c_b = (rpb.compliance_mj - rmb.compliance_mj) / (2.0 * eps);
        let fd_u_b = (rpb.tip_deflection_mm - rmb.tip_deflection_mm) / (2.0 * eps);
        let fd_sf_b = (rpb.safety_factor - rmb.safety_factor) / (2.0 * eps);
        let fd_m_b = (rpb.mass_g - rmb.mass_g) / (2.0 * eps);

        let checks = [
            ("d_compliance_dh", res.d_compliance_dh, fd_c_h),
            ("d_compliance_db", res.d_compliance_db, fd_c_b),
            ("d_deflection_dh", res.d_deflection_dh, fd_u_h),
            ("d_deflection_db", res.d_deflection_db, fd_u_b),
            ("d_sf_dh", res.d_sf_dh, fd_sf_h),
            ("d_sf_db", res.d_sf_db, fd_sf_b),
            ("d_mass_dh", res.d_mass_dh, fd_m_h),
            ("d_mass_db", res.d_mass_db, fd_m_b),
        ];

        for (name, adj, fd) in checks {
            let err = rel_err(adj, fd);
            worst_rel_err = worst_rel_err.max(err);
            assert!(
                err < 1e-4,
                "{name}: adjoint={adj:.8} vs central FD={fd:.8} (rel err={err:.3e})"
            );
        }

        // Physical sign checks: thickening reduces compliance & deflection, increases SF & mass
        assert!(res.d_compliance_dh < 0.0 && res.d_compliance_db < 0.0);
        assert!(res.d_deflection_dh < 0.0 && res.d_deflection_db < 0.0);
        assert!(res.d_sf_dh > 0.0 && res.d_sf_db > 0.0);
        assert!(res.d_mass_dh > 0.0 && res.d_mass_db > 0.0);
    }

    eprintln!("[oracle_adjoint_01] max relative error vs central FD = {worst_rel_err:.3e}");
}

#[test]
fn oracle_adjoint_02_variable_section_beam_element_gradients() {
    let heights = vec![10.5, 9.8, 9.0, 8.2, 7.4, 6.6, 5.8, 5.0];
    let (c0, grads) = solve_variable_beam_compliance_gradients(80.0, 14.0, &heights, 40.0, 2100.0);
    assert!(c0 > 0.0);

    let eps = 1e-4;
    let mut max_err = 0.0_f64;
    for i in 0..heights.len() {
        let mut hp = heights.clone();
        hp[i] += eps;
        let mut hm = heights.clone();
        hm[i] -= eps;
        let (cp, _) = solve_variable_beam_compliance_gradients(80.0, 14.0, &hp, 40.0, 2100.0);
        let (cm, _) = solve_variable_beam_compliance_gradients(80.0, 14.0, &hm, 40.0, 2100.0);
        let fd = (cp - cm) / (2.0 * eps);
        let err = rel_err(grads[i], fd);
        max_err = max_err.max(err);
        assert!(
            err < 1e-5,
            "elem {i}: adjoint={:.8} vs fd={:.8} (err={err:.3e})",
            grads[i],
            fd
        );
    }
    // Root element carries highest bending moment => steepest negative compliance gradient
    assert!(grads[0].abs() > grads[heights.len() - 1].abs() * 5.0);
    eprintln!("[oracle_adjoint_02] variable-height max rel err = {max_err:.3e}");
}

#[test]
fn oracle_adjoint_03_model_gradients_across_sample_parts() {
    let samples = [
        ("bearing-block", sample_bearing_block_source(), 35.0_f32),
        ("cable-clip", sample_cable_clip_source(), 20.0_f32),
        ("geared-latch", sample_geared_latch_source(), 25.0_f32),
        ("servo-bracket", sample_servo_bracket_source(), 180.0_f32),
    ];

    for (label, src, load_n) in samples {
        let doc = parse_parts(src, None).expect("parse sample");
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build scene");
        let report = compute_model_gradients(&doc, &mesh, load_n);

        assert_eq!(report.gradients.len(), doc.params.len());
        assert!(report.baseline_sf > 0.0 && report.baseline_mass_g > 0.0);
        assert!(
            report.best_pareto_param.is_some(),
            "{label}: expected at least one ranked Pareto parameter"
        );

        // Verify sorted descending by sf_per_gram
        for w in report.gradients.windows(2) {
            assert!(
                w[0].sf_per_gram >= w[1].sf_per_gram - 1e-9,
                "{label}: gradients not sorted descending by sf_per_gram"
            );
        }

        // Verify finite JSON-safe outputs
        for g in &report.gradients {
            assert!(g.d_sf_dp.is_finite());
            assert!(g.d_mass_dp.is_finite());
            assert!(g.d_compliance_dp.is_finite());
            assert!(g.sf_per_gram.is_finite());
            assert!(g.suggested_delta.is_finite());
        }

        eprintln!(
            "[oracle_adjoint_03] {label}: best={:?}, top sf/g={:.3}, summary={}",
            report.best_pareto_param, report.gradients[0].sf_per_gram, report.summary
        );
    }

    // Bearing block specific physics check: thickening `wall` must beat `depth` in dSF/dMass
    let bb_doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let bb_mesh = build_scene_for_doc(&bb_doc, &BTreeMap::new(), 0.0).unwrap();
    let bb_rep = compute_model_gradients(&bb_doc, &bb_mesh, 45.0);
    let wall_g = bb_rep
        .gradients
        .iter()
        .find(|g| g.param_name == "wall")
        .unwrap();
    let depth_g = bb_rep
        .gradients
        .iter()
        .find(|g| g.param_name == "depth")
        .unwrap();
    assert!(wall_g.d_sf_dp > 0.0 && wall_g.d_mass_dp > 0.0);
    assert!(
        wall_g.sf_per_gram > depth_g.sf_per_gram,
        "bearing_block wall ({:.3} SF/g) must beat depth ({:.3} SF/g) on Pareto leverage",
        wall_g.sf_per_gram,
        depth_g.sf_per_gram
    );
}

// ============================================================================
// 2. Manufacturing-Aware SIMP Topology Optimization (`GIN-5848` Part B)
// ============================================================================

#[test]
fn oracle_topo_01_mbb_unrestricted_compliance_reduction_and_volume() {
    let cfg = TopoOptConfig {
        nx: 24,
        ny: 8,
        nz: 1,
        dx_mm: 2.0,
        vol_frac: 0.45,
        penal: 3.0,
        r_min: 1.5,
        max_iters: 45,
        mfg_filter: MfgFilter::None,
        anisotropy_z_ratio: 1.0,
        e_mpa: 2100.0,
        nu: 0.30,
        load_n: 35.0,
    };

    let rep = optimize_mbb_beam(&cfg);
    assert!(rep.passed, "unrestricted MBB SIMP failed: {rep:?}");
    assert!(
        (rep.achieved_vol_frac - cfg.vol_frac).abs() < 0.02,
        "volume fraction drift: got {:.4} vs target {:.4}",
        rep.achieved_vol_frac,
        cfg.vol_frac
    );
    assert!(
        rep.compliance_reduction_pct >= 25.0,
        "expected >= 25% compliance reduction, got {:.2}%",
        rep.compliance_reduction_pct
    );
    assert!(!rep.graded_infill.is_empty());
    assert!(!rep.recommended_rib_params.is_empty());

    eprintln!(
        "[oracle_topo_01] MBB None: reduction={:.2}%, vol={:.4}, iters={}",
        rep.compliance_reduction_pct, rep.achieved_vol_frac, rep.iterations
    );
}

#[test]
fn oracle_topo_02_mbb_print_overhang_45deg_zero_violations() {
    let cfg = TopoOptConfig {
        nx: 24,
        ny: 8,
        nz: 1,
        dx_mm: 2.0,
        vol_frac: 0.45,
        penal: 3.0,
        r_min: 1.5,
        max_iters: 50,
        mfg_filter: MfgFilter::PrintOverhang {
            max_angle_deg: 45.0,
        },
        anisotropy_z_ratio: 0.65,
        e_mpa: 2100.0,
        nu: 0.30,
        load_n: 35.0,
    };

    let rep = optimize_mbb_beam(&cfg);
    assert!(rep.passed, "45-deg overhang MBB SIMP failed");
    assert_eq!(
        rep.overhang_violation_pct, 0.0,
        "45° print overhang filter must yield 0.0% overhang violations"
    );
    assert!(
        (rep.achieved_vol_frac - cfg.vol_frac).abs() < 0.02,
        "volume fraction drift: {:.4}",
        rep.achieved_vol_frac
    );
    assert!(
        rep.compliance_reduction_pct >= 15.0,
        "overhang-constrained MBB must still beat uniform baseline by >= 15%, got {:.2}%",
        rep.compliance_reduction_pct
    );

    eprintln!(
        "[oracle_topo_02] MBB Overhang<=45°: reduction={:.2}%, vol={:.4}, overhang_viol={:.2}%",
        rep.compliance_reduction_pct, rep.achieved_vol_frac, rep.overhang_violation_pct
    );
}

#[test]
fn oracle_topo_03_cnc_3axis_zero_vertical_undercuts() {
    let cfg = TopoOptConfig {
        nx: 24,
        ny: 8,
        nz: 1,
        dx_mm: 2.0,
        vol_frac: 0.45,
        penal: 3.0,
        r_min: 1.5,
        max_iters: 50,
        mfg_filter: MfgFilter::CncThreeAxisTop,
        anisotropy_z_ratio: 1.0,
        e_mpa: 69_000.0,
        nu: 0.33,
        load_n: 120.0,
    };

    let rep = optimize_mbb_beam(&cfg);
    let undercuts = count_vertical_undercuts(&rep.density_grid, rep.nx, rep.ny, rep.nz);
    assert_eq!(
        undercuts, 0,
        "3-axis top-down CNC filter must eliminate all vertical undercuts"
    );
    assert_eq!(rep.overhang_violation_pct, 0.0);
    assert!(
        (rep.achieved_vol_frac - cfg.vol_frac).abs() < 0.02,
        "volume fraction drift: {:.4}",
        rep.achieved_vol_frac
    );
    assert!(
        rep.compliance_reduction_pct >= 15.0,
        "CNC top-down MBB must beat uniform baseline by >= 15%, got {:.2}%",
        rep.compliance_reduction_pct
    );

    // Also validate cantilever bracket + PartDoc optimization helper
    let cant = optimize_cantilever_bracket(&cfg);
    assert_eq!(
        count_vertical_undercuts(&cant.density_grid, cant.nx, cant.ny, cant.nz),
        0
    );
    assert!(cant.compliance_reduction_pct >= 15.0);

    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let part_rep = optimize_part_for_doc(
        &doc,
        &mesh,
        0.45,
        MfgFilter::PrintOverhang {
            max_angle_deg: 45.0,
        },
    );
    assert!(part_rep.passed);
    assert_eq!(part_rep.overhang_violation_pct, 0.0);
    assert!(part_rep.compliance_reduction_pct >= 15.0);

    eprintln!(
        "[oracle_topo_03] MBB CNC 3-axis: reduction={:.2}%, undercuts={undercuts}; cantilever reduction={:.2}%; bearing_block reduction={:.2}%",
        rep.compliance_reduction_pct,
        cant.compliance_reduction_pct,
        part_rep.compliance_reduction_pct
    );
}
