#![forbid(unsafe_code)]

//! Analytical ground-truth oracle test suite for Phase 5 Wave 1 (`GIN-5846` + `GIN-5847`):
//! 1. Toolpath-exact anisotropic H8 FEA (seam initiation, scarf seam recovery, spool override)
//! 2. Print thermal warpage (Timoshenko bimetallic curvature, ABS vs PLA, exact inverse pre-warp)
//! 3. Thermal softening (`Tg`), Findley/Norton creep & Basquin S-N cyclic fatigue
//! 4. Total-Lagrangian hyperelasticity (Neo-Hookean & Mooney–Rivlin + TPU 95A living hinge)
//! 5. 3D J2 elastoplasticity with radial return mapping & exact permanent unloading set
//! 6. Geometric-stiffness column buckling (Euler oracle) & Riks nonlinear snap-fit
//! 7. Hertzian contact & VDI 2230 Augmented-Lagrangian bolted flange preload/separation/slip

use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::{
    BedSurfaceKind, BoltedFlangeSpec, FilamentKind, HertzContactSpec, HertzGeometry,
    HyperelasticModel, LivingHingeSpec, MetricFastenerSize, NonlinearSnapSpec, PlasticMaterial,
    PrintOrientation, RoadVoxelKind, SpoolStrengthOverride, ThermalCreepFatigueConfig,
    ThermalPolymerKind, ToolpathFeaConfig, ToolpathField, WarpConfig, basquin_allowable_stress_mpa,
    basquin_cycles_to_failure, closed_form_uniaxial_cauchy, evaluate_hyperelastic_state,
    evaluate_thermal_creep_fatigue, is_stiffness_spd, j2_radial_return_3d,
    rotated_orthotropic_stiffness, simulate_print_warpage, solve_bolted_flange_contact,
    solve_column_buckling, solve_column_buckling_loaded, solve_hertzian_contact,
    solve_hyperelastic_stretch, solve_j2_elastoplastic_cycle, solve_nonlinear_snap_fit,
    solve_toolpath_exact_fea, solve_tpu_living_hinge, tg_stiffness_retention,
    timoshenko_bimetallic_curvature, voigt_strain_rotation_z,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn build_box_scene(l: f32, w: f32, h: f32) -> (parts_lang::PartDoc, parts_geom::SceneMesh) {
    let src = format!(
        "parts 1\nname = \"Oracle Box\"\nmaterial = \"PETG\"\npart body {{\n  box({l} mm, {w} mm, {h} mm)\n}}\n"
    );
    let doc = parse_parts(&src, None).expect("parse box");
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build box mesh");
    (doc, mesh)
}

// ============================================================================
// 1. Toolpath-Exact Anisotropic FEA
// ============================================================================

#[test]
fn oracle_01_toolpath_rotated_tensor_spd_and_orthogonality() {
    let props = FilamentKind::Petg.props();
    for deg in [0.0_f64, 30.0, 45.0, 90.0, 135.0] {
        let th = deg.to_radians();
        // Verify R(-theta) * R(theta) = I
        let r_pos = voigt_strain_rotation_z(th);
        let r_neg = voigt_strain_rotation_z(-th);
        for (i, r_neg_row) in r_neg.iter().enumerate() {
            for j in 0..6 {
                let prod: f64 = r_neg_row
                    .iter()
                    .zip(r_pos.iter())
                    .map(|(a, rp_row)| a * rp_row[j])
                    .sum();
                let expect = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (prod - expect).abs() < 1e-12,
                    "Voigt rotation inverse failed at deg={deg} ({i},{j}): {prod}"
                );
            }
        }
        for ori in [
            PrintOrientation::UprightZ,
            PrintOrientation::FlatOnSideX,
            PrintOrientation::FlatOnSideY,
        ] {
            for kind in [
                RoadVoxelKind::OuterPerimeter,
                RoadVoxelKind::InnerPerimeter,
                RoadVoxelKind::Infill,
                RoadVoxelKind::Bridge,
                RoadVoxelKind::Seam,
                RoadVoxelKind::ScarfSeam,
                RoadVoxelKind::SolidMetal,
            ] {
                let c = rotated_orthotropic_stiffness(props, ori, th, kind, 0.35);
                assert!(
                    is_stiffness_spd(&c),
                    "Rotated stiffness must be SPD for deg={deg}, ori={ori}, kind={kind:?}"
                );
            }
        }
    }

    // Verify 90° rotation swaps E_xx and E_yy stiffness entries exactly
    let c0 = rotated_orthotropic_stiffness(
        props,
        PrintOrientation::UprightZ,
        0.0,
        RoadVoxelKind::OuterPerimeter,
        1.0,
    );
    let c90 = rotated_orthotropic_stiffness(
        props,
        PrintOrientation::UprightZ,
        0.5 * PI,
        RoadVoxelKind::OuterPerimeter,
        1.0,
    );
    assert!((c0[0][0] - c90[1][1]).abs() < 1e-8);
    assert!((c0[1][1] - c90[0][0]).abs() < 1e-8);
    assert!(
        c0[0][0] > c0[1][1],
        "along-road stiffness must exceed transverse bead stiffness"
    );
}

#[test]
fn oracle_01_toolpath_seam_knockdown_scarf_recovery_and_spool_override() {
    // Cantilever arm: min-X clamped, max-X loaded downward => peak bending stress at root x = min_x!
    let (doc, mesh) = build_box_scene(48.0, 12.0, 8.0);
    let root_x = mesh.bounds.min.x + 1.5;
    let side_y = mesh.bounds.max.y;

    let field_solid = ToolpathField::synthesized_from_mesh(&mesh, 0.20, 0.40, None);
    let field_aligned_seam =
        ToolpathField::synthesized_from_mesh(&mesh, 0.20, 0.40, Some([root_x, side_y]));
    let field_scarf_seam = field_aligned_seam.clone().with_scarf_seams();

    let cfg = ToolpathFeaConfig {
        material: FilamentKind::Petg,
        orientation: PrintOrientation::UprightZ,
        load_n: 26.0,
        target_voxels_longest: 16,
        required_safety_factor: 1.5,
        spool_override: None,
    };

    let res_solid = solve_toolpath_exact_fea(&doc, &mesh, &field_solid, &cfg);
    let res_aligned = solve_toolpath_exact_fea(&doc, &mesh, &field_aligned_seam, &cfg);
    let res_scarf = solve_toolpath_exact_fea(&doc, &mesh, &field_scarf_seam, &cfg);

    println!(
        "Toolpath FEA solid  : peak_vm={:.2} MPa, xy_sf={:.2}, seam_sf={:.2}, worst={:?}, seam_init={}",
        res_solid.peak_von_mises_mpa,
        res_solid.xy_safety_factor,
        res_solid.seam_safety_factor,
        res_solid.worst_road_kind,
        res_solid.seam_initiation_detected
    );
    println!(
        "Toolpath FEA aligned: peak_vm={:.2} MPa, seam_s={:.2} MPa, xy_sf={:.2}, seam_sf={:.2}, worst={:?}, seam_init={}",
        res_aligned.peak_von_mises_mpa,
        res_aligned.peak_seam_stress_mpa,
        res_aligned.xy_safety_factor,
        res_aligned.seam_safety_factor,
        res_aligned.worst_road_kind,
        res_aligned.seam_initiation_detected
    );
    println!(
        "Toolpath FEA scarf  : peak_vm={:.2} MPa, seam_s={:.2} MPa, xy_sf={:.2}, seam_sf={:.2}, worst={:?}, seam_init={}",
        res_scarf.peak_von_mises_mpa,
        res_scarf.peak_seam_stress_mpa,
        res_scarf.xy_safety_factor,
        res_scarf.seam_safety_factor,
        res_scarf.worst_road_kind,
        res_scarf.seam_initiation_detected
    );

    assert!(res_solid.element_count > 50);
    assert_eq!(
        res_solid.per_vertex_stress.vertex_stress_01.len(),
        mesh.vertices.len()
    );
    assert!(!res_solid.seam_initiation_detected);
    assert_eq!(res_solid.worst_road_kind, RoadVoxelKind::OuterPerimeter);

    // Bridge & seam knockdown constants
    assert!((RoadVoxelKind::Bridge.modulus_factor(1.0) - 0.72).abs() < 1e-12);
    assert!((RoadVoxelKind::Bridge.strength_factor(1.0) - 0.68).abs() < 1e-12);
    assert!((RoadVoxelKind::Seam.strength_factor(1.0) - 0.58).abs() < 1e-12);
    assert!((RoadVoxelKind::ScarfSeam.strength_factor(1.0) - 0.86).abs() < 1e-12);

    // Aligned Z-seam drops seam safety factor sharply below solid perimeter
    assert!(res_aligned.peak_seam_stress_mpa > 1.0);
    assert!(
        res_aligned.seam_safety_factor < res_solid.seam_safety_factor * 0.80,
        "Aligned Z-seam must significantly reduce seam SF ({:.2} vs solid {:.2})",
        res_aligned.seam_safety_factor,
        res_solid.seam_safety_factor
    );
    assert!(
        res_aligned.seam_initiation_detected,
        "Aligned Z-seam at root must trigger seam_initiation_detected"
    );
    assert_eq!(res_aligned.worst_road_kind, RoadVoxelKind::Seam);

    // Scarf seam measurably restores seam safety factor over aligned Z-seam (~0.86 / 0.58 ≈ 1.48×)
    let scarf_gain = res_scarf.seam_safety_factor / res_aligned.seam_safety_factor;
    println!("Scarf seam SF recovery ratio: {scarf_gain:.3}x (theoretical ~1.48x)");
    assert!(
        scarf_gain > 1.35 && scarf_gain < 1.65,
        "Scarf seam should raise seam SF by ~1.48x over aligned seam (got {scarf_gain:.3}x)"
    );

    // Calibrated SpoolStrengthOverride scales safety factors linearly with measured coupon yield
    let base_props = FilamentKind::Petg.props();
    let scale = 1.25_f64;
    let cfg_calibrated = ToolpathFeaConfig {
        spool_override: Some(SpoolStrengthOverride {
            e_xy_mpa: base_props.e_xy_mpa,
            e_z_mpa: base_props.e_z_mpa,
            yield_xy_mpa: base_props.yield_xy_mpa * scale,
            yield_z_mpa: base_props.yield_z_mpa * scale,
            coupon_id: "PETG-LOT-2026-04".into(),
        }),
        ..cfg.clone()
    };
    let res_cal = solve_toolpath_exact_fea(&doc, &mesh, &field_aligned_seam, &cfg_calibrated);
    let xy_ratio = f64::from(res_cal.xy_safety_factor) / f64::from(res_aligned.xy_safety_factor);
    let z_ratio = f64::from(res_cal.z_safety_factor) / f64::from(res_aligned.z_safety_factor);
    let seam_ratio =
        f64::from(res_cal.seam_safety_factor) / f64::from(res_aligned.seam_safety_factor);
    assert!(
        (xy_ratio - scale).abs() < 1e-3
            && (z_ratio - scale).abs() < 1e-3
            && (seam_ratio - scale).abs() < 1e-3,
        "SpoolStrengthOverride must scale SFs linearly by {scale} (got xy={xy_ratio:.5}, z={z_ratio:.5}, seam={seam_ratio:.5})"
    );
    assert!(res_cal.provenance.contains("PETG-LOT-2026-04"));
}

// ============================================================================
// 2. Print Thermal Warpage & Inverse Pre-Warp Displacement Field
// ============================================================================

#[test]
fn oracle_02_timoshenko_curvature_abs_vs_pla_and_inverse_prewarp() {
    // 2a. Verify exact Timoshenko (1925) closed-form bimetallic curvature across (m, n)
    for &(de, h, m, n) in &[
        (0.0020_f64, 10.0_f64, 1.0_f64, 1.0_f64),
        (0.0045, 8.0, 0.5, 0.8),
        (0.0032, 12.0, 1.5, 1.25),
    ] {
        let k_sim = timoshenko_bimetallic_curvature(de, h, m, n);
        let k_exact = (6.0 * de * (1.0 + m).powi(2))
            / (h * (3.0 * (1.0 + m).powi(2) + (1.0 + m * n) * (m * m + 1.0 / (m * n))));
        let err_pct = ((k_sim - k_exact).abs() / k_exact) * 100.0;
        assert!(
            err_pct < 1e-9,
            "Timoshenko curvature err {err_pct}% must be < 2% (m={m}, n={n})"
        );
    }

    // 2b. 100 x 60 x 10 mm plate: open-chamber ABS exceeds 0.25 mm warp while PLA passes
    let (_, plate_mesh) = build_box_scene(100.0, 60.0, 10.0);

    let pla_rep = simulate_print_warpage(
        &plate_mesh,
        &WarpConfig {
            material: ThermalPolymerKind::Pla,
            chamber_temp_c: 25.0,
            bed_temp_c: 60.0,
            bed_surface: BedSurfaceKind::SmoothPei,
            layer_height_mm: 0.20,
            max_warp_mm: 0.25,
            layer_ratio_m: Some(1.0),
            modulus_ratio_n: Some(0.85),
        },
    );
    let abs_open = simulate_print_warpage(
        &plate_mesh,
        &WarpConfig {
            material: ThermalPolymerKind::Abs,
            chamber_temp_c: 25.0,
            bed_temp_c: 100.0,
            bed_surface: BedSurfaceKind::SmoothPei,
            layer_height_mm: 0.20,
            max_warp_mm: 0.25,
            layer_ratio_m: Some(1.0),
            modulus_ratio_n: Some(0.85),
        },
    );
    let abs_heated = simulate_print_warpage(
        &plate_mesh,
        &WarpConfig {
            material: ThermalPolymerKind::Abs,
            chamber_temp_c: 70.0,
            bed_temp_c: 100.0,
            bed_surface: BedSurfaceKind::SmoothPei,
            layer_height_mm: 0.20,
            max_warp_mm: 0.25,
            layer_ratio_m: Some(1.0),
            modulus_ratio_n: Some(0.85),
        },
    );

    println!("PLA open   : {}", pla_rep.summary);
    println!("ABS open   : {}", abs_open.summary);
    println!("ABS heated : {}", abs_heated.summary);

    // Check report curvature against exact Timoshenko formula (< 2%)
    let k_ref = timoshenko_bimetallic_curvature(abs_open.effective_delta_strain, 10.0, 1.0, 0.85);
    let k_err_pct = ((abs_open.curvature_per_mm - k_ref).abs() / k_ref) * 100.0;
    assert!(k_err_pct < 2.0, "Warp curvature mismatch {k_err_pct:.4}%");

    assert!(
        pla_rep.warp_passed && pla_rep.max_corner_lift_mm <= 0.25,
        "PLA must pass 0.25 mm warp limit (got {:.3} mm)",
        pla_rep.max_corner_lift_mm
    );
    assert!(
        !abs_open.warp_passed && abs_open.max_corner_lift_mm > 0.25,
        "Open-chamber ABS must exceed 0.25 mm warp limit (got {:.3} mm)",
        abs_open.max_corner_lift_mm
    );
    assert!(
        !abs_open.peel_risk_corners.is_empty(),
        "Open-chamber ABS must flag footprint corners needing mouse ears / brims"
    );
    assert!(
        abs_heated.max_corner_lift_mm < abs_open.max_corner_lift_mm * 0.55,
        "Heated chamber (70°C) must dramatically reduce ABS corner curl"
    );

    // 2c. Inverse pre-warp field cancels predicted thermal displacement to < 1e-4 mm
    assert!(!abs_open.inverse_prewarp_field.is_empty());
    let mut max_residual = 0.0_f32;
    for node in &abs_open.inverse_prewarp_field {
        let w = abs_open.predicted_warp_at(node.pos_xy);
        let rx = (w[0] + node.dx_comp_mm).abs();
        let ry = (w[1] + node.dy_comp_mm).abs();
        let rz = (w[2] + node.dz_comp_mm).abs();
        max_residual = max_residual.max(rx).max(ry).max(rz);
    }
    println!("Inverse pre-warp max residual |w + w_comp|: {max_residual:.2e} mm");
    assert!(
        max_residual < 1e-4,
        "Inverse pre-warp must cancel predicted curl within < 1e-4 mm (got {max_residual:.3e})"
    );
}

// ============================================================================
// 3. Thermal Softening (`Tg`), Creep & Basquin S-N Cyclic Fatigue
// ============================================================================

#[test]
fn oracle_03_tg_softening_creep_and_basquin_sn_fatigue() {
    // 3a. Parked-car 65°C thermal guard: PLA (<25% stiffness, FAILS) vs PETG & ASA (PASS)
    let parked_car_base = ThermalCreepFatigueConfig {
        material: ThermalPolymerKind::Pla,
        ambient_c: 65.0,
        duration_hours: 48.0,
        cyclic_stress_amplitude_mpa: 12.0,
        mean_stress_mpa: 0.0,
        target_cycles: 50_000,
        required_safety_factor: 1.5,
        max_creep_multiplier: 2.0,
        min_stiffness_retention: 0.70,
    };

    let pla_car = evaluate_thermal_creep_fatigue(&parked_car_base);
    let petg_car = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        material: ThermalPolymerKind::Petg,
        ..parked_car_base
    });
    let asa_car = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        material: ThermalPolymerKind::Asa,
        ..parked_car_base
    });
    let pa12_car = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        material: ThermalPolymerKind::Pa12Cf,
        ..parked_car_base
    });
    let tpu_room = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        material: ThermalPolymerKind::Tpu95A,
        ambient_c: 25.0,
        cyclic_stress_amplitude_mpa: 4.0,
        ..parked_car_base
    });

    println!("PLA  @ 65°C: {}", pla_car.summary);
    println!("PETG @ 65°C: {}", petg_car.summary);
    println!("ASA  @ 65°C: {}", asa_car.summary);
    println!("PA12 @ 65°C: {}", pa12_car.summary);
    println!("TPU  @ 25°C: {}", tpu_room.summary);

    assert!(
        pla_car.stiffness_retention < 0.25,
        "PLA at 65°C (> Tg=60°C) must drop below 25% stiffness (got {:.1}%)",
        pla_car.stiffness_retention * 100.0
    );
    assert!(!pla_car.tg_guard_passed && !pla_car.passed);
    assert!(petg_car.tg_guard_passed && petg_car.stiffness_retention > 0.90 && petg_car.passed);
    assert!(asa_car.tg_guard_passed && asa_car.stiffness_retention > 0.99 && asa_car.passed);
    assert!(pa12_car.tg_guard_passed && pa12_car.passed);
    assert_eq!(tpu_room.tg_c, -30.0);
    assert!(tpu_room.tg_guard_passed && tpu_room.passed);
    assert!(tg_stiffness_retention(ThermalPolymerKind::Tpu95A, 25.0) > 0.95);

    // 3b. Basquin S-N equation σ_a = σ_f' * (2N)^b exact round-trip & 50,000-cycle fatigue check
    let tp = ThermalPolymerKind::Petg.thermal_props();
    let allow_50k =
        basquin_allowable_stress_mpa(50_000, tp.fatigue_sigma_f_prime_mpa, tp.fatigue_b);
    let nf_roundtrip =
        basquin_cycles_to_failure(allow_50k, tp.fatigue_sigma_f_prime_mpa, tp.fatigue_b);
    assert!(
        ((nf_roundtrip - 50_000.0).abs() / 50_000.0) < 1e-9,
        "Basquin S-N inverse round-trip failed: {nf_roundtrip}"
    );

    // Verify high cyclic stress fails 50k target while moderate cyclic stress passes
    let fatigue_fail = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        material: ThermalPolymerKind::Petg,
        ambient_c: 25.0,
        duration_hours: 100.0,
        cyclic_stress_amplitude_mpa: (allow_50k * 1.15) as f32,
        mean_stress_mpa: 0.0,
        target_cycles: 50_000,
        required_safety_factor: 1.5,
        max_creep_multiplier: 2.0,
        min_stiffness_retention: 0.70,
    });
    assert!(!fatigue_fail.fatigue_passed && fatigue_fail.fatigue_cycles_to_failure < 50_000.0);

    // Verify Findley/Norton creep grows monotonically with duration
    let creep_short = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        duration_hours: 1.0,
        ambient_c: 25.0,
        material: ThermalPolymerKind::Petg,
        ..parked_car_base
    });
    let creep_long = evaluate_thermal_creep_fatigue(&ThermalCreepFatigueConfig {
        duration_hours: 10_000.0,
        ambient_c: 25.0,
        material: ThermalPolymerKind::Petg,
        ..parked_car_base
    });
    assert!(creep_long.creep_deflection_multiplier > creep_short.creep_deflection_multiplier);
}

// ============================================================================
// 4. Total-Lagrangian Hyperelasticity (Neo-Hookean & Mooney–Rivlin + TPU Hinge)
// ============================================================================

#[test]
fn oracle_04_hyperelastic_closed_form_tangent_and_tpu_living_hinge() {
    // 4a. Verify exact consistent Lagrangian tangent ℂ = 2 ∂S/∂C against central finite differences
    //     under general large shear + biaxial stretch deformation gradient F!
    let f_gen = [[1.35, 0.22, -0.08], [0.11, 0.88, 0.15], [-0.05, 0.09, 0.92]];
    for model in [
        HyperelasticModel::NeoHookean {
            c10_mpa: 3.2,
            d1_inv_mpa: 1200.0,
        },
        HyperelasticModel::MooneyRivlin {
            c10_mpa: 2.5,
            c01_mpa: 0.85,
            d1_inv_mpa: 1500.0,
        },
    ] {
        let st0 = evaluate_hyperelastic_state(model, f_gen);
        // Verify C_tan symmetry and exact directional derivative dS = 0.5 * C_tan : dC
        for i in 0..6 {
            for j in 0..6 {
                assert!(
                    (st0.tangent_6x6[i][j] - st0.tangent_6x6[j][i]).abs() < 1e-8,
                    "Consistent tangent must be symmetric"
                );
            }
        }
        // Perturb F along arbitrary direction dF, compute dC = dF^T F + F^T dF, check dS vs 0.5 * C_tan : dC
        let df = [
            [0.03, -0.02, 0.01],
            [0.02, -0.04, 0.015],
            [-0.01, 0.02, 0.025],
        ];
        let eps = 1e-6;
        let mut f_p = f_gen;
        let mut f_m = f_gen;
        for a in 0..3 {
            for b in 0..3 {
                f_p[a][b] += eps * df[a][b];
                f_m[a][b] -= eps * df[a][b];
            }
        }
        let st_p = evaluate_hyperelastic_state(model, f_p);
        let st_m = evaluate_hyperelastic_state(model, f_m);
        let mut dc_v = [0.0f64; 6];
        let mut ds_fd = [0.0f64; 6];
        const VOIGT: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (1, 2), (0, 2), (0, 1)];
        for (p, &(a, b)) in VOIGT.iter().enumerate() {
            let dc_ab = (st_p.c[a][b] - st_m.c[a][b]) / (2.0 * eps);
            dc_v[p] = if a == b { dc_ab } else { 2.0 * dc_ab };
            ds_fd[p] = (st_p.pk2_stress[a][b] - st_m.pk2_stress[a][b]) / (2.0 * eps);
        }
        for p in 0..6 {
            let ds_an: f64 = 0.5 * (0..6).map(|q| st0.tangent_6x6[p][q] * dc_v[q]).sum::<f64>();
            let err = (ds_an - ds_fd[p]).abs() / (1.0 + ds_fd[p].abs());
            assert!(
                err < 1e-6,
                "Consistent tangent derivative mismatch at Voigt {p}: an={ds_an}, fd={}, err={err:.2e}",
                ds_fd[p]
            );
        }
    }

    // 4b. Uniaxial tension & compression across λ ∈ [0.5, 2.5]: < 1e-4 relative error vs exact closed form!
    let models = [
        (
            "NeoHookean_ExactIncompressible",
            HyperelasticModel::NeoHookean {
                c10_mpa: 4.0,
                d1_inv_mpa: 0.0,
            },
        ),
        (
            "NeoHookean",
            HyperelasticModel::NeoHookean {
                c10_mpa: 4.0,
                d1_inv_mpa: 2.0e6,
            },
        ),
        ("MooneyRivlin_TPU95A", HyperelasticModel::tpu_95a()),
        ("MooneyRivlin_TPU85A", HyperelasticModel::tpu_85a()),
        (
            "MooneyRivlin_Silicone60A",
            HyperelasticModel::silicone_60a(),
        ),
    ];

    let stretches = [0.5, 0.75, 1.25, 1.75, 2.5];
    let mut worst_rel_err = 0.0_f64;

    for (name, model) in models {
        for &lam in &stretches {
            let rep = solve_hyperelastic_stretch(model, lam, 12);
            let exact = closed_form_uniaxial_cauchy(model, lam);
            assert!(rep.converged, "{name} at λ={lam} failed to converge");
            worst_rel_err = worst_rel_err.max(rep.relative_error);
            assert!(
                rep.relative_error < 1e-4,
                "{name} at λ={lam}: sim={:.6} exact={:.6} rel_err={:.3e} >= 1e-4",
                rep.final_cauchy_11_mpa,
                exact,
                rep.relative_error
            );
        }
    }
    println!("Hyperelastic worst uniaxial rel error across λ∈[0.5, 2.5]: {worst_rel_err:.2e}");

    // 4c. TPU 95A living hinge bent 90° solves cleanly & passes strain limit
    let hinge = solve_tpu_living_hinge(&LivingHingeSpec {
        hinge_length_mm: 6.0,
        width_mm: 20.0,
        thickness_mm: 1.4,
        bend_angle_deg: 90.0,
        model: HyperelasticModel::tpu_95a(),
        allowable_strain_pct: 50.0,
    });
    println!(
        "TPU 95A 90° living hinge: R={:.2} mm, λ_max={:.3}, strain={:.1}%, σ_peak={:.2} MPa, M={:.2} N·mm, passed={}",
        hinge.bend_radius_mm,
        hinge.max_tensile_stretch,
        hinge.max_engineering_strain_pct,
        hinge.peak_cauchy_stress_mpa,
        hinge.bending_moment_nmm,
        hinge.passed
    );
    assert!(hinge.converged && hinge.passed);
    assert!(hinge.max_tensile_stretch > 1.15 && hinge.max_compressive_stretch < 0.85);
    assert!(hinge.bending_moment_nmm > 0.0 && hinge.peak_cauchy_stress_mpa > 1.0);
}

// ============================================================================
// 5. J2 Elastoplasticity with Exact Radial Return Mapping
// ============================================================================

#[test]
fn oracle_05_j2_elastoplasticity_exact_slopes_and_unloading_set() {
    let materials = [
        ("Al6061-T6", PlasticMaterial::al6061_t6(), 0.012_f64),
        ("Al5052-H32", PlasticMaterial::al5052_h32(), 0.010_f64),
        ("Steel1018", PlasticMaterial::steel_1018(), 0.008_f64),
        ("PETG", PlasticMaterial::petg(), 0.045_f64),
        ("PA12-CF", PlasticMaterial::pa12_cf(), 0.025_f64),
    ];

    for (name, mat, peak_eps) in materials {
        let rep = solve_j2_elastoplastic_cycle(mat, peak_eps, 30);
        let elastic_err = (rep.elastic_slope_mpa - mat.e_mpa).abs() / mat.e_mpa;
        let expected_tangent =
            (mat.e_mpa * mat.hardening_h_mpa) / (mat.e_mpa + mat.hardening_h_mpa);
        let tangent_err = (rep.tangent_slope_mpa - expected_tangent).abs() / expected_tangent;
        let set_err = (rep.permanent_plastic_set - rep.analytical_plastic_set).abs();

        println!(
            "J2 {name:<10}: E_err={elastic_err:.2e}, Et_err={tangent_err:.2e}, set={:.6} (ref {:.6}, err={set_err:.2e})",
            rep.permanent_plastic_set, rep.analytical_plastic_set
        );

        assert!(rep.yielded, "{name} should yield at peak strain {peak_eps}");
        assert!(
            elastic_err < 1e-5,
            "{name} elastic slope error {elastic_err:.2e}"
        );
        assert!(
            tangent_err < 1e-5,
            "{name} tangent slope error {tangent_err:.2e}"
        );
        assert!(
            set_err < 1e-5,
            "{name} permanent plastic set error {set_err:.2e}"
        );
        assert!((rep.permanent_plastic_set - rep.eq_plastic_strain).abs() < 1e-5);
    }

    // Purely elastic cycle below σ_y / E produces zero permanent plastic set
    let al = PlasticMaterial::al6061_t6();
    let elastic_only = solve_j2_elastoplastic_cycle(al, 0.5 * al.yield_mpa / al.e_mpa, 12);
    assert!(!elastic_only.yielded);
    assert!(elastic_only.permanent_plastic_set.abs() < 1e-10);

    // Direct 3D shear radial return verification: q_trial = sqrt(3) * G * γ, Δγ = (q_trial - σ_y)/(3G + H)
    let g = al.shear_modulus_mpa();
    let gamma = 0.02;
    let step = j2_radial_return_3d(al, &Default::default(), [0.0, 0.0, 0.0, 0.0, 0.0, gamma]);
    let q_trial_exact = 3.0_f64.sqrt() * g * gamma;
    let dgamma_exact = (q_trial_exact - al.yield_mpa) / (3.0 * g + al.hardening_h_mpa);
    assert!((step.trial_von_mises_mpa - q_trial_exact).abs() < 1e-9);
    assert!((step.delta_gamma - dgamma_exact).abs() < 1e-10);
}

// ============================================================================
// 6. Buckling Eigenproblem (Euler Oracle) & Nonlinear Riks Snap-Fit
// ============================================================================

#[test]
fn oracle_06_column_buckling_euler_and_riks_nonlinear_snap_fit() {
    // 6a. Exact Euler buckling P_cr = π² E I / (K L)² across pinned-pinned, fixed-free, fixed-fixed, fixed-pinned
    let l = 120.0_f64;
    let w = 15.0_f64;
    let t = 3.0_f64;
    let e = 2100.0_f64; // PETG thin rib
    let i_min = (w * t.powi(3)) / 12.0;

    for &(label, k_eff) in &[
        ("Pinned-Pinned", 1.0_f64),
        ("Fixed-Free", 2.0_f64),
        ("Fixed-Fixed", 0.5_f64),
        ("Fixed-Pinned", 0.7_f64),
    ] {
        let rep = solve_column_buckling(l, w, t, e, k_eff);
        let euler = (PI * PI * e * i_min) / (k_eff * l).powi(2);
        println!(
            "Buckling {label:<14} (K={k_eff}): FE={:.4} N, Euler={:.4} N, err={:.4}%, iters={}",
            rep.critical_load_n, euler, rep.error_pct, rep.iterations
        );
        assert!(
            rep.error_pct < 2.0,
            "{label} buckling error {:.4}% >= 2.0%",
            rep.error_pct
        );
        assert!((rep.analytical_euler_n - euler).abs() < 1e-9);
    }

    let loaded = solve_column_buckling_loaded(l, w, t, e, 1.0, 20.0);
    assert!(
        (loaded.safety_factor - loaded.critical_load_n / 20.0).abs() < 1e-9,
        "Loaded buckling safety_factor must equal P_cr / P_applied"
    );

    // 6b. Nonlinear Riks snap-fit: captures insertion peak, snap-through drop, retention, and 100-cycle J2 set
    let good_snap = solve_nonlinear_snap_fit(&NonlinearSnapSpec {
        beam_length_mm: 20.0,
        width_mm: 10.0,
        base_thickness_mm: 2.0,
        tip_thickness_mm: 1.2,
        undercut_mm: 1.5,
        lead_angle_deg: 28.0,
        return_angle_deg: 65.0,
        friction_mu: 0.18,
        material: PlasticMaterial::petg(),
        cycles: 100,
    });
    let overstressed_snap = solve_nonlinear_snap_fit(&NonlinearSnapSpec {
        beam_length_mm: 11.0,
        width_mm: 10.0,
        base_thickness_mm: 3.0,
        tip_thickness_mm: 2.2,
        undercut_mm: 2.5,
        lead_angle_deg: 32.0,
        return_angle_deg: 65.0,
        friction_mu: 0.20,
        material: PlasticMaterial::petg(),
        cycles: 100,
    });

    println!(
        "Good snap (100 cyc) : peak_ins={:.2} N, min_snap={:.2} N, drop={:.2} N, retain={:.2} N, set={:.4} mm, passed={}",
        good_snap.peak_insertion_force_n,
        good_snap.min_snap_through_force_n,
        good_snap.snap_through_drop_n,
        good_snap.pullout_retention_force_n,
        good_snap.permanent_set_mm,
        good_snap.passed
    );
    println!(
        "Yielded snap (100c) : peak_ins={:.2} N, strain={:.2}%, eq_p={:.4}, set={:.4} mm, passed={}",
        overstressed_snap.peak_insertion_force_n,
        overstressed_snap.max_root_strain_pct,
        overstressed_snap.equivalent_plastic_strain,
        overstressed_snap.permanent_set_mm,
        overstressed_snap.passed
    );

    assert!(good_snap.riks_curve.len() >= 15);
    assert!(good_snap.peak_insertion_force_n > 0.0);
    assert!(
        good_snap.snap_through_detected
            && good_snap.snap_through_drop_n > good_snap.peak_insertion_force_n
    );
    assert!(good_snap.pullout_retention_force_n > good_snap.peak_insertion_force_n);
    assert!(good_snap.passed);

    assert!(
        overstressed_snap.equivalent_plastic_strain > 0.0
            && overstressed_snap.permanent_set_mm > 0.05,
        "Overstressed snap-fit must accumulate permanent J2 plastic set over 100 cycles"
    );
    assert!(!overstressed_snap.passed);
}

// ============================================================================
// 7. Hertzian Contact & VDI 2230 Augmented-Lagrangian Bolted Flange Contact
// ============================================================================

#[test]
fn oracle_07_hertzian_contact_and_bolted_flange_vdi2230() {
    // 7a. Sphere-on-plane Hertzian contact (< 0.5% vs exact closed form)
    let f_sp = 250.0_f64;
    let r_sp = 6.0_f64;
    let e_steel = 210_000.0_f64;
    let nu_steel = 0.30_f64;
    let sp = solve_hertzian_contact(&HertzContactSpec {
        geometry: HertzGeometry::SphereOnPlane { radius_mm: r_sp },
        normal_load_n: f_sp,
        e1_mpa: e_steel,
        nu1: nu_steel,
        e2_mpa: e_steel,
        nu2: nu_steel,
        allowable_pressure_mpa: Some(4_000.0),
    });

    let e_star_ref = 1.0 / (2.0 * (1.0 - nu_steel * nu_steel) / e_steel);
    let a_ref = ((3.0 * f_sp * r_sp) / (4.0 * e_star_ref)).cbrt();
    let p0_ref = (3.0 * f_sp) / (2.0 * PI * a_ref * a_ref);
    let delta_ref = (a_ref * a_ref) / r_sp;

    assert!(((sp.contact_half_width_mm - a_ref).abs() / a_ref) * 100.0 < 0.5);
    assert!(((sp.peak_pressure_mpa - p0_ref).abs() / p0_ref) * 100.0 < 0.5);
    assert!(((sp.indentation_mm - delta_ref).abs() / delta_ref) * 100.0 < 0.5);
    assert!((sp.max_subsurface_shear_mpa - 0.30 * sp.peak_pressure_mpa).abs() < 1e-9);

    // 7b. Cylinder-in-bore (BorePin) Hertzian contact (< 0.5% vs exact closed form)
    let f_pin = 800.0_f64;
    let r_pin = 4.0_f64;
    let r_bore = 4.05_f64;
    let l_pin = 12.0_f64;
    let bp = solve_hertzian_contact(&HertzContactSpec {
        geometry: HertzGeometry::BorePin {
            pin_radius_mm: r_pin,
            bore_radius_mm: r_bore,
            length_mm: l_pin,
        },
        normal_load_n: f_pin,
        e1_mpa: 205_000.0,
        nu1: 0.29,
        e2_mpa: 69_000.0,
        nu2: 0.33,
        allowable_pressure_mpa: Some(250.0),
    });
    let e_star_bp =
        1.0 / ((1.0 - 0.29_f64.powi(2)) / 205_000.0 + (1.0 - 0.33_f64.powi(2)) / 69_000.0);
    let r_star_bp = (r_pin * r_bore) / (r_bore - r_pin);
    let a_bp_ref = ((4.0 * f_pin * r_star_bp) / (PI * l_pin * e_star_bp)).sqrt();
    let p0_bp_ref = (2.0 * f_pin) / (PI * a_bp_ref * l_pin);
    assert!(((bp.contact_half_width_mm - a_bp_ref).abs() / a_bp_ref) * 100.0 < 0.5);
    assert!(((bp.peak_pressure_mpa - p0_bp_ref).abs() / p0_bp_ref) * 100.0 < 0.5);
    assert!((bp.max_subsurface_shear_mpa - 0.30 * bp.peak_pressure_mpa).abs() < 1e-9);

    // 7c. VDI 2230 + Augmented-Lagrangian bolted flange: exact separation load F_sep = F_i / (1 - C) < 1%
    let base_flange = BoltedFlangeSpec {
        fastener: MetricFastenerSize::M6,
        bolt_count: 4,
        torque_nm: 8.4,
        k_nut: 0.20,
        bolt_e_mpa: 205_000.0,
        bolt_proof_strength_mpa: 600.0,
        member_e_mpa: 69_000.0,
        grip_length_mm: 16.0,
        bolt_circle_diameter_mm: 60.0,
        flange_inner_diameter_mm: 36.0,
        flange_outer_diameter_mm: 84.0,
        gasket_thickness_mm: 0.0,
        gasket_e_mpa: 0.0,
        interface_friction_mu: 0.20,
        external_tensile_n: 8_000.0,
        external_shear_n: 2_000.0,
        external_moment_nm: 0.0,
        required_slip_sf: 1.5,
    };

    let rep_ok = solve_bolted_flange_contact(&base_flange);
    let f_i_ref = (base_flange.torque_nm * 1000.0) / (base_flange.k_nut * 6.0);
    let f_sep_per_bolt_ref = f_i_ref / (1.0 - rep_ok.stiffness_ratio_c);
    let sep_err_pct = ((rep_ok.separation_load_per_bolt_n - f_sep_per_bolt_ref).abs()
        / f_sep_per_bolt_ref)
        * 100.0;

    println!("{}", rep_ok.summary);
    println!(
        "Bolted flange VDI separation check: AL={:.2} N/bolt vs VDI={:.2} N/bolt (err={sep_err_pct:.5}%)",
        rep_ok.separation_load_per_bolt_n, f_sep_per_bolt_ref
    );

    assert!((rep_ok.preload_per_bolt_n - f_i_ref).abs() < 1e-6);
    assert!(
        sep_err_pct < 1.0,
        "AL separation load must match VDI 2230 F_i/(1-C) within < 1% (got {sep_err_pct:.4}%)"
    );
    assert!(rep_ok.passed && !rep_ok.flange_separates && rep_ok.gasket_min_pressure_mpa > 0.0);

    // Loading above F_sep separates the flange
    let rep_sep = solve_bolted_flange_contact(&BoltedFlangeSpec {
        external_tensile_n: rep_ok.separation_load_n * 1.05,
        ..base_flange
    });
    assert!(rep_sep.flange_separates && !rep_sep.passed);
    assert!(rep_sep.gasket_min_pressure_mpa <= 1e-6);

    // High transverse shear triggers slip failure (`slip_safety_factor < 1.5`)
    let rep_slip = solve_bolted_flange_contact(&BoltedFlangeSpec {
        external_shear_n: 6_000.0,
        ..base_flange
    });
    assert!(
        !rep_slip.flange_separates && rep_slip.slip_safety_factor < 1.5 && !rep_slip.passed,
        "High shear load must trigger slip failure (slip SF = {:.2})",
        rep_slip.slip_safety_factor
    );

    // External overturning moment causes asymmetric gasket pressure (max > min)
    let rep_moment = solve_bolted_flange_contact(&BoltedFlangeSpec {
        external_moment_nm: 350.0,
        ..base_flange
    });
    assert!(
        rep_moment.gasket_max_pressure_mpa > rep_moment.gasket_min_pressure_mpa * 1.15,
        "Overturning moment must create asymmetric contact pressure distribution"
    );

    // Verify compliant gasket lowers joint member stiffness k_m and shifts C upward
    let rep_gasket = solve_bolted_flange_contact(&BoltedFlangeSpec {
        gasket_thickness_mm: 1.5,
        gasket_e_mpa: 250.0,
        ..base_flange
    });
    assert!(rep_gasket.member_stiffness_n_per_mm < rep_ok.member_stiffness_n_per_mm);
    assert!(rep_gasket.stiffness_ratio_c > rep_ok.stiffness_ratio_c);

    // Verify full M2..M12 ISO metric fastener table monotonicity
    let sizes = [
        MetricFastenerSize::M2,
        MetricFastenerSize::M2_5,
        MetricFastenerSize::M3,
        MetricFastenerSize::M4,
        MetricFastenerSize::M5,
        MetricFastenerSize::M6,
        MetricFastenerSize::M8,
        MetricFastenerSize::M10,
        MetricFastenerSize::M12,
    ];
    for pair in sizes.windows(2) {
        assert!(pair[1].nominal_diameter_mm() > pair[0].nominal_diameter_mm());
        assert!(pair[1].tensile_stress_area_mm2() > pair[0].tensile_stress_area_mm2());
    }

    // Verify SphereOnSphere and CylinderOnCylinder Hertzian variants
    let ss = solve_hertzian_contact(&HertzContactSpec {
        geometry: HertzGeometry::SphereOnSphere {
            r1_mm: 10.0,
            r2_mm: 15.0,
        },
        normal_load_n: 300.0,
        e1_mpa: e_steel,
        nu1: nu_steel,
        e2_mpa: e_steel,
        nu2: nu_steel,
        allowable_pressure_mpa: None,
    });
    let r_ss = 1.0 / (1.0 / 10.0 + 1.0 / 15.0);
    let a_ss_ref = ((3.0 * 300.0 * r_ss) / (4.0 * e_star_ref)).cbrt();
    assert!(((ss.contact_half_width_mm - a_ss_ref).abs() / a_ss_ref) * 100.0 < 0.5);

    let cc = solve_hertzian_contact(&HertzContactSpec {
        geometry: HertzGeometry::CylinderOnCylinder {
            r1_mm: 8.0,
            r2_mm: 12.0,
            length_mm: 20.0,
        },
        normal_load_n: 600.0,
        e1_mpa: e_steel,
        nu1: nu_steel,
        e2_mpa: e_steel,
        nu2: nu_steel,
        allowable_pressure_mpa: None,
    });
    let r_cc = 1.0 / (1.0 / 8.0 + 1.0 / 12.0);
    let a_cc_ref = ((4.0 * 600.0 * r_cc) / (PI * 20.0 * e_star_ref)).sqrt();
    assert!(((cc.contact_half_width_mm - a_cc_ref).abs() / a_cc_ref) * 100.0 < 0.5);
}

#[test]
fn oracle_08_active_cooling_depth_and_peel_stress_pass_gate() {
    // 1. 42 mm tall PA12-CF actuator-pod enclosure: active cooling boundary layer (`h_eff = 10 mm`)
    // keeps interfacial peel stress realistic (< 2.0 MPa, NOT 109 MPa!) and passes Smooth PEI.
    let pod_mesh = parts_geom::build_actuator_pod(&parts_geom::ActuatorPodParams::default());
    let pod_warp = simulate_print_warpage(
        &pod_mesh,
        &WarpConfig {
            material: ThermalPolymerKind::Pa12Cf,
            chamber_temp_c: 48.0,
            bed_temp_c: 95.0,
            bed_surface: BedSurfaceKind::SmoothPei,
            layer_height_mm: 0.20,
            max_warp_mm: 0.25,
            layer_ratio_m: None,
            modulus_ratio_n: None,
        },
    );
    println!("Actuator Pod PA12-CF warp: {}", pod_warp.summary);
    assert!(
        pod_warp.peak_peel_stress_mpa < 2.0,
        "42 mm PA12-CF peel stress must be < 2.0 MPa (got {:.2} MPa)",
        pod_warp.peak_peel_stress_mpa
    );
    assert!(
        pod_warp.peak_peel_stress_mpa <= pod_warp.bed_adhesion_mpa,
        "PA12-CF on Smooth PEI should stay within adhesion ({:.2} vs {:.2} MPa)",
        pod_warp.peak_peel_stress_mpa,
        pod_warp.bed_adhesion_mpa
    );
    assert!(
        pod_warp.max_corner_lift_mm <= 0.25 && pod_warp.warp_passed,
        "Actuator Pod PA12-CF must pass warp gate cleanly: {}",
        pod_warp.summary
    );

    // 2. Peel-stress pass gate: even with a huge `max_warp_mm = 5.0` lift allowance, a print whose
    // corner peel stress exceeds bed adhesion MUST fail `warp_passed`!
    let (_, plate_mesh) = build_box_scene(100.0, 60.0, 10.0);
    let abs_peel_fail = simulate_print_warpage(
        &plate_mesh,
        &WarpConfig {
            material: ThermalPolymerKind::Abs,
            chamber_temp_c: 25.0,
            bed_temp_c: 100.0,
            bed_surface: BedSurfaceKind::GlassWithAdhesive,
            layer_height_mm: 0.20,
            max_warp_mm: 5.0, // Lift passes easily (1.14 <= 5.0), peel fails (3.51 > 1.15)
            layer_ratio_m: Some(1.0),
            modulus_ratio_n: Some(0.85),
        },
    );
    assert!(abs_peel_fail.max_corner_lift_mm < 5.0);
    assert!(abs_peel_fail.peak_peel_stress_mpa > abs_peel_fail.bed_adhesion_mpa);
    assert!(
        !abs_peel_fail.warp_passed,
        "print exceeding bed adhesion peel stress must NEVER falsely report PASS"
    );
}
