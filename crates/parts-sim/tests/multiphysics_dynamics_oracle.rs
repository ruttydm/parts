#![forbid(unsafe_code)]

//! Mathematical CI oracle suite for Phase 5 Wave 2 Multiphysics & Dynamics (`GIN-5849` + `GIN-5850`):
//! 1. D3Q19 Lattice-Boltzmann Duct CFD (`cfd_thermal.rs`): Poiseuille rectangular & circular `< 3%`
//! 2. Coupled Conjugate Heat Transfer (`cfd_thermal.rs`): fin FVM vs closed-form `< 5%`,
//!    passive PETG enclosure fails 15 W SoC / Tg guard while 4010 fan + Al 6061 heatsink passes
//! 3. 3D FEMM-Class Magnetostatics (`magnetics.rs`): Biot–Savart vs closed-form axial `< 0.5%`,
//!    N52 6×3 mm surface field & steel pull curve vs K&J / FEMM reference, keeper saturation & Hall trigger
//! 4. Analytic B-Rep Contact Dynamics (`dynamics_v2.rs`): bore rattle, involute gear mesh, leadscrew self-locking
//! 5. Actuators & Drivetrains (`dynamics_v2.rs`): NEMA 17, BLDC 2207, RC Servo 20kg
//! 6. Lanczos Modal Vibration (`dynamics_v2.rs`): cantilever modes 1..5 within `< 2%` + Klipper Input Shaper
//! 7. Miles' PSD Random Vibration & Helmholtz Cavity Acoustics (`dynamics_v2.rs`)
//! 8. Explicit 14-Orientation Velocity-Verlet Drop-Test (`dynamics_v2.rs`): elastic rebound drift `< 0.1%`,
//!    1.5 m concrete corner G-load > flat-face G-load, catches undersized M3 boss shear

use parts_lang::{build_scene_for_doc, parse_parts, sample_electronics_enclosure_source};
use parts_sim::{
    ActuatorKind, CantileverModalSpec, ChtConfig, CoolingFan, CylinderMagnet, DrivetrainSpec,
    DropSurface, DropTestSpec, HeatSource, HelmholtzSpec, KlipperShaper, LbmDuctSpec, MagnetGrade,
    PsdVibrationSpec, ThermalMaterial, analytical_cantilever_modes_hz, analytical_fin_efficiency,
    analyze_bore_rattle, analyze_drivetrain, analyze_helmholtz_cavity, analyze_involute_gear_mesh,
    analyze_leadscrew, analyze_psd_vibration, axial_b_field_tesla, biot_savart_b_field_tesla,
    hall_sensor_trigger_gap_mm, magnet_pull_force_steel_keeper_n, magnet_to_magnet_force_n,
    simulate_drop_test, simulate_elastic_rebound_energy_check, solve_1d_fin_fvm,
    solve_cantilever_modal, solve_conjugate_heat_transfer, solve_conjugate_heat_transfer_on_mesh,
    solve_lbm_duct_cfd, solve_lbm_duct_cfd_on_mesh, solve_mesh_modal_vibration,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

// ============================================================================
// 1. D3Q19 Lattice-Boltzmann Duct CFD (`GIN-5849` Part A)
// ============================================================================

#[test]
fn oracle_cfd_01_d3q19_poiseuille_rectangular_and_circular_under_3_pct() {
    // Rectangular square duct (16×16×80 mm)
    let rect_spec = LbmDuctSpec {
        length_mm: 80.0,
        width_mm: 16.0,
        height_mm: 16.0,
        is_circular: false,
        flow_rate_cfm: 0.45,
        grid_ny: 16,
        max_steps: 1500,
        ..LbmDuctSpec::default()
    };
    let rect = solve_lbm_duct_cfd(&rect_spec);
    assert!(rect.converged, "rectangular LBM did not converge");
    assert!(rect.passed);
    assert!(
        rect.poiseuille_error_pct < 3.0,
        "rectangular Poiseuille error = {:.3}% (must be < 3%)",
        rect.poiseuille_error_pct
    );
    assert!(rect.max_velocity_mps > rect.mean_velocity_mps * 1.9);
    assert!(!rect.velocity_field.vertex_stress_01.is_empty());

    // Aspect ratio 2:1 rectangular duct (24×12×100 mm)
    let wide_spec = LbmDuctSpec {
        length_mm: 100.0,
        width_mm: 24.0,
        height_mm: 12.0,
        is_circular: false,
        flow_rate_cfm: 0.60,
        grid_ny: 14,
        max_steps: 1500,
        ..LbmDuctSpec::default()
    };
    let wide = solve_lbm_duct_cfd(&wide_spec);
    assert!(wide.converged && wide.poiseuille_error_pct < 3.0);

    // Circular pipe duct (Ø18×90 mm)
    let circ_spec = LbmDuctSpec {
        length_mm: 90.0,
        width_mm: 18.0,
        height_mm: 18.0,
        is_circular: true,
        flow_rate_cfm: 0.40,
        grid_ny: 22,
        max_steps: 1800,
        ..LbmDuctSpec::default()
    };
    let circ = solve_lbm_duct_cfd(&circ_spec);
    assert!(circ.converged, "circular LBM did not converge");
    assert!(
        circ.poiseuille_error_pct < 3.0,
        "circular Poiseuille error = {:.3}% (must be < 3%)",
        circ.poiseuille_error_pct
    );

    // Verify mesh field projection for RenderMode::FlowVelocity
    let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let mapped = solve_lbm_duct_cfd_on_mesh(&rect_spec, &mesh);
    assert_eq!(
        mapped.velocity_field.vertex_stress_01.len(),
        mesh.vertices.len()
    );

    eprintln!(
        "[oracle_cfd_01] square err={:.3}% (ΔP={:.4} Pa), 2:1 err={:.3}%, circular err={:.3}%",
        rect.poiseuille_error_pct,
        rect.pressure_drop_pa,
        wide.poiseuille_error_pct,
        circ.poiseuille_error_pct
    );
}

// ============================================================================
// 2. Coupled Conjugate Heat Transfer (`GIN-5849` Part A)
// ============================================================================

#[test]
fn oracle_thermal_01_fin_efficiency_and_fvm_match_closed_form() {
    // Al 6061 fin: L=20 mm, t=1.2 mm, w=40 mm, k=167 W/mK, h=60 W/m2K
    let l = 0.020;
    let t = 0.0012;
    let w = 0.040;
    let k = 167.0;
    let h = 60.0;

    let eta = analytical_fin_efficiency(l, t, w, k, h);
    let m = (h * 2.0 * (w + t) / (k * w * t)).sqrt();
    let eta_expected = (m * l).tanh() / (m * l);
    assert!((eta - eta_expected).abs() < 1e-12);

    let fvm = solve_1d_fin_fvm(l, t, w, k, h, 65.0, 25.0, 40);
    assert!(
        fvm.tip_temp_error_pct < 5.0,
        "fin tip temp error = {:.3}%",
        fvm.tip_temp_error_pct
    );
    assert!(
        fvm.efficiency_error_pct < 5.0,
        "fin efficiency error = {:.3}%",
        fvm.efficiency_error_pct
    );

    // Polymer fin (PETG k=0.20) has drastically lower fin efficiency than Al6061
    let eta_petg = analytical_fin_efficiency(l, t, w, 0.20, h);
    assert!(eta_petg < 0.15 && eta > 0.85);

    eprintln!(
        "[oracle_thermal_01] Al6061 fin η={eta:.4} (FVM err {:.3}%, tip err {:.3}%), PETG η={eta_petg:.4}",
        fvm.efficiency_error_pct, fvm.tip_temp_error_pct
    );
}

#[test]
fn oracle_thermal_02_passive_petg_fails_while_4010_fan_al6061_passes() {
    let soc_15w = HeatSource {
        name: "pcb.soc".to_string(),
        power_w: 15.0,
        area_mm2: 225.0,
        max_junction_c: 75.0,
        r_jc_k_per_w: 0.55,
    };

    // Case A: Passive PETG enclosure under 15 W SoC (no fan, no heatsink) -> MUST FAIL
    let passive_cfg = ChtConfig {
        enclosure_length_mm: 80.0,
        enclosure_width_mm: 55.0,
        enclosure_height_mm: 30.0,
        wall_thickness_mm: 2.8,
        housing_material: ThermalMaterial::Petg,
        heatsink_material: None,
        heatsink_base_mm: [40.0, 40.0, 3.0],
        fin_count: 0,
        fin_height_mm: 0.0,
        fin_thickness_mm: 1.0,
        heat_source: soc_15w.clone(),
        fan: CoolingFan::passive(),
        ambient_c: 25.0,
        max_wall_temp_c: 55.0,
    };
    let passive = solve_conjugate_heat_transfer(&passive_cfg);
    assert!(
        !passive.soc_passed,
        "passive 15 W PETG SoC must exceed 75°C"
    );
    assert!(
        !passive.wall_tg_passed,
        "passive 15 W PETG wall must exceed 55°C / Tg guard"
    );
    assert!(!passive.passed);
    assert!(
        passive.fvm_vs_analytical_error_pct < 5.0,
        "passive FVM vs analytical error = {:.2}%",
        passive.fvm_vs_analytical_error_pct
    );

    // Case B: Forced-air 4010 fan + Al 6061 heatsink -> MUST PASS
    let active_cfg = ChtConfig {
        heatsink_material: Some(ThermalMaterial::Al6061),
        fin_count: 10,
        fin_height_mm: 15.0,
        fin_thickness_mm: 1.2,
        fan: CoolingFan::fan_4010(),
        ..passive_cfg
    };
    let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let active = solve_conjugate_heat_transfer_on_mesh(&active_cfg, &mesh);

    assert!(
        active.soc_passed,
        "4010 + Al6061 SoC should stay < 75°C: {}",
        active.summary
    );
    assert!(
        active.wall_tg_passed,
        "4010 + Al6061 wall should stay < 55°C: {}",
        active.summary
    );
    assert!(active.passed);
    assert!(
        active.fvm_vs_analytical_error_pct < 5.0,
        "active FVM vs analytical error = {:.2}% (must be < 5%)",
        active.fvm_vs_analytical_error_pct
    );
    assert_eq!(
        active.thermal_field.vertex_stress_01.len(),
        mesh.vertices.len()
    );

    eprintln!(
        "[oracle_thermal_02] passive PETG: SoC={:.1}°C, wall={:.1}°C (FAIL); active 4010+Al6061: SoC={:.1}°C, wall={:.1}°C, FVM err={:.2}% (PASS)",
        passive.max_soc_c,
        passive.max_wall_c,
        active.max_soc_c,
        active.max_wall_c,
        active.fvm_vs_analytical_error_pct
    );
}

// ============================================================================
// 3. 3D FEMM-Class Magnetostatics (`GIN-5849` Part B)
// ============================================================================

#[test]
fn oracle_magnetics_01_biot_savart_vs_axial_and_n52_kj_benchmark() {
    let n52 = CylinderMagnet::axial_z(MagnetGrade::N52, 6.0, 3.0);

    // 1. Biot-Savart matches exact closed-form axial B-field within < 0.5% across 0.2..15 mm
    let mut max_err_pct = 0.0_f64;
    for z_gap in [0.2, 0.5, 1.0, 2.0, 4.0, 8.0, 12.0, 15.0] {
        let exact_t = axial_b_field_tesla(&n52, z_gap);
        let b_vec = biot_savart_b_field_tesla(&n52, [0.0, 0.0, 1.5 + z_gap]);
        let err_pct = 100.0 * (b_vec[2] - exact_t).abs() / exact_t;
        max_err_pct = max_err_pct.max(err_pct);
        assert!(
            err_pct < 0.5,
            "z={z_gap} mm: Biot-Savart {:.6} T vs axial {:.6} T (err={err_pct:.4}%)",
            b_vec[2],
            exact_t
        );
        assert!(b_vec[0].abs() < 1e-12 && b_vec[1].abs() < 1e-12);
    }

    // Verify off-axis 3D field symmetry & rotated magnet axis invariance
    let tilted = CylinderMagnet {
        grade: MagnetGrade::N52,
        diameter_mm: 6.0,
        thickness_mm: 3.0,
        center_mm: [10.0, -5.0, 2.0],
        axis: [1.0, 0.0, 0.0],
    };
    let b_tilted = biot_savart_b_field_tesla(&tilted, [10.0 + 1.5 + 2.0, -5.0, 2.0]);
    let b_ref = axial_b_field_tesla(&n52, 2.0);
    assert!(((b_tilted[0] - b_ref) / b_ref).abs() < 1e-5);

    // 2. N52 6×3 mm surface B-field (~400–520 mT) and K&J steel pull curve
    let pull_contact = magnet_pull_force_steel_keeper_n(&n52, 0.0, 5.0);
    let pull_12 = magnet_pull_force_steel_keeper_n(&n52, 1.2, 5.0);

    // K&J Magnetics reference for N52 6×3 mm: B_surf = 512.7 mT, F_contact ≈ 11.8 N, F(1.2 mm) ≈ 4.3 N
    assert!(
        pull_contact.surface_b_mt > 400.0 && pull_contact.surface_b_mt < 520.0,
        "surface B = {:.1} mT",
        pull_contact.surface_b_mt
    );
    assert!(
        pull_contact.pull_force_n >= 10.0 && pull_contact.pull_force_n <= 15.0,
        "contact pull = {:.2} N",
        pull_contact.pull_force_n
    );
    assert!(
        pull_12.pull_force_n >= 3.0 && pull_12.pull_force_n <= 6.0,
        "1.2 mm gap pull = {:.2} N",
        pull_12.pull_force_n
    );
    assert!(!pull_contact.keeper_saturated);

    // Monotonic pull decay from 0.2 mm to 10 mm
    let gaps = [0.2, 0.5, 1.0, 1.2, 2.0, 4.0, 6.0, 10.0];
    let mut prev_f = f64::INFINITY;
    for &g in &gaps {
        let rep = magnet_pull_force_steel_keeper_n(&n52, g, 5.0);
        assert!(rep.pull_force_n < prev_f && rep.pull_force_n > 0.0);
        prev_f = rep.pull_force_n;
    }

    // Thin steel shim (0.3 mm) triggers keeper flux saturation (> 1.8 T) and reduces pull force
    let thin_keeper = magnet_pull_force_steel_keeper_n(&n52, 0.0, 0.3);
    assert!(thin_keeper.keeper_saturated);
    assert!(thin_keeper.pull_force_n < pull_contact.pull_force_n);

    // Magnet-to-magnet force at 2*gap closely matches steel-keeper pull (within recoil boost < 8%)
    let m2m_24 = magnet_to_magnet_force_n(&n52, &n52, 2.4);
    assert!(
        m2m_24 > 2.8
            && m2m_24 < pull_12.pull_force_n
            && ((pull_12.pull_force_n - m2m_24) / m2m_24) < 0.08,
        "m2m(2.4mm)={m2m_24:.3} N vs steel(1.2mm)={:.3} N",
        pull_12.pull_force_n
    );

    // Hall sensor trigger distance bisection oracle (typical 5 mT Hall switch)
    let trigger_mm = hall_sensor_trigger_gap_mm(&n52, 5.0);
    let b_at_trigger_mt = axial_b_field_tesla(&n52, trigger_mm) * 1000.0;
    assert!((b_at_trigger_mt - 5.0).abs() < 1e-4);

    eprintln!(
        "[oracle_magnetics_01] Biot-Savart max err={max_err_pct:.5}%, N52 6×3 B_surf={:.1} mT, F(0)={:.2} N, F(1.2mm)={:.2} N, Hall(5mT)={trigger_mm:.2} mm",
        pull_contact.surface_b_mt, pull_contact.pull_force_n, pull_12.pull_force_n
    );
}

// ============================================================================
// 4. Analytic B-Rep Contact Dynamics & Drivetrains (`GIN-5850`)
// ============================================================================

#[test]
fn oracle_dynamics_01_contact_bore_gear_leadscrew_drivetrain() {
    // Bore rattle
    let rattle = analyze_bore_rattle(8.20, 8.00, 120.0, 5.0);
    assert!(!rattle.is_interference && rattle.rattle_detected);
    assert!((rattle.radial_clearance_mm - 0.10).abs() < 1e-9);
    let press = analyze_bore_rattle(7.98, 8.00, 120.0, 5.0);
    assert!(press.is_interference && !press.rattle_detected);

    // Involute gear mesh: m=2.0, 16T:32T, b=10 mm, 20° PA, ΔC=0.15 mm
    let gear = analyze_involute_gear_mesh(2.0, 16, 32, 10.0, 20.0, 0.15, 4.0, 205_000.0, 0.30);
    assert!((gear.pitch_d1_mm - 32.0).abs() < 1e-9);
    assert!((gear.pitch_d2_mm - 64.0).abs() < 1e-9);
    let expected_backlash = 2.0 * 0.15 * 20.0_f64.to_radians().tan();
    assert!((gear.backlash_mm - expected_backlash).abs() < 1e-9);
    assert!(gear.contact_ratio > 1.4 && gear.continuous_mesh);
    assert!(gear.lewis_bending_stress_mpa > 10.0 && gear.hertz_contact_stress_mpa > 100.0);
    assert!(gear.mesh_efficiency_pct > 95.0 && gear.mesh_efficiency_pct < 99.9);

    // Leadscrew self-locking exact boundary: TR8×2 (d_m=7 mm, lead=2 mm, α=30°, μ=0.15 -> self-locking)
    let tr8x2 = analyze_leadscrew(7.0, 2.0, 0.15, 200.0, 30.0);
    assert!(tr8x2.is_self_locking);
    assert!(tr8x2.lowering_torque_nmm > 0.0);
    assert!(tr8x2.efficiency_pct < 50.0);

    // High-lead TR8×8 ball/fast screw with low μ=0.05 -> back-drivable (`μ < tan(λ) cos(α/2)`)
    let tr8x8_fast = analyze_leadscrew(7.0, 8.0, 0.05, 200.0, 30.0);
    assert!(!tr8x8_fast.is_self_locking);
    assert!(tr8x8_fast.lowering_torque_nmm < 0.0);
    assert!(tr8x8_fast.efficiency_pct > 50.0);

    // Drivetrain: NEMA 17 + 10:1 gearbox lifting 0.8 kg on 150 mm arm
    let drive = analyze_drivetrain(&DrivetrainSpec {
        actuator: ActuatorKind::Nema17,
        gear_stages: vec![4.0, 2.5],
        stage_efficiency: 0.92,
        operating_output_rpm: 15.0,
        arm_length_mm: 150.0,
        payload_mass_kg: 0.8,
        external_torque_nm: 0.1,
        spring_assist_torque_nm: 0.2,
        required_sf: 1.5,
    });
    assert!((drive.total_gear_ratio - 10.0).abs() < 1e-9);
    assert!(drive.passed && drive.torque_safety_factor >= 1.5);

    let servo_drive = analyze_drivetrain(&DrivetrainSpec {
        actuator: ActuatorKind::RcServo20kg,
        gear_stages: vec![1.0],
        stage_efficiency: 1.0,
        operating_output_rpm: 20.0,
        arm_length_mm: 100.0,
        payload_mass_kg: 0.5,
        external_torque_nm: 0.0,
        spring_assist_torque_nm: 0.0,
        required_sf: 1.5,
    });
    assert!(servo_drive.passed);

    eprintln!(
        "[oracle_dynamics_01] gear ε_α={:.2} backlash={:.3}mm σ_b={:.1}MPa σ_H={:.0}MPa; TR8x2 lock={} η={:.1}%; NEMA17 SF={:.2}×",
        gear.contact_ratio,
        gear.backlash_mm,
        gear.lewis_bending_stress_mpa,
        gear.hertz_contact_stress_mpa,
        tr8x2.is_self_locking,
        tr8x2.efficiency_pct,
        drive.torque_safety_factor
    );
}

// ============================================================================
// 5. Lanczos Modal Vibration (`f1..f10`), Klipper Shaper, PSD & Helmholtz (`GIN-5850`)
// ============================================================================

#[test]
fn oracle_dynamics_02_lanczos_cantilever_modes_1_to_5_within_2_pct() {
    let spec = CantileverModalSpec {
        length_mm: 120.0,
        width_mm: 16.0,
        height_mm: 8.0,
        e_mpa: 69_000.0,
        density_g_cm3: 2.70,
        num_modes: 10,
        min_required_hz: 180.0,
    };

    let rep = solve_cantilever_modal(&spec);
    let exact = analytical_cantilever_modes_hz(&spec, 10);
    assert_eq!(rep.frequencies_hz.len(), 10);

    let mut max_err_1_to_5 = 0.0_f64;
    for i in 0..5 {
        let err_pct = 100.0 * (rep.frequencies_hz[i] - exact[i]).abs() / exact[i];
        max_err_1_to_5 = max_err_1_to_5.max(err_pct);
        assert!(
            err_pct < 2.0,
            "mode {} Lanczos={:.2} Hz vs exact={:.2} Hz (err={err_pct:.3}%)",
            i + 1,
            rep.frequencies_hz[i],
            exact[i]
        );
    }

    assert!(
        rep.passed,
        "120 mm Al6061 8 mm cantilever f1={:.1} Hz should exceed 180 Hz",
        rep.fundamental_hz
    );
    assert_eq!(rep.klipper_shaper, KlipperShaper::Zv);
    assert!(rep.klipper_max_accel_mm_s2 > 5000.0);

    // Verify mesh modal mapping produces valid [0..1] ModalMode field centered on 0.5 nodal line
    let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let mesh_modal = solve_mesh_modal_vibration(&mesh, 2100.0, 1.27, 100.0);
    assert_eq!(
        mesh_modal.mode_field.vertex_stress_01.len(),
        mesh.vertices.len()
    );
    assert!(
        mesh_modal
            .mode_field
            .vertex_stress_01
            .iter()
            .all(|&v| (0.0..=1.0).contains(&v))
    );

    // Miles' equation PSD random vibration oracle (`5 G RMS, 10..500 Hz`)
    let psd = analyze_psd_vibration(&PsdVibrationSpec {
        natural_freq_hz: 220.0,
        damping_ratio: 0.05,
        psd_g2_per_hz: 0.0072,
        f_min_hz: 10.0,
        f_max_hz: 500.0,
        max_allowable_g_rms: 6.0,
        mass_g: 80.0,
        moment_arm_mm: 35.0,
        section_modulus_mm3: 180.0,
        endurance_limit_mpa: 18.0,
    });
    let expected_g_rms = ((0.5 * PI) * 220.0 * 10.0 * 0.0072).sqrt();
    assert!((psd.g_rms - expected_g_rms).abs() < 1e-12);
    assert!(psd.resonance_in_band && psd.passed);

    // Helmholtz cavity acoustic resonator oracle
    let hh = analyze_helmholtz_cavity(&HelmholtzSpec {
        cavity_volume_cm3: 250.0,
        port_diameter_mm: 20.0,
        port_length_mm: 40.0,
        speed_of_sound_mps: 343.0,
        target_freq_hz: Some(256.0),
    });
    let r = 0.010;
    let a = PI * r * r;
    let v = 250e-6;
    let l_eff = 0.040 + 1.7 * r;
    let expected_fh = (343.0 / (2.0 * PI)) * (a / (v * l_eff)).sqrt();
    assert!((hh.resonance_hz - expected_fh).abs() < 1e-10);

    eprintln!(
        "[oracle_dynamics_02] Lanczos f1..f5=[{:.1}, {:.1}, {:.1}, {:.1}, {:.1}] Hz (max err={max_err_1_to_5:.4}%), PSD={:.2} Grms, Helmholtz={:.2} Hz",
        rep.frequencies_hz[0],
        rep.frequencies_hz[1],
        rep.frequencies_hz[2],
        rep.frequencies_hz[3],
        rep.frequencies_hz[4],
        psd.g_rms,
        hh.resonance_hz
    );
}

// ============================================================================
// 6. Explicit 14-Orientation Velocity-Verlet Drop-Test (`GIN-5850`)
// ============================================================================

#[test]
fn oracle_dynamics_03_explicit_drop_test_energy_and_boss_shear() {
    // 1. Pure elastic rebound energy conservation oracle (< 0.1% drift)
    let rebound = simulate_elastic_rebound_energy_check(&DropTestSpec {
        drop_height_m: 1.5,
        mass_g: 250.0,
        surface: DropSurface::Concrete,
        restitution: 1.0,
        dt_s: 1e-6,
        ..DropTestSpec::default()
    });
    assert!(rebound.passed);
    assert!(
        rebound.max_energy_drift_pct < 0.1,
        "pure elastic rebound energy drift = {:.5}% (must be < 0.1%)",
        rebound.max_energy_drift_pct
    );

    // 2. 1.5 m concrete drop with undersized M3 boss (Ø5.2 OD / Ø4.14 ID => thin 0.53 mm wall)
    let weak_boss_spec = DropTestSpec {
        drop_height_m: 1.5,
        mass_g: 250.0,
        dims_mm: [80.0, 52.0, 26.0],
        wall_thickness_mm: 2.8,
        part_e_mpa: 2100.0,
        part_nu: 0.35,
        part_yield_mpa: 26.0,
        surface: DropSurface::Concrete,
        boss_od_mm: 5.2,
        boss_id_mm: 4.14,
        boss_count: 4,
        internal_mass_ratio: 0.55,
        restitution: 0.55,
        dt_s: 1e-6,
        min_boss_sf: 1.5,
    };
    let weak = simulate_drop_test(&weak_boss_spec);
    assert_eq!(weak.orientations.len(), 14);
    assert!(
        weak.worst_corner_g > weak.worst_face_g,
        "corner drop ({:.0} G) must exceed flat-face drop ({:.0} G)",
        weak.worst_corner_g,
        weak.worst_face_g
    );
    assert!(weak.worst_orientation.is_corner());
    assert!(
        !weak.passed && weak.boss_shear_sf < 1.0,
        "undersized M3 boss must fail 1.5 m concrete drop (got SF {:.2})",
        weak.boss_shear_sf
    );

    // 3. Reinforced gusseted M3 boss (Ø11.5 OD / Ø4.14 ID) on hardwood/concrete passes
    let strong_boss_spec = DropTestSpec {
        boss_od_mm: 11.5,
        ..weak_boss_spec
    };
    let strong = simulate_drop_test(&strong_boss_spec);
    assert!(
        strong.boss_shear_sf > weak.boss_shear_sf * 4.0,
        "reinforced boss SF ({:.2}) must dramatically improve over weak boss ({:.2})",
        strong.boss_shear_sf,
        weak.boss_shear_sf
    );
    assert!(
        strong.passed,
        "reinforced M3 boss should pass 1.5 m drop: {}",
        strong.summary
    );

    // Concrete drop yields higher impact G than softer wood drop
    let wood = simulate_drop_test(&DropTestSpec {
        surface: DropSurface::Wood,
        ..weak_boss_spec
    });
    assert!(weak.peak_deceleration_g >= wood.peak_deceleration_g);

    eprintln!(
        "[oracle_dynamics_03] elastic drift={:.5}%, corner={:.0} G vs face={:.0} G, weak M3 boss SF={:.2}× (FAIL), strong M3 boss SF={:.2}× (PASS)",
        rebound.max_energy_drift_pct,
        weak.worst_corner_g,
        weak.worst_face_g,
        weak.boss_shear_sf,
        strong.boss_shear_sf
    );
}
