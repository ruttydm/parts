#![forbid(unsafe_code)]

pub mod adjoint;
pub mod battery;
pub mod cfd_thermal;
pub mod circuit;
pub mod compressible;
pub mod dem;
pub mod durability;
pub mod dynamics_v2;
pub mod em_fdtd;
pub mod fea;
pub mod feel;
pub mod iga;
pub mod kinematics;
pub mod linkage;
pub mod magnetics;
pub mod magneto;
pub mod milling_physics;
pub mod mpm_sph;
pub mod multibody;
pub mod multiphase;
pub mod nonlinear;
pub mod plasma;
pub mod radiation;
pub mod solve;
pub mod stability;
pub mod surrogate;
pub mod toolpath_fea;
pub mod topo_opt;
pub mod tribology;
pub mod vibro;
pub mod wave_optics;
pub mod xpbd;

pub use adjoint::{
    CantileverAdjointResult, CantileverAdjointSpec, ModelGradientReport, ParamGradient,
    adjoint_compliance_gradient, adjoint_functional_gradient, compute_model_gradients,
    solve_cantilever_adjoint, solve_jacobi_pcg, solve_variable_beam_compliance_gradients,
};
pub use cfd_thermal::{
    ChtConfig, ChtReport, CoolingFan, FinFvmReport, HeatSource, LbmDuctReport, LbmDuctSpec,
    STEFAN_BOLTZMANN, ThermalMaterial, analytical_fin_efficiency,
    analytical_poiseuille_pressure_drop_pa, solve_1d_fin_fvm, solve_conjugate_heat_transfer,
    solve_conjugate_heat_transfer_on_mesh, solve_lbm_duct_cfd, solve_lbm_duct_cfd_on_mesh,
};
pub use circuit::*;
pub use dynamics_v2::{
    ActuatorKind, BoreRattleReport, CANTILEVER_BETA_L, CantileverModalSpec, DrivetrainReport,
    DrivetrainSpec, DropOrientation, DropOrientationResult, DropSurface, DropTestReport,
    DropTestSpec, ElasticReboundReport, GearMeshReport, HelmholtzReport, HelmholtzSpec,
    KlipperShaper, LeadscrewReport, ModalVibrationReport, PsdVibrationReport, PsdVibrationSpec,
    analytical_cantilever_modes_hz, analyze_bore_rattle, analyze_bore_rattle_with_length,
    analyze_drivetrain, analyze_helmholtz_cavity, analyze_involute_gear_mesh, analyze_leadscrew,
    analyze_psd_vibration, simulate_drop_test, simulate_elastic_rebound_energy_check,
    solve_cantilever_modal, solve_mesh_modal_vibration,
};
pub use fea::{
    FeaConfig, FeaResult, FilamentKind, FilamentProps, PrintOrientation, WorldEngineeringConstants,
    compare_orientations_fea, export_calculix_hollow_inp, export_calculix_inp,
    export_calculix_uniaxial_inp, h8_element_stiffness, is_stiffness_spd,
    orthotropic_stiffness_matrix, solve_h8_box_cantilever, solve_h8_box_uniaxial,
    solve_h8_hollow_box_cantilever, solve_h8_mesh_fea, world_engineering_constants,
};
pub use kinematics::{
    JointDef, JointKind, SnapFitPoint, SnapFitReport, SnapFitSpec, SweepResult, TippingReport,
    check_joint_sweep, check_tipping_stability, compute_snap_fit_curve,
};
pub use magnetics::{
    B_SAT_STEEL_T, CylinderMagnet, MU_0, MagnetGrade, MagnetPullReport, axial_b_field_tesla,
    biot_savart_b_field_tesla, hall_sensor_trigger_gap_mm, magnet_pull_force_steel_keeper_n,
    magnet_to_magnet_force_n,
};
pub use milling_physics::{
    MillingCutSpec, MillingPhysicsReport, StabilityLobePoint, WorkpieceAlloy, analyze_milling_cut,
};
pub use multibody::*;
pub use nonlinear::{
    BoltedFlangeReport, BoltedFlangeSpec, BucklingReport, HertzContactReport, HertzContactSpec,
    HertzGeometry, HyperelasticModel, HyperelasticStretchReport, HyperelasticStretchStep,
    HyperelasticTensorState, J2CyclePoint, J2CycleReport, J2State, J2StepResult, LivingHingeReport,
    LivingHingeSpec, MetricFastenerSize, NonlinearSnapReport, NonlinearSnapSpec, PlasticMaterial,
    RiksCurvePoint, closed_form_uniaxial_cauchy, evaluate_hyperelastic_state, j2_radial_return_3d,
    solve_bolted_flange_contact, solve_column_buckling, solve_column_buckling_loaded,
    solve_hertzian_contact, solve_hyperelastic_stretch, solve_j2_elastoplastic_cycle,
    solve_nonlinear_snap_fit, solve_tpu_living_hinge,
};
pub use solve::{
    ConstraintMargin, DesignEvaluation, ParamBound, ParetoPoint, SolveConfig, SolveIteration,
    SolveObjective, SolveReport, format_pareto_ascii, solve_cantilever_bracket_demo,
    solve_parametric_design,
};
pub use toolpath_fea::{
    BedSurfaceKind, RoadVoxelKind, SpoolStrengthOverride, ThermalCreepFatigueConfig,
    ThermalCreepFatigueReport, ThermalMaterialProps, ThermalPolymerKind, ToolpathFeaConfig,
    ToolpathFeaResult, ToolpathField, ToolpathRoadSample, WarpConfig, WarpNodeDisplacement,
    WarpReport, basquin_allowable_stress_mpa, basquin_cycles_to_failure,
    evaluate_thermal_creep_fatigue, rotated_orthotropic_stiffness, simulate_print_warpage,
    solve_toolpath_exact_box_cantilever, solve_toolpath_exact_fea, tg_stiffness_retention,
    timoshenko_bimetallic_curvature, voigt_strain_rotation_z,
};
pub use topo_opt::{
    GradedInfillCell, MfgFilter, TopoOptConfig, TopoOptReport, count_mfg_violations,
    count_vertical_undercuts, optimize_cantilever_bracket, optimize_mbb_beam,
    optimize_part_for_doc,
};
pub use xpbd::{
    TryItAssertion, TryItSuiteReport, XPBD_DT, XPBD_DT_HZ, XPBD_SUBSTEPS, XpbdBody, XpbdConstraint,
    XpbdFrame, XpbdWorld, run_try_it_suite,
};

use parts_geom::{PartKind, SceneMesh, measure_part_min_wall};
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::PI;

const PETG_YIELD_XY_MPA: f32 = 48.0;
const PETG_YIELD_Z_MPA: f32 = 26.0; // anisotropic Z-layer interlayer tensile strength
const PETG_MODULUS_MPA: f32 = 2100.0;
const AL6061_YIELD_MPA: f32 = 276.0; // isotropic 6061-T6 aluminum yield strength
const AL6061_MODULUS_MPA: f32 = 69_000.0; // isotropic 6061-T6 aluminum Young's modulus

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SimInputs {
    pub load_n: f32,
    pub latch_angle_deg: f32,
    pub snap_force_n: f32,
}

impl Default for SimInputs {
    fn default() -> Self {
        Self {
            load_n: 35.0,
            latch_angle_deg: 0.0,
            snap_force_n: 18.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimReport {
    pub peak_stress_mpa: f32,
    pub yield_xy_mpa: f32,
    pub yield_z_mpa: f32,
    pub safety_factor_xy: f32,
    pub safety_factor_z: f32,
    pub deflection_mm: f32,
    pub critical_face: String,
    pub swept_collision: bool,
    pub swept_note: String,
    pub summary: String,
    pub passed: bool,
}

/// Structural safety verdict for a declared `must hold <F> N ..., safety_factor: <SF>` rule,
/// evaluated strictly at the rule's declared force (decoupled from any interactive Try-It slider).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DeclaredLoadVerdict {
    pub force_n: f32,
    pub required_sf: f32,
    pub sf_xy: f32,
    pub sf_z: f32,
    pub min_sf: f32,
    pub passed: bool,
    pub warn: bool,
}

/// Evaluate a declared `must hold <force_n> N ..., safety_factor: <required_sf>` rule at its
/// exact declared force using the document's current parameters.
pub fn evaluate_declared_load(
    doc: &PartDoc,
    mesh: &SceneMesh,
    force_n: f32,
    required_sf: f32,
    latch_deg: f32,
) -> DeclaredLoadVerdict {
    let params = doc.current_params();
    evaluate_declared_load_with_params(doc, mesh, &params, force_n, required_sf, latch_deg)
}

/// Evaluate a declared `must hold` rule at `force_n` with explicit parameter overrides.
pub fn evaluate_declared_load_with_params(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    force_n: f32,
    required_sf: f32,
    latch_deg: f32,
) -> DeclaredLoadVerdict {
    let load = force_n.max(0.01);
    let target_sf = required_sf.max(1.0);
    let inputs = SimInputs {
        load_n: load,
        latch_angle_deg: latch_deg,
        snap_force_n: load,
    };
    let rep = simulate(doc, mesh, params, &inputs);
    let sf_xy = rep.safety_factor_xy;
    let sf_z = rep.safety_factor_z;
    let min_sf = sf_xy.min(sf_z);

    let passed = !rep.swept_collision && rep.passed && min_sf >= target_sf;
    let warn = !passed && !rep.swept_collision && rep.passed && min_sf < target_sf;

    DeclaredLoadVerdict {
        force_n: load,
        required_sf: target_sf,
        sf_xy,
        sf_z,
        min_sf,
        passed,
        warn,
    }
}

fn param_val(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str, fallback: f32) -> f32 {
    if let Some(&v) = params.get(key) {
        return v;
    }
    doc.params
        .iter()
        .find(|p| p.name == key)
        .map(|p| p.value)
        .unwrap_or(fallback)
}

pub fn simulate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    match &doc.model_kind {
        ModelKind::BearingBlock => simulate_bearing_block(doc, params, inputs),
        ModelKind::CableClip => simulate_cable_clip(doc, params, inputs),
        ModelKind::ElectronicsEnclosure => simulate_electronics_enclosure(doc, params, inputs),
        ModelKind::GearedLatch => simulate_geared_latch(doc, params, inputs),
        ModelKind::ServoBracket => simulate_servo_bracket(doc, params, inputs),
        ModelKind::ActuatorPod => simulate_actuator_pod(doc, params, inputs),
        ModelKind::Declarative => simulate_declarative(doc, mesh, params, inputs),
        ModelKind::External(_) => simulate_external(mesh, inputs),
    }
}

fn simulate_bearing_block(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let bore_d = param_val(doc, params, "bore_d", 22.20);
    let pitch = param_val(doc, params, "pitch", 54.0);
    let wall = param_val(doc, params, "wall", 5.0).max(0.8);
    let height = param_val(doc, params, "height", 32.0);
    let depth = param_val(doc, params, "depth", 18.0).max(4.0);

    let load_n = inputs.load_n.max(0.1);
    let moment_arm = (height - 8.0).max(4.0);
    // Gusset ribs reduce effective cantilevered span when pitch allows room for them
    let has_ribs = (pitch * 0.5 - 3.9 - 0.8) >= (bore_d * 0.5 + wall + 2.2);
    let l_eff = moment_arm * if has_ribs { 0.65 } else { 0.92 };

    // Each side column (section depth x wall) shares half the radial load with stress concentration K_t = 2.1
    let z_mod = (depth * wall * wall) / 6.0;
    let i_leg = (depth * wall * wall * wall) / 12.0;
    let kt = 2.1_f32;
    let sigma_bend = kt * (0.5 * load_n * l_eff) / z_mod.max(1e-3);
    let tau_shear = load_n / (2.0 * depth * wall);
    let peak_stress_mpa = (sigma_bend * sigma_bend + 3.0 * tau_shear * tau_shear).sqrt();

    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let deflection_mm = (0.5 * load_n * l_eff.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_leg.max(1e-3));

    let passed = safety_factor_z >= 1.5;
    let summary = format!(
        "Estimated linear orthotropic beam-shear at {load_n:.0} N radial load on housing.seat: peak {peak_stress_mpa:.1} MPa (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {deflection_mm:.3} mm)."
    );

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face: "housing.tower".into(),
        swept_collision: false,
        swept_note: "Static bearing housing (no articulated joints)".into(),
        summary,
        passed,
    }
}

fn simulate_cable_clip(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let cable = param_val(doc, params, "cable", 6.5);
    let wall = param_val(doc, params, "wall", 4.0).max(0.8);
    let width = param_val(doc, params, "width", 18.0).max(6.0);

    // 1. Clamp rear spine bending under cable pull load
    let pull_n = inputs.load_n.max(0.1);
    let spine_t = wall + 1.5;
    let l_neck = 12.0_f32;
    let z_neck = (width * spine_t * spine_t) / 6.0;
    let i_neck = (width * spine_t * spine_t * spine_t) / 12.0;
    let sigma_neck = 1.5 * (pull_n * l_neck) / z_neck.max(1e-3);
    let defl_neck = (pull_n * l_neck.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_neck.max(1e-3));

    // 2. Latch cantilever snap-fit bending on latch.lip
    let snap_n = inputs.snap_force_n.max(0.1);
    let t_latch = (wall * 0.85).clamp(2.4, 5.2);
    let l_latch = cable + 10.0;
    let b_latch = (width - 0.3).max(6.0);
    let z_latch = (b_latch * t_latch * t_latch) / 6.0;
    let i_latch = (b_latch * t_latch * t_latch * t_latch) / 12.0;
    let sigma_latch = 1.6 * (snap_n * l_latch) / z_latch.max(1e-3);
    let defl_latch = (snap_n * l_latch.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_latch.max(1e-3));

    let (peak_stress_mpa, deflection_mm, critical_face) = if sigma_neck >= sigma_latch {
        (sigma_neck, defl_neck, "clamp.neck".to_string())
    } else {
        (sigma_latch, defl_latch, "latch.lip".to_string())
    };

    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);

    // Swept hinge kinematic collision check across latch_angle_deg
    let ang = inputs.latch_angle_deg;
    let (swept_collision, swept_note) = if width < 11.0 {
        (
            true,
            format!("Hinge clevis cheeks interfere at narrow clip width {width:.1} mm."),
        )
    } else if ang < -1.0 {
        (
            true,
            format!("Latch over-rotated to {ang:.1}° — retention arm collides with clamp.top."),
        )
    } else if ang > 118.0 {
        (
            true,
            format!(
                "Latch swung past {ang:.1}° — rear heel collides with clamp hinge boss (max 118°)."
            ),
        )
    } else {
        (
            false,
            format!("Latch sweeps cleanly at {ang:.1}° (verified collision-free across 0°..115°)."),
        )
    };

    let passed = safety_factor_z >= 1.5 && !swept_collision;
    let summary = format!(
        "Estimated orthotropic snap-fit check (pull {pull_n:.0} N / snap {snap_n:.0} N): peak {peak_stress_mpa:.1} MPa on {critical_face} (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {deflection_mm:.3} mm)."
    );

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face,
        swept_collision,
        swept_note,
        summary,
        passed,
    }
}

fn simulate_electronics_enclosure(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let length = param_val(doc, params, "length", 78.0).clamp(40.0, 200.0);
    let width = param_val(doc, params, "width", 52.0).clamp(30.0, 160.0);
    let height = param_val(doc, params, "height", 26.0).clamp(12.0, 90.0);
    let wall = param_val(doc, params, "wall", 2.8).max(0.8);

    let load_n = inputs.load_n.max(0.1);
    let bolt_preload_n = inputs.snap_force_n.max(10.0);

    // 1. Vented lid central bending under top load (simply supported across inner width)
    let lid_h = 3.2_f32.min(height * 0.22).max(1.2);
    let span = (width - 2.0 * wall).max(12.0);
    let eff_width = (length * 0.55).max(12.0); // vent slots reduce effective solid strip width
    let z_lid = (eff_width * lid_h * lid_h) / 6.0;
    let i_lid = (eff_width * lid_h.powi(3)) / 12.0;
    let sigma_lid = 1.45 * (load_n * span * 0.25) / z_lid.max(1e-3);
    let defl_lid = (load_n * span.powi(3)) / (48.0 * PETG_MODULUS_MPA * i_lid.max(1e-3));

    // 2. Corner M3 brass heat-set insert boss Z-layer pull-out + sidewall cantilever stress
    let boss_od = 7.4_f32;
    let boss_pilot = 4.14_f32;
    let boss_area = 0.25 * PI * (boss_od * boss_od - boss_pilot * boss_pilot);
    let wall_scale = (wall / 2.8).clamp(0.45, 1.6);
    let sigma_boss = (1.85 * (load_n * 0.25 + bolt_preload_n)) / (boss_area * wall_scale).max(1.0);
    let defl_boss = (load_n * height * 0.25) / (PETG_MODULUS_MPA * boss_area.max(1.0));

    let (peak_stress_mpa, deflection_mm, critical_face) = if sigma_lid >= sigma_boss {
        (sigma_lid, defl_lid, "lid.top".to_string())
    } else {
        (sigma_boss, defl_boss, "body.boss[0]".to_string())
    };

    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let passed = safety_factor_z >= 1.5;

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face: critical_face.clone(),
        swept_collision: false,
        swept_note: "Static 4-screw bolted enclosure assembly".into(),
        summary: format!(
            "Estimated enclosure lid & M3 boss orthotropic check ({load_n:.0} N lid load / {bolt_preload_n:.0} N boss pull): peak {peak_stress_mpa:.1} MPa on {critical_face} (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {deflection_mm:.3} mm)."
        ),
        passed,
    }
}

fn simulate_geared_latch(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let module_mm = param_val(doc, params, "gear_module", 1.6).max(0.8);
    let teeth = param_val(doc, params, "teeth", 14.0).clamp(10.0, 24.0);
    let wall = param_val(doc, params, "wall", 3.6).max(1.2);
    let width = param_val(doc, params, "width", 16.0).max(8.0);
    let load_n = inputs.load_n.max(0.1);
    let ang = inputs.latch_angle_deg;

    // Lewis involute gear tooth bending stress (Y ≈ 0.28 for 14T 20° PA, face width ≈ 0.35 * width)
    let face_w = (width * 0.38).max(4.0);
    let pitch_r = 0.5 * module_mm * teeth;
    let ft_n = load_n * (1.25 / (pitch_r / 11.0).max(0.6));
    let lewis_y = 0.28_f32;
    let sigma_tooth = ft_n / (face_w * module_mm * lewis_y).max(1.0);

    // Cam hook root bending under latch pull
    let hook_t = (wall * 1.15).max(2.6);
    let hook_arm = (module_mm * 5.0).max(6.0);
    let z_hook = (face_w * hook_t * hook_t) / 6.0;
    let i_hook = (face_w * hook_t.powi(3)) / 12.0;
    let sigma_hook = 1.4 * (load_n * hook_arm) / z_hook.max(1.0);
    let defl_mm = (load_n * hook_arm.powi(3)) / (3.0 * PETG_MODULUS_MPA * i_hook.max(1.0));

    let (peak_stress_mpa, critical_face) = if sigma_hook >= sigma_tooth {
        (sigma_hook, "cam.hook".to_string())
    } else {
        (sigma_tooth, "cam.teeth".to_string())
    };
    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let swept_collision = !(0.0..=95.0).contains(&ang);
    let swept_note = if swept_collision {
        format!("Cam angle {ang:.0}° exceeds 0°..95° stop")
    } else {
        format!("Involute cam & pinion mesh cleanly at {ang:.0}° (0°..95° clear)")
    };
    let passed = !swept_collision && safety_factor_z >= 1.5;

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm: defl_mm,
        critical_face: critical_face.clone(),
        swept_collision,
        swept_note,
        summary: format!(
            "Articulated geared latch ({teeth:.0}T m={module_mm:.1}, {load_n:.0} N hook load): peak {peak_stress_mpa:.1} MPa on {critical_face} (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {defl_mm:.3} mm)."
        ),
        passed,
    }
}

fn simulate_servo_bracket(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let base_l = param_val(doc, params, "base_length", 84.0).clamp(72.0, 120.0);
    let base_w = param_val(doc, params, "base_width", 56.0).clamp(48.0, 80.0);
    let base_h = param_val(doc, params, "base_thickness", 14.0).clamp(10.0, 24.0);
    let bore_d = param_val(doc, params, "bore_d", 20.0).clamp(16.0, 26.0);
    let pocket_depth = param_val(doc, params, "pocket_depth", 6.0).clamp(3.0, base_h - 4.0);

    let load_n = inputs.load_n.max(0.1);
    let eff_h = (base_h - 0.35 * pocket_depth).max(4.0);
    let ligament_w = ((base_w - bore_d) * 0.5).max(5.0);
    let span_mm = (base_l * 0.5 - 5.5).max(16.0);

    // 6061-T6 CNC base plate bearing-bore radial load:
    // bearing contact + bore stress concentration (K_t = 2.5) + web bending between M4 mounts
    let a_net = (2.0 * 5.0 * eff_h).max(20.0);
    let sigma_bore = 2.5 * load_n / a_net;
    let z_web = (ligament_w * eff_h * eff_h) / 6.0;
    let i_web = (ligament_w * eff_h.powi(3)) / 12.0;
    let sigma_bend = 1.35 * (0.5 * load_n * span_mm * 0.5) / z_web.max(1.0);
    let tau_shear = load_n / (2.0 * ligament_w * eff_h).max(1.0);
    let peak_stress_mpa = ((sigma_bore + sigma_bend).powi(2) + 3.0 * tau_shear * tau_shear).sqrt();
    let deflection_mm =
        (load_n * (span_mm * 0.5).powi(3)) / (12.0 * AL6061_MODULUS_MPA * i_web.max(1.0));

    let sf_iso = (AL6061_YIELD_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let passed = sf_iso >= 2.5;

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: AL6061_YIELD_MPA,
        yield_z_mpa: AL6061_YIELD_MPA,
        safety_factor_xy: sf_iso,
        safety_factor_z: sf_iso,
        deflection_mm,
        critical_face: "cnc_base.bearing_bore".into(),
        swept_collision: false,
        swept_note: "Static 6061-T6 CNC base + 5052-H32 gusset + PA12-CF shroud".into(),
        summary: format!(
            "Isotropic 6061-T6 CNC bearing-bore radial check at {load_n:.0} N (E=69 GPa, σ_y=276 MPa): peak {peak_stress_mpa:.2} MPa on cnc_base.bearing_bore (SF {sf_iso:.2}×, δ {deflection_mm:.4} mm)."
        ),
        passed,
    }
}

fn simulate_actuator_pod(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    const PA12CF_YIELD_XY_MPA: f32 = 68.0;
    const PA12CF_YIELD_Z_MPA: f32 = 38.0;
    const PA12CF_MODULUS_MPA: f32 = 4500.0;

    let wall = param_val(doc, params, "wall", 3.2).clamp(1.6, 6.0);
    let flange_t = param_val(doc, params, "flange_t", 4.5).clamp(2.0, 8.5);
    let torque_nm = param_val(doc, params, "load_torque", 0.45).clamp(0.05, 3.0);

    let load_n = inputs.load_n.max(0.1);
    // 4× M3 mounting tabs carry both radial shock load and actuator reaction torque
    let torque_force_n = (torque_nm * 1000.0) / 37.5; // reaction at y = 37.5 mm lever arm
    let tab_load_n = 0.25 * (load_n + torque_force_n);
    let tab_arm = 5.5_f32;
    let tab_w = 14.0_f32;
    let z_tab = (tab_w * flange_t * flange_t) / 6.0;
    let i_tab = (tab_w * flange_t.powi(3)) / 12.0;
    let sigma_tab = 1.65 * (tab_load_n * tab_arm) / z_tab.max(1.0);
    let defl_tab = (tab_load_n * tab_arm.powi(3)) / (3.0 * PA12CF_MODULUS_MPA * i_tab.max(1.0));

    // Sidewall bending under housing radial load
    let z_wall = (88.0 * wall * wall) / 6.0;
    let sigma_wall = 1.45 * (load_n * 19.0) / z_wall.max(1.0);
    let (peak_stress_mpa, critical_face) = if sigma_tab >= sigma_wall {
        (sigma_tab, "pod_housing.flange".to_string())
    } else {
        (sigma_wall, "pod_housing.wall".to_string())
    };

    let sf_xy = (PA12CF_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let sf_z = (PA12CF_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let passed = sf_z >= 2.0 && sf_xy >= 2.0;

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PA12CF_YIELD_XY_MPA,
        yield_z_mpa: PA12CF_YIELD_Z_MPA,
        safety_factor_xy: sf_xy,
        safety_factor_z: sf_z,
        deflection_mm: defl_tab,
        critical_face: critical_face.clone(),
        swept_collision: false,
        swept_note:
            "Forced-air PA12-CF pod housing + 6061-T6 heatsink + N52 magnetic quick-access lid"
                .into(),
        summary: format!(
            "PA12-CF actuator pod mounting check ({load_n:.0} N radial + {torque_nm:.2} N·m torque): peak {peak_stress_mpa:.2} MPa on {critical_face} (XY SF {sf_xy:.2}×, Z-layer SF {sf_z:.2}×, δ {defl_tab:.4} mm)."
        ),
        passed,
    }
}

fn simulate_declarative(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    inputs: &SimInputs,
) -> SimReport {
    let size = mesh.bounds.size();
    let max_dim = size.x.max(size.y).max(size.z).max(10.0);
    let min_dim = size.x.min(size.y).min(size.z).max(1.0);
    let mid_dim = ((size.x + size.y + size.z) - max_dim - min_dim).max(min_dim);

    // Measure actual minimum wall thickness across printed parts via BVH ray-casting
    let mut bvh_wall = f32::INFINITY;
    let mut critical_face: Option<String> = None;
    for p in &mesh.parts {
        if matches!(p.kind, PartKind::Printed)
            && let Some((w, face)) = measure_part_min_wall(mesh, p.part_id)
            && w < bvh_wall
        {
            bvh_wall = w;
            critical_face = Some(face);
        }
    }
    let param_wall = params.get("wall").copied().or_else(|| {
        doc.params
            .iter()
            .find(|p| p.name == "wall")
            .map(|p| p.value)
    });

    let t_eff = if bvh_wall.is_finite() {
        param_wall.map_or(bvh_wall, |pw| bvh_wall.min(pw))
    } else {
        param_wall.unwrap_or(min_dim)
    }
    .clamp(0.6, min_dim.max(0.6));

    let load_n = inputs.load_n.max(0.1);
    let span = (max_dim * 0.55).max(4.0);
    let mat_props = FilamentKind::from_material_str(&doc.material).props();
    let (yield_xy_mpa, yield_z_mpa, modulus_mpa) = {
        let up = doc.material.to_ascii_uppercase();
        if up.contains("6061") || up.contains("7075") || up.contains("ALUM") {
            (AL6061_YIELD_MPA, AL6061_YIELD_MPA, AL6061_MODULUS_MPA)
        } else if up.contains("PETG") || up.is_empty() {
            (PETG_YIELD_XY_MPA, PETG_YIELD_Z_MPA, PETG_MODULUS_MPA)
        } else {
            (
                mat_props.yield_xy_mpa as f32,
                mat_props.yield_z_mpa as f32,
                mat_props.e_xy_mpa as f32,
            )
        }
    };

    // Account for hollow/multi-part cross-section solidness so stiffening internal walls/ribs
    // smoothly improves section modulus and bending stiffness during DAG gradient sweeps.
    let printed_vol_mm3: f32 = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.volume_mm3.max(0.0))
        .sum();
    let bbox_vol_mm3 = (size.x * size.y * size.z).max(1.0);
    let fill_factor = if printed_vol_mm3 > 1.0 {
        (printed_vol_mm3 / bbox_vol_mm3).clamp(0.08, 1.0).cbrt()
    } else {
        1.0
    };

    let b_sec = (mid_dim * fill_factor).max(t_eff);
    let z_mod = (b_sec * t_eff * t_eff) / 6.0;
    let i_sec = (b_sec * t_eff.powi(3)) / 12.0;

    let sigma_bend = 1.35 * (load_n * span) / z_mod.max(1e-3);
    let tau_shear = load_n / (b_sec * t_eff).max(1e-3);
    let peak_stress_mpa = (sigma_bend * sigma_bend + 3.0 * tau_shear * tau_shear).sqrt();
    let deflection_mm = (load_n * span.powi(3)) / (3.0 * modulus_mpa * i_sec.max(1e-3));

    let safety_factor_xy = (yield_xy_mpa / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (yield_z_mpa / peak_stress_mpa.max(0.01)).min(99.9);
    let crit = critical_face
        .or_else(|| mesh.faces.first().map(|f| f.path.clone()))
        .unwrap_or_else(|| "part.body".into());

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa,
        yield_z_mpa,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face: crit.clone(),
        swept_collision: false,
        swept_note: "Static declarative B-rep geometry".into(),
        summary: format!(
            "Estimated cantilever beam check (t_min={t_eff:.2} mm, span={span:.1} mm, {load_n:.0} N): peak {peak_stress_mpa:.1} MPa on {crit} (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2}, δ {deflection_mm:.3} mm)."
        ),
        passed: safety_factor_z >= 1.5,
    }
}

fn simulate_external(mesh: &SceneMesh, inputs: &SimInputs) -> SimReport {
    let size = mesh.bounds.size();
    let l = size.x.max(size.y).max(size.z).max(10.0);
    let t = size.x.min(size.y).min(size.z).max(2.0);
    let b = ((size.x + size.y + size.z) - l - t).max(t);
    let load_n = inputs.load_n.max(0.1);
    let z_mod = (b * t * t) / 6.0;
    let i_sec = (b * t * t * t) / 12.0;
    let peak_stress_mpa = (load_n * l * 0.5) / z_mod.max(1e-3);
    let deflection_mm = (load_n * (l * 0.5).powi(3)) / (3.0 * PETG_MODULUS_MPA * i_sec.max(1e-3));
    let safety_factor_xy = (PETG_YIELD_XY_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let safety_factor_z = (PETG_YIELD_Z_MPA / peak_stress_mpa.max(0.01)).min(99.9);
    let critical_face = mesh
        .faces
        .first()
        .map(|f| f.path.clone())
        .unwrap_or_else(|| "external.body".into());

    SimReport {
        peak_stress_mpa,
        yield_xy_mpa: PETG_YIELD_XY_MPA,
        yield_z_mpa: PETG_YIELD_Z_MPA,
        safety_factor_xy,
        safety_factor_z,
        deflection_mm,
        critical_face,
        swept_collision: false,
        swept_note: "Static imported geometry".into(),
        summary: format!(
            "Estimated bounding-section bending at {load_n:.0} N: peak {peak_stress_mpa:.1} MPa (XY SF {safety_factor_xy:.2}, Z-layer SF {safety_factor_z:.2})."
        ),
        passed: safety_factor_z >= 1.5,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts_lang::{
        build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
        sample_electronics_enclosure_source,
    };

    #[test]
    fn bearing_block_anisotropic_z_yield_is_lower_than_xy() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let rep = simulate(&doc, &mesh, &params, &SimInputs::default());
        assert!(rep.passed, "default bearing block should pass sim");
        assert_eq!(rep.critical_face, "housing.tower");
        assert!(rep.safety_factor_z < rep.safety_factor_xy);
        assert!(rep.peak_stress_mpa > 1.0 && rep.deflection_mm > 0.0);

        let mut thin = params.clone();
        thin.insert("wall".into(), 2.8);
        let high_load = SimInputs {
            load_n: 65.0,
            ..SimInputs::default()
        };
        let fail_rep = simulate(&doc, &mesh, &thin, &high_load);
        assert!(fail_rep.safety_factor_xy > 1.0);
        assert!(fail_rep.safety_factor_z < 1.0);
        assert!(!fail_rep.passed);
    }

    #[test]
    fn cable_clip_swept_collision_and_snap_stress() {
        let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 45.0).unwrap();

        let ok = simulate(
            &doc,
            &mesh,
            &params,
            &SimInputs {
                latch_angle_deg: 45.0,
                ..SimInputs::default()
            },
        );
        assert!(ok.passed);
        assert!(!ok.swept_collision);
        assert!(ok.critical_face == "latch.lip" || ok.critical_face == "clamp.neck");

        let clash = simulate(
            &doc,
            &mesh,
            &params,
            &SimInputs {
                latch_angle_deg: 135.0,
                ..SimInputs::default()
            },
        );
        assert!(clash.swept_collision);
        assert!(!clash.passed);
    }

    #[test]
    fn electronics_enclosure_and_declarative_orthotropic_sim() {
        let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
        let eparams = edoc.current_params();
        let emesh = build_scene_for_doc(&edoc, &BTreeMap::new(), 0.0).unwrap();
        let erep = simulate(&edoc, &emesh, &eparams, &SimInputs::default());
        assert!(
            erep.passed,
            "default enclosure should pass sim: {}",
            erep.summary
        );
        assert!(erep.safety_factor_z < erep.safety_factor_xy);
        assert!(erep.critical_face == "lid.top" || erep.critical_face == "body.boss[0]");

        // Declarative thick bracket passes; thin shelled cantilever fails under heavy load
        let ddoc = parse_parts(
            "parts 1\nname = \"Cantilever\"\npart arm {\n  box(60 mm, 24 mm, 8 mm)\n}\n",
            None,
        )
        .unwrap();
        let dmesh = build_scene_for_doc(&ddoc, &BTreeMap::new(), 0.0).unwrap();
        let drep = simulate(&ddoc, &dmesh, &BTreeMap::new(), &SimInputs::default());
        assert!(drep.passed, "8 mm thick arm should pass: {}", drep.summary);
        assert!(drep.safety_factor_z < drep.safety_factor_xy);

        let thin_doc = parse_parts(
            "parts 1\nname = \"Thin Shell\"\npart tray {\n  box(60 mm, 24 mm, 14 mm) |> shell(1.2 mm, 1.2 mm)\n}\n",
            None,
        )
        .unwrap();
        let thin_mesh = build_scene_for_doc(&thin_doc, &BTreeMap::new(), 0.0).unwrap();
        let thin_rep = simulate(
            &thin_doc,
            &thin_mesh,
            &BTreeMap::new(),
            &SimInputs::default(),
        );
        assert!(thin_rep.safety_factor_z < thin_rep.safety_factor_xy);
        assert!(
            !thin_rep.passed,
            "thin 1.2 mm cantilevered shell should fail 35 N load"
        );
    }
}
