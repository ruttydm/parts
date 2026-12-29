#![forbid(unsafe_code)]

//! Shared v2.0 multi-physics orchestration bridging `parts-lang`, `parts-sim`,
//! `parts-proof`, `parts-fab`, and `parts-view` for CLI, MCP, and desktop `AppState`.

use parts_fab::{
    CamMoveKind, CamOpKind, CamOptions, CamProgram, CncPostProcessor, ExportedRoadKind,
    SeamStyle, SliceOptions, StockSpec, WarpDisplacementSample, extract_toolpath_field,
    plan_cnc_cam,
};
use parts_geom::{
    Aabb, CreepageReport, HarnessReport, PartKind, PortCutoutEnvelope, SceneMesh, StressField,
    StressZone, ThermalSourceSite, Vec3, check_pcb_creepage, parse_kicad_pcb,
};
use parts_lang::{ModelKind, PartDoc, load_doc_boards};
use parts_proof::{
    BoreOrientation, CalibrationProfile, DiagnosticCode, MonteCarloReport, Severity,
    run_monte_carlo_stackup, stack_from_calibrated_fit, stack_from_iso286,
};
use parts_sim::{
    BedSurfaceKind, BoltedFlangeReport, BoltedFlangeSpec, BucklingReport, ChtConfig, ChtReport,
    ConstraintMargin, CoolingFan, CylinderMagnet, DesignEvaluation, DropSurface, DropTestReport,
    DropTestSpec, FilamentKind, HeatSource, HyperelasticModel, LbmDuctReport,
    LbmDuctSpec, LivingHingeReport, LivingHingeSpec, MagnetGrade, MagnetPullReport,
    MetricFastenerSize, MillingCutSpec, MillingPhysicsReport, ModalVibrationReport,
    ModelGradientReport, NonlinearSnapReport, NonlinearSnapSpec, ParamBound, PlasticMaterial,
    PrintOrientation, RoadVoxelKind, SimInputs, SolveConfig, SolveObjective, SolveReport,
    ThermalMaterial, ThermalPolymerKind, ToolpathFeaConfig, ToolpathFeaResult, ToolpathField,
    ToolpathRoadSample, WarpConfig, WarpReport, WorkpieceAlloy, analyze_milling_cut,
    compute_model_gradients, hall_sensor_trigger_gap_mm, magnet_pull_force_steel_keeper_n,
    simulate_drop_test, simulate_print_warpage, solve_bolted_flange_contact,
    solve_column_buckling_loaded, solve_conjugate_heat_transfer_on_mesh,
    solve_lbm_duct_cfd_on_mesh, solve_mesh_modal_vibration, solve_nonlinear_snap_fit,
    solve_parametric_design, solve_toolpath_exact_fea, solve_tpu_living_hinge,
};
use parts_view::{
    CamPreviewOverlay, ComputeBackend, GpuPhysicsCompute, LbmGpuConfig, THERMAL_MASK_AIR,
    THERMAL_MASK_FIXED_TEMP, THERMAL_MASK_SOLID, ThermalGpuConfig,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::TAU;
use std::fmt::Write as _;
use std::path::Path;

/// Combined GPU-compute + FVM Conjugate Heat Transfer + D3Q19 LBM CFD output.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalCfdBundle {
    pub compute_backend: String,
    pub compute_adapter: String,
    pub gpu_lbm_max_speed_mps: f32,
    pub gpu_thermal_max_c: f32,
    pub cht: ChtReport,
    pub cfd: LbmDuctReport,
    pub passed: bool,
}

/// Magnetostatics & Hall sensor trigger report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MagneticsBundle {
    pub spec: String,
    pub target_face: String,
    pub grade: MagnetGrade,
    pub diameter_mm: f64,
    pub thickness_mm: f64,
    pub air_gap_mm: f64,
    pub min_required_pull_n: f64,
    pub pull: MagnetPullReport,
    pub hall_trigger_5mt_mm: f64,
    pub passed: bool,
}

/// Combined toolpath-exact slicing -> road extraction -> anisotropic H8 FEA bundle.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolpathExactBundle {
    pub sliced_layers: usize,
    pub exported_roads: usize,
    pub exported_seams: usize,
    pub result: ToolpathFeaResult,
    pub passed: bool,
}

/// Combined nonlinear large-deformation & multi-body contact bundle.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NonlinearSuiteReport {
    pub snap_fit: NonlinearSnapReport,
    pub living_hinge: LivingHingeReport,
    pub buckling: BucklingReport,
    pub bolted_flange: BoltedFlangeReport,
    pub passed: bool,
    pub summary: String,
}

fn param_f64(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str, fallback: f64) -> f64 {
    if let Some(&v) = params.get(key) {
        return f64::from(v);
    }
    doc.params
        .iter()
        .find(|p| p.name == key)
        .map(|p| f64::from(p.value))
        .unwrap_or(fallback)
}

fn thermal_material_for_doc(doc: &PartDoc) -> ThermalMaterial {
    let up = doc.material.to_ascii_uppercase();
    if up.contains("6061") || up.contains("ALUM") {
        ThermalMaterial::Al6061
    } else if up.contains("COPPER") {
        ThermalMaterial::Copper
    } else if up.contains("PA12") || up.contains("CF") || up.contains("NYLON") {
        ThermalMaterial::Pa12Cf
    } else if up.contains("PLA") {
        ThermalMaterial::Pla
    } else if up.contains("ASA") || up.contains("ABS") {
        ThermalMaterial::Asa
    } else {
        ThermalMaterial::Petg
    }
}

fn extract_must_temp_limit(doc: &PartDoc, target_substr: &str, fallback: f64) -> f64 {
    for r in &doc.must_rules {
        let low = r.raw.to_ascii_lowercase();
        if low.contains("keep ")
            && low.contains(target_substr)
            && let Some((_, rhs)) = low.split_once(" below ")
            && let Some(tok) = rhs.split_whitespace().next()
            && let Ok(v) = tok.parse::<f64>()
        {
            return v;
        }
    }
    fallback
}

fn extract_must_freq_limit(doc: &PartDoc, fallback: f64) -> f64 {
    for r in &doc.must_rules {
        let low = r.raw.to_ascii_lowercase();
        if let Some((_, rhs)) = low.split_once("resonate above ")
            && let Some(tok) = rhs.split_whitespace().next()
            && let Ok(v) = tok.parse::<f64>()
        {
            return v;
        }
    }
    fallback
}

fn extract_must_pull_limit(doc: &PartDoc, fallback: f64) -> f64 {
    for r in &doc.must_rules {
        let low = r.raw.to_ascii_lowercase();
        if let Some((_, rhs)) = low.split_once("must pull ")
            && let Some(tok) = rhs.split_whitespace().next()
            && let Ok(v) = tok.parse::<f64>()
        {
            return v;
        }
    }
    fallback
}

/// Returns `true` iff `doc` explicitly declares at least one `heat` source, an ECAD `board`
/// with thermal ICs / power dissipation, or is the flagship forced-air `ActuatorPod` model.
pub fn doc_has_thermal_source(doc: &PartDoc) -> bool {
    !doc.heat_sources.is_empty()
        || !doc.boards.is_empty()
        || matches!(doc.model_kind, ModelKind::ActuatorPod)
}

/// Build a physically consistent [`ChtConfig`] from `.parts` multi-physics declarations and params.
pub fn build_cht_config(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
) -> ChtConfig {
    build_cht_config_with_power(doc, mesh, params, None)
}

/// Build a [`ChtConfig`] with an optional explicit test heat load override (`override_heat_w`, W).
pub fn build_cht_config_with_power(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    override_heat_w: Option<f64>,
) -> ChtConfig {
    let sz = mesh.bounds.size();
    let loaded_boards = if !doc.boards.is_empty() {
        load_doc_boards(doc, None)
    } else {
        Vec::new()
    };
    let board_thermal_sites: Vec<(String, ThermalSourceSite)> = loaded_boards
        .iter()
        .flat_map(|(alias, b, _)| {
            b.thermal_sources
                .iter()
                .cloned()
                .map(move |ts| (alias.clone(), ts))
        })
        .collect();

    let power_w = override_heat_w
        .filter(|w| w.is_finite() && *w > 0.0)
        .unwrap_or_else(|| {
            if !doc.heat_sources.is_empty() {
                doc.heat_sources
                    .iter()
                    .map(|h| f64::from(h.power_w.max(0.0)))
                    .sum::<f64>()
                    .max(0.1)
            } else if !board_thermal_sites.is_empty() {
                let site_sum: f64 = board_thermal_sites
                    .iter()
                    .map(|(_, ts)| f64::from(ts.power_watts.max(0.0)))
                    .sum();
                let decl_sum: f64 = doc
                    .boards
                    .iter()
                    .map(|b| f64::from(b.heat_w.max(0.0)))
                    .sum();
                site_sum.max(decl_sum).max(0.5)
            } else if !doc.boards.is_empty() {
                doc.boards
                    .iter()
                    .map(|b| f64::from(b.heat_w.max(0.0)))
                    .sum::<f64>()
                    .max(1.0)
            } else if matches!(doc.model_kind, ModelKind::ActuatorPod) {
                15.0
            } else {
                10.0
            }
        });

    let (heat_face, heat_area_mm2) = if let Some(h) = doc.heat_sources.first() {
        (h.target_face.clone(), 225.0)
    } else if let Some((alias, ts)) = board_thermal_sites
        .iter()
        .max_by(|a, b| a.1.power_watts.total_cmp(&b.1.power_watts))
    {
        (
            format!("{alias}.{}", ts.refdes.to_ascii_lowercase()),
            f64::from(ts.footprint_area_mm2.max(25.0)),
        )
    } else if let Some(b) = doc.boards.first() {
        (format!("{}.soc", b.alias), 225.0)
    } else {
        ("pcb_soc.die".into(), 225.0)
    };

    let decl_cfm = doc
        .fans
        .first()
        .map(|f| f64::from(f.flow_cfm))
        .unwrap_or(if !doc.boards.is_empty() { 4.0 } else { 6.5 });
    let flow_cfm = param_f64(doc, params, "fan_cfm", decl_cfm).clamp(0.0, 24.0);
    let fan_name = doc
        .fans
        .first()
        .map(|f| f.spec.clone())
        .unwrap_or_else(|| "4010-axial".into());

    let wall_mm = param_f64(
        doc,
        params,
        "wall",
        param_f64(doc, params, "housing_wall", 3.2),
    )
    .clamp(1.2, 8.0);
    let fin_count = param_f64(
        doc,
        params,
        "fin_count",
        if mesh.parts.iter().any(|p| p.name.contains("fin")) {
            12.0
        } else {
            6.0
        },
    )
    .round()
    .clamp(3.0, 14.0) as usize;
    let fin_height_mm = param_f64(
        doc,
        params,
        "fin_height",
        param_f64(doc, params, "fin_h", 14.0),
    )
    .clamp(4.0, 22.0);
    let max_soc_c = extract_must_temp_limit(doc, "die", extract_must_temp_limit(doc, "soc", 75.0));
    let max_wall_c = extract_must_temp_limit(doc, "wall", 60.0);

    let has_heatsink = matches!(doc.model_kind, ModelKind::ActuatorPod)
        || mesh
            .parts
            .iter()
            .any(|p| p.name.contains("heatsink") || p.name.contains("fin"));

    ChtConfig {
        enclosure_length_mm: f64::from(sz.x.max(40.0)),
        enclosure_width_mm: f64::from(sz.y.max(30.0)),
        enclosure_height_mm: f64::from(sz.z.max(20.0)),
        wall_thickness_mm: wall_mm,
        housing_material: thermal_material_for_doc(doc),
        heatsink_material: if has_heatsink {
            Some(ThermalMaterial::Al6061)
        } else {
            None
        },
        heatsink_base_mm: [40.0, 40.0, 3.0],
        fin_count,
        fin_height_mm,
        fin_thickness_mm: 1.6,
        heat_source: HeatSource {
            name: heat_face,
            power_w,
            area_mm2: heat_area_mm2,
            max_junction_c: max_soc_c,
            r_jc_k_per_w: 0.55,
        },
        fan: CoolingFan {
            name: fan_name,
            flow_cfm,
            duct_area_mm2: 1100.0,
        },
        ambient_c: 25.0,
        max_wall_temp_c: max_wall_c,
    }
}

/// Run real `wgpu` (`parts_view::GpuPhysicsCompute`) LBM + Thermal kernels alongside the
/// coupled 3D D3Q19 LBM duct solver and 3D FVM Conjugate Heat Transfer solver mapped onto `mesh`.
pub fn run_thermal_and_cfd(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
) -> ThermalCfdBundle {
    run_thermal_and_cfd_with_power(doc, mesh, params, None)
}

/// Run thermal CHT + LBM CFD with an optional explicit heat load override (`override_heat_w`, W).
pub fn run_thermal_and_cfd_with_power(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    override_heat_w: Option<f64>,
) -> ThermalCfdBundle {
    let cht_cfg = build_cht_config_with_power(doc, mesh, params, override_heat_w);

    // 1. Execute real wgpu/CPU-fallback GPU compute pipelines on compact representative duct & slab
    let gpu = GpuPhysicsCompute::new();
    let backend_label = match gpu.backend() {
        ComputeBackend::WgpuGpu => "wgpu-gpu",
        ComputeBackend::CpuFallback => "cpu-fallback",
    }
    .to_string();
    let adapter_name = gpu.adapter_name().to_string();

    let (nx, ny, nz) = (20u32, 8u32, 8u32);
    let n_cells = (nx * ny * nz) as usize;
    let mut lbm_mask = vec![0u32; n_cells];
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                if y == 0 || y == ny - 1 || z == 0 || z == nz - 1 {
                    lbm_mask[((z * ny + y) * nx + x) as usize] = 1;
                }
            }
        }
    }
    let lbm_gpu_cfg = LbmGpuConfig {
        nx,
        ny,
        nz,
        dx_mm: 4.0,
        u_inlet_lat: 0.04,
        tau: 0.85,
        steps: 40,
        solid_mask: lbm_mask,
    };
    let gpu_lbm_max_speed_mps = gpu
        .run_lbm_d3q19(&lbm_gpu_cfg)
        .map(|r| r.max_speed_mps)
        .unwrap_or(0.0);

    let (tnx, tny, tnz) = (8u32, 8u32, 4u32);
    let tn = (tnx * tny * tnz) as usize;
    let mut t_mask = vec![THERMAL_MASK_SOLID; tn];
    let mut t_k = vec![167.0_f32; tn];
    let mut t_q = vec![0.0_f32; tn];
    let mut t_h = vec![45.0_f32; tn];
    for z in 0..tnz {
        for y in 0..tny {
            for x in 0..tnx {
                let idx = ((z * tny + y) * tnx + x) as usize;
                if z == tnz - 1 {
                    t_mask[idx] = THERMAL_MASK_AIR;
                    t_k[idx] = 0.0265;
                } else if z == 0 && (2..6).contains(&x) && (2..6).contains(&y) {
                    t_mask[idx] = THERMAL_MASK_FIXED_TEMP;
                    t_q[idx] = 62.0;
                } else {
                    t_q[idx] = 2.0e6;
                }
                t_h[idx] = 50.0;
            }
        }
    }
    let thermal_gpu_cfg = ThermalGpuConfig {
        nx: tnx,
        ny: tny,
        nz: tnz,
        dx_mm: 4.0,
        ambient_c: 25.0,
        steps: 60,
        conductivity: t_k,
        heat_src: t_q,
        h_conv: t_h,
        solid_mask: t_mask,
    };
    let gpu_thermal_max_c = gpu
        .run_thermal_jacobi(&thermal_gpu_cfg)
        .map(|r| r.max_temp_c)
        .unwrap_or(25.0);

    // 2. Full 3D D3Q19 LBM duct CFD mapped onto `mesh.vertices` for `RenderMode::FlowVelocity`
    let duct_spec = LbmDuctSpec {
        length_mm: cht_cfg.enclosure_length_mm.clamp(30.0, 160.0),
        width_mm: (cht_cfg.enclosure_width_mm - 2.0 * cht_cfg.wall_thickness_mm).clamp(14.0, 60.0),
        height_mm: (cht_cfg.enclosure_height_mm - 2.0 * cht_cfg.wall_thickness_mm)
            .clamp(12.0, 48.0),
        is_circular: false,
        flow_rate_cfm: cht_cfg.fan.flow_cfm.max(0.25),
        grid_ny: 12,
        max_steps: 1500,
        ..LbmDuctSpec::default()
    };
    let cfd = solve_lbm_duct_cfd_on_mesh(&duct_spec, mesh);

    // 3. Coupled 3D FVM Conjugate Heat Transfer mapped onto `mesh.vertices` for `RenderMode::Thermal`
    let cht = solve_conjugate_heat_transfer_on_mesh(&cht_cfg, mesh);
    let passed = cht.passed && cfd.converged;

    ThermalCfdBundle {
        compute_backend: backend_label,
        compute_adapter: adapter_name,
        gpu_lbm_max_speed_mps,
        gpu_thermal_max_c,
        cht,
        cfd,
        passed,
    }
}

/// Parse magnet grade & cylinder size from a `.parts` `magnet` declaration (default: N52 Ø6×3 mm).
pub fn parse_magnet_from_doc(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
) -> (String, String, CylinderMagnet, f64) {
    let (spec_str, face_str) = doc
        .magnets
        .first()
        .map(|m| (m.spec.clone(), m.target_face.clone()))
        .unwrap_or_else(|| ("N52 6x3".to_string(), "mag_lid.magnet".to_string()));

    let up = spec_str.to_ascii_uppercase();
    let grade = if up.contains("N52") {
        MagnetGrade::N52
    } else if up.contains("N48") {
        MagnetGrade::N48
    } else if up.contains("N42") {
        MagnetGrade::N42
    } else if up.contains("N35") {
        MagnetGrade::N35
    } else if up.contains("FERRITE") || up.contains("C8") {
        MagnetGrade::FerriteC8
    } else {
        MagnetGrade::N52
    };

    let mut d_mm = 6.0_f64;
    let mut t_mm = 3.0_f64;
    for tok in spec_str.split_whitespace() {
        let low = tok.to_ascii_lowercase();
        if let Some((a, b)) = low.split_once('x').or_else(|| low.split_once('×'))
            && let (Ok(dv), Ok(tv)) = (
                a.trim_start_matches(['ø', 'Ø', 'd']).parse::<f64>(),
                b.trim_end_matches("mm").parse::<f64>(),
            )
            && dv > 0.5
            && tv > 0.5
        {
            d_mm = dv;
            t_mm = tv;
            break;
        }
    }

    let air_gap_mm = param_f64(doc, params, "magnet_gap", 0.40).clamp(0.0, 10.0);
    let mag = CylinderMagnet::axial_z(grade, d_mm, t_mm);
    (spec_str, face_str, mag, air_gap_mm)
}

/// Run Biot–Savart / method-of-images magnet pull force & Hall-effect trigger gap analysis.
pub fn run_magnetics(doc: &PartDoc, params: &BTreeMap<String, f32>) -> MagneticsBundle {
    let (spec, target_face, mag, air_gap_mm) = parse_magnet_from_doc(doc, params);
    let pull = magnet_pull_force_steel_keeper_n(&mag, air_gap_mm, 3.0);
    let hall_trigger_5mt_mm = hall_sensor_trigger_gap_mm(&mag, 5.0);
    let min_req = extract_must_pull_limit(doc, 2.0);
    let passed = pull.pull_force_n >= min_req;

    MagneticsBundle {
        spec,
        target_face,
        grade: mag.grade,
        diameter_mm: mag.diameter_mm,
        thickness_mm: mag.thickness_mm,
        air_gap_mm,
        min_required_pull_n: min_req,
        pull,
        hall_trigger_5mt_mm,
        passed,
    }
}

/// Run Lanczos modal vibration (`f1..f10`) + Klipper Input Shaper recommendation mapped onto `mesh`.
pub fn run_modal(doc: &PartDoc, mesh: &SceneMesh) -> ModalVibrationReport {
    let up = doc.material.to_ascii_uppercase();
    let (e_mpa, rho) = if up.contains("6061") || up.contains("ALUM") {
        (69_000.0, 2.70)
    } else if up.contains("PA12") || up.contains("CF") || up.contains("NYLON") {
        (4_500.0, 1.24)
    } else if up.contains("PLA") {
        (3_100.0, 1.24)
    } else {
        (2_100.0, 1.27)
    };
    let min_hz = extract_must_freq_limit(doc, 180.0);
    solve_mesh_modal_vibration(mesh, e_mpa, rho, min_hz)
}

/// Run explicit 14-orientation symplectic Velocity-Verlet drop-test simulation onto concrete.
pub fn run_drop_test(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    drop_height_m: f64,
) -> DropTestReport {
    let sz = mesh.bounds.size();
    let wall_mm = param_f64(doc, params, "wall", 3.2).clamp(1.2, 8.0);
    let up = doc.material.to_ascii_uppercase();
    let (e_mpa, yield_mpa) = if up.contains("6061") || up.contains("ALUM") {
        (69_000.0, 276.0)
    } else if up.contains("PA12") || up.contains("CF") || up.contains("NYLON") {
        (4_500.0, 42.0)
    } else if up.contains("PLA") {
        (3_100.0, 32.0)
    } else {
        (2_100.0, 26.0)
    };
    let mass_g = f64::from(mesh.total_mass_g).clamp(25.0, 2_000.0);
    let spec = DropTestSpec {
        drop_height_m: drop_height_m.clamp(0.1, 5.0),
        mass_g,
        dims_mm: [
            f64::from(sz.x.max(20.0)),
            f64::from(sz.y.max(20.0)),
            f64::from(sz.z.max(12.0)),
        ],
        wall_thickness_mm: wall_mm,
        part_e_mpa: e_mpa,
        part_nu: 0.35,
        part_yield_mpa: yield_mpa,
        surface: DropSurface::Concrete,
        boss_od_mm: 8.5,
        boss_id_mm: 3.4,
        boss_count: 4,
        internal_mass_ratio: 0.35,
        restitution: 0.50,
        dt_s: 1e-6,
        min_boss_sf: 1.5,
    };
    simulate_drop_test(&spec)
}

/// Run deterministic Monte Carlo tolerance + thermal CTE stackup simulation (`N` samples).
pub fn run_montecarlo(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
    sample_count: usize,
) -> MonteCarloReport {
    let n = sample_count.clamp(100, 100_000);
    let vcal = cal
        .bore_calibration_for(BoreOrientation::Vertical)
        .unwrap_or_else(|| parts_proof::BoreCalibration::new(cal.xy_hole_shrink_mm, 0.02));
    let hcal = cal
        .bore_calibration_for(BoreOrientation::Horizontal)
        .unwrap_or_else(|| parts_proof::BoreCalibration::new(cal.xy_hole_shrink_mm, 0.02));

    let spec = match doc.model_kind {
        ModelKind::ServoBracket => {
            stack_from_iso286("Servo Bearing Bore H7/g6", 20.0, "H7/g6", [15.0, 55.0], n)
                .unwrap_or_else(|_| {
                    stack_from_calibrated_fit(
                        "Fallback Bore Stackup",
                        20.0,
                        0.02,
                        0.01,
                        0.01,
                        [0.0, 0.05],
                        [15.0, 55.0],
                        n,
                    )
                })
        }
        ModelKind::BearingBlock => {
            let bore_d = param_f64(doc, params, "bore_d", 22.20);
            stack_from_calibrated_fit(
                "608-2RS Bearing Seat Stackup (15..45 °C)",
                22.0,
                bore_d - 22.0 - f64::from(hcal.undersize_mm),
                f64::from(hcal.repeatability_mm.max(0.015)),
                0.005,
                [0.02, 0.28],
                [15.0, 45.0],
                n,
            )
        }
        ModelKind::ActuatorPod => stack_from_calibrated_fit(
            "Actuator Pod M3 Flange Bore Stackup (15..55 °C)",
            3.0,
            3.40 - 3.0 - f64::from(vcal.undersize_mm),
            f64::from(vcal.repeatability_mm.max(0.02)),
            0.07,
            [0.10, 0.65],
            [15.0, 55.0],
            n,
        ),
        _ => stack_from_calibrated_fit(
            format!("{} Calibrated M3 Bore Stackup (15..55 °C)", doc.title),
            3.0,
            3.40 - 3.0 - f64::from(vcal.undersize_mm),
            f64::from(vcal.repeatability_mm.max(0.02)),
            0.07,
            [0.10, 0.65],
            [15.0, 55.0],
            n,
        ),
    };
    run_monte_carlo_stackup(&spec)
}

/// Slice via `parts-fab` using default options, extract exact road & seam deposition field,
/// convert into `parts_sim::ToolpathField`, and execute toolpath-exact anisotropic H8 FEA.
pub fn run_toolpath_exact_fea(
    doc: &PartDoc,
    mesh: &SceneMesh,
    load_n: f32,
) -> ToolpathExactBundle {
    let mut slice_opts = SliceOptions::for_doc(doc);
    slice_opts.supports = false;
    slice_opts.infill_density = 0.25;
    run_toolpath_exact_fea_with_options(doc, mesh, load_n, &slice_opts)
}

/// Slice via `parts-fab` respecting the active Build It [`SliceOptions`] (`seam_style`,
/// `infill_pattern`, `support_style`, `supports`, `wall_loops`, `infill_density`), then run
/// toolpath-exact seam-aware anisotropic H8 FEA. Switching `Aligned` → `Scarf` upgrades seam
/// road voxels to `RoadVoxelKind::ScarfSeam`, visibly improving Seam SF.
pub fn run_toolpath_exact_fea_with_options(
    doc: &PartDoc,
    mesh: &SceneMesh,
    load_n: f32,
    base_opts: &SliceOptions,
) -> ToolpathExactBundle {
    let mut slice_opts = base_opts.clone();
    slice_opts.infill_density = slice_opts.infill_density.clamp(0.15, 1.0);
    let build = parts_fab::slice_model(doc, mesh, &slice_opts);
    let exported = extract_toolpath_field(&build);

    // Map sliced build-plate coordinates back into model-space coordinates so every deposited
    // perimeter, infill road, bridge, aligned seam, and scarf seam aligns with the H8 mesh voxels.
    let mut part_bounds = Aabb::EMPTY;
    for p in &mesh.parts {
        if matches!(p.kind, PartKind::Printed) && p.bounds.is_valid() {
            part_bounds.include_aabb(p.bounds);
        }
    }
    if !part_bounds.is_valid() {
        part_bounds = mesh.bounds;
    }
    let (shift_x, shift_y, shift_z) = if let Some(pl) = build
        .plates
        .first()
        .filter(|pl| pl.placements.len() == 1)
        .and_then(|pl| pl.placements.first())
    {
        let p_min_z = mesh
            .parts
            .iter()
            .find(|p| p.part_id == pl.part_id)
            .map(|p| p.bounds.min.z)
            .unwrap_or(part_bounds.min.z);
        (-pl.offset_xy[0], -pl.offset_xy[1], p_min_z)
    } else if !exported.segments.is_empty() {
        let mut rmin = [f32::INFINITY; 3];
        let mut rmax = [f32::NEG_INFINITY; 3];
        for seg in &exported.segments {
            for k in 0..3 {
                rmin[k] = rmin[k].min(seg.center[k]);
                rmax[k] = rmax[k].max(seg.center[k]);
            }
        }
        let rc = [0.5 * (rmin[0] + rmax[0]), 0.5 * (rmin[1] + rmax[1])];
        let pc = part_bounds.center();
        (pc.x - rc[0], pc.y - rc[1], part_bounds.min.z - rmin[2])
    } else {
        (0.0, 0.0, 0.0)
    };

    // Subsample if huge to keep voxel-to-road assignment fast while preserving every road class
    let stride = (exported.segments.len() / 6_000).max(1);
    let mut roads = Vec::with_capacity(exported.segments.len() / stride + 1);
    for (idx, seg) in exported.segments.iter().enumerate() {
        if idx % stride != 0
            && !matches!(
                seg.kind,
                ExportedRoadKind::Seam | ExportedRoadKind::ScarfSeam | ExportedRoadKind::Bridge
            )
        {
            continue;
        }
        let kind = match seg.kind {
            ExportedRoadKind::OuterPerimeter => RoadVoxelKind::OuterPerimeter,
            ExportedRoadKind::InnerPerimeter => RoadVoxelKind::InnerPerimeter,
            ExportedRoadKind::Infill => RoadVoxelKind::Infill,
            ExportedRoadKind::Bridge => RoadVoxelKind::Bridge,
            ExportedRoadKind::Seam => RoadVoxelKind::Seam,
            ExportedRoadKind::ScarfSeam => RoadVoxelKind::ScarfSeam,
        };
        roads.push(ToolpathRoadSample {
            center: [
                seg.center[0] + shift_x,
                seg.center[1] + shift_y,
                seg.center[2] + shift_z,
            ],
            tangent_xy: seg.tangent_xy,
            kind,
            infill_density: if kind == RoadVoxelKind::Infill {
                slice_opts.infill_density
            } else {
                1.0
            },
            layer_z: seg.z_mm + shift_z,
        });
    }

    let seam_points: Vec<[f32; 3]> = exported
        .seams
        .iter()
        .map(|s| [s.pos[0] + shift_x, s.pos[1] + shift_y, s.pos[2] + shift_z])
        .collect();
    let mut sim_field = ToolpathField {
        roads,
        seam_points,
        layer_height_mm: exported.layer_height_mm.max(0.1),
        nozzle_mm: doc.nozzle_mm.max(0.2),
    };
    if slice_opts.seam_style == SeamStyle::Scarf {
        sim_field = sim_field.with_scarf_seams();
    }

    let cfg = ToolpathFeaConfig {
        material: FilamentKind::from_material_str(&doc.material),
        orientation: PrintOrientation::UprightZ,
        load_n: load_n.max(1.0),
        target_voxels_longest: 16,
        required_safety_factor: 1.5,
        spool_override: None,
    };
    let result = solve_toolpath_exact_fea(doc, mesh, &sim_field, &cfg);
    let passed = result.passed;

    ToolpathExactBundle {
        sliced_layers: exported.layer_count,
        exported_roads: exported.segments.len(),
        exported_seams: exported.seams.len(),
        result,
        passed,
    }
}

/// Run nonlinear large-deformation suite: Riks snap-fit + J2 cyclic set, TPU hyperelastic
/// living hinge, geometric-stiffness column buckling, and VDI 2230 bolted flange contact.
pub fn run_nonlinear_suite(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    load_n: f32,
) -> NonlinearSuiteReport {
    let wall_mm = param_f64(doc, params, "wall", 3.6).clamp(1.6, 7.0);
    let width_mm = param_f64(doc, params, "width", 16.0).clamp(8.0, 28.0);
    let snap_mat = match doc.material.to_ascii_uppercase().as_str() {
        s if s.contains("PA12") || s.contains("CF") => PlasticMaterial::pa12_cf(),
        s if s.contains("6061") => PlasticMaterial::al6061_t6(),
        _ => PlasticMaterial::petg(),
    };

    let snap_spec = match doc.model_kind {
        ModelKind::CableClip => NonlinearSnapSpec {
            beam_length_mm: (param_f64(doc, params, "cable", 6.5) + 12.0).clamp(14.0, 26.0),
            width_mm,
            base_thickness_mm: (wall_mm * 0.55).clamp(1.8, 3.0),
            tip_thickness_mm: (wall_mm * 0.35).clamp(1.1, 2.0),
            undercut_mm: 1.4,
            lead_angle_deg: 28.0,
            return_angle_deg: 62.0,
            friction_mu: 0.20,
            material: snap_mat,
            cycles: 100,
        },
        ModelKind::ActuatorPod => NonlinearSnapSpec {
            beam_length_mm: 16.0,
            width_mm: 16.0,
            base_thickness_mm: 2.0,
            tip_thickness_mm: 1.2,
            undercut_mm: 1.2,
            lead_angle_deg: 28.0,
            return_angle_deg: 62.0,
            friction_mu: 0.18,
            material: snap_mat,
            cycles: 100,
        },
        _ => NonlinearSnapSpec {
            material: snap_mat,
            ..NonlinearSnapSpec::default()
        },
    };
    let snap_fit = solve_nonlinear_snap_fit(&snap_spec);

    let living_hinge = solve_tpu_living_hinge(&LivingHingeSpec {
        hinge_length_mm: 8.0,
        width_mm: width_mm.clamp(10.0, 24.0),
        thickness_mm: 1.4,
        bend_angle_deg: 90.0,
        model: HyperelasticModel::tpu_95a(),
        allowable_strain_pct: 60.0,
    });

    let sz = mesh.bounds.size();
    let col_h = f64::from(sz.z.clamp(12.0, 80.0));
    let e_mpa = if doc.material.to_ascii_uppercase().contains("6061") {
        69_000.0
    } else if doc.material.to_ascii_uppercase().contains("PA12") {
        4_500.0
    } else {
        2_100.0
    };
    let buckling = solve_column_buckling_loaded(
        col_h,
        width_mm,
        wall_mm,
        e_mpa,
        0.7,
        f64::from(load_n.max(1.0)),
    );

    let flange_spec = match doc.model_kind {
        ModelKind::ActuatorPod => BoltedFlangeSpec {
            fastener: MetricFastenerSize::M3,
            bolt_count: 4,
            torque_nm: 0.85,
            member_e_mpa: 4_500.0,
            grip_length_mm: param_f64(doc, params, "flange_t", 4.5),
            bolt_circle_diameter_mm: 72.0,
            flange_inner_diameter_mm: 52.0,
            flange_outer_diameter_mm: 86.0,
            external_tensile_n: f64::from(load_n),
            external_shear_n: f64::from(load_n) * 0.5,
            external_moment_nm: param_f64(doc, params, "load_torque", 0.45),
            ..BoltedFlangeSpec::default()
        },
        _ => BoltedFlangeSpec {
            fastener: MetricFastenerSize::M4,
            bolt_count: 4,
            torque_nm: 2.2,
            member_e_mpa: e_mpa,
            grip_length_mm: 8.0,
            bolt_circle_diameter_mm: 54.0,
            flange_inner_diameter_mm: 24.0,
            flange_outer_diameter_mm: 74.0,
            external_tensile_n: f64::from(load_n),
            external_shear_n: f64::from(load_n) * 0.5,
            external_moment_nm: 0.25,
            ..BoltedFlangeSpec::default()
        },
    };
    let bolted_flange = solve_bolted_flange_contact(&flange_spec);

    let passed = snap_fit.passed
        && living_hinge.passed
        && buckling.safety_factor >= 2.0
        && bolted_flange.passed;
    let summary = format!(
        "Nonlinear suite: snap insert {:.1} N (set {:.3} mm), TPU hinge {:.1}% strain, buckling P_cr {:.0} N (SF {:.1}×), bolted flange preload {:.0} N/bolt ({}).",
        snap_fit.peak_insertion_force_n,
        snap_fit.permanent_set_mm,
        living_hinge.max_engineering_strain_pct,
        buckling.critical_load_n,
        buckling.safety_factor,
        bolted_flange.preload_per_bolt_n,
        if passed { "PASS" } else { "WARN/FAIL" }
    );

    NonlinearSuiteReport {
        snap_fit,
        living_hinge,
        buckling,
        bolted_flange,
        passed,
        summary,
    }
}

/// Predict layer-by-layer cooling thermal warpage and inverse pre-warp field.
pub fn run_warpage(doc: &PartDoc, mesh: &SceneMesh) -> WarpReport {
    let mat = ThermalPolymerKind::from_material_str(&doc.material);
    let (bed_temp_c, chamber_temp_c, bed_surface) = match mat {
        ThermalPolymerKind::Pla => (60.0, 25.0, BedSurfaceKind::TexturedPei),
        ThermalPolymerKind::Petg => (75.0, 32.0, BedSurfaceKind::TexturedPei),
        ThermalPolymerKind::Asa | ThermalPolymerKind::Abs => {
            (100.0, 50.0, BedSurfaceKind::TexturedPei)
        }
        ThermalPolymerKind::Pa12Cf => (95.0, 48.0, BedSurfaceKind::SmoothPei),
        ThermalPolymerKind::Pc => (110.0, 55.0, BedSurfaceKind::SmoothPei),
        ThermalPolymerKind::Tpu95A => (50.0, 25.0, BedSurfaceKind::TexturedPei),
        ThermalPolymerKind::Aluminum6061 => (25.0, 25.0, BedSurfaceKind::TexturedPei),
    };
    let cfg = WarpConfig {
        material: mat,
        chamber_temp_c,
        bed_temp_c,
        bed_surface,
        layer_height_mm: doc.layer_mm.max(0.1),
        max_warp_mm: 0.25,
        layer_ratio_m: None,
        modulus_ratio_n: None,
    };
    simulate_print_warpage(mesh, &cfg)
}

/// Convert `parts-sim` [`WarpReport`] inverse pre-warp nodes into `parts-fab` [`WarpDisplacementSample`]s.
pub fn warp_report_to_fab_samples(warp: &WarpReport) -> Vec<WarpDisplacementSample> {
    warp.inverse_prewarp_field
        .iter()
        .map(|n| WarpDisplacementSample {
            pos_xy: n.pos_xy,
            // `WarpNodeDisplacement` already stores negated compensation `(-dx, -dy, -dz)`,
            // whereas `parts_fab::WarpDisplacementSample` expects predicted warp `(dx, dy, lift_z)`
            // so `apply_inverse_prewarp_to_mesh` negates it cleanly!
            lift_z_mm: -n.dz_comp_mm,
            shrink_xy_mm: [-n.dx_comp_mm, -n.dy_comp_mm],
        })
        .collect()
}

/// Run model-level adjoint/Pareto parametric gradient ranking (`dSF/dp`, `dMass/dp`, `sf_per_gram`).
pub fn run_gradients(doc: &PartDoc, mesh: &SceneMesh, load_n: f32) -> ModelGradientReport {
    compute_model_gradients(doc, mesh, load_n)
}

/// Project a 2D/3D SIMP [`parts_sim::TopoOptReport`] density grid onto `mesh.vertices` as a
/// normalized `[0.0, 1.0]` [`StressField`] for `RenderMode::TopoDensity` visualization and
/// graded-infill reinforcement zones in `parts-fab`.
pub fn project_topo_density_to_field(
    report: &parts_sim::TopoOptReport,
    mesh: &SceneMesh,
) -> StressField {
    let n_verts = mesh.vertices.len();
    if n_verts == 0 || report.nx == 0 || report.ny == 0 || report.density_grid.is_empty() {
        return StressField {
            vertex_stress_01: vec![0.5; n_verts],
            peak_mpa: report.achieved_vol_frac as f32,
            zones: Vec::new(),
        };
    }

    let nx = report.nx;
    let ny = report.ny;
    let nz = report.nz.max(1);

    // Use printed-part bounds so bought hardware doesn't distort the structural density domain.
    let mut bounds = Aabb::EMPTY;
    for p in &mesh.parts {
        if matches!(p.kind, PartKind::Printed) {
            bounds.include_aabb(p.bounds);
        }
    }
    if !bounds.is_valid() {
        bounds = mesh.bounds;
    }
    let sz = bounds.size();
    let x_major = sz.x >= sz.y;
    let span_u = if x_major { sz.x } else { sz.y }.max(1e-3);
    let span_v = sz.z.max(1e-3);
    let span_w = if x_major { sz.y } else { sz.x }.max(1e-3);

    let sample_cell = |ix: usize, iy: usize, iz: usize| -> f32 {
        let cx = ix.min(nx - 1);
        let cy = iy.min(ny - 1);
        let cz = iz.min(nz - 1);
        let idx = (cz * ny + cy) * nx + cx;
        report.density_grid.get(idx).copied().unwrap_or(0.5)
    };

    let sample_trilinear = |u01: f32, v01: f32, w01: f32| -> f32 {
        let gx = (u01.clamp(0.0, 1.0) * (nx.saturating_sub(1)) as f32).clamp(0.0, (nx - 1) as f32);
        let gy = (v01.clamp(0.0, 1.0) * (ny.saturating_sub(1)) as f32).clamp(0.0, (ny - 1) as f32);
        let gz = if nz > 1 {
            (w01.clamp(0.0, 1.0) * (nz.saturating_sub(1)) as f32).clamp(0.0, (nz - 1) as f32)
        } else {
            0.0
        };

        let x0 = gx.floor() as usize;
        let y0 = gy.floor() as usize;
        let z0 = gz.floor() as usize;
        let x1 = (x0 + 1).min(nx - 1);
        let y1 = (y0 + 1).min(ny - 1);
        let z1 = (z0 + 1).min(nz - 1);
        let fx = gx - x0 as f32;
        let fy = gy - y0 as f32;
        let fz = gz - z0 as f32;

        let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let c000 = sample_cell(x0, y0, z0);
        let c100 = sample_cell(x1, y0, z0);
        let c010 = sample_cell(x0, y1, z0);
        let c110 = sample_cell(x1, y1, z0);
        let c00 = lerp(c000, c100, fx);
        let c10 = lerp(c010, c110, fx);
        let c0 = lerp(c00, c10, fy);
        if nz <= 1 {
            return c0;
        }
        let c001 = sample_cell(x0, y0, z1);
        let c101 = sample_cell(x1, y0, z1);
        let c011 = sample_cell(x0, y1, z1);
        let c111 = sample_cell(x1, y1, z1);
        let c01 = lerp(c001, c101, fx);
        let c11 = lerp(c011, c111, fx);
        let c1 = lerp(c01, c11, fy);
        lerp(c0, c1, fz)
    };

    let mut raw = Vec::with_capacity(n_verts);
    let mut lo = f32::INFINITY;
    let mut hi = f32::NEG_INFINITY;
    for v in &mesh.vertices {
        let u01 = if x_major {
            (v.pos[0] - bounds.min.x) / span_u
        } else {
            (v.pos[1] - bounds.min.y) / span_u
        };
        let v01 = (v.pos[2] - bounds.min.z) / span_v;
        let w01 = if x_major {
            (v.pos[1] - bounds.min.y) / span_w
        } else {
            (v.pos[0] - bounds.min.x) / span_w
        };
        let d = sample_trilinear(u01, v01, w01).clamp(0.0, 1.0);
        lo = lo.min(d);
        hi = hi.max(d);
        raw.push(d);
    }

    let range = hi - lo;
    let vertex_stress_01: Vec<f32> = if range > 1e-4 {
        raw.into_iter()
            .map(|d| ((d - lo) / range).clamp(0.0, 1.0))
            .collect()
    } else {
        raw
    };

    // Extract top high-density load-path zones for graded infill / reinforcement in Build It.
    let mut high_cells: Vec<(usize, usize, usize, f32)> = Vec::new();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let d = sample_cell(ix, iy, iz);
                if d >= 0.72 {
                    high_cells.push((ix, iy, iz, d));
                }
            }
        }
    }
    high_cells.sort_by(|a, b| b.3.total_cmp(&a.3));

    let cell_r = (span_u / nx as f32).max(span_v / ny as f32).clamp(3.0, 12.0);
    let mut zones: Vec<StressZone> = Vec::new();
    for (ix, iy, iz, d) in high_cells {
        if zones.len() >= 8 {
            break;
        }
        let u = (ix as f32 + 0.5) / nx as f32;
        let v = (iy as f32 + 0.5) / ny as f32;
        let w = if nz > 1 {
            (iz as f32 + 0.5) / nz as f32
        } else {
            0.5
        };
        let cx = if x_major {
            bounds.min.x + u * span_u
        } else {
            bounds.min.x + w * span_w
        };
        let cy = if x_major {
            bounds.min.y + w * span_w
        } else {
            bounds.min.y + u * span_u
        };
        let cz = bounds.min.z + v * span_v;
        let center = Vec3::new(cx, cy, cz);
        if zones
            .iter()
            .any(|z| z.center.sub(center).len() < cell_r * 1.15)
        {
            continue;
        }
        zones.push(StressZone {
            center,
            radius_mm: cell_r,
            stress_mpa: d * 25.0,
            z_tension_ratio: 0.5,
            face_path: None,
        });
    }

    StressField {
        vertex_stress_01,
        peak_mpa: report.achieved_vol_frac as f32,
        zones,
    }
}


// ============================================================================
// v3.0.0 Orchestration: CNC CAM + Milling Physics, Parametric Solve, ECAD & Harness
// ============================================================================

/// Parse a CNC post-processor identifier (`grbl`, `linuxcnc`, `haas`, `fanuc`).
pub fn parse_cnc_post(raw: &str) -> Result<CncPostProcessor, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "grbl" => Ok(CncPostProcessor::Grbl),
        "linuxcnc" | "linux-cnc" | "emc" => Ok(CncPostProcessor::LinuxCnc),
        "haas" | "haasngc" | "haas-ngc" | "ngc" => Ok(CncPostProcessor::HaasNgc),
        "fanuc" => Ok(CncPostProcessor::Fanuc),
        other => Err(format!(
            "unknown CNC post-processor '{other}' (expected grbl|linuxcnc|haas|fanuc)"
        )),
    }
}

/// Canonical short label for a [`CncPostProcessor`].
pub fn cam_post_label(post: CncPostProcessor) -> &'static str {
    match post {
        CncPostProcessor::Grbl => "grbl",
        CncPostProcessor::LinuxCnc => "linuxcnc",
        CncPostProcessor::HaasNgc => "haas",
        CncPostProcessor::Fanuc => "fanuc",
    }
}

/// Human-friendly display label for a [`CncPostProcessor`].
pub fn cam_post_display(post: CncPostProcessor) -> &'static str {
    match post {
        CncPostProcessor::Grbl => "GRBL",
        CncPostProcessor::LinuxCnc => "LinuxCNC",
        CncPostProcessor::HaasNgc => "Haas",
        CncPostProcessor::Fanuc => "Fanuc",
    }
}

/// Returns `true` when `doc` declares a `cam { ... }` block or `mesh` contains CNC metal parts.
pub fn doc_has_cam_or_cnc(doc: &PartDoc, mesh: &SceneMesh) -> bool {
    if doc.cam_setup.is_some() || matches!(doc.model_kind, ModelKind::ServoBracket) {
        return true;
    }
    mesh.parts.iter().any(|p| {
        if !matches!(p.kind, PartKind::Printed) {
            return false;
        }
        let name = format!("{} {}", p.name, p.label).to_ascii_lowercase();
        let mat = p.material.to_ascii_lowercase();
        name.contains("cnc")
            || (!mat.contains("sheet")
                && !mat.contains("5052")
                && ["6061", "7075", "alumin", "steel", "brass", "titanium"]
                    .iter()
                    .any(|m| mat.contains(m)))
    })
}

/// Infer [`WorkpieceAlloy`] from a material description string.
pub fn alloy_from_material(mat: &str) -> WorkpieceAlloy {
    let up = mat.to_ascii_uppercase();
    if up.contains("7075") {
        WorkpieceAlloy::Aluminum7075T6
    } else if up.contains("304") || up.contains("316") || up.contains("STAINLESS") {
        WorkpieceAlloy::Stainless304
    } else if up.contains("1018") || up.contains("STEEL") {
        WorkpieceAlloy::MildSteel1018
    } else if up.contains("BRASS") || up.contains("360") {
        WorkpieceAlloy::Brass360
    } else if up.contains("DELRIN") || up.contains("POM") || up.contains("ACETAL") {
        WorkpieceAlloy::DelrinPom
    } else {
        WorkpieceAlloy::Aluminum6061T6
    }
}

/// Build physically realistic [`CamOptions`] from `doc.cam_setup` and optional CLI/UI post override.
///
/// When `vise_jaw > 0 mm` is specified, automatically provisions a bottom machining carrier
/// (`margin_bottom_mm >= vise_jaw + 2.0 mm`) so outer-contour cuts to `Z = part_min_z` remain
/// strictly clear of the vise jaws (`clamp_clear == true`).
pub fn cam_options_for_doc(doc: &PartDoc, post_override: Option<CncPostProcessor>) -> CamOptions {
    let mut opts = CamOptions::default();
    if let Some(ref cam) = doc.cam_setup {
        if let Ok(parsed) = parse_cnc_post(&cam.post) {
            opts.post = parsed;
        }
        let xy = cam.stock_margin_mm.max(2.0);
        let jaw = cam.vise_jaw_mm.max(0.0);
        opts.stock = StockSpec {
            margin_xy_mm: xy,
            margin_top_mm: cam.stock_margin_mm.clamp(1.0, 4.0),
            margin_bottom_mm: if jaw > 0.0 { jaw + 2.0 } else { 0.0 },
            vise_jaw_height_mm: jaw,
            material: if doc.material.trim().is_empty() {
                "6061-T6 Aluminum".into()
            } else {
                doc.material.clone()
            },
        };
    } else {
        let up = doc.material.to_ascii_uppercase();
        if up.contains("6061")
            || up.contains("7075")
            || up.contains("ALUM")
            || up.contains("STEEL")
            || up.contains("BRASS")
            || up.contains("DELRIN")
        {
            opts.stock.material = doc.material.clone();
        }
    }
    if let Some(post) = post_override {
        opts.post = post;
    }
    opts
}

/// Combined CNC CAM toolpath program + Altintas–Budak regenerative chatter & deflection report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamSuiteBundle {
    pub program: CamProgram,
    pub milling_physics: MillingPhysicsReport,
    pub analyzed_operation: String,
    pub passed: bool,
}

/// Plan 3-axis / indexed CNC CAM via `parts-fab` and evaluate Kienzle cutting forces,
/// endmill/thin-wall deflection, and Altintas–Budak chatter stability lobes via `parts-sim`.
pub fn run_cam_suite(
    doc: &PartDoc,
    mesh: &SceneMesh,
    post_override: Option<CncPostProcessor>,
) -> CamSuiteBundle {
    let opts = cam_options_for_doc(doc, post_override);
    let program = plan_cnc_cam(doc, mesh, &opts);

    // Pick the most demanding peripheral cut (AdaptivePocket, else ContourFinish, else first op)
    let target_op = program
        .operations
        .iter()
        .find(|op| op.kind == CamOpKind::AdaptivePocket)
        .or_else(|| {
            program
                .operations
                .iter()
                .find(|op| op.kind == CamOpKind::ContourFinish)
        })
        .or_else(|| program.operations.first());

    let alloy = alloy_from_material(&opts.stock.material);
    let (analyzed_operation, cut_spec) = if let Some(op) = target_op {
        let wall_t = doc
            .params
            .iter()
            .find(|p| p.name == "wall" || p.name.contains("housing_wall"))
            .map(|p| p.value.clamp(1.5, 12.0));
        // Use actual pocket/machined wall cut depth (never the full billet + bottom vise carrier).
        let part_z = (program.stock_bounds_max[2]
            - program.stock_bounds_min[2]
            - opts.stock.margin_bottom_mm
            - opts.stock.margin_top_mm)
            .clamp(3.0, 20.0);
        let wall_h = wall_t.map(|_| (part_z * 0.6).clamp(3.0, 10.0));
        let woc = (op.tool.diameter_mm * op.tool.woc_ratio).clamp(0.1, op.tool.diameter_mm * 0.95);
        (
            op.name.clone(),
            MillingCutSpec {
                alloy,
                tool_dia_mm: op.tool.diameter_mm.max(1.0),
                tool_stickout_mm: (op.tool.flute_length_mm * 1.15).max(op.tool.diameter_mm * 2.5),
                flutes: op.tool.flutes.max(1),
                rpm: op.rpm.max(1000),
                feed_mm_min: op.feed_mm_min.max(50.0),
                axial_doc_ap_mm: op.tool.doc_mm.max(0.25),
                radial_woc_ae_mm: woc,
                wall_thickness_mm: wall_t,
                wall_height_mm: wall_h,
                wall_length_mm: None,
                natural_freq_hz: None,
                damping_ratio: 0.03,
            },
        )
    } else {
        ("Default 6 mm rougher".to_string(), MillingCutSpec::default())
    };

    let milling_physics = analyze_milling_cut(&cut_spec);
    let passed = !program.operations.is_empty()
        && program.verification.gouge_free
        && program.verification.clamp_clear;

    CamSuiteBundle {
        program,
        milling_physics,
        analyzed_operation,
        passed,
    }
}

/// Build a 3D [`CamPreviewOverlay`] from a [`CamProgram`] at simulation progress `0.0..=1.0`,
/// combining colored dexel stock removal geometry with colored CNC rapid/cutting/helical toolpaths.
pub fn build_cam_preview_overlay(program: &CamProgram, progress: f32) -> CamPreviewOverlay {
    let frac = progress.clamp(0.0, 1.0);
    let (positions, colors, indices) = program.dexel.to_mesh_preview(frac);

    let total_moves: usize = program.operations.iter().map(|op| op.moves.len()).sum();
    let max_moves = (frac * total_moves as f32).round() as usize;
    let mut emitted = 0usize;
    let mut segments: Vec<([f32; 3], [f32; 3], [f32; 3])> = Vec::new();

    for op in &program.operations {
        if emitted >= max_moves {
            break;
        }
        let op_cut_color = match op.kind {
            CamOpKind::Facing => [0.42, 0.68, 0.94],
            CamOpKind::AdaptivePocket => [0.16, 0.84, 0.92],
            CamOpKind::ContourFinish => [0.22, 0.86, 0.54],
            CamOpKind::HelicalBore => [0.98, 0.80, 0.24],
            CamOpKind::PeckDrill => [0.95, 0.56, 0.20],
            CamOpKind::EdgeChamfer => [0.76, 0.52, 0.96],
        };
        let is_dense_roughing = matches!(op.kind, CamOpKind::Facing | CamOpKind::AdaptivePocket);
        for (move_idx, m) in op.moves.iter().enumerate() {
            if emitted >= max_moves {
                break;
            }
            emitted += 1;
            // Keep the machined billet cavity clearly visible beneath completed dense roughing passes,
            // while rendering the active cutting frontier + all finishing/bore/drill/chamfer passes at 100%.
            let behind_frontier = max_moves.saturating_sub(emitted) > 160;
            if is_dense_roughing && behind_frontier && move_idx % 12 != 0 {
                continue;
            }

            let color = match m.kind {
                CamMoveKind::Rapid => [0.24, 0.62, 0.66],
                CamMoveKind::Plunge | CamMoveKind::PeckCycle => [0.96, 0.62, 0.18],
                CamMoveKind::HelixCcw => [0.98, 0.82, 0.24],
                CamMoveKind::CutLinear | CamMoveKind::CutArcCw | CamMoveKind::CutArcCcw => {
                    op_cut_color
                }
            };

            if let Some([i, j]) = m.arc_ij
                && matches!(
                    m.kind,
                    CamMoveKind::CutArcCw | CamMoveKind::CutArcCcw | CamMoveKind::HelixCcw
                )
            {
                let cx = m.from[0] + i;
                let cy = m.from[1] + j;
                let r = i.hypot(j);
                if r > 1e-4 {
                    let start = (-j).atan2(-i);
                    let end = (m.to[1] - cy).atan2(m.to[0] - cx);
                    let sign = if m.kind == CamMoveKind::CutArcCw {
                        -1.0_f32
                    } else {
                        1.0_f32
                    };
                    let same_xy =
                        (m.from[0] - m.to[0]).abs() < 1e-4 && (m.from[1] - m.to[1]).abs() < 1e-4;
                    let sweep = if same_xy {
                        sign * TAU
                    } else {
                        sign * ((end - start) * sign).rem_euclid(TAU)
                    };
                    let steps = ((sweep.abs() * r / 1.5).ceil() as usize).clamp(8, 32);
                    let mut prev = m.from;
                    for k in 1..=steps {
                        let t = k as f32 / steps as f32;
                        let (s, c) = (start + t * sweep).sin_cos();
                        let next = if k == steps {
                            m.to
                        } else {
                            [
                                cx + r * c,
                                cy + r * s,
                                m.from[2] + t * (m.to[2] - m.from[2]),
                            ]
                        };
                        segments.push((prev, next, color));
                        prev = next;
                    }
                    continue;
                }
            }

            let dx = m.to[0] - m.from[0];
            let dy = m.to[1] - m.from[1];
            let dz = m.to[2] - m.from[2];
            if dx * dx + dy * dy + dz * dz > 1e-6 {
                segments.push((m.from, m.to, color));
            }
        }
    }

    // Highlight any sampled gouge points as crisp red vertical markers in 3D
    for &gp in &program.dexel.gouge_points {
        segments.push((gp, [gp[0], gp[1], gp[2] + 3.0], [0.96, 0.16, 0.14]));
    }

    CamPreviewOverlay::from_slices(&positions, &colors, &indices, &segments)
}

// ============================================================================
// v3.0.0 Autonomous Parametric Solve Bridge
// ============================================================================

/// Parse a CLI solve objective name (`mass`, `cost`, `sf`, `balanced`).
pub fn parse_solve_objective(raw: &str) -> Result<SolveObjective, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "mass" | "min-mass" | "minimize-mass" | "lightest" => Ok(SolveObjective::MinimizeMass),
        "cost" | "min-cost" | "minimize-cost" | "cheapest" => Ok(SolveObjective::MinimizeCost),
        "sf" | "safety" | "safety-factor" | "max-sf" | "strongest" => {
            Ok(SolveObjective::MaximizeSafetyFactor)
        }
        "balanced" | "balance" | "pareto" => {
            Ok(SolveObjective::BalancedMassAndSf { sf_weight: 8.0 })
        }
        other => Err(format!(
            "unknown --objective '{other}' (expected mass|cost|sf|balanced)"
        )),
    }
}

/// Canonical short label for a [`SolveObjective`].
pub fn solve_objective_label(obj: SolveObjective) -> &'static str {
    match obj {
        SolveObjective::MinimizeMass => "mass",
        SolveObjective::MinimizeCost => "cost",
        SolveObjective::MaximizeSafetyFactor => "sf",
        SolveObjective::BalancedMassAndSf { .. } => "balanced",
    }
}

fn extract_first_number(text: &str) -> Option<f32> {
    let mut buf = String::new();
    let mut started = false;
    for ch in text.chars() {
        if ((ch == '-' || ch == '+') && !started)
            || ch.is_ascii_digit()
            || (ch == '.' && started)
        {
            buf.push(ch);
            started = true;
        } else if started {
            break;
        }
    }
    if buf == "-" || buf == "+" || buf == "." {
        return None;
    }
    buf.parse::<f32>().ok().filter(|v| v.is_finite())
}

fn extract_hold_requirement(doc: &PartDoc) -> (f32, f32, bool) {
    for r in &doc.must_rules {
        let low = r.raw.to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix("must hold ") {
            let load = extract_first_number(rest).unwrap_or(35.0).max(1.0);
            let sf = rest
                .split_once("safety_factor:")
                .or_else(|| rest.split_once("sf:"))
                .and_then(|(_, rhs)| extract_first_number(rhs))
                .unwrap_or(2.0)
                .clamp(1.0, 10.0);
            return (load, sf, true);
        }
    }
    (35.0, 1.5, false)
}

fn extract_wall_requirement(doc: &PartDoc) -> Option<f32> {
    for r in &doc.must_rules {
        let low = r.raw.to_ascii_lowercase();
        if low.contains("wall")
            && let Some((_, rhs)) = low.split_once(">=")
            && let Some(lim) = extract_first_number(rhs)
        {
            return Some(lim);
        }
    }
    None
}

fn material_eur_per_gram(material: &str) -> f32 {
    let up = material.to_ascii_uppercase();
    if up.contains("6061") || up.contains("7075") || up.contains("ALUM") {
        0.045
    } else if up.contains("STEEL") || up.contains("304") {
        0.055
    } else if up.contains("PA12") || up.contains("CF") || up.contains("NYLON") {
        0.095
    } else if up.contains("ASA") || up.contains("ABS") {
        0.032
    } else {
        0.028
    }
}

/// Bridge the real `.parts` compiler (`build_scene_for_doc`), physical proofs (`parts-proof`),
/// structural & multi-physics evaluators (`parts-sim`), and cost estimator into
/// [`parts_sim::solve_parametric_design`].
pub fn run_parametric_solve(
    doc: &PartDoc,
    objective: SolveObjective,
    max_evals: usize,
) -> Result<SolveReport, String> {
    let mut bounds: Vec<ParamBound> = Vec::new();
    for p in &doc.params {
        let lo = p.min.min(p.value);
        let hi = p.max.max(p.value);
        if lo.is_finite() && hi.is_finite() && hi > lo + 1e-5 {
            bounds.push(ParamBound {
                name: p.name.clone(),
                label: if p.label.is_empty() {
                    p.name.clone()
                } else {
                    p.label.clone()
                },
                initial: p.value.clamp(lo, hi),
                min: lo,
                max: hi,
                step: if p.step.is_finite() && p.step >= 0.0 {
                    p.step
                } else {
                    0.0
                },
                unit: p.unit.clone(),
            });
        }
    }
    if bounds.is_empty() {
        return Err(
            "model has no bounded parameters (`param x = v in min..max`) to optimize".into(),
        );
    }

    let cal = parts_proof::default_calibration();
    let (load_n, req_sf, _has_hold_rule) = extract_hold_requirement(doc);
    let req_wall_mm = extract_wall_requirement(doc);
    let check_thermal = doc_has_thermal_source(doc)
        && doc
            .must_rules
            .iter()
            .any(|r| r.raw.to_ascii_lowercase().contains(" below "));
    let max_temp_c = extract_must_temp_limit(doc, "die", extract_must_temp_limit(doc, "soc", 75.0)) as f32;
    let check_modal = doc
        .must_rules
        .iter()
        .any(|r| r.raw.to_ascii_lowercase().contains("resonate above"));
    let min_modal_hz = extract_must_freq_limit(doc, 180.0) as f32;
    let bought_cost: f32 = doc
        .bought
        .iter()
        .map(|b| b.unit_cost_eur * b.qty as f32)
        .sum();
    let mat_rate = material_eur_per_gram(&doc.material);
    let sim_inputs = SimInputs {
        load_n,
        latch_angle_deg: 0.0,
        ..SimInputs::default()
    };

    // Determine fixed constraint schema from initial proof so every call returns the exact
    // same `(code, name)` sequence as required by `solve_parametric_design`.
    let init_params = doc.current_params();
    let init_mesh = parts_lang::build_scene_for_doc(doc, &BTreeMap::new(), 0.0)?;
    let init_proof = parts_proof::evaluate(doc, &init_mesh, &init_params, &cal);

    let has_clash_check = init_proof
        .checks
        .iter()
        .any(|c| c.code == DiagnosticCode::Clash);
    let has_wall_check = req_wall_mm.is_some()
        || init_proof
            .checks
            .iter()
            .any(|c| c.code == DiagnosticCode::Wall);
    let fit_titles: Vec<String> = init_proof
        .checks
        .iter()
        .filter(|c| c.code == DiagnosticCode::Fit)
        .map(|c| c.title.clone())
        .collect();

    let build_invalid_eval = |x: &[f32]| -> DesignEvaluation {
        let mut constraints = vec![ConstraintMargin {
            code: "#SOLID!".into(),
            name: "Watertight solid".into(),
            measured: 0.0,
            limit: 1.0,
            margin: -1.0,
            passed: false,
        }];
        if has_clash_check {
            constraints.push(ConstraintMargin {
                code: "#CLASH!".into(),
                name: "Assembly clearance".into(),
                measured: -1.0,
                limit: 0.0,
                margin: -1.0,
                passed: false,
            });
        }
        if has_wall_check {
            let lim = req_wall_mm.unwrap_or(1.6);
            constraints.push(ConstraintMargin {
                code: "#WALL!".into(),
                name: "Minimum wall".into(),
                measured: 0.0,
                limit: lim,
                margin: -lim,
                passed: false,
            });
        }
        for title in &fit_titles {
            constraints.push(ConstraintMargin {
                code: "#FIT!".into(),
                name: title.clone(),
                measured: -1.0,
                limit: 0.0,
                margin: -1.0,
                passed: false,
            });
        }
        constraints.push(ConstraintMargin {
            code: "#STRESS!".into(),
            name: "Structural safety factor".into(),
            measured: 0.0,
            limit: req_sf,
            margin: -req_sf,
            passed: false,
        });
        if check_thermal {
            constraints.push(ConstraintMargin {
                code: "#THERMAL!".into(),
                name: "Peak temperature".into(),
                measured: max_temp_c + 25.0,
                limit: max_temp_c,
                margin: -25.0,
                passed: false,
            });
        }
        if check_modal {
            constraints.push(ConstraintMargin {
                code: "#MODAL!".into(),
                name: "Fundamental resonance".into(),
                measured: 0.0,
                limit: min_modal_hz,
                margin: -min_modal_hz,
                passed: false,
            });
        }
        DesignEvaluation {
            params: x.to_vec(),
            mass_g: 1e6,
            est_cost_eur: 1e5,
            min_sf: 0.0,
            peak_temp_c: None,
            modal_f1_hz: None,
            constraints,
            all_passed: false,
            violation_l2: 1e3,
            gradients_obj: None,
        }
    };

    let cfg = SolveConfig {
        objective,
        max_evaluations: max_evals.clamp(8, 250),
        pareto_samples: 12,
        tol_param: 1e-4,
        use_adjoint_gradients: false,
        seed: 5862,
    };

    let report = solve_parametric_design(&bounds, &cfg, |x| {
        let mut overrides = BTreeMap::new();
        let mut effective = doc.current_params();
        for (b, &v) in bounds.iter().zip(x.iter()) {
            overrides.insert(b.name.clone(), v);
            effective.insert(b.name.clone(), v);
        }

        let Ok(mesh) = parts_lang::build_scene_for_doc(doc, &overrides, 0.0) else {
            return build_invalid_eval(x);
        };
        if !mesh.bounds.is_valid() || mesh.vertices.is_empty() {
            return build_invalid_eval(x);
        }

        let proof = parts_proof::evaluate(doc, &mesh, &effective, &cal);
        let sim = parts_sim::simulate(doc, &mesh, &effective, &sim_inputs);
        let mut min_sf = sim.safety_factor_xy.min(sim.safety_factor_z);
        if !min_sf.is_finite() {
            min_sf = 0.0;
        }

        let mut constraints = Vec::new();
        let solid_ok = mesh.watertight
            && !proof
                .checks
                .iter()
                .any(|c| c.code == DiagnosticCode::Solid && c.severity == Severity::Fail);
        constraints.push(ConstraintMargin {
            code: "#SOLID!".into(),
            name: "Watertight solid".into(),
            measured: if solid_ok { 1.0 } else { 0.0 },
            limit: 1.0,
            margin: if solid_ok { 1.0 } else { -1.0 },
            passed: solid_ok,
        });

        if has_clash_check {
            let clash_items: Vec<_> = proof
                .checks
                .iter()
                .filter(|c| c.code == DiagnosticCode::Clash)
                .collect();
            let clash_fail = clash_items.iter().any(|c| c.severity == Severity::Fail);
            let measured = clash_items
                .iter()
                .filter_map(|c| extract_first_number(&c.measured))
                .fold(f32::INFINITY, f32::min);
            let (meas_val, margin) = if clash_fail {
                let m = if measured.is_finite() {
                    -measured.abs().max(0.05)
                } else {
                    -1.0
                };
                (m, m)
            } else {
                let m = if measured.is_finite() {
                    measured.max(0.1)
                } else {
                    1.0
                };
                (m, m)
            };
            constraints.push(ConstraintMargin {
                code: "#CLASH!".into(),
                name: "Assembly clearance".into(),
                measured: meas_val,
                limit: 0.0,
                margin,
                passed: !clash_fail,
            });
        }

        if has_wall_check {
            let wall_chk = proof
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Wall);
            let lim = req_wall_mm
                .or_else(|| wall_chk.and_then(|c| extract_first_number(&c.limit)))
                .unwrap_or(1.6);
            let meas = wall_chk
                .and_then(|c| extract_first_number(&c.measured))
                .or_else(|| effective.get("wall").copied())
                .unwrap_or(lim);
            let pass = wall_chk.map_or(meas >= lim, |c| c.severity != Severity::Fail);
            let margin = if pass {
                (meas - lim).max(0.0)
            } else {
                (meas - lim).min(-0.05)
            };
            constraints.push(ConstraintMargin {
                code: "#WALL!".into(),
                name: "Minimum wall".into(),
                measured: meas,
                limit: lim,
                margin,
                passed: pass,
            });
        }

        for title in &fit_titles {
            let fit_chk = proof
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Fit && c.title == *title);
            let (meas, lim, margin, pass) = match fit_chk {
                Some(c) => {
                    let ok = c.severity != Severity::Fail;
                    let m = extract_first_number(&c.measured).unwrap_or(if ok { 0.1 } else { -0.1 });
                    let l = extract_first_number(&c.limit).unwrap_or(0.0);
                    let mg = if ok { 0.1 } else { -0.15 - (m - l).abs() };
                    (m, l, mg, ok)
                }
                None => (0.1, 0.0, 0.1, true),
            };
            constraints.push(ConstraintMargin {
                code: "#FIT!".into(),
                name: title.clone(),
                measured: meas,
                limit: lim,
                margin,
                passed: pass,
            });
        }

        let stress_ok = min_sf >= req_sf;
        constraints.push(ConstraintMargin {
            code: "#STRESS!".into(),
            name: "Structural safety factor".into(),
            measured: min_sf,
            limit: req_sf,
            margin: min_sf - req_sf,
            passed: stress_ok,
        });

        let peak_temp_c = if check_thermal {
            let cht_cfg = build_cht_config(doc, &mesh, &effective);
            let cht = solve_conjugate_heat_transfer_on_mesh(&cht_cfg, &mesh);
            let peak = cht.max_soc_c as f32;
            let ok = peak <= max_temp_c;
            constraints.push(ConstraintMargin {
                code: "#THERMAL!".into(),
                name: "Peak temperature".into(),
                measured: peak,
                limit: max_temp_c,
                margin: max_temp_c - peak,
                passed: ok,
            });
            Some(peak)
        } else {
            None
        };

        let modal_f1_hz = if check_modal {
            let modal = run_modal(doc, &mesh);
            let f1 = modal.fundamental_hz as f32;
            let ok = f1 >= min_modal_hz;
            constraints.push(ConstraintMargin {
                code: "#MODAL!".into(),
                name: "Fundamental resonance".into(),
                measured: f1,
                limit: min_modal_hz,
                margin: f1 - min_modal_hz,
                passed: ok,
            });
            Some(f1)
        } else {
            None
        };

        let all_passed = constraints.iter().all(|c| c.passed);
        let mass_g = mesh.total_mass_g.max(0.1);
        let est_cost_eur = bought_cost + mass_g * mat_rate;

        DesignEvaluation {
            params: x.to_vec(),
            mass_g,
            est_cost_eur,
            min_sf,
            peak_temp_c,
            modal_f1_hz,
            constraints,
            all_passed,
            violation_l2: 0.0,
            gradients_obj: None,
        }
    });

    Ok(report)
}

/// Surgically rewrite winning solver parameters into a `.parts` source string while preserving
/// comments, units, bounds, and formatting.
pub fn apply_solve_params_to_source(
    source: &str,
    param_map: &[(String, f32)],
) -> Result<String, String> {
    let mut updated = source.to_string();
    for (name, val) in param_map {
        updated = parts_lang::rewrite_param_in_source(&updated, name, *val)?;
    }
    Ok(updated)
}

// ============================================================================
// v3.0.0 ECAD Board Inspection & Wire Harness Cut-List Helpers
// ============================================================================

/// Summary of one inspected KiCad PCB (either standalone `.kicad_pcb` or from `board "..."`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoardInspectionItem {
    pub alias: String,
    pub source: String,
    pub version: String,
    pub width_mm: f32,
    pub height_mm: f32,
    pub thickness_mm: f32,
    pub mounting_hole_count: usize,
    pub component_count: usize,
    pub pad_count: usize,
    pub ports: Vec<PortCutoutEnvelope>,
    pub thermal_sources: Vec<ThermalSourceSite>,
    pub creepage: CreepageReport,
}

/// Aggregate report for `parts board` and `parts_board`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoardInspectionReport {
    pub file: String,
    pub min_creepage_mm: f32,
    pub boards: Vec<BoardInspectionItem>,
    pub passed: bool,
}

/// Inspect either a standalone `.kicad_pcb` file or all `board "..."` declarations in a `.parts` file.
pub fn inspect_boards_from_doc_or_pcb(
    file: &str,
    doc_and_dir: Option<(&PartDoc, Option<&Path>)>,
    min_creepage_mm: f32,
) -> Result<BoardInspectionReport, String> {
    let path = Path::new(file);
    let is_raw_pcb = path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("kicad_pcb"));

    if is_raw_pcb {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
        let board = parse_kicad_pcb(&raw)?;
        let creepage = check_pcb_creepage(&board, min_creepage_mm);
        let passed = creepage.passed;
        let item = BoardInspectionItem {
            alias: path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("pcb")
                .to_string(),
            source: file.to_string(),
            version: board.version,
            width_mm: board.width_mm,
            height_mm: board.height_mm,
            thickness_mm: board.thickness_mm,
            mounting_hole_count: board.mounting_holes.len(),
            component_count: board.components.len(),
            pad_count: board.pads.len(),
            ports: board.ports,
            thermal_sources: board.thermal_sources,
            creepage,
        };
        return Ok(BoardInspectionReport {
            file: file.to_string(),
            min_creepage_mm,
            boards: vec![item],
            passed,
        });
    }

    let Some((doc, base_dir)) = doc_and_dir else {
        return Err(format!(
            "cannot inspect boards from '{file}' without a parsed .parts document"
        ));
    };
    if doc.boards.is_empty() {
        return Err(format!("no `board \"...\"` declarations found in '{file}'"));
    }

    // Respect `must keep creepage above X mm` when stricter than default
    let mut eff_min_creepage = min_creepage_mm;
    for r in &doc.must_rules {
        let low = r.raw.to_ascii_lowercase();
        if low.contains("creepage")
            && let Some((_, rhs)) = low.split_once("above ")
            && let Some(v) = extract_first_number(rhs)
        {
            eff_min_creepage = eff_min_creepage.max(v);
        }
    }

    let loaded = load_doc_boards(doc, base_dir);
    let mut items = Vec::with_capacity(loaded.len());
    for (idx, (alias, board, _origin)) in loaded.into_iter().enumerate() {
        let src = doc
            .boards
            .get(idx)
            .map(|b| b.path.display().to_string())
            .unwrap_or_else(|| alias.clone());
        let creepage = check_pcb_creepage(&board, eff_min_creepage);
        items.push(BoardInspectionItem {
            alias,
            source: src,
            version: board.version,
            width_mm: board.width_mm,
            height_mm: board.height_mm,
            thickness_mm: board.thickness_mm,
            mounting_hole_count: board.mounting_holes.len(),
            component_count: board.components.len(),
            pad_count: board.pads.len(),
            ports: board.ports,
            thermal_sources: board.thermal_sources,
            creepage,
        });
    }

    let passed = !items.is_empty() && items.iter().all(|b| b.creepage.passed);
    Ok(BoardInspectionReport {
        file: file.to_string(),
        min_creepage_mm: eff_min_creepage,
        boards: items,
        passed,
    })
}

/// Format a [`HarnessReport`] as a manufacturing wire cut-list CSV.
pub fn harness_cut_list_csv(report: &HarnessReport) -> String {
    let mut out = String::from(
        "name,from,to,awg,outer_diameter_mm,cut_length_mm,min_bend_limit_mm,achieved_bend_mm,min_clearance_mm,mass_g,est_cost_eur,status\n",
    );
    for (w, row) in report.wires.iter().zip(report.bom.iter()) {
        let status = if w.bend_ok && w.clearance_ok {
            "PASS"
        } else if !w.bend_ok {
            "#BEND!"
        } else {
            "#CLASH!"
        };
        let _ = writeln!(
            out,
            "{},{},{},{},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{}",
            row.name,
            row.from_label,
            row.to_label,
            row.awg,
            row.outer_diameter_mm,
            row.cut_length_mm,
            w.spec.min_bend_radius_mm,
            w.min_achieved_bend_radius_mm,
            w.min_obstacle_clearance_mm,
            row.mass_g,
            row.est_cost_eur,
            status
        );
    }
    out
}
