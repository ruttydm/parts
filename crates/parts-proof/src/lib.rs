//! Physical proof reports for parametric, declarative and imported parts.
//!
//! Evaluation retains individual diagnostics and their evidence in execution order.
#![forbid(unsafe_code)]

pub mod calibration;
pub mod cnc;
pub mod comply;
pub mod env_audit;
pub mod ergo;
pub mod islands;
pub mod iso286;
pub mod lifecycle;
pub mod metrology;
pub mod montecarlo;
pub mod retention;
pub mod strength_cal;
pub mod testbench;

mod clearance;
mod electrical;
mod fidelity;
mod fit;
mod multiphysics;
mod overhang;
mod process;
mod rules;
mod sketch;
mod validation;
mod wall;

#[cfg(test)]
mod tests;

pub use calibration::{
    BoreCalibration, BoreFitOutcome, BoreMatch, BoreMetrologyReport, BoreOrientation,
    CylindricalBore, build_calibration_coupon, build_calibration_coupon_brep,
    classify_bore_orientation, default_sku_gap_range, evaluate_bore_fit, evaluate_pilot_bore_fit,
    extract_printed_bores, load_calibration, match_hardware_bores_1to1, save_calibration,
};
pub use cnc::{
    CncDfmConfig, CncDfmReport, CncFinding, CncFindingKind, CncMachineMode, CncMaterial,
    EndmillLibrary, EndmillSpec, evaluate_cnc_dfm,
};
pub use islands::{
    BridgeSpan, FloatingIsland, IslandBridgeReport, MAX_UNSUPPORTED_BRIDGE_MM,
    analyze_layers_and_bridges,
};
pub use iso286::{
    ISO286_DIAMETER_STEPS, Iso286FitClass, Iso286FitResult, Iso286FitSpec, Iso286Letter,
    Iso286Limits, Iso286Zone, check_machined_fit, diameter_step_index, evaluate_iso286_fit,
    evaluate_iso286_zone, parse_iso286_fit, parse_iso286_zone, standard_tolerance_um,
};
pub use metrology::*;
pub use montecarlo::{
    CTE_ALUMINUM_PER_K, CTE_PETG_PER_K, CTE_STEEL_PER_K, DEFAULT_MONTE_CARLO_SEED,
    MonteCarloReport, MonteCarloStackSpec, SplitMix64, ToleranceContributor,
    montecarlo_to_check_item, run_monte_carlo_stackup, stack_from_calibrated_fit,
    stack_from_iso286,
};
pub use retention::{RetentionFinding, RetentionIssueKind, RetentionReport, evaluate_retention};
pub use rules::{MustHoldSpec, extract_must_hold_rules, parse_must_hold_rule};
pub use strength_cal::{
    MIN_HEALTHY_ANISOTROPY_RATIO, SpoolStrengthCalibration, SpoolStrengthMeasurement,
    StrengthCouponSpec, build_strength_coupon_brep, build_strength_coupon_scene,
    fit_spool_strength, load_strength_calibration, save_strength_calibration,
    strength_calibration_to_check_item,
};
pub use testbench::*;

use parts_geom::SceneMesh;
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DiagnosticCode {
    Unit,
    Ref,
    Solid,
    Fit,
    Cal,
    Clash,
    Wall,
    Overhang,
    Retain,
    Stale,
    Approx,
    Bend,
    Creepage,
    SketchDof,
    Gouge,
    Clamp,
    Chatter,
    Metrology,
    Draft,
    Ampacity,
    RfBlocked,
    FovClip,
    EmiLeak,
    Vswr,
    Shatter,
    IpLeak,
    Runaway,
    Swell,
    Choked,
    Shock,
    FatigueLife,
    Delam,
    Moisture,
    SurrogateOod,
    FingerProbe,
    Pinch,
    Choke,
    BurnRisk,
    Compliance,
    Feel,
    WrenchSwing,
    ToolAccess,
    ErgoTorque,
    Galvanic,
    Chem,
    UvDegrade,
    PackShock,
    Hotspot,
    WeldWarp,
    Recoater,
    PowderTrap,
    Binding,
    RepairScore,
    Buckle,
    Whirl,
    Sinkage,
    Arching,
    Scuff,
    Pitting,
    WearLife,
    VibePsd,
    SrsExceed,
    RadHot,
    RadCold,
    Saturation,
    EddyHeat,
    Diffraction,
    ThermalLens,
    SputterLife,
    KnudsenHeat,
}

impl DiagnosticCode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Unit => "#UNIT!",
            Self::Ref => "#REF!",
            Self::Solid => "#SOLID!",
            Self::Fit => "#FIT!",
            Self::Cal => "#CAL!",
            Self::Clash => "#CLASH!",
            Self::Wall => "#WALL!",
            Self::Overhang => "#OVERHANG!",
            Self::Retain => "#RETAIN!",
            Self::Stale => "#STALE!",
            Self::Approx => "#APPROX!",
            Self::Bend => "#BEND!",
            Self::Creepage => "#CREEPAGE!",
            Self::SketchDof => "#SKETCH!",
            Self::Gouge => "#GOUGE!",
            Self::Clamp => "#CLAMP!",
            Self::Chatter => "#CHATTER!",
            Self::Metrology => "#METROLOGY!",
            Self::Draft => "#DRAFT!",
            Self::Ampacity => "#AMPACITY!",
            Self::RfBlocked => "#RF_BLOCKED!",
            Self::FovClip => "#FOV_CLIP!",
            Self::EmiLeak => "#EMI_LEAK!",
            Self::Vswr => "#VSWR!",
            Self::Shatter => "#SHATTER!",
            Self::IpLeak => "#IP_LEAK!",
            Self::Runaway => "#RUNAWAY!",
            Self::Swell => "#SWELL!",
            Self::Choked => "#CHOKED!",
            Self::Shock => "#SHOCK!",
            Self::FatigueLife => "#FATIGUE_LIFE!",
            Self::Delam => "#DELAM!",
            Self::Moisture => "#MOISTURE!",
            Self::SurrogateOod => "#SURROGATE_OOD!",
            Self::FingerProbe => "#FINGER_PROBE!",
            Self::Pinch => "#PINCH!",
            Self::Choke => "#CHOKE!",
            Self::BurnRisk => "#BURN_RISK!",
            Self::Compliance => "#COMPLIANCE!",
            Self::Feel => "#FEEL!",
            Self::WrenchSwing => "#WRENCH_SWING!",
            Self::ToolAccess => "#TOOL_ACCESS!",
            Self::ErgoTorque => "#ERGO_TORQUE!",
            Self::Galvanic => "#GALVANIC!",
            Self::Chem => "#CHEM!",
            Self::UvDegrade => "#UV_DEGRADE!",
            Self::PackShock => "#PACK_SHOCK!",
            Self::Hotspot => "#HOTSPOT!",
            Self::WeldWarp => "#WELD_WARP!",
            Self::Recoater => "#RECOATER!",
            Self::PowderTrap => "#POWDER_TRAP!",
            Self::Binding => "#BINDING!",
            Self::RepairScore => "#REPAIR_SCORE!",
            Self::Buckle => "#BUCKLE!",
            Self::Whirl => "#WHIRL!",
            Self::Sinkage => "#SINKAGE!",
            Self::Arching => "#ARCHING!",
            Self::Scuff => "#SCUFF!",
            Self::Pitting => "#PITTING!",
            Self::WearLife => "#WEAR_LIFE!",
            Self::VibePsd => "#VIBE_PSD!",
            Self::SrsExceed => "#SRS_EXCEED!",
            Self::RadHot => "#RAD_HOT!",
            Self::RadCold => "#RAD_COLD!",
            Self::Saturation => "#SATURATION!",
            Self::EddyHeat => "#EDDY_HEAT!",
            Self::Diffraction => "#DIFFRACTION!",
            Self::ThermalLens => "#THERMAL_LENS!",
            Self::SputterLife => "#SPUTTER_LIFE!",
            Self::KnudsenHeat => "#KNUDSEN_HEAT!",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Severity {
    Pass,
    Warn,
    Fail,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvidenceKind {
    Exact,
    Calculated,
    Estimated,
    Measured,
}

impl EvidenceKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Exact => "exact",
            Self::Calculated => "calculated",
            Self::Estimated => "estimated",
            Self::Measured => "measured",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CheckItem {
    pub code: DiagnosticCode,
    pub severity: Severity,
    pub title: String,
    pub face: Option<String>,
    pub detail: String,
    pub measured: String,
    pub limit: String,
    pub evidence: EvidenceKind,
    pub calibration: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalibrationProfile {
    pub name: String,
    pub printer: String,
    pub material: String,
    pub nozzle_mm: f32,
    pub layer_mm: f32,
    pub xy_hole_shrink_mm: f32,
    pub xy_outer_growth_mm: f32,
    pub z_layer_step_mm: f32,
    pub min_wall_mm: f32,
    pub max_overhang_deg: f32,
    pub calibrated_date: String,
    #[serde(default)]
    pub vertical_bore: Option<BoreCalibration>,
    #[serde(default)]
    pub horizontal_bore: Option<BoreCalibration>,
    #[serde(default)]
    pub angled_bore: Option<BoreCalibration>,
    #[serde(default)]
    pub coupon_id: String,
}

/// Optional proof-evaluation flags for strict B-rep fidelity (`#APPROX!`) and DAG freshness (`#STALE!`).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ProofOptions {
    pub require_exact_brep: bool,
    pub expected_graph_hash: Option<u64>,
    pub actual_graph_hash: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProofReport {
    pub model_name: String,
    pub passed: bool,
    pub pass_count: usize,
    pub warn_count: usize,
    pub fail_count: usize,
    pub calibration: CalibrationProfile,
    pub checks: Vec<CheckItem>,
    pub max_overhang_deg: f32,
    pub min_wall_mm: f32,
    pub watertight: bool,
    pub clash_count: usize,
}

pub fn default_calibration() -> CalibrationProfile {
    CalibrationProfile {
        name: "Bambu P1S · PETG · 0.4 mm".into(),
        printer: "Bambu Lab P1S".into(),
        material: "PETG".into(),
        nozzle_mm: 0.4,
        layer_mm: 0.20,
        xy_hole_shrink_mm: 0.14,
        xy_outer_growth_mm: 0.06,
        z_layer_step_mm: 0.20,
        min_wall_mm: 1.6,
        max_overhang_deg: 48.0,
        calibrated_date: "2026-12-20".into(),
        vertical_bore: Some(BoreCalibration::new(0.12, 0.02)),
        horizontal_bore: Some(BoreCalibration::new(0.14, 0.015)),
        angled_bore: Some(BoreCalibration::new(0.13, 0.02)),
        coupon_id: "bambu-p1s-petg-04-20261220".into(),
    }
}

fn param_val(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str, fallback: f32) -> f32 {
    param_val_opt(doc, params, key).unwrap_or(fallback)
}

fn param_val_opt(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str) -> Option<f32> {
    if let Some(&v) = params.get(key) {
        return Some(v);
    }
    doc.params.iter().find(|p| p.name == key).map(|p| p.value)
}

/// Evaluate all applicable physical checks with default verification options.
pub fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
) -> ProofReport {
    evaluate_with_options(doc, mesh, params, cal, &ProofOptions::default())
}

/// Evaluate a design and its mesh, preserving diagnostic order across proof stages.
pub fn evaluate_with_options(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
    opts: &ProofOptions,
) -> ProofReport {
    let mut checks = Vec::new();
    let cal_label = format!(
        "{} · {} ({})",
        cal.printer, cal.material, cal.calibrated_date
    );

    validation::freshness(opts, &mut checks);
    validation::document(doc, mesh, &mut checks);
    let solid_ok = validation::solids(mesh, &mut checks);
    validation::calibration(cal, &cal_label, &mut checks);

    fit::evaluate(doc, mesh, params, cal, &cal_label, &mut checks);
    if matches!(doc.model_kind, ModelKind::Declarative) {
        multiphysics::evaluate(doc, mesh, params, cal, &cal_label, &mut checks);
    }
    fidelity::evaluate(doc, mesh, opts, &cal_label, &mut checks);

    let scope = process::evaluate(doc, mesh, &mut checks);
    let min_wall_mm = wall::evaluate(doc, mesh, params, cal, &cal_label, &scope, &mut checks);
    let mut clash_count = clearance::interference(doc, mesh, params, &mut checks);
    clearance::retention(doc, mesh, &mut checks);
    let max_overhang_deg =
        overhang::evaluate(doc, mesh, params, cal, &cal_label, &scope, &mut checks);

    electrical::creepage(doc, &mut checks);
    clash_count += electrical::harness(doc, mesh, &mut checks);
    sketch::evaluate(doc, &mut checks);

    let pass_count = checks
        .iter()
        .filter(|c| c.severity == Severity::Pass)
        .count();
    let warn_count = checks
        .iter()
        .filter(|c| c.severity == Severity::Warn)
        .count();
    let fail_count = checks
        .iter()
        .filter(|c| c.severity == Severity::Fail)
        .count();

    ProofReport {
        model_name: doc.title.clone(),
        passed: fail_count == 0,
        pass_count,
        warn_count,
        fail_count,
        calibration: cal.clone(),
        checks,
        max_overhang_deg,
        min_wall_mm,
        watertight: solid_ok,
        clash_count,
    }
}
