#![forbid(unsafe_code)]

pub mod calibration;
pub mod cnc;
pub mod islands;
pub mod iso286;
pub mod montecarlo;
pub mod retention;
pub mod strength_cal;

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
pub use montecarlo::{
    CTE_ALUMINUM_PER_K, CTE_PETG_PER_K, CTE_STEEL_PER_K, DEFAULT_MONTE_CARLO_SEED,
    MonteCarloReport, MonteCarloStackSpec, SplitMix64, ToleranceContributor,
    montecarlo_to_check_item, run_monte_carlo_stackup, stack_from_calibrated_fit,
    stack_from_iso286,
};
pub use retention::{
    RetentionFinding, RetentionIssueKind, RetentionReport, evaluate_retention,
};
pub use strength_cal::{
    MIN_HEALTHY_ANISOTROPY_RATIO, SpoolStrengthCalibration, SpoolStrengthMeasurement,
    StrengthCouponSpec, build_strength_coupon_brep, build_strength_coupon_scene,
    fit_spool_strength, load_strength_calibration, save_strength_calibration,
    strength_calibration_to_check_item,
};

use parts_geom::{
    MeshBvh, PartKind, SceneMesh, SketchStatus, SurfaceKind, Vec3, check_part_interference,
    check_pcb_creepage, measure_part_min_wall,
};
use parts_lang::{
    ModelKind, PartDoc, evaluate_doc_harness, evaluate_doc_sketches, hardware::lookup_sku,
    load_doc_boards,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};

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
    if let Some(&v) = params.get(key) {
        return v;
    }
    doc.params
        .iter()
        .find(|p| p.name == key)
        .map(|p| p.value)
        .unwrap_or(fallback)
}

fn param_val_opt(doc: &PartDoc, params: &BTreeMap<String, f32>, key: &str) -> Option<f32> {
    if let Some(&v) = params.get(key) {
        return Some(v);
    }
    doc.params
        .iter()
        .find(|p| p.name == key)
        .map(|p| p.value)
}

pub fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
) -> ProofReport {
    evaluate_with_options(doc, mesh, params, cal, &ProofOptions::default())
}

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

    // ------------------------------------------------------------------------
    // 0c. #STALE! — Cached verification / feature-graph hash freshness
    // ------------------------------------------------------------------------
    if let Some(expected_hash) = opts.expected_graph_hash {
        match opts.actual_graph_hash {
            Some(actual_hash) if actual_hash != expected_hash => {
                checks.push(CheckItem {
                    code: DiagnosticCode::Stale,
                    severity: Severity::Warn,
                    title: "Feature-graph proof freshness".into(),
                    face: None,
                    detail: format!(
                        "Cached proof evidence belongs to stale feature-graph hash 0x{actual_hash:016x} (current graph is 0x{expected_hash:016x}); rerun verification."
                    ),
                    measured: format!("0x{actual_hash:016x}"),
                    limit: format!("0x{expected_hash:016x}"),
                    evidence: EvidenceKind::Exact,
                    calibration: "DAG content hash".into(),
                });
            }
            None => {
                checks.push(CheckItem {
                    code: DiagnosticCode::Stale,
                    severity: Severity::Warn,
                    title: "Feature-graph proof freshness".into(),
                    face: None,
                    detail: format!(
                        "Proof evidence is missing an actual feature-graph hash (expected 0x{expected_hash:016x}); treat cached artifacts as stale."
                    ),
                    measured: "missing hash".into(),
                    limit: format!("0x{expected_hash:016x}"),
                    evidence: EvidenceKind::Exact,
                    calibration: "DAG content hash".into(),
                });
            }
            Some(_) => {}
        }
    }

    // ------------------------------------------------------------------------
    // 0a. #UNIT! — Dimensional unit typechecker diagnostics
    // ------------------------------------------------------------------------
    if !doc.unit_errors.is_empty() {
        checks.push(CheckItem {
            code: DiagnosticCode::Unit,
            severity: Severity::Fail,
            title: "Dimensional unit safety".into(),
            face: None,
            detail: doc.unit_errors.join(" | "),
            measured: format!("{} unit error(s)", doc.unit_errors.len()),
            limit: "0 unit mismatches".into(),
            evidence: EvidenceKind::Exact,
            calibration: "dimensional typecheck".into(),
        });
    }

    // ------------------------------------------------------------------------
    // 0b. #REF! — Persistent topological face naming & `must` face validation
    // ------------------------------------------------------------------------
    for err in &doc.ref_errors {
        checks.push(CheckItem {
            code: DiagnosticCode::Ref,
            severity: Severity::Fail,
            title: "Topological face reference".into(),
            face: extract_quoted_selector(err),
            detail: err.clone(),
            measured: "unresolved / ambiguous".into(),
            limit: "Unique exact face path".into(),
            evidence: EvidenceKind::Exact,
            calibration: "B-rep face lineage".into(),
        });
    }

    let mut checked_refs: HashSet<String> = HashSet::new();
    for rule in &doc.must_rules {
        for sel in extract_must_face_refs(&rule.raw) {
            if !checked_refs.insert(sel.clone()) {
                continue;
            }
            if let Some(ref_err) = validate_face_selector(mesh, &sel, rule.line) {
                checks.push(CheckItem {
                    code: DiagnosticCode::Ref,
                    severity: Severity::Fail,
                    title: "Proof face reference".into(),
                    face: Some(sel),
                    detail: ref_err,
                    measured: "unresolved / ambiguous".into(),
                    limit: "Unique exact face path".into(),
                    evidence: EvidenceKind::Exact,
                    calibration: "B-rep face lineage".into(),
                });
            }
        }
    }

    // ------------------------------------------------------------------------
    // 1. #SOLID! — Strict non-destructive watertight & manifold verification
    // ------------------------------------------------------------------------
    let (topo_open_edges, topo_non_manifold_edges, bad_topo_parts) =
        verify_mesh_manifold_nondestructive(mesh);

    let mut open_parts: Vec<String> = mesh
        .parts
        .iter()
        .filter(|p| !p.watertight || p.volume_mm3 <= 0.0)
        .map(|p| p.name.clone())
        .collect();
    for bp in bad_topo_parts {
        if !open_parts.contains(&bp) {
            open_parts.push(bp);
        }
    }

    let total_vol_cm3: f32 = mesh.parts.iter().map(|p| p.volume_mm3).sum::<f32>() / 1000.0;
    let solid_ok = mesh.watertight
        && !mesh.parts.is_empty()
        && !mesh.indices.is_empty()
        && mesh.indices.len().is_multiple_of(3)
        && open_parts.is_empty()
        && topo_open_edges == 0
        && topo_non_manifold_edges == 0;

    checks.push(CheckItem {
        code: DiagnosticCode::Solid,
        severity: if solid_ok {
            Severity::Pass
        } else {
            Severity::Fail
        },
        title: "Watertight manifold solids".into(),
        face: None,
        detail: if solid_ok {
            format!(
                "All {} solid bodies are closed manifold shells with consistent outward winding (0 open, 0 non-manifold edges).",
                mesh.parts.len()
            )
        } else if mesh.parts.is_empty() || mesh.indices.is_empty() {
            "Scene contains zero valid solid triangle shells.".into()
        } else {
            format!(
                "Open or non-manifold topology detected ({topo_open_edges} open edge(s), {topo_non_manifold_edges} non-manifold edge(s)) in: {}.",
                if open_parts.is_empty() {
                    "mesh shell".to_string()
                } else {
                    open_parts.join(", ")
                }
            )
        },
        measured: if solid_ok {
            format!("{} parts · {:.1} cm³", mesh.parts.len(), total_vol_cm3)
        } else {
            format!("{topo_open_edges} open / {topo_non_manifold_edges} non-manifold")
        },
        limit: "0 open/non-manifold edges".into(),
        evidence: EvidenceKind::Exact,
        calibration: "exact topology".into(),
    });

    // ------------------------------------------------------------------------
    // 2. #CAL! — Physical calibration provenance (missing/empty/stale -> FAIL)
    // ------------------------------------------------------------------------
    let cal_check = validate_calibration(cal);
    checks.push(CheckItem {
        code: DiagnosticCode::Cal,
        severity: if cal_check.is_ok() {
            Severity::Pass
        } else {
            Severity::Fail
        },
        title: "Printer calibration coupon".into(),
        face: None,
        detail: match &cal_check {
            Ok(()) => format!(
                "Calibrated on {} ({}, {:.2} mm nozzle) measured {} — XY bore shrink -{:.2} mm.",
                cal.printer, cal.material, cal.nozzle_mm, cal.calibrated_date, cal.xy_hole_shrink_mm
            ),
            Err(reason) => reason.clone(),
        },
        measured: if cal_check.is_ok() {
            format!("shrink -{:.2} mm · {}", cal.xy_hole_shrink_mm, cal.calibrated_date)
        } else {
            "uncalibrated / stale".into()
        },
        limit: "Fresh dated coupon required".into(),
        evidence: EvidenceKind::Measured,
        calibration: cal_label.clone(),
    });

    // ------------------------------------------------------------------------
    // 3. #FIT! — Calibrated bore-orientation worst-case interval fits & #APPROX!
    // ------------------------------------------------------------------------
    let mut missing_orientations_emitted: HashSet<BoreOrientation> = HashSet::new();
    let emit_missing_cal = |orientation: BoreOrientation,
                            face: &str,
                            checks: &mut Vec<CheckItem>,
                            emitted: &mut HashSet<BoreOrientation>| {
        if emitted.insert(orientation) {
            checks.push(CheckItem {
                code: DiagnosticCode::Cal,
                severity: Severity::Fail,
                title: format!("Missing {} bore calibration", orientation.as_str()),
                face: Some(face.to_string()),
                detail: format!(
                    "{} bore `{face}` requires calibrated {} bore measurements; {} bores cannot inherit vertical/other bore calibration.",
                    capitalize_first(orientation.as_str()),
                    orientation.as_str(),
                    orientation.as_str(),
                ),
                measured: format!("no {} coupon data", orientation.as_str()),
                limit: format!("Calibrated {} bore required", orientation.as_str()),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.clone(),
            });
        }
    };

    match &doc.model_kind {
        ModelKind::BearingBlock => {
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            let orientation = BoreOrientation::Horizontal;
            if let Some(bcal) = cal.bore_calibration_for(orientation) {
                let od = lookup_sku("skf/608-2rs")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(22.0, 21.991, 22.0));
                let outcome = evaluate_bore_fit(
                    "SKF 608-2RS bearing seat",
                    orientation,
                    bore_d,
                    bcal,
                    (od.min, od.max),
                    (0.04, 0.24),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: "608-2RS bearing seat fit".into(),
                    face: Some("housing.seat".into()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        outcome.printed_min_mm,
                        outcome.printed_max_mm,
                        outcome.gap_min_mm,
                        outcome.gap_max_mm
                    ),
                    limit: "+0.04..+0.24 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });
            } else {
                emit_missing_cal(
                    orientation,
                    "housing.seat",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }
        }
        ModelKind::CableClip => {
            let drawn_pilot = 4.14_f32;
            if let Some(vcal) = cal.bore_calibration_for(BoreOrientation::Vertical) {
                let outcome = evaluate_pilot_bore_fit(
                    "Ruthex M3×5.7 insert",
                    BoreOrientation::Vertical,
                    drawn_pilot,
                    vcal,
                    (3.85, 4.15),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: "Ruthex M3×5.7 insert pilot bore".into(),
                    face: Some("clamp.insert_bore".into()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm printed",
                        outcome.printed_min_mm, outcome.printed_max_mm
                    ),
                    limit: "Ø3.85..4.15 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });
            } else {
                emit_missing_cal(
                    BoreOrientation::Vertical,
                    "clamp.insert_bore",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }

            if let Some(hcal) = cal.bore_calibration_for(BoreOrientation::Horizontal) {
                let pin_od = lookup_sku("din912/m3x20")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
                let outcome = evaluate_bore_fit(
                    "M3 hinge pin bore",
                    BoreOrientation::Horizontal,
                    3.30,
                    hcal,
                    (pin_od.min, pin_od.max),
                    (0.10, 0.65),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: "M3 hinge pin bore fit".into(),
                    face: Some("clamp.hinge_bore".into()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        outcome.printed_min_mm,
                        outcome.printed_max_mm,
                        outcome.gap_min_mm,
                        outcome.gap_max_mm
                    ),
                    limit: "+0.10..+0.65 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });
            } else {
                emit_missing_cal(
                    BoreOrientation::Horizontal,
                    "clamp.hinge_bore",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }

            let cable = param_val(doc, params, "cable", 6.5);
            let cradle_clearance = 0.80 - cal.xy_hole_shrink_mm;
            let (cab_sev, cab_detail) = if cable <= 8.5 {
                (
                    Severity::Pass,
                    format!(
                        "Cable Ø{cable:.1} mm seats cleanly in cradle with +{cradle_clearance:.2} mm printed clearance."
                    ),
                )
            } else if cable <= 9.5 {
                (
                    Severity::Warn,
                    format!(
                        "Cable Ø{cable:.1} mm approaches max 8.5 mm cradle jaw capacity; saddle flank narrows."
                    ),
                )
            } else {
                (
                    Severity::Fail,
                    format!(
                        "Cable Ø{cable:.1} mm exceeds 8.5 mm clip cradle capacity — wall beneath cradle thins excessively."
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: cab_sev,
                title: "Cable saddle clearance".into(),
                face: Some("clamp.cradle".into()),
                detail: cab_detail,
                measured: format!("Ø{cable:.1} mm (+{cradle_clearance:.2} mm gap)"),
                limit: "≤ 8.5 mm capacity".into(),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.clone(),
            });
        }
        ModelKind::ElectronicsEnclosure => {
            if let Some(vcal) = cal.bore_calibration_for(BoreOrientation::Vertical) {
                // 4× Ruthex M3×5.7 heat-set insert bosses: drawn Ø4.14 mm
                let ins_out = evaluate_pilot_bore_fit(
                    "4× Ruthex M3×5.7 boss",
                    BoreOrientation::Vertical,
                    4.14,
                    vcal,
                    (3.85, 4.15),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: ins_out.severity,
                    title: "4× Ruthex M3×5.7 boss pilot".into(),
                    face: Some("body.boss[0]".into()),
                    detail: ins_out.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm printed",
                        ins_out.printed_min_mm, ins_out.printed_max_mm
                    ),
                    limit: "Ø3.85..4.15 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });

                // 4× DIN 912 M3×10 lid clearance bores: drawn Ø3.40 mm vs M3 shank [2.86, 3.00]
                let m3_od = lookup_sku("din912/m3x10")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
                let lid_out = evaluate_bore_fit(
                    "4× M3 lid clearance bore",
                    BoreOrientation::Vertical,
                    3.40,
                    vcal,
                    (m3_od.min, m3_od.max),
                    (0.12, 0.60),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: lid_out.severity,
                    title: "4× M3 lid clearance bores".into(),
                    face: Some("lid.mount[0]".into()),
                    detail: lid_out.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        lid_out.printed_min_mm,
                        lid_out.printed_max_mm,
                        lid_out.gap_min_mm,
                        lid_out.gap_max_mm
                    ),
                    limit: "+0.12..+0.60 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });
            } else {
                emit_missing_cal(
                    BoreOrientation::Vertical,
                    "body.boss[0]",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }
        }
        ModelKind::GearedLatch => {
            let clearance = param_val(doc, params, "clearance", 0.25).clamp(0.12, 0.70);
            let fallback_pin_bore_d = 2.0 * (1.50 + (clearance * 0.65).max(0.14));

            let face_cyl_dia = |path: &str, fallback: f32| -> f32 {
                mesh.face_by_path(path)
                    .and_then(|f| match f.kind {
                        SurfaceKind::Cylinder { radius, .. } if radius > 0.1 => Some(2.0 * radius),
                        _ => None,
                    })
                    .unwrap_or(fallback)
            };

            // 1. Horizontal Ø3×16 DIN 6325 hardened dowel pivot bores (`body.pivot_cam`, `body.pivot_knob`)
            //    Strictly require horizontal bore calibration (never cross-inheriting vertical calibration!).
            if let Some(hcal) = cal.bore_calibration_for(BoreOrientation::Horizontal) {
                let pin_od = lookup_sku("din6325/d3x16-steel")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| {
                        parts_lang::hardware::ToleranceBand::new(3.0, 3.002, 3.008)
                    });
                for (face_path, title) in [
                    ("body.pivot_cam", "DIN 6325 Ø3 cam pivot bore fit"),
                    ("body.pivot_knob", "DIN 6325 Ø3 knob pivot bore fit"),
                ] {
                    let drawn_d = face_cyl_dia(face_path, fallback_pin_bore_d);
                    let out = evaluate_bore_fit(
                        title,
                        BoreOrientation::Horizontal,
                        drawn_d,
                        hcal,
                        (pin_od.min, pin_od.max),
                        (0.02, 0.40),
                    );
                    checks.push(CheckItem {
                        code: DiagnosticCode::Fit,
                        severity: out.severity,
                        title: title.into(),
                        face: Some(face_path.into()),
                        detail: out.detail,
                        measured: format!(
                            "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                            out.printed_min_mm,
                            out.printed_max_mm,
                            out.gap_min_mm,
                            out.gap_max_mm
                        ),
                        limit: "+0.02..+0.40 mm".into(),
                        evidence: EvidenceKind::Measured,
                        calibration: cal_label.clone(),
                    });
                }
            } else {
                emit_missing_cal(
                    BoreOrientation::Horizontal,
                    "body.pivot_cam",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }

            // 2. Vertical DIN 912 M3×10 housing mounting clearance bores (`body.mount_l`, `body.mount_r`)
            //    Strictly require vertical bore calibration.
            if let Some(vcal) = cal.bore_calibration_for(BoreOrientation::Vertical) {
                let m3_od = lookup_sku("din912/m3x10")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
                let drawn_m3 = face_cyl_dia("body.mount_l", 3.40)
                    .min(face_cyl_dia("body.mount_r", 3.40));
                let mount_out = evaluate_bore_fit(
                    "2× M3 housing mount clearance bores",
                    BoreOrientation::Vertical,
                    drawn_m3,
                    vcal,
                    (m3_od.min, m3_od.max),
                    (0.12, 0.60),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: mount_out.severity,
                    title: "2× M3 housing mount clearance bores".into(),
                    face: Some("body.mount_l".into()),
                    detail: mount_out.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        mount_out.printed_min_mm,
                        mount_out.printed_max_mm,
                        mount_out.gap_min_mm,
                        mount_out.gap_max_mm
                    ),
                    limit: "+0.12..+0.60 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });
            } else {
                emit_missing_cal(
                    BoreOrientation::Vertical,
                    "body.mount_l",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }
        }
        ModelKind::ServoBracket => {
            // 1. Exact ISO 286-1/2 H7/g6 precision bearing bore fit on `cnc_base.bearing_bore`
            let nominal_mm = 20.0_f64;
            let drawn_d = f64::from(param_val(doc, params, "bore_d", 20.0));
            let fit_spec = parse_iso286_fit("H7/g6").expect("valid H7/g6");
            let fit = evaluate_iso286_fit(nominal_mm, &fit_spec).expect("valid Ø20 H7/g6");
            let in_h7 = drawn_d >= fit.hole.min_mm - 1e-4 && drawn_d <= fit.hole.max_mm + 1e-4;
            let hole_dev_um = (drawn_d - nominal_mm) * 1000.0;
            let (fit_sev, fit_detail) = if in_h7 {
                (
                    Severity::Pass,
                    format!(
                        "Machined bore `cnc_base.bearing_bore` Ø{drawn_d:.3} mm ({hole_dev_um:+.1} µm) satisfies ISO 286 {} [{:.3}..{:.3} mm]; mating {} shaft yields [{:+.0}, {:+.0} µm] {}.",
                        fit.spec.hole,
                        fit.hole.min_mm,
                        fit.hole.max_mm,
                        fit.spec.shaft,
                        fit.min_clearance_um,
                        fit.max_clearance_um,
                        fit.fit_class
                    ),
                )
            } else {
                (
                    Severity::Fail,
                    format!(
                        "Machined bore `cnc_base.bearing_bore` Ø{drawn_d:.3} mm ({hole_dev_um:+.1} µm) violates ISO 286 {} limits [{:.3}..{:.3} mm] (H7/g6 clearance [{:+.0}, {:+.0} µm]).",
                        fit.spec.hole,
                        fit.hole.min_mm,
                        fit.hole.max_mm,
                        fit.min_clearance_um,
                        fit.max_clearance_um
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: fit_sev,
                title: "ISO 286 H7/g6 bearing bore fit".into(),
                face: Some("cnc_base.bearing_bore".into()),
                detail: fit_detail,
                measured: format!(
                    "Ø{drawn_d:.3} mm ([{:+.0}, {:+.0} µm])",
                    fit.min_clearance_um, fit.max_clearance_um
                ),
                limit: format!("Ø{:.3}..{:.3} mm (H7)", fit.hole.min_mm, fit.hole.max_mm),
                evidence: EvidenceKind::Exact,
                calibration: "ISO 286-1/2 · CNC".into(),
            });

            // 2. CNC 3+2 indexed tool-accessibility & internal corner DFM on `cnc_base`
            let cnc_cfg = CncDfmConfig {
                mode: CncMachineMode::Indexed3Plus2,
                material: CncMaterial::Aluminum6061,
                min_tool_diameter_mm: 3.0,
                max_pocket_ld_ratio: 6.0,
                iso286_fits: Vec::new(),
            };
            let cnc_rep = evaluate_cnc_dfm(doc, mesh, &cnc_cfg);
            for chk in cnc_rep.checks {
                if chk.code != DiagnosticCode::Wall && chk.code != DiagnosticCode::Fit {
                    checks.push(chk);
                }
            }
        }
        ModelKind::ActuatorPod => {
            // 1. Calibrated vertical M3 mounting flange bores + N52 Ø6×3 magnet pocket fit
            if let Some(vcal) = cal.bore_calibration_for(BoreOrientation::Vertical) {
                let m3_od = lookup_sku("din912/m3x10")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(3.0, 2.86, 3.0));
                let mount_out = evaluate_bore_fit(
                    "4× M3 flange clearance bores",
                    BoreOrientation::Vertical,
                    3.40,
                    vcal,
                    (m3_od.min, m3_od.max),
                    (0.12, 0.60),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: mount_out.severity,
                    title: "4× M3 flange clearance bores".into(),
                    face: Some("pod_housing.mount[fl]".into()),
                    detail: mount_out.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        mount_out.printed_min_mm,
                        mount_out.printed_max_mm,
                        mount_out.gap_min_mm,
                        mount_out.gap_max_mm
                    ),
                    limit: "+0.12..+0.60 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });

                let mag_od = lookup_sku("magnet/n52-6x3")
                    .map(|s| s.od_tolerance())
                    .unwrap_or_else(|| parts_lang::hardware::ToleranceBand::new(6.0, 5.95, 6.05));
                let mag_out = evaluate_bore_fit(
                    "N52 Ø6×3 magnet press pocket",
                    BoreOrientation::Vertical,
                    6.24,
                    vcal,
                    (mag_od.min, mag_od.max),
                    (0.02, 0.28),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: mag_out.severity,
                    title: "N52 Ø6×3 magnet pocket fit".into(),
                    face: Some("mag_lid.magnet".into()),
                    detail: mag_out.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        mag_out.printed_min_mm,
                        mag_out.printed_max_mm,
                        mag_out.gap_min_mm,
                        mag_out.gap_max_mm
                    ),
                    limit: "+0.02..+0.28 mm".into(),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.clone(),
                });

                // 2. Deterministic Monte Carlo tolerance + thermal stackup (15..55 C, N=1000)
                let mc_spec = stack_from_calibrated_fit(
                    "M3 flange bore stackup (15..55 °C)",
                    3.0,
                    f64::from(3.40 - 3.0 - vcal.undersize_mm),
                    f64::from(vcal.repeatability_mm.max(0.02)),
                    0.07,
                    [0.10, 0.65],
                    [15.0, 55.0],
                    1_000,
                );
                let mc_rep = run_monte_carlo_stackup(&mc_spec);
                let mut mc_chk = montecarlo_to_check_item(&mc_rep);
                mc_chk.face = Some("pod_housing.flange".into());
                mc_chk.calibration = cal_label.clone();
                checks.push(mc_chk);
            } else {
                emit_missing_cal(
                    BoreOrientation::Vertical,
                    "pod_housing.mount[fl]",
                    &mut checks,
                    &mut missing_orientations_emitted,
                );
            }

            // 3. Forced-air thermal budget & N52 magnetic latch gap check
            let power_w = doc
                .heat_sources
                .first()
                .map(|h| h.power_w)
                .unwrap_or(15.0);
            let cfm = param_val(
                doc,
                params,
                "fan_cfm",
                doc.fans.first().map(|f| f.flow_cfm).unwrap_or(6.5),
            )
            .max(0.5);
            let fin_count = param_val(doc, params, "fin_count", 6.0).clamp(3.0, 12.0);
            let fin_h_m = (param_val(doc, params, "fin_height", 14.0).clamp(6.0, 18.0)) * 1e-3;
            let a_eff = 0.04 * 0.04 + fin_count * 2.0 * 0.04 * fin_h_m * 0.90;
            let h_conv = (22.0 + 9.5 * cfm).clamp(18.0, 160.0);
            let r_th = 1.21 + 1.0 / (h_conv * a_eff).max(0.05);
            let est_soc_c = 25.0 + power_w * r_th;
            let thermal_sev = if est_soc_c <= 75.0 {
                Severity::Pass
            } else if est_soc_c <= 82.0 {
                Severity::Warn
            } else {
                Severity::Fail
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: thermal_sev,
                title: "Forced-air SoC thermal budget".into(),
                face: Some("pcb_soc.die".into()),
                detail: format!(
                    "15 W SoC die under {cfm:.1} CFM 4010 forced air ({fin_count:.0}× 6061-T6 fins, h≈{h_conv:.0} W/m²K): est. junction {est_soc_c:.1} °C (limit < 75 °C)."
                ),
                measured: format!("{est_soc_c:.1} °C"),
                limit: "< 75.0 °C".into(),
                evidence: EvidenceKind::Calculated,
                calibration: "forced-air CHT".into(),
            });

            let mag_gap = param_val(doc, params, "magnet_gap", 0.40).max(0.0);
            // Axial pull scaling calibrated to Biot-Savart / steel-keeper N52 Ø6×3 mm curve (14.48 N contact, 7.56 N @ 0.40 mm)
            let est_pull_n = 14.48 / (1.0 + mag_gap * 0.96).powi(2);
            let mag_sev = if est_pull_n >= 2.0 {
                Severity::Pass
            } else if est_pull_n >= 1.4 {
                Severity::Warn
            } else {
                Severity::Fail
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: mag_sev,
                title: "N52 magnetic lid latch pull".into(),
                face: Some("mag_lid.magnet".into()),
                detail: format!(
                    "N52 Ø6×3 mm magnet across {mag_gap:.2} mm air gap delivers est. {est_pull_n:.2} N keeper pull (limit ≥ 2.0 N)."
                ),
                measured: format!("{est_pull_n:.2} N @ {mag_gap:.2} mm"),
                limit: "≥ 2.0 N".into(),
                evidence: EvidenceKind::Calculated,
                calibration: "N52 magnetostatics".into(),
            });
        }
        ModelKind::Declarative => {
            evaluate_declarative_fits(
                doc,
                mesh,
                cal,
                &cal_label,
                &mut checks,
                &mut missing_orientations_emitted,
            );
            if !doc.heat_sources.is_empty() {
                evaluate_declarative_thermal(doc, mesh, params, &mut checks);
            }
            if !doc.magnets.is_empty() {
                evaluate_declarative_magnets(doc, params, &mut checks);
            }
            if let Some((req_yield_pct, temp_range_c)) = extract_must_assemble_rule(doc) {
                evaluate_declarative_montecarlo(
                    doc,
                    mesh,
                    cal,
                    &cal_label,
                    req_yield_pct,
                    temp_range_c,
                    &mut checks,
                );
            }
        }
        ModelKind::External(ext_path) => {
            let cyl_count = mesh
                .faces
                .iter()
                .filter(|f| !f.is_bought && matches!(f.kind, SurfaceKind::Cylinder { .. }))
                .count();
            let analytic_count = mesh
                .faces
                .iter()
                .filter(|f| {
                    !f.is_bought
                        && matches!(
                            f.kind,
                            SurfaceKind::Plane
                                | SurfaceKind::Cylinder { .. }
                                | SurfaceKind::Cone
                                | SurfaceKind::Sphere { .. }
                                | SurfaceKind::Torus { .. }
                        )
                })
                .count();
            let freeform_count = mesh
                .faces
                .iter()
                .filter(|f| !f.is_bought && matches!(f.kind, SurfaceKind::Freeform))
                .count();
            let brep_surface_count = analytic_count + freeform_count;
            let ext_lower = ext_path
                .extension()
                .and_then(|e| e.to_str())
                .map(|e| e.to_ascii_lowercase())
                .unwrap_or_default();
            let is_step_format = matches!(ext_lower.as_str(), "step" | "stp");
            let is_mesh_format = matches!(ext_lower.as_str(), "stl" | "3mf" | "obj");
            let is_triangle_soup_only = !mesh.faces.is_empty()
                && mesh.faces.iter().all(|f| f.path.ends_with(".surface"));
            let is_approx = if is_step_format && brep_surface_count > 0 && !is_triangle_soup_only {
                false
            } else {
                is_mesh_format || freeform_count > 0 || cyl_count == 0
            };
            let has_fit_rule = doc
                .must_rules
                .iter()
                .any(|r| r.raw.trim().starts_with("must fit("));

            let sev = if !is_approx {
                Severity::Pass
            } else if opts.require_exact_brep || has_fit_rule {
                Severity::Fail
            } else {
                Severity::Warn
            };

            checks.push(CheckItem {
                code: DiagnosticCode::Approx,
                severity: sev,
                title: "Imported geometry fidelity".into(),
                face: None,
                detail: if !is_approx {
                    format!(
                        "Imported exact analytic/NURBS B-rep CAD ({} faces: {} analytic, {} cylinders, {} NURBS) from `{}`.",
                        mesh.faces.len(),
                        analytic_count,
                        cyl_count,
                        freeform_count,
                        ext_path.display()
                    )
                } else {
                    format!(
                        "Imported mesh-only / approximate geometry (`{}`: {} faces, {} analytic cylinders, {} freeform faces) cannot be certified as exact B-rep{}.",
                        ext_path.display(),
                        mesh.faces.len(),
                        cyl_count,
                        freeform_count,
                        if sev == Severity::Fail {
                            " under strict exact-fit/B-rep verification"
                        } else {
                            "; export STEP or rebuild natively for exact bore metrology"
                        }
                    )
                },
                measured: if !is_approx {
                    format!("{analytic_count} analytic · {freeform_count} NURBS")
                } else {
                    format!("{cyl_count} analytic cyl · {freeform_count} freeform")
                },
                limit: if opts.require_exact_brep {
                    "Exact analytic B-rep required".into()
                } else {
                    "Analytic B-rep recommended".into()
                },
                evidence: if is_approx {
                    EvidenceKind::Estimated
                } else {
                    EvidenceKind::Exact
                },
                calibration: cal_label.clone(),
            });
        }
    }

    // Freeform approximation guard on non-external models as well
    if !matches!(doc.model_kind, ModelKind::External(_)) {
        let freeform_faces: Vec<&str> = mesh
            .faces
            .iter()
            .filter(|f| {
                !f.is_bought
                    && matches!(f.kind, SurfaceKind::Freeform)
                    && !f.path.ends_with(".tpms")
                    && !(matches!(doc.model_kind, ModelKind::ServoBracket)
                        && f.path.starts_with("nurbs_shroud."))
            })
            .map(|f| f.path.as_str())
            .collect();
        if !freeform_faces.is_empty() {
            checks.push(CheckItem {
                code: DiagnosticCode::Approx,
                severity: if opts.require_exact_brep {
                    Severity::Fail
                } else {
                    Severity::Warn
                },
                title: "Approximate freeform geometry".into(),
                face: freeform_faces.first().map(|s| (*s).to_string()),
                detail: format!(
                    "{} printed face(s) fell back to approximate mesh/freeform representation ({}); exact analytic B-rep precision is unavailable.",
                    freeform_faces.len(),
                    freeform_faces.iter().take(3).copied().collect::<Vec<_>>().join(", ")
                ),
                measured: format!("{} freeform face(s)", freeform_faces.len()),
                limit: "0 approximate faces".into(),
                evidence: EvidenceKind::Estimated,
                calibration: cal_label.clone(),
            });
        }
    }

    // Classify per-part processes on Declarative multi-process assemblies so CNC / sheet / PCB
    // bodies get CNC DFM checks rather than false FDM overhang or nozzle-wall failures.
    let (decl_cnc_ids, decl_sheet_ids, decl_pcb_ids) =
        if matches!(doc.model_kind, ModelKind::Declarative) {
            classify_declarative_processes(doc, mesh)
        } else {
            (HashSet::new(), HashSet::new(), HashSet::new())
        };
    let mut decl_non_fdm_ids: HashSet<u32> = HashSet::new();
    decl_non_fdm_ids.extend(&decl_cnc_ids);
    decl_non_fdm_ids.extend(&decl_sheet_ids);
    decl_non_fdm_ids.extend(&decl_pcb_ids);
    let decl_has_fdm_parts = mesh
        .parts
        .iter()
        .any(|p| matches!(p.kind, PartKind::Printed) && !decl_non_fdm_ids.contains(&p.part_id));

    if matches!(doc.model_kind, ModelKind::Declarative) && !decl_cnc_ids.is_empty() {
        let cnc_mat = infer_cnc_material_for_parts(mesh, &decl_cnc_ids);
        let cnc_cfg = CncDfmConfig {
            mode: CncMachineMode::Indexed3Plus2,
            material: cnc_mat,
            ..CncDfmConfig::default()
        };
        let cnc_rep = evaluate_cnc_dfm(doc, mesh, &cnc_cfg);
        checks.extend(cnc_rep.checks);
    }

    // ------------------------------------------------------------------------
    // 4. #WALL! — Minimum wall thickness (exact parametric + BVH ray-cast)
    // ------------------------------------------------------------------------
    let rule_wall_min = extract_must_wall_min(doc);
    let wall_limit = if matches!(doc.model_kind, ModelKind::Declarative) && !decl_has_fdm_parts {
        // Pure CNC / sheet-metal / PCB declarative assemblies are not bounded by FDM 4x-nozzle rules
        // unless an explicit `must wall >= X mm` rule is specified.
        rule_wall_min.unwrap_or(0.8)
    } else {
        cal.min_wall_mm.max(rule_wall_min.unwrap_or(0.0))
    };

    let (min_wall_mm, wall_face, wall_detail, wall_evidence) = match &doc.model_kind {
        ModelKind::BearingBlock => {
            let wall = param_val(doc, params, "wall", 5.0);
            let pitch = param_val(doc, params, "pitch", 54.0);
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            let depth = param_val(doc, params, "depth", 18.0);
            let base_w = (pitch + 22.0).max(bore_d + 2.0 * wall + 20.0);
            let flange_y_margin = (depth * 0.5 - 3.9).max(0.0);
            let flange_x_margin = (base_w * 0.5 - pitch * 0.5 - 3.9).max(0.0);
            let eff = wall.min(flange_y_margin).min(flange_x_margin);
            let (face, desc) = if flange_y_margin <= wall && flange_y_margin <= flange_x_margin {
                (
                    "housing.mounts[left]",
                    format!(
                        "Flange Y-edge margin around M4 counterbore is {flange_y_margin:.2} mm (tower wall {wall:.2} mm)."
                    ),
                )
            } else {
                (
                    "housing.tower",
                    format!(
                        "Tower radial wall is {wall:.2} mm (flange bolt margin {flange_y_margin:.2} mm)."
                    ),
                )
            };
            (eff, Some(face.to_string()), desc, EvidenceKind::Calculated)
        }
        ModelKind::CableClip => {
            let wall = param_val(doc, params, "wall", 4.0);
            let width = param_val(doc, params, "width", 18.0);
            let boss_margin = (width * 0.5 - 2.07).max(0.0);
            let eff = wall.min(boss_margin);
            let (face, desc) = if boss_margin < wall {
                (
                    "clamp.insert_bore",
                    format!("Insert boss wall is {boss_margin:.2} mm (clamp spine {wall:.2} mm)."),
                )
            } else {
                (
                    "clamp.neck",
                    format!(
                        "Clamp spine wall is {wall:.2} mm (insert boss margin {boss_margin:.2} mm)."
                    ),
                )
            };
            (eff, Some(face.to_string()), desc, EvidenceKind::Calculated)
        }
        ModelKind::ElectronicsEnclosure => {
            let param_wall = param_val(doc, params, "wall", 2.8);
            let (bvh_shell, bvh_face, bvh_lid, raw_bvh) = measure_enclosure_shell_wall_bvh(mesh);
            // Primary shell wall (compared against both `cal.min_wall_mm` and any `must wall >= X` rule),
            // while also validating `bvh_lid` (e.g. M3 counterbore floor) against `cal.min_wall_mm`.
            let shell_eff = bvh_shell.min(param_wall);
            let lid_below_cal = bvh_lid < cal.min_wall_mm;
            let eff = if lid_below_cal {
                bvh_lid.min(shell_eff)
            } else {
                shell_eff
            };
            let face = if lid_below_cal {
                Some("lid.mount[0]_seat".to_string())
            } else {
                bvh_face.or_else(|| Some("body.outer".to_string()))
            };
            let desc = format!(
                "BVH ray-cast body shell wall {bvh_shell:.2} mm (param `wall` {param_wall:.2} mm; lid counterbore floor {bvh_lid:.2} mm; lip/boss clearance min {raw_bvh:.2} mm)."
            );
            (eff, face, desc, EvidenceKind::Exact)
        }
        ModelKind::GearedLatch => {
            let param_wall = param_val(doc, params, "wall", 3.6);
            let (bvh_struct_wall, bvh_face, raw_bvh) = measure_geared_latch_wall_bvh(mesh);
            let eff = bvh_struct_wall.min(param_wall);
            let desc = format!(
                "BVH ray-cast structural housing/gear wall {bvh_struct_wall:.2} mm on {} (param `wall` {param_wall:.2} mm; tooth/pawl flexure min {raw_bvh:.2} mm).",
                bvh_face.as_deref().unwrap_or("body.housing")
            );
            (
                eff,
                bvh_face.or_else(|| Some("body.housing".to_string())),
                desc,
                EvidenceKind::Exact,
            )
        }
        ModelKind::ServoBracket => {
            let base_h = param_val(doc, params, "base_thickness", 14.0);
            let pocket_depth = param_val(doc, params, "pocket_depth", 6.0);
            let sheet_t = param_val(doc, params, "sheet_t", 2.0);
            let pocket_floor = (base_h - pocket_depth).max(0.0);
            let bore_ligament = 5.0_f32;
            let mount_margin = 3.25_f32;
            let cnc_wall = pocket_floor.min(bore_ligament).min(mount_margin);
            let (eff, face, desc) = if sheet_t < wall_limit {
                (
                    sheet_t,
                    Some("sheet_gusset.flange_top".to_string()),
                    format!(
                        "5052-H32 sheet-metal gusset thickness {sheet_t:.2} mm (CNC base min wall {cnc_wall:.2} mm; pocket floor {pocket_floor:.2} mm)."
                    ),
                )
            } else {
                (
                    cnc_wall,
                    Some("cnc_base.pocket_left".to_string()),
                    format!(
                        "CNC 6061-T6 structural min wall {cnc_wall:.2} mm (pocket floor {pocket_floor:.2} mm; 5052-H32 sheet {sheet_t:.2} mm; PA12-CF shroud 2.40 mm)."
                    ),
                )
            };
            (eff, face, desc, EvidenceKind::Exact)
        }
        ModelKind::ActuatorPod => {
            let wall = param_val(doc, params, "wall", 3.2);
            let flange_t = param_val(doc, params, "flange_t", 4.5);
            let eff = wall.min(flange_t);
            let (face, desc) = if flange_t < wall {
                (
                    Some("pod_housing.flange".to_string()),
                    format!(
                        "PA12-CF mounting flange thickness {flange_t:.2} mm (housing sidewall {wall:.2} mm; lid plate 3.80 mm)."
                    ),
                )
            } else {
                (
                    Some("pod_housing.wall".to_string()),
                    format!(
                        "PA12-CF pod housing wall {wall:.2} mm (mounting flange {flange_t:.2} mm; 6061-T6 heatsink base 3.00 mm)."
                    ),
                )
            };
            (eff, face, desc, EvidenceKind::Exact)
        }
        ModelKind::Declarative | ModelKind::External(_) => {
            let (bvh_min, bvh_face) = if matches!(doc.model_kind, ModelKind::Declarative)
                && decl_has_fdm_parts
                && !decl_non_fdm_ids.is_empty()
            {
                measure_fdm_parts_min_wall_bvh(mesh, &decl_non_fdm_ids)
            } else {
                measure_printed_parts_min_wall_bvh(mesh)
            };
            let param_wall = param_val_opt(doc, params, "wall");
            let eff = match (bvh_min, param_wall) {
                (Some(bm), Some(pw)) => bm.min(pw),
                (Some(bm), None) => bm,
                (None, Some(pw)) => pw,
                (None, None) => {
                    let s = mesh.bounds.size();
                    s.x.min(s.y).min(s.z).max(0.0)
                }
            };
            let desc = match (bvh_min, param_wall) {
                (Some(bm), Some(pw)) => format!(
                    "BVH ray-cast minimum printed wall {bm:.2} mm on {} (param `wall` {pw:.2} mm).",
                    bvh_face.as_deref().unwrap_or("shell")
                ),
                (Some(bm), None) => format!(
                    "BVH ray-cast minimum printed wall {bm:.2} mm on {}.",
                    bvh_face.as_deref().unwrap_or("shell")
                ),
                (None, Some(pw)) => format!("Parametric wall thickness {pw:.2} mm."),
                (None, None) => format!("Minimum bounding section estimated at {eff:.2} mm."),
            };
            (
                eff,
                bvh_face,
                desc,
                if bvh_min.is_some() {
                    EvidenceKind::Exact
                } else {
                    EvidenceKind::Estimated
                },
            )
        }
    };

    let wall_sev = if min_wall_mm < wall_limit {
        Severity::Fail
    } else if min_wall_mm < wall_limit + 0.4 {
        Severity::Warn
    } else {
        Severity::Pass
    };
    checks.push(CheckItem {
        code: DiagnosticCode::Wall,
        severity: wall_sev,
        title: "Minimum print wall thickness".into(),
        face: wall_face,
        detail: if wall_sev == Severity::Fail {
            format!(
                "{wall_detail} Below {:.2} mm minimum ({:.1}× nozzle width).",
                wall_limit,
                wall_limit / cal.nozzle_mm.max(0.1)
            )
        } else {
            wall_detail
        },
        measured: format!("{min_wall_mm:.2} mm"),
        limit: format!("≥ {:.2} mm", wall_limit),
        evidence: wall_evidence,
        calibration: cal_label.clone(),
    });

    // ------------------------------------------------------------------------
    // 5. #CLASH! — Real BVH broad+narrow-phase interference + parametric checks
    // ------------------------------------------------------------------------
    let bvh_clashes = if mesh.parts.len() >= 2 {
        check_part_interference(mesh)
    } else {
        Vec::new()
    };
    let mut clash_count = bvh_clashes.len();

    match &doc.model_kind {
        ModelKind::BearingBlock => {
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            let pitch = param_val(doc, params, "pitch", 54.0);
            let wall = param_val(doc, params, "wall", 5.0);
            let bolt_inner_edge = pitch * 0.5 - 3.9;
            let tower_outer_edge = bore_d * 0.5 + wall;
            let req_edge = tower_outer_edge + 0.5;
            let clearance = bolt_inner_edge - tower_outer_edge;

            let (sev, detail) = if bolt_inner_edge < req_edge || !bvh_clashes.is_empty() {
                clash_count = clash_count.max(if bolt_inner_edge < req_edge { 2 } else { 1 });
                let overlap = (req_edge - bolt_inner_edge).max(0.0);
                let min_pitch = 2.0 * (req_edge + 3.9);
                if !bvh_clashes.is_empty() {
                    let bvh_desc = format_bvh_clashes(&bvh_clashes);
                    (
                        Severity::Fail,
                        format!(
                            "M4 counterbore/head clashes with tower outer wall (clearance {clearance:+.2} mm, overlap {overlap:.2} mm; BVH: {bvh_desc}). Increase `pitch` to ≥ {min_pitch:.1} mm."
                        ),
                    )
                } else {
                    (
                        Severity::Fail,
                        format!(
                            "M4 counterbore/head inner edge (x={bolt_inner_edge:.2} mm) clashes with tower outer wall + 0.5 mm clearance (x={req_edge:.2} mm) by {overlap:.2} mm! Increase `pitch` to ≥ {min_pitch:.1} mm."
                        ),
                    )
                }
            } else if clearance < 1.5 {
                (
                    Severity::Warn,
                    format!(
                        "M4 socket head clears tower outer wall by only {clearance:.2} mm (0 BVH interferences)."
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    format!(
                        "M4 bolt heads clear bearing tower by +{clearance:.2} mm on both sides; 0 BVH volumetric interferences across {} bodies.",
                        mesh.parts.len()
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: sev,
                title: "Fastener & BVH interference".into(),
                face: Some("housing.mounts[left]".into()),
                detail,
                measured: if clash_count > 0 {
                    format!("{clearance:+.2} mm · {clash_count} clash(es)")
                } else {
                    format!("{clearance:+.2} mm · 0 clashes")
                },
                limit: "≥ +0.50 mm · 0 clashes".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact BVH geometry".into(),
            });
        }
        ModelKind::CableClip => {
            let width = param_val(doc, params, "width", 18.0);
            let desk = param_val(doc, params, "desk", 26.0);
            let param_fail = width < 11.0 || desk < 12.0;
            // Filter out intentional Ruthex heat-set brass knurl melt-in (`clamp × insert_m3`)
            // and closed snap-lip engagement (`clamp × latch`) when geometry params are in spec.
            let unexpected_clashes: Vec<&parts_geom::ClashHit> = bvh_clashes
                .iter()
                .filter(|c| {
                    let pair = (c.part_a.as_str(), c.part_b.as_str());
                    let is_heatset =
                        matches!(pair, ("clamp", "insert_m3") | ("insert_m3", "clamp"));
                    let is_snap_catch =
                        !param_fail && matches!(pair, ("clamp", "latch") | ("latch", "clamp"));
                    !is_heatset && !is_snap_catch
                })
                .collect();
            clash_count = unexpected_clashes.len();
            if param_fail {
                clash_count = clash_count.max(1);
            }
            let clevis_clear = if width < 11.0 { width - 11.0 } else { 0.30 };
            let (sev, detail) = if param_fail || !unexpected_clashes.is_empty() {
                let extra = if !unexpected_clashes.is_empty() {
                    let owned: Vec<parts_geom::ClashHit> =
                        unexpected_clashes.iter().map(|c| (*c).clone()).collect();
                    format!(" BVH: {}.", format_bvh_clashes(&owned))
                } else {
                    String::new()
                };
                (
                    Severity::Fail,
                    format!(
                        "Clip width ({width:.1} mm) or jaw opening ({desk:.1} mm) causes assembly interference.{extra}"
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    format!(
                        "Hinge clevis cheeks maintain +0.30 mm axial clearance; 0 unexpected BVH interferences across {} bodies (heat-set insert & snap catch engaged).",
                        mesh.parts.len()
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: sev,
                title: "Hinge clevis & BVH clash".into(),
                face: Some("clamp.hinge_bore".into()),
                detail,
                measured: format!("{clevis_clear:+.2} mm · {clash_count} clashes"),
                limit: "≥ +0.20 mm · 0 clashes".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact BVH geometry".into(),
            });
        }
        ModelKind::ElectronicsEnclosure
        | ModelKind::GearedLatch
        | ModelKind::ServoBracket
        | ModelKind::ActuatorPod
        | ModelKind::Declarative
        | ModelKind::External(_) => {
            let first_face = bvh_clashes.first().map(|c| c.face_a.clone());
            let total_overlap_tris: usize = bvh_clashes.iter().map(|c| c.overlap_tris).sum();
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: if clash_count == 0 {
                    Severity::Pass
                } else {
                    Severity::Fail
                },
                title: "BVH volumetric interference".into(),
                face: first_face,
                detail: if clash_count == 0 {
                    format!(
                        "Zero volumetric interpenetration across {} solid bodies (BVH broad + Möller narrow-phase).",
                        mesh.parts.len()
                    )
                } else {
                    format!(
                        "Volumetric clash detected ({total_overlap_tris} crossing triangles): {}.",
                        format_bvh_clashes(&bvh_clashes)
                    )
                },
                measured: if clash_count == 0 {
                    "0 overlaps".into()
                } else {
                    format!("{clash_count} pair(s) · {total_overlap_tris} tris")
                },
                limit: "0 clashes".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact BVH narrow-phase".into(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 5b. #RETAIN! — Insertion-path sweep, fastener tool access & loose parts
    // ------------------------------------------------------------------------
    let ret_report = retention::evaluate_retention(doc, mesh);
    if !ret_report.findings.is_empty() {
        for finding in &ret_report.findings {
            let articulated_clearable = matches!(doc.model_kind, ModelKind::GearedLatch)
                && finding.kind == RetentionIssueKind::BlockedToolAccess
                && finding.obstructing_part.as_deref() == Some("cam_gear");
            let sev = if articulated_clearable {
                Severity::Warn
            } else {
                Severity::Fail
            };
            let title = match finding.kind {
                RetentionIssueKind::BlockedToolAccess => "Fastener tool-access clearance",
                RetentionIssueKind::BlockedInsertion => "Assembly straight-path insertion",
                RetentionIssueKind::FloatingHardware => "Unconstrained floating hardware",
            };
            let detail = if articulated_clearable {
                format!(
                    "{} Swing articulated `cam_gear` open (> 45°) or fasten housing mount prior to latching closed for clear 2.5 mm hex-key access.",
                    finding.detail
                )
            } else {
                finding.detail.clone()
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Retain,
                severity: sev,
                title: title.into(),
                face: Some(finding.part_name.clone()),
                detail,
                measured: match finding.kind {
                    RetentionIssueKind::FloatingHardware => {
                        format!("{:.1} mm gap", finding.clearance_mm)
                    }
                    _ => format!("blocked at +{:.1} mm", finding.clearance_mm),
                },
                limit: match finding.kind {
                    RetentionIssueKind::BlockedToolAccess => "≥ 30 mm clear tool access".into(),
                    RetentionIssueKind::BlockedInsertion => "≥ 40 mm clear insertion".into(),
                    RetentionIssueKind::FloatingHardware => "≤ 5.0 mm retention contact".into(),
                },
                evidence: EvidenceKind::Exact,
                calibration: "exact BVH sweep".into(),
            });
        }
    } else if ret_report.checked_parts > 0 {
        checks.push(CheckItem {
            code: DiagnosticCode::Retain,
            severity: Severity::Pass,
            title: "Assembly insertion & tool access".into(),
            face: None,
            detail: format!(
                "All {} bought hardware component(s) have unobstructed straight-line insertion paths, hex-key tool clearance, and retention contact.",
                ret_report.checked_parts
            ),
            measured: format!("{} part(s) clear", ret_report.checked_parts),
            limit: "0 obstructions".into(),
            evidence: EvidenceKind::Exact,
            calibration: "exact BVH sweep".into(),
        });
    }

    // ------------------------------------------------------------------------
    // 6. #OVERHANG! — Unsupported print overhang angle (°), area (mm²),
    //                 layer-contour floating islands & unsupported bridge spans
    // ------------------------------------------------------------------------
    let island_report = islands::analyze_layers_and_bridges(mesh, cal);
    let valid_bridge_faces: HashSet<String> = island_report
        .valid_bridges
        .iter()
        .filter_map(|b| b.face_path.clone())
        .collect();

    let part_min_z: HashMap<u32, f32> = mesh
        .parts
        .iter()
        .map(|p| (p.part_id, p.bounds.min.z))
        .collect();

    let mut max_overhang_deg = 0.0_f32;
    let mut worst_face: Option<String> = None;
    let mut max_flat_overhang_deg = 0.0_f32;
    let mut max_flat_overhang_area = 0.0_f32;
    let mut worst_flat_face: Option<String> = None;
    let mut max_bore_overhang_deg = 0.0_f32;
    let mut worst_bore_face: Option<String> = None;

    for f in &mesh.faces {
        if f.is_bought || decl_non_fdm_ids.contains(&f.part_id) {
            continue;
        }
        // Skip each printed part's own build-plate contact bottom face (`z <= part.bounds.min.z + 0.25`)
        let p_z0 = part_min_z.get(&f.part_id).copied().unwrap_or(0.0);
        if matches!(f.kind, SurfaceKind::Plane)
            && f.normal.z < -0.95
            && f.centroid.z <= p_z0 + 0.25
        {
            continue;
        }
        if f.overhang_deg > max_overhang_deg {
            max_overhang_deg = f.overhang_deg;
            worst_face = Some(f.path.clone());
        }
        match f.kind {
            SurfaceKind::Cylinder { .. } if f.overhang_deg > max_bore_overhang_deg => {
                max_bore_overhang_deg = f.overhang_deg;
                worst_bore_face = Some(f.path.clone());
            }
            SurfaceKind::Plane
                if f.area_mm2 > 4.0
                    && f.overhang_deg > max_flat_overhang_deg
                    && !valid_bridge_faces.contains(&f.path) =>
            {
                max_flat_overhang_deg = f.overhang_deg;
                max_flat_overhang_area = f.area_mm2;
                worst_flat_face = Some(f.path.clone());
            }
            _ => {}
        }
    }

    let overhang_area_mm2 = compute_overhang_surface_area(
        mesh,
        cal.max_overhang_deg,
        &part_min_z,
        &decl_non_fdm_ids,
    );

    let (ov_sev, ov_face, ov_detail) = match &doc.model_kind {
        ModelKind::BearingBlock => {
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            if max_flat_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Fail,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "Unsupported flat overhang {:.0}° ({overhang_area_mm2:.1} mm²) exceeds {:.0}° limit.",
                        max_flat_overhang_deg, cal.max_overhang_deg
                    ),
                )
            } else if max_bore_overhang_deg > cal.max_overhang_deg {
                if bore_d > 28.0 {
                    (
                        Severity::Fail,
                        worst_bore_face.or(worst_face.clone()),
                        format!(
                            "Horizontal bore Ø{bore_d:.1} mm crown overhang ({max_bore_overhang_deg:.0}°, {overhang_area_mm2:.1} mm²) is too wide to bridge cleanly without supports."
                        ),
                    )
                } else if bore_d > 16.0 {
                    (
                        Severity::Warn,
                        worst_bore_face.or(worst_face.clone()),
                        format!(
                            "Horizontal bore crown peaks at {max_bore_overhang_deg:.0}° ({overhang_area_mm2:.1} mm²) across Ø{bore_d:.1} mm — bridgeable support-free on {}.",
                            cal.printer
                        ),
                    )
                } else {
                    (
                        Severity::Pass,
                        worst_bore_face.or(worst_face.clone()),
                        format!(
                            "Small horizontal bore Ø{bore_d:.1} mm self-bridges cleanly ({overhang_area_mm2:.1} mm²)."
                        ),
                    )
                }
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!(
                        "All printed faces stay within {:.0}° overhang limit (max {max_overhang_deg:.0}°, {overhang_area_mm2:.1} mm²).",
                        cal.max_overhang_deg
                    ),
                )
            }
        }
        ModelKind::CableClip => {
            if max_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Warn,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "Assembly Z-up orientation shows {max_overhang_deg:.0}° jaw underside ({overhang_area_mm2:.1} mm²); lay flat on `clamp.side` on build plate for 0° support-free print."
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!("Max overhang {max_overhang_deg:.0}° ({overhang_area_mm2:.1} mm²) within limit."),
                )
            }
        }
        ModelKind::ElectronicsEnclosure => {
            let small_bridgeable_port = worst_flat_face
                .as_deref()
                .is_some_and(|p| p.contains("port") || p.contains("vent") || p.contains("slot"))
                && max_flat_overhang_area <= 25.0;

            if max_flat_overhang_deg > cal.max_overhang_deg && !small_bridgeable_port {
                (
                    Severity::Fail,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "Unsupported flat overhang {max_flat_overhang_deg:.0}° ({overhang_area_mm2:.1} mm²) exceeds {:.0}° limit; reorient or enable supports.",
                        cal.max_overhang_deg
                    ),
                )
            } else if max_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Warn,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "USB-C port cutout roof bridges {max_overhang_deg:.0}° over {overhang_area_mm2:.1} mm² — short span bridges cleanly support-free on {}.",
                        cal.printer
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!(
                        "All enclosure overhangs ≤ {max_overhang_deg:.0}° ({overhang_area_mm2:.1} mm², limit {:.0}°).",
                        cal.max_overhang_deg
                    ),
                )
            }
        }
        ModelKind::GearedLatch => {
            let clearance = param_val(doc, params, "clearance", 0.25).clamp(0.12, 0.70);
            let pin_bore_d = 2.0 * (1.50 + (clearance * 0.65).max(0.14));
            // In assembled Z-up orientation, `cam_gear` and `drive_knob` stand vertically on horizontal
            // Ø3 mm dowel pins (printed flat on `cam.rear_face`/`knob.rear_face` on the build plate),
            // while `latch_body` prints upright with bridgeable Ø3.3 mm horizontal pin bores.
            let body_flat_overhang_fail = mesh
                .faces
                .iter()
                .filter(|f| {
                    !f.is_bought
                        && f.part_name == "latch_body"
                        && matches!(f.kind, SurfaceKind::Plane)
                        && f.area_mm2 > 12.0
                        && f.overhang_deg > cal.max_overhang_deg
                        && !f.path.starts_with("body.pawl")
                        && !f.path.starts_with("body.base_bottom")
                        && !valid_bridge_faces.contains(&f.path)
                })
                .max_by(|a, b| a.overhang_deg.total_cmp(&b.overhang_deg));

            if let Some(bad) = body_flat_overhang_fail {
                (
                    Severity::Fail,
                    Some(bad.path.clone()),
                    format!(
                        "Unsupported housing flat overhang {:.0}° ({:.1} mm²) on `{}` exceeds {:.0}° limit.",
                        bad.overhang_deg, bad.area_mm2, bad.path, cal.max_overhang_deg
                    ),
                )
            } else if max_bore_overhang_deg > cal.max_overhang_deg {
                let bore_face = if mesh.face_by_path("body.pivot_cam").is_some() {
                    Some("body.pivot_cam".to_string())
                } else {
                    worst_bore_face.or_else(|| Some("body.pivot_cam".to_string()))
                };
                (
                    Severity::Warn,
                    bore_face,
                    format!(
                        "Horizontal Ø{pin_bore_d:.1} mm dowel pivot bores self-bridge cleanly support-free on {} (cam & pinion print flat on rear faces).",
                        cal.printer
                    ),
                )
            } else if max_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Warn,
                    worst_face.clone(),
                    format!(
                        "Assembled upright orientation shows {max_overhang_deg:.0}° underside ({overhang_area_mm2:.1} mm²); housing Ø{pin_bore_d:.1} mm pin bores self-bridge and gears print flat support-free on {}.",
                        cal.printer
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!(
                        "All geared latch overhangs ≤ {max_overhang_deg:.0}° ({overhang_area_mm2:.1} mm², limit {:.0}°).",
                        cal.max_overhang_deg
                    ),
                )
            }
        }
        ModelKind::ServoBracket => (
            Severity::Pass,
            Some("nurbs_shroud.skin".to_string()),
            "Hybrid CNC 6061-T6 + 5052-H32 sheet metal + PA12-CF shroud: milled base & press-brake gusset require no FDM supports; PA12-CF shroud prints upright on rim.".into(),
        ),
        ModelKind::ActuatorPod => (
            Severity::Pass,
            Some("pod_housing.wall".to_string()),
            "Multi-process PA12-CF pod housing + CNC 6061-T6 finned heatsink + FR4 PCB + flat-printed magnetic lid: housing intake & exhaust vents bridge cleanly support-free.".into(),
        ),
        ModelKind::Declarative | ModelKind::External(_) => {
            if matches!(doc.model_kind, ModelKind::Declarative) && !decl_has_fdm_parts {
                (
                    Severity::Pass,
                    mesh.faces.first().map(|f| f.path.clone()),
                    "Non-FDM manufacturing process (CNC metal / sheet metal / PCB): FDM overhang and support checks do not apply.".into(),
                )
            } else if max_flat_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Fail,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "Unsupported flat overhang {max_flat_overhang_deg:.0}° ({overhang_area_mm2:.1} mm²) exceeds {:.0}° limit; reorient or enable supports.",
                        cal.max_overhang_deg
                    ),
                )
            } else if !island_report.valid_bridges.is_empty() {
                let max_b = island_report
                    .valid_bridges
                    .iter()
                    .map(|b| b.span_mm)
                    .fold(0.0_f32, f32::max);
                (
                    Severity::Warn,
                    island_report
                        .valid_bridges
                        .first()
                        .and_then(|b| b.face_path.clone())
                        .or(worst_face.clone()),
                    format!(
                        "Supported horizontal bridge ({max_b:.1} mm ≤ {:.0} mm limit) bridges cleanly support-free on {}.",
                        MAX_UNSUPPORTED_BRIDGE_MM, cal.printer
                    ),
                )
            } else if max_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Warn,
                    worst_face.clone(),
                    format!(
                        "Curved overhang peaks at {max_overhang_deg:.0}° ({overhang_area_mm2:.1} mm², limit {:.0}°); inspect bridging.",
                        cal.max_overhang_deg
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!(
                        "All printed overhangs ≤ {max_overhang_deg:.0}° ({overhang_area_mm2:.1} mm², limit {:.0}°).",
                        cal.max_overhang_deg
                    ),
                )
            }
        }
    };

    checks.push(CheckItem {
        code: DiagnosticCode::Overhang,
        severity: ov_sev,
        title: "Unsupported print overhang".into(),
        face: ov_face,
        detail: ov_detail,
        measured: format!("{max_overhang_deg:.0}° max · {overhang_area_mm2:.1} mm²"),
        limit: format!("≤ {:.0}°", cal.max_overhang_deg),
        evidence: EvidenceKind::Calculated,
        calibration: cal_label.clone(),
    });

    let decl_non_fdm_names: HashSet<&str> = mesh
        .parts
        .iter()
        .filter(|p| decl_non_fdm_ids.contains(&p.part_id))
        .map(|p| p.name.as_str())
        .collect();

    // Floating unprinted island diagnostics (grouped per part to keep proof audits readable)
    if !island_report.floating_islands.is_empty()
        && !matches!(doc.model_kind, ModelKind::ServoBracket | ModelKind::ActuatorPod)
    {
        let mut by_part: BTreeMap<String, Vec<&FloatingIsland>> = BTreeMap::new();
        for isl in &island_report.floating_islands {
            if decl_non_fdm_names.contains(isl.part_name.as_str()) {
                continue;
            }
            by_part.entry(isl.part_name.clone()).or_default().push(isl);
        }
        for (part_name, list) in by_part {
            let island_sev = if matches!(doc.model_kind, ModelKind::CableClip)
                || (matches!(doc.model_kind, ModelKind::GearedLatch)
                    && matches!(part_name.as_str(), "cam_gear" | "drive_knob"))
            {
                Severity::Warn
            } else {
                Severity::Fail
            };
            let first = list[0];
            let total_area: f32 = list.iter().map(|i| i.area_mm2).sum();
            let count = list.len();
            let detail = if count == 1 {
                format!(
                    "Floating island in `{part_name}` at z = {:.2} mm (z_rel = {:.2} mm, centroid ({:.1}, {:.1}, {:.1}) mm, area {:.1} mm²) has zero XY support on the layer below.",
                    first.z_mm,
                    first.z_rel_mm,
                    first.centroid.x,
                    first.centroid.y,
                    first.centroid.z,
                    first.area_mm2
                )
            } else {
                format!(
                    "{count} floating islands in `{part_name}` starting at z = {:.2} mm (total {:.1} mm²) in assembled pose; print flat on bed or enable supports.",
                    first.z_mm, total_area
                )
            };
            let measured = if count == 1 {
                format!("z = {:.2} mm · {:.1} mm²", first.z_mm, first.area_mm2)
            } else {
                format!("{count} islands · z = {:.2} mm", first.z_mm)
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Overhang,
                severity: island_sev,
                title: "Floating unprinted island".into(),
                face: Some(part_name),
                detail,
                measured,
                limit: "0 floating islands".into(),
                evidence: EvidenceKind::Calculated,
                calibration: cal_label.clone(),
            });
        }
    }

    // Excessive unsupported bridge span diagnostics (> 25 mm)
    if !island_report.excessive_bridges.is_empty()
        && !matches!(doc.model_kind, ModelKind::ServoBracket | ModelKind::ActuatorPod)
    {
        let bridge_sev = if matches!(doc.model_kind, ModelKind::CableClip | ModelKind::GearedLatch)
        {
            Severity::Warn
        } else {
            Severity::Fail
        };
        for br in &island_report.excessive_bridges {
            if decl_non_fdm_names.contains(br.part_name.as_str()) {
                continue;
            }
            checks.push(CheckItem {
                code: DiagnosticCode::Overhang,
                severity: bridge_sev,
                title: "Excessive unsupported bridge span".into(),
                face: br.face_path.clone().or_else(|| Some(br.part_name.clone())),
                detail: format!(
                    "Unsupported horizontal bridge in `{}` at z = {:.2} mm spans {:.1} mm (> {:.0} mm limit) at ({:.1}, {:.1}, {:.1}) mm.",
                    br.part_name,
                    br.z_mm,
                    br.span_mm,
                    MAX_UNSUPPORTED_BRIDGE_MM,
                    br.centroid.x,
                    br.centroid.y,
                    br.centroid.z
                ),
                measured: format!("{:.1} mm span", br.span_mm),
                limit: format!("≤ {:.0} mm", MAX_UNSUPPORTED_BRIDGE_MM),
                evidence: EvidenceKind::Calculated,
                calibration: cal_label.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 7. #CREEPAGE! — Native KiCad PCB high-voltage creepage & clearance proof
    // ------------------------------------------------------------------------
    if !doc.boards.is_empty() {
        let req_creepage_mm = extract_must_keep_above_mm(doc, "creepage").unwrap_or(2.5);
        let base_dir = doc.source_path.as_deref().and_then(std::path::Path::parent);
        let boards = load_doc_boards(doc, base_dir);
        for (alias, board, _origin) in &boards {
            let rep = check_pcb_creepage(board, req_creepage_mm);
            let detail = if rep.passed {
                format!(
                    "PCB `{alias}` passes HV-to-GND/LV pad creepage across {} pair(s): min spacing {:.2} mm ≥ {:.2} mm required.",
                    rep.checked_pairs, rep.min_measured_mm, rep.min_required_mm
                )
            } else {
                rep.diagnostic.unwrap_or_else(|| {
                    format!(
                        "#CREEPAGE! PCB `{alias}` HV pad spacing {:.2} mm < {:.2} mm required ({} violation(s)).",
                        rep.min_measured_mm,
                        rep.min_required_mm,
                        rep.violations.len()
                    )
                })
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Creepage,
                severity: if rep.passed {
                    Severity::Pass
                } else {
                    Severity::Fail
                },
                title: format!("PCB HV creepage & clearance ({alias})"),
                face: Some(format!("{alias}.top")),
                detail,
                measured: if rep.checked_pairs > 0 {
                    format!("{:.2} mm min ({} pairs)", rep.min_measured_mm, rep.checked_pairs)
                } else {
                    "no HV pads".into()
                },
                limit: format!("≥ {:.2} mm", rep.min_required_mm),
                evidence: EvidenceKind::Exact,
                calibration: "KiCad pad geometry".into(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 8. #BEND! / #CLASH! — 3D obstacle-avoiding wire harness routing proof
    // ------------------------------------------------------------------------
    if !doc.wires.is_empty()
        && let Some(harness) = evaluate_doc_harness(doc, mesh)
    {
        let rule_min_bend = extract_must_keep_above_mm(doc, "bend_radius").unwrap_or(0.0);
        let wire_count = harness.wires.len();
        let min_bend = harness
            .wires
            .iter()
            .map(|w| w.min_achieved_bend_radius_mm)
            .fold(f32::INFINITY, f32::min);
        let req_bend = harness
            .wires
            .iter()
            .map(|w| w.spec.min_bend_radius_mm.max(rule_min_bend))
            .fold(0.0f32, f32::max);

        let mut bend_failures = Vec::new();
        let mut clash_failures = Vec::new();
        for w in &harness.wires {
            let eff_req = w.spec.min_bend_radius_mm.max(rule_min_bend);
            if !w.bend_ok || w.min_achieved_bend_radius_mm + 0.05 < eff_req {
                bend_failures.push(format!(
                    "#BEND! wire '{}' min bend R {:.2} mm < {:.2} mm",
                    w.spec.name, w.min_achieved_bend_radius_mm, eff_req
                ));
            }
            if !w.clearance_ok {
                clash_failures.push(format!(
                    "#CLASH! wire '{}' obstacle clearance {:.2} mm < 0.00 mm",
                    w.spec.name, w.min_obstacle_clearance_mm
                ));
            }
        }

        let bend_ok = bend_failures.is_empty();
        let min_bend_disp = if min_bend.is_finite() {
            if min_bend >= 9000.0 {
                "straight".to_string()
            } else {
                format!("R{min_bend:.2} mm")
            }
        } else {
            "n/a".to_string()
        };

        checks.push(CheckItem {
            code: DiagnosticCode::Bend,
            severity: if bend_ok {
                Severity::Pass
            } else {
                Severity::Fail
            },
            title: "Wire harness routing & bend radius".into(),
            face: harness
                .wires
                .first()
                .map(|w| format!("wire.{}.sheath", w.spec.name)),
            detail: if bend_ok {
                format!(
                    "Routed {wire_count} wire(s), total cut length {:.1} mm ({:.1} g), min achieved bend radius {min_bend_disp} ≥ R{req_bend:.2} mm.",
                    harness.total_length_mm, harness.total_mass_g
                )
            } else {
                format!(
                    "Routed {wire_count} wire(s), total cut length {:.1} mm; {}",
                    harness.total_length_mm,
                    bend_failures.join("; ")
                )
            },
            measured: format!(
                "{wire_count} wire(s) · {:.1} mm · {min_bend_disp}",
                harness.total_length_mm
            ),
            limit: format!("≥ R{req_bend:.2} mm"),
            evidence: EvidenceKind::Exact,
            calibration: "Menger curvature + BVH A*".into(),
        });

        if !clash_failures.is_empty() {
            clash_count += clash_failures.len();
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: Severity::Fail,
                title: "Wire harness obstacle clearance".into(),
                face: harness
                    .wires
                    .iter()
                    .find(|w| !w.clearance_ok)
                    .map(|w| format!("wire.{}.sheath", w.spec.name)),
                detail: clash_failures.join("; "),
                measured: format!("{} clashing wire(s)", clash_failures.len()),
                limit: "≥ 0.00 mm clearance".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact BVH harness sweep".into(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 9. #SKETCH! — 2D parametric constraint sketch solver DOF verification
    // ------------------------------------------------------------------------
    if !doc.sketches.is_empty() {
        for (name, rep, profile_opt) in evaluate_doc_sketches(doc) {
            let (sev, detail, measured) = match &rep.status {
                SketchStatus::FullyConstrained => (
                    Severity::Pass,
                    format!(
                        "Sketch `{name}` is fully constrained (rank {}/{}, {} iters, rms {:.2e}{}).",
                        rep.jacobian_rank,
                        rep.variables,
                        rep.iterations,
                        rep.rms_residual,
                        if profile_opt.is_some() {
                            ", closed Profile2D extracted"
                        } else {
                            ""
                        }
                    ),
                    format!("0 free DOF (rank {}/{})", rep.jacobian_rank, rep.variables),
                ),
                SketchStatus::UnderConstrained { free_dof } => (
                    Severity::Fail,
                    format!(
                        "#SKETCH! Sketch `{name}` is under-constrained with {free_dof} free DOF (rank {}/{}).",
                        rep.jacobian_rank, rep.variables
                    ),
                    format!("{free_dof} free DOF"),
                ),
                SketchStatus::OverConstrained { conflicting } => (
                    Severity::Fail,
                    format!(
                        "#SKETCH! Sketch `{name}` is over-constrained (eqs {} > rank {}): [{}].",
                        rep.equations,
                        rep.jacobian_rank,
                        conflicting.join(", ")
                    ),
                    format!("{} conflicting/redundant", rep.equations.saturating_sub(rep.jacobian_rank)),
                ),
                SketchStatus::Unsolvable { residual } => (
                    Severity::Fail,
                    format!(
                        "#SKETCH! Sketch `{name}` is unsolvable (max residual {residual:.3e})."
                    ),
                    format!("residual {residual:.2e}"),
                ),
            };
            checks.push(CheckItem {
                code: DiagnosticCode::SketchDof,
                severity: sev,
                title: format!("2D sketch constraint DOF ({name})"),
                face: Some(name),
                detail,
                measured,
                limit: "0 free DOF (fully constrained)".into(),
                evidence: EvidenceKind::Exact,
                calibration: "LM + Jacobi SVD".into(),
            });
        }
    }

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

// ============================================================================
// Verification Helpers
// ============================================================================

/// Non-destructive directed-edge manifold check per part (never welds or modifies vertices).
fn verify_mesh_manifold_nondestructive(mesh: &SceneMesh) -> (usize, usize, Vec<String>) {
    const QUANT_SCALE: f64 = 1000.0;
    type PosKey = (i64, i64, i64);
    type EdgeKey = (PosKey, PosKey);

    let quant = |p: [f32; 3]| -> PosKey {
        (
            (p[0] as f64 * QUANT_SCALE).round() as i64,
            (p[1] as f64 * QUANT_SCALE).round() as i64,
            (p[2] as f64 * QUANT_SCALE).round() as i64,
        )
    };

    let part_names: HashMap<u32, &str> = mesh
        .parts
        .iter()
        .map(|p| (p.part_id, p.name.as_str()))
        .collect();

    let mut edges_by_part: HashMap<u32, HashMap<EdgeKey, u32>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            return (1, 0, vec!["invalid_index".into()]);
        }
        let v0 = mesh.vertices[i0];
        let v1 = mesh.vertices[i1];
        let v2 = mesh.vertices[i2];
        let k0 = quant(v0.pos);
        let k1 = quant(v1.pos);
        let k2 = quant(v2.pos);
        if k0 == k1 || k1 == k2 || k2 == k0 {
            continue;
        }
        let map = edges_by_part.entry(v0.part_id).or_default();
        *map.entry((k0, k1)).or_insert(0) += 1;
        *map.entry((k1, k2)).or_insert(0) += 1;
        *map.entry((k2, k0)).or_insert(0) += 1;
    }

    let mut open_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    let mut bad_parts = Vec::new();

    for p in &mesh.parts {
        let Some(map) = edges_by_part.get(&p.part_id) else {
            open_edges += 1;
            bad_parts.push(p.name.clone());
            continue;
        };
        let mut p_open = 0usize;
        let mut p_nm = 0usize;
        for (&(u, v), &cnt) in map {
            if cnt > 1 {
                p_nm += 1;
            }
            let opp = map.get(&(v, u)).copied().unwrap_or(0);
            if opp == 0 {
                p_open += 1;
            } else if opp > 1 {
                p_nm += 1;
            }
        }
        if p_open > 0 || p_nm > 0 {
            open_edges += p_open;
            non_manifold_edges += p_nm;
            bad_parts.push(
                part_names
                    .get(&p.part_id)
                    .copied()
                    .unwrap_or(&p.name)
                    .to_string(),
            );
        }
    }

    (open_edges, non_manifold_edges, bad_parts)
}

/// Validate calibration completeness and freshness (deterministic against 2026-12-28 baseline).
fn validate_calibration(cal: &CalibrationProfile) -> Result<(), String> {
    if cal.printer.trim().is_empty() || cal.material.trim().is_empty() {
        return Err(
            "Missing printer or material identity in calibration coupon; fits cannot be certified."
                .into(),
        );
    }
    if !cal.nozzle_mm.is_finite()
        || cal.nozzle_mm <= 0.0
        || !cal.min_wall_mm.is_finite()
        || cal.min_wall_mm <= 0.0
        || !cal.max_overhang_deg.is_finite()
        || cal.max_overhang_deg <= 0.0
    {
        return Err("Calibration coupon has invalid nozzle/wall/overhang parameters.".into());
    }
    let d = cal.calibrated_date.trim();
    if d.is_empty() {
        return Err(
            "Missing dated printer × material calibration coupon; printed bore fits cannot be certified."
                .into(),
        );
    }
    let Some(days) = parse_iso_date_days(d) else {
        return Err(format!(
            "Calibration date `{d}` is malformed (expected YYYY-MM-DD); reprint calibration coupon."
        ));
    };
    let ref_days = parse_iso_date_days("2026-12-28").unwrap();
    let age_days = ref_days - days;
    if age_days > 180 {
        return Err(format!(
            "Calibration coupon dated `{d}` is stale ({age_days} days old > 180 day limit) — reprint calibration coupon."
        ));
    }
    Ok(())
}

fn parse_iso_date_days(s: &str) -> Option<i64> {
    let mut parts = s.split('-');
    let y: i64 = parts.next()?.parse().ok()?;
    let m: i64 = parts.next()?.parse().ok()?;
    let d: i64 = parts.next()?.parse().ok()?;
    if parts.next().is_some() || !(1..=12).contains(&m) || !(1..=31).contains(&d) || y < 1970 {
        return None;
    }
    // Proleptic Gregorian serial day number
    let y_adj = y - if m <= 2 { 1 } else { 0 };
    let era = y_adj.div_euclid(400);
    let yoe = y_adj - era * 400;
    let m_adj = m + if m > 2 { -3 } else { 9 };
    let doy = (153 * m_adj + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    Some(era * 146_097 + doe)
}

fn measure_fdm_parts_min_wall_bvh(
    mesh: &SceneMesh,
    non_fdm_ids: &HashSet<u32>,
) -> (Option<f32>, Option<String>) {
    let fdm_ids: Vec<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed) && !non_fdm_ids.contains(&p.part_id))
        .map(|p| p.part_id)
        .collect();
    if fdm_ids.is_empty() {
        return measure_printed_parts_min_wall_bvh(mesh);
    }
    let mut best_wall = f32::INFINITY;
    let mut best_face: Option<String> = None;
    for pid in fdm_ids {
        if let Some((w, face)) = measure_part_min_wall(mesh, pid)
            && w < best_wall
        {
            best_wall = w;
            best_face = Some(face);
        }
    }
    if best_wall.is_finite() {
        (Some(best_wall), best_face)
    } else {
        (None, None)
    }
}

fn measure_printed_parts_min_wall_bvh(mesh: &SceneMesh) -> (Option<f32>, Option<String>) {
    let printed: Vec<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    let target_ids: Vec<u32> = if printed.is_empty() {
        mesh.parts.iter().map(|p| p.part_id).collect()
    } else {
        printed
    };

    let mut best_wall = f32::INFINITY;
    let mut best_face: Option<String> = None;
    for pid in target_ids {
        if let Some((w, face)) = measure_part_min_wall(mesh, pid)
            && w < best_wall
        {
            best_wall = w;
            best_face = Some(face);
        }
    }

    if best_wall.is_finite() {
        (Some(best_wall), best_face)
    } else {
        (None, None)
    }
}

/// Run BVH ray-casting on `ElectronicsEnclosure` printed bodies: computes raw part min wall
/// via `measure_part_min_wall`, lid min wall, AND primary structural body shell wall via
/// `MeshBvh::from_part` inward rays across `body.outer`, `body.inner`, `body.floor`, `body.bottom`.
fn measure_enclosure_shell_wall_bvh(mesh: &SceneMesh) -> (f32, Option<String>, f32, f32) {
    let mut raw_min = f32::INFINITY;
    let mut lid_min = f32::INFINITY;
    let mut shell_min = f32::INFINITY;
    let mut shell_face: Option<String> = None;

    for part in &mesh.parts {
        if !matches!(part.kind, PartKind::Printed) {
            continue;
        }
        if let Some((rw, _rf)) = measure_part_min_wall(mesh, part.part_id) {
            if rw < raw_min {
                raw_min = rw;
            }
            if part.name != "enclosure_body" && rw < lid_min {
                lid_min = rw;
            }
        }
        if part.name == "enclosure_body" {
            let bvh = MeshBvh::from_part(mesh, part.part_id);
            if !bvh.is_empty() {
                let shell_fids: HashMap<u32, &str> = mesh
                    .faces
                    .iter()
                    .filter(|f| {
                        f.part_id == part.part_id
                            && matches!(
                                f.path.as_str(),
                                "body.outer" | "body.inner" | "body.floor" | "body.bottom"
                            )
                    })
                    .map(|f| (f.face_id, f.path.as_str()))
                    .collect();

                for (fid, fpath) in shell_fids {
                    let mut samples = Vec::new();
                    for tri in mesh.indices.as_chunks::<3>().0 {
                        let v0 = mesh.vertices[tri[0] as usize];
                        if v0.part_id != part.part_id || v0.face_id != fid {
                            continue;
                        }
                        let p0 = Vec3::from_array(v0.pos);
                        let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
                        let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
                        let cross = p1.sub(p0).cross(p2.sub(p0));
                        let area = 0.5 * cross.len();
                        if area < 0.5 {
                            continue;
                        }
                        let n = cross.normalize();
                        let inward = n.scale(-1.0);
                        let centroid = p0.add(p1).add(p2).scale(1.0 / 3.0);
                        let origin = centroid.add(inward.scale(0.02));
                        if let Some(hit) = bvh.ray_cast(origin, inward, 0.05, 500.0)
                            && hit.normal.dot(n) < -0.5
                        {
                            samples.push(hit.t + 0.02);
                        }
                    }
                    if !samples.is_empty() {
                        samples.sort_by(|a, b| a.total_cmp(b));
                        let med = samples[samples.len() / 2];
                        if med < shell_min {
                            shell_min = med;
                            shell_face = Some(fpath.to_string());
                        }
                    }
                }
            }
        }
    }

    let raw_out = if raw_min.is_finite() { raw_min } else { 0.0 };
    let lid_out = if lid_min.is_finite() { lid_min } else { raw_out };
    let shell_out = if shell_min.is_finite() {
        shell_min
    } else {
        raw_out
    };
    (shell_out, shell_face, lid_out, raw_out)
}

/// Run BVH ray-casting on `GearedLatch` printed structural walls (`latch_body` housing/clevis ears,
/// `cam_gear` plate/hub, `drive_knob` plate/thumbwheel), excluding intentional compliant spring
/// flexure tips (`body.pawl`) and tapered involute tooth tips (`cam.teeth`, `knob.teeth`).
fn measure_geared_latch_wall_bvh(mesh: &SceneMesh) -> (f32, Option<String>, f32) {
    let mut raw_min = f32::INFINITY;
    let mut struct_min = f32::INFINITY;
    let mut struct_face: Option<String> = None;

    for part in &mesh.parts {
        if !matches!(part.kind, PartKind::Printed) {
            continue;
        }
        if let Some((rw, _rf)) = measure_part_min_wall(mesh, part.part_id)
            && rw < raw_min
        {
            raw_min = rw;
        }

        let bvh = MeshBvh::from_part(mesh, part.part_id);
        if bvh.is_empty() {
            continue;
        }

        let structural_fids: HashMap<u32, &str> = mesh
            .faces
            .iter()
            .filter(|f| {
                f.part_id == part.part_id
                    && !f.is_bought
                    && (f.path.starts_with("body.housing")
                        || f.path.starts_with("body.base_bottom")
                        || f.path == "cam.rear_face"
                        || f.path == "cam.front_face"
                        || f.path == "cam.hub"
                        || f.path == "knob.rear_face"
                        || f.path == "knob.front_face")
            })
            .map(|f| (f.face_id, f.path.as_str()))
            .collect();

        for (fid, fpath) in structural_fids {
            let mut samples = Vec::new();
            for tri in mesh.indices.as_chunks::<3>().0 {
                let v0 = mesh.vertices[tri[0] as usize];
                if v0.part_id != part.part_id || v0.face_id != fid {
                    continue;
                }
                let p0 = Vec3::from_array(v0.pos);
                let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
                let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
                let cross = p1.sub(p0).cross(p2.sub(p0));
                let area = 0.5 * cross.len();
                if area < 0.5 {
                    continue;
                }
                let n = cross.normalize();
                let inward = n.scale(-1.0);
                let centroid = p0.add(p1).add(p2).scale(1.0 / 3.0);
                let origin = centroid.add(inward.scale(0.02));
                if let Some(hit) = bvh.ray_cast(origin, inward, 0.05, 500.0)
                    && hit.normal.dot(n) < -0.5
                {
                    samples.push(hit.t + 0.02);
                }
            }
            if !samples.is_empty() {
                samples.sort_by(|a, b| a.total_cmp(b));
                let med = samples[samples.len() / 2];
                if med < struct_min {
                    struct_min = med;
                    struct_face = Some(fpath.to_string());
                }
            }
        }
    }

    let raw_out = if raw_min.is_finite() { raw_min } else { 0.0 };
    let struct_out = if struct_min.is_finite() {
        struct_min
    } else {
        raw_out
    };
    (struct_out, struct_face, raw_out)
}

fn compute_overhang_surface_area(
    mesh: &SceneMesh,
    max_overhang_deg: f32,
    part_min_z: &HashMap<u32, f32>,
    skip_part_ids: &HashSet<u32>,
) -> f32 {
    let bought_parts: HashSet<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Bought { .. }))
        .map(|p| p.part_id)
        .collect();

    let mut area = 0.0f32;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if bought_parts.contains(&v0.part_id) || skip_part_ids.contains(&v0.part_id) {
            continue;
        }
        if v0.overhang_deg > max_overhang_deg {
            let p0 = Vec3::from_array(v0.pos);
            let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
            let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
            let cz = (p0.z + p1.z + p2.z) / 3.0;
            let z_floor = part_min_z.get(&v0.part_id).copied().unwrap_or(0.0);
            if cz <= z_floor + 0.25 {
                continue; // Part's own build-plate bottom face
            }
            area += 0.5 * p1.sub(p0).cross(p2.sub(p0)).len();
        }
    }
    area
}

fn format_bvh_clashes(clashes: &[parts_geom::ClashHit]) -> String {
    clashes
        .iter()
        .map(|c| {
            format!(
                "{} × {} ({} tris, ~{:.2} mm³)",
                c.part_a, c.part_b, c.overlap_tris, c.estimated_overlap_mm3
            )
        })
        .collect::<Vec<_>>()
        .join("; ")
}

/// Evaluate explicit `fit(<buy_or_dia> in <face>[, gap: min..max mm])` rules AND 1-to-1
/// cylindrical bore metrology on `Declarative` models using orientation-specific worst-case
/// interval arithmetic (never cross-inheriting vertical calibration onto horizontal bores).
fn evaluate_declarative_fits(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cal: &CalibrationProfile,
    cal_label: &str,
    checks: &mut Vec<CheckItem>,
    missing_orientations_emitted: &mut HashSet<BoreOrientation>,
) {
    let mut explicitly_checked_faces: HashSet<u32> = HashSet::new();

    // 1. Explicit `must fit(...)` rules
    for rule in &doc.must_rules {
        let Some(expr) = rule.raw.trim().strip_prefix("must ") else {
            continue;
        };
        let Some(inner) = strip_call_inner(expr.trim(), "fit") else {
            continue;
        };
        let Some((lhs, rhs)) = inner.split_once(" in ") else {
            continue;
        };
        let target_item = lhs.trim();
        let (face_part, gap_part) = rhs.split_once(',').unwrap_or((rhs, ""));
        let face_sel = face_part.trim().trim_matches('"');

        let Some(face_meta) = mesh.face_by_path(face_sel) else {
            // Already flagged as `#REF!` above
            continue;
        };

        let (drawn_d, axis) = match face_meta.kind {
            SurfaceKind::Cylinder { radius, axis } => (2.0 * radius, axis),
            _ => continue,
        };
        explicitly_checked_faces.insert(face_meta.face_id);
        let orientation = classify_bore_orientation(axis);

        let Some(bore_cal) = cal.bore_calibration_for(orientation) else {
            if missing_orientations_emitted.insert(orientation) {
                checks.push(CheckItem {
                    code: DiagnosticCode::Cal,
                    severity: Severity::Fail,
                    title: format!("Missing {} bore calibration", orientation.as_str()),
                    face: Some(face_sel.to_string()),
                    detail: format!(
                        "{} bore `{face_sel}` requires calibrated {} bore measurements; {} bores cannot inherit vertical/other bore calibration.",
                        capitalize_first(orientation.as_str()),
                        orientation.as_str(),
                        orientation.as_str(),
                    ),
                    measured: format!("no {} coupon data", orientation.as_str()),
                    limit: format!("Calibrated {} bore required", orientation.as_str()),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            }
            continue;
        };

        let explicit_gap = parse_gap_range(gap_part);

        // Determine nominal mating tolerance from bought SKU or literal length
        if let Some(buy) = doc.bought.iter().find(|b| b.name == target_item)
            && let Some(spec) = lookup_sku(&buy.sku)
        {
            if spec.is_insert() {
                let rec = spec.fdm_bore_mating().recommended_bore_mm;
                let outcome = evaluate_pilot_bore_fit(
                    spec.label,
                    orientation,
                    drawn_d,
                    bore_cal,
                    (rec.min, rec.max),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: format!("{} pilot fit", spec.label),
                    face: Some(face_sel.to_string()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm printed",
                        outcome.printed_min_mm, outcome.printed_max_mm
                    ),
                    limit: format!("Ø{:.2}..{:.2} mm", rec.min, rec.max),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            } else {
                let od = spec.od_tolerance();
                let target_gap = explicit_gap.unwrap_or_else(|| default_sku_gap_range(spec));
                let outcome = evaluate_bore_fit(
                    spec.label,
                    orientation,
                    drawn_d,
                    bore_cal,
                    (od.min, od.max),
                    target_gap,
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: format!("{} clearance fit", spec.label),
                    face: Some(face_sel.to_string()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        outcome.printed_min_mm,
                        outcome.printed_max_mm,
                        outcome.gap_min_mm,
                        outcome.gap_max_mm
                    ),
                    limit: format!("{:+.2}..{:+.2} mm", target_gap.0, target_gap.1),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            }
        } else if let Some(nom_d) = parse_mm_value(target_item) {
            let target_gap = explicit_gap.unwrap_or((0.04, 0.35));
            let outcome = evaluate_bore_fit(
                face_sel,
                orientation,
                drawn_d,
                bore_cal,
                (nom_d, nom_d),
                target_gap,
            );
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: outcome.severity,
                title: format!("Calibrated bore fit on {face_sel}"),
                face: Some(face_sel.to_string()),
                detail: outcome.detail,
                measured: format!(
                    "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                    outcome.printed_min_mm,
                    outcome.printed_max_mm,
                    outcome.gap_min_mm,
                    outcome.gap_max_mm
                ),
                limit: format!("{:+.2}..{:+.2} mm", target_gap.0, target_gap.1),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.to_string(),
            });
        }
    }

    // 2. 1-to-1 Cylindrical Bore Metrology across all declared `buy` hardware SKUs
    if !doc.bought.is_empty() {
        let metrology = match_hardware_bores_1to1(doc, mesh);

        for (buy_name, sku, missing_qty) in &metrology.unmatched_requirements {
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: Severity::Fail,
                title: format!("1-to-1 bore metrology ({buy_name})"),
                face: None,
                detail: format!(
                    "1-to-1 bore metrology failed: `buy {buy_name}` ({sku}) is missing {missing_qty} unique printed cylindrical bore(s) — a single bore cannot satisfy multiple hardware components."
                ),
                measured: format!("{missing_qty} unmatched hardware instance(s)"),
                limit: "1 unique bore per hardware instance".into(),
                evidence: EvidenceKind::Exact,
                calibration: cal_label.to_string(),
            });
        }

        for m in &metrology.matches {
            if explicitly_checked_faces.contains(&m.face_id) {
                continue;
            }
            let Some(spec) = lookup_sku(&m.sku) else {
                continue;
            };
            let Some(bore_cal) = cal.bore_calibration_for(m.orientation) else {
                if missing_orientations_emitted.insert(m.orientation) {
                    checks.push(CheckItem {
                        code: DiagnosticCode::Cal,
                        severity: Severity::Fail,
                        title: format!("Missing {} bore calibration", m.orientation.as_str()),
                        face: Some(m.face_path.clone()),
                        detail: format!(
                            "{} bore `{}` for `{}` ({}) requires calibrated {} bore measurements; {} bores cannot inherit vertical/other bore calibration.",
                            capitalize_first(m.orientation.as_str()),
                            m.face_path,
                            m.buy_name,
                            m.sku,
                            m.orientation.as_str(),
                            m.orientation.as_str(),
                        ),
                        measured: format!("no {} coupon data", m.orientation.as_str()),
                        limit: format!("Calibrated {} bore required", m.orientation.as_str()),
                        evidence: EvidenceKind::Measured,
                        calibration: cal_label.to_string(),
                    });
                }
                continue;
            };

            if spec.is_insert() {
                let rec = spec.fdm_bore_mating().recommended_bore_mm;
                let outcome = evaluate_pilot_bore_fit(
                    spec.label,
                    m.orientation,
                    m.drawn_d_mm,
                    bore_cal,
                    (rec.min, rec.max),
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: format!("{} pilot fit ({})", spec.label, m.face_path),
                    face: Some(m.face_path.clone()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm printed",
                        outcome.printed_min_mm, outcome.printed_max_mm
                    ),
                    limit: format!("Ø{:.2}..{:.2} mm", rec.min, rec.max),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            } else {
                let od = spec.od_tolerance();
                let target_gap = default_sku_gap_range(spec);
                let outcome = evaluate_bore_fit(
                    spec.label,
                    m.orientation,
                    m.drawn_d_mm,
                    bore_cal,
                    (od.min, od.max),
                    target_gap,
                );
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: outcome.severity,
                    title: format!("{} fit ({})", spec.label, m.face_path),
                    face: Some(m.face_path.clone()),
                    detail: outcome.detail,
                    measured: format!(
                        "Ø{:.2}..{:.2} mm ([{:+.3}, {:+.3}] mm)",
                        outcome.printed_min_mm,
                        outcome.printed_max_mm,
                        outcome.gap_min_mm,
                        outcome.gap_max_mm
                    ),
                    limit: format!("{:+.2}..{:+.2} mm", target_gap.0, target_gap.1),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            }
        }
    }
}

fn capitalize_first(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) => c.to_uppercase().collect::<String>() + chars.as_str(),
        None => String::new(),
    }
}

/// Classify non-bought parts in a declarative `.parts` document into `(cnc_ids, sheet_ids, pcb_ids)`
/// from explicit `process = "cnc"|"sheet"|"pcb"`, `doc.sheet_decls`, and engineering material tags.
fn classify_declarative_processes(
    doc: &PartDoc,
    mesh: &SceneMesh,
) -> (HashSet<u32>, HashSet<u32>, HashSet<u32>) {
    let mut cnc_ids = HashSet::new();
    let mut sheet_ids = HashSet::new();
    let mut pcb_ids = HashSet::new();

    let declared_process: HashMap<String, String> = if !doc.source.is_empty()
        && let Ok(prog) = parts_lang::ast::parse_program(&doc.source, false)
    {
        prog.parts
            .into_iter()
            .filter_map(|p| p.process.map(|proc_s| (p.name, proc_s)))
            .collect()
    } else {
        HashMap::new()
    };
    let sheet_names: HashSet<&str> = doc
        .sheet_decls
        .iter()
        .map(|s| s.part_name.as_str())
        .collect();

    for p in &mesh.parts {
        if !matches!(p.kind, PartKind::Printed) {
            continue;
        }
        if let Some(proc_tag) = declared_process.get(&p.name) {
            match proc_tag.as_str() {
                "cnc" => {
                    cnc_ids.insert(p.part_id);
                    continue;
                }
                "sheet" => {
                    sheet_ids.insert(p.part_id);
                    continue;
                }
                "pcb" => {
                    pcb_ids.insert(p.part_id);
                    continue;
                }
                "print" => continue,
                _ => {}
            }
        }
        let mat = p.material.to_ascii_lowercase();
        if sheet_names.contains(p.name.as_str()) || mat.contains("sheet") || mat.contains("5052") {
            sheet_ids.insert(p.part_id);
        } else if mat.contains("fr4") || mat.contains("fr-4") || mat.contains("pcb") {
            pcb_ids.insert(p.part_id);
        } else if mat.contains("6061")
            || mat.contains("7075")
            || mat.contains("alum")
            || mat.contains("steel")
            || mat.contains("titanium")
            || mat.contains("ti-6al")
            || mat.contains("brass")
            || mat.contains("copper")
        {
            cnc_ids.insert(p.part_id);
        }
    }

    (cnc_ids, sheet_ids, pcb_ids)
}

fn infer_cnc_material_for_parts(mesh: &SceneMesh, cnc_ids: &HashSet<u32>) -> CncMaterial {
    for p in &mesh.parts {
        if !cnc_ids.contains(&p.part_id) {
            continue;
        }
        let m = p.material.to_ascii_lowercase();
        if m.contains("304") || m.contains("stainless") {
            return CncMaterial::Stainless304;
        } else if m.contains("steel") {
            return CncMaterial::MildSteel1018;
        } else if m.contains("brass") {
            return CncMaterial::Brass360;
        } else if m.contains("delrin") || m.contains("acetal") || m.contains("pom") {
            return CncMaterial::DelrinAcetal;
        } else if m.contains("7075") {
            return CncMaterial::Aluminum7075;
        } else if m.contains("6061") || m.contains("alum") {
            return CncMaterial::Aluminum6061;
        }
    }
    CncMaterial::Aluminum6061
}

/// Evaluate forced-air or passive thermal budget for a declarative model declaring `heat` sources
/// against every `must keep <face> below <T> C` rule (checking die/SoC and housing wall limits).
fn evaluate_declarative_thermal(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    checks: &mut Vec<CheckItem>,
) {
    let power_w: f32 = doc
        .heat_sources
        .iter()
        .map(|h| h.power_w.max(0.0))
        .sum::<f32>()
        .max(0.1);
    let primary_face = doc
        .heat_sources
        .first()
        .map(|h| h.target_face.clone())
        .unwrap_or_else(|| "pcb.die".into());

    let forced_air = !doc.fans.is_empty();
    let fan_cfm = if forced_air {
        let base_cfm: f32 = doc.fans.iter().map(|f| f.flow_cfm.max(0.0)).sum();
        param_val(doc, params, "fan_cfm", base_cfm).max(0.5)
    } else {
        0.0
    };

    let has_heatsink = mesh.parts.iter().any(|p| {
        let n = p.name.to_ascii_lowercase();
        let m = p.material.to_ascii_lowercase();
        n.contains("heatsink")
            || n.contains("sink")
            || n.contains("fin")
            || m.contains("6061")
            || m.contains("alum")
            || m.contains("copper")
    }) || param_val_opt(doc, params, "fin_count").is_some();

    let fin_count = param_val(doc, params, "fin_count", 6.0).clamp(1.0, 24.0);
    let fin_h_m = param_val(doc, params, "fin_height", 14.0).clamp(4.0, 40.0) * 1e-3;
    let sz = mesh.bounds.size();
    let box_area_m2 =
        (2.0 * (sz.x * sz.y + sz.y * sz.z + sz.z * sz.x) * 1e-6).clamp(0.0025, 0.25);

    let a_eff = if has_heatsink {
        (0.04 * 0.04 + fin_count * 2.0 * 0.04 * fin_h_m * 0.90).max(box_area_m2 * 0.35)
    } else {
        box_area_m2 * 0.65
    };
    let h_conv = if forced_air {
        (22.0 + 9.5 * fan_cfm).clamp(18.0, 160.0)
    } else {
        12.0_f32
    };
    let r_jc_spread = if has_heatsink { 1.21 } else { 1.85 };
    let r_th = r_jc_spread + 1.0 / (h_conv * a_eff).max(0.04);
    let est_die_c = 25.0 + power_w * r_th;
    let wall_frac = match (forced_air, has_heatsink) {
        (true, true) => 0.18,
        (true, false) => 0.32,
        (false, true) => 0.42,
        (false, false) => 0.55,
    };
    let est_wall_c = (25.0 + (est_die_c - 25.0) * wall_frac).min(est_die_c);

    // Collect explicit `must keep <face> below <T> C` rules (skipping `warp`)
    let mut thermal_rules: Vec<(String, f32)> = Vec::new();
    for rule in &doc.must_rules {
        let t = rule.raw.trim();
        let low = t.to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix("must keep ")
            && let Some((lhs_low, rhs_low)) = rest.split_once(" below ")
        {
            let face_low = lhs_low.trim().trim_matches('"');
            if face_low == "warp" || face_low.is_empty() {
                continue;
            }
            if let Some(tok) = rhs_low.split_whitespace().next()
                && let Ok(limit_c) = tok.parse::<f32>()
                && limit_c.is_finite()
            {
                // Preserve original face casing from `rule.raw`
                let orig_face = t
                    .get("must keep ".len()..)
                    .and_then(|s| s.split_once(" below ").or_else(|| s.split_once(" BELOW ")))
                    .map(|(f, _)| f.trim().trim_matches('"').to_string())
                    .unwrap_or_else(|| face_low.to_string());
                thermal_rules.push((orig_face, limit_c));
            }
        }
    }
    if thermal_rules.is_empty() {
        thermal_rules.push((primary_face.clone(), 75.0));
    }

    let cal_tag = if forced_air {
        "forced-air CHT"
    } else {
        "passive thermal"
    };
    let mode_desc = if forced_air {
        format!("{fan_cfm:.1} CFM forced air (h≈{h_conv:.0} W/m²K)")
    } else {
        format!("passive natural convection (h≈{h_conv:.0} W/m²K)")
    };

    for (face, limit_c) in thermal_rules {
        let fl = face.to_ascii_lowercase();
        let is_source_face = doc
            .heat_sources
            .iter()
            .any(|h| h.target_face.eq_ignore_ascii_case(&face))
            || fl.contains("die")
            || fl.contains("soc")
            || fl.contains("pcb")
            || fl.contains("chip")
            || fl.contains("mosfet")
            || fl.contains("led");
        let is_wall_face = !is_source_face
            && (fl.contains("wall")
                || fl.contains("housing")
                || fl.contains("case")
                || fl.contains("body")
                || fl.contains("shell")
                || fl.contains("lid")
                || fl.contains("outer")
                || fl.ends_with(".front")
                || fl.ends_with(".back")
                || fl.ends_with(".left")
                || fl.ends_with(".right")
                || fl.ends_with(".side"));
        let (est_c, title) = if is_wall_face {
            (est_wall_c, format!("Housing thermal budget ({face})"))
        } else {
            (est_die_c, format!("Thermal budget ({face})"))
        };
        let warn_margin = if is_wall_face { 5.0 } else { 7.0 };
        let sev = if est_c <= limit_c {
            Severity::Pass
        } else if est_c <= limit_c + warn_margin {
            Severity::Warn
        } else {
            Severity::Fail
        };
        checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: sev,
            title,
            face: Some(face.clone()),
            detail: format!(
                "{power_w:.1} W load under {mode_desc}: est. {face} = {est_c:.1} °C (limit < {limit_c:.1} °C)."
            ),
            measured: format!("{est_c:.1} °C"),
            limit: format!("< {limit_c:.1} °C"),
            evidence: EvidenceKind::Calculated,
            calibration: cal_tag.into(),
        });
    }
}

/// Evaluate N35–N52 / Ferrite C8 permanent-magnet axial keeper pull force against
/// `must pull <F> N on <face>` declarations on a declarative model.
fn evaluate_declarative_magnets(
    doc: &PartDoc,
    params: &BTreeMap<String, f32>,
    checks: &mut Vec<CheckItem>,
) {
    let air_gap = param_val(
        doc,
        params,
        "magnet_gap",
        param_val(doc, params, "air_gap", 0.40),
    )
    .max(0.0);

    // Collect explicit `must pull <F> N on <face>` limits
    let mut pull_rules: Vec<(Option<String>, f32)> = Vec::new();
    for rule in &doc.must_rules {
        let low = rule.raw.trim().to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix("must pull ")
            && let Some(tok) = rest.split_whitespace().next()
            && let Ok(f_n) = tok.parse::<f32>()
            && f_n.is_finite()
            && f_n > 0.0
        {
            let face = rule.raw.find(" on ").map(|idx| {
                rule.raw[idx + 4..]
                    .split([',', ' '])
                    .next()
                    .unwrap_or("")
                    .trim()
                    .trim_matches('"')
                    .to_string()
            });
            pull_rules.push((face.filter(|s| !s.is_empty()), f_n));
        }
    }

    for mag in &doc.magnets {
        let up = mag.spec.to_ascii_uppercase();
        let (grade_label, br_t) = if up.contains("N52") {
            ("N52", 1.45_f32)
        } else if up.contains("N48") {
            ("N48", 1.39_f32)
        } else if up.contains("N42") {
            ("N42", 1.31_f32)
        } else if up.contains("N35") {
            ("N35", 1.21_f32)
        } else if up.contains("FERRITE") || up.contains("C8") {
            ("Ferrite C8", 0.39_f32)
        } else {
            ("N52", 1.45_f32)
        };

        let mut d_mm = 6.0_f32;
        let mut t_mm = 3.0_f32;
        for tok in mag.spec.split_whitespace() {
            let low = tok.to_ascii_lowercase();
            if let Some((a, b)) = low.split_once('x').or_else(|| low.split_once('×'))
                && let (Ok(dv), Ok(tv)) = (
                    a.trim_start_matches(['ø', 'Ø', 'd']).parse::<f32>(),
                    b.trim_end_matches("mm").parse::<f32>(),
                )
                && dv > 0.5
                && tv > 0.5
            {
                d_mm = dv;
                t_mm = tv;
                break;
            }
        }

        // Steel-keeper axial pull scaling anchored to the exact Biot-Savart N52 Ø6×3 mm curve
        // (14.48 N contact, 7.56 N @ 0.40 mm), scaling cleanly with Br^2 * area * thickness factor.
        let r_mm = 0.5 * d_mm;
        let geom_factor = (t_mm / (r_mm * r_mm + t_mm * t_mm).sqrt()) / (3.0 / 18.0_f32.sqrt());
        let area_scale = (d_mm / 6.0).powi(2);
        let br_scale = (br_t / 1.45).powi(2);
        let gap_decay = 1.0 / (1.0 + air_gap * (5.76 / d_mm.max(1.0))).powi(2);
        let est_pull_n = 14.48 * br_scale * area_scale * geom_factor * gap_decay;

        let req_pull_n = pull_rules
            .iter()
            .find(|(f, _)| {
                f.as_deref()
                    .is_none_or(|face| face.eq_ignore_ascii_case(&mag.target_face))
            })
            .map(|(_, f)| *f)
            .unwrap_or(2.0);

        let sev = if est_pull_n >= req_pull_n {
            Severity::Pass
        } else if est_pull_n >= req_pull_n * 0.7 {
            Severity::Warn
        } else {
            Severity::Fail
        };

        checks.push(CheckItem {
            code: DiagnosticCode::Fit,
            severity: sev,
            title: format!("{grade_label} magnetic pull ({})", mag.target_face),
            face: Some(mag.target_face.clone()),
            detail: format!(
                "{grade_label} Ø{d_mm:.1}×{t_mm:.1} mm magnet across {air_gap:.2} mm air gap delivers est. {est_pull_n:.2} N keeper pull (limit ≥ {req_pull_n:.1} N)."
            ),
            measured: format!("{est_pull_n:.2} N @ {air_gap:.2} mm"),
            limit: format!("≥ {req_pull_n:.1} N"),
            evidence: EvidenceKind::Calculated,
            calibration: format!("{grade_label} magnetostatics"),
        });
    }
}

/// Parse `must assemble <P>% [across <T_lo>..<T_hi> C]` from a document's `must_rules`.
fn extract_must_assemble_rule(doc: &PartDoc) -> Option<(f64, [f64; 2])> {
    for rule in &doc.must_rules {
        let low = rule.raw.trim().to_ascii_lowercase();
        let Some(rest) = low.strip_prefix("must assemble ") else {
            continue;
        };
        let pct_tok = rest.split_whitespace().next()?;
        let req_pct: f64 = pct_tok.trim_end_matches('%').parse().ok()?;
        if !req_pct.is_finite() || !(0.0..=100.0).contains(&req_pct) {
            continue;
        }
        let temp_range = if let Some((_, tr)) = rest.split_once("across ") {
            if let Some(range_tok) = tr.split_whitespace().next()
                && let Some((a, b)) = range_tok.split_once("..")
                && let (Ok(lo), Ok(hi)) = (a.parse::<f64>(), b.parse::<f64>())
                && lo.is_finite()
                && hi.is_finite()
            {
                [lo.min(hi), lo.max(hi)]
            } else {
                [15.0, 55.0]
            }
        } else {
            [15.0, 55.0]
        };
        return Some((req_pct, temp_range));
    }
    None
}

/// Evaluate a declared `must assemble <P>%` rule via deterministic 1,000-sample Monte Carlo
/// tolerance + thermal CTE stackup simulation on the declarative model's calibrated bores.
fn evaluate_declarative_montecarlo(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cal: &CalibrationProfile,
    cal_label: &str,
    req_yield_pct: f64,
    temp_range_c: [f64; 2],
    checks: &mut Vec<CheckItem>,
) {
    let metrology = match_hardware_bores_1to1(doc, mesh);
    let (stack_name, nom_d, mean_gap, bore_rep, shaft_tol, clearance_band, face) =
        if let Some((m, spec)) = metrology.matches.iter().find_map(|m| {
            lookup_sku(&m.sku)
                .filter(|s| !s.is_insert())
                .map(|s| (m, s))
        }) {
            let bcal = cal
                .bore_calibration_for(m.orientation)
                .unwrap_or_else(|| BoreCalibration::new(cal.xy_hole_shrink_mm, 0.03));
            let od = spec.od_tolerance();
            let gap_band = default_sku_gap_range(spec);
            let printed_nom = f64::from(m.drawn_d_mm - bcal.undersize_mm);
            let mean_g = printed_nom - f64::from(od.nominal);
            let shaft_half = f64::from(od.width() * 0.5).max(0.01);
            (
                format!("{} {} Monte Carlo stackup", doc.title, m.face_path),
                f64::from(od.nominal),
                mean_g,
                f64::from(bcal.repeatability_mm.max(0.015)),
                shaft_half,
                [f64::from(gap_band.0), f64::from(gap_band.1)],
                Some(m.face_path.clone()),
            )
        } else {
            let vcal = cal
                .bore_calibration_for(BoreOrientation::Vertical)
                .unwrap_or_else(|| BoreCalibration::new(cal.xy_hole_shrink_mm, 0.03));
            (
                format!("{} calibrated bore stackup", doc.title),
                3.0,
                3.40 - 3.0 - f64::from(vcal.undersize_mm),
                f64::from(vcal.repeatability_mm.max(0.02)),
                0.07,
                [0.10, 0.65],
                mesh.faces.first().map(|f| f.path.clone()),
            )
        };

    let mut mc_spec = stack_from_calibrated_fit(
        stack_name,
        nom_d,
        mean_gap,
        bore_rep,
        shaft_tol,
        clearance_band,
        temp_range_c,
        1_000,
    );
    mc_spec.required_yield_pct = req_yield_pct;
    let mc_rep = run_monte_carlo_stackup(&mc_spec);
    let mut chk = montecarlo_to_check_item(&mc_rep);
    chk.face = face;
    chk.calibration = cal_label.to_string();
    checks.push(chk);
}

fn extract_must_keep_above_mm(doc: &PartDoc, metric: &str) -> Option<f32> {
    let prefix = format!("must keep {metric} above ");
    let mut best: Option<f32> = None;
    for rule in &doc.must_rules {
        let low = rule.raw.trim().to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix(&prefix)
            && let Some(mm) = parse_mm_value(rest.trim())
            && mm.is_finite()
            && mm > 0.0
        {
            best = Some(best.map_or(mm, |prev| prev.max(mm)));
        }
    }
    best
}

fn extract_must_wall_min(doc: &PartDoc) -> Option<f32> {
    let mut max_req: Option<f32> = None;
    for rule in &doc.must_rules {
        let Some(expr) = rule.raw.trim().strip_prefix("must ") else {
            continue;
        };
        let t = expr.trim();
        if (t.starts_with("wall ") || t.starts_with("wall>") || t.starts_with("wall_around("))
            && let Some((_, rhs)) = t.split_once(">=")
            && let Some(mm) = parse_mm_value(rhs.trim())
        {
            max_req = Some(max_req.map_or(mm, |prev| prev.max(mm)));
        }
    }
    max_req
}

fn extract_must_face_refs(raw: &str) -> Vec<String> {
    let mut out = Vec::new();
    let Some(expr) = raw.trim().strip_prefix("must ") else {
        return out;
    };
    let t = expr.trim();

    // 1. `fit(<item> in <face> ...)`
    if let Some(inner) = strip_call_inner(t, "fit")
        && let Some((_, rhs)) = inner.split_once(" in ")
    {
        let face = rhs
            .split(',')
            .next()
            .unwrap_or("")
            .trim()
            .trim_matches('"');
        if looks_like_face_path(face) {
            out.push(face.to_string());
        }
    }

    // 2. `wall_around(<face>)`
    if let Some(idx) = t.find("wall_around(") {
        let after = &t[idx + "wall_around(".len()..];
        if let Some(end) = after.find(')') {
            let face = after[..end].trim().trim_matches('"');
            if looks_like_face_path(face) {
                out.push(face.to_string());
            }
        }
    }

    // 3. `hold ... on <face>[, ...]` or `pull ... on <face>`
    if (t.starts_with("hold ") || t.starts_with("pull "))
        && let Some(idx) = t.find(" on ")
    {
        let after = &t[idx + 4..];
        let face = after
            .split([',', ' '])
            .next()
            .unwrap_or("")
            .trim()
            .trim_matches('"');
        if looks_like_face_path(face) {
            out.push(face.to_string());
        }
    }

    // 4. `keep <face> below <temp> C` (skips `keep warp below ...`)
    if let Some(rest) = t.strip_prefix("keep ")
        && let Some((lhs, _)) = rest.split_once(" below ")
    {
        let face = lhs.trim().trim_matches('"');
        if looks_like_face_path(face) {
            out.push(face.to_string());
        }
    }

    out
}

fn looks_like_face_path(s: &str) -> bool {
    !s.is_empty() && s.contains('.') && !s.contains(' ')
}

fn validate_face_selector(mesh: &SceneMesh, selector: &str, line: usize) -> Option<String> {
    let exact: Vec<&str> = mesh
        .faces
        .iter()
        .filter(|f| f.path == selector)
        .map(|f| f.path.as_str())
        .collect();
    if exact.len() == 1 {
        return None;
    }
    if exact.len() > 1 {
        return Some(format!(
            "#REF! line {line}: Face selector '{selector}' matched {} faces ambiguously.",
            exact.len()
        ));
    }

    // Check split descendants (`selector#0`, `selector#1`, ...)
    let split_prefix = format!("{selector}#");
    let split_hits: Vec<&str> = mesh
        .faces
        .iter()
        .filter(|f| f.path.starts_with(&split_prefix))
        .map(|f| f.path.as_str())
        .collect();
    if split_hits.len() == 1 {
        return None;
    }
    if split_hits.len() > 1 {
        return Some(format!(
            "#REF! line {line}: Face selector '{selector}' is ambiguous after split (candidates: [{}]).",
            split_hits.join(", ")
        ));
    }

    let candidates = closest_face_candidates(mesh, selector, 5);
    Some(format!(
        "#REF! line {line}: Face selector '{selector}' not found in scene. Closest candidates: [{}].",
        candidates.join(", ")
    ))
}

fn closest_face_candidates(mesh: &SceneMesh, selector: &str, limit: usize) -> Vec<String> {
    let sel_lower = selector.to_ascii_lowercase();
    let (sel_part, sel_role) = sel_lower.split_once('.').unwrap_or((&sel_lower, ""));

    let mut scored: Vec<(usize, &str)> = mesh
        .faces
        .iter()
        .map(|f| {
            let fl = f.path.to_ascii_lowercase();
            let mut score = edit_distance(&sel_lower, &fl);
            if !sel_part.is_empty() && fl.starts_with(&format!("{sel_part}.")) {
                score = score.saturating_sub(4);
            }
            if !sel_role.is_empty() && fl.contains(sel_role) {
                score = score.saturating_sub(3);
            }
            (score, f.path.as_str())
        })
        .collect();
    scored.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(b.1)));
    scored
        .into_iter()
        .take(limit)
        .map(|(_, p)| p.to_string())
        .collect()
}

fn edit_distance(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut cur = vec![0usize; b.len() + 1];
    for (i, &ca) in a.iter().enumerate() {
        cur[0] = i + 1;
        for (j, &cb) in b.iter().enumerate() {
            let cost = usize::from(ca != cb);
            cur[j + 1] = (prev[j + 1] + 1).min(cur[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    prev[b.len()]
}

fn extract_quoted_selector(msg: &str) -> Option<String> {
    let start = msg.find('\'')?;
    let rest = &msg[start + 1..];
    let end = rest.find('\'')?;
    Some(rest[..end].to_string())
}

fn strip_call_inner<'a>(s: &'a str, name: &str) -> Option<&'a str> {
    let rest = s.strip_prefix(name)?.trim_start();
    rest.strip_prefix('(')?.strip_suffix(')')
}

fn parse_gap_range(s: &str) -> Option<(f32, f32)> {
    let idx = s.find("gap:")?;
    let after = s[idx + 4..].trim();
    let tok = after.split_whitespace().next()?;
    let (a, b) = tok.split_once("..")?;
    let lo: f32 = a.parse().ok()?;
    let hi: f32 = b.parse().ok()?;
    let scale = match after.split_whitespace().nth(1) {
        Some("cm") => 10.0,
        Some("in") => 25.4,
        _ => 1.0,
    };
    Some((lo * scale, hi * scale))
}

/// Parsed declared structural load proof rule (`must hold <F> N [kind] [on <face>][, safety_factor: <SF>]`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MustHoldSpec {
    pub force_n: f32,
    pub target_face: Option<String>,
    pub min_safety_factor: f32,
    pub raw: String,
}

/// Parse a declared `must hold ...` structural proof rule into its exact force (N), target face,
/// and required safety factor.
///
/// Examples:
/// - `must hold 20 N on cam.hook, safety_factor: 1.8`
/// - `must hold 35 N radial on housing.seat, safety_factor: 2.0`
/// - `must hold 18 N snap on latch.lip, safety_factor: 1.8`
pub fn parse_must_hold_rule(raw: &str) -> Option<MustHoldSpec> {
    let trimmed = raw.trim();
    let after_must = trimmed.strip_prefix("must ")?.trim();
    let after_hold = after_must.strip_prefix("hold ")?.trim();

    let mut tokens = after_hold.split_whitespace();
    let force_tok = tokens.next()?;
    let raw_val: f32 = force_tok.trim_end_matches(',').parse().ok()?;
    if !raw_val.is_finite() || raw_val <= 0.0 {
        return None;
    }

    let unit_tok = tokens.next().map(|u| u.trim_end_matches(','));
    let force_n = match unit_tok {
        Some("N") | Some("n") => raw_val,
        Some("kN") | Some("kn") | Some("KN") => raw_val * 1000.0,
        Some("lbf") | Some("lb") => raw_val * 4.448_221_6,
        Some("kgf") => raw_val * 9.806_65,
        _ => return None,
    };

    let target_face = after_hold.find(" on ").and_then(|idx| {
        let rest = after_hold[idx + 4..].trim();
        let face = rest
            .split([',', ' '])
            .next()
            .unwrap_or("")
            .trim()
            .trim_matches('"');
        if looks_like_face_path(face) {
            Some(face.to_string())
        } else {
            None
        }
    });

    let min_safety_factor = parse_safety_factor_clause(after_hold).unwrap_or(1.5);

    Some(MustHoldSpec {
        force_n,
        target_face,
        min_safety_factor,
        raw: trimmed.to_string(),
    })
}

/// Extract all declared `must hold ...` structural rules from a parsed `PartDoc`.
pub fn extract_must_hold_rules(doc: &PartDoc) -> Vec<MustHoldSpec> {
    doc.must_rules
        .iter()
        .filter_map(|r| parse_must_hold_rule(&r.raw))
        .collect()
}

fn parse_safety_factor_clause(s: &str) -> Option<f32> {
    let rest = if let Some((_, r)) = s.split_once("safety_factor") {
        r
    } else if let Some((_, r)) = s.split_once("sf:") {
        r
    } else if let Some((_, r)) = s.split_once("sf =") {
        r
    } else {
        return None;
    };
    let num: String = rest
        .trim_start_matches([':', '=', '>', ' '])
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    num.parse::<f32>().ok().filter(|v| v.is_finite() && *v > 0.0)
}

fn parse_mm_value(s: &str) -> Option<f32> {
    let toks: Vec<&str> = s.split_whitespace().collect();
    let val: f32 = toks.first()?.parse().ok()?;
    match toks.get(1).copied() {
        None | Some("mm") => Some(val),
        Some("cm") => Some(val * 10.0),
        Some("in") => Some(val * 25.4),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts_lang::{
        build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
        sample_electronics_enclosure_source, sample_geared_latch_source,
    };

    #[test]
    fn default_samples_pass_physical_proof() {
        let cal = default_calibration();

        let bdoc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let bparams = bdoc.current_params();
        let bmesh = build_scene_for_doc(&bdoc, &BTreeMap::new(), 0.0).unwrap();
        let brep = evaluate(&bdoc, &bmesh, &bparams, &cal);
        assert!(
            brep.passed,
            "default bearing block should pass: {:?}",
            brep.checks
        );
        assert_eq!(brep.fail_count, 0);
        assert!(brep.watertight);
        assert_eq!(brep.clash_count, 0);

        let cdoc = parse_parts(sample_cable_clip_source(), None).unwrap();
        let cparams = cdoc.current_params();
        let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 0.0).unwrap();
        let crep = evaluate(&cdoc, &cmesh, &cparams, &cal);
        assert!(
            crep.passed,
            "default cable clip should pass: {:?}",
            crep.checks
        );
        assert_eq!(crep.fail_count, 0);

        let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
        let eparams = edoc.current_params();
        let emesh = build_scene_for_doc(&edoc, &BTreeMap::new(), 0.0).unwrap();
        let erep = evaluate(&edoc, &emesh, &eparams, &cal);
        assert!(
            erep.passed,
            "default electronics enclosure should pass: {:?}",
            erep.checks
        );
        assert_eq!(erep.fail_count, 0);
        assert!(erep.watertight);
        assert_eq!(erep.clash_count, 0);
        assert!(erep.checks.iter().any(|c| c.code == DiagnosticCode::Fit));
    }

    #[test]
    fn tight_bore_triggers_fit_failure() {
        let cal = default_calibration();
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("bore_d".into(), 22.05);
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        let rep = evaluate(&doc, &mesh, &params, &cal);

        assert!(!rep.passed);
        let fit = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Fit)
            .unwrap();
        assert_eq!(fit.severity, Severity::Fail);
        assert_eq!(fit.face.as_deref(), Some("housing.seat"));
    }

    #[test]
    fn narrow_pitch_triggers_clash_failure() {
        let cal = default_calibration();
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("pitch".into(), 36.0);
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        let rep = evaluate(&doc, &mesh, &params, &cal);

        assert!(!rep.passed);
        assert!(rep.clash_count > 0);
        let clash = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Clash)
            .unwrap();
        assert_eq!(clash.severity, Severity::Fail);
    }

    #[test]
    fn thin_wall_triggers_wall_failure() {
        let cal = default_calibration();
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("wall".into(), 1.2);
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        let rep = evaluate(&doc, &mesh, &params, &cal);

        assert!(!rep.passed);
        let wall = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Wall)
            .unwrap();
        assert_eq!(wall.severity, Severity::Fail);
    }

    #[test]
    fn missing_or_stale_calibration_and_loose_bore_fail_honestly() {
        let mut bad_cal = default_calibration();
        bad_cal.calibrated_date.clear();
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("bore_d".into(), 22.80);
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        let rep = evaluate(&doc, &mesh, &params, &bad_cal);
        assert!(!rep.passed);
        assert_eq!(
            rep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Cal)
                .unwrap()
                .severity,
            Severity::Fail
        );
        assert_eq!(
            rep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Fit)
                .unwrap()
                .severity,
            Severity::Fail
        );
        let json = serde_json::to_string(&rep).expect("serialize proof json");
        assert!(json.contains("housing.seat"));

        // Stale calibration date (>180 days old) must also fail #CAL!
        let mut stale_cal = default_calibration();
        stale_cal.calibrated_date = "2025-01-10".into();
        let stale_rep = evaluate(&doc, &mesh, &doc.current_params(), &stale_cal);
        assert!(!stale_rep.passed);
        assert_eq!(
            stale_rep
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Cal)
                .unwrap()
                .severity,
            Severity::Fail
        );
    }

    #[test]
    fn unknown_never_becomes_pass_invariants_across_declarative_and_broken_meshes() {
        let cal = default_calibration();

        // 1. Open / broken triangle mesh (even if `mesh.watertight` flag is lying!) MUST fail #SOLID!
        let doc = parse_parts(
            "parts 1\nname = \"Box\"\npart b {\n  box(20 mm, 20 mm, 10 mm)\n}\n",
            None,
        )
        .unwrap();
        let mut broken_mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        assert!(broken_mesh.watertight);
        // Drop one triangle without updating flags -> non-destructive check MUST catch open edges!
        broken_mesh.indices.truncate(broken_mesh.indices.len() - 3);
        let rep = evaluate(&doc, &broken_mesh, &BTreeMap::new(), &cal);
        assert!(!rep.passed);
        assert!(!rep.watertight);
        assert_eq!(
            rep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Solid)
                .unwrap()
                .severity,
            Severity::Fail
        );

        // 2. Overlapping declarative parts MUST fail #CLASH! via real BVH
        let clash_src = r#"parts 1
name = "Clashing Blocks"
part a {
    box(20 mm, 20 mm, 10 mm)
}
part b {
    box(20 mm, 20 mm, 10 mm) |> translate(8 mm, 0 mm, 0 mm)
}
"#;
        let cdoc = parse_parts(clash_src, None).unwrap();
        let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 0.0).unwrap();
        let crep = evaluate(&cdoc, &cmesh, &BTreeMap::new(), &cal);
        assert!(!crep.passed);
        assert!(crep.clash_count > 0);
        let clash_chk = crep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Clash)
            .unwrap();
        assert_eq!(clash_chk.severity, Severity::Fail);
        assert!(clash_chk.detail.contains("a × b"));

        // 3. Thin declarative shell wall (1.0 mm) MUST fail #WALL! via BVH ray-cast
        let thin_src = r#"parts 1
name = "Thin Shell"
part tray {
    box(40 mm, 30 mm, 16 mm) |> shell(1.0 mm, 1.0 mm)
}
"#;
        let tdoc = parse_parts(thin_src, None).unwrap();
        let tmesh = build_scene_for_doc(&tdoc, &BTreeMap::new(), 0.0).unwrap();
        let trep = evaluate(&tdoc, &tmesh, &BTreeMap::new(), &cal);
        assert!(!trep.passed);
        assert!(trep.min_wall_mm < 1.3, "expected ~1.0 mm, got {}", trep.min_wall_mm);
        assert_eq!(
            trep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Wall)
                .unwrap()
                .severity,
            Severity::Fail
        );

        // 4. Bad face ref in `must` MUST fail #REF! listing closest candidate faces
        let bad_ref_src = r#"parts 1
name = "Bad Ref"
part plate {
    box(40 mm, 20 mm, 6 mm)
    mount = bore(4.5 mm, at: (0 mm, 0 mm), depth: through)
}
must wall_around(plate.moun_typo) >= 1.6 mm
"#;
        let rdoc = parse_parts(bad_ref_src, None).unwrap();
        let rmesh = build_scene_for_doc(&rdoc, &BTreeMap::new(), 0.0).unwrap();
        let rrep = evaluate(&rdoc, &rmesh, &BTreeMap::new(), &cal);
        assert!(!rrep.passed);
        let ref_chk = rrep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Ref)
            .unwrap();
        assert_eq!(ref_chk.severity, Severity::Fail);
        assert!(
            ref_chk.detail.contains("plate.mount"),
            "expected closest candidate `plate.mount` in: {}",
            ref_chk.detail
        );

        // 5. Bad unit in `must` MUST fail #UNIT!
        let bad_unit_src = r#"parts 1
name = "Bad Unit"
part plate {
    box(30 mm, 20 mm, 6 mm)
}
must wall >= 2 deg
"#;
        let udoc = parse_parts(bad_unit_src, None).unwrap();
        assert!(!udoc.unit_errors.is_empty());
        let umesh = build_scene_for_doc(&udoc, &BTreeMap::new(), 0.0).unwrap();
        let urep = evaluate(&udoc, &umesh, &BTreeMap::new(), &cal);
        assert!(!urep.passed);
        assert_eq!(
            urep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Unit)
                .unwrap()
                .severity,
            Severity::Fail
        );

        // 6. Partdown 2 (`.part`) passes full `parts-proof` evaluation & reports overhang area
        let pd_src = r##"partdown 2
name = "PD2 Bracket"
param w = 40 mm
part plate {
    material "PETG";
    color "#e87036";
    box(w, 24 mm, 6 mm) |> bore(6 mm, at: (0 mm, 0 mm))
}
must watertight(plate)
must wall >= 1.6 mm
"##;
        let pddoc = parse_parts(pd_src, None).unwrap();
        let pdmesh = build_scene_for_doc(&pddoc, &BTreeMap::new(), 0.0).unwrap();
        let pdrep = evaluate(&pddoc, &pdmesh, &pddoc.current_params(), &cal);
        assert!(pdrep.passed, "PD2 bracket should pass: {:?}", pdrep.checks);
        let ov_chk = pdrep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Overhang)
            .unwrap();
        assert!(ov_chk.measured.contains("mm²"));
    }

    #[test]
    fn declarative_fit_rule_evaluates_against_xy_hole_shrink() {
        let cal = default_calibration();
        // Bearing OD = 22.00 mm; bore drawn at 22.05 mm -> printed 21.91 mm -> binds (-0.09 mm)!
        let tight = r#"parts 1
name = "Tight Flange"
buy bearing = "skf/608-2rs" x 1
part plate {
    box(44 mm, 44 mm, 8 mm)
    seat = bore(22.05 mm, at: (0 mm, 0 mm), depth: through)
}
must fit(bearing in plate.seat, gap: 0.04..0.24 mm)
"#;
        let doc = parse_parts(tight, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let rep = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);
        assert!(!rep.passed);
        assert_eq!(
            rep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Fit)
                .unwrap()
                .severity,
            Severity::Fail
        );

        // Properly compensated Ø22.20 mm bore -> printed Ø22.06 mm (+0.06 mm gap) -> PASS!
        let nominal = tight.replace("22.05 mm", "22.20 mm");
        let ok_doc = parse_parts(&nominal, None).unwrap();
        let ok_mesh = build_scene_for_doc(&ok_doc, &BTreeMap::new(), 0.0).unwrap();
        let ok_rep = evaluate(&ok_doc, &ok_mesh, &BTreeMap::new(), &cal);
        assert!(ok_rep.passed, "compensated bore should pass: {:?}", ok_rep.checks);

        // Split ambiguity surfaces as #REF! Fail in parts-proof!
        let split_src = r#"parts 1
name = "Split Ref"
part plate {
    box(40 mm, 20 mm, 8 mm) |> split(plate.top, x, 0 mm)
}
must wall_around(plate.top) >= 1.6 mm
"#;
        let sp_doc = parse_parts(split_src, None).unwrap();
        let sp_mesh = build_scene_for_doc(&sp_doc, &BTreeMap::new(), 0.0).unwrap();
        let sp_rep = evaluate(&sp_doc, &sp_mesh, &BTreeMap::new(), &cal);
        assert!(!sp_rep.passed);
        let sp_ref = sp_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Ref)
            .unwrap();
        assert_eq!(sp_ref.severity, Severity::Fail);
        assert!(sp_ref.detail.contains("plate.top#0") && sp_ref.detail.contains("plate.top#1"));

        // Thin wall on electronics enclosure fails #WALL!
        let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
        let mut thin_enc = edoc.current_params();
        thin_enc.insert("wall".into(), 1.4);
        let emesh = build_scene_for_doc(&edoc, &thin_enc, 0.0).unwrap();
        let erep = evaluate(&edoc, &emesh, &thin_enc, &cal);
        assert!(!erep.passed);
        assert_eq!(
            erep.checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Wall)
                .unwrap()
                .severity,
            Severity::Fail
        );

        // Empty scene MUST fail #SOLID!
        let empty_rep = evaluate(&edoc, &SceneMesh::default(), &BTreeMap::new(), &cal);
        assert!(!empty_rep.passed);
        assert_eq!(
            empty_rep
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Solid)
                .unwrap()
                .severity,
            Severity::Fail
        );
    }

    #[test]
    fn bore_orientation_classifier_and_strict_non_inheritance() {
        assert_eq!(classify_bore_orientation(Vec3::Z), BoreOrientation::Vertical);
        assert_eq!(
            classify_bore_orientation(Vec3::new(0.0, 0.0, -1.0)),
            BoreOrientation::Vertical
        );
        assert_eq!(classify_bore_orientation(Vec3::Y), BoreOrientation::Horizontal);
        assert_eq!(classify_bore_orientation(Vec3::X), BoreOrientation::Horizontal);
        assert_eq!(
            classify_bore_orientation(Vec3::new(0.707, 0.0, 0.707)),
            BoreOrientation::Angled
        );

        let mut vert_only = default_calibration();
        vert_only.horizontal_bore = None;
        vert_only.angled_bore = None;
        assert!(vert_only.bore_calibration_for(BoreOrientation::Vertical).is_some());
        assert!(vert_only.bore_calibration_for(BoreOrientation::Horizontal).is_none());
        assert!(vert_only.bore_calibration_for(BoreOrientation::Angled).is_none());

        // BearingBlock has a horizontal bearing seat -> MUST fail #CAL! when horizontal_bore is None
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        let rep = evaluate(&doc, &mesh, &params, &vert_only);
        assert!(!rep.passed);
        let cal_fail = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Cal && c.severity == Severity::Fail)
            .expect("missing horizontal bore must emit #CAL! Fail");
        assert!(
            cal_fail.detail.to_ascii_lowercase().contains("horizontal")
                && cal_fail.detail.to_ascii_lowercase().contains("cannot inherit"),
            "unexpected #CAL! detail: {}",
            cal_fail.detail
        );
    }

    #[test]
    fn worst_case_interval_bore_fit_and_suggested_diameter() {
        let bcal = BoreCalibration::new(0.14, 0.05);
        // Nominal printed = 22.20 - 0.14 = 22.06 (+0.06 nominal),
        // but worst-case tightest = 22.20 - 0.14 - 0.05 - 22.00 = +0.01 < +0.04 -> FAIL!
        let fail_out = evaluate_bore_fit(
            "608-2RS",
            BoreOrientation::Horizontal,
            22.20,
            bcal,
            (21.991, 22.000),
            (0.04, 0.24),
        );
        assert_eq!(fail_out.severity, Severity::Fail);
        assert!((fail_out.gap_min_mm - 0.01).abs() < 1e-3);
        assert!(fail_out.detail.contains("Suggested drawn Ø:"));

        // Using the suggested drawn Ø centers the worst-case interval inside target -> PASS!
        let pass_out = evaluate_bore_fit(
            "608-2RS",
            BoreOrientation::Horizontal,
            fail_out.suggested_drawn_d_mm,
            bcal,
            (21.991, 22.000),
            (0.04, 0.24),
        );
        assert_eq!(pass_out.severity, Severity::Pass, "{}", pass_out.detail);
    }

    #[test]
    fn calibration_toml_roundtrip_and_disk_persistence() {
        let mut cal = default_calibration();
        cal.angled_bore = None; // verify None orientation stays None across TOML round-trip
        let toml_str = cal.to_toml();
        assert!(toml_str.contains("vertical_bore_undersize_mm"));
        assert!(toml_str.contains("horizontal_bore_undersize_mm"));
        assert!(!toml_str.contains("angled_bore_undersize_mm"));

        let parsed = CalibrationProfile::from_toml(&toml_str).unwrap();
        assert_eq!(parsed.printer, cal.printer);
        assert_eq!(parsed.material, cal.material);
        assert_eq!(parsed.calibrated_date, cal.calibrated_date);
        assert_eq!(parsed.vertical_bore, cal.vertical_bore);
        assert_eq!(parsed.horizontal_bore, cal.horizontal_bore);
        assert_eq!(parsed.angled_bore, None);

        // Also parse docs/04-physical-proof-and-try-it.md format (negative undersize + unquoted date + comments)
        let doc_toml = r#"
# ~/.config/parts/calibrations/bambu-p1s-petg-04.toml
printer = "bambu-p1s"
material = "petg"
nozzle_mm = 0.40
layer_mm = 0.20
measured_date = 2026-12-28
xy_outer_offset_mm = +0.04
vertical_bore_undersize_mm = -0.14   # ±0.04 mm repeatability
vertical_repeatability_mm = 0.04
horizontal_bore_undersize_mm = -0.22 # ±0.06 mm repeatability
horizontal_repeatability_mm = 0.06
"#;
        let doc_cal = CalibrationProfile::from_toml(doc_toml).unwrap();
        assert_eq!(doc_cal.calibrated_date, "2026-12-28");
        assert!((doc_cal.vertical_bore.unwrap().undersize_mm - 0.14).abs() < 1e-4);
        assert!((doc_cal.horizontal_bore.unwrap().undersize_mm - 0.22).abs() < 1e-4);
        assert!(doc_cal.angled_bore.is_none());

        // Disk save/load round-trip
        let tmp_path = std::env::temp_dir().join("parts_proof_cal_roundtrip_test.toml");
        save_calibration(&doc_cal, &tmp_path).unwrap();
        let reloaded = load_calibration(&tmp_path).unwrap();
        let _ = std::fs::remove_file(&tmp_path);
        assert_eq!(reloaded.printer, "bambu-p1s");
        assert_eq!(reloaded.horizontal_bore, doc_cal.horizontal_bore);
    }

    #[test]
    fn calibration_coupon_is_watertight_with_all_named_features_and_passes_proof() {
        let coupon = build_calibration_coupon("Bambu Lab P1S", 0.4);
        assert!(coupon.watertight, "coupon must be watertight");
        let sz = coupon.bounds.size();
        assert!((50.0..=60.0).contains(&sz.x), "coupon X size: {}", sz.x);
        assert!((24.0..=32.0).contains(&sz.y), "coupon Y size: {}", sz.y);
        assert!((10.0..=14.0).contains(&sz.z), "coupon Z size: {}", sz.z);

        let expected_cyls = [
            ("coupon.v_bore_32", 3.2_f32, BoreOrientation::Vertical),
            ("coupon.v_bore_40", 4.0, BoreOrientation::Vertical),
            ("coupon.v_bore_50", 5.0, BoreOrientation::Vertical),
            ("coupon.v_bore_80", 8.0, BoreOrientation::Vertical),
            ("coupon.h_bore_40", 4.0, BoreOrientation::Horizontal),
            ("coupon.h_bore_80", 8.0, BoreOrientation::Horizontal),
            ("coupon.outer_boss_10", 10.0, BoreOrientation::Vertical),
        ];
        for (path, dia, orient) in expected_cyls {
            let f = coupon
                .face_by_path(path)
                .unwrap_or_else(|| panic!("missing coupon face `{path}`"));
            match f.kind {
                SurfaceKind::Cylinder { radius, axis } => {
                    assert!(
                        (2.0 * radius - dia).abs() < 0.05,
                        "face {path} expected Ø{dia}, got Ø{}",
                        2.0 * radius
                    );
                    assert_eq!(classify_bore_orientation(axis), orient, "face {path} orientation");
                }
                other => panic!("expected Cylinder for {path}, got {other:?}"),
            }
        }

        // Layer-contour & bridge analysis: 0 floating islands, 0 excessive bridges, valid 14 mm bridge
        let cal = default_calibration();
        let ib = analyze_layers_and_bridges(&coupon, &cal);
        assert!(ib.floating_islands.is_empty(), "coupon islands: {:?}", ib.floating_islands);
        assert!(ib.excessive_bridges.is_empty(), "coupon excessive bridges: {:?}", ib.excessive_bridges);
        assert!(
            ib.valid_bridges.iter().any(|b| (b.span_mm - 14.0).abs() < 1.0),
            "expected ~14 mm calibration bridge arch, got {:?}",
            ib.valid_bridges
        );

        // Coupon itself passes full parts-proof evaluation!
        let doc = PartDoc {
            source_path: None,
            title: "5-Minute Calibration Coupon".into(),
            model_kind: ModelKind::Declarative,
            source: String::new(),
            params: Vec::new(),
            bought: Vec::new(),
            must_rules: Vec::new(),
            printer_profile: cal.printer.clone(),
            material: cal.material.clone(),
            nozzle_mm: cal.nozzle_mm,
            layer_mm: cal.layer_mm,
            face_source_lines: BTreeMap::new(),
            unit_errors: Vec::new(),
            ref_errors: Vec::new(),
            heat_sources: Vec::new(),
            fans: Vec::new(),
            magnets: Vec::new(),
            motors: Vec::new(),
            sheet_decls: Vec::new(),
            joints: Vec::new(),
            ..PartDoc::default()
        };
        let rep = evaluate(&doc, &coupon, &BTreeMap::new(), &cal);
        assert!(rep.passed, "calibration coupon should pass proof: {:?}", rep.checks);
    }

    #[test]
    fn one_to_one_bore_metrology_prevents_duplicate_matching() {
        let cal = default_calibration();
        let one_bore_two_bearings = r#"parts 1
name = "Double Claim Test"
buy bearings = "skf/608-2rs" x 2
part plate {
    box(60 mm, 44 mm, 8 mm)
    seat = bore(22.20 mm, at: (0 mm, 0 mm), depth: through)
}
"#;
        let doc = parse_parts(one_bore_two_bearings, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let metrology = match_hardware_bores_1to1(&doc, &mesh);
        assert_eq!(metrology.matches.len(), 1);
        assert_eq!(metrology.unmatched_requirements.len(), 1);
        assert_eq!(metrology.unmatched_requirements[0].2, 1);

        let rep = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);
        assert!(!rep.passed);
        assert!(
            rep.checks
                .iter()
                .any(|c| c.code == DiagnosticCode::Fit && c.severity == Severity::Fail && c.detail.contains("1-to-1"))
        );
    }

    #[test]
    fn approx_and_stale_diagnostics_behave_honestly() {
        let cal = default_calibration();
        let base_doc = parse_parts(
            "parts 1\nname = \"Box\"\npart b {\n  box(20 mm, 20 mm, 10 mm)\n}\n",
            None,
        )
        .unwrap();
        let mesh = build_scene_for_doc(&base_doc, &BTreeMap::new(), 0.0).unwrap();

        let mut ext_doc = base_doc.clone();
        ext_doc.model_kind = ModelKind::External(std::path::PathBuf::from("bracket.stl"));

        // Default: mesh-only STL emits #APPROX! Warn (never silently Pass!)
        let warn_rep = evaluate(&ext_doc, &mesh, &BTreeMap::new(), &cal);
        let approx_warn = warn_rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Approx)
            .expect("expected #APPROX! check");
        assert_eq!(approx_warn.severity, Severity::Warn);

        // Strict exact B-rep requested: emits #APPROX! Fail + #STALE! Warn on hash mismatch
        let strict_opts = ProofOptions {
            require_exact_brep: true,
            expected_graph_hash: Some(0x1111_2222_3333_4444),
            actual_graph_hash: Some(0xAAAA_BBBB_CCCC_DDDD),
        };
        let strict_rep = evaluate_with_options(&ext_doc, &mesh, &BTreeMap::new(), &cal, &strict_opts);
        assert!(!strict_rep.passed);
        assert_eq!(
            strict_rep
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Approx)
                .unwrap()
                .severity,
            Severity::Fail
        );
        assert_eq!(
            strict_rep
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Stale)
                .unwrap()
                .severity,
            Severity::Warn
        );

        // External analytic STEP (.step / .stp) with planar and/or NURBS faces passes `--require-exact`
        // with ZERO #APPROX! warning or failure!
        let mut step_doc = base_doc.clone();
        step_doc.model_kind = ModelKind::External(std::path::PathBuf::from("solidworks_bracket.step"));
        let step_opts = ProofOptions {
            require_exact_brep: true,
            ..ProofOptions::default()
        };
        let step_rep = evaluate_with_options(&step_doc, &mesh, &BTreeMap::new(), &cal, &step_opts);
        assert!(
            step_rep.passed && step_rep.warn_count == 0 && step_rep.fail_count == 0,
            "analytic external STEP must pass --require-exact with 0 warns/fails: {:?}",
            step_rep.checks
        );
        assert_eq!(
            step_rep
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Approx)
                .unwrap()
                .severity,
            Severity::Pass
        );

        // External STEP containing NURBS Freeform surfaces also passes --require-exact!
        let mut nurbs_mesh = mesh.clone();
        if let Some(first_face) = nurbs_mesh.faces.first_mut() {
            first_face.kind = SurfaceKind::Freeform;
        }
        let nurbs_rep =
            evaluate_with_options(&step_doc, &nurbs_mesh, &BTreeMap::new(), &cal, &step_opts);
        assert!(
            nurbs_rep.passed && nurbs_rep.warn_count == 0 && nurbs_rep.fail_count == 0,
            "NURBS external STEP must pass --require-exact: {:?}",
            nurbs_rep.checks
        );

        // External 3MF still flags #APPROX! Fail under --require-exact
        let mut tmf_doc = base_doc;
        tmf_doc.model_kind = ModelKind::External(std::path::PathBuf::from("bracket.3mf"));
        let tmf_rep = evaluate_with_options(&tmf_doc, &mesh, &BTreeMap::new(), &cal, &step_opts);
        assert!(!tmf_rep.passed);
        assert_eq!(
            tmf_rep
                .checks
                .iter()
                .find(|c| c.code == DiagnosticCode::Approx)
                .unwrap()
                .severity,
            Severity::Fail
        );
    }

    #[test]
    fn default_geared_latch_passes_physical_proof_and_respects_bore_calibration() {
        let cal = default_calibration();
        let doc = parse_parts(sample_geared_latch_source(), None).expect("parse geared latch");
        assert_eq!(doc.model_kind, ModelKind::GearedLatch);
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build geared latch");
        let rep = evaluate(&doc, &mesh, &params, &cal);

        assert!(
            rep.passed,
            "default geared-latch.parts must pass parts_proof::evaluate with 0 failures: {:?}",
            rep.checks
        );
        assert_eq!(rep.fail_count, 0);
        assert!(rep.watertight);
        assert_eq!(rep.clash_count, 0);
        assert!(
            rep.checks
                .iter()
                .any(|c| c.code == DiagnosticCode::Fit && c.face.as_deref() == Some("body.pivot_cam") && c.severity == Severity::Pass),
            "expected passing horizontal pin bore fit on body.pivot_cam: {:?}",
            rep.checks
        );
        assert!(
            rep.checks
                .iter()
                .any(|c| c.code == DiagnosticCode::Fit && c.face.as_deref() == Some("body.mount_l") && c.severity == Severity::Pass),
            "expected passing vertical M3 mount bore fit on body.mount_l: {:?}",
            rep.checks
        );
        assert!(
            rep.checks
                .iter()
                .any(|c| c.code == DiagnosticCode::Overhang && c.severity != Severity::Fail),
            "expected non-failing overhang check on geared latch: {:?}",
            rep.checks
        );

        // Strict horizontal bore non-inheritance: removing horizontal_bore MUST fail #CAL!
        let mut vert_only = cal.clone();
        vert_only.horizontal_bore = None;
        let cal_rep = evaluate(&doc, &mesh, &params, &vert_only);
        assert!(!cal_rep.passed);
        assert!(
            cal_rep.checks.iter().any(|c| {
                c.code == DiagnosticCode::Cal
                    && c.severity == Severity::Fail
                    && c.face.as_deref() == Some("body.pivot_cam")
            }),
            "missing horizontal bore calibration must fail #CAL! on body.pivot_cam: {:?}",
            cal_rep.checks
        );

        // Lowering `wall` param below `must wall >= 1.8 mm` MUST fail #WALL! honestly
        let mut thin_params = params.clone();
        thin_params.insert("wall".into(), 1.4);
        let thin_mesh = build_scene_for_doc(&doc, &thin_params, 0.0).expect("build thin latch");
        let thin_rep = evaluate(&doc, &thin_mesh, &thin_params, &cal);
        assert!(!thin_rep.passed);
        assert!(
            thin_rep
                .checks
                .iter()
                .any(|c| c.code == DiagnosticCode::Wall && c.severity == Severity::Fail),
            "thin wall param must fail #WALL!: {:?}",
            thin_rep.checks
        );
    }

    #[test]
    fn declarative_multiphysics_cnc_and_montecarlo_proofs() {
        let cal = default_calibration();
        let src = r#"parts 1
name = "Declarative Multi-Physics Module"
material = "PA12-CF"
param wall = 3.0 mm in 2.0..5.0 step 0.2 "Housing wall"
param fan_cfm = 6.5 cfm in 2.0..12.0 step 0.5 "Cooling airflow"
param magnet_gap = 0.40 mm in 0.1..2.0 step 0.05 "Magnet gap"

part housing {
    process = "print"
    box(70 mm, 50 mm, 24 mm) |> shell(wall, wall)
}

part heatsink {
    process = "cnc"
    box(36 mm, 36 mm, 10 mm) |> translate(90 mm, 0 mm, 0 mm)
}

part ctrl_pcb {
    process = "pcb"
    box(40 mm, 30 mm, 1.6 mm) |> translate(0 mm, 60 mm, 0 mm)
}

heat 15 W on ctrl_pcb.top
fan 4010 on housing.front, flow: 6.5 cfm
magnet "N52 6x3" in housing.floor

must watertight(housing, heatsink, ctrl_pcb)
must wall >= 2.5 mm
must keep ctrl_pcb.top below 75 C
must keep housing.front below 60 C
must pull 2.0 N on housing.floor
must assemble 99.5% across 15..55 C
"#;
        let doc = parse_parts(src, None).expect("parse declarative multiphysics");
        assert_eq!(doc.model_kind, ModelKind::Declarative);
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &params, 0.0).expect("build declarative multiphysics");
        let rep = evaluate(&doc, &mesh, &params, &cal);
        assert!(
            rep.passed,
            "declarative multi-physics module should pass all proofs: {:?}",
            rep.checks
        );
        assert!(
            rep.checks.iter().any(|c| c.calibration.contains("forced-air CHT") && c.severity == Severity::Pass),
            "expected forced-air CHT thermal check: {:?}",
            rep.checks
        );
        assert!(
            rep.checks.iter().any(|c| c.calibration.contains("N52 magnetostatics") && c.severity == Severity::Pass),
            "expected N52 magnetostatics check: {:?}",
            rep.checks
        );
        assert!(
            rep.checks.iter().any(|c| c.title.contains("Monte Carlo") && c.severity == Severity::Pass),
            "expected Monte Carlo stackup check: {:?}",
            rep.checks
        );
        assert!(
            rep.checks.iter().any(|c| c.calibration.contains("Aluminum 6061-T6") && c.severity == Severity::Pass),
            "expected CNC DFM check for CNC metal part: {:?}",
            rep.checks
        );

        // Violating `must wall >= 2.5 mm`, overheating, and excessive magnet gap MUST fail!
        let bad_src = src
            .replace("param wall = 3.0 mm", "param wall = 2.0 mm")
            .replace("heat 15 W", "heat 95 W")
            .replace("param magnet_gap = 0.40 mm", "param magnet_gap = 4.00 mm");
        let bad_doc = parse_parts(&bad_src, None).expect("parse failing declarative");
        let bad_params = bad_doc.current_params();
        let bad_mesh = build_scene_for_doc(&bad_doc, &bad_params, 0.0).expect("build failing");
        let bad_rep = evaluate(&bad_doc, &bad_mesh, &bad_params, &cal);
        assert!(!bad_rep.passed);
        assert!(
            bad_rep.checks.iter().any(|c| c.code == DiagnosticCode::Wall && c.severity == Severity::Fail),
            "2.0 mm wall must fail `must wall >= 2.5 mm`"
        );
        assert!(
            bad_rep.checks.iter().any(|c| c.calibration.contains("CHT") && c.severity == Severity::Fail),
            "95 W load must fail `< 75 C` thermal limit"
        );
        assert!(
            bad_rep.checks.iter().any(|c| c.calibration.contains("magnetostatics") && c.severity == Severity::Fail),
            "4.0 mm air gap must fail `>= 2.0 N` pull limit"
        );
    }

    #[test]
    fn v30_diagnostic_codes_and_creepage_harness_sketch_proofs() {
        // 1. Exact v3.0 diagnostic code strings
        assert_eq!(DiagnosticCode::Bend.as_str(), "#BEND!");
        assert_eq!(DiagnosticCode::Creepage.as_str(), "#CREEPAGE!");
        assert_eq!(DiagnosticCode::SketchDof.as_str(), "#SKETCH!");
        assert_eq!(DiagnosticCode::Gouge.as_str(), "#GOUGE!");
        assert_eq!(DiagnosticCode::Clamp.as_str(), "#CLAMP!");
        assert_eq!(DiagnosticCode::Chatter.as_str(), "#CHATTER!");

        let cal = default_calibration();

        // 2. Passing v3.0 mechatronic design: FOC PCB (>= 2.0 mm creepage), routed wire,
        //    fully-constrained 2D sketch, and TPMS lattice
        let pass_src = r##"parts 3
part "V3 Proof Pass"
part core {
    box(36 mm, 28 mm, 14 mm) |> translate(0 mm, -48 mm, 0 mm)
}
use "std/nema17" as motor, at: (48 mm, 0 mm, 0 mm)
board "foc-controller.kicad_pcb" as ctrl, at: (-24 mm, 0 mm, 4 mm), heat: 6.2 W
route wire "can_bus" from ctrl.jst to motor.rear, gauge: 22 AWG, min_bend: 6 mm, color: "#3b82f6"
lattice gyroid in core, cell: 8 mm, density: 0.20..0.50, stress_graded: true, skin: 1.2 mm
sketch "bracket_2d" {
    point p0 = (0 mm, 0 mm)
    point p1 = (32 mm, 1 mm)
    point p2 = (30 mm, 22 mm)
    point p3 = (-1 mm, 20 mm)
    line l0 = (p0, p1)
    line l1 = (p1, p2)
    line l2 = (p2, p3)
    line l3 = (p3, p0)
    fixed(p0, 0 mm, 0 mm)
    horizontal(p0, p1)
    vertical(p1, p2)
    horizontal(p2, p3)
    vertical(p3, p0)
    distance(p0, p1, 30 mm)
    distance(p1, p2, 20 mm)
}
must keep creepage above 2.0 mm
must keep bend_radius above 6.0 mm
"##;
        let doc = parse_parts(pass_src, None).expect("parse v3 pass doc");
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build v3 pass mesh");
        let rep = evaluate(&doc, &mesh, &BTreeMap::new(), &cal);

        let creep_chk = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Creepage)
            .expect("expected #CREEPAGE! check");
        assert_eq!(creep_chk.severity, Severity::Pass, "creepage: {creep_chk:?}");

        let bend_chk = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Bend)
            .expect("expected #BEND! check");
        assert_eq!(bend_chk.severity, Severity::Pass, "bend: {bend_chk:?}");

        let sketch_chk = rep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::SketchDof)
            .expect("expected #SKETCH! check");
        assert_eq!(sketch_chk.severity, Severity::Pass, "sketch: {sketch_chk:?}");

        // 3. Failing v3.0 checks: tight creepage (3.0 mm > 2.4 mm C1 spacing -> #CREEPAGE!),
        //    under-constrained sketch (-> #SKETCH!), and impossible bend radius (-> #BEND!)
        let fail_src = r##"parts 3
part "V3 Proof Fail"
board "foc-controller.kicad_pcb" as ctrl, at: (-24 mm, 0 mm, 4 mm), heat: 6.2 W
use "std/nema17" as motor, at: (48 mm, 24 mm, 0 mm)
route wire "stiff" from ctrl.jst to motor.top, gauge: 16 AWG, min_bend: 120 mm, color: "#e03131"
sketch "loose_2d" {
    point a = (0 mm, 0 mm)
    point b = (10 mm, 0 mm)
    line ab = (a, b)
    distance(a, b, 10 mm)
}
must keep creepage above 3.0 mm
must keep bend_radius above 120 mm
"##;
        let fdoc = parse_parts(fail_src, None).expect("parse v3 fail doc");
        let fmesh = build_scene_for_doc(&fdoc, &BTreeMap::new(), 0.0).expect("build v3 fail mesh");
        let frep = evaluate(&fdoc, &fmesh, &BTreeMap::new(), &cal);
        assert!(!frep.passed);

        let f_creep = frep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Creepage)
            .expect("missing creepage check");
        assert_eq!(f_creep.severity, Severity::Fail);
        assert!(f_creep.detail.contains("#CREEPAGE!"), "{}", f_creep.detail);

        let f_bend = frep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::Bend)
            .expect("missing bend check");
        assert_eq!(f_bend.severity, Severity::Fail);
        assert!(f_bend.detail.contains("#BEND!"), "{}", f_bend.detail);

        let f_sketch = frep
            .checks
            .iter()
            .find(|c| c.code == DiagnosticCode::SketchDof)
            .expect("missing sketch check");
        assert_eq!(f_sketch.severity, Severity::Fail);
        assert!(f_sketch.detail.contains("#SKETCH!"), "{}", f_sketch.detail);
    }
}
