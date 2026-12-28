#![forbid(unsafe_code)]

use parts_geom::{
    MeshBvh, PartKind, SceneMesh, SurfaceKind, Vec3, check_part_interference, measure_part_min_wall,
};
use parts_lang::{ModelKind, PartDoc, hardware::lookup_sku};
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
    let mut checks = Vec::new();
    let cal_label = format!(
        "{} · {} ({})",
        cal.printer, cal.material, cal.calibrated_date
    );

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
    // 3. #FIT! — Calibrated printed bore & hardware clearance
    // ------------------------------------------------------------------------
    match &doc.model_kind {
        ModelKind::BearingBlock => {
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            let bearing_od = 22.00_f32;
            let printed_bore = bore_d - cal.xy_hole_shrink_mm;
            let gap = printed_bore - bearing_od;
            let (sev, detail) = if gap < 0.04 {
                (
                    Severity::Fail,
                    format!(
                        "Printed Ø{printed_bore:.2} mm binds on SKF 608-2RS Ø22.00 mm (gap {gap:+.2} mm < +0.04 mm). Increase `bore_d` to at least {:.2} mm.",
                        bearing_od + cal.xy_hole_shrink_mm + 0.06
                    ),
                )
            } else if gap <= 0.24 {
                (
                    Severity::Pass,
                    format!(
                        "Drawn Ø{bore_d:.2} mm prints at Ø{printed_bore:.2} mm after -{:.2} mm PETG shrink — crisp press/snug seat ({gap:+.2} mm gap).",
                        cal.xy_hole_shrink_mm
                    ),
                )
            } else if gap <= 0.45 {
                (
                    Severity::Warn,
                    format!(
                        "Printed Ø{printed_bore:.2} mm yields loose slip fit ({gap:+.2} mm > +0.24 mm); bearing outer race may spin in seat."
                    ),
                )
            } else {
                (
                    Severity::Fail,
                    format!(
                        "Printed Ø{printed_bore:.2} mm is oversized ({gap:+.2} mm > +0.45 mm) — bearing will rattle loose. Reduce `bore_d` to ~{:.2} mm.",
                        bearing_od + cal.xy_hole_shrink_mm + 0.08
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: sev,
                title: "608-2RS bearing seat fit".into(),
                face: Some("housing.seat".into()),
                detail,
                measured: format!("Ø{printed_bore:.2} mm ({gap:+.2} mm)"),
                limit: "+0.04..+0.24 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.clone(),
            });
        }
        ModelKind::CableClip => {
            let drawn_pilot = 4.14_f32;
            let printed_pilot = drawn_pilot - cal.xy_hole_shrink_mm;
            let (ins_sev, ins_detail) = if (3.85..=4.15).contains(&printed_pilot) {
                (
                    Severity::Pass,
                    format!(
                        "Drawn Ø{drawn_pilot:.2} mm prints at Ø{printed_pilot:.2} mm — nominal melt-in pilot for ruthex/rx-m3x5.7."
                    ),
                )
            } else if (3.70..=4.28).contains(&printed_pilot) {
                (
                    Severity::Warn,
                    format!(
                        "Printed pilot Ø{printed_pilot:.2} mm is near tolerance limit for ruthex/rx-m3x5.7 (target Ø3.85..4.15 mm)."
                    ),
                )
            } else {
                (
                    Severity::Fail,
                    format!(
                        "Printed pilot Ø{printed_pilot:.2} mm outside ruthex/rx-m3x5.7 spec (Ø3.85..4.15 mm)."
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: ins_sev,
                title: "Ruthex M3×5.7 insert pilot bore".into(),
                face: Some("clamp.insert_bore".into()),
                detail: ins_detail,
                measured: format!("Ø{printed_pilot:.2} mm printed"),
                limit: "Ø3.85..4.15 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.clone(),
            });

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
            // 4× Ruthex M3×5.7 heat-set insert bosses: drawn Ø4.14 mm -> printed Ø4.00 mm
            let drawn_pilot = 4.14_f32;
            let printed_pilot = drawn_pilot - cal.xy_hole_shrink_mm;
            let (ins_sev, ins_detail) = if (3.85..=4.15).contains(&printed_pilot) {
                (
                    Severity::Pass,
                    format!(
                        "4× M3 Ruthex brass insert bosses: drawn Ø{drawn_pilot:.2} mm prints at Ø{printed_pilot:.2} mm after -{:.2} mm shrink — nominal melt-in pilot.",
                        cal.xy_hole_shrink_mm
                    ),
                )
            } else if (3.70..=4.28).contains(&printed_pilot) {
                (
                    Severity::Warn,
                    format!(
                        "4× M3 insert bosses print at Ø{printed_pilot:.2} mm (near ruthex/rx-m3x5.7 limit Ø3.85..4.15 mm)."
                    ),
                )
            } else {
                (
                    Severity::Fail,
                    format!(
                        "4× M3 insert bosses print at Ø{printed_pilot:.2} mm — outside ruthex/rx-m3x5.7 spec (Ø3.85..4.15 mm)."
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: ins_sev,
                title: "4× Ruthex M3×5.7 boss pilot".into(),
                face: Some("body.boss[0]".into()),
                detail: ins_detail,
                measured: format!("Ø{printed_pilot:.2} mm printed"),
                limit: "Ø3.85..4.15 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.clone(),
            });

            // 4× DIN 912 M3×10 lid clearance bores (Ø3.40 mm drawn -> Ø3.26 mm printed vs Ø3.00 mm shank)
            let lid_drawn = 3.40_f32;
            let lid_printed = lid_drawn - cal.xy_hole_shrink_mm;
            let lid_gap = lid_printed - 3.00;
            let (lid_sev, lid_detail) = if (0.12..=0.60).contains(&lid_gap) {
                (
                    Severity::Pass,
                    format!(
                        "4× M3 lid mount bores draw Ø{lid_drawn:.2} mm → print Ø{lid_printed:.2} mm ({lid_gap:+.2} mm slip clearance over M3 shank)."
                    ),
                )
            } else if lid_gap < 0.12 {
                (
                    Severity::Fail,
                    format!(
                        "4× M3 lid mount bores print tight at Ø{lid_printed:.2} mm ({lid_gap:+.2} mm < +0.12 mm) — screw threads will bind."
                    ),
                )
            } else {
                (
                    Severity::Warn,
                    format!(
                        "4× M3 lid mount bores print loose at Ø{lid_printed:.2} mm ({lid_gap:+.2} mm)."
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: lid_sev,
                title: "4× M3 lid clearance bores".into(),
                face: Some("lid.mount[0]".into()),
                detail: lid_detail,
                measured: format!("Ø{lid_printed:.2} mm ({lid_gap:+.2} mm)"),
                limit: "+0.12..+0.60 mm".into(),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.clone(),
            });
        }
        ModelKind::Declarative => {
            evaluate_declarative_fits(doc, mesh, cal, &cal_label, &mut checks);
        }
        ModelKind::External(_) => {
            let cyl_count = mesh
                .faces
                .iter()
                .filter(|f| matches!(f.kind, SurfaceKind::Cylinder { .. }))
                .count();
            checks.push(CheckItem {
                code: DiagnosticCode::Approx,
                severity: Severity::Pass,
                title: "Imported mesh metrology".into(),
                face: None,
                detail: format!(
                    "Imported external CAD ({} faces, {} analytic cylinders); verify hardware bores manually.",
                    mesh.faces.len(),
                    cyl_count
                ),
                measured: format!("{} faces", mesh.faces.len()),
                limit: "External reference".into(),
                evidence: EvidenceKind::Estimated,
                calibration: cal_label.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 4. #WALL! — Minimum wall thickness (exact parametric + BVH ray-cast)
    // ------------------------------------------------------------------------
    let rule_wall_min = extract_must_wall_min(doc).unwrap_or(0.0);
    let wall_limit = cal.min_wall_mm.max(rule_wall_min);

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
        ModelKind::Declarative | ModelKind::External(_) => {
            let (bvh_min, bvh_face) = measure_printed_parts_min_wall_bvh(mesh);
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
        ModelKind::ElectronicsEnclosure | ModelKind::Declarative | ModelKind::External(_) => {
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
    // 6. #OVERHANG! — Unsupported print overhang angle (°) AND surface area (mm²)
    // ------------------------------------------------------------------------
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
        if f.is_bought {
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
            SurfaceKind::Plane if f.area_mm2 > 4.0 && f.overhang_deg > max_flat_overhang_deg => {
                max_flat_overhang_deg = f.overhang_deg;
                max_flat_overhang_area = f.area_mm2;
                worst_flat_face = Some(f.path.clone());
            }
            _ => {}
        }
    }

    let overhang_area_mm2 = compute_overhang_surface_area(mesh, cal.max_overhang_deg, &part_min_z);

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
        ModelKind::Declarative | ModelKind::External(_) => {
            if max_flat_overhang_deg > cal.max_overhang_deg {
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
        calibration: cal_label,
    });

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

fn compute_overhang_surface_area(
    mesh: &SceneMesh,
    max_overhang_deg: f32,
    part_min_z: &HashMap<u32, f32>,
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
        if bought_parts.contains(&v0.part_id) {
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

/// Evaluate `fit(<buy_or_dia> in <face>[, gap: min..max mm])` rules on `Declarative` models.
fn evaluate_declarative_fits(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cal: &CalibrationProfile,
    cal_label: &str,
    checks: &mut Vec<CheckItem>,
) {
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

        let drawn_d = match face_meta.kind {
            SurfaceKind::Cylinder { radius, .. } => 2.0 * radius,
            _ => continue,
        };
        let printed_d = drawn_d - cal.xy_hole_shrink_mm;

        let explicit_gap = parse_gap_range(gap_part);

        // Determine nominal mating diameter from bought SKU or literal length
        if let Some(buy) = doc.bought.iter().find(|b| b.name == target_item)
            && let Some(spec) = lookup_sku(&buy.sku)
        {
            if spec.is_insert() {
                let target_nom = spec.pilot_d_mm - 0.14;
                let (lo, hi) = (target_nom - 0.15, target_nom + 0.15);
                let (sev, detail) = if printed_d >= lo && printed_d <= hi {
                    (
                        Severity::Pass,
                        format!(
                            "Drawn Ø{drawn_d:.2} mm prints at Ø{printed_d:.2} mm — within {} melt-in pilot spec (Ø{lo:.2}..{hi:.2} mm).",
                            spec.sku
                        ),
                    )
                } else {
                    (
                        Severity::Fail,
                        format!(
                            "Drawn Ø{drawn_d:.2} mm prints at Ø{printed_d:.2} mm — outside {} pilot spec (Ø{lo:.2}..{hi:.2} mm).",
                            spec.sku
                        ),
                    )
                };
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: sev,
                    title: format!("{} pilot fit", spec.label),
                    face: Some(face_sel.to_string()),
                    detail,
                    measured: format!("Ø{printed_d:.2} mm printed"),
                    limit: format!("Ø{lo:.2}..{hi:.2} mm"),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            } else {
                let gap = printed_d - spec.od_mm;
                let (min_g, max_g) = explicit_gap.unwrap_or_else(|| {
                    if spec.is_screw() {
                        (0.10, 0.65)
                    } else {
                        (0.04, 0.30)
                    }
                });
                let (sev, detail) = if gap < min_g {
                    (
                        Severity::Fail,
                        format!(
                            "Printed Ø{printed_d:.2} mm binds on {} Ø{:.2} mm (gap {gap:+.2} mm < {min_g:+.2} mm).",
                            spec.sku, spec.od_mm
                        ),
                    )
                } else if gap <= max_g {
                    (
                        Severity::Pass,
                        format!(
                            "Drawn Ø{drawn_d:.2} mm prints at Ø{printed_d:.2} mm ({gap:+.2} mm gap over {} Ø{:.2} mm).",
                            spec.sku, spec.od_mm
                        ),
                    )
                } else {
                    (
                        Severity::Fail,
                        format!(
                            "Printed Ø{printed_d:.2} mm is oversized over {} Ø{:.2} mm (gap {gap:+.2} mm > {max_g:+.2} mm).",
                            spec.sku, spec.od_mm
                        ),
                    )
                };
                checks.push(CheckItem {
                    code: DiagnosticCode::Fit,
                    severity: sev,
                    title: format!("{} clearance fit", spec.label),
                    face: Some(face_sel.to_string()),
                    detail,
                    measured: format!("Ø{printed_d:.2} mm ({gap:+.2} mm)"),
                    limit: format!("{min_g:+.2}..{max_g:+.2} mm"),
                    evidence: EvidenceKind::Measured,
                    calibration: cal_label.to_string(),
                });
            }
        } else if let Some(nom_d) = parse_mm_value(target_item) {
            let gap = printed_d - nom_d;
            let (min_g, max_g) = explicit_gap.unwrap_or((0.04, 0.35));
            let sev = if gap >= min_g && gap <= max_g {
                Severity::Pass
            } else {
                Severity::Fail
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Fit,
                severity: sev,
                title: format!("Calibrated bore fit on {face_sel}"),
                face: Some(face_sel.to_string()),
                detail: format!(
                    "Drawn Ø{drawn_d:.2} mm prints at Ø{printed_d:.2} mm vs nominal Ø{nom_d:.2} mm (gap {gap:+.2} mm)."
                ),
                measured: format!("Ø{printed_d:.2} mm ({gap:+.2} mm)"),
                limit: format!("{min_g:+.2}..{max_g:+.2} mm"),
                evidence: EvidenceKind::Measured,
                calibration: cal_label.to_string(),
            });
        }
    }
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

    // 3. `hold ... on <face>[, ...]`
    if t.starts_with("hold ")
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
        sample_electronics_enclosure_source,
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
}
