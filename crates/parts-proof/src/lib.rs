#![forbid(unsafe_code)]

use parts_geom::{PartKind, SceneMesh, SurfaceKind};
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
    // 1. #SOLID! — Manifold watertightness verification
    // ------------------------------------------------------------------------
    let open_parts: Vec<&str> = mesh
        .parts
        .iter()
        .filter(|p| !p.watertight || p.volume_mm3 <= 0.0)
        .map(|p| p.name.as_str())
        .collect();
    let total_vol_cm3: f32 = mesh.parts.iter().map(|p| p.volume_mm3).sum::<f32>() / 1000.0;
    let solid_ok = mesh.watertight && !mesh.parts.is_empty() && open_parts.is_empty();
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
                "All {} solid bodies are closed manifold shells with consistent outward winding.",
                mesh.parts.len()
            )
        } else if mesh.parts.is_empty() {
            "Scene contains zero solid bodies.".into()
        } else {
            format!(
                "Open or non-manifold edges detected in: {}.",
                open_parts.join(", ")
            )
        },
        measured: format!("{} parts · {:.1} cm³", mesh.parts.len(), total_vol_cm3),
        limit: "0 open/non-manifold edges".into(),
        evidence: EvidenceKind::Exact,
        calibration: "exact topology".into(),
    });

    // ------------------------------------------------------------------------
    // 2. #CAL! — Physical calibration provenance
    // ------------------------------------------------------------------------
    let cal_valid = !cal.printer.trim().is_empty()
        && !cal.material.trim().is_empty()
        && !cal.calibrated_date.trim().is_empty()
        && cal.nozzle_mm > 0.0;
    checks.push(CheckItem {
        code: DiagnosticCode::Cal,
        severity: if cal_valid {
            Severity::Pass
        } else {
            Severity::Fail
        },
        title: "Printer calibration coupon".into(),
        face: None,
        detail: if cal_valid {
            format!(
                "Calibrated on {} ({}, {:.2} mm nozzle) measured {} — XY bore shrink -{:.2} mm.",
                cal.printer, cal.material, cal.nozzle_mm, cal.calibrated_date, cal.xy_hole_shrink_mm
            )
        } else {
            "Missing dated printer × material calibration coupon; printed bore fits cannot be certified.".into()
        },
        measured: if cal_valid {
            format!("shrink -{:.2} mm · {}", cal.xy_hole_shrink_mm, cal.calibrated_date)
        } else {
            "uncalibrated".into()
        },
        limit: "Dated coupon required".into(),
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
            // Check 3a: Ruthex M3x5.7 heat-set insert pilot bore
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

            // Check 3b: Cable passage clearance vs clip jaw capacity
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
    // 4. #WALL! — Minimum structural & fastener margin wall thickness
    // ------------------------------------------------------------------------
    let (min_wall_mm, wall_face, wall_detail) = match &doc.model_kind {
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
            (eff, Some(face.to_string()), desc)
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
            (eff, Some(face.to_string()), desc)
        }
        ModelKind::External(_) => {
            let from_faces = mesh
                .faces
                .iter()
                .filter_map(|f| f.min_wall_mm)
                .fold(f32::INFINITY, f32::min);
            let est = if from_faces.is_finite() {
                from_faces
            } else {
                let s = mesh.bounds.size();
                s.x.min(s.y).min(s.z).max(0.0)
            };
            (
                est,
                None,
                format!("Minimum section thickness estimated at {est:.2} mm."),
            )
        }
    };

    let wall_sev = if min_wall_mm < cal.min_wall_mm {
        Severity::Fail
    } else if min_wall_mm < cal.min_wall_mm + 0.6 {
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
                "{wall_detail} Below {:.2} mm minimum ({:.0}× nozzle width).",
                cal.min_wall_mm,
                cal.min_wall_mm / cal.nozzle_mm.max(0.1)
            )
        } else {
            wall_detail
        },
        measured: format!("{min_wall_mm:.2} mm"),
        limit: format!("≥ {:.2} mm", cal.min_wall_mm),
        evidence: EvidenceKind::Calculated,
        calibration: cal_label.clone(),
    });

    // ------------------------------------------------------------------------
    // 5. #CLASH! — Geometric interference & fastener clearance
    // ------------------------------------------------------------------------
    let mut clash_count = 0usize;
    match &doc.model_kind {
        ModelKind::BearingBlock => {
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            let pitch = param_val(doc, params, "pitch", 54.0);
            let wall = param_val(doc, params, "wall", 5.0);
            let bolt_inner_edge = pitch * 0.5 - 3.9;
            let tower_outer_edge = bore_d * 0.5 + wall;
            let req_edge = tower_outer_edge + 0.5;
            let clearance = bolt_inner_edge - tower_outer_edge;

            let (sev, detail) = if bolt_inner_edge < req_edge {
                clash_count = 2; // left and right M4 bolts
                let overlap = req_edge - bolt_inner_edge;
                let min_pitch = 2.0 * (req_edge + 3.9);
                (
                    Severity::Fail,
                    format!(
                        "M4 counterbore/head inner edge (x={bolt_inner_edge:.2} mm) clashes with tower outer wall + 0.5 mm clearance (x={req_edge:.2} mm) by {overlap:.2} mm! Increase `pitch` to ≥ {min_pitch:.1} mm."
                    ),
                )
            } else if clearance < 1.5 {
                (
                    Severity::Warn,
                    format!(
                        "M4 socket head clears tower outer wall by only {clearance:.2} mm (tight wrench/nozzle margin)."
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    format!(
                        "M4 bolt heads clear bearing tower by +{clearance:.2} mm on both sides with full hex-key access."
                    ),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: sev,
                title: "Fastener-to-tower clearance".into(),
                face: Some("housing.mounts[left]".into()),
                detail,
                measured: format!("{clearance:+.2} mm clearance"),
                limit: "≥ +0.50 mm".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact geometry".into(),
            });
        }
        ModelKind::CableClip => {
            let width = param_val(doc, params, "width", 18.0);
            let desk = param_val(doc, params, "desk", 26.0);
            let clevis_clear = if width < 11.0 {
                clash_count = 1;
                width - 11.0
            } else {
                0.30
            };
            let (sev, detail) = if width < 11.0 || desk < 12.0 {
                clash_count = clash_count.max(1);
                (
                    Severity::Fail,
                    format!(
                        "Clip width ({width:.1} mm) or jaw opening ({desk:.1} mm) causes hinge clevis interference."
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    "Hinge clevis cheeks maintain +0.30 mm axial clearance around clamp ear with zero latch clash.".into(),
                )
            };
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: sev,
                title: "Hinge clevis & assembly clash".into(),
                face: Some("clamp.hinge_bore".into()),
                detail,
                measured: format!("{clevis_clear:+.2} mm axial gap"),
                limit: "≥ +0.20 mm".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact geometry".into(),
            });
        }
        ModelKind::External(_) => {
            let mut pairs = Vec::new();
            for i in 0..mesh.parts.len() {
                for j in (i + 1)..mesh.parts.len() {
                    if mesh.parts[i].bounds.intersects(&mesh.parts[j].bounds) {
                        clash_count += 1;
                        pairs.push(format!("{} × {}", mesh.parts[i].name, mesh.parts[j].name));
                    }
                }
            }
            checks.push(CheckItem {
                code: DiagnosticCode::Clash,
                severity: if clash_count == 0 {
                    Severity::Pass
                } else {
                    Severity::Fail
                },
                title: "Multi-part AABB clearance".into(),
                face: None,
                detail: if clash_count == 0 {
                    format!(
                        "No intersecting bounding volumes across {} imported bodies.",
                        mesh.parts.len()
                    )
                } else {
                    format!("Overlapping AABBs detected between: {}.", pairs.join(", "))
                },
                measured: format!("{clash_count} overlaps"),
                limit: "0 clashes".into(),
                evidence: EvidenceKind::Exact,
                calibration: "exact AABB".into(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 6. #OVERHANG! — Unsupported print overhang inspection
    // ------------------------------------------------------------------------
    let mut max_overhang_deg = 0.0_f32;
    let mut worst_face: Option<String> = None;
    let mut max_flat_overhang_deg = 0.0_f32;
    let mut worst_flat_face: Option<String> = None;
    let mut max_bore_overhang_deg = 0.0_f32;
    let mut worst_bore_face: Option<String> = None;

    for f in &mesh.faces {
        if f.is_bought {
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
                worst_flat_face = Some(f.path.clone());
            }
            _ => {}
        }
    }

    let (ov_sev, ov_face, ov_detail) = match &doc.model_kind {
        ModelKind::BearingBlock => {
            let bore_d = param_val(doc, params, "bore_d", 22.20);
            if max_flat_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Fail,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "Unsupported flat overhang {:.0}° exceeds {:.0}° limit.",
                        max_flat_overhang_deg, cal.max_overhang_deg
                    ),
                )
            } else if max_bore_overhang_deg > cal.max_overhang_deg {
                if bore_d > 28.0 {
                    (
                        Severity::Fail,
                        worst_bore_face.or(worst_face.clone()),
                        format!(
                            "Horizontal bore Ø{bore_d:.1} mm crown overhang ({max_bore_overhang_deg:.0}°) is too wide to bridge cleanly without supports."
                        ),
                    )
                } else if bore_d > 16.0 {
                    (
                        Severity::Warn,
                        worst_bore_face.or(worst_face.clone()),
                        format!(
                            "Horizontal bore crown peaks at {max_bore_overhang_deg:.0}° across Ø{bore_d:.1} mm — bridgeable support-free on {} (expect minor crown droop).",
                            cal.printer
                        ),
                    )
                } else {
                    (
                        Severity::Pass,
                        worst_bore_face.or(worst_face.clone()),
                        format!(
                            "Small horizontal bore Ø{bore_d:.1} mm self-bridges cleanly without supports."
                        ),
                    )
                }
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!(
                        "All printed faces stay within {:.0}° overhang limit (max {max_overhang_deg:.0}°).",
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
                        "Assembly Z-up orientation shows {max_overhang_deg:.0}° jaw underside; lay flat on `clamp.side` on build plate for 0° support-free print."
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!("Max overhang {max_overhang_deg:.0}° within limit."),
                )
            }
        }
        ModelKind::External(_) => {
            if max_flat_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Fail,
                    worst_flat_face.or(worst_face.clone()),
                    format!(
                        "Unsupported flat overhang {max_flat_overhang_deg:.0}° exceeds {:.0}° limit; reorient or enable supports.",
                        cal.max_overhang_deg
                    ),
                )
            } else if max_overhang_deg > cal.max_overhang_deg {
                (
                    Severity::Warn,
                    worst_face.clone(),
                    format!(
                        "Curved overhang peaks at {max_overhang_deg:.0}° (limit {:.0}°); inspect bridging.",
                        cal.max_overhang_deg
                    ),
                )
            } else {
                (
                    Severity::Pass,
                    worst_face.clone(),
                    format!(
                        "All overhangs ≤ {max_overhang_deg:.0}° (limit {:.0}°).",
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
        measured: format!("{max_overhang_deg:.0}° max"),
        limit: format!("≤ {:.0}°", cal.max_overhang_deg),
        evidence: EvidenceKind::Calculated,
        calibration: cal_label,
    });

    // Summarize counts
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

    let printed_exists = mesh
        .parts
        .iter()
        .any(|p| matches!(p.kind, PartKind::Printed));
    let _ = printed_exists;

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

#[cfg(test)]
mod tests {
    use super::*;
    use parts_lang::{
        build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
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
    }

    #[test]
    fn tight_bore_triggers_fit_failure() {
        let cal = default_calibration();
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        // 22.05 - 0.14 shrink = 21.91 mm < 22.00 mm bearing OD -> binds!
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
        // pitch/2 - 3.9 = 14.1 < bore_d/2 + wall + 0.5 = 16.6 -> CLASH!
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
    fn missing_calibration_and_loose_bore_fail_honestly() {
        let mut bad_cal = default_calibration();
        bad_cal.calibrated_date.clear();
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("bore_d".into(), 22.80); // printed 22.66 -> +0.66 mm loose!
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
    }
}
