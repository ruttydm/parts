//! PCB creepage, wire bend radii and harness obstacle clearance.

use crate::rules::extract_must_keep_above_mm;
use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::{SceneMesh, check_pcb_creepage};
use parts_lang::{PartDoc, evaluate_doc_harness, load_doc_boards};

pub(super) fn creepage(doc: &PartDoc, checks: &mut Vec<CheckItem>) {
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
                    format!(
                        "{:.2} mm min ({} pairs)",
                        rep.min_measured_mm, rep.checked_pairs
                    )
                } else {
                    "no HV pads".into()
                },
                limit: format!("≥ {:.2} mm", rep.min_required_mm),
                evidence: EvidenceKind::Exact,
                calibration: "KiCad pad geometry".into(),
            });
        }
    }
}

pub(super) fn harness(doc: &PartDoc, mesh: &SceneMesh, checks: &mut Vec<CheckItem>) -> usize {
    let mut clash_count = 0;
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
            clash_count = clash_failures.len();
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
    clash_count
}
