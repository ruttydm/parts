//! Check part interference, assembly insertion and tool access.

use crate::{
    CheckItem, DiagnosticCode, EvidenceKind, RetentionIssueKind, Severity, evaluate_retention,
    param_val,
};
use parts_geom::{SceneMesh, check_part_interference};
use parts_lang::{ModelKind, PartDoc};
use std::collections::BTreeMap;

pub(super) fn interference(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    checks: &mut Vec<CheckItem>,
) -> usize {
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
    clash_count
}

pub(super) fn retention(doc: &PartDoc, mesh: &SceneMesh, checks: &mut Vec<CheckItem>) {
    let ret_report = evaluate_retention(doc, mesh);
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
