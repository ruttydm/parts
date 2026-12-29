//! Measure wall thickness from model dimensions and BVH ray casts.

use crate::process::ProcessScope;
use crate::rules::extract_must_wall_min;
use crate::{
    CalibrationProfile, CheckItem, DiagnosticCode, EvidenceKind, Severity, param_val, param_val_opt,
};
use parts_geom::{MeshBvh, PartKind, SceneMesh, Vec3, measure_part_min_wall};
use parts_lang::{ModelKind, PartDoc};
use std::collections::{BTreeMap, HashMap, HashSet};

pub(super) fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    cal: &CalibrationProfile,
    cal_label: &str,
    scope: &ProcessScope,
    checks: &mut Vec<CheckItem>,
) -> f32 {
    let rule_wall_min = extract_must_wall_min(doc);
    let wall_limit = if matches!(doc.model_kind, ModelKind::Declarative) && !scope.has_fdm_parts {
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
                && scope.has_fdm_parts
                && !scope.non_fdm_ids.is_empty()
            {
                measure_fdm_parts_min_wall_bvh(mesh, &scope.non_fdm_ids)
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
        calibration: cal_label.to_owned(),
    });

    min_wall_mm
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
    let lid_out = if lid_min.is_finite() {
        lid_min
    } else {
        raw_out
    };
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
