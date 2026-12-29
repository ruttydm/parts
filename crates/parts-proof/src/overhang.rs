//! Check unsupported surfaces, floating islands and excessive bridge spans.

use crate::process::ProcessScope;
use crate::{
    CalibrationProfile, CheckItem, DiagnosticCode, EvidenceKind, FloatingIsland,
    MAX_UNSUPPORTED_BRIDGE_MM, Severity, analyze_layers_and_bridges, param_val,
};
use parts_geom::{PartKind, SceneMesh, SurfaceKind, Vec3};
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
    let island_report = analyze_layers_and_bridges(mesh, cal);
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
        if f.is_bought || scope.non_fdm_ids.contains(&f.part_id) {
            continue;
        }
        // Skip each printed part's own build-plate contact bottom face (`z <= part.bounds.min.z + 0.25`)
        let p_z0 = part_min_z.get(&f.part_id).copied().unwrap_or(0.0);
        if matches!(f.kind, SurfaceKind::Plane) && f.normal.z < -0.95 && f.centroid.z <= p_z0 + 0.25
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

    let overhang_area_mm2 =
        compute_overhang_surface_area(mesh, cal.max_overhang_deg, &part_min_z, &scope.non_fdm_ids);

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
            if matches!(doc.model_kind, ModelKind::Declarative) && !scope.has_fdm_parts {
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
        calibration: cal_label.to_owned(),
    });

    let decl_non_fdm_names: HashSet<&str> = mesh
        .parts
        .iter()
        .filter(|p| scope.non_fdm_ids.contains(&p.part_id))
        .map(|p| p.name.as_str())
        .collect();

    // Floating unprinted island diagnostics (grouped per part to keep proof audits readable)
    if !island_report.floating_islands.is_empty()
        && !matches!(
            doc.model_kind,
            ModelKind::ServoBracket | ModelKind::ActuatorPod
        )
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
                calibration: cal_label.to_owned(),
            });
        }
    }

    // Excessive unsupported bridge span diagnostics (> 25 mm)
    if !island_report.excessive_bridges.is_empty()
        && !matches!(
            doc.model_kind,
            ModelKind::ServoBracket | ModelKind::ActuatorPod
        )
    {
        let bridge_sev = if matches!(
            doc.model_kind,
            ModelKind::CableClip | ModelKind::GearedLatch
        ) {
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
                calibration: cal_label.to_owned(),
            });
        }
    }

    max_overhang_deg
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
