#![forbid(unsafe_code)]

use parts_geom::{Aabb, MeshBvh, PartInstance, PartKind, SceneMesh, SurfaceKind, Vec3};
use parts_lang::PartDoc;
use parts_lang::hardware::lookup_sku;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

const INSERTION_SWEEP_MM: f32 = 40.0;
const TOOL_ACCESS_HEIGHT_MM: f32 = 30.0;
const FLOATING_HARDWARE_MAX_GAP_MM: f32 = 5.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RetentionIssueKind {
    BlockedInsertion,
    BlockedToolAccess,
    FloatingHardware,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RetentionFinding {
    pub part_name: String,
    pub sku: Option<String>,
    pub kind: RetentionIssueKind,
    pub obstructing_part: Option<String>,
    pub clearance_mm: f32,
    pub detail: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RetentionReport {
    pub checked_parts: usize,
    pub findings: Vec<RetentionFinding>,
}

/// Evaluate `#RETAIN!` assembly retention, straight-line insertion sweeps (`0..40 mm`),
/// DIN 912 socket-head fastener tool-access cylinders (`Ø = head_d * 0.85`, height `30 mm`),
/// and unconstrained floating loose hardware (`gap > 5 mm` from all printed parts).
pub fn evaluate_retention(_doc: &PartDoc, mesh: &SceneMesh) -> RetentionReport {
    if mesh.parts.len() <= 1 {
        return RetentionReport::default();
    }

    let mut bvhs: HashMap<u32, MeshBvh> = HashMap::new();
    let mut part_by_id: HashMap<u32, &PartInstance> = HashMap::new();
    let mut verts_by_part: HashMap<u32, Vec<Vec3>> = HashMap::new();
    let mut tris_by_part: HashMap<u32, Vec<[Vec3; 3]>> = HashMap::new();

    for p in &mesh.parts {
        bvhs.insert(p.part_id, MeshBvh::from_part(mesh, p.part_id));
        part_by_id.insert(p.part_id, p);
    }
    for v in &mesh.vertices {
        verts_by_part
            .entry(v.part_id)
            .or_default()
            .push(Vec3::from_array(v.pos));
    }
    for tri in mesh.indices.as_chunks::<3>().0 {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            continue;
        }
        let pid = mesh.vertices[i0].part_id;
        tris_by_part.entry(pid).or_default().push([
            Vec3::from_array(mesh.vertices[i0].pos),
            Vec3::from_array(mesh.vertices[i1].pos),
            Vec3::from_array(mesh.vertices[i2].pos),
        ]);
    }

    let printed_parts: Vec<&PartInstance> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .collect();
    let pcb_substrates: Vec<&PartInstance> = mesh
        .parts
        .iter()
        .filter(|p| {
            p.material.eq_ignore_ascii_case("FR4")
                || bought_sku(p).is_some_and(|s| s.starts_with("pcb-"))
        })
        .collect();
    let is_flexible_wire = |p: &PartInstance| -> bool {
        p.name.starts_with("wire_") || bought_sku(p).is_some_and(|s| s.starts_with("wire-awg"))
    };
    let is_pcb_soldered_component = |p: &PartInstance| -> bool {
        if pcb_substrates.is_empty()
            || p.material.eq_ignore_ascii_case("FR4")
            || bought_sku(p).is_some_and(|s| s.starts_with("pcb-"))
        {
            return false;
        }
        pcb_substrates.iter().any(|sub| {
            let gap_x = (p.bounds.min.x - sub.bounds.max.x)
                .max(sub.bounds.min.x - p.bounds.max.x)
                .max(0.0);
            let gap_y = (p.bounds.min.y - sub.bounds.max.y)
                .max(sub.bounds.min.y - p.bounds.max.y)
                .max(0.0);
            let gap_z = (p.bounds.min.z - sub.bounds.max.z)
                .max(sub.bounds.min.z - p.bounds.max.z)
                .max(0.0);
            (gap_x * gap_x + gap_y * gap_y + gap_z * gap_z).sqrt() <= 1.0
        })
    };

    let bought_parts: Vec<&PartInstance> = mesh
        .parts
        .iter()
        .filter(|p| {
            matches!(p.kind, PartKind::Bought { .. })
                && !is_flexible_wire(p)
                && !is_pcb_soldered_component(p)
        })
        .collect();

    let mut findings = Vec::new();
    let mut checked_parts = 0usize;

    // ------------------------------------------------------------------------
    // 1. Check floating / disjoint loose bought hardware (`gap > 5.0 mm` from all printed parts)
    // ------------------------------------------------------------------------
    if !printed_parts.is_empty() {
        for bp in &bought_parts {
            checked_parts += 1;
            let sku = bought_sku(bp);
            let min_gap = min_distance_to_printed_parts(
                bp,
                verts_by_part.get(&bp.part_id),
                &printed_parts,
                &tris_by_part,
            );
            if min_gap > FLOATING_HARDWARE_MAX_GAP_MM {
                findings.push(RetentionFinding {
                    part_name: bp.name.clone(),
                    sku: sku.clone(),
                    kind: RetentionIssueKind::FloatingHardware,
                    obstructing_part: None,
                    clearance_mm: min_gap,
                    detail: format!(
                        "Loose hardware `{}` ({}) floats unconstrained {min_gap:.1} mm from all printed parts (> {:.1} mm retention limit).",
                        bp.name,
                        sku.as_deref().unwrap_or("bought"),
                        FLOATING_HARDWARE_MAX_GAP_MM
                    ),
                });
            }
        }
    }

    // ------------------------------------------------------------------------
    // 2. Fastener tool-access cylinder check (`din912/*`) in FINAL ASSEMBLED STATE
    // ------------------------------------------------------------------------
    let mut tool_blocked_parts: HashSet<u32> = HashSet::new();
    for bp in &bought_parts {
        let Some(sku) = bought_sku(bp) else {
            continue;
        };
        if !sku.starts_with("din912/") {
            continue;
        }
        let axis = infer_insertion_axis(bp, mesh);
        let Some(verts) = verts_by_part.get(&bp.part_id) else {
            continue;
        };
        if verts.is_empty() {
            continue;
        }

        let spec_head_d = lookup_sku(&sku).map(|s| s.head_d_mm).unwrap_or(5.5);
        let (center_perp, s_max, actual_radial_d) = part_axial_profile(verts, axis);
        // Clamp against actual part radial diameter so headless pins tagged with a screw SKU
        // still use a physically consistent tool-clearance cylinder.
        let tool_r = (spec_head_d.min(actual_radial_d.max(2.0)) * 0.85) * 0.5;
        if let Some((blocker_name, hit_dist)) = check_tool_access_cylinder(
            bp.part_id,
            center_perp,
            axis,
            s_max,
            tool_r,
            TOOL_ACCESS_HEIGHT_MM,
            &bvhs,
            &part_by_id,
        ) {
            tool_blocked_parts.insert(bp.part_id);
            findings.push(RetentionFinding {
                part_name: bp.name.clone(),
                sku: Some(sku.clone()),
                kind: RetentionIssueKind::BlockedToolAccess,
                obstructing_part: Some(blocker_name.clone()),
                clearance_mm: hit_dist,
                detail: format!(
                    "Fastener `{}` ({sku}) Allen-key tool-access cylinder (Ø{:.2} mm × {:.0} mm) is blocked by `{blocker_name}` at +{hit_dist:.1} mm above screw head.",
                    bp.name,
                    tool_r * 2.0,
                    TOOL_ACCESS_HEIGHT_MM
                ),
            });
        }
    }

    // ------------------------------------------------------------------------
    // 3. Straight-line insertion/extraction sweep (0..40 mm) via iterative disassembly peeling
    // ------------------------------------------------------------------------
    let mut remaining: HashSet<u32> = mesh.parts.iter().map(|p| p.part_id).collect();
    let removable_ids: Vec<u32> = mesh
        .parts
        .iter()
        .filter(|p| is_removable_part(p, &printed_parts))
        .map(|p| p.part_id)
        .collect();

    // Iteratively peel every removable part that has a clear 0..40 mm straight extraction path
    // against all other still-present parts (handles multi-stage lid -> insert sequences cleanly).
    loop {
        let mut peeled_any = false;
        for &pid in &removable_ids {
            if !remaining.contains(&pid) {
                continue;
            }
            let part = part_by_id[&pid];
            let Some(verts) = verts_by_part.get(&pid) else {
                continue;
            };
            let dir = infer_insertion_axis(part, mesh);
            let bidirectional = allows_bidirectional_insertion(part);

            let forward_clear = sweep_part_against_others(
                pid,
                verts,
                dir,
                INSERTION_SWEEP_MM,
                &remaining,
                &bvhs,
                &part_by_id,
            )
            .is_none();

            let clear = if forward_clear {
                true
            } else if bidirectional {
                sweep_part_against_others(
                    pid,
                    verts,
                    dir.scale(-1.0),
                    INSERTION_SWEEP_MM,
                    &remaining,
                    &bvhs,
                    &part_by_id,
                )
                .is_none()
            } else {
                false
            };

            if clear {
                remaining.remove(&pid);
                peeled_any = true;
            }
        }
        if !peeled_any {
            break;
        }
    }

    // Any bought hardware still trapped in `remaining` lacks a valid straight-line insertion path.
    for bp in &bought_parts {
        if !remaining.contains(&bp.part_id) || tool_blocked_parts.contains(&bp.part_id) {
            continue;
        }
        let Some(verts) = verts_by_part.get(&bp.part_id) else {
            continue;
        };
        let dir = infer_insertion_axis(bp, mesh);
        if let Some((blocker_name, hit_dist)) = sweep_part_against_others(
            bp.part_id,
            verts,
            dir,
            INSERTION_SWEEP_MM,
            &remaining,
            &bvhs,
            &part_by_id,
        ) {
            let sku = bought_sku(bp);
            findings.push(RetentionFinding {
                part_name: bp.name.clone(),
                sku: sku.clone(),
                kind: RetentionIssueKind::BlockedInsertion,
                obstructing_part: Some(blocker_name.clone()),
                clearance_mm: hit_dist,
                detail: format!(
                    "Insertion path for `{}` ({}) along ({:.2}, {:.2}, {:.2}) is obstructed by `{blocker_name}` at +{hit_dist:.1} mm (requires {:.0} mm clear sweep).",
                    bp.name,
                    sku.as_deref().unwrap_or("bought"),
                    dir.x,
                    dir.y,
                    dir.z,
                    INSERTION_SWEEP_MM
                ),
            });
        }
    }

    RetentionReport {
        checked_parts,
        findings,
    }
}

fn bought_sku(p: &PartInstance) -> Option<String> {
    match &p.kind {
        PartKind::Bought { sku } => Some(sku.trim().to_ascii_lowercase()),
        PartKind::Printed => None,
    }
}

fn is_removable_part(p: &PartInstance, printed_parts: &[&PartInstance]) -> bool {
    if matches!(p.kind, PartKind::Bought { .. }) {
        return true;
    }
    if printed_parts.len() <= 1 {
        return false;
    }
    let lower = p.name.to_ascii_lowercase();
    lower.contains("lid")
        || lower.contains("cover")
        || lower.contains("cap")
        || lower.contains("latch")
        || lower.contains("top")
        || lower.contains("keeper")
}

fn allows_bidirectional_insertion(p: &PartInstance) -> bool {
    match &p.kind {
        PartKind::Bought { sku } => {
            let s = sku.trim().to_ascii_lowercase();
            s.starts_with("skf/") || s.starts_with("din6325/")
        }
        PartKind::Printed => false,
    }
}

fn infer_insertion_axis(part: &PartInstance, mesh: &SceneMesh) -> Vec3 {
    if part.explode_dir.len() > 1e-3 {
        return part.explode_dir.normalize();
    }
    // Fall back to the dominant cylinder face axis of this part.
    for f in &mesh.faces {
        if f.part_id == part.part_id
            && let SurfaceKind::Cylinder { axis, .. } = f.kind
            && axis.len() > 1e-4
        {
            let a = axis.normalize();
            if a.z.abs() >= 0.85 {
                return if a.z >= 0.0 { a } else { a.scale(-1.0) };
            }
            return a;
        }
    }
    Vec3::Z
}

fn part_axial_profile(verts: &[Vec3], axis: Vec3) -> (Vec3, f32, f32) {
    let ax = axis.normalize();
    let (u, v) = ortho_basis_local(ax);
    let mut u_min = f32::INFINITY;
    let mut u_max = f32::NEG_INFINITY;
    let mut v_min = f32::INFINITY;
    let mut v_max = f32::NEG_INFINITY;
    let mut s_max = f32::NEG_INFINITY;
    for &pt in verts {
        let s = pt.dot(ax);
        if s > s_max {
            s_max = s;
        }
        let pu = pt.dot(u);
        let pv = pt.dot(v);
        u_min = u_min.min(pu);
        u_max = u_max.max(pu);
        v_min = v_min.min(pv);
        v_max = v_max.max(pv);
    }
    // Use exact bounding-box midpoint perpendicular to `ax` so seam vertices on revolved
    // cylinders never bias the radial center.
    let u_mid = 0.5 * (u_min + u_max);
    let v_mid = 0.5 * (v_min + v_max);
    let center_perp = u.scale(u_mid).add(v.scale(v_mid));
    let mut max_r = 0.0_f32;
    for &pt in verts {
        let vp = pt.sub(ax.scale(pt.dot(ax)));
        let r = vp.sub(center_perp).len();
        if r > max_r {
            max_r = r;
        }
    }
    (center_perp, s_max, max_r * 2.0)
}

#[allow(clippy::too_many_arguments)]
fn check_tool_access_cylinder(
    self_part_id: u32,
    center_perp: Vec3,
    axis: Vec3,
    s_max: f32,
    tool_r: f32,
    height_mm: f32,
    bvhs: &HashMap<u32, MeshBvh>,
    part_by_id: &HashMap<u32, &PartInstance>,
) -> Option<(String, f32)> {
    let ax = axis.normalize();
    let (u, v) = ortho_basis_local(ax);

    // 21-ray bundle: center + 8 mid-ring + 12 outer-ring
    let mut offsets = Vec::with_capacity(21);
    offsets.push(Vec3::ZERO);
    for i in 0..8 {
        let ang = (i as f32) * std::f32::consts::TAU / 8.0;
        let (sa, ca) = ang.sin_cos();
        offsets.push(u.scale(ca * tool_r * 0.5).add(v.scale(sa * tool_r * 0.5)));
    }
    for i in 0..12 {
        let ang = (i as f32) * std::f32::consts::TAU / 12.0;
        let (sa, ca) = ang.sin_cos();
        offsets.push(u.scale(ca * tool_r).add(v.scale(sa * tool_r)));
    }

    let start_s = s_max + 0.25;
    let end_s = start_s + height_mm;
    let mut closest: Option<(String, f32)> = None;

    for (&other_id, bvh) in bvhs {
        if other_id == self_part_id || bvh.is_empty() {
            continue;
        }
        // Quick AABB pre-check along cylinder segment
        let seg_p0 = center_perp.add(ax.scale(start_s));
        let seg_p1 = center_perp.add(ax.scale(end_s));
        let mut cyl_aabb = Aabb::EMPTY;
        let pad = Vec3::new(tool_r + 0.2, tool_r + 0.2, tool_r + 0.2);
        cyl_aabb.include_point(seg_p0.sub(pad));
        cyl_aabb.include_point(seg_p0.add(pad));
        cyl_aabb.include_point(seg_p1.sub(pad));
        cyl_aabb.include_point(seg_p1.add(pad));
        if !cyl_aabb.intersects(&bvh.bounds()) {
            continue;
        }

        for &off in &offsets {
            let p_start = seg_p0.add(off);
            let p_end = seg_p1.add(off);
            // Forward ray catches roofs/walls entering the tool cylinder
            if let Some(hit) = bvh.ray_cast(p_start, ax, 0.0, height_mm) {
                let replace = closest.as_ref().is_none_or(|(_, d)| hit.t < *d);
                if replace {
                    closest = Some((part_by_id[&other_id].name.clone(), hit.t));
                }
            } else if let Some(hit) = bvh.ray_cast(p_end, ax.scale(-1.0), 0.0, height_mm) {
                // Backward ray catches thick solids completely enveloping `p_start`
                let dist = (height_mm - hit.t).max(0.0);
                let replace = closest.as_ref().is_none_or(|(_, d)| dist < *d);
                if replace {
                    closest = Some((part_by_id[&other_id].name.clone(), dist));
                }
            }
        }
    }

    closest
}

fn sweep_part_against_others(
    part_id: u32,
    verts: &[Vec3],
    dir: Vec3,
    sweep_mm: f32,
    remaining: &HashSet<u32>,
    bvhs: &HashMap<u32, MeshBvh>,
    part_by_id: &HashMap<u32, &PartInstance>,
) -> Option<(String, f32)> {
    if verts.is_empty() {
        return None;
    }
    let ax = dir.normalize();
    let (center_perp, s_max, max_dia) = part_axial_profile(verts, ax);
    let part = part_by_id[&part_id];
    let is_heat_set_insert = matches!(
        &part.kind,
        PartKind::Bought { sku } if sku.trim().to_ascii_lowercase().starts_with("ruthex/")
    );

    let mut rays: Vec<Vec3> = Vec::with_capacity(64);
    let mut sweep_aabb = Aabb::EMPTY;

    // 1. Leading cross-section sweep starting just past the entry end (`s_max + 0.25 mm`)
    //    across the part's full projected radius (shrunk slightly to ignore tangent grazing).
    let (u, v) = ortho_basis_local(ax);
    let r_lead = ((max_dia * 0.5) - 0.25).max(0.4);
    let lead_center = center_perp.add(ax.scale(s_max + 0.25));
    rays.push(lead_center);
    for i in 0..8 {
        let ang = (i as f32) * std::f32::consts::TAU / 8.0;
        let (sa, ca) = ang.sin_cos();
        rays.push(
            lead_center
                .add(u.scale(ca * r_lead * 0.55))
                .add(v.scale(sa * r_lead * 0.55)),
        );
    }
    for i in 0..12 {
        let ang = (i as f32) * std::f32::consts::TAU / 12.0;
        let (sa, ca) = ang.sin_cos();
        rays.push(
            lead_center
                .add(u.scale(ca * r_lead))
                .add(v.scale(sa * r_lead)),
        );
    }

    // 2. For non-heat-set parts, also sweep sampled body vertices (shrunk slightly radially
    //    toward the insertion axis) to catch internal undercuts or narrower bore restrictions.
    //    (Heat-set brass inserts intentionally melt knurls into a narrower pilot bore below s_max.)
    if !is_heat_set_insert {
        let step = (verts.len() / 36).max(1);
        for &vt in verts.iter().step_by(step) {
            let s = vt.dot(ax);
            let vp = vt.sub(ax.scale(s));
            let radial = vp.sub(center_perp);
            let r = radial.len();
            let shrunk = if r > 1e-4 {
                let inset = (r * 0.25).min(0.28);
                center_perp
                    .add(radial.scale((r - inset) / r))
                    .add(ax.scale(s + 0.25))
            } else {
                vt.add(ax.scale(0.25))
            };
            rays.push(shrunk);
        }
    }

    for &origin in &rays {
        sweep_aabb.include_point(origin);
        sweep_aabb.include_point(origin.add(ax.scale(sweep_mm)));
    }

    let mut closest: Option<(String, f32)> = None;
    for &other_id in remaining {
        if other_id == part_id {
            continue;
        }
        let Some(bvh) = bvhs.get(&other_id) else {
            continue;
        };
        if bvh.is_empty() || !sweep_aabb.intersects(&bvh.bounds()) {
            continue;
        }
        for &origin in &rays {
            if let Some(hit) = bvh.ray_cast(origin, ax, 0.0, sweep_mm) {
                let replace = closest.as_ref().is_none_or(|(_, d)| hit.t < *d);
                if replace {
                    closest = Some((part_by_id[&other_id].name.clone(), hit.t));
                }
            }
        }
        // Backward check on leading-plane rays to catch thick solids enveloping `s_max + 0.25`
        for &origin in rays.iter().take(21) {
            let far = origin.add(ax.scale(sweep_mm));
            if let Some(hit) = bvh.ray_cast(far, ax.scale(-1.0), 0.0, sweep_mm) {
                let dist = (sweep_mm - hit.t).max(0.0);
                let replace = closest.as_ref().is_none_or(|(_, d)| dist < *d);
                if replace {
                    closest = Some((part_by_id[&other_id].name.clone(), dist));
                }
            }
        }
    }

    closest
}

fn min_distance_to_printed_parts(
    bought: &PartInstance,
    bought_verts: Option<&Vec<Vec3>>,
    printed_parts: &[&PartInstance],
    tris_by_part: &HashMap<u32, Vec<[Vec3; 3]>>,
) -> f32 {
    let mut best_aabb_dist = f32::INFINITY;
    for pp in printed_parts {
        let d = aabb_distance(&bought.bounds, &pp.bounds);
        if d < best_aabb_dist {
            best_aabb_dist = d;
        }
    }
    if best_aabb_dist > FLOATING_HARDWARE_MAX_GAP_MM {
        return best_aabb_dist;
    }

    let Some(b_verts) = bought_verts else {
        return best_aabb_dist;
    };
    if b_verts.is_empty() {
        return best_aabb_dist;
    }

    // Refine using exact point-to-triangle distance from up to 48 sampled vertices of `bought`
    // so a fastener floating inside a concave enclosure's AABB is still caught honestly.
    let step = (b_verts.len() / 48).max(1);
    let mut best_sq = f32::INFINITY;
    let limit_sq = FLOATING_HARDWARE_MAX_GAP_MM * FLOATING_HARDWARE_MAX_GAP_MM;

    for pp in printed_parts {
        if aabb_distance(&bought.bounds, &pp.bounds) > FLOATING_HARDWARE_MAX_GAP_MM {
            continue;
        }
        let Some(tris) = tris_by_part.get(&pp.part_id) else {
            continue;
        };
        for &q in b_verts.iter().step_by(step) {
            if point_aabb_dist_sq(q, &pp.bounds) >= best_sq {
                continue;
            }
            for &[a, b, c] in tris {
                let d2 = point_triangle_dist_sq(q, a, b, c);
                if d2 < best_sq {
                    best_sq = d2;
                    if best_sq <= 0.25 {
                        return best_sq.sqrt();
                    }
                }
            }
        }
        if best_sq <= limit_sq {
            return best_sq.sqrt();
        }
    }

    if best_sq.is_finite() {
        best_sq.sqrt()
    } else {
        best_aabb_dist
    }
}

fn aabb_distance(a: &Aabb, b: &Aabb) -> f32 {
    let dx = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(0.0);
    let dy = (a.min.y - b.max.y).max(b.min.y - a.max.y).max(0.0);
    let dz = (a.min.z - b.max.z).max(b.min.z - a.max.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn point_aabb_dist_sq(p: Vec3, b: &Aabb) -> f32 {
    let dx = (b.min.x - p.x).max(p.x - b.max.x).max(0.0);
    let dy = (b.min.y - p.y).max(p.y - b.max.y).max(0.0);
    let dz = (b.min.z - p.z).max(p.z - b.max.z).max(0.0);
    dx * dx + dy * dy + dz * dz
}

/// Exact Ericson closest-point-on-triangle squared distance.
fn point_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f32 {
    let ab = b.sub(a);
    let ac = c.sub(a);
    let ap = p.sub(a);
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return p.sub(a).len_sq();
    }

    let bp = p.sub(b);
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return p.sub(b).len_sq();
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = a.add(ab.scale(v));
        return p.sub(q).len_sq();
    }

    let cp = p.sub(c);
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return p.sub(c).len_sq();
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = a.add(ac.scale(w));
        return p.sub(q).len_sq();
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let q = b.add(c.sub(b).scale(w));
        return p.sub(q).len_sq();
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = a.add(ab.scale(v)).add(ac.scale(w));
    p.sub(q).len_sq()
}

fn ortho_basis_local(n: Vec3) -> (Vec3, Vec3) {
    let up = if n.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let u = up.cross(n).normalize();
    let v = n.cross(u).normalize();
    (u, v)
}
