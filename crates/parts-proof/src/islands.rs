#![forbid(unsafe_code)]

use crate::CalibrationProfile;
use parts_geom::{PartKind, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

/// Maximum horizontal unsupported bridge span (mm) allowed before failing `#OVERHANG!`.
pub const MAX_UNSUPPORTED_BRIDGE_MM: f32 = 25.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FloatingIsland {
    pub part_name: String,
    pub z_mm: f32,
    pub z_rel_mm: f32,
    pub centroid: Vec3,
    pub area_mm2: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BridgeSpan {
    pub part_name: String,
    pub face_path: Option<String>,
    pub z_mm: f32,
    pub span_mm: f32,
    pub centroid: Vec3,
    pub supported_both_ends: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct IslandBridgeReport {
    pub floating_islands: Vec<FloatingIsland>,
    pub excessive_bridges: Vec<BridgeSpan>,
    pub valid_bridges: Vec<BridgeSpan>,
}

#[derive(Debug, Clone)]
struct SliceRegion {
    outer: Vec<[f32; 2]>,
    min_xy: [f32; 2],
    max_xy: [f32; 2],
    centroid: [f32; 2],
    area: f32,
}

struct PartTri {
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    normal: Vec3,
    face_id: u32,
    z_min: f32,
    z_max: f32,
}

/// Slice every printed part across Z layers to detect:
/// 1. **Floating islands**: any contour region at `z_rel > 0.4 mm` whose XY footprint has zero
///    overlap with any contour on the layer immediately below it.
/// 2. **Unsupported bridge spans**: downward-facing horizontal surfaces (`overhang > 80°`)
///    spanning `> 25 mm` between supports (while recognizing supported spans `<= 25 mm` as valid bridges).
pub fn analyze_layers_and_bridges(
    mesh: &SceneMesh,
    cal: &CalibrationProfile,
) -> IslandBridgeReport {
    let mut report = IslandBridgeReport::default();

    let face_paths: HashMap<u32, &str> = mesh
        .faces
        .iter()
        .map(|f| (f.face_id, f.path.as_str()))
        .collect();

    let mut tris_by_part: HashMap<u32, Vec<PartTri>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            continue;
        }
        let v0 = mesh.vertices[i0];
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(mesh.vertices[i1].pos);
        let p2 = Vec3::from_array(mesh.vertices[i2].pos);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        if cross.len_sq() <= 1e-10 {
            continue;
        }
        let normal = cross.normalize();
        let z_min = p0.z.min(p1.z).min(p2.z);
        let z_max = p0.z.max(p1.z).max(p2.z);
        tris_by_part.entry(v0.part_id).or_default().push(PartTri {
            p0,
            p1,
            p2,
            normal,
            face_id: v0.face_id,
            z_min,
            z_max,
        });
    }

    let step = (cal.layer_mm * 5.0).clamp(0.4, 1.0);

    for part in &mesh.parts {
        if !matches!(part.kind, PartKind::Printed) {
            continue;
        }
        let Some(tris) = tris_by_part.get(&part.part_id) else {
            continue;
        };
        if tris.is_empty() {
            continue;
        }

        let z0 = part.bounds.min.z;
        let z1 = part.bounds.max.z;
        if z1 - z0 <= 0.6 {
            continue;
        }

        // Build sorted slice Z heights: uniform sweep + adaptive bracketing around every
        // downward-facing horizontal surface (`normal.z < -0.9` at `z_rel > 0.4 mm`).
        let mut z_levels: Vec<f32> = Vec::new();
        let mut z = z0 + 0.25;
        while z < z1 - 0.12 {
            z_levels.push(z);
            z += step;
        }
        let mut down_z_events: Vec<f32> = Vec::new();
        for t in tris {
            if t.normal.z < -0.90 {
                let cz = (t.p0.z + t.p1.z + t.p2.z) / 3.0;
                if cz > z0 + 0.40 && cz < z1 - 0.15 {
                    down_z_events.push(cz);
                }
            }
        }
        down_z_events.sort_by(|a, b| a.total_cmp(b));
        let mut unique_down_z: Vec<f32> = Vec::new();
        for dz in down_z_events {
            if unique_down_z
                .last()
                .is_none_or(|&prev| (dz - prev).abs() > 0.25)
            {
                unique_down_z.push(dz);
                if dz - 0.20 > z0 + 0.08 {
                    z_levels.push(dz - 0.20);
                }
                if dz + 0.20 < z1 - 0.08 {
                    z_levels.push(dz + 0.20);
                }
            }
        }
        z_levels.sort_by(|a, b| a.total_cmp(b));
        let mut dedup_z: Vec<f32> = Vec::with_capacity(z_levels.len());
        for zl in z_levels {
            if dedup_z.last().is_none_or(|&prev| (zl - prev).abs() > 0.08) {
                dedup_z.push(zl);
            }
        }

        // 1. Floating island check across consecutive Z slices
        let mut prev_regions: Option<Vec<SliceRegion>> = None;
        let mut recorded_island_z: Vec<(f32, [f32; 2])> = Vec::new();

        for &zl in &dedup_z {
            let regions = slice_part_regions(tris, zl);
            let z_rel = zl - z0;
            if z_rel > 0.40
                && let Some(prev) = &prev_regions
            {
                for reg in &regions {
                    if reg.area < 0.25 {
                        continue;
                    }
                    let supported = prev.iter().any(|below| regions_overlap_xy(reg, below));
                    if !supported {
                        // Avoid duplicating the same floating island across multiple consecutive layers
                        let already_seen = recorded_island_z.iter().any(|&(iz, ic)| {
                            (zl - iz).abs() <= step * 1.5
                                && (reg.centroid[0] - ic[0]).abs() < 4.0
                                && (reg.centroid[1] - ic[1]).abs() < 4.0
                        });
                        if !already_seen {
                            recorded_island_z.push((zl, reg.centroid));
                            report.floating_islands.push(FloatingIsland {
                                part_name: part.name.clone(),
                                z_mm: zl,
                                z_rel_mm: z_rel,
                                centroid: Vec3::new(reg.centroid[0], reg.centroid[1], zl),
                                area_mm2: reg.area,
                            });
                        }
                    }
                }
            }
            prev_regions = Some(regions);
        }

        // 2. Unsupported horizontal bridge span detection (`overhang > 80°`, i.e., `normal.z < -0.985`)
        analyze_part_bridges(
            &part.name,
            z0,
            tris,
            &face_paths,
            &mut report.valid_bridges,
            &mut report.excessive_bridges,
        );
    }

    report
}

fn analyze_part_bridges(
    part_name: &str,
    z0: f32,
    tris: &[PartTri],
    face_paths: &HashMap<u32, &str>,
    valid_bridges: &mut Vec<BridgeSpan>,
    excessive_bridges: &mut Vec<BridgeSpan>,
) {
    // Group downward-facing horizontal triangles (`overhang > 80°`) by `(face_id, quantized_z)`
    // so coplanar bridge ceilings are measured as a single span.
    let mut groups: HashMap<(u32, i32), Vec<&PartTri>> = HashMap::new();
    for t in tris {
        // cos(80°) ≈ 0.1736; downward overhang > 80° corresponds to angle from -Z < 10° => normal.z < -0.9848
        // Wait: in FDM convention, overhang angle is measured from vertical (0° = vertical wall, 90° = horizontal ceiling).
        // `overhang_deg > 80°` means `normal.z < -sin(80°) = -0.9848` (nearly flat horizontal underside)!
        if t.normal.z > -0.9848 {
            continue;
        }
        let cz = (t.p0.z + t.p1.z + t.p2.z) / 3.0;
        if cz <= z0 + 0.40 {
            continue; // Build-plate contact bottom
        }
        let z_bin = (cz * 5.0).round() as i32; // 0.2 mm bin
        groups.entry((t.face_id, z_bin)).or_default().push(t);
    }

    for ((fid, _), group) in groups {
        let mut min_x = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        let mut z_sum = 0.0_f32;
        let mut area_sum = 0.0_f32;

        for t in &group {
            for p in [t.p0, t.p1, t.p2] {
                min_x = min_x.min(p.x);
                max_x = max_x.max(p.x);
                min_y = min_y.min(p.y);
                max_y = max_y.max(p.y);
            }
            let area = 0.5 * t.p1.sub(t.p0).cross(t.p2.sub(t.p0)).len();
            let cz = (t.p0.z + t.p1.z + t.p2.z) / 3.0;
            z_sum += cz * area;
            area_sum += area;
        }

        if area_sum < 4.0 {
            continue;
        }
        let z_plane = z_sum / area_sum;
        let span_x = (max_x - min_x).max(0.0);
        let span_y = (max_y - min_y).max(0.0);
        let mid_x = 0.5 * (min_x + max_x);
        let mid_y = 0.5 * (min_y + max_y);

        // Slice immediately below the ceiling (`z_plane - 0.30 mm`) to determine which edges
        // are physically supported by piers/walls below!
        let below_z = (z_plane - 0.30).max(z0 + 0.08);
        let below = slice_part_regions(tris, below_z);

        let probe_dist = 0.55_f32;
        let sup_neg_x = edge_supported_below(
            &below,
            [min_x - probe_dist, min_y],
            [min_x - probe_dist, max_y],
        );
        let sup_pos_x = edge_supported_below(
            &below,
            [max_x + probe_dist, min_y],
            [max_x + probe_dist, max_y],
        );
        let sup_neg_y = edge_supported_below(
            &below,
            [min_x, min_y - probe_dist],
            [max_x, min_y - probe_dist],
        );
        let sup_pos_y = edge_supported_below(
            &below,
            [min_x, max_y + probe_dist],
            [max_x, max_y + probe_dist],
        );

        let bridged_x = sup_neg_x && sup_pos_x;
        let bridged_y = sup_neg_y && sup_pos_y;
        let supported_both_ends = bridged_x || bridged_y;

        let span_mm = match (bridged_x, bridged_y) {
            (true, true) => span_x.min(span_y),
            (true, false) => span_x,
            (false, true) => span_y,
            (false, false) => span_x.max(span_y),
        };

        let item = BridgeSpan {
            part_name: part_name.to_string(),
            face_path: face_paths.get(&fid).map(|s| (*s).to_string()),
            z_mm: z_plane,
            span_mm,
            centroid: Vec3::new(mid_x, mid_y, z_plane),
            supported_both_ends,
        };

        if supported_both_ends {
            if span_mm > MAX_UNSUPPORTED_BRIDGE_MM {
                excessive_bridges.push(item);
            } else {
                valid_bridges.push(item);
            }
        } else if span_mm > MAX_UNSUPPORTED_BRIDGE_MM {
            excessive_bridges.push(item);
        }
    }
}

fn edge_supported_below(below: &[SliceRegion], a: [f32; 2], b: [f32; 2]) -> bool {
    if below.is_empty() {
        return false;
    }
    for k in 0..=4 {
        let t = (k as f32) / 4.0;
        let pt = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        if below.iter().any(|r| point_in_or_near_region(pt, r, 0.35)) {
            return true;
        }
    }
    false
}

/// Intersect all triangles of a part with horizontal plane `Z = z_plane`, chain segments into
/// 2D loops, discard inner hole contours, and return solid [`SliceRegion`]s.
fn slice_part_regions(tris: &[PartTri], z_plane: f32) -> Vec<SliceRegion> {
    // Tiny epsilon nudge avoids coplanar vertex ambiguity while preserving exact contours.
    let z = z_plane + 1.3e-4;
    let mut segs: Vec<([f32; 2], [f32; 2])> = Vec::new();

    for t in tris {
        if z < t.z_min || z > t.z_max {
            continue;
        }
        if let Some((a, b)) = intersect_tri_with_z(t.p0, t.p1, t.p2, z) {
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            if dx * dx + dy * dy > 1e-8 {
                segs.push((a, b));
            }
        }
    }

    if segs.is_empty() {
        return Vec::new();
    }

    // Group connected segments into 2D contour loops using quantized vertex adjacency (0.01 mm).
    type QPt = (i32, i32);
    let qpt =
        |p: [f32; 2]| -> QPt { ((p[0] * 100.0).round() as i32, (p[1] * 100.0).round() as i32) };

    let mut adj: HashMap<QPt, Vec<usize>> = HashMap::new();
    for (idx, &(a, b)) in segs.iter().enumerate() {
        adj.entry(qpt(a)).or_default().push(idx);
        adj.entry(qpt(b)).or_default().push(idx);
    }

    let mut visited = vec![false; segs.len()];
    let mut raw_loops: Vec<SliceRegion> = Vec::new();

    for start_idx in 0..segs.len() {
        if visited[start_idx] {
            continue;
        }
        // Walk connected component into an ordered polyline/loop
        let mut chain: Vec<[f32; 2]> = Vec::new();
        let mut stack_pts: HashSet<QPt> = HashSet::new();
        visited[start_idx] = true;
        let (sa, sb) = segs[start_idx];
        chain.push(sa);
        chain.push(sb);
        stack_pts.insert(qpt(sa));
        let mut cur = sb;

        loop {
            let key = qpt(cur);
            let mut next_seg: Option<(usize, [f32; 2])> = None;
            if let Some(cands) = adj.get(&key) {
                for &si in cands {
                    if visited[si] {
                        continue;
                    }
                    let (ea, eb) = segs[si];
                    if qpt(ea) == key {
                        next_seg = Some((si, eb));
                        break;
                    } else if qpt(eb) == key {
                        next_seg = Some((si, ea));
                        break;
                    }
                }
            }
            if let Some((si, nxt)) = next_seg {
                visited[si] = true;
                chain.push(nxt);
                cur = nxt;
                if qpt(cur) == qpt(sa) {
                    break;
                }
            } else {
                break;
            }
        }

        if chain.len() < 3 {
            continue;
        }
        if qpt(*chain.last().unwrap()) == qpt(chain[0]) {
            chain.pop();
        }
        if chain.len() < 3 {
            continue;
        }

        if let Some(region) = build_slice_region(chain) {
            raw_loops.push(region);
        }
    }

    // Filter out inner hole loops: a loop strictly enclosed inside another loop on the same slice
    // represents a hole (e.g., vertical bore or enclosure cavity), not a separate solid island.
    let mut solid_regions = Vec::with_capacity(raw_loops.len());
    for (i, cand) in raw_loops.iter().enumerate() {
        let probe = cand.outer[0];
        let mut enclosing_count = 0usize;
        for (j, other) in raw_loops.iter().enumerate() {
            if i == j || other.area <= cand.area + 1e-3 {
                continue;
            }
            if point_in_polygon_2d(probe, &other.outer) {
                enclosing_count += 1;
            }
        }
        // Even enclosing count (0, 2, ...) = solid outer boundary; odd (1, 3, ...) = inner hole!
        if enclosing_count.is_multiple_of(2) {
            solid_regions.push(cand.clone());
        }
    }

    solid_regions
}

fn build_slice_region(pts: Vec<[f32; 2]>) -> Option<SliceRegion> {
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut cx = 0.0_f32;
    let mut cy = 0.0_f32;
    let mut area2 = 0.0_f32;

    let n = pts.len();
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        min_x = min_x.min(a[0]);
        min_y = min_y.min(a[1]);
        max_x = max_x.max(a[0]);
        max_y = max_y.max(a[1]);
        cx += a[0];
        cy += a[1];
        area2 += a[0] * b[1] - b[0] * a[1];
    }
    let area = (area2 * 0.5).abs();
    let bbox_area = (max_x - min_x).max(0.0) * (max_y - min_y).max(0.0);
    let eff_area = if area > 1e-4 { area } else { bbox_area };
    if eff_area <= 1e-4 {
        return None;
    }

    Some(SliceRegion {
        outer: pts,
        min_xy: [min_x, min_y],
        max_xy: [max_x, max_y],
        centroid: [cx / n as f32, cy / n as f32],
        area: eff_area,
    })
}

fn intersect_tri_with_z(p0: Vec3, p1: Vec3, p2: Vec3, z: f32) -> Option<([f32; 2], [f32; 2])> {
    let edges = [(p0, p1), (p1, p2), (p2, p0)];
    let mut hits = [[0.0_f32; 2]; 2];
    let mut count = 0usize;

    for (a, b) in edges {
        let da = a.z - z;
        let db = b.z - z;
        if (da > 0.0 && db > 0.0) || (da < 0.0 && db < 0.0) {
            continue;
        }
        let denom = b.z - a.z;
        if denom.abs() <= 1e-8 {
            continue;
        }
        let t = (z - a.z) / denom;
        if !(-1e-5..=1.0 + 1e-5).contains(&t) {
            continue;
        }
        let tc = t.clamp(0.0, 1.0);
        let pt = [a.x + (b.x - a.x) * tc, a.y + (b.y - a.y) * tc];
        if count < 2 {
            hits[count] = pt;
            count += 1;
        }
    }

    if count == 2 {
        Some((hits[0], hits[1]))
    } else {
        None
    }
}

fn regions_overlap_xy(a: &SliceRegion, b: &SliceRegion) -> bool {
    let pad = 0.25_f32;
    if a.max_xy[0] + pad < b.min_xy[0]
        || b.max_xy[0] + pad < a.min_xy[0]
        || a.max_xy[1] + pad < b.min_xy[1]
        || b.max_xy[1] + pad < a.min_xy[1]
    {
        return false;
    }

    // Check centroid or any boundary vertex of A inside/near B, or vice versa
    if point_in_or_near_region(a.centroid, b, pad) || point_in_or_near_region(b.centroid, a, pad) {
        return true;
    }
    let step_a = (a.outer.len() / 24).max(1);
    for &p in a.outer.iter().step_by(step_a) {
        if point_in_or_near_region(p, b, pad) {
            return true;
        }
    }
    let step_b = (b.outer.len() / 24).max(1);
    for &p in b.outer.iter().step_by(step_b) {
        if point_in_or_near_region(p, a, pad) {
            return true;
        }
    }

    // Check segment-segment intersection for crossing narrow ribs
    for i in 0..a.outer.len() {
        let a0 = a.outer[i];
        let a1 = a.outer[(i + 1) % a.outer.len()];
        for j in 0..b.outer.len() {
            let b0 = b.outer[j];
            let b1 = b.outer[(j + 1) % b.outer.len()];
            if segments_intersect_2d(a0, a1, b0, b1) {
                return true;
            }
        }
    }
    false
}

fn point_in_or_near_region(p: [f32; 2], r: &SliceRegion, tol: f32) -> bool {
    if p[0] < r.min_xy[0] - tol
        || p[0] > r.max_xy[0] + tol
        || p[1] < r.min_xy[1] - tol
        || p[1] > r.max_xy[1] + tol
    {
        return false;
    }
    if point_in_polygon_2d(p, &r.outer) {
        return true;
    }
    let tol_sq = tol * tol;
    let n = r.outer.len();
    for i in 0..n {
        if point_seg_dist_sq_2d(p, r.outer[i], r.outer[(i + 1) % n]) <= tol_sq {
            return true;
        }
    }
    false
}

fn point_in_polygon_2d(p: [f32; 2], poly: &[[f32; 2]]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let intersects = ((pi[1] > p[1]) != (pj[1] > p[1]))
            && (p[0] < (pj[0] - pi[0]) * (p[1] - pi[1]) / (pj[1] - pi[1]) + pi[0]);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_seg_dist_sq_2d(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let apx = p[0] - a[0];
    let apy = p[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-10 {
        return apx * apx + apy * apy;
    }
    let t = ((apx * abx + apy * aby) / len_sq).clamp(0.0, 1.0);
    let dx = apx - abx * t;
    let dy = apy - aby * t;
    dx * dx + dy * dy
}

fn segments_intersect_2d(a: [f32; 2], b: [f32; 2], c: [f32; 2], d: [f32; 2]) -> bool {
    let orient = |p: [f32; 2], q: [f32; 2], r: [f32; 2]| -> f32 {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    (o1 * o2 < 0.0) && (o3 * o4 < 0.0)
}
