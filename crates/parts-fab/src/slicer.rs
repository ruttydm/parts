use crate::plate::PlatePlacement;
use parts_geom::{FaceMeta, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlicedSegment {
    pub a: [f32; 2],
    pub b: [f32; 2],
    pub face_id: u32,
    pub face_path: String,
    pub is_cylinder: bool,
    pub overhang_deg: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AnalyticArcCircle {
    pub center: [f32; 2],
    pub radius: f32,
    pub face_path: String,
    pub is_hole: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlicedLoop {
    pub points: Vec<[f32; 2]>,
    pub face_paths: Vec<String>,
    pub is_hole: bool,
    pub analytic_circle: Option<AnalyticArcCircle>,
    pub overhang_count: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlicedPartLayer {
    pub part_id: u32,
    pub part_name: String,
    pub plate_index: usize,
    pub layer_index: usize,
    pub z_mm: f32,
    pub loops: Vec<SlicedLoop>,
    pub overhang_segments: Vec<([f32; 2], [f32; 2])>,
}

/// Precomputed face lookup table for fast per-layer B-rep slicing.
pub struct FaceLookup<'a> {
    by_id: HashMap<u32, &'a FaceMeta>,
}

impl<'a> FaceLookup<'a> {
    pub fn from_mesh(mesh: &'a SceneMesh) -> Self {
        let mut by_id = HashMap::with_capacity(mesh.faces.len());
        for f in &mesh.faces {
            by_id.insert(f.face_id, f);
        }
        Self { by_id }
    }

    #[inline]
    pub fn get(&self, face_id: u32) -> Option<&'a FaceMeta> {
        self.by_id.get(&face_id).copied()
    }
}

/// Pre-grouped triangles per part so multi-layer slicing avoids scanning unrelated parts.
pub struct PartTriangles {
    pub part_id: u32,
    pub z_min: f32,
    pub z_max: f32,
    pub tris: Vec<SliceTri>,
}

#[derive(Debug, Clone, Copy)]
pub struct SliceTri {
    pub p: [Vec3; 3],
    pub z_min: f32,
    pub z_max: f32,
    pub normal_xy: [f32; 2],
    pub face_id: u32,
    pub overhang_deg: f32,
}

pub fn extract_part_triangles(mesh: &SceneMesh) -> HashMap<u32, PartTriangles> {
    let mut map: HashMap<u32, PartTriangles> = HashMap::new();
    for part in &mesh.parts {
        map.insert(
            part.part_id,
            PartTriangles {
                part_id: part.part_id,
                z_min: if part.bounds.is_valid() {
                    part.bounds.min.z
                } else {
                    0.0
                },
                z_max: if part.bounds.is_valid() {
                    part.bounds.max.z
                } else {
                    0.0
                },
                tris: Vec::new(),
            },
        );
    }

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(v1.pos);
        let p2 = Vec3::from_array(v2.pos);
        let z_min = p0.z.min(p1.z).min(p2.z);
        let z_max = p0.z.max(p1.z).max(p2.z);
        if (z_max - z_min) < 1e-6 {
            continue; // horizontal triangle cannot cross a mid-layer slice plane
        }
        let n = p1.sub(p0).cross(p2.sub(p0));
        let ov = v0.overhang_deg.max(v1.overhang_deg).max(v2.overhang_deg);
        if let Some(pt) = map.get_mut(&v0.part_id) {
            pt.tris.push(SliceTri {
                p: [p0, p1, p2],
                z_min,
                z_max,
                normal_xy: [n.x, n.y],
                face_id: v0.face_id,
                overhang_deg: ov,
            });
        }
    }

    map
}

/// Slice a single placed printed part at bed height `z_bed_mm` (grounded so part `z_min -> 0`)
/// and shift all resulting loops into plate coordinates using `placement.offset_xy`.
pub fn slice_placed_part_at_z(
    part_tris: &PartTriangles,
    faces: &FaceLookup<'_>,
    placement: &PlatePlacement,
    layer_index: usize,
    z_bed_mm: f32,
) -> SlicedPartLayer {
    // Mid-layer tiny irrational perturbation avoids landing cleanly on horizontal seam edges
    let z_world = part_tris.z_min + z_bed_mm + 1.37e-4;
    let ox = placement.offset_xy[0];
    let oy = placement.offset_xy[1];

    let mut segs: Vec<SlicedSegment> = Vec::new();
    let mut overhang_segments: Vec<([f32; 2], [f32; 2])> = Vec::new();

    if z_world <= part_tris.z_max && z_world >= part_tris.z_min {
        for tri in &part_tris.tris {
            if z_world < tri.z_min || z_world > tri.z_max {
                continue;
            }
            let d = [
                tri.p[0].z - z_world,
                tri.p[1].z - z_world,
                tri.p[2].z - z_world,
            ];
            let above = [d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0];
            if (above[0] && above[1] && above[2]) || (!above[0] && !above[1] && !above[2]) {
                continue;
            }

            let mut hits = [[0.0_f32; 2]; 2];
            let mut h_count = 0usize;
            for (ia, ib) in [(0, 1), (1, 2), (2, 0)] {
                if above[ia] != above[ib] && h_count < 2 {
                    let denom = d[ia] - d[ib];
                    if denom.abs() > 1e-9 {
                        let t = (d[ia] / denom).clamp(0.0, 1.0);
                        let x = tri.p[ia].x + (tri.p[ib].x - tri.p[ia].x) * t + ox;
                        let y = tri.p[ia].y + (tri.p[ib].y - tri.p[ia].y) * t + oy;
                        hits[h_count] = [x, y];
                        h_count += 1;
                    }
                }
            }

            if h_count != 2 {
                continue;
            }
            let mut a = hits[0];
            let mut b = hits[1];
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            if dx * dx + dy * dy < 1e-8 {
                continue;
            }

            // Orient segment so solid interior lies on the LEFT: tangent aligns with Z × N = (-Ny, Nx)
            let dot_tangent = dx * (-tri.normal_xy[1]) + dy * tri.normal_xy[0];
            if dot_tangent < 0.0 {
                std::mem::swap(&mut a, &mut b);
            }

            let fm = faces.get(tri.face_id);
            let face_path = fm
                .map(|f| f.path.clone())
                .unwrap_or_else(|| format!("face#{}", tri.face_id));
            let is_cylinder = fm.is_some_and(
                |f| matches!(f.kind, SurfaceKind::Cylinder { axis, .. } if axis.z.abs() > 0.95),
            );

            if tri.overhang_deg > 48.0 {
                overhang_segments.push((a, b));
            }

            segs.push(SlicedSegment {
                a,
                b,
                face_id: tri.face_id,
                face_path,
                is_cylinder,
                overhang_deg: tri.overhang_deg,
            });
        }
    }

    let loops = chain_and_classify_loops(&segs, faces);

    SlicedPartLayer {
        part_id: placement.part_id,
        part_name: placement.part_name.clone(),
        plate_index: placement.plate_index,
        layer_index,
        z_mm: z_bed_mm,
        loops,
        overhang_segments,
    }
}

/// Fast overhang-only slice at `z_bed_mm` (skips loop chaining and non-overhang triangles)
/// for sub-5ms live Grid/Tree support preview in `slice_layer_preview`.
pub fn slice_overhang_segments_at_z(
    part_tris: &PartTriangles,
    placement: &PlatePlacement,
    z_bed_mm: f32,
) -> Vec<([f32; 2], [f32; 2])> {
    let z_world = part_tris.z_min + z_bed_mm + 1.37e-4;
    if z_world > part_tris.z_max || z_world < part_tris.z_min {
        return Vec::new();
    }
    let ox = placement.offset_xy[0];
    let oy = placement.offset_xy[1];
    let mut out = Vec::new();

    for tri in &part_tris.tris {
        if tri.overhang_deg <= 48.0 || z_world < tri.z_min || z_world > tri.z_max {
            continue;
        }
        let d = [
            tri.p[0].z - z_world,
            tri.p[1].z - z_world,
            tri.p[2].z - z_world,
        ];
        let above = [d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0];
        if (above[0] && above[1] && above[2]) || (!above[0] && !above[1] && !above[2]) {
            continue;
        }
        let mut hits = [[0.0_f32; 2]; 2];
        let mut h_count = 0usize;
        for (ia, ib) in [(0, 1), (1, 2), (2, 0)] {
            if above[ia] != above[ib] && h_count < 2 {
                let denom = d[ia] - d[ib];
                if denom.abs() > 1e-9 {
                    let t = (d[ia] / denom).clamp(0.0, 1.0);
                    hits[h_count] = [
                        tri.p[ia].x + (tri.p[ib].x - tri.p[ia].x) * t + ox,
                        tri.p[ia].y + (tri.p[ib].y - tri.p[ia].y) * t + oy,
                    ];
                    h_count += 1;
                }
            }
        }
        if h_count == 2 {
            let mut a = hits[0];
            let mut b = hits[1];
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            if dx * dx + dy * dy >= 1e-8 {
                let dot_tangent = dx * (-tri.normal_xy[1]) + dy * tri.normal_xy[0];
                if dot_tangent < 0.0 {
                    std::mem::swap(&mut a, &mut b);
                }
                out.push((a, b));
            }
        }
    }
    out
}

#[derive(Debug, Clone)]
struct RawLoop {
    points: Vec<[f32; 2]>,
    face_ids: Vec<u32>,
    face_paths: Vec<String>,
    overhang_count: usize,
}

fn quant_pt(p: [f32; 2]) -> (i64, i64) {
    (
        (p[0] as f64 * 1000.0).round() as i64,
        (p[1] as f64 * 1000.0).round() as i64,
    )
}

fn dist2(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    dx * dx + dy * dy
}

fn chain_and_classify_loops(segs: &[SlicedSegment], faces: &FaceLookup<'_>) -> Vec<SlicedLoop> {
    if segs.is_empty() {
        return Vec::new();
    }

    let mut start_map: HashMap<(i64, i64), Vec<usize>> = HashMap::with_capacity(segs.len());
    for (idx, s) in segs.iter().enumerate() {
        start_map.entry(quant_pt(s.a)).or_default().push(idx);
    }

    let mut used = vec![false; segs.len()];
    let mut raw_loops: Vec<RawLoop> = Vec::new();

    for seed in 0..segs.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let start_pt = segs[seed].a;
        let mut cur_pt = segs[seed].b;

        let mut points = vec![segs[seed].a];
        let mut face_ids = vec![segs[seed].face_id];
        let mut face_paths = vec![segs[seed].face_path.clone()];
        let mut overhang_count = usize::from(segs[seed].overhang_deg > 48.0);

        let max_steps = segs.len() + 1;
        for _ in 0..max_steps {
            if points.len() >= 3 && dist2(cur_pt, start_pt) < 1e-4 {
                break;
            }

            let key = quant_pt(cur_pt);
            let mut next_choice: Option<(usize, bool)> = None;

            if let Some(cands) = start_map.get(&key) {
                // Prefer exact match with same face_id for clean continuation
                let last_fid = *face_ids.last().unwrap_or(&0);
                let mut best_d = f32::INFINITY;
                for &ci in cands {
                    if used[ci] {
                        continue;
                    }
                    let d = dist2(cur_pt, segs[ci].a)
                        + if segs[ci].face_id == last_fid {
                            0.0
                        } else {
                            1e-6
                        };
                    if d < best_d {
                        best_d = d;
                        next_choice = Some((ci, false));
                    }
                }
            }

            // Fallback: check immediate 3x3 quantized neighbor buckets (1 µm boundary crossings)
            if next_choice.is_none() {
                let mut best_d = 0.05 * 0.05;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        if let Some(cands) = start_map.get(&(key.0 + dx, key.1 + dy)) {
                            for &ci in cands {
                                if used[ci] {
                                    continue;
                                }
                                let d = dist2(cur_pt, segs[ci].a);
                                if d < best_d {
                                    best_d = d;
                                    next_choice = Some((ci, false));
                                }
                            }
                        }
                    }
                }
            }

            // Broad tolerance fallback if mesh seam had tiny numerical gap
            if next_choice.is_none() {
                let mut best_d = 0.08 * 0.08;
                for (ci, s) in segs.iter().enumerate() {
                    if used[ci] {
                        continue;
                    }
                    let da = dist2(cur_pt, s.a);
                    if da < best_d {
                        best_d = da;
                        next_choice = Some((ci, false));
                    }
                    let db = dist2(cur_pt, s.b);
                    if db < best_d {
                        best_d = db;
                        next_choice = Some((ci, true));
                    }
                }
            }

            let Some((ni, reversed)) = next_choice else {
                break;
            };
            used[ni] = true;
            let seg = &segs[ni];
            let (pa, pb) = if reversed {
                (seg.b, seg.a)
            } else {
                (seg.a, seg.b)
            };
            if dist2(pa, *points.last().unwrap()) > 1e-8 {
                points.push(pa);
                face_ids.push(seg.face_id);
                face_paths.push(seg.face_path.clone());
            }
            if seg.overhang_deg > 48.0 {
                overhang_count += 1;
            }
            cur_pt = pb;
        }

        if points.len() >= 3 && dist2(cur_pt, start_pt) < 0.25 {
            let (clean_pts, clean_fids, clean_paths) =
                dedup_loop_points(&points, &face_ids, &face_paths);
            if clean_pts.len() >= 3 && signed_area_2d(&clean_pts).abs() > 1e-4 {
                raw_loops.push(RawLoop {
                    points: clean_pts,
                    face_ids: clean_fids,
                    face_paths: clean_paths,
                    overhang_count,
                });
            }
        }
    }

    if raw_loops.is_empty() {
        return Vec::new();
    }

    // Determine exact hole nesting depth via point-in-polygon even-odd containment.
    // Even nesting depth (0, 2, ...) = solid outer boundary (CCW);
    // Odd nesting depth (1, 3, ...) = interior cavity / bore hole (CW).
    let n_loops = raw_loops.len();
    let areas: Vec<f32> = raw_loops
        .iter()
        .map(|l| signed_area_2d(&l.points))
        .collect();
    let mut is_hole_flags = vec![false; n_loops];

    for i in 0..n_loops {
        let probe = interior_probe_point(&raw_loops[i].points);
        let mut depth = 0usize;
        for j in 0..n_loops {
            if i == j {
                continue;
            }
            if areas[j].abs() > areas[i].abs() + 1e-4
                && point_in_polygon(probe, &raw_loops[j].points)
            {
                depth += 1;
            }
        }
        is_hole_flags[i] = depth % 2 == 1;
    }

    let mut out = Vec::with_capacity(n_loops);
    for (idx, mut rl) in raw_loops.into_iter().enumerate() {
        let is_hole = is_hole_flags[idx];
        let area = signed_area_2d(&rl.points);
        let want_ccw = !is_hole;
        if (want_ccw && area < 0.0) || (!want_ccw && area > 0.0) {
            reverse_loop_with_faces(&mut rl.points, &mut rl.face_ids, &mut rl.face_paths);
        }

        let analytic_circle =
            recover_analytic_circle(&rl.points, &rl.face_ids, &rl.face_paths, faces, is_hole);

        out.push(SlicedLoop {
            points: rl.points,
            face_paths: rl.face_paths,
            is_hole,
            analytic_circle,
            overhang_count: rl.overhang_count,
        });
    }

    out
}

fn dedup_loop_points(
    pts: &[[f32; 2]],
    fids: &[u32],
    paths: &[String],
) -> (Vec<[f32; 2]>, Vec<u32>, Vec<String>) {
    let mut out_pts = Vec::with_capacity(pts.len());
    let mut out_fids = Vec::with_capacity(fids.len());
    let mut out_paths = Vec::with_capacity(paths.len());

    for i in 0..pts.len() {
        if let Some(&prev) = out_pts.last()
            && dist2(prev, pts[i]) < 1e-6
        {
            continue;
        }
        out_pts.push(pts[i]);
        out_fids.push(fids[i]);
        out_paths.push(paths[i].clone());
    }
    while out_pts.len() >= 2 && dist2(*out_pts.first().unwrap(), *out_pts.last().unwrap()) < 1e-6 {
        out_pts.pop();
        out_fids.pop();
        out_paths.pop();
    }

    // Collapse collinear intermediate vertices (e.g. quad diagonal intersections along vertical walls
    // and cylinder facets) ONLY when incoming and outgoing edges belong to the exact same face_id!
    // This eliminates chord-midpoint bias on cylinders AND reduces G-code bloat on planar walls.
    if out_pts.len() >= 4 {
        let mut simp_pts = Vec::with_capacity(out_pts.len());
        let mut simp_fids = Vec::with_capacity(out_fids.len());
        let mut simp_paths = Vec::with_capacity(out_paths.len());
        let n = out_pts.len();
        for i in 0..n {
            let prev_i = (i + n - 1) % n;
            let next_i = (i + 1) % n;
            if out_fids[prev_i] == out_fids[i] {
                let a = out_pts[prev_i];
                let b = out_pts[i];
                let c = out_pts[next_i];
                let v0x = b[0] as f64 - a[0] as f64;
                let v0y = b[1] as f64 - a[1] as f64;
                let v1x = c[0] as f64 - b[0] as f64;
                let v1y = c[1] as f64 - b[1] as f64;
                let l0 = v0x.hypot(v0y);
                let l1 = v1x.hypot(v1y);
                if l0 > 1e-9 && l1 > 1e-9 {
                    let sin_a = (v0x * v1y - v0y * v1x).abs() / (l0 * l1);
                    let cos_a = (v0x * v1x + v0y * v1y) / (l0 * l1);
                    if sin_a < 1e-3 && cos_a > 0.999 {
                        continue;
                    }
                }
            }
            simp_pts.push(out_pts[i]);
            simp_fids.push(out_fids[i]);
            simp_paths.push(out_paths[i].clone());
        }
        if simp_pts.len() >= 3 {
            return (simp_pts, simp_fids, simp_paths);
        }
    }

    (out_pts, out_fids, out_paths)
}

fn reverse_loop_with_faces(pts: &mut [[f32; 2]], fids: &mut [u32], paths: &mut [String]) {
    let n = pts.len();
    if n < 2 {
        return;
    }
    pts.reverse();
    let old_fids = fids.to_vec();
    let old_paths = paths.to_vec();
    for k in 0..n {
        let src = (2 * n - 2 - k) % n;
        fids[k] = old_fids[src];
        paths[k] = old_paths[src].clone();
    }
}

/// Recover an exact analytic circle (`center`, `radius`) from B-rep vertical cylinder face metadata
/// using a numerically conditioned Kåsa algebraic circle fit in `f64` cross-checked against
/// `SurfaceKind::Cylinder { radius, axis }`.
fn recover_analytic_circle(
    pts: &[[f32; 2]],
    fids: &[u32],
    paths: &[String],
    faces: &FaceLookup<'_>,
    is_hole: bool,
) -> Option<AnalyticArcCircle> {
    if pts.len() < 8 {
        return None;
    }

    // Find dominant vertical cylinder face_id along this loop
    let mut counts: HashMap<u32, usize> = HashMap::new();
    for &fid in fids {
        *counts.entry(fid).or_insert(0) += 1;
    }
    let (&dom_fid, &dom_count) = counts.iter().max_by_key(|(_, c)| *c)?;
    if (dom_count as f32) < (fids.len() as f32) * 0.85 {
        return None;
    }

    let fm = faces.get(dom_fid)?;
    let SurfaceKind::Cylinder {
        radius: meta_r,
        axis,
    } = fm.kind
    else {
        return None;
    };
    if axis.z.abs() <= 0.95 {
        return None;
    }

    // Conditioned Kåsa circle fit in f64 (handles non-uniform angular spacing cleanly!)
    let (cx, cy, r_fit, max_err) = fit_circle_kasa_f64(pts)?;
    if r_fit < 0.25 || max_err > (0.03_f64).max(0.015 * r_fit) {
        return None;
    }

    // Snap to exact B-rep analytic cylinder radius when matching the primary bore/boss wall
    // (while still accurately capturing counterbore steps sharing the same face_id!).
    let radius = if (r_fit as f32 - meta_r).abs() < 0.06 {
        meta_r
    } else {
        r_fit as f32
    };

    let face_path = paths
        .iter()
        .zip(fids.iter())
        .find(|(_, fid)| **fid == dom_fid)
        .map(|(p, _)| p.clone())
        .unwrap_or_else(|| fm.path.clone());

    Some(AnalyticArcCircle {
        center: [cx as f32, cy as f32],
        radius,
        face_path,
        is_hole,
    })
}

fn fit_circle_kasa_f64(pts: &[[f32; 2]]) -> Option<(f64, f64, f64, f64)> {
    let n = pts.len() as f64;
    if pts.len() < 4 {
        return None;
    }
    let mut mx = 0.0_f64;
    let mut my = 0.0_f64;
    for p in pts {
        mx += p[0] as f64;
        my += p[1] as f64;
    }
    mx /= n;
    my /= n;

    let mut suu = 0.0_f64;
    let mut suv = 0.0_f64;
    let mut svv = 0.0_f64;
    let mut suw = 0.0_f64;
    let mut svw = 0.0_f64;
    let mut sw = 0.0_f64;

    for p in pts {
        let u = p[0] as f64 - mx;
        let v = p[1] as f64 - my;
        let w = u * u + v * v;
        suu += u * u;
        suv += u * v;
        svv += v * v;
        suw += u * w;
        svw += v * w;
        sw += w;
    }

    // Since sum(u) = 0 and sum(v) = 0, the 3x3 normal equations decouple into 2x2 + C = sw / n!
    let det = suu * svv - suv * suv;
    if det.abs() < 1e-12 {
        return None;
    }
    let a = (svv * suw - suv * svw) / det;
    let b = (suu * svw - suv * suw) / det;
    let c = sw / n;

    let uc = 0.5 * a;
    let vc = 0.5 * b;
    let r2 = uc * uc + vc * vc + c;
    if r2 <= 1e-12 {
        return None;
    }
    let r = r2.sqrt();
    let cx = mx + uc;
    let cy = my + vc;

    let mut max_err = 0.0_f64;
    for p in pts {
        let d = (p[0] as f64 - cx).hypot(p[1] as f64 - cy);
        max_err = max_err.max((d - r).abs());
    }

    Some((cx, cy, r, max_err))
}

// ============================================================================
// 2D Geometry & Polygon Offset Helpers Shared by Infill & Toolpath Modules
// ============================================================================

pub fn signed_area_2d(pts: &[[f32; 2]]) -> f32 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f64;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        sum += (a[0] as f64) * (b[1] as f64) - (b[0] as f64) * (a[1] as f64);
    }
    (0.5 * sum) as f32
}

pub fn loop_bounds(pts: &[[f32; 2]]) -> [f32; 4] {
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for p in pts {
        min_x = min_x.min(p[0]);
        min_y = min_y.min(p[1]);
        max_x = max_x.max(p[0]);
        max_y = max_y.max(p[1]);
    }
    [min_x, min_y, max_x, max_y]
}

fn interior_probe_point(pts: &[[f32; 2]]) -> [f32; 2] {
    let mut cx = 0.0_f64;
    let mut cy = 0.0_f64;
    for p in pts {
        cx += p[0] as f64;
        cy += p[1] as f64;
    }
    let n = pts.len().max(1) as f64;
    let c = [(cx / n) as f32, (cy / n) as f32];
    if point_in_polygon(c, pts) {
        return c;
    }
    // Fallback for concave shapes (e.g. C-clamp or hollow arch): pick a point slightly inside first edge
    let a = pts[0];
    let b = pts[1];
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy).max(1e-6);
    let sign = if signed_area_2d(pts) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let nx = -dy / len * sign;
    let ny = dx / len * sign;
    let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
    let candidate = [mid[0] + nx * 1e-2, mid[1] + ny * 1e-2];
    if point_in_polygon(candidate, pts) {
        candidate
    } else {
        pts[0]
    }
}

/// Ray-casting point-in-polygon test in `f64`.
pub fn point_in_polygon(p: [f32; 2], poly: &[[f32; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let px = p[0] as f64;
    let py = p[1] as f64;
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let xi = poly[i][0] as f64;
        let yi = poly[i][1] as f64;
        let xj = poly[j][0] as f64;
        let yj = poly[j][1] as f64;
        let intersect =
            ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi + 1e-30) + xi);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Even-odd solid containment across arbitrary nesting depth (outer wall -> cavity -> boss -> bore).
pub fn point_in_solid(p: [f32; 2], loops: &[SlicedLoop]) -> bool {
    let mut count = 0usize;
    for lp in loops {
        if point_in_polygon(p, &lp.points) {
            count += 1;
        }
    }
    count % 2 == 1
}

/// Minimum Euclidean distance from point `p` to any boundary segment of `loops`.
pub fn min_dist_to_loops(p: [f32; 2], loops: &[SlicedLoop]) -> f32 {
    let mut best_sq = f32::INFINITY;
    for lp in loops {
        let n = lp.points.len();
        for i in 0..n {
            let a = lp.points[i];
            let b = lp.points[(i + 1) % n];
            let d2 = point_to_segment_dist_sq(p, a, b);
            if d2 < best_sq {
                best_sq = d2;
            }
        }
    }
    best_sq.sqrt()
}

pub fn point_to_segment_dist_sq(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let apx = p[0] - a[0];
    let apy = p[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    if len_sq < 1e-12 {
        return apx * apx + apy * apy;
    }
    let t = ((apx * abx + apy * aby) / len_sq).clamp(0.0, 1.0);
    let cx = a[0] + t * abx - p[0];
    let cy = a[1] + t * aby - p[1];
    cx * cx + cy * cy
}

/// Offset a closed 2D loop into the solid interior by `inset_mm > 0`:
/// - For CCW outer contours, shifts INWARD along the left-hand edge normal.
/// - For CW hole contours, shifts OUTWARD (still left-hand edge normal, i.e., into the solid!).
///
/// Uses miter-clamped bisectors and validates area/orientation so degenerate collapsed loops return `None`.
pub fn offset_loop_into_solid(
    pts: &[[f32; 2]],
    face_paths: &[String],
    inset_mm: f32,
    is_hole: bool,
) -> Option<(Vec<[f32; 2]>, Vec<String>)> {
    let n = pts.len();
    if n < 3 {
        return None;
    }

    let orig_area = signed_area_2d(pts);
    let orig_bounds = loop_bounds(pts);
    let mut out_pts = Vec::with_capacity(n);
    let mut out_paths = Vec::with_capacity(n);

    // Since outer loops are CCW and hole loops are CW, the solid interior is ALWAYS on the LEFT
    // of every directed edge (a -> b): inward unit normal = (-dy, dx) / len!
    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];

        let e0 = [curr[0] - prev[0], curr[1] - prev[1]];
        let e1 = [next[0] - curr[0], next[1] - curr[1]];
        let l0 = e0[0].hypot(e0[1]);
        let l1 = e1[0].hypot(e1[1]);
        if l0 < 1e-5 || l1 < 1e-5 {
            continue;
        }
        let n0 = [-e0[1] / l0, e0[0] / l0];
        let n1 = [-e1[1] / l1, e1[0] / l1];

        let bx = n0[0] + n1[0];
        let by = n0[1] + n1[1];
        let blen = bx.hypot(by);

        let offset_vec = if blen < 1e-4 {
            [n0[0] * inset_mm, n0[1] * inset_mm]
        } else {
            let ux = bx / blen;
            let uy = by / blen;
            let denom = (ux * n0[0] + uy * n0[1]).clamp(0.45, 1.0); // miter clamp <= 2.22x
            let scale = inset_mm / denom;
            [ux * scale, uy * scale]
        };

        let np = [curr[0] + offset_vec[0], curr[1] + offset_vec[1]];
        out_pts.push(np);
        out_paths.push(
            face_paths
                .get(i)
                .cloned()
                .unwrap_or_else(|| "wall".to_string()),
        );
    }

    if out_pts.len() < 3 {
        return None;
    }

    let new_area = signed_area_2d(&out_pts);
    if new_area.abs() < 0.05 || (orig_area * new_area) <= 0.0 {
        return None;
    }

    if !is_hole {
        // Outer inset must shrink area and remain inside original outer AABB
        if new_area.abs() >= orig_area.abs() {
            return None;
        }
        let nb = loop_bounds(&out_pts);
        if nb[0] < orig_bounds[0] - 0.05
            || nb[1] < orig_bounds[1] - 0.05
            || nb[2] > orig_bounds[2] + 0.05
            || nb[3] > orig_bounds[3] + 0.05
        {
            return None;
        }
    } else if new_area.abs() <= orig_area.abs() * 0.99 {
        return None;
    }

    // Reject self-intersecting offsets on thin channels/ribs
    if has_self_intersection(&out_pts) {
        return None;
    }

    Some((out_pts, out_paths))
}

fn has_self_intersection(pts: &[[f32; 2]]) -> bool {
    let n = pts.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a1 = pts[i];
        let a2 = pts[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let b1 = pts[j];
            let b2 = pts[(j + 1) % n];
            if segments_strictly_cross(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    false
}

fn segments_strictly_cross(a1: [f32; 2], a2: [f32; 2], b1: [f32; 2], b2: [f32; 2]) -> bool {
    let min_ax = a1[0].min(a2[0]);
    let max_ax = a1[0].max(a2[0]);
    let min_bx = b1[0].min(b2[0]);
    let max_bx = b1[0].max(b2[0]);
    if max_ax < min_bx || max_bx < min_ax {
        return false;
    }
    let min_ay = a1[1].min(a2[1]);
    let max_ay = a1[1].max(a2[1]);
    let min_by = b1[1].min(b2[1]);
    let max_by = b1[1].max(b2[1]);
    if max_ay < min_by || max_by < min_ay {
        return false;
    }

    let cross = |o: [f32; 2], p: [f32; 2], q: [f32; 2]| -> f64 {
        (p[0] as f64 - o[0] as f64) * (q[1] as f64 - o[1] as f64)
            - (p[1] as f64 - o[1] as f64) * (q[0] as f64 - o[0] as f64)
    };
    let d1 = cross(a1, a2, b1);
    let d2 = cross(a1, a2, b2);
    let d3 = cross(b1, b2, a1);
    let d4 = cross(b1, b2, a2);
    ((d1 > 1e-7 && d2 < -1e-7) || (d1 < -1e-7 && d2 > 1e-7))
        && ((d3 > 1e-7 && d4 < -1e-7) || (d3 < -1e-7 && d4 > 1e-7))
}
