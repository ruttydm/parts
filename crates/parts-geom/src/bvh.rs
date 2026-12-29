use crate::{Aabb, DiffTag, FaceMeta, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Triangle primitive stored inside [`MeshBvh`].
#[derive(Debug, Clone, Copy)]
pub struct BvhTri {
    pub p0: Vec3,
    pub p1: Vec3,
    pub p2: Vec3,
    pub normal: Vec3,
    pub area: f32,
    pub centroid: Vec3,
    pub bounds: Aabb,
    pub part_id: u32,
    pub face_id: u32,
}

#[derive(Debug, Clone, Copy)]
struct BvhNode {
    bounds: Aabb,
    left: u32,  // child node index (interior) or start index into `order` (leaf)
    right: u32, // right child index (interior) or triangle count (leaf)
    is_leaf: bool,
}

/// Ray hit returned by [`MeshBvh::ray_cast`] / [`MeshBvh::ray_hits_all`].
#[derive(Debug, Clone, Copy)]
pub struct BvhRayHit {
    pub t: f32,
    pub point: Vec3,
    pub normal: Vec3,
    pub part_id: u32,
    pub face_id: u32,
    pub tri_idx: usize,
}

/// Axis-aligned bounding-box tree over scene or single-part triangles with iterative traversal.
#[derive(Debug, Clone)]
pub struct MeshBvh {
    tris: Vec<BvhTri>,
    order: Vec<usize>,
    nodes: Vec<BvhNode>,
}

impl MeshBvh {
    pub fn from_scene(mesh: &SceneMesh) -> Self {
        Self::build(collect_tris(mesh, None))
    }

    pub fn from_part(mesh: &SceneMesh, part_id: u32) -> Self {
        Self::build(collect_tris(mesh, Some(part_id)))
    }

    pub fn is_empty(&self) -> bool {
        self.tris.is_empty() || self.nodes.is_empty()
    }

    pub fn tri_count(&self) -> usize {
        self.tris.len()
    }

    pub fn bounds(&self) -> Aabb {
        self.nodes.first().map(|n| n.bounds).unwrap_or(Aabb::EMPTY)
    }

    fn build(tris: Vec<BvhTri>) -> Self {
        let n = tris.len();
        if n == 0 {
            return Self {
                tris,
                order: Vec::new(),
                nodes: Vec::new(),
            };
        }
        let mut order: Vec<usize> = (0..n).collect();
        let mut nodes: Vec<BvhNode> = Vec::with_capacity(n * 2);
        build_node(&tris, &mut order, 0, n, &mut nodes);
        Self { tris, order, nodes }
    }

    /// Nearest ray-triangle intersection in `[t_min, t_max]` using iterative BVH traversal.
    pub fn ray_cast(&self, origin: Vec3, dir: Vec3, t_min: f32, t_max: f32) -> Option<BvhRayHit> {
        if self.is_empty() {
            return None;
        }
        let dir = dir.normalize();
        let inv_dir = Vec3::new(inv_safe(dir.x), inv_safe(dir.y), inv_safe(dir.z));
        let mut best_t = t_max;
        let mut best: Option<BvhRayHit> = None;

        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let node = self.nodes[ni];
            if !ray_aabb_hit(origin, inv_dir, node.bounds, t_min, best_t) {
                continue;
            }
            if node.is_leaf {
                let start = node.left as usize;
                let count = node.right as usize;
                for &ti in &self.order[start..start + count] {
                    let tri = &self.tris[ti];
                    if let Some(t) = moller_trumbore(origin, dir, tri.p0, tri.p1, tri.p2)
                        && t >= t_min
                        && t < best_t
                    {
                        best_t = t;
                        best = Some(BvhRayHit {
                            t,
                            point: origin.add(dir.scale(t)),
                            normal: tri.normal,
                            part_id: tri.part_id,
                            face_id: tri.face_id,
                            tri_idx: ti,
                        });
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left as usize;
                stack[sp + 1] = node.right as usize;
                sp += 2;
            }
        }

        best
    }

    /// Collect all ray-triangle hits in `[t_min, t_max]`.
    pub fn ray_hits_all(&self, origin: Vec3, dir: Vec3, t_min: f32, t_max: f32) -> Vec<BvhRayHit> {
        let mut hits = Vec::new();
        if self.is_empty() {
            return hits;
        }
        let dir = dir.normalize();
        let inv_dir = Vec3::new(inv_safe(dir.x), inv_safe(dir.y), inv_safe(dir.z));

        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let node = self.nodes[ni];
            if !ray_aabb_hit(origin, inv_dir, node.bounds, t_min, t_max) {
                continue;
            }
            if node.is_leaf {
                let start = node.left as usize;
                let count = node.right as usize;
                for &ti in &self.order[start..start + count] {
                    let tri = &self.tris[ti];
                    if let Some(t) = moller_trumbore(origin, dir, tri.p0, tri.p1, tri.p2)
                        && t >= t_min
                        && t <= t_max
                    {
                        hits.push(BvhRayHit {
                            t,
                            point: origin.add(dir.scale(t)),
                            normal: tri.normal,
                            part_id: tri.part_id,
                            face_id: tri.face_id,
                            tri_idx: ti,
                        });
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left as usize;
                stack[sp + 1] = node.right as usize;
                sp += 2;
            }
        }
        hits
    }

    /// Return indices of all triangles whose AABBs overlap `query`.
    pub fn query_aabb(&self, query: Aabb) -> Vec<usize> {
        let mut out = Vec::new();
        if self.is_empty() || !query.is_valid() {
            return out;
        }
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;
        while sp > 0 {
            sp -= 1;
            let node = self.nodes[stack[sp]];
            if !node.bounds.intersects(&query) {
                continue;
            }
            if node.is_leaf {
                let start = node.left as usize;
                let count = node.right as usize;
                for &ti in &self.order[start..start + count] {
                    if self.tris[ti].bounds.intersects(&query) {
                        out.push(ti);
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left as usize;
                stack[sp + 1] = node.right as usize;
                sp += 2;
            }
        }
        out
    }

    /// Watertight solid point-in-volume parity check using an irrational-slope ray to avoid edge hits.
    pub fn point_inside(&self, point: Vec3) -> bool {
        if self.is_empty() {
            return false;
        }
        let b = self.bounds();
        if point.x < b.min.x
            || point.x > b.max.x
            || point.y < b.min.y
            || point.y > b.max.y
            || point.z < b.min.z
            || point.z > b.max.z
        {
            return false;
        }
        // Majority vote across 3 skewed rays eliminates rare vertex/edge grazing artifacts
        let dirs = [
            Vec3::new(0.813_733, 0.488_240, 0.315_493).normalize(),
            Vec3::new(-0.371_391, 0.784_465, 0.496_904).normalize(),
            Vec3::new(0.289_414, -0.434_121, 0.853_171).normalize(),
        ];
        let mut inside_votes = 0u32;
        for d in dirs {
            let mut hits = self.ray_hits_all(point, d, 1e-5, f32::INFINITY);
            hits.sort_by(|a, b| a.t.total_cmp(&b.t));
            // Deduplicate hits at nearly identical `t` (shared triangle edges)
            let mut distinct = 0usize;
            let mut last_t = -1.0f32;
            for h in hits {
                if (h.t - last_t).abs() > 1e-4 {
                    distinct += 1;
                    last_t = h.t;
                }
            }
            if distinct % 2 == 1 {
                inside_votes += 1;
            }
        }
        inside_votes >= 2
    }
}

// ============================================================================
// Broad + Narrow BVH Interference / Clash Detection
// ============================================================================

/// Detected volumetric interference between two distinct parts in an assembly.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClashHit {
    pub part_a: String,
    pub part_b: String,
    pub face_a: String,
    pub face_b: String,
    pub overlap_tris: usize,
    pub estimated_overlap_mm3: f32,
    pub point: Vec3,
}

/// Detect genuine volumetric interpenetration between distinct parts using dual-BVH broad-phase
/// AABB traversal + exact Möller triangle-triangle narrow-phase intersection with a `0.03 mm`
/// tangent tolerance so mating faces (e.g. bolt head seated on counterbore, bearing race in
/// clearance bore) do not false-positive.
pub fn check_part_interference(mesh: &SceneMesh) -> Vec<ClashHit> {
    const TANGENT_EPS: f32 = 0.03;

    let n_parts = mesh.parts.len();
    if n_parts < 2 {
        return Vec::new();
    }

    let face_paths: HashMap<u32, &str> = mesh
        .faces
        .iter()
        .map(|f| (f.face_id, f.path.as_str()))
        .collect();

    // Broad-phase: identify candidate part pairs with strictly overlapping AABBs (shrunk by TANGENT_EPS)
    let mut candidate_pairs = Vec::new();
    let mut needs_bvh = vec![false; n_parts];
    for i in 0..n_parts {
        for j in (i + 1)..n_parts {
            if aabb_overlaps_strict(&mesh.parts[i].bounds, &mesh.parts[j].bounds, TANGENT_EPS) {
                candidate_pairs.push((i, j));
                needs_bvh[i] = true;
                needs_bvh[j] = true;
            }
        }
    }
    if candidate_pairs.is_empty() {
        return Vec::new();
    }

    let bvhs: Vec<Option<MeshBvh>> = mesh
        .parts
        .iter()
        .enumerate()
        .map(|(idx, p)| needs_bvh[idx].then(|| MeshBvh::from_part(mesh, p.part_id)))
        .collect();

    let mut clashes = Vec::new();
    for (i, j) in candidate_pairs {
        let (Some(bvh_a), Some(bvh_b)) = (&bvhs[i], &bvhs[j]) else {
            continue;
        };
        if bvh_a.is_empty() || bvh_b.is_empty() {
            continue;
        }

        // Dual-BVH traversal collecting strict triangle-triangle crossing pairs
        let mut pair_stack = Vec::with_capacity(64);
        pair_stack.push((0usize, 0usize));

        let mut overlap_tris = 0usize;
        let mut sum_pt = Vec3::ZERO;
        let mut face_pair_counts: HashMap<(u32, u32), usize> = HashMap::new();
        let mut overlap_bounds = Aabb::EMPTY;

        while let Some((na_i, nb_i)) = pair_stack.pop() {
            let na = bvh_a.nodes[na_i];
            let nb = bvh_b.nodes[nb_i];
            if !aabb_overlaps_strict(&na.bounds, &nb.bounds, TANGENT_EPS) {
                continue;
            }
            if na.is_leaf && nb.is_leaf {
                let sa = na.left as usize;
                let ca = na.right as usize;
                let sb = nb.left as usize;
                let cb = nb.right as usize;
                for &tia in &bvh_a.order[sa..sa + ca] {
                    let ta = &bvh_a.tris[tia];
                    for &tib in &bvh_b.order[sb..sb + cb] {
                        let tb = &bvh_b.tris[tib];
                        if !aabb_overlaps_strict(&ta.bounds, &tb.bounds, TANGENT_EPS) {
                            continue;
                        }
                        if let Some(hit_pt) = tri_tri_intersect_strict(ta, tb, TANGENT_EPS) {
                            overlap_tris += 1;
                            sum_pt = sum_pt.add(hit_pt);
                            overlap_bounds.include_point(hit_pt);
                            *face_pair_counts
                                .entry((ta.face_id, tb.face_id))
                                .or_insert(0) += 1;
                        }
                    }
                }
            } else if nb.is_leaf
                || (!na.is_leaf && na.bounds.size().len_sq() >= nb.bounds.size().len_sq())
            {
                pair_stack.push((na.left as usize, nb_i));
                pair_stack.push((na.right as usize, nb_i));
            } else {
                pair_stack.push((na_i, nb.left as usize));
                pair_stack.push((na_i, nb.right as usize));
            }
        }

        // Also check complete containment (one part strictly inside another without boundary crossing)
        let inter_box = aabb_intersection(&mesh.parts[i].bounds, &mesh.parts[j].bounds);
        let mut est_vol = 0.0f32;
        if overlap_tris > 0 {
            est_vol = estimate_overlap_volume(bvh_a, bvh_b, inter_box, overlap_bounds);
            // If triangles strictly crossed across a thin sliver smaller than coarse voxel pitch,
            // assign a positive lower-bound volume proportional to the crossing triangle count
            if est_vol < 1e-4 {
                est_vol = (overlap_tris as f32) * 0.05;
            }
        } else if inter_box.is_valid() {
            let c = inter_box.center();
            if bvh_a.point_inside(c) && bvh_b.point_inside(c) {
                est_vol = estimate_overlap_volume(bvh_a, bvh_b, inter_box, inter_box);
                if est_vol > 0.05 {
                    overlap_tris = 1;
                    sum_pt = c;
                }
            }
        }

        if overlap_tris > 0 && est_vol > 1e-3 {
            let ((best_fa, best_fb), _) = face_pair_counts
                .into_iter()
                .max_by_key(|&(_, cnt)| cnt)
                .unwrap_or(((0, 0), 0));
            let face_a = face_paths
                .get(&best_fa)
                .copied()
                .unwrap_or(mesh.parts[i].name.as_str())
                .to_string();
            let face_b = face_paths
                .get(&best_fb)
                .copied()
                .unwrap_or(mesh.parts[j].name.as_str())
                .to_string();

            clashes.push(ClashHit {
                part_a: mesh.parts[i].name.clone(),
                part_b: mesh.parts[j].name.clone(),
                face_a,
                face_b,
                overlap_tris,
                estimated_overlap_mm3: est_vol,
                point: sum_pt.scale(1.0 / overlap_tris as f32),
            });
        }
    }

    clashes
}

// ============================================================================
// Geometric Minimum Wall Thickness Measurement (Inward Ray-Casting)
// ============================================================================

/// Measure the true geometric minimum wall thickness (mm) of `part_id` by casting inward rays
/// along `-face.normal` against the part's own [`MeshBvh`].
/// Returns `Some((min_wall_mm, thinnest_face_path))`.
pub fn measure_part_min_wall(mesh: &SceneMesh, part_id: u32) -> Option<(f32, String)> {
    let bvh = MeshBvh::from_part(mesh, part_id);
    if bvh.is_empty() {
        return None;
    }

    let face_paths: HashMap<u32, &str> = mesh
        .faces
        .iter()
        .filter(|f| f.part_id == part_id)
        .map(|f| (f.face_id, f.path.as_str()))
        .collect();

    // Group triangles by face_id and sample up to 16 largest triangles per face so tiny bevel
    // slivers and sharp corner fillets do not distort structural wall measurements.
    let mut face_tris: HashMap<u32, Vec<usize>> = HashMap::new();
    for (ti, tri) in bvh.tris.iter().enumerate() {
        if tri.area >= 0.08 {
            face_tris.entry(tri.face_id).or_default().push(ti);
        }
    }

    let mut global_min = f32::INFINITY;
    let mut global_face: Option<String> = None;

    for (fid, mut tris) in face_tris {
        tris.sort_by(|&a, &b| bvh.tris[b].area.total_cmp(&bvh.tris[a].area));
        let sample_count = tris.len().min(16);
        let mut face_samples: Vec<f32> = Vec::with_capacity(sample_count);

        for &ti in &tris[..sample_count] {
            let tri = &bvh.tris[ti];
            let inward = tri.normal.scale(-1.0);
            let origin = tri.centroid.add(inward.scale(0.02));
            if let Some(hit) = bvh.ray_cast(origin, inward, 0.05, 500.0) {
                // Require opposing wall (dot(hit.normal, tri.normal) < -0.25) so glancing side walls
                // near 90° edges are not miscounted as thin walls
                if hit.normal.dot(tri.normal) < -0.25 {
                    face_samples.push(hit.t + 0.02);
                }
            }
        }

        if !face_samples.is_empty() {
            face_samples.sort_by(|a, b| a.total_cmp(b));
            // Use the lower quartile / minimum robust sample on this face
            let idx = (face_samples.len() / 5).min(face_samples.len() - 1);
            let wall = face_samples[idx];
            if wall < global_min {
                global_min = wall;
                global_face = Some(
                    face_paths
                        .get(&fid)
                        .copied()
                        .unwrap_or("unknown")
                        .to_string(),
                );
            }
        }
    }

    if global_min.is_finite() {
        Some((global_min, global_face.unwrap_or_else(|| "unknown".into())))
    } else {
        None
    }
}

// ============================================================================
// 3D Spatial Diff & Bore Drift Engine
// ============================================================================

/// Diameter and/or center-axis shift measured on a cylindrical bore face between revisions.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoreDrift {
    pub face_path: String,
    pub old_diameter_mm: f32,
    pub new_diameter_mm: f32,
    pub center_shift_mm: f32,
}

/// Complete 3D geometric diff between `current` and `baseline` revisions.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpatialDiffReport {
    pub volumetric_iou: f32,
    pub volume_delta_mm3: f32,
    pub bbox_delta_mm: [f32; 3],
    pub added_faces: Vec<String>,
    pub removed_faces: Vec<String>,
    pub shifted_faces: Vec<String>,
    pub bore_drifts: Vec<BoreDrift>,
    pub diff_mesh: SceneMesh,
}

/// Compute volumetric IoU, bbox deltas, cylindrical bore drift, and per-face `DiffTag` coloring
/// (`Added` green, `Removed` red, `Shifted` amber) between `current` and `baseline`.
pub fn compute_spatial_diff(current: &SceneMesh, baseline: &SceneMesh) -> SpatialDiffReport {
    let cur_vol: f32 = current.parts.iter().map(|p| p.volume_mm3).sum();
    let base_vol: f32 = baseline.parts.iter().map(|p| p.volume_mm3).sum();
    let volume_delta_mm3 = cur_vol - base_vol;

    let cur_sz = current.bounds.size();
    let base_sz = baseline.bounds.size();
    let bbox_delta_mm = [
        cur_sz.x - base_sz.x,
        cur_sz.y - base_sz.y,
        cur_sz.z - base_sz.z,
    ];

    // 1. Volumetric IoU via BVH point-in-solid sampling across union bounding box
    let volumetric_iou = compute_volumetric_iou(current, baseline);

    // 2. Match faces (exact path first, then nearest compatible SurfaceKind + normal for external CAD)
    let mut base_by_path: HashMap<&str, usize> = HashMap::with_capacity(baseline.faces.len());
    for (idx, bf) in baseline.faces.iter().enumerate() {
        base_by_path.insert(bf.path.as_str(), idx);
    }

    let mut base_matched = vec![false; baseline.faces.len()];
    let mut cur_tags: HashMap<u32, DiffTag> = HashMap::with_capacity(current.faces.len());
    let mut added_faces = Vec::new();
    let mut removed_faces = Vec::new();
    let mut shifted_faces = Vec::new();
    let mut bore_drifts = Vec::new();

    for cf in &current.faces {
        let matched_idx = if let Some(&bi) = base_by_path.get(cf.path.as_str()) {
            Some(bi)
        } else {
            find_nearest_matching_face(cf, &baseline.faces, &base_matched)
        };

        let tag = if let Some(bi) = matched_idx {
            base_matched[bi] = true;
            let bf = &baseline.faces[bi];
            let shift = cf.centroid.sub(bf.centroid).len();
            let area_delta = cf.area_mm2 - bf.area_mm2;
            let area_ratio = area_delta / bf.area_mm2.max(1e-2);

            let mut radius_delta = 0.0f32;
            if let (
                SurfaceKind::Cylinder { radius: r_cur, .. },
                SurfaceKind::Cylinder { radius: r_old, .. },
            ) = (cf.kind, bf.kind)
            {
                radius_delta = r_cur - r_old;
                if (2.0 * radius_delta).abs() > 0.005 || shift > 0.05 {
                    bore_drifts.push(BoreDrift {
                        face_path: cf.path.clone(),
                        old_diameter_mm: 2.0 * r_old,
                        new_diameter_mm: 2.0 * r_cur,
                        center_shift_mm: shift,
                    });
                }
            }

            if shift > 0.05 {
                shifted_faces.push(cf.path.clone());
                DiffTag::Shifted
            } else if radius_delta > 0.01 || area_ratio > 0.02 {
                added_faces.push(cf.path.clone());
                DiffTag::Added
            } else if radius_delta < -0.01 || area_ratio < -0.02 {
                removed_faces.push(cf.path.clone());
                DiffTag::Removed
            } else {
                DiffTag::Unchanged
            }
        } else {
            added_faces.push(cf.path.clone());
            DiffTag::Added
        };

        cur_tags.insert(cf.face_id, tag);
    }

    for (bi, bf) in baseline.faces.iter().enumerate() {
        if !base_matched[bi] {
            removed_faces.push(bf.path.clone());
        }
    }

    // 3. Build tagged `diff_mesh`
    let mut diff_mesh = current.clone();
    for f in &mut diff_mesh.faces {
        if let Some(&tag) = cur_tags.get(&f.face_id) {
            f.diff = tag;
        }
    }
    for v in &mut diff_mesh.vertices {
        if let Some(&tag) = cur_tags.get(&v.face_id) {
            v.diff_tag = tag.as_f32();
        }
    }

    SpatialDiffReport {
        volumetric_iou,
        volume_delta_mm3,
        bbox_delta_mm,
        added_faces,
        removed_faces,
        shifted_faces,
        bore_drifts,
        diff_mesh,
    }
}

// ============================================================================
// Internal BVH & Intersection Math Helpers
// ============================================================================

fn collect_tris(mesh: &SceneMesh, filter_part: Option<u32>) -> Vec<BvhTri> {
    let mut tris = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if let Some(pid) = filter_part
            && v0.part_id != pid
        {
            continue;
        }
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
        let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let len = cross.len();
        if len < 1e-8 {
            continue;
        }
        let mut bounds = Aabb::EMPTY;
        bounds.include_point(p0);
        bounds.include_point(p1);
        bounds.include_point(p2);
        tris.push(BvhTri {
            p0,
            p1,
            p2,
            normal: cross.scale(1.0 / len),
            area: 0.5 * len,
            centroid: p0.add(p1).add(p2).scale(1.0 / 3.0),
            bounds,
            part_id: v0.part_id,
            face_id: v0.face_id,
        });
    }
    tris
}

fn build_node(
    tris: &[BvhTri],
    order: &mut [usize],
    start: usize,
    end: usize,
    nodes: &mut Vec<BvhNode>,
) -> u32 {
    let node_idx = nodes.len() as u32;
    let mut bounds = Aabb::EMPTY;
    let mut cent_bounds = Aabb::EMPTY;
    for &ti in &order[start..end] {
        bounds.include_aabb(tris[ti].bounds);
        cent_bounds.include_point(tris[ti].centroid);
    }

    let count = end - start;
    if count <= 4 {
        nodes.push(BvhNode {
            bounds,
            left: start as u32,
            right: count as u32,
            is_leaf: true,
        });
        return node_idx;
    }

    let sz = cent_bounds.size();
    let axis = if sz.x >= sz.y && sz.x >= sz.z {
        0
    } else if sz.y >= sz.z {
        1
    } else {
        2
    };

    let mid = start + count / 2;
    order[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
        let ca = tris[a].centroid.to_array()[axis];
        let cb = tris[b].centroid.to_array()[axis];
        ca.total_cmp(&cb)
    });

    nodes.push(BvhNode {
        bounds,
        left: 0,
        right: 0,
        is_leaf: false,
    });
    let left_child = build_node(tris, order, start, mid, nodes);
    let right_child = build_node(tris, order, mid, end, nodes);
    nodes[node_idx as usize].left = left_child;
    nodes[node_idx as usize].right = right_child;
    node_idx
}

#[inline]
fn inv_safe(v: f32) -> f32 {
    if v.abs() > 1e-12 {
        1.0 / v
    } else if v.is_sign_negative() {
        -1e12
    } else {
        1e12
    }
}

#[inline]
fn ray_aabb_hit(origin: Vec3, inv_dir: Vec3, b: Aabb, t_min: f32, t_max: f32) -> bool {
    let tx1 = (b.min.x - origin.x) * inv_dir.x;
    let tx2 = (b.max.x - origin.x) * inv_dir.x;
    let mut tmin = tx1.min(tx2).max(t_min);
    let mut tmax = tx1.max(tx2).min(t_max);

    let ty1 = (b.min.y - origin.y) * inv_dir.y;
    let ty2 = (b.max.y - origin.y) * inv_dir.y;
    tmin = tmin.max(ty1.min(ty2));
    tmax = tmax.min(ty1.max(ty2));

    let tz1 = (b.min.z - origin.z) * inv_dir.z;
    let tz2 = (b.max.z - origin.z) * inv_dir.z;
    tmin = tmin.max(tz1.min(tz2));
    tmax = tmax.min(tz1.max(tz2));

    tmax >= tmin
}

#[inline]
fn moller_trumbore(origin: Vec3, dir: Vec3, p0: Vec3, p1: Vec3, p2: Vec3) -> Option<f32> {
    let e1 = p1.sub(p0);
    let e2 = p2.sub(p0);
    let h = dir.cross(e2);
    let a = e1.dot(h);
    if a.abs() < 1e-8 {
        return None;
    }
    let f = 1.0 / a;
    let s = origin.sub(p0);
    let u = f * s.dot(h);
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = f * dir.dot(q);
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = f * e2.dot(q);
    if t.is_finite() { Some(t) } else { None }
}

fn aabb_overlaps_strict(a: &Aabb, b: &Aabb, eps: f32) -> bool {
    a.is_valid()
        && b.is_valid()
        && a.min.x + eps < b.max.x
        && a.max.x - eps > b.min.x
        && a.min.y + eps < b.max.y
        && a.max.y - eps > b.min.y
        && a.min.z + eps < b.max.z
        && a.max.z - eps > b.min.z
}

fn aabb_intersection(a: &Aabb, b: &Aabb) -> Aabb {
    Aabb {
        min: a.min.max(b.min),
        max: a.max.min(b.max),
    }
}

/// Exact Möller (1997) non-coplanar triangle-triangle crossing test with tangent-contact inset `eps`.
/// Returns `Some(intersection_midpoint)` strictly when triangles cross each other's interiors
/// beyond `eps`, preventing false positives on flush/tangent mating faces!
fn tri_tri_intersect_strict(ta: &BvhTri, tb: &BvhTri, eps: f32) -> Option<Vec3> {
    // 1. Signed distances of B's vertices to plane of A
    let db0 = tb.p0.sub(ta.p0).dot(ta.normal);
    let db1 = tb.p1.sub(ta.p0).dot(ta.normal);
    let db2 = tb.p2.sub(ta.p0).dot(ta.normal);

    // Require strict crossing of A's plane (reject coplanar & tangent contact within `eps`)
    if (db0 >= -eps && db1 >= -eps && db2 >= -eps) || (db0 <= eps && db1 <= eps && db2 <= eps) {
        return None;
    }

    // 2. Signed distances of A's vertices to plane of B
    let da0 = ta.p0.sub(tb.p0).dot(tb.normal);
    let da1 = ta.p1.sub(tb.p0).dot(tb.normal);
    let da2 = ta.p2.sub(tb.p0).dot(tb.normal);

    if (da0 >= -eps && da1 >= -eps && da2 >= -eps) || (da0 <= eps && da1 <= eps && da2 <= eps) {
        return None;
    }

    // 3. Intersection line direction L = n_a × n_b
    let line_dir = ta.normal.cross(tb.normal);
    let line_len = line_dir.len();
    if line_len < 1e-6 {
        return None;
    }
    let l_unit = line_dir.scale(1.0 / line_len);

    // Compute exact 3D intersection segments of each triangle with the other triangle's plane
    let seg_a = tri_plane_segment([ta.p0, ta.p1, ta.p2], [da0, da1, da2])?;
    let seg_b = tri_plane_segment([tb.p0, tb.p1, tb.p2], [db0, db1, db2])?;

    // Project both segments onto the shared line direction and check strict overlap > eps
    let a0 = seg_a.0.dot(l_unit);
    let a1 = seg_a.1.dot(l_unit);
    let (amin, amax) = if a0 <= a1 { (a0, a1) } else { (a1, a0) };

    let b0 = seg_b.0.dot(l_unit);
    let b1 = seg_b.1.dot(l_unit);
    let (bmin, bmax) = if b0 <= b1 { (b0, b1) } else { (b1, b0) };

    let ov_min = amin.max(bmin);
    let ov_max = amax.min(bmax);
    if ov_max - ov_min <= eps {
        return None;
    }

    // Reconstruct world-space midpoint of the overlapping segment
    let t_mid = 0.5 * (ov_min + ov_max);
    let a_len = (a1 - a0).abs();
    let frac = if a_len > 1e-6 {
        ((t_mid - a0) / (a1 - a0)).clamp(0.0, 1.0)
    } else {
        0.5
    };
    Some(seg_a.0.add(seg_a.1.sub(seg_a.0).scale(frac)))
}

fn tri_plane_segment(pts: [Vec3; 3], dists: [f32; 3]) -> Option<(Vec3, Vec3)> {
    let mut hits = Vec::with_capacity(2);
    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        let di = dists[i];
        let dj = dists[j];
        if (di > 0.0 && dj < 0.0) || (di < 0.0 && dj > 0.0) {
            let t = di / (di - dj);
            hits.push(pts[i].add(pts[j].sub(pts[i]).scale(t)));
        } else if di.abs() <= 1e-7 {
            hits.push(pts[i]);
        }
    }
    if hits.len() >= 2 {
        Some((hits[0], hits[1]))
    } else {
        None
    }
}

fn estimate_overlap_volume(
    bvh_a: &MeshBvh,
    bvh_b: &MeshBvh,
    inter_box: Aabb,
    hit_box: Aabb,
) -> f32 {
    let box_to_sample = if hit_box.is_valid() {
        let mut expanded = hit_box;
        let pad = Vec3::new(0.25, 0.25, 0.25);
        expanded.min = expanded.min.sub(pad).max(inter_box.min);
        expanded.max = expanded.max.add(pad).min(inter_box.max);
        if expanded.is_valid() {
            expanded
        } else {
            inter_box
        }
    } else {
        inter_box
    };

    if !box_to_sample.is_valid() {
        return 0.0;
    }
    let sz = box_to_sample.size();
    let box_vol = sz.x * sz.y * sz.z;
    if box_vol <= 1e-6 {
        return 0.0;
    }

    const N: usize = 10;
    let dx = sz.x / N as f32;
    let dy = sz.y / N as f32;
    let dz = sz.z / N as f32;
    let cell_vol = dx * dy * dz;
    let mut inside_cnt = 0usize;

    for ix in 0..N {
        let x = box_to_sample.min.x + (ix as f32 + 0.5) * dx;
        for iy in 0..N {
            let y = box_to_sample.min.y + (iy as f32 + 0.5) * dy;
            for iz in 0..N {
                let z = box_to_sample.min.z + (iz as f32 + 0.5) * dz;
                let p = Vec3::new(x, y, z);
                if bvh_a.point_inside(p) && bvh_b.point_inside(p) {
                    inside_cnt += 1;
                }
            }
        }
    }

    inside_cnt as f32 * cell_vol
}

fn compute_volumetric_iou(current: &SceneMesh, baseline: &SceneMesh) -> f32 {
    let mut union_box = Aabb::EMPTY;
    union_box.include_aabb(current.bounds);
    union_box.include_aabb(baseline.bounds);
    if !union_box.is_valid() {
        return 1.0;
    }

    let cur_bvhs: Vec<MeshBvh> = current
        .parts
        .iter()
        .map(|p| MeshBvh::from_part(current, p.part_id))
        .collect();
    let base_bvhs: Vec<MeshBvh> = baseline
        .parts
        .iter()
        .map(|p| MeshBvh::from_part(baseline, p.part_id))
        .collect();

    let sz = union_box.size();
    if sz.x < 1e-4 || sz.y < 1e-4 || sz.z < 1e-4 {
        return 1.0;
    }

    const N: usize = 20;
    let dx = sz.x / N as f32;
    let dy = sz.y / N as f32;
    let dz = sz.z / N as f32;
    let mut inter_cnt = 0usize;
    let mut union_cnt = 0usize;

    for ix in 0..N {
        let x = union_box.min.x + (ix as f32 + 0.5) * dx;
        for iy in 0..N {
            let y = union_box.min.y + (iy as f32 + 0.5) * dy;
            for iz in 0..N {
                let z = union_box.min.z + (iz as f32 + 0.5) * dz;
                let p = Vec3::new(x, y, z);
                let in_cur = cur_bvhs.iter().any(|b| b.point_inside(p));
                let in_base = base_bvhs.iter().any(|b| b.point_inside(p));
                if in_cur || in_base {
                    union_cnt += 1;
                    if in_cur && in_base {
                        inter_cnt += 1;
                    }
                }
            }
        }
    }

    if union_cnt == 0 {
        1.0
    } else {
        inter_cnt as f32 / union_cnt as f32
    }
}

fn find_nearest_matching_face(
    cf: &FaceMeta,
    base_faces: &[FaceMeta],
    matched: &[bool],
) -> Option<usize> {
    let mut best: Option<(usize, f32)> = None;
    for (idx, bf) in base_faces.iter().enumerate() {
        if matched[idx] {
            continue;
        }
        if !same_surface_discriminant(cf.kind, bf.kind) {
            continue;
        }
        if cf.normal.dot(bf.normal) < 0.85 {
            continue;
        }
        let d = cf.centroid.sub(bf.centroid).len();
        if d > 25.0 {
            continue;
        }
        if best.is_none_or(|(_, bd)| d < bd) {
            best = Some((idx, d));
        }
    }
    best.map(|(i, _)| i)
}

fn same_surface_discriminant(a: SurfaceKind, b: SurfaceKind) -> bool {
    matches!(
        (a, b),
        (SurfaceKind::Plane, SurfaceKind::Plane)
            | (SurfaceKind::Cylinder { .. }, SurfaceKind::Cylinder { .. })
            | (SurfaceKind::Cone, SurfaceKind::Cone)
            | (SurfaceKind::Sphere { .. }, SurfaceKind::Sphere { .. })
            | (SurfaceKind::Torus { .. }, SurfaceKind::Torus { .. })
            | (SurfaceKind::Freeform, SurfaceKind::Freeform)
    )
}
