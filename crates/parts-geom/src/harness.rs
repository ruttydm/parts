//! 3D obstacle-avoiding wire & cable harness router with rotation-minimizing Bishop-frame
//! swept tube geometry and exact Menger-curvature bend-radius verification (`#BEND!`, `#CLASH!`).

use crate::builder::SceneBuilder;
use crate::bvh::MeshBvh;
use crate::{Aabb, DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use std::f32::consts::TAU;

// ============================================================================
// Standard AWG Wire Gauge Table & Public Types
// ============================================================================

/// Electrical, mechanical, and cost properties of an insulated hookup wire gauge.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WireGauge {
    pub awg: u8,
    pub outer_diameter_mm: f32,
    pub conductor_diameter_mm: f32,
    pub min_bend_radius_mm: f32,
    pub resistance_ohm_per_m: f32,
    pub ampacity_a: f32,
    pub mass_g_per_m: f32,
    pub cost_eur_per_m: f32,
}

impl WireGauge {
    pub const AWG12: Self = Self {
        awg: 12,
        outer_diameter_mm: 3.30,
        conductor_diameter_mm: 2.05,
        min_bend_radius_mm: 13.20,
        resistance_ohm_per_m: 0.00521,
        ampacity_a: 25.0,
        mass_g_per_m: 35.0,
        cost_eur_per_m: 1.45,
    };
    pub const AWG14: Self = Self {
        awg: 14,
        outer_diameter_mm: 2.75,
        conductor_diameter_mm: 1.63,
        min_bend_radius_mm: 11.00,
        resistance_ohm_per_m: 0.00829,
        ampacity_a: 18.0,
        mass_g_per_m: 23.0,
        cost_eur_per_m: 1.05,
    };
    pub const AWG16: Self = Self {
        awg: 16,
        outer_diameter_mm: 2.30,
        conductor_diameter_mm: 1.29,
        min_bend_radius_mm: 9.20,
        resistance_ohm_per_m: 0.01317,
        ampacity_a: 13.0,
        mass_g_per_m: 15.2,
        cost_eur_per_m: 0.78,
    };
    pub const AWG18: Self = Self {
        awg: 18,
        outer_diameter_mm: 1.95,
        conductor_diameter_mm: 1.02,
        min_bend_radius_mm: 7.80,
        resistance_ohm_per_m: 0.02095,
        ampacity_a: 10.0,
        mass_g_per_m: 10.4,
        cost_eur_per_m: 0.56,
    };
    pub const AWG20: Self = Self {
        awg: 20,
        outer_diameter_mm: 1.65,
        conductor_diameter_mm: 0.81,
        min_bend_radius_mm: 6.60,
        resistance_ohm_per_m: 0.03331,
        ampacity_a: 7.5,
        mass_g_per_m: 7.0,
        cost_eur_per_m: 0.42,
    };
    pub const AWG22: Self = Self {
        awg: 22,
        outer_diameter_mm: 1.40,
        conductor_diameter_mm: 0.64,
        min_bend_radius_mm: 5.60,
        resistance_ohm_per_m: 0.05296,
        ampacity_a: 5.0,
        mass_g_per_m: 4.8,
        cost_eur_per_m: 0.32,
    };
    pub const AWG24: Self = Self {
        awg: 24,
        outer_diameter_mm: 1.20,
        conductor_diameter_mm: 0.51,
        min_bend_radius_mm: 4.80,
        resistance_ohm_per_m: 0.08422,
        ampacity_a: 3.5,
        mass_g_per_m: 3.3,
        cost_eur_per_m: 0.25,
    };
    pub const AWG26: Self = Self {
        awg: 26,
        outer_diameter_mm: 1.05,
        conductor_diameter_mm: 0.40,
        min_bend_radius_mm: 4.20,
        resistance_ohm_per_m: 0.13390,
        ampacity_a: 2.2,
        mass_g_per_m: 2.3,
        cost_eur_per_m: 0.20,
    };

    pub const STANDARD_TABLE: [Self; 8] = [
        Self::AWG12,
        Self::AWG14,
        Self::AWG16,
        Self::AWG18,
        Self::AWG20,
        Self::AWG22,
        Self::AWG24,
        Self::AWG26,
    ];

    /// Look up an exact standard gauge (`12, 14, 16, 18, 20, 22, 24, 26`).
    pub fn from_awg(awg: u8) -> Option<Self> {
        Self::STANDARD_TABLE.iter().copied().find(|g| g.awg == awg)
    }

    /// Look up the nearest standard AWG gauge in the table.
    pub fn lookup_or_nearest(awg: u8) -> Self {
        Self::STANDARD_TABLE
            .iter()
            .copied()
            .min_by_key(|g| g.awg.abs_diff(awg))
            .unwrap_or(Self::AWG20)
    }
}

/// Specification for a single routed wire in a cable harness.
///
/// Tangent convention:
/// - `start_tangent` points along the wire direction LEAVING `start`.
/// - `end_tangent` points along the wire direction ARRIVING at `end` (so the straight entry
///   lead point just before `end` lies at `end - end_tangent * lead_len`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WireSpec {
    pub name: String,
    pub from_label: String,
    pub to_label: String,
    pub start: Vec3,
    pub start_tangent: Vec3,
    pub end: Vec3,
    pub end_tangent: Vec3,
    pub awg: u8,
    pub min_bend_radius_mm: f32,
    pub color_rgb: [f32; 3],
    pub connector_start: Option<String>,
    pub connector_end: Option<String>,
}

/// Complete routed wire geometry, curvature/clearance verification, and cost/mass data.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoutedWire {
    pub spec: WireSpec,
    pub waypoints: Vec<Vec3>,
    pub spline_points: Vec<Vec3>,
    pub cut_length_mm: f32,
    pub min_achieved_bend_radius_mm: f32,
    pub bend_ok: bool,
    pub clearance_ok: bool,
    pub min_obstacle_clearance_mm: f32,
    pub mass_g: f32,
    pub est_cost_eur: f32,
    pub diagnostic: Option<String>,
}

/// Manufacturing cut-list BOM entry for one routed harness wire.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HarnessBomRow {
    pub name: String,
    pub from_label: String,
    pub to_label: String,
    pub awg: u8,
    pub outer_diameter_mm: f32,
    pub cut_length_mm: f32,
    pub mass_g: f32,
    pub est_cost_eur: f32,
    pub connector_start: Option<String>,
    pub connector_end: Option<String>,
    pub color_rgb: [f32; 3],
}

/// Aggregate report returned by [`route_wire_harness`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HarnessReport {
    pub wires: Vec<RoutedWire>,
    pub bom: Vec<HarnessBomRow>,
    pub total_length_mm: f32,
    pub total_mass_g: f32,
    pub total_cost_eur: f32,
    pub all_ok: bool,
}

// ============================================================================
// 26-Direction BVH Surface Distance Probe
// ============================================================================

fn dirs_26() -> [Vec3; 26] {
    let mut out = [Vec3::X; 26];
    let mut k = 0usize;
    for ix in -1..=1 {
        for iy in -1..=1 {
            for iz in -1..=1 {
                if ix == 0 && iy == 0 && iz == 0 {
                    continue;
                }
                out[k] = Vec3::new(ix as f32, iy as f32, iz as f32).normalize();
                k += 1;
            }
        }
    }
    out
}

/// Signed distance from `p` to an obstacle [`MeshBvh`] clamped to `max_search`:
/// negative when `p` is strictly inside the obstacle solid, positive outside.
fn bvh_signed_distance(p: Vec3, bvh: &MeshBvh, max_search: f32) -> f32 {
    if bvh.is_empty() {
        return max_search;
    }
    let b = bvh.bounds();
    if p.x < b.min.x - max_search
        || p.x > b.max.x + max_search
        || p.y < b.min.y - max_search
        || p.y > b.max.y + max_search
        || p.z < b.min.z - max_search
        || p.z > b.max.z + max_search
    {
        return max_search;
    }

    let inside = bvh.point_inside(p);
    let pad = Vec3::new(max_search, max_search, max_search);
    let query = Aabb {
        min: p.sub(pad),
        max: p.add(pad),
    };
    if bvh.query_aabb(query).is_empty() {
        return if inside { -max_search } else { max_search };
    }

    let probe_max = max_search * 1.45;
    let mut best_d = max_search;
    let mut refined_normals: [Vec3; 6] = [Vec3::ZERO; 6];
    let mut n_ref = 0usize;

    for dir in dirs_26() {
        if let Some(hit) = bvh.ray_cast(p, dir, 1e-5, probe_max) {
            if hit.t < best_d {
                best_d = hit.t;
            }
            // Refine perpendicular distance along face normal to catch oblique planes accurately
            let n = hit.normal.normalize();
            let already = refined_normals[..n_ref]
                .iter()
                .any(|rn| rn.dot(n).abs() > 0.99);
            if !already && n_ref < refined_normals.len() {
                refined_normals[n_ref] = n;
                n_ref += 1;
                for sign in [-1.0f32, 1.0f32] {
                    let nd = n.scale(sign);
                    if let Some(nh) = bvh.ray_cast(p, nd, 1e-5, best_d)
                        && nh.t < best_d
                    {
                        best_d = nh.t;
                    }
                }
            }
        }
    }

    if inside { -best_d } else { best_d }
}

fn segment_is_clear(a: Vec3, b: Vec3, obstacles: Option<&MeshBvh>, pad: f32) -> bool {
    let Some(bvh) = obstacles else {
        return true;
    };
    if bvh.is_empty() {
        return true;
    }
    let delta = b.sub(a);
    let len = delta.len();
    if len < 1e-5 {
        return bvh_signed_distance(a, bvh, pad + 0.5) >= pad;
    }
    let dir = delta.scale(1.0 / len);
    // Direct centerline ray check catches thin walls immediately
    if bvh.ray_cast(a, dir, 1e-4, len).is_some() {
        return false;
    }
    let step = (pad * 0.55).clamp(0.4, 2.0);
    let n = ((len / step).ceil() as usize).max(2);
    for i in 0..=n {
        let t = i as f32 / n as f32;
        let p = a.add(delta.scale(t));
        if bvh_signed_distance(p, bvh, pad + 0.3) < pad {
            return false;
        }
    }
    true
}

// ============================================================================
// 3D Voxelized Grid A* Shortest-Path Router
// ============================================================================

#[derive(Clone, Copy, Eq, PartialEq)]
struct AStarNode {
    cost_bits: u32,
    coord: (i32, i32, i32),
    prev_dir: (i8, i8, i8),
}

impl Ord for AStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap by total f-cost
        f32::from_bits(other.cost_bits)
            .total_cmp(&f32::from_bits(self.cost_bits))
            .then_with(|| self.coord.cmp(&other.coord))
    }
}

impl PartialOrd for AStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct VoxelGrid<'a> {
    origin: Vec3,
    voxel: f32,
    dims: [i32; 3],
    pad: f32,
    obstacles: Option<&'a MeshBvh>,
    blocked_cache: HashMap<(i32, i32, i32), bool>,
}

impl<'a> VoxelGrid<'a> {
    #[allow(clippy::too_many_arguments)]
    fn new(
        start: Vec3,
        end: Vec3,
        lead_s: Vec3,
        lead_e: Vec3,
        obstacles: Option<&'a MeshBvh>,
        requested_voxel: f32,
        pad: f32,
        margin: f32,
    ) -> Self {
        let mut aabb = Aabb::EMPTY;
        aabb.include_point(start);
        aabb.include_point(end);
        aabb.include_point(lead_s);
        aabb.include_point(lead_e);
        if let Some(bvh) = obstacles
            && !bvh.is_empty()
        {
            aabb.include_aabb(bvh.bounds());
        }
        let m = Vec3::new(margin, margin, margin);
        let min = aabb.min.sub(m);
        let max = aabb.max.add(m);
        let sz = max.sub(min);

        let mut voxel = requested_voxel.clamp(0.5, 8.0);
        let max_dim = sz.x.max(sz.y).max(sz.z);
        if max_dim / voxel > 64.0 {
            voxel = (max_dim / 64.0).max(voxel);
        }
        let dims = [
            ((sz.x / voxel).ceil() as i32).clamp(4, 72),
            ((sz.y / voxel).ceil() as i32).clamp(4, 72),
            ((sz.z / voxel).ceil() as i32).clamp(4, 72),
        ];

        Self {
            origin: min,
            voxel,
            dims,
            pad,
            obstacles,
            blocked_cache: HashMap::new(),
        }
    }

    fn world_to_cell(&self, p: Vec3) -> (i32, i32, i32) {
        let ix = ((p.x - self.origin.x) / self.voxel).floor() as i32;
        let iy = ((p.y - self.origin.y) / self.voxel).floor() as i32;
        let iz = ((p.z - self.origin.z) / self.voxel).floor() as i32;
        (
            ix.clamp(0, self.dims[0] - 1),
            iy.clamp(0, self.dims[1] - 1),
            iz.clamp(0, self.dims[2] - 1),
        )
    }

    fn cell_center(&self, c: (i32, i32, i32)) -> Vec3 {
        Vec3::new(
            self.origin.x + (c.0 as f32 + 0.5) * self.voxel,
            self.origin.y + (c.1 as f32 + 0.5) * self.voxel,
            self.origin.z + (c.2 as f32 + 0.5) * self.voxel,
        )
    }

    fn in_bounds(&self, c: (i32, i32, i32)) -> bool {
        c.0 >= 0
            && c.0 < self.dims[0]
            && c.1 >= 0
            && c.1 < self.dims[1]
            && c.2 >= 0
            && c.2 < self.dims[2]
    }

    fn is_blocked(&mut self, c: (i32, i32, i32)) -> bool {
        if let Some(&b) = self.blocked_cache.get(&c) {
            return b;
        }
        let blocked = if let Some(bvh) = self.obstacles {
            let p = self.cell_center(c);
            bvh_signed_distance(p, bvh, self.pad + self.voxel * 0.35) < self.pad
        } else {
            false
        };
        self.blocked_cache.insert(c, blocked);
        blocked
    }

    fn nearest_free_cell(&mut self, start: (i32, i32, i32)) -> (i32, i32, i32) {
        if !self.is_blocked(start) {
            return start;
        }
        for r in 1i32..=6 {
            let mut best: Option<((i32, i32, i32), i32)> = None;
            for dx in -r..=r {
                for dy in -r..=r {
                    for dz in -r..=r {
                        if dx.abs().max(dy.abs()).max(dz.abs()) != r {
                            continue;
                        }
                        let c = (start.0 + dx, start.1 + dy, start.2 + dz);
                        if self.in_bounds(c) && !self.is_blocked(c) {
                            let d2 = dx * dx + dy * dy + dz * dz;
                            if best.is_none_or(|(_, bd)| d2 < bd) {
                                best = Some((c, d2));
                            }
                        }
                    }
                }
            }
            if let Some((c, _)) = best {
                return c;
            }
        }
        start
    }

    fn route_astar(&mut self, start_pt: Vec3, goal_pt: Vec3) -> Vec<Vec3> {
        let start_c = self.nearest_free_cell(self.world_to_cell(start_pt));
        let goal_c = self.nearest_free_cell(self.world_to_cell(goal_pt));
        if start_c == goal_c {
            return vec![start_pt, goal_pt];
        }

        let mut open = BinaryHeap::new();
        let mut g_score: HashMap<(i32, i32, i32), f32> = HashMap::new();
        let mut came_from: HashMap<(i32, i32, i32), (i32, i32, i32)> = HashMap::new();

        let h0 = heuristic(start_c, goal_c) * self.voxel;
        g_score.insert(start_c, 0.0);
        open.push(AStarNode {
            cost_bits: h0.to_bits(),
            coord: start_c,
            prev_dir: (0, 0, 0),
        });

        let mut expansions = 0usize;
        let max_expansions = 80_000usize;
        let mut found = false;

        while let Some(cur) = open.pop() {
            if cur.coord == goal_c {
                found = true;
                break;
            }
            expansions += 1;
            if expansions > max_expansions {
                break;
            }
            let g_cur = g_score.get(&cur.coord).copied().unwrap_or(f32::INFINITY);

            for dx in -1i32..=1 {
                for dy in -1i32..=1 {
                    for dz in -1i32..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let nb = (cur.coord.0 + dx, cur.coord.1 + dy, cur.coord.2 + dz);
                        if !self.in_bounds(nb) {
                            continue;
                        }
                        if nb != goal_c && self.is_blocked(nb) {
                            continue;
                        }
                        // Prevent diagonal corner-cutting across two blocked orthogonal neighbors
                        if dx.abs() + dy.abs() + dz.abs() > 1 {
                            let c1 = (cur.coord.0 + dx, cur.coord.1, cur.coord.2);
                            let c2 = (cur.coord.0, cur.coord.1 + dy, cur.coord.2);
                            let c3 = (cur.coord.0, cur.coord.1, cur.coord.2 + dz);
                            if (dx != 0 && self.is_blocked(c1))
                                || (dy != 0 && self.is_blocked(c2))
                                || (dz != 0 && self.is_blocked(c3))
                            {
                                continue;
                            }
                        }

                        let step_len = ((dx * dx + dy * dy + dz * dz) as f32).sqrt() * self.voxel;
                        let dir = (dx as i8, dy as i8, dz as i8);
                        let turn_penalty = if cur.prev_dir != (0, 0, 0) && cur.prev_dir != dir {
                            0.08 * self.voxel
                        } else {
                            0.0
                        };
                        let tentative_g = g_cur + step_len + turn_penalty;
                        if tentative_g < g_score.get(&nb).copied().unwrap_or(f32::INFINITY) {
                            came_from.insert(nb, cur.coord);
                            g_score.insert(nb, tentative_g);
                            let f = tentative_g + heuristic(nb, goal_c) * self.voxel;
                            open.push(AStarNode {
                                cost_bits: f.to_bits(),
                                coord: nb,
                                prev_dir: dir,
                            });
                        }
                    }
                }
            }
        }

        if !found {
            return vec![start_pt, goal_pt];
        }

        let mut cells = Vec::new();
        let mut cur = goal_c;
        cells.push(cur);
        while let Some(&prev) = came_from.get(&cur) {
            cells.push(prev);
            cur = prev;
        }
        cells.reverse();

        let mut pts = Vec::with_capacity(cells.len() + 2);
        pts.push(start_pt);
        for &c in cells.iter().skip(1).take(cells.len().saturating_sub(2)) {
            pts.push(self.cell_center(c));
        }
        pts.push(goal_pt);
        pts
    }
}

fn heuristic(a: (i32, i32, i32), b: (i32, i32, i32)) -> f32 {
    let dx = (a.0 - b.0) as f32;
    let dy = (a.1 - b.1) as f32;
    let dz = (a.2 - b.2) as f32;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

// ============================================================================
// String-Pulling, Smooth Spline Generation & Menger Curvature Verification
// ============================================================================

fn string_pull(pts: &[Vec3], obstacles: Option<&MeshBvh>, pad: f32) -> Vec<Vec3> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut out = vec![pts[0]];
    let mut i = 0usize;
    while i + 1 < pts.len() {
        let mut furthest = i + 1;
        for j in ((i + 2)..pts.len()).rev() {
            if segment_is_clear(pts[i], pts[j], obstacles, pad) {
                furthest = j;
                break;
            }
        }
        out.push(pts[furthest]);
        i = furthest;
    }
    out
}

/// Build a smooth tangent-respecting spline from waypoints using circular/quadratic corner
/// fillets (when space permits) + centripetal Catmull–Rom subdivision so bend radii stay smooth
/// around wide bends while tight hairpins accurately exhibit small radius of curvature.
fn build_smooth_wire_spline(
    waypoints: &[Vec3],
    target_bend_radius: f32,
    obstacles: Option<&MeshBvh>,
    pad: f32,
) -> Vec<Vec3> {
    // Deduplicate near-coincident consecutive waypoints
    let mut clean: Vec<Vec3> = Vec::with_capacity(waypoints.len());
    for &p in waypoints {
        if clean.last().is_none_or(|prev| prev.sub(p).len() > 1e-3) {
            clean.push(p);
        }
    }
    if clean.len() <= 1 {
        return clean;
    }
    if clean.len() == 2 {
        // Straight segment: sample uniformly
        let n = ((clean[0].sub(clean[1]).len() / 2.0).ceil() as usize).clamp(4, 64);
        return (0..=n)
            .map(|i| {
                let t = i as f32 / n as f32;
                clean[0].add(clean[1].sub(clean[0]).scale(t))
            })
            .collect();
    }

    // Build rounded fillet segments at every interior corner (exact tangent circular/cubic Bezier arcs)
    let m = clean.len();
    let r_target = target_bend_radius * 1.05;

    // First pass: if an interior corner hugs an obstacle so closely that a full-radius fillet
    // would clip the obstacle, push the corner outward along its exterior bisector (when clear)
    // so the wire naturally sweeps around the obstacle at full bend radius.
    if obstacles.is_some() {
        for i in 1..(m - 1) {
            let v_in = clean[i - 1].sub(clean[i]);
            let v_out = clean[i + 1].sub(clean[i]);
            let l_in = v_in.len();
            let l_out = v_out.len();
            if l_in < 1e-3 || l_out < 1e-3 {
                continue;
            }
            let u_in = v_in.scale(1.0 / l_in);
            let u_out = v_out.scale(1.0 / l_out);
            let cos_a = u_in.dot(u_out).clamp(-0.9995, 0.9995);
            let theta = cos_a.acos();
            if (std::f32::consts::PI - theta) < 0.05 {
                continue;
            }
            let half_tan = (theta * 0.5).tan().max(0.08);
            let d_ideal = (r_target / half_tan)
                .min(r_target * 2.5)
                .min(l_in * 0.6)
                .min(l_out * 0.6);
            let p_before = clean[i].add(u_in.scale(d_ideal));
            let p_after = clean[i].add(u_out.scale(d_ideal));
            let mid = p_before
                .scale(0.25)
                .add(clean[i].scale(0.5))
                .add(p_after.scale(0.25));
            if segment_is_clear(p_before, mid, obstacles, pad)
                && segment_is_clear(mid, p_after, obstacles, pad)
            {
                continue;
            }
            let bis = u_in.add(u_out);
            if bis.len() < 1e-4 {
                continue;
            }
            let out_bis = bis.normalize().scale(-1.0);
            for step_k in 1..=6 {
                let shift = (step_k as f32) * (0.22 * r_target);
                let cand = clean[i].add(out_bis.scale(shift));
                if !segment_is_clear(clean[i - 1], cand, obstacles, pad)
                    || !segment_is_clear(cand, clean[i + 1], obstacles, pad)
                {
                    continue;
                }
                let vu_in = clean[i - 1].sub(cand).normalize();
                let vu_out = clean[i + 1].sub(cand).normalize();
                let pb = cand.add(vu_in.scale(d_ideal));
                let pa = cand.add(vu_out.scale(d_ideal));
                let m_pt = pb.scale(0.25).add(cand.scale(0.5)).add(pa.scale(0.25));
                if segment_is_clear(pb, m_pt, obstacles, pad)
                    && segment_is_clear(m_pt, pa, obstacles, pad)
                {
                    clean[i] = cand;
                    break;
                }
            }
        }
    }

    let mut corner_trim_in = vec![0.0f32; m];
    let mut corner_trim_out = vec![0.0f32; m];

    for i in 1..(m - 1) {
        let v_in = clean[i - 1].sub(clean[i]);
        let v_out = clean[i + 1].sub(clean[i]);
        let l_in = v_in.len();
        let l_out = v_out.len();
        if l_in < 1e-3 || l_out < 1e-3 {
            continue;
        }
        let u_in = v_in.scale(1.0 / l_in);
        let u_out = v_out.scale(1.0 / l_out);
        let cos_a = u_in.dot(u_out).clamp(-0.9995, 0.9995);
        let theta = cos_a.acos(); // interior angle between incoming and outgoing rays
        if (std::f32::consts::PI - theta) < 0.03 {
            continue; // nearly straight
        }
        // Exact tangent distance along each leg for circular arc of radius `r_target`
        let half_tan = (theta * 0.5).tan().max(0.08);
        let desired_d = (r_target / half_tan).min(r_target * 2.5);
        // Endpoints (0 and m-1) have zero trim, so adjacent lead corners can use up to 82% of lead
        let frac_in = if i == 1 { 0.82 } else { 0.48 };
        let frac_out = if i + 2 == m { 0.82 } else { 0.48 };
        let mut d = desired_d.min(l_in * frac_in).min(l_out * frac_out);

        // If rounding still pulls the arc midpoint too close to an obstacle, shrink `d` cleanly
        if obstacles.is_some() {
            for _ in 0..8 {
                let p_before = clean[i].add(u_in.scale(d));
                let p_after = clean[i].add(u_out.scale(d));
                let mid = p_before
                    .scale(0.25)
                    .add(clean[i].scale(0.5))
                    .add(p_after.scale(0.25));
                if segment_is_clear(p_before, mid, obstacles, pad)
                    && segment_is_clear(mid, p_after, obstacles, pad)
                {
                    break;
                }
                d *= 0.65;
            }
        }
        corner_trim_in[i] = d;
        corner_trim_out[i] = d;
    }

    // Ensure consecutive trims on a shared edge never overlap, keeping each corner symmetric
    for i in 0..(m - 1) {
        let seg_len = clean[i + 1].sub(clean[i]).len();
        let sum_t = corner_trim_out[i] + corner_trim_in[i + 1];
        if sum_t > seg_len * 0.96 && sum_t > 1e-5 {
            let scale = (seg_len * 0.96) / sum_t;
            corner_trim_out[i] *= scale;
            corner_trim_in[i + 1] *= scale;
        }
    }
    for i in 1..(m - 1) {
        let d_sym = corner_trim_in[i].min(corner_trim_out[i]);
        corner_trim_in[i] = d_sym;
        corner_trim_out[i] = d_sym;
    }

    let mut spline = Vec::new();
    let push_pt = |vec: &mut Vec<Vec3>, p: Vec3| {
        if vec.last().is_none_or(|last| last.sub(p).len() > 1e-3) {
            vec.push(p);
        }
    };

    push_pt(&mut spline, clean[0]);
    for i in 1..(m - 1) {
        let prev = clean[i - 1];
        let curr = clean[i];
        let next = clean[i + 1];
        let d = corner_trim_in[i].min(corner_trim_out[i]);

        if d < 1e-3 {
            let last_pt = *spline.last().unwrap();
            sample_straight_into(&mut spline, last_pt, curr);
            continue;
        }

        let u_in = prev.sub(curr).normalize();
        let u_out = next.sub(curr).normalize();
        let p_before = curr.add(u_in.scale(d));
        let p_after = curr.add(u_out.scale(d));

        let last_pt = *spline.last().unwrap();
        sample_straight_into(&mut spline, last_pt, p_before);

        // Cubic Bezier matching exact circular arc curvature (`h/d = (4/3) tan(turn/4) / tan(turn/2)`)
        let cos_a = u_in.dot(u_out).clamp(-0.999, 0.999);
        let turn = std::f32::consts::PI - cos_a.acos();
        let k_handle = (4.0 / 3.0) * (turn * 0.25).tan() / (turn * 0.5).tan().max(1e-4);
        let k = k_handle.clamp(0.30, 0.70);
        let c1 = p_before.add(curr.sub(p_before).scale(k));
        let c2 = p_after.add(curr.sub(p_after).scale(k));

        let arc_segs = ((turn * r_target / 1.5).ceil() as usize).clamp(8, 24);
        for s in 1..=arc_segs {
            let t = s as f32 / arc_segs as f32;
            let p = eval_cubic_bezier(p_before, c1, c2, p_after, t);
            push_pt(&mut spline, p);
        }
    }
    let last_pt = *spline.last().unwrap();
    sample_straight_into(&mut spline, last_pt, clean[m - 1]);

    spline
}

fn sample_straight_into(out: &mut Vec<Vec3>, a: Vec3, b: Vec3) {
    let delta = b.sub(a);
    let len = delta.len();
    if len < 1e-3 {
        return;
    }
    let steps = ((len / 2.5).ceil() as usize).max(1);
    for s in 1..=steps {
        let t = s as f32 / steps as f32;
        let p = a.add(delta.scale(t));
        if out.last().is_none_or(|last| last.sub(p).len() > 1e-3) {
            out.push(p);
        }
    }
}

fn eval_cubic_bezier(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: f32) -> Vec3 {
    let u = 1.0 - t;
    let uu = u * u;
    let tt = t * t;
    p0.scale(uu * u)
        .add(p1.scale(3.0 * uu * t))
        .add(p2.scale(3.0 * u * tt))
        .add(p3.scale(tt * t))
}

/// Exact discrete Menger curvature radius `R = 1 / κ = (a * b * c) / (2 * |(B-A) × (C-A)|)`
/// evaluated across all consecutive triplets along `pts`.
pub fn min_menger_bend_radius(pts: &[Vec3]) -> f32 {
    if pts.len() < 3 {
        return 9999.0;
    }
    let mut min_r = 9999.0f32;
    for w in pts.windows(3) {
        let a_pt = w[0];
        let b_pt = w[1];
        let c_pt = w[2];
        let ab = b_pt.sub(a_pt);
        let bc = c_pt.sub(b_pt);
        let ac = c_pt.sub(a_pt);
        let a = ab.len();
        let b = bc.len();
        let c = ac.len();
        if a < 1e-4 || b < 1e-4 || c < 1e-4 {
            continue;
        }
        let area2 = ab.cross(ac).len();
        if area2 < 1e-6 * a * b {
            continue; // effectively straight
        }
        let r = (a * b * c) / (2.0 * area2);
        if r.is_finite() && r < min_r {
            min_r = r;
        }
    }
    min_r
}

fn polyline_length(pts: &[Vec3]) -> f32 {
    pts.windows(2).map(|w| w[1].sub(w[0]).len()).sum()
}

fn measure_min_obstacle_clearance(
    spline_pts: &[Vec3],
    wire_radius: f32,
    obstacles: Option<&MeshBvh>,
) -> f32 {
    let Some(bvh) = obstacles else {
        return 999.0;
    };
    if bvh.is_empty() || spline_pts.is_empty() {
        return 999.0;
    }
    let search = 25.0f32;
    let mut min_clr = search;

    // Check every sample and every segment midpoint + centerline ray penetration
    for w in spline_pts.windows(2) {
        let a = w[0];
        let b = w[1];
        let d = b.sub(a);
        let l = d.len();
        if l > 1e-4 && bvh.ray_cast(a, d.scale(1.0 / l), 1e-4, l).is_some() {
            return -wire_radius;
        }
        let mid = a.add(b).scale(0.5);
        for p in [a, mid] {
            let sd = bvh_signed_distance(p, bvh, search);
            let clr = sd - wire_radius;
            if clr < min_clr {
                min_clr = clr;
            }
        }
    }
    if let Some(&last) = spline_pts.last() {
        let clr = bvh_signed_distance(last, bvh, search) - wire_radius;
        if clr < min_clr {
            min_clr = clr;
        }
    }
    min_clr
}

// ============================================================================
// Public Routing Entry Points
// ============================================================================

/// Route a single wire around optional `obstacles` (`MeshBvh`), verifying bend radius (`#BEND!`)
/// and solid obstacle clearance (`#CLASH!`).
pub fn route_single_wire(
    spec: &WireSpec,
    obstacles: Option<&MeshBvh>,
    voxel_size_mm: f32,
    extra_clearance_mm: f32,
) -> RoutedWire {
    let gauge = WireGauge::lookup_or_nearest(spec.awg);
    let req_bend = if spec.min_bend_radius_mm > 0.05 {
        spec.min_bend_radius_mm
    } else {
        gauge.min_bend_radius_mm
    };
    let wire_r = gauge.outer_diameter_mm * 0.5;
    let pad = wire_r + extra_clearance_mm.max(0.25);

    let start_dir = spec.start_tangent.normalize();
    let end_dir = spec.end_tangent.normalize();
    let direct_dist = spec.end.sub(spec.start).len();

    // Respect connector entry/exit straight lead tangents with room for full-radius bends
    let lead_len = if direct_dist > req_bend * 2.4 {
        (req_bend * 1.35).clamp(4.0, 14.0)
    } else {
        (req_bend * 0.65)
            .clamp(2.0, 8.0)
            .min((direct_dist * 0.35).max(1.5))
    };
    let mut lead_start = spec.start.add(start_dir.scale(lead_len));
    let mut lead_end = spec.end.sub(end_dir.scale(lead_len));

    // If lead point falls inside an obstacle, pull back along tangent to clear air
    if let Some(bvh) = obstacles {
        for scale in [0.75f32, 0.5, 0.3] {
            if bvh_signed_distance(lead_start, bvh, pad + 0.5) < pad {
                lead_start = spec.start.add(start_dir.scale(lead_len * scale));
            }
            if bvh_signed_distance(lead_end, bvh, pad + 0.5) < pad {
                lead_end = spec.end.sub(end_dir.scale(lead_len * scale));
            }
        }
    }

    // Route interior between `lead_start` and `lead_end`
    let interior = if segment_is_clear(lead_start, lead_end, obstacles, pad) {
        vec![lead_start, lead_end]
    } else {
        let margin = (req_bend * 2.5 + pad * 3.0).max(18.0);
        let mut grid = VoxelGrid::new(
            spec.start,
            spec.end,
            lead_start,
            lead_end,
            obstacles,
            voxel_size_mm,
            pad,
            margin,
        );
        let raw_path = grid.route_astar(lead_start, lead_end);
        string_pull(&raw_path, obstacles, pad)
    };

    let mut waypoints = Vec::with_capacity(interior.len() + 2);
    waypoints.push(spec.start);
    for p in interior {
        if waypoints.last().is_none_or(|last| last.sub(p).len() > 1e-3) {
            waypoints.push(p);
        }
    }
    if waypoints
        .last()
        .is_none_or(|last| last.sub(spec.end).len() > 1e-3)
    {
        waypoints.push(spec.end);
    }

    let spline_points = build_smooth_wire_spline(&waypoints, req_bend, obstacles, pad);
    let cut_length_mm = polyline_length(&spline_points);
    let min_achieved_bend_radius_mm = min_menger_bend_radius(&spline_points);
    let min_obstacle_clearance_mm =
        measure_min_obstacle_clearance(&spline_points, wire_r, obstacles);

    let bend_ok = min_achieved_bend_radius_mm + 0.05 >= req_bend;
    let clearance_ok = obstacles.is_none() || min_obstacle_clearance_mm >= -0.02;

    let diagnostic = match (clearance_ok, bend_ok) {
        (true, true) => None,
        (false, true) => Some(format!(
            "#CLASH! wire '{}' obstacle clearance {:.2} mm < 0.00 mm",
            spec.name, min_obstacle_clearance_mm
        )),
        (true, false) => Some(format!(
            "#BEND! wire '{}' min achieved bend radius {:.2} mm < {:.2} mm required",
            spec.name, min_achieved_bend_radius_mm, req_bend
        )),
        (false, false) => Some(format!(
            "#CLASH! #BEND! wire '{}' clearance {:.2} mm, bend radius {:.2} mm < {:.2} mm",
            spec.name, min_obstacle_clearance_mm, min_achieved_bend_radius_mm, req_bend
        )),
    };

    let len_m = cut_length_mm / 1000.0;
    let mass_g = len_m * gauge.mass_g_per_m;
    let est_cost_eur = len_m * gauge.cost_eur_per_m;

    let mut normalized_spec = spec.clone();
    normalized_spec.min_bend_radius_mm = req_bend;

    RoutedWire {
        spec: normalized_spec,
        waypoints,
        spline_points,
        cut_length_mm,
        min_achieved_bend_radius_mm,
        bend_ok,
        clearance_ok,
        min_obstacle_clearance_mm,
        mass_g,
        est_cost_eur,
        diagnostic,
    }
}

/// Route a multi-wire cable harness around optional solid `obstacles` (`MeshBvh`) and generate
/// a complete manufacturing cut-list BOM report.
pub fn route_wire_harness(
    specs: &[WireSpec],
    obstacles: Option<&MeshBvh>,
    voxel_size_mm: f32,
    extra_clearance_mm: f32,
) -> HarnessReport {
    let mut wires = Vec::with_capacity(specs.len());
    let mut bom = Vec::with_capacity(specs.len());
    let mut total_length_mm = 0.0f32;
    let mut total_mass_g = 0.0f32;
    let mut total_cost_eur = 0.0f32;
    let mut all_ok = true;

    for spec in specs {
        let routed = route_single_wire(spec, obstacles, voxel_size_mm, extra_clearance_mm);
        let gauge = WireGauge::lookup_or_nearest(routed.spec.awg);
        total_length_mm += routed.cut_length_mm;
        total_mass_g += routed.mass_g;
        total_cost_eur += routed.est_cost_eur;
        all_ok &= routed.bend_ok && routed.clearance_ok;

        bom.push(HarnessBomRow {
            name: routed.spec.name.clone(),
            from_label: routed.spec.from_label.clone(),
            to_label: routed.spec.to_label.clone(),
            awg: routed.spec.awg,
            outer_diameter_mm: gauge.outer_diameter_mm,
            cut_length_mm: routed.cut_length_mm,
            mass_g: routed.mass_g,
            est_cost_eur: routed.est_cost_eur,
            connector_start: routed.spec.connector_start.clone(),
            connector_end: routed.spec.connector_end.clone(),
            color_rgb: routed.spec.color_rgb,
        });
        wires.push(routed);
    }

    HarnessReport {
        wires,
        bom,
        total_length_mm,
        total_mass_g,
        total_cost_eur,
        all_ok,
    }
}

// ============================================================================
// Rotation-Minimizing Bishop-Frame Swept Tube Geometry
// ============================================================================

/// Compute rotation-minimizing Bishop orthonormal frames `(T, N, B)` along a 3D polyline.
fn compute_bishop_frames(pts: &[Vec3]) -> Vec<(Vec3, Vec3, Vec3)> {
    let n = pts.len();
    if n < 2 {
        return Vec::new();
    }

    // Compute smooth vertex tangents
    let mut tangents = Vec::with_capacity(n);
    for i in 0..n {
        let t = if i == 0 {
            pts[1].sub(pts[0]).normalize()
        } else if i + 1 == n {
            pts[n - 1].sub(pts[n - 2]).normalize()
        } else {
            let d0 = pts[i].sub(pts[i - 1]).normalize();
            let d1 = pts[i + 1].sub(pts[i]).normalize();
            let sum = d0.add(d1);
            if sum.len() > 1e-5 {
                sum.normalize()
            } else {
                d1
            }
        };
        tangents.push(t);
    }

    let mut frames = Vec::with_capacity(n);
    let t0 = tangents[0];
    let ref_v = if t0.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let mut normal = t0.cross(ref_v).normalize();
    let mut binormal = t0.cross(normal).normalize();
    frames.push((t0, normal, binormal));

    for i in 1..n {
        let t_prev = tangents[i - 1];
        let t_curr = tangents[i];
        let axis = t_prev.cross(t_curr);
        let sin_a = axis.len();
        if sin_a > 1e-6 {
            let k = axis.scale(1.0 / sin_a);
            let cos_a = t_prev.dot(t_curr).clamp(-1.0, 1.0);
            let angle = sin_a.atan2(cos_a);
            normal = rodrigues_rotate(normal, k, angle);
        }
        // Re-orthonormalize against t_curr to prevent floating-point drift
        normal = normal.sub(t_curr.scale(normal.dot(t_curr))).normalize();
        binormal = t_curr.cross(normal).normalize();
        frames.push((t_curr, normal, binormal));
    }

    frames
}

fn rodrigues_rotate(v: Vec3, axis_unit: Vec3, angle: f32) -> Vec3 {
    let (s, c) = angle.sin_cos();
    v.scale(c)
        .add(axis_unit.cross(v).scale(s))
        .add(axis_unit.scale(axis_unit.dot(v) * (1.0 - c)))
}

fn push_wire_into_scene(scene: &mut SceneBuilder, wire: &RoutedWire, radial_segs: usize) {
    // Filter consecutive duplicate points so every ring pair has positive length
    let mut pts: Vec<Vec3> = Vec::with_capacity(wire.spline_points.len());
    for &p in &wire.spline_points {
        if pts.last().is_none_or(|last| last.sub(p).len() > 1e-2) {
            pts.push(p);
        }
    }
    if pts.len() < 2 {
        return;
    }

    let gauge = WireGauge::lookup_or_nearest(wire.spec.awg);
    let radius = (gauge.outer_diameter_mm * 0.5).max(0.25);
    let segs = radial_segs.max(8);
    let frames = compute_bishop_frames(&pts);

    let mut pb = scene.start_part(
        format!("wire_{}", wire.spec.name),
        format!("Wire {} (AWG{})", wire.spec.name, wire.spec.awg),
        format!("Silicone AWG{}", wire.spec.awg),
        PartKind::Bought {
            sku: format!("WIRE-AWG{}", wire.spec.awg),
        },
        wire.spec.color_rgb,
        Vec3::new(0.0, 0.0, 1.0),
        2.6,
    );

    let f_sheath = pb.add_face(
        format!("wire.{}.sheath", wire.spec.name),
        SurfaceKind::Freeform,
        wire.spec.color_rgb,
        Some(gauge.outer_diameter_mm),
        DiffTag::Unchanged,
    );
    let copper_color = [0.82, 0.50, 0.28];
    let f_start = pb.add_face(
        format!("wire.{}.start", wire.spec.name),
        SurfaceKind::Plane,
        copper_color,
        None,
        DiffTag::Unchanged,
    );
    let f_end = pb.add_face(
        format!("wire.{}.end", wire.spec.name),
        SurfaceKind::Plane,
        copper_color,
        None,
        DiffTag::Unchanged,
    );

    // Precompute ring positions and outward unit radial normals
    let mut cos_t = Vec::with_capacity(segs);
    let mut sin_t = Vec::with_capacity(segs);
    for s in 0..segs {
        let a = (s as f32 / segs as f32) * TAU;
        cos_t.push(a.cos());
        sin_t.push(a.sin());
    }

    let rings: Vec<Vec<(Vec3, Vec3)>> = pts
        .iter()
        .zip(frames.iter())
        .map(|(&c, &(_, n, b))| {
            (0..segs)
                .map(|s| {
                    let radial = n.scale(cos_t[s]).add(b.scale(sin_t[s])).normalize();
                    (c.add(radial.scale(radius)), radial)
                })
                .collect()
        })
        .collect();

    // Stitch tube lateral sheath quads (outward CCW winding: cross(p_next_ring - p00, p_next_seg - p00) aligns with radial)
    for r in 0..(rings.len() - 1) {
        for s in 0..segs {
            let sn = (s + 1) % segs;
            let (p00, n00) = rings[r][s];
            let (p01, n01) = rings[r][sn];
            let (p10, n10) = rings[r + 1][s];
            let (p11, n11) = rings[r + 1][sn];

            // Verify outward orientation on first quad of strip
            let test_n = p10.sub(p00).cross(p11.sub(p00));
            if test_n.dot(n00) >= 0.0 {
                pb.push_quad_smooth(f_sheath, p00, p10, p11, p01, n00, n10, n11, n01);
            } else {
                pb.push_quad_smooth(f_sheath, p00, p01, p11, p10, n00, n01, n11, n10);
            }
        }
    }

    // Start planar cap (outward normal `-T_0`)
    let start_c = pts[0];
    let start_out = frames[0].0.scale(-1.0);
    for s in 0..segs {
        let sn = (s + 1) % segs;
        let pa = rings[0][s].0;
        let pb_pt = rings[0][sn].0;
        let tri_n = pa.sub(start_c).cross(pb_pt.sub(start_c));
        if tri_n.dot(start_out) >= 0.0 {
            pb.push_tri_flat(f_start, start_c, pa, pb_pt);
        } else {
            pb.push_tri_flat(f_start, start_c, pb_pt, pa);
        }
    }

    // End planar cap (outward normal `+T_last`)
    let last_idx = rings.len() - 1;
    let end_c = pts[last_idx];
    let end_out = frames[last_idx].0;
    for s in 0..segs {
        let sn = (s + 1) % segs;
        let pa = rings[last_idx][s].0;
        let pb_pt = rings[last_idx][sn].0;
        let tri_n = pa.sub(end_c).cross(pb_pt.sub(end_c));
        if tri_n.dot(end_out) >= 0.0 {
            pb.push_tri_flat(f_end, end_c, pa, pb_pt);
        } else {
            pb.push_tri_flat(f_end, end_c, pb_pt, pa);
        }
    }

    pb.finish(scene);
}

/// Sweep a single [`RoutedWire`] into a watertight 3D [`SceneMesh`] using rotation-minimizing
/// Bishop frames with semantic faces `wire.<name>.sheath`, `wire.<name>.start`, `wire.<name>.end`.
pub fn wire_to_scene_mesh(wire: &RoutedWire) -> SceneMesh {
    let mut scene = SceneBuilder::new(format!("wire_{}", wire.spec.name));
    push_wire_into_scene(&mut scene, wire, 16);
    scene.finish()
}

/// Sweep an entire [`HarnessReport`] into a combined watertight multi-wire [`SceneMesh`].
pub fn harness_to_scene_mesh(report: &HarnessReport, name: &str) -> SceneMesh {
    let mut scene = SceneBuilder::new(name);
    for wire in &report.wires {
        push_wire_into_scene(&mut scene, wire, 16);
    }
    scene.finish()
}
