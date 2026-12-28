#![forbid(unsafe_code)]

use crate::fea::FilamentKind;
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, Vec3, check_part_interference};
use serde::{Deserialize, Serialize};

// ============================================================================
// 1. Joint Types & Swept Clearance (`swing_clear`)
// ============================================================================

/// Kinematic joint types supported by swept-interference checking.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum JointKind {
    Revolute {
        axis: Vec3,
        pivot: Vec3,
        min_deg: f32,
        max_deg: f32,
    },
    Prismatic {
        axis: Vec3,
        min_mm: f32,
        max_mm: f32,
    },
    Helical {
        axis: Vec3,
        pivot: Vec3,
        pitch_mm: f32,
        max_deg: f32,
    },
    Cylindrical {
        axis: Vec3,
        pivot: Vec3,
        max_deg: f32,
        max_mm: f32,
    },
}

/// Kinematic joint connecting a moving part relative to a fixed ground part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointDef {
    pub name: String,
    pub moving_part: String,
    pub ground_part: String,
    pub kind: JointKind,
}

/// Result of swept triangle-triangle BVH interference analysis across a joint trajectory.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SweepResult {
    pub joint_name: String,
    pub clear: bool,
    pub samples_checked: usize,
    pub first_collision_param: Option<f32>,
    pub min_clearance_mm: f32,
    pub note: String,
}

/// Transform `moving_part`'s vertices across `steps` positions along `joint` and test real
/// BVH triangle-triangle interference against `ground_part`.
pub fn check_joint_sweep(mesh: &SceneMesh, joint: &JointDef, steps: usize) -> SweepResult {
    let Some(moving_inst) = mesh.parts.iter().find(|p| p.name == joint.moving_part) else {
        return SweepResult {
            joint_name: joint.name.clone(),
            clear: false,
            samples_checked: 0,
            first_collision_param: None,
            min_clearance_mm: 0.0,
            note: format!("Moving part '{}' not found in scene.", joint.moving_part),
        };
    };
    let Some(ground_inst) = mesh.parts.iter().find(|p| p.name == joint.ground_part) else {
        return SweepResult {
            joint_name: joint.name.clone(),
            clear: false,
            samples_checked: 0,
            first_collision_param: None,
            min_clearance_mm: 0.0,
            note: format!("Ground part '{}' not found in scene.", joint.ground_part),
        };
    };

    // Build compact two-part SceneMesh (ground_part + moving_part) so dual-BVH checks only test the pair
    let (mut pair_mesh, moving_vert_indices, orig_positions, orig_normals) =
        extract_pair_mesh(mesh, ground_inst.part_id, moving_inst.part_id);
    let ground_tris = collect_part_tris(mesh, ground_inst.part_id);
    let ground_bvh = MeshBvh::from_part(mesh, ground_inst.part_id);
    let _ = ground_bvh.tri_count();

    let n_steps = steps.max(2);
    let samples = build_sweep_samples(joint.kind, n_steps);

    let mut first_collision_param: Option<f32> = None;
    let mut min_clearance_mm = f32::INFINITY;
    let mut samples_checked = 0usize;

    for &(param_label, angle_rad, trans_vec) in &samples {
        samples_checked += 1;

        let mut moved_bounds = Aabb::EMPTY;
        for (local_i, &vi) in moving_vert_indices.iter().enumerate() {
            let p_new = apply_joint_pose(orig_positions[local_i], joint.kind, angle_rad, trans_vec);
            let n_new = rotate_joint_normal(orig_normals[local_i], joint.kind, angle_rad);
            pair_mesh.vertices[vi].pos = p_new.to_array();
            pair_mesh.vertices[vi].normal = n_new.to_array();
            moved_bounds.include_point(p_new);
        }
        // Moving part is always index 1 in pair_mesh.parts
        pair_mesh.parts[1].bounds = moved_bounds;
        pair_mesh.bounds = pair_mesh.parts[0].bounds;
        pair_mesh.bounds.include_aabb(moved_bounds);

        let clashes = check_part_interference(&pair_mesh);
        if !clashes.is_empty() {
            min_clearance_mm = 0.0;
            if first_collision_param.is_none() {
                first_collision_param = Some(param_label);
            }
        } else {
            let clearance = estimate_pair_clearance(
                &pair_mesh,
                &moving_vert_indices,
                &moved_bounds,
                &ground_tris,
                &pair_mesh.parts[0].bounds,
                &ground_bvh,
            );
            if clearance < min_clearance_mm {
                min_clearance_mm = clearance;
            }
        }
    }

    if !min_clearance_mm.is_finite() {
        min_clearance_mm = 0.0;
    }

    let clear = first_collision_param.is_none();
    let unit = match joint.kind {
        JointKind::Prismatic { .. } => "mm",
        JointKind::Revolute { .. } | JointKind::Helical { .. } | JointKind::Cylindrical { .. } => {
            "deg"
        }
    };
    let note = if let Some(p) = first_collision_param {
        format!(
            "Joint '{}' collided between '{}' and '{}' at {:.2} {} ({} samples checked).",
            joint.name, joint.moving_part, joint.ground_part, p, unit, samples_checked
        )
    } else {
        format!(
            "Joint '{}' swept cleanly across {} samples (min clearance {:.3} mm).",
            joint.name, samples_checked, min_clearance_mm
        )
    };

    SweepResult {
        joint_name: joint.name.clone(),
        clear,
        samples_checked,
        first_collision_param,
        min_clearance_mm,
        note,
    }
}

/// Build `(param_label, angle_rad, translation_vec)` sweep samples for `kind`.
fn build_sweep_samples(kind: JointKind, steps: usize) -> Vec<(f32, f32, Vec3)> {
    let mut out = Vec::with_capacity(steps + 1);
    match kind {
        JointKind::Revolute {
            min_deg, max_deg, ..
        } => {
            for i in 0..=steps {
                let t = i as f32 / steps as f32;
                let deg = min_deg + t * (max_deg - min_deg);
                out.push((deg, deg.to_radians(), Vec3::ZERO));
            }
        }
        JointKind::Prismatic {
            axis,
            min_mm,
            max_mm,
        } => {
            let u = axis.normalize();
            for i in 0..=steps {
                let t = i as f32 / steps as f32;
                let d = min_mm + t * (max_mm - min_mm);
                out.push((d, 0.0, u.scale(d)));
            }
        }
        JointKind::Helical {
            axis,
            pitch_mm,
            max_deg,
            ..
        } => {
            let u = axis.normalize();
            for i in 0..=steps {
                let t = i as f32 / steps as f32;
                let deg = t * max_deg;
                let axial = (deg / 360.0) * pitch_mm;
                out.push((deg, deg.to_radians(), u.scale(axial)));
            }
        }
        JointKind::Cylindrical {
            axis,
            max_deg,
            max_mm,
            ..
        } => {
            let u = axis.normalize();
            let n_rot = ((steps as f32).sqrt().ceil() as usize).max(2);
            let n_lin = (steps / n_rot).max(2);
            for ir in 0..=n_rot {
                let tr = ir as f32 / n_rot as f32;
                let deg = tr * max_deg;
                for il in 0..=n_lin {
                    let tl = il as f32 / n_lin as f32;
                    let d = tl * max_mm;
                    out.push((deg, deg.to_radians(), u.scale(d)));
                }
            }
        }
    }
    out
}

fn rodrigues_rotate(v: Vec3, axis_unit: Vec3, angle_rad: f32) -> Vec3 {
    if angle_rad.abs() < 1e-8 {
        return v;
    }
    let (s, c) = angle_rad.sin_cos();
    let k_cross_v = axis_unit.cross(v);
    let k_dot_v = axis_unit.dot(v);
    v.scale(c)
        .add(k_cross_v.scale(s))
        .add(axis_unit.scale(k_dot_v * (1.0 - c)))
}

fn apply_joint_pose(p: Vec3, kind: JointKind, angle_rad: f32, trans: Vec3) -> Vec3 {
    match kind {
        JointKind::Revolute { axis, pivot, .. }
        | JointKind::Helical { axis, pivot, .. }
        | JointKind::Cylindrical { axis, pivot, .. } => {
            let u = axis.normalize();
            let rel = p.sub(pivot);
            pivot.add(rodrigues_rotate(rel, u, angle_rad)).add(trans)
        }
        JointKind::Prismatic { .. } => p.add(trans),
    }
}

fn rotate_joint_normal(n: Vec3, kind: JointKind, angle_rad: f32) -> Vec3 {
    match kind {
        JointKind::Revolute { axis, .. }
        | JointKind::Helical { axis, .. }
        | JointKind::Cylindrical { axis, .. } => {
            rodrigues_rotate(n, axis.normalize(), angle_rad).normalize()
        }
        JointKind::Prismatic { .. } => n,
    }
}

fn extract_pair_mesh(
    mesh: &SceneMesh,
    ground_id: u32,
    moving_id: u32,
) -> (SceneMesh, Vec<usize>, Vec<Vec3>, Vec<Vec3>) {
    let mut pair = SceneMesh {
        name: format!("sweep_pair_{ground_id}_{moving_id}"),
        watertight: mesh.watertight,
        ..SceneMesh::default()
    };

    if let Some(g) = mesh.parts.iter().find(|p| p.part_id == ground_id) {
        pair.parts.push(g.clone());
    }
    if let Some(m) = mesh.parts.iter().find(|p| p.part_id == moving_id) {
        pair.parts.push(m.clone());
    }
    for f in &mesh.faces {
        if f.part_id == ground_id || f.part_id == moving_id {
            pair.faces.push(f.clone());
        }
    }

    let mut remap = vec![u32::MAX; mesh.vertices.len()];
    let mut moving_vert_indices = Vec::new();
    let mut orig_positions = Vec::new();
    let mut orig_normals = Vec::new();

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if v0.part_id != ground_id && v0.part_id != moving_id {
            continue;
        }
        for &idx in tri {
            let u = idx as usize;
            let mapped = if remap[u] != u32::MAX {
                remap[u]
            } else {
                let new_i = pair.vertices.len() as u32;
                let v = mesh.vertices[u];
                pair.vertices.push(v);
                remap[u] = new_i;
                if v.part_id == moving_id {
                    moving_vert_indices.push(new_i as usize);
                    orig_positions.push(Vec3::from_array(v.pos));
                    orig_normals.push(Vec3::from_array(v.normal));
                }
                new_i
            };
            pair.indices.push(mapped);
        }
    }

    pair.bounds = pair.parts[0].bounds;
    pair.bounds.include_aabb(pair.parts[1].bounds);

    (pair, moving_vert_indices, orig_positions, orig_normals)
}

#[derive(Clone, Copy)]
struct TriPrim {
    a: Vec3,
    b: Vec3,
    c: Vec3,
    bounds: Aabb,
}

fn collect_part_tris(mesh: &SceneMesh, part_id: u32) -> Vec<TriPrim> {
    let mut out = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if v0.part_id != part_id {
            continue;
        }
        let a = Vec3::from_array(v0.pos);
        let b = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
        let c = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
        let mut bounds = Aabb::EMPTY;
        bounds.include_point(a);
        bounds.include_point(b);
        bounds.include_point(c);
        out.push(TriPrim { a, b, c, bounds });
    }
    out
}

fn estimate_pair_clearance(
    pair_mesh: &SceneMesh,
    moving_vert_indices: &[usize],
    moved_bounds: &Aabb,
    ground_tris: &[TriPrim],
    ground_bounds: &Aabb,
    ground_bvh: &MeshBvh,
) -> f32 {
    // Fast lower bound if AABBs are well separated
    let aabb_gap = aabb_distance(moved_bounds, ground_bounds);
    let mut best_sq = f32::INFINITY;

    let stride = (moving_vert_indices.len() / 160).max(1);
    for &vi in moving_vert_indices.iter().step_by(stride) {
        let v = pair_mesh.vertices[vi];
        let p = Vec3::from_array(v.pos);
        let n = Vec3::from_array(v.normal).normalize();

        // 1. Fast BVH outward-normal ray probe
        if let Some(hit) = ground_bvh.ray_cast(p, n, 1e-4, 50.0) {
            best_sq = best_sq.min(hit.t * hit.t);
        }

        // 2. Exact AABB-culled point-to-triangle distance against nearby ground triangles
        let d_aabb_sq = point_aabb_dist_sq(p, ground_bounds);
        if d_aabb_sq >= best_sq {
            continue;
        }
        for tri in ground_tris {
            if point_aabb_dist_sq(p, &tri.bounds) >= best_sq {
                continue;
            }
            let dsq = point_to_triangle_dist_sq(p, tri.a, tri.b, tri.c);
            if dsq < best_sq {
                best_sq = dsq;
            }
        }
    }

    if best_sq.is_finite() {
        best_sq.sqrt().max(aabb_gap)
    } else {
        aabb_gap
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

/// Exact squared distance from 3D point `p` to triangle `(a, b, c)` (Ericson, RTCD Sec. 5.1.5).
fn point_to_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f32 {
    let ab = b.sub(a);
    let ac = c.sub(a);
    let ap = p.sub(a);
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.len_sq();
    }

    let bp = p.sub(b);
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return bp.len_sq();
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let proj = a.add(ab.scale(v));
        return p.sub(proj).len_sq();
    }

    let cp = p.sub(c);
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return cp.len_sq();
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let proj = a.add(ac.scale(w));
        return p.sub(proj).len_sq();
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let proj = b.add(c.sub(b).scale(w));
        return p.sub(proj).len_sq();
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let proj = a.add(ab.scale(v)).add(ac.scale(w));
    p.sub(proj).len_sq()
}

// ============================================================================
// 2. Center-of-Mass & Convex-Hull Support Polygon Tipping Stability (`no_tipping`)
// ============================================================================

/// Static tipping stability analysis over the 2D convex hull of bottom bed-contact vertices.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TippingReport {
    pub com_mm: Vec3,
    pub support_margin_mm: f32,
    pub critical_tilt_deg: f32,
    pub stable_at_tilt: bool,
    pub tested_tilt_deg: f32,
    pub note: String,
}

/// Compute true mass-weighted 3D center of mass across all parts, build the 2D convex hull
/// of bed-contact vertices (`z <= min_z + 0.5 mm`), project gravity + optional external load
/// `(application_point_mm, force_vector_n)` onto the support plane, and compute exact signed
/// margin and critical tipping angle.
pub fn check_tipping_stability(
    mesh: &SceneMesh,
    tilt_deg: f32,
    external_load: Option<(Vec3, Vec3)>,
) -> TippingReport {
    let tested_tilt_deg = tilt_deg.clamp(0.0, 89.9);
    if mesh.vertices.is_empty() || mesh.parts.is_empty() {
        return TippingReport {
            com_mm: Vec3::ZERO,
            support_margin_mm: -1.0,
            critical_tilt_deg: 0.0,
            stable_at_tilt: false,
            tested_tilt_deg,
            note: "Empty mesh has no support polygon.".into(),
        };
    }

    // 1. Exact signed-tetrahedron volumetric centroid per part, weighted by part mass
    let (com_mm, total_mass_g) = compute_assembly_com(mesh);
    let weight_n = f64::from(total_mass_g.max(1.0)) * 1e-3 * 9.80665;

    // 2. Collect bottom bed-contact vertices (`z <= min_z + 0.5 mm`) from printed chassis parts
    //    (ignoring through-bolts / bought fasteners protruding below the mounting plane; fall back
    //    to all parts for external-only assemblies) and compute 2D CCW convex hull.
    let printed_ids: Vec<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    let use_printed = !printed_ids.is_empty();

    let min_z = mesh
        .vertices
        .iter()
        .filter(|v| !use_printed || printed_ids.contains(&v.part_id))
        .map(|v| v.pos[2])
        .fold(f32::INFINITY, f32::min);
    let contact_pts: Vec<(f64, f64)> = mesh
        .vertices
        .iter()
        .filter(|v| (!use_printed || printed_ids.contains(&v.part_id)) && v.pos[2] <= min_z + 0.5)
        .map(|v| (f64::from(v.pos[0]), f64::from(v.pos[1])))
        .collect();
    let hull = convex_hull_2d(contact_pts);

    if hull.len() < 3 {
        return TippingReport {
            com_mm,
            support_margin_mm: -1.0,
            critical_tilt_deg: 0.0,
            stable_at_tilt: false,
            tested_tilt_deg,
            note: "Degenerate support contact (fewer than 3 non-collinear bed contact vertices)."
                .into(),
        };
    }

    // 3. Project gravity + external load onto support plane z = min_z (Center of Pressure / ZMP)
    let z0 = f64::from(min_z);
    let h_com = (f64::from(com_mm.z) - z0).max(0.0);

    let mut f_down = weight_n; // -sum(F_z)
    let mut num_x = f64::from(com_mm.x) * weight_n;
    let mut num_y = f64::from(com_mm.y) * weight_n;

    if let Some((p_ext, f_ext)) = external_load {
        let h_ext = f64::from(p_ext.z) - z0;
        let fx = f64::from(f_ext.x);
        let fy = f64::from(f_ext.y);
        let fz = f64::from(f_ext.z);
        f_down += -fz;
        num_x += f64::from(p_ext.x) * (-fz) + h_ext * fx;
        num_y += f64::from(p_ext.y) * (-fz) + h_ext * fy;
    }

    if f_down <= 1e-6 {
        return TippingReport {
            com_mm,
            support_margin_mm: -10.0,
            critical_tilt_deg: 0.0,
            stable_at_tilt: false,
            tested_tilt_deg,
            note: "Upward external load exceeds assembly weight (lift-off).".into(),
        };
    }

    let cop = (num_x / f_down, num_y / f_down);
    let support_margin_mm = signed_distance_to_ccw_hull(cop, &hull) as f32;

    // 4. Exact critical tipping angle across every support-polygon edge
    let mut crit_rad = std::f64::consts::FRAC_PI_2;
    let n_hull = hull.len();
    for i in 0..n_hull {
        let a = hull[i];
        let b = hull[(i + 1) % n_hull];
        let ex = b.0 - a.0;
        let ey = b.1 - a.1;
        let elen = ex.hypot(ey);
        if elen < 1e-9 {
            continue;
        }
        // CCW hull => inward unit normal is (-ey, ex) / elen, outward is (ey, -ex) / elen
        let nin_x = -ey / elen;
        let nin_y = ex / elen;
        let nout_x = -nin_x;
        let nout_y = -nin_y;

        let d_com_e = (f64::from(com_mm.x) - a.0) * nin_x + (f64::from(com_mm.y) - a.1) * nin_y;
        let a_coeff = weight_n * d_com_e;
        let b_coeff = weight_n * h_com;

        let m_ext_e = if let Some((p_ext, f_ext)) = external_load {
            let d_ext_e =
                (f64::from(p_ext.x) - a.0) * nin_x + (f64::from(p_ext.y) - a.1) * nin_y;
            let h_ext = f64::from(p_ext.z) - z0;
            let f_out = f64::from(f_ext.x) * nout_x + f64::from(f_ext.y) * nout_y;
            (-f64::from(f_ext.z)) * d_ext_e - h_ext * f_out
        } else {
            0.0
        };

        let edge_tilt = if a_coeff + m_ext_e <= 0.0 {
            0.0
        } else {
            let r = a_coeff.hypot(b_coeff);
            if r < 1e-12 {
                std::f64::consts::FRAC_PI_2
            } else {
                let phi = a_coeff.atan2(b_coeff);
                let rhs = -m_ext_e / r;
                if rhs <= -1.0 {
                    std::f64::consts::FRAC_PI_2
                } else if rhs >= 1.0 {
                    0.0
                } else {
                    (phi - rhs.asin()).clamp(0.0, std::f64::consts::FRAC_PI_2)
                }
            }
        };

        if edge_tilt < crit_rad {
            crit_rad = edge_tilt;
        }
    }

    let critical_tilt_deg = crit_rad.to_degrees() as f32;
    let stable_at_tilt = support_margin_mm >= 0.0 && critical_tilt_deg >= tested_tilt_deg;
    let note = if stable_at_tilt {
        format!(
            "Stable at {:.1}° tilt (CoM [{:.1}, {:.1}, {:.1}] mm, support margin {:.2} mm, critical tilt {:.1}°).",
            tested_tilt_deg, com_mm.x, com_mm.y, com_mm.z, support_margin_mm, critical_tilt_deg
        )
    } else {
        format!(
            "Tips before {:.1}° tilt (CoM [{:.1}, {:.1}, {:.1}] mm, support margin {:.2} mm, critical tilt {:.1}°).",
            tested_tilt_deg, com_mm.x, com_mm.y, com_mm.z, support_margin_mm, critical_tilt_deg
        )
    };

    TippingReport {
        com_mm,
        support_margin_mm,
        critical_tilt_deg,
        stable_at_tilt,
        tested_tilt_deg,
        note,
    }
}

fn compute_assembly_com(mesh: &SceneMesh) -> (Vec3, f32) {
    let mut part_vol_sum = vec![0.0f64; mesh.parts.len()];
    let mut part_cx = vec![0.0f64; mesh.parts.len()];
    let mut part_cy = vec![0.0f64; mesh.parts.len()];
    let mut part_cz = vec![0.0f64; mesh.parts.len()];

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let Some(p_idx) = mesh.parts.iter().position(|p| p.part_id == v0.part_id) else {
            continue;
        };
        let p0 = [
            f64::from(v0.pos[0]),
            f64::from(v0.pos[1]),
            f64::from(v0.pos[2]),
        ];
        let v1 = mesh.vertices[tri[1] as usize].pos;
        let p1 = [f64::from(v1[0]), f64::from(v1[1]), f64::from(v1[2])];
        let v2 = mesh.vertices[tri[2] as usize].pos;
        let p2 = [f64::from(v2[0]), f64::from(v2[1]), f64::from(v2[2])];

        // Signed tetrahedron volume relative to origin: v0 . (v1 x v2) / 6
        let cx = p1[1] * p2[2] - p1[2] * p2[1];
        let cy = p1[2] * p2[0] - p1[0] * p2[2];
        let cz = p1[0] * p2[1] - p1[1] * p2[0];
        let vol = (p0[0] * cx + p0[1] * cy + p0[2] * cz) / 6.0;

        part_vol_sum[p_idx] += vol;
        part_cx[p_idx] += vol * 0.25 * (p0[0] + p1[0] + p2[0]);
        part_cy[p_idx] += vol * 0.25 * (p0[1] + p1[1] + p2[1]);
        part_cz[p_idx] += vol * 0.25 * (p0[2] + p1[2] + p2[2]);
    }

    let mut mass_total = 0.0f64;
    let mut com_x = 0.0f64;
    let mut com_y = 0.0f64;
    let mut com_z = 0.0f64;

    for (i, part) in mesh.parts.iter().enumerate() {
        let (px, py, pz) = if part_vol_sum[i].abs() > 1e-6 {
            (
                part_cx[i] / part_vol_sum[i],
                part_cy[i] / part_vol_sum[i],
                part_cz[i] / part_vol_sum[i],
            )
        } else {
            let c = part.bounds.center();
            (f64::from(c.x), f64::from(c.y), f64::from(c.z))
        };
        let m = if part.mass_g > 1e-4 {
            f64::from(part.mass_g)
        } else {
            (part_vol_sum[i].abs() * 1.27e-3).max(0.1)
        };
        mass_total += m;
        com_x += m * px;
        com_y += m * py;
        com_z += m * pz;
    }

    if mass_total > 1e-9 {
        (
            Vec3::new(
                (com_x / mass_total) as f32,
                (com_y / mass_total) as f32,
                (com_z / mass_total) as f32,
            ),
            mass_total as f32,
        )
    } else {
        (mesh.bounds.center(), 1.0)
    }
}

/// Andrew's monotone chain 2D CCW convex hull.
fn convex_hull_2d(mut pts: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    pts.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6);
    if pts.len() <= 2 {
        return pts;
    }

    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| -> f64 {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };

    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-9 {
            lower.pop();
        }
        lower.push(p);
    }

    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-9 {
            upper.pop();
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Signed distance from `p` to a CCW convex polygon (positive inside, negative outside).
fn signed_distance_to_ccw_hull(p: (f64, f64), hull: &[(f64, f64)]) -> f64 {
    let n = hull.len();
    let mut min_inward = f64::INFINITY;
    let mut min_seg_dist = f64::INFINITY;
    let mut inside = true;

    for i in 0..n {
        let a = hull[i];
        let b = hull[(i + 1) % n];
        let ex = b.0 - a.0;
        let ey = b.1 - a.1;
        let elen = ex.hypot(ey);
        if elen < 1e-9 {
            continue;
        }
        let nin_x = -ey / elen;
        let nin_y = ex / elen;
        let signed_d = (p.0 - a.0) * nin_x + (p.1 - a.1) * nin_y;
        if signed_d < 0.0 {
            inside = false;
        }
        if signed_d < min_inward {
            min_inward = signed_d;
        }

        // Exact point-to-segment distance for outside case
        let t = (((p.0 - a.0) * ex + (p.1 - a.1) * ey) / (elen * elen)).clamp(0.0, 1.0);
        let qx = a.0 + t * ex;
        let qy = a.1 + t * ey;
        let d = (p.0 - qx).hypot(p.1 - qy);
        if d < min_seg_dist {
            min_seg_dist = d;
        }
    }

    if inside { min_inward } else { -min_seg_dist }
}

// ============================================================================
// 3. Cantilever Snap-Fit Force & Deflection Curves
// ============================================================================

/// Tapered rectangular cantilever snap-fit specification.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SnapFitSpec {
    pub beam_length_mm: f32,
    pub base_thickness_mm: f32,
    pub tip_thickness_mm: f32,
    pub width_mm: f32,
    pub undercut_mm: f32,
    pub lead_angle_deg: f32,
    pub return_angle_deg: f32,
    pub friction_mu: f32,
    pub material: FilamentKind,
}

/// Single sample along the snap-fit insertion force-displacement curve.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SnapFitPoint {
    pub insertion_mm: f32,
    pub deflection_mm: f32,
    pub force_n: f32,
    pub max_strain_pct: f32,
}

/// Full tapered cantilever snap-fit mechanics report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SnapFitReport {
    pub peak_insertion_n: f32,
    pub retention_n: f32,
    pub max_strain_pct: f32,
    pub allowable_strain_pct: f32,
    pub passes_strain: bool,
    pub curve: Vec<SnapFitPoint>,
}

/// 8-point Gauss-Legendre nodes and weights on `[-1, 1]` for exact tapered beam integration.
const GL8_NODES: [f64; 8] = [
    -0.960_289_856_497_536_3,
    -0.796_666_477_413_626_7,
    -0.525_532_409_916_329,
    -0.183_434_642_495_649_8,
    0.183_434_642_495_649_8,
    0.525_532_409_916_329,
    0.796_666_477_413_626_7,
    0.960_289_856_497_536_3,
];
const GL8_WEIGHTS: [f64; 8] = [
    0.101_228_536_290_376_26,
    0.222_381_034_453_374_48,
    0.313_706_645_877_887_3,
    0.362_683_783_378_362,
    0.362_683_783_378_362,
    0.313_706_645_877_887_3,
    0.222_381_034_453_374_48,
    0.101_228_536_290_376_26,
];

/// Compute tapered cantilever beam stiffness, secant friction-angle mating/retention forces,
/// full insertion curve, and peak fiber strain check against filament allowable strain.
pub fn compute_snap_fit_curve(spec: &SnapFitSpec) -> SnapFitReport {
    let props = spec.material.props();
    let e_mpa = props.e_xy_mpa;
    let l = f64::from(spec.beam_length_mm.max(1.0));
    let b = f64::from(spec.width_mm.max(0.5));
    let h0 = f64::from(spec.base_thickness_mm.max(0.3));
    let h1 = f64::from(spec.tip_thickness_mm.max(0.2));
    let y_max = f64::from(spec.undercut_mm.max(0.05));
    let mu = f64::from(spec.friction_mu.clamp(0.0, 0.9));

    // 1. Exact Castigliano deflection compliance integral: C = (12 / (E * b)) * int_0^L (L - x)^2 / h(x)^3 dx
    let mut integral = 0.0f64;
    for i in 0..8 {
        let u = 0.5 * (GL8_NODES[i] + 1.0); // in [0, 1]
        let x = u * l;
        let hx = h0 + (h1 - h0) * u;
        let term = (l - x).powi(2) / hx.powi(3);
        integral += GL8_WEIGHTS[i] * term * (0.5 * l);
    }
    let k_beam = (e_mpa * b) / (12.0 * integral.max(1e-12)); // N/mm

    // 2. Peak fiber strain per unit transverse load P: max_{x in [0, L]} 6*(L - x) / (E * b * h(x)^2)
    let mut max_geom_factor = l / (h0 * h0);
    // Check interior stationary point if beam tapers strongly (h1 < 0.5 * h0)
    if (h0 - h1).abs() > 1e-6 {
        let s = (h0 - h1) / l;
        let x_star = 2.0 * l - h0 / s;
        if x_star > 0.0 && x_star < l {
            let hx = h0 - s * x_star;
            let f = (l - x_star) / (hx * hx);
            if f > max_geom_factor {
                max_geom_factor = f;
            }
        }
    }
    let strain_per_n = (6.0 * max_geom_factor) / (e_mpa * b);

    // 3. Secant friction-angle force amplification W = P * (mu + tan(a)) / (1 - mu * tan(a))
    let lead_rad = f64::from(spec.lead_angle_deg.clamp(5.0, 75.0)).to_radians();
    let ret_rad = f64::from(spec.return_angle_deg.clamp(5.0, 82.0)).to_radians();

    let secant_factor = |alpha_rad: f64| -> f64 {
        let ta = alpha_rad.tan();
        let denom = (1.0 - mu * ta).max(0.08);
        (mu + ta) / denom
    };

    let p_max = k_beam * y_max;
    let peak_insertion_n = (p_max * secant_factor(lead_rad)) as f32;
    let retention_n = (p_max * secant_factor(ret_rad)) as f32;
    let max_strain_pct = (strain_per_n * p_max * 100.0) as f32;
    let allowable_strain_pct = props.allowable_strain_pct;
    let passes_strain = max_strain_pct <= allowable_strain_pct;

    // 4. Sample full 3-phase insertion curve (lead-in ramp -> crest -> snap-down return)
    let x_lead = y_max / lead_rad.tan().max(0.1);
    let x_crest = (0.15 * x_lead).max(0.25);
    let x_ret = y_max / ret_rad.tan().max(0.1);
    let x_total = x_lead + x_crest + x_ret;

    let n_pts = 25usize;
    let mut curve = Vec::with_capacity(n_pts);
    let lead_fac = secant_factor(lead_rad);
    let ret_ta = ret_rad.tan();
    let snap_release_fac = (mu - ret_ta) / (1.0 + mu * ret_ta);

    for i in 0..n_pts {
        let s = (i as f64 / (n_pts - 1) as f64) * x_total;
        let (defl, force) = if s <= x_lead {
            let y = y_max * (s / x_lead.max(1e-6));
            (y, k_beam * y * lead_fac)
        } else if s <= x_lead + x_crest {
            (y_max, k_beam * y_max * mu)
        } else {
            let frac = ((s - x_lead - x_crest) / x_ret.max(1e-6)).clamp(0.0, 1.0);
            let y = y_max * (1.0 - frac);
            (y, k_beam * y * snap_release_fac)
        };
        let p_cur = k_beam * defl;
        let strain_pct = (strain_per_n * p_cur * 100.0) as f32;
        curve.push(SnapFitPoint {
            insertion_mm: s as f32,
            deflection_mm: defl as f32,
            force_n: force as f32,
            max_strain_pct: strain_pct,
        });
    }

    SnapFitReport {
        peak_insertion_n,
        retention_n,
        max_strain_pct,
        allowable_strain_pct,
        passes_strain,
        curve,
    }
}
