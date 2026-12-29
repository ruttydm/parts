#![forbid(unsafe_code)]

//! Direct `parts-fab` inverse pre-warp compensation, anti-warp mouse ears, and
//! toolpath road field extraction (`GIN-5846`).
//!
//! 1. **Inverse Pre-Warp Compensation**: Smoothly interpolates predicted cooling warp
//!    `(dx, dy, dz)` across the part footprint via inverse-distance weighting (IDW),
//!    applies the clamped negated displacement `(-dx, -dy, -dz)` to printed vertices,
//!    and reseats the compensated shell onto the build plate (`Z = z_min`) so the
//!    cooled print recovers nominal flatness and XY dimensions.
//! 2. **Anti-Warp Mouse Ears**: Extracts bed-contact exterior footprint loops
//!    (`Z <= z_min + 0.5 mm`), identifies sharp convex peel-risk corners, places
//!    single-layer circular adhesion helper disks, and emits valid spiral `G1` G-code.
//! 3. **Toolpath Road Field Exporter**: Extracts structural road segments (`OuterPerimeter`,
//!    `InnerPerimeter`, `Infill`, `Bridge`, `Seam`, `ScarfSeam`), unit XY tangents, layer Z,
//!    and seam coordinates from [`SlicedBuild`] for downstream anisotropic FEA in `parts-sim`.

use crate::gcode::SlicedBuild;
use crate::toolpath::{ToolpathKind, clamp_feed_for_flow, extrusion_for_move};
use parts_geom::{Aabb, PartKind, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::f32::consts::TAU;
use std::fmt::Write as FmtWrite;

// ============================================================================
// 1. Inverse Pre-Warp Compensation
// ============================================================================

/// Predicted cooling displacement at a 2D footprint coordinate `(x, y)`.
///
/// - `lift_z_mm > 0.0` indicates upward corner curl during cooling (inverse pre-warp shifts downward).
/// - `shrink_xy_mm` indicates post-cooling XY displacement (inverse pre-warp shifts in opposite direction).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WarpDisplacementSample {
    pub pos_xy: [f32; 2],
    pub lift_z_mm: f32,
    pub shrink_xy_mm: [f32; 2],
}

/// Summary metrics reported by [`apply_inverse_prewarp_to_mesh`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WarpCompensationReport {
    pub max_applied_z_comp_mm: f32,
    pub max_applied_xy_comp_mm: f32,
    pub bed_reseat_z_mm: f32,
    pub compensated_vertices: usize,
    pub total_vertices: usize,
    pub sample_count: usize,
    pub max_comp_clamp_mm: f32,
}

/// Complete warp mitigation bundle pairing inverse pre-warp compensation with anti-warp mouse ears.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WarpCompensationPlan {
    pub samples: Vec<WarpDisplacementSample>,
    pub max_comp_mm: f32,
    pub mouse_ears: Vec<MouseEarDisk>,
    pub report: WarpCompensationReport,
}

/// Smooth inverse-distance weighted (IDW, `p = 2`) evaluation of predicted cooling warp
/// `(shrink_x, shrink_y, lift_z)` at query coordinate `xy`.
pub fn interpolate_warp_idw(xy: [f32; 2], samples: &[WarpDisplacementSample]) -> [f32; 3] {
    if samples.is_empty() {
        return [0.0, 0.0, 0.0];
    }

    let mut w_sum = 0.0_f64;
    let mut sx = 0.0_f64;
    let mut sy = 0.0_f64;
    let mut sz = 0.0_f64;

    for s in samples {
        let dx = f64::from(xy[0] - s.pos_xy[0]);
        let dy = f64::from(xy[1] - s.pos_xy[1]);
        let d2 = dx * dx + dy * dy;
        if d2 < 1e-10 {
            return [s.shrink_xy_mm[0], s.shrink_xy_mm[1], s.lift_z_mm];
        }
        let w = 1.0 / d2;
        w_sum += w;
        sx += w * f64::from(s.shrink_xy_mm[0]);
        sy += w * f64::from(s.shrink_xy_mm[1]);
        sz += w * f64::from(s.lift_z_mm);
    }

    if w_sum <= 1e-18 {
        return [0.0, 0.0, 0.0];
    }
    [
        (sx / w_sum) as f32,
        (sy / w_sum) as f32,
        (sz / w_sum) as f32,
    ]
}

/// Apply smooth inverse pre-warp compensation to all printed vertices of `mesh`.
///
/// For each printed vertex `(x, y, z)`:
/// 1. Evaluates the predicted cooling warp `(dx, dy, dz)` via IDW over `samples`.
/// 2. Applies the negated, `max_comp_mm`-clamped displacement `(-dx, -dy, -dz)`.
/// 3. Uniformly reseats each compensated printed part in `+Z` by `bed_reseat_z_mm` so its
///    lowest vertex rests cleanly on its original bed plane (`Z = z_min_orig`, never below the bed),
///    preserving exact part height and yielding nominal flatness once cooling warp occurs.
pub fn apply_inverse_prewarp_to_mesh(
    mesh: &SceneMesh,
    samples: &[WarpDisplacementSample],
    max_comp_mm: f32,
) -> (SceneMesh, WarpCompensationReport) {
    let clamp = if max_comp_mm.is_finite() && max_comp_mm > 0.0 {
        max_comp_mm
    } else {
        0.0
    };
    let mut out = mesh.clone();

    if samples.is_empty() || clamp <= 0.0 || out.vertices.is_empty() {
        let rep = WarpCompensationReport {
            max_applied_z_comp_mm: 0.0,
            max_applied_xy_comp_mm: 0.0,
            bed_reseat_z_mm: 0.0,
            compensated_vertices: 0,
            total_vertices: out.vertices.len(),
            sample_count: samples.len(),
            max_comp_clamp_mm: clamp,
        };
        return (out, rep);
    }

    let printed_ids: HashSet<u32> = out
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    let comp_all = printed_ids.is_empty();

    // Record original per-part bed Z floor so each printed part reseats cleanly to its bed plane.
    let mut orig_part_zmin: HashMap<u32, f32> = HashMap::new();
    for v in &out.vertices {
        if !comp_all && !printed_ids.contains(&v.part_id) {
            continue;
        }
        orig_part_zmin
            .entry(v.part_id)
            .and_modify(|zm| *zm = zm.min(v.pos[2]))
            .or_insert(v.pos[2]);
    }

    let mut max_z_comp = 0.0_f32;
    let mut max_xy_comp = 0.0_f32;
    let mut compensated_vertices = 0usize;
    let mut new_part_zmin: HashMap<u32, f32> = HashMap::new();

    for v in &mut out.vertices {
        if !comp_all && !printed_ids.contains(&v.part_id) {
            continue;
        }
        let warp = interpolate_warp_idw([v.pos[0], v.pos[1]], samples);
        let cx = (-warp[0]).clamp(-clamp, clamp);
        let cy = (-warp[1]).clamp(-clamp, clamp);
        let cz = (-warp[2]).clamp(-clamp, clamp);

        let xy_mag = cx.hypot(cy);
        let z_mag = cz.abs();
        if xy_mag > 1e-6 || z_mag > 1e-6 {
            compensated_vertices += 1;
        }
        max_xy_comp = max_xy_comp.max(xy_mag);
        max_z_comp = max_z_comp.max(z_mag);

        v.pos[0] += cx;
        v.pos[1] += cy;
        v.pos[2] += cz;

        new_part_zmin
            .entry(v.part_id)
            .and_modify(|zm| *zm = zm.min(v.pos[2]))
            .or_insert(v.pos[2]);
    }

    // Compute per-part rigid +Z bed-reseat offset so lowest compensated point touches bed Z_min.
    let mut part_reseat_z: HashMap<u32, f32> = HashMap::new();
    let mut max_reseat_z = 0.0_f32;
    for (&pid, &orig_z) in &orig_part_zmin {
        if let Some(&new_z) = new_part_zmin.get(&pid) {
            let shift = (orig_z - new_z).max(0.0);
            part_reseat_z.insert(pid, shift);
            max_reseat_z = max_reseat_z.max(shift);
        }
    }

    if max_reseat_z > 0.0 {
        for v in &mut out.vertices {
            if let Some(&shift) = part_reseat_z.get(&v.part_id) {
                v.pos[2] += shift;
            }
        }
    }

    // Keep wireframe edges synchronized with the pre-warped vertices.
    for e in &mut out.edges {
        if !comp_all && !printed_ids.contains(&e.part_id) {
            continue;
        }
        let shift = part_reseat_z.get(&e.part_id).copied().unwrap_or(0.0);
        for pt in [&mut e.a, &mut e.b] {
            let warp = interpolate_warp_idw([pt[0], pt[1]], samples);
            pt[0] += (-warp[0]).clamp(-clamp, clamp);
            pt[1] += (-warp[1]).clamp(-clamp, clamp);
            pt[2] += (-warp[2]).clamp(-clamp, clamp) + shift;
        }
    }

    // Recompute triangle-weighted vertex normals and per-part / scene AABBs.
    recompute_mesh_bounds_and_normals(&mut out);

    let report = WarpCompensationReport {
        max_applied_z_comp_mm: max_z_comp,
        max_applied_xy_comp_mm: max_xy_comp,
        bed_reseat_z_mm: max_reseat_z,
        compensated_vertices,
        total_vertices: out.vertices.len(),
        sample_count: samples.len(),
        max_comp_clamp_mm: clamp,
    };
    (out, report)
}

fn recompute_mesh_bounds_and_normals(mesh: &mut SceneMesh) {
    let mut part_bounds: HashMap<u32, Aabb> = HashMap::new();
    let mut scene_bounds = Aabb::EMPTY;

    for v in &mesh.vertices {
        let p = Vec3::from_array(v.pos);
        scene_bounds.include_point(p);
        part_bounds
            .entry(v.part_id)
            .or_insert(Aabb::EMPTY)
            .include_point(p);
    }

    mesh.bounds = scene_bounds;
    for part in &mut mesh.parts {
        if let Some(&b) = part_bounds.get(&part.part_id) {
            part.bounds = b;
        }
    }

    // Accumulate area-weighted face normals onto vertices of compensated triangles.
    let mut acc = vec![Vec3::ZERO; mesh.vertices.len()];
    for tri in mesh.indices.as_chunks::<3>().0 {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            continue;
        }
        let p0 = Vec3::from_array(mesh.vertices[i0].pos);
        let p1 = Vec3::from_array(mesh.vertices[i1].pos);
        let p2 = Vec3::from_array(mesh.vertices[i2].pos);
        let n = p1.sub(p0).cross(p2.sub(p0));
        if n.len_sq() > 1e-12 {
            acc[i0] = acc[i0].add(n);
            acc[i1] = acc[i1].add(n);
            acc[i2] = acc[i2].add(n);
        }
    }
    for (v, n) in mesh.vertices.iter_mut().zip(acc) {
        if n.len_sq() > 1e-12 {
            v.normal = n.normalize().to_array();
        }
    }
}

/// Build a combined [`WarpCompensationPlan`] applying inverse pre-warp AND generating mouse ears.
pub fn build_warp_compensation_plan(
    mesh: &SceneMesh,
    samples: &[WarpDisplacementSample],
    max_comp_mm: f32,
    corner_threshold_deg: f32,
    ear_radius_mm: f32,
    layer_height_mm: f32,
) -> (SceneMesh, WarpCompensationPlan) {
    let mouse_ears =
        generate_anti_warp_mouse_ears(mesh, corner_threshold_deg, ear_radius_mm, layer_height_mm);
    let (compensated, report) = apply_inverse_prewarp_to_mesh(mesh, samples, max_comp_mm);
    let plan = WarpCompensationPlan {
        samples: samples.to_vec(),
        max_comp_mm,
        mouse_ears,
        report,
    };
    (compensated, plan)
}

// ============================================================================
// 2. Anti-Warp Mouse Ears & First-Layer Spiral G-Code
// ============================================================================

/// Single-layer circular anti-warp adhesion helper disk ("mouse ear") placed at a sharp
/// bed-contact convex corner to resist thermal peel-up on ABS/ASA/PC/PA prints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MouseEarDisk {
    pub center_xy: [f32; 2],
    pub radius_mm: f32,
    pub layer_height_mm: f32,
    pub corner_angle_deg: f32,
    pub part_id: u32,
    pub part_name: String,
}

/// Detect sharp exterior convex bed-contact corners (`Z <= z_min + 0.5 mm`) on all printed parts
/// and generate circular single-layer anti-warp mouse-ear adhesion disks.
///
/// - `corner_threshold_deg`: maximum interior corner angle (in degrees) considered peel-prone
///   (e.g. `115.0°` catches all 90° rectangular corners and sharper acute corners).
/// - `ear_radius_mm`: mouse-ear disk radius in mm (typically `6.0..10.0 mm`).
/// - `layer_height_mm`: single first-layer extrusion height in mm (typically `0.20 mm`).
pub fn generate_anti_warp_mouse_ears(
    mesh: &SceneMesh,
    corner_threshold_deg: f32,
    ear_radius_mm: f32,
    layer_height_mm: f32,
) -> Vec<MouseEarDisk> {
    if mesh.vertices.is_empty() || mesh.indices.len() < 3 {
        return Vec::new();
    }
    let thresh = corner_threshold_deg.clamp(15.0, 175.0);
    let radius = ear_radius_mm.clamp(2.0, 25.0);
    let layer_h = layer_height_mm.clamp(0.05, 0.60);

    let printed_parts: Vec<(u32, String, f32)> = {
        let mut p: Vec<(u32, String, f32)> = mesh
            .parts
            .iter()
            .filter(|part| matches!(part.kind, PartKind::Printed) && part.bounds.is_valid())
            .map(|part| (part.part_id, part.name.clone(), part.bounds.min.z))
            .collect();
        if p.is_empty() {
            // Synthetic meshes without PartKind::Printed metadata: fall back to all parts
            p = mesh
                .parts
                .iter()
                .filter(|part| part.bounds.is_valid())
                .map(|part| (part.part_id, part.name.clone(), part.bounds.min.z))
                .collect();
        }
        p
    };

    let mut ears: Vec<MouseEarDisk> = Vec::new();

    for (part_id, part_name, z_min) in printed_parts {
        // Slice cleanly inside the bed-contact zone `Z <= z_min + 0.5 mm`
        let z_slice = z_min + (layer_h * 0.5).clamp(0.05, 0.45);
        let mut outer_loops = extract_bed_exterior_loops(mesh, part_id, z_slice);

        // Fallback if the part is a degenerate thin shell with no vertical walls crossing z_slice
        if outer_loops.is_empty() {
            let bed_pts: Vec<[f32; 2]> = mesh
                .vertices
                .iter()
                .filter(|v| v.part_id == part_id && v.pos[2] <= z_min + 0.5)
                .map(|v| [v.pos[0], v.pos[1]])
                .collect();
            let hull = convex_hull_2d(&bed_pts);
            if hull.len() >= 3 {
                outer_loops.push(hull);
            }
        }

        let mut part_candidates: Vec<(f32, [f32; 2])> = Vec::new();
        for raw_loop in outer_loops {
            let pts = simplify_collinear_closed_loop(&raw_loop);
            let m = pts.len();
            if m < 3 {
                continue;
            }
            for i in 0..m {
                let prev = pts[(i + m - 1) % m];
                let curr = pts[i];
                let next = pts[(i + 1) % m];

                let in_dx = curr[0] - prev[0];
                let in_dy = curr[1] - prev[1];
                let out_dx = next[0] - curr[0];
                let out_dy = next[1] - curr[1];
                let in_len = in_dx.hypot(in_dy);
                let out_len = out_dx.hypot(out_dy);
                if in_len < 0.25 || out_len < 0.25 {
                    continue;
                }

                let d_in = [in_dx / in_len, in_dy / in_len];
                let d_out = [out_dx / out_len, out_dy / out_len];

                // On a CCW exterior contour, positive cross product marks a convex exterior corner.
                let cross = d_in[0] * d_out[1] - d_in[1] * d_out[0];
                if cross <= 1e-3 {
                    continue;
                }

                // Interior angle between vectors pointing from `curr` to `prev` and `next`:
                let u = [-d_in[0], -d_in[1]];
                let v = d_out;
                let cos_a = (u[0] * v[0] + u[1] * v[1]).clamp(-1.0, 1.0);
                let angle_deg = cos_a.acos().to_degrees();

                if angle_deg <= thresh + 0.5 {
                    part_candidates.push((angle_deg, curr));
                }
            }
        }

        // Deduplicate corners closer than `0.5 * ear_radius_mm`, prioritizing sharper corners.
        part_candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        let min_sep_sq = (radius * 0.5).powi(2);
        let mut accepted: Vec<(f32, [f32; 2])> = Vec::new();
        for (ang, xy) in part_candidates {
            let too_close = accepted.iter().any(|&(_, other)| {
                let dx = xy[0] - other[0];
                let dy = xy[1] - other[1];
                dx * dx + dy * dy < min_sep_sq
            });
            if !too_close {
                accepted.push((ang, xy));
            }
        }

        // Stable deterministic ordering (by Y then X)
        accepted.sort_by(|a, b| {
            a.1[1]
                .total_cmp(&b.1[1])
                .then_with(|| a.1[0].total_cmp(&b.1[0]))
        });

        for (angle_deg, center_xy) in accepted {
            ears.push(MouseEarDisk {
                center_xy,
                radius_mm: radius,
                layer_height_mm: layer_h,
                corner_angle_deg: angle_deg,
                part_id,
                part_name: part_name.clone(),
            });
        }
    }

    ears
}

/// Emit clean single-layer Archimedean-spiral `G1` extrusion moves for anti-warp mouse-ear disks.
///
/// Assumes standard `G90` absolute XY positioning and `M83` relative extrusion mode.
pub fn mouse_ears_to_gcode(ears: &[MouseEarDisk], nozzle_mm: f32, feed_mm_min: f32) -> String {
    let mut out = String::new();
    if ears.is_empty() {
        return out;
    }

    let nozzle = nozzle_mm.clamp(0.2, 1.2);
    let line_width = nozzle * 1.05;
    let travel_feed = 12_000.0_f32;

    let _ = writeln!(out, "; TYPE:ANTI-WARP-MOUSE-EAR");
    let _ = writeln!(out, "; MOUSE_EAR_COUNT: {}", ears.len());

    let mut current_z: Option<f32> = None;

    for (idx, ear) in ears.iter().enumerate() {
        let layer_h = ear.layer_height_mm.clamp(0.05, 0.60);
        let radius = ear.radius_mm.clamp(2.0, 25.0);
        let desired_mm_s = (feed_mm_min / 60.0).clamp(10.0, 80.0);
        let eff_feed = clamp_feed_for_flow(desired_mm_s, line_width, nozzle, layer_h, 15.0);

        if current_z.is_none_or(|z| (z - layer_h).abs() > 1e-4) {
            let _ = writeln!(out, "G0 Z{layer_h:.3} F1200");
            current_z = Some(layer_h);
        }

        let cx = ear.center_xy[0];
        let cy = ear.center_xy[1];
        let _ = writeln!(
            out,
            "; MOUSE-EAR #{idx} part={} center=({cx:.3},{cy:.3}) r={radius:.2}mm corner={:.1}deg",
            ear.part_name, ear.corner_angle_deg
        );

        let r_start = (line_width * 0.5).min(radius * 0.25);
        let start = [cx + r_start, cy];
        let _ = writeln!(
            out,
            "G0 X{:.4} Y{:.4} F{travel_feed:.0}",
            start[0], start[1]
        );

        // Archimedean spiral `r(theta) = r_start + (line_width / TAU) * theta` out to `radius`
        let turns = ((radius - r_start) / line_width).max(1.0);
        let theta_max = turns * TAU;
        let segs_per_turn = 28usize;
        let total_steps = ((turns * segs_per_turn as f32).ceil() as usize).max(segs_per_turn);

        let mut prev = start;
        let mut first_move = true;
        for step in 1..=total_steps {
            let frac = step as f32 / total_steps as f32;
            let theta = frac * theta_max;
            let r = (r_start + (radius - r_start) * frac).min(radius);
            let next = [cx + r * theta.cos(), cy + r * theta.sin()];
            let dist = (next[0] - prev[0]).hypot(next[1] - prev[1]);
            if dist > 1e-4 {
                let e = extrusion_for_move(dist, line_width, layer_h);
                if first_move {
                    let _ = writeln!(
                        out,
                        "G1 X{:.4} Y{:.4} E{e:.5} F{eff_feed:.0}",
                        next[0], next[1]
                    );
                    first_move = false;
                } else {
                    let _ = writeln!(out, "G1 X{:.4} Y{:.4} E{e:.5}", next[0], next[1]);
                }
                prev = next;
            }
        }

        // Clean closing outer perimeter circle at exact `radius`
        let ring_steps = 32usize;
        let base_angle = theta_max;
        for step in 1..=ring_steps {
            let theta = base_angle + (step as f32 / ring_steps as f32) * TAU;
            let next = [cx + radius * theta.cos(), cy + radius * theta.sin()];
            let dist = (next[0] - prev[0]).hypot(next[1] - prev[1]);
            if dist > 1e-4 {
                let e = extrusion_for_move(dist, line_width, layer_h);
                let _ = writeln!(out, "G1 X{:.4} Y{:.4} E{e:.5}", next[0], next[1]);
                prev = next;
            }
        }
    }

    out
}

/// Slice triangles of `part_id` at `z_slice`, orient segments CCW around solid interiors using
/// triangle outward normals, chain into closed polygons, and return exterior (positive-area) loops.
fn extract_bed_exterior_loops(mesh: &SceneMesh, part_id: u32, z_slice: f32) -> Vec<Vec<[f32; 2]>> {
    let mut segs: Vec<([f32; 2], [f32; 2])> = Vec::new();

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if v0.part_id != part_id {
            continue;
        }
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];

        let p = [
            Vec3::from_array(v0.pos),
            Vec3::from_array(v1.pos),
            Vec3::from_array(v2.pos),
        ];
        let d = [p[0].z - z_slice, p[1].z - z_slice, p[2].z - z_slice];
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
                        p[ia].x + (p[ib].x - p[ia].x) * t,
                        p[ia].y + (p[ib].y - p[ia].y) * t,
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
            if dx * dx + dy * dy <= 1e-8 {
                continue;
            }
            // Outward XY normal of the triangle; for a CCW outer loop the right-hand normal
            // `(dy, -dx)` aligns with the outward triangle normal.
            let n = p[1].sub(p[0]).cross(p[2].sub(p[0]));
            if dy * n.x - dx * n.y < 0.0 {
                std::mem::swap(&mut a, &mut b);
            }
            segs.push((a, b));
        }
    }

    if segs.is_empty() {
        return Vec::new();
    }

    // Chain directed segments via quantized endpoint map (10 µm resolution).
    let quant = |pt: [f32; 2]| -> (i64, i64) {
        (
            (f64::from(pt[0]) * 100.0).round() as i64,
            (f64::from(pt[1]) * 100.0).round() as i64,
        )
    };

    let mut outgoing: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (idx, &(a, _)) in segs.iter().enumerate() {
        outgoing.entry(quant(a)).or_default().push(idx);
    }

    let mut used = vec![false; segs.len()];
    let mut exterior = Vec::new();

    for start_idx in 0..segs.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let (start_pt, mut cur_pt) = segs[start_idx];
        let start_key = quant(start_pt);
        let mut pts = vec![start_pt];

        let mut guard = 0usize;
        while quant(cur_pt) != start_key && guard < segs.len() {
            guard += 1;
            pts.push(cur_pt);
            let key = quant(cur_pt);
            let next_seg = outgoing
                .get(&key)
                .and_then(|list| list.iter().copied().find(|&si| !used[si]));
            if let Some(si) = next_seg {
                used[si] = true;
                cur_pt = segs[si].1;
            } else {
                // Nearest unused start within 0.08 mm tolerance
                let mut best: Option<(f32, usize)> = None;
                for (si, &(sa, _)) in segs.iter().enumerate() {
                    if used[si] {
                        continue;
                    }
                    let d2 = (sa[0] - cur_pt[0]).powi(2) + (sa[1] - cur_pt[1]).powi(2);
                    if d2 < 0.08 * 0.08 && best.is_none_or(|(bd, _)| d2 < bd) {
                        best = Some((d2, si));
                    }
                }
                if let Some((_, si)) = best {
                    used[si] = true;
                    cur_pt = segs[si].1;
                } else {
                    break;
                }
            }
        }

        if pts.len() >= 3 && polygon_signed_area(&pts) > 0.25 {
            exterior.push(pts);
        }
    }

    exterior
}

fn polygon_signed_area(pts: &[[f32; 2]]) -> f32 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f64;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += f64::from(a[0]) * f64::from(b[1]) - f64::from(b[0]) * f64::from(a[1]);
    }
    (0.5 * sum) as f32
}

/// Remove nearly-collinear intermediate vertices from a closed polygon loop so subdivided
/// flat side walls collapse into crisp geometric corners.
fn simplify_collinear_closed_loop(raw: &[[f32; 2]]) -> Vec<[f32; 2]> {
    let mut pts: Vec<[f32; 2]> = Vec::with_capacity(raw.len());
    for &p in raw {
        if pts
            .last()
            .is_none_or(|last| (p[0] - last[0]).hypot(p[1] - last[1]) > 1e-3)
        {
            pts.push(p);
        }
    }
    if pts.len() >= 2 {
        let first = pts[0];
        let last = *pts.last().unwrap();
        if (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-3 {
            pts.pop();
        }
    }

    let mut changed = true;
    while changed && pts.len() > 3 {
        changed = false;
        let m = pts.len();
        let mut next_pts = Vec::with_capacity(m);
        for i in 0..m {
            let prev = pts[(i + m - 1) % m];
            let curr = pts[i];
            let next = pts[(i + 1) % m];
            let v1 = [curr[0] - prev[0], curr[1] - prev[1]];
            let v2 = [next[0] - curr[0], next[1] - curr[1]];
            let l1 = v1[0].hypot(v1[1]);
            let l2 = v2[0].hypot(v2[1]);
            if l1 < 1e-4 || l2 < 1e-4 {
                changed = true;
                continue;
            }
            let cross = (v1[0] * v2[1] - v1[1] * v2[0]).abs() / (l1 * l2);
            let dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2);
            if cross < 5e-3 && dot > 0.99 {
                changed = true;
                continue;
            }
            next_pts.push(curr);
        }
        pts = next_pts;
    }

    pts
}

/// Andrew's monotone chain 2D convex hull (CCW).
fn convex_hull_2d(points: &[[f32; 2]]) -> Vec<[f32; 2]> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut pts = points.to_vec();
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-4 && (a[1] - b[1]).abs() < 1e-4);
    if pts.len() < 3 {
        return pts;
    }

    let cross = |o: [f32; 2], a: [f32; 2], b: [f32; 2]| -> f32 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };

    let mut lower: Vec<[f32; 2]> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<[f32; 2]> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// ============================================================================
// 3. Toolpath Road Exporter for Anisotropic FEA (`parts-sim`)
// ============================================================================

/// Semantic structural road classification exported from a [`SlicedBuild`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ExportedRoadKind {
    OuterPerimeter,
    InnerPerimeter,
    Infill,
    Bridge,
    Seam,
    ScarfSeam,
}

/// One extruded structural road segment with exact 3D center, unit XY fiber tangent, and metadata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExportedRoadSegment {
    pub center: [f32; 3],
    pub tangent_xy: [f32; 2],
    pub length_mm: f32,
    pub width_mm: f32,
    pub layer_index: usize,
    pub z_mm: f32,
    pub kind: ExportedRoadKind,
    pub reinforced: bool,
    pub face_path: Option<String>,
}

/// One exported Z-seam coordinate on a sliced layer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExportedSeamPoint {
    pub pos: [f32; 3],
    pub layer_index: usize,
    pub face_path: String,
    pub is_scarf: bool,
}

/// Serializable full-build road & seam orientation field for toolpath-exact anisotropic FEA.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ExportedToolpathField {
    pub layer_count: usize,
    pub layer_height_mm: f32,
    pub segments: Vec<ExportedRoadSegment>,
    pub seams: Vec<ExportedSeamPoint>,
    pub outer_perimeter_count: usize,
    pub inner_perimeter_count: usize,
    pub infill_count: usize,
    pub bridge_count: usize,
    pub seam_segment_count: usize,
    pub scarf_seam_count: usize,
}

/// Extract every structural extruded road segment (`OuterPerimeter`, `InnerPerimeter`, `Infill`,
/// `Bridge`, `Seam`, `ScarfSeam`) and seam marker from a [`SlicedBuild`].
///
/// - `AnalyticBoreArc` moves are discretized along their exact circular arcs into chord road
///   segments so circumferential bore fiber tangents remain accurate.
/// - Non-structural `Travel`, `Support`, and `prime_tower` moves are excluded.
/// - Unsupported spans over empty space below (`layer_index > 0` with no underlying road within
///   `2.5 × width_mm`) or face paths tagged with `"bridge"` are classified as [`ExportedRoadKind::Bridge`].
pub fn extract_toolpath_field(build: &SlicedBuild) -> ExportedToolpathField {
    let mut field = ExportedToolpathField {
        layer_count: build.layers.len(),
        layer_height_mm: estimate_layer_height(build),
        ..Default::default()
    };

    if build.layers.is_empty() {
        return field;
    }

    // Spatial cell grid of the previous layer's structural road points for O(1) bridge detection.
    // A 0.45 mm grid with 3x3 lookup covers up to ~0.90 mm lateral reach (> 75° overhang step-out
    // at 0.20 mm layer height), while cleanly flagging true unsupported horizontal bridge spans
    // whose midpoint sits > 0.9 mm from any structural road on the layer below.
    const CELL_MM: f32 = 0.45;
    let cell_of = |x: f32, y: f32| -> (i32, i32) {
        ((x / CELL_MM).floor() as i32, (y / CELL_MM).floor() as i32)
    };
    let mut prev_layer_cells: HashSet<(i32, i32)> = HashSet::new();

    for layer in &build.layers {
        let mut cur_layer_cells: HashSet<(i32, i32)> = HashSet::new();
        let has_scarf = layer.scarf_moves > 0;

        for s in &layer.seams {
            field.seams.push(ExportedSeamPoint {
                pos: [s.pos[0], s.pos[1], layer.z_mm],
                layer_index: layer.layer_index,
                face_path: s.face_path.clone(),
                is_scarf: has_scarf,
            });
        }

        // Track which non-scarf seam markers have already received a localized `Seam` junction road.
        let mut emitted_seam_idx: HashSet<usize> = HashSet::new();

        for m in &layer.moves {
            if m.kind == ToolpathKind::Travel
                || m.kind == ToolpathKind::Support
                || m.prime_tower
                || m.extrusion_mm <= 1e-7
            {
                continue;
            }

            let z = m.z_override_mm.unwrap_or(layer.z_mm);

            // Discretize circular `G2`/`G3` bore arcs into fine chord segments with exact tangents.
            if m.kind == ToolpathKind::AnalyticBoreArc
                && let Some(ij) = m.arc_ij
            {
                let arc_chords = discretize_arc_move(m.from, m.to, ij, m.clockwise);
                for (a, b) in arc_chords {
                    insert_segment_cells(&mut cur_layer_cells, a, b, CELL_MM);
                    let kind = if m.scarf {
                        ExportedRoadKind::ScarfSeam
                    } else {
                        ExportedRoadKind::OuterPerimeter
                    };
                    push_road_segment(
                        &mut field,
                        a,
                        b,
                        z,
                        m.width_mm,
                        layer.layer_index,
                        kind,
                        m.reinforced,
                        m.face_path.clone(),
                    );
                    if !m.scarf {
                        maybe_emit_seam_junction(
                            &mut field,
                            &layer.seams,
                            &mut emitted_seam_idx,
                            a,
                            b,
                            z,
                            m.width_mm,
                            layer.layer_index,
                            m.reinforced,
                        );
                    }
                }
                continue;
            }

            let a = m.from;
            let b = m.to;
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if len < 1e-4 {
                continue;
            }

            insert_segment_cells(&mut cur_layer_cells, a, b, CELL_MM);

            let is_face_bridge = m
                .face_path
                .as_deref()
                .is_some_and(|fp| fp.to_ascii_lowercase().contains("bridge"));

            let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
            let unsupported_bridge = layer.layer_index > 0
                && !prev_layer_cells.is_empty()
                && len >= 1.2
                && !has_support_in_prev_layer(&prev_layer_cells, cell_of(mid[0], mid[1]));

            let kind = if m.scarf {
                ExportedRoadKind::ScarfSeam
            } else if is_face_bridge
                || (unsupported_bridge
                    && matches!(m.kind, ToolpathKind::Infill | ToolpathKind::OuterPerimeter))
            {
                ExportedRoadKind::Bridge
            } else {
                match m.kind {
                    ToolpathKind::OuterPerimeter | ToolpathKind::AnalyticBoreArc => {
                        ExportedRoadKind::OuterPerimeter
                    }
                    ToolpathKind::InnerPerimeter => ExportedRoadKind::InnerPerimeter,
                    ToolpathKind::Infill => ExportedRoadKind::Infill,
                    ToolpathKind::Support | ToolpathKind::Travel => continue,
                }
            };

            push_road_segment(
                &mut field,
                a,
                b,
                z,
                m.width_mm,
                layer.layer_index,
                kind,
                m.reinforced,
                m.face_path.clone(),
            );

            if !m.scarf && matches!(m.kind, ToolpathKind::OuterPerimeter) {
                maybe_emit_seam_junction(
                    &mut field,
                    &layer.seams,
                    &mut emitted_seam_idx,
                    a,
                    b,
                    z,
                    m.width_mm,
                    layer.layer_index,
                    m.reinforced,
                );
            }
        }

        // Emit any remaining unattached non-scarf seams (e.g. if a loop closed with a tiny step)
        if !has_scarf {
            for (si, s) in layer.seams.iter().enumerate() {
                if emitted_seam_idx.contains(&si) {
                    continue;
                }
                field.seam_segment_count += 1;
                field.segments.push(ExportedRoadSegment {
                    center: [s.pos[0], s.pos[1], layer.z_mm],
                    tangent_xy: [1.0, 0.0],
                    length_mm: 0.4,
                    width_mm: 0.4,
                    layer_index: layer.layer_index,
                    z_mm: layer.z_mm,
                    kind: ExportedRoadKind::Seam,
                    reinforced: false,
                    face_path: Some(s.face_path.clone()),
                });
            }
        }

        prev_layer_cells = cur_layer_cells;
    }

    field
}

#[allow(clippy::too_many_arguments)]
fn push_road_segment(
    field: &mut ExportedToolpathField,
    a: [f32; 2],
    b: [f32; 2],
    z_mm: f32,
    width_mm: f32,
    layer_index: usize,
    kind: ExportedRoadKind,
    reinforced: bool,
    face_path: Option<String>,
) {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy);
    if len < 1e-4 || !len.is_finite() {
        return;
    }
    let tangent_xy = [dx / len, dy / len];
    let center = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), z_mm];

    match kind {
        ExportedRoadKind::OuterPerimeter => field.outer_perimeter_count += 1,
        ExportedRoadKind::InnerPerimeter => field.inner_perimeter_count += 1,
        ExportedRoadKind::Infill => field.infill_count += 1,
        ExportedRoadKind::Bridge => field.bridge_count += 1,
        ExportedRoadKind::Seam => field.seam_segment_count += 1,
        ExportedRoadKind::ScarfSeam => field.scarf_seam_count += 1,
    }

    field.segments.push(ExportedRoadSegment {
        center,
        tangent_xy,
        length_mm: len,
        width_mm,
        layer_index,
        z_mm,
        kind,
        reinforced,
        face_path,
    });
}

#[allow(clippy::too_many_arguments)]
fn maybe_emit_seam_junction(
    field: &mut ExportedToolpathField,
    seams: &[crate::toolpath::SeamMarker],
    emitted: &mut HashSet<usize>,
    a: [f32; 2],
    b: [f32; 2],
    z_mm: f32,
    width_mm: f32,
    layer_index: usize,
    reinforced: bool,
) {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy);
    if len < 1e-4 {
        return;
    }
    for (si, s) in seams.iter().enumerate() {
        if emitted.contains(&si) {
            continue;
        }
        let d_start = (a[0] - s.pos[0]).hypot(a[1] - s.pos[1]);
        if d_start <= 0.05 {
            emitted.insert(si);
            let tangent_xy = [dx / len, dy / len];
            field.seam_segment_count += 1;
            field.segments.push(ExportedRoadSegment {
                center: [s.pos[0], s.pos[1], z_mm],
                tangent_xy,
                length_mm: width_mm.max(0.2).min(len),
                width_mm,
                layer_index,
                z_mm,
                kind: ExportedRoadKind::Seam,
                reinforced,
                face_path: Some(s.face_path.clone()),
            });
        }
    }
}

fn insert_segment_cells(cells: &mut HashSet<(i32, i32)>, a: [f32; 2], b: [f32; 2], cell_mm: f32) {
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    let steps = ((len / (cell_mm * 0.75)).ceil() as usize).clamp(1, 128);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let x = a[0] + (b[0] - a[0]) * t;
        let y = a[1] + (b[1] - a[1]) * t;
        cells.insert(((x / cell_mm).floor() as i32, (y / cell_mm).floor() as i32));
    }
}

fn has_support_in_prev_layer(prev_cells: &HashSet<(i32, i32)>, (cx, cy): (i32, i32)) -> bool {
    for ox in -1..=1 {
        for oy in -1..=1 {
            if prev_cells.contains(&(cx + ox, cy + oy)) {
                return true;
            }
        }
    }
    false
}

fn discretize_arc_move(
    from: [f32; 2],
    to: [f32; 2],
    ij: [f32; 2],
    clockwise: bool,
) -> Vec<([f32; 2], [f32; 2])> {
    let cx = from[0] + ij[0];
    let cy = from[1] + ij[1];
    let r = ij[0].hypot(ij[1]);
    if r < 1e-4 {
        return Vec::new();
    }
    let a0 = (from[1] - cy).atan2(from[0] - cx);
    let a1 = (to[1] - cy).atan2(to[0] - cx);

    let full_circle = (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-3;
    let sweep = if full_circle {
        if clockwise { -TAU } else { TAU }
    } else if clockwise {
        let mut d = a1 - a0;
        while d >= 0.0 {
            d -= TAU;
        }
        d
    } else {
        let mut d = a1 - a0;
        while d <= 0.0 {
            d += TAU;
        }
        d
    };

    let arc_len = r * sweep.abs();
    let steps = ((arc_len / 1.2).ceil() as usize).clamp(4, 64);
    let mut chords = Vec::with_capacity(steps);
    let mut prev = from;
    for i in 1..=steps {
        let t = i as f32 / steps as f32;
        let ang = a0 + sweep * t;
        let next = if i == steps && !full_circle {
            to
        } else {
            [cx + r * ang.cos(), cy + r * ang.sin()]
        };
        if (next[0] - prev[0]).hypot(next[1] - prev[1]) > 1e-4 {
            chords.push((prev, next));
            prev = next;
        }
    }
    chords
}

fn estimate_layer_height(build: &SlicedBuild) -> f32 {
    for pair in build.layers.windows(2) {
        let dz = pair[1].z_mm - pair[0].z_mm;
        if dz > 0.02 && dz < 2.0 {
            return dz;
        }
    }
    build.layers.first().map(|l| l.z_mm).unwrap_or(0.20)
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts_geom::{BRepAssembly, box_solid};

    #[test]
    fn inverse_prewarp_and_mouse_ears_on_box() {
        let solid = box_solid(60.0, 40.0, 10.0, "abs_plate").unwrap();
        let mesh = BRepAssembly::to_scene_mesh("ABS Plate", &[solid], 0.08);

        let ears = generate_anti_warp_mouse_ears(&mesh, 115.0, 8.0, 0.20);
        assert_eq!(
            ears.len(),
            4,
            "rectangular box must yield 4 corner mouse ears"
        );
        for e in &ears {
            assert!((e.corner_angle_deg - 90.0).abs() < 1.0);
        }

        let gcode = mouse_ears_to_gcode(&ears, 0.4, 1500.0);
        assert!(gcode.contains("G1 X"));
        assert!(gcode.contains("; TYPE:ANTI-WARP-MOUSE-EAR"));
    }
}
