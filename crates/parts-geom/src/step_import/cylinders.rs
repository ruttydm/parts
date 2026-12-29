//! Fit analytic cylinders to faceted geometry and merge split cylindrical faces.

use super::is_unnamed_or_generic_face;
use super::tessellate::{TessFace, TessTri};
use crate::nurbs::{Vec3d, ortho_basis_d};
use crate::{SurfaceKind, Vec3};
use std::f64::consts::TAU;

/// Detect if a multi-triangle planar face group (e.g. from faceted `export_scene_step` of
/// `bearing_block`) actually lies on an exact cylinder (or coaxial counterbored cylinder + annular
/// shelf), upgrading its `SurfaceKind` cleanly!
pub(super) fn try_upgrade_faceted_cylinder(tris: &[TessTri]) -> Option<(f32, Vec3)> {
    if tris.len() < 16 {
        return None;
    }

    // Collect triangle normals
    let mut tri_normals: Vec<(usize, Vec3d)> = Vec::with_capacity(tris.len());
    for (ti, t) in tris.iter().enumerate() {
        let n = t.pts[1].sub(t.pts[0]).cross(t.pts[2].sub(t.pts[0]));
        if n.len_sq() > 1e-12 {
            tri_normals.push((ti, n.normalize()));
        }
    }
    if tri_normals.len() < 16 {
        return None;
    }

    // Estimate dominant cylinder axis from cross products of pairs of triangle normals
    let mut axis_votes: Vec<(Vec3d, usize)> = Vec::new();
    let step = (tri_normals.len() / 24).max(1);
    for a in (0..tri_normals.len()).step_by(step) {
        let na = tri_normals[a].1;
        for b in ((a + 1)..tri_normals.len()).step_by(step) {
            let cr = na.cross(tri_normals[b].1);
            if cr.len() > 0.25 {
                let d = canonical_axis_d(cr.normalize());
                if let Some(slot) = axis_votes
                    .iter_mut()
                    .find(|(ax, _)| ax.dot(d).abs() > 0.995)
                {
                    slot.1 += 1;
                } else {
                    axis_votes.push((d, 1));
                }
            }
        }
    }
    let axis = axis_votes
        .into_iter()
        .max_by_key(|&(_, cnt)| cnt)
        .filter(|&(_, cnt)| cnt >= 3)
        .map(|(ax, _)| ax)?;

    // Separate radial cylinder triangles (|n · axis| < 0.03) from optional perpendicular shelf triangles (|n · axis| > 0.95)
    let mut radial_tris: Vec<usize> = Vec::new();
    let mut shelf_tris = 0usize;
    for &(ti, n) in &tri_normals {
        let d = n.dot(axis).abs();
        if d < 0.03 {
            radial_tris.push(ti);
        } else if d > 0.95 {
            shelf_tris += 1;
        } else {
            // Sloped / oblique triangles -> not a pure cylinder or counterbore
            return None;
        }
    }
    if radial_tris.len() < 16 || radial_tris.len() * 2 < tri_normals.len() {
        return None;
    }

    let (u, v) = ortho_basis_d(axis);

    // Helper: check if a subset of radial triangles lies on a clean single cylinder around (cx, cy, r)
    let check_cyl_subset = |subset: &[usize]| -> Option<(f64, f64, f64)> {
        if subset.len() < 16 {
            return None;
        }
        let mut pts_2d: Vec<(f64, f64)> = Vec::with_capacity(subset.len() * 3);
        for &ti in subset {
            for &p in &tris[ti].pts {
                pts_2d.push((p.dot(u), p.dot(v)));
            }
        }
        let (cx, cy, r) = fit_circle_2d(&pts_2d)?;
        if r < 0.25 || !r.is_finite() {
            return None;
        }
        let tol = (0.012 * r).max(0.025);
        if !pts_2d
            .iter()
            .all(|&(px, py)| ((px - cx).hypot(py - cy) - r).abs() <= tol)
        {
            return None;
        }
        let mut min_dot = 1.0f64;
        let mut sign_sum = 0.0f64;
        let mut angles = Vec::with_capacity(subset.len());
        for &ti in subset {
            let t = &tris[ti];
            let cen = t.pts[0].add(t.pts[1]).add(t.pts[2]).scale(1.0 / 3.0);
            let n = t.pts[1]
                .sub(t.pts[0])
                .cross(t.pts[2].sub(t.pts[0]))
                .normalize();
            let rx = cen.dot(u) - cx;
            let ry = cen.dot(v) - cy;
            let rl = rx.hypot(ry);
            if rl < 1e-6 {
                return None;
            }
            let rad_vec = u.scale(rx / rl).add(v.scale(ry / rl));
            let d = n.dot(rad_vec);
            min_dot = min_dot.min(d.abs());
            sign_sum += d;
            angles.push(ry.atan2(rx));
        }
        if min_dot < 0.96 || sign_sum.abs() < 0.9 * subset.len() as f64 {
            return None;
        }
        angles.sort_by(|a, b| a.total_cmp(b));
        let mut max_gap = 0.0f64;
        for i in 0..angles.len() {
            let g = if i + 1 < angles.len() {
                angles[i + 1] - angles[i]
            } else {
                angles[0] + TAU - angles[i]
            };
            max_gap = max_gap.max(g);
        }
        if TAU - max_gap < 1.4 {
            return None;
        }
        Some((cx, cy, r))
    };

    // Fast path: all radial triangles form one exact cylinder
    if let Some((_, _, r)) = check_cyl_subset(&radial_tris) {
        return Some((r as f32, axis.to_vec3().normalize()));
    }

    // Coaxial stepped / counterbored face (e.g. bearing_block housing.mounts[left] with through-bore + cbore + shelf):
    // Group radial triangles by axial Z-band (split by shelf) and check coaxiality!
    if shelf_tris > 0 {
        let mut bands: Vec<(f64, Vec<usize>)> = Vec::new();
        for &ti in &radial_tris {
            let t = &tris[ti];
            let s_mid = (t.pts[0].dot(axis) + t.pts[1].dot(axis) + t.pts[2].dot(axis)) / 3.0;
            if let Some(b) = bands.iter_mut().find(|(bs, _)| (*bs - s_mid).abs() < 0.5) {
                b.1.push(ti);
            } else {
                bands.push((s_mid, vec![ti]));
            }
        }
        let mut fitted: Vec<(f64, f64, f64)> = Vec::new();
        for (_, sub) in bands {
            if let Some(f) = check_cyl_subset(&sub) {
                fitted.push(f);
            }
        }
        if !fitted.is_empty() {
            // Pick smallest coaxial cylinder (the main fastener bore radius)
            let best = fitted
                .iter()
                .min_by(|a, b| a.2.total_cmp(&b.2))
                .copied()
                .unwrap();
            let all_coaxial = fitted
                .iter()
                .all(|&(cx, cy, _)| (cx - best.0).hypot(cy - best.1) < 0.15);
            if all_coaxial {
                return Some((best.2 as f32, axis.to_vec3().normalize()));
            }
        }
    }

    None
}

fn fit_circle_2d(pts: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    let n = pts.len() as f64;
    if pts.len() < 3 {
        return None;
    }
    let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
    let my = pts.iter().map(|p| p.1).sum::<f64>() / n;
    let mut suu = 0.0;
    let mut suv = 0.0;
    let mut svv = 0.0;
    let mut suuu = 0.0;
    let mut svvv = 0.0;
    let mut suvv = 0.0;
    let mut svuu = 0.0;
    for &(x, y) in pts {
        let u = x - mx;
        let v = y - my;
        let u2 = u * u;
        let v2 = v * v;
        suu += u2;
        suv += u * v;
        svv += v2;
        suuu += u2 * u;
        svvv += v2 * v;
        suvv += u * v2;
        svuu += v * u2;
    }
    let det = suu * svv - suv * suv;
    if det.abs() < 1e-12 {
        return None;
    }
    let rhs1 = 0.5 * (suuu + suvv);
    let rhs2 = 0.5 * (svvv + svuu);
    let uc = (rhs1 * svv - rhs2 * suv) / det;
    let vc = (suu * rhs2 - suv * rhs1) / det;
    let r = (uc * uc + vc * vc + (suu + svv) / n).sqrt();
    Some((mx + uc, my + vc, r))
}

fn canonical_axis_d(ax: Vec3d) -> Vec3d {
    let a = ax.normalize();
    if a.z < -1e-4 || (a.z.abs() <= 1e-4 && (a.y < -1e-4 || (a.y.abs() <= 1e-4 && a.x < 0.0))) {
        a.scale(-1.0)
    } else {
        a
    }
}

/// Merge unnamed coaxial split-cylinder halves (e.g. SolidWorks/OCCT 180° + 180° split bores/bosses)
/// sharing identical axis, radius, inward/outward orientation, axial span, and color.
pub(super) fn merge_split_unnamed_cylinders(faces: Vec<TessFace>) -> Vec<TessFace> {
    let mut out: Vec<TessFace> = Vec::with_capacity(faces.len());
    for face in faces {
        let is_unnamed = is_unnamed_or_generic_face(face.raw_name.as_deref());
        if is_unnamed
            && let SurfaceKind::Cylinder { radius, axis } = face.kind
            && let (Some(inward), Some(orig)) = (face.cyl_inward_hint, face.cyl_origin_local)
            && !face.tris.is_empty()
        {
            let ax_d = canonical_axis_d(Vec3d::from_vec3(axis));
            let (s_min, s_max) = tris_axial_span(&face.tris, ax_d);
            let mut merged_into = None;
            for (idx, prev) in out.iter().enumerate() {
                if !is_unnamed_or_generic_face(prev.raw_name.as_deref()) {
                    continue;
                }
                if let SurfaceKind::Cylinder {
                    radius: pr,
                    axis: pax,
                } = prev.kind
                    && prev.cyl_inward_hint == Some(inward)
                    && let Some(porig) = prev.cyl_origin_local
                {
                    let pax_d = canonical_axis_d(Vec3d::from_vec3(pax));
                    if ax_d.dot(pax_d).abs() < 0.998 {
                        continue;
                    }
                    if (radius - pr).abs() > (0.01 * radius).max(0.03) {
                        continue;
                    }
                    let d = orig.sub(porig);
                    let perp = d.sub(pax_d.scale(d.dot(pax_d))).len();
                    if perp > (0.02 * radius as f64).max(0.05) {
                        continue;
                    }
                    let (ps_min, ps_max) = tris_axial_span(&prev.tris, pax_d);
                    if s_max < ps_min - 0.1 || ps_max < s_min - 0.1 {
                        continue;
                    }
                    let col_diff = (face.color[0] - prev.color[0]).abs()
                        + (face.color[1] - prev.color[1]).abs()
                        + (face.color[2] - prev.color[2]).abs();
                    if col_diff > 0.05 {
                        continue;
                    }
                    merged_into = Some(idx);
                    break;
                }
            }
            if let Some(idx) = merged_into {
                out[idx].tris.extend(face.tris);
                continue;
            }
        }
        out.push(face);
    }
    out
}

fn tris_axial_span(tris: &[TessTri], axis: Vec3d) -> (f64, f64) {
    let mut mn = f64::INFINITY;
    let mut mx = f64::NEG_INFINITY;
    for t in tris {
        for &p in &t.pts {
            let s = p.dot(axis);
            mn = mn.min(s);
            mx = mx.max(s);
        }
    }
    (mn, mx)
}
