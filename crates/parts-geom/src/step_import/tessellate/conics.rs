//! Tessellate cylinders and cones from trimmed loops and coaxial rings.

use super::stitch::{
    align_rings_d, collect_boundary_edge_keys, is_planar_ring, quantize_uv,
    refine_uv_tris_interior, stitch_arc_strip, stitch_ring_strip, unwrap_continuous_loop,
    unwrap_loop_winding,
};
use super::{GeometryContext, TessTri};
use crate::brep::adaptive_circle_segments;
use crate::nurbs::Vec3d;
use crate::profile2d::{Vec2, signed_area_2d, triangulate_polygon_with_holes};
use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};

impl GeometryContext<'_> {
    pub(super) fn tessellate_cylinder(
        &self,
        c_orig: Vec3d,
        c_ax: Vec3d,
        c_x: Vec3d,
        radius: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let c_y = c_ax.cross(c_x).normalize();
        let rad_n = |p: Vec3d| -> Vec3d {
            let d = p.sub(c_orig);
            let r = d.sub(c_ax.scale(d.dot(c_ax))).normalize();
            if same_sense { r } else { r.scale(-1.0) }
        };

        let mut loops: Vec<(bool, Vec<Vec3d>)> = Vec::new();
        for &(is_outer, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                loops.push((is_outer, pts));
            }
        }

        // Case A: Exact 2-ring full cylinder (no inner side cutouts)
        if loops.len() == 2
            && loops[0].1.len() == loops[1].1.len()
            && is_planar_ring(&loops[0].1, c_orig, c_ax, radius)
            && is_planar_ring(&loops[1].1, c_orig, c_ax, radius)
        {
            let mut r0 = loops[0].1.clone();
            let mut r1 = loops[1].1.clone();
            align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
            return stitch_ring_strip(&r0, &r1, &rad_n);
        }

        // Case B: Single outer loop with 2 conic arcs (partial arc strip OR SolidWorks 1-seam 360° cylinder!)
        if bounds.len() == 1 {
            let (_, lid, orient) = bounds[0];
            let arcs = self.loop_conic_arcs(lid, orient);
            if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let b = &arcs[1];
                let a_closed =
                    a.len() >= 4 && a[0].dist(*a.last().unwrap()) < 1e-4 * radius.max(1.0);
                let b_closed =
                    b.len() >= 4 && b[0].dist(*b.last().unwrap()) < 1e-4 * radius.max(1.0);
                if a_closed && b_closed {
                    // SolidWorks/OCCT 1-seam full 360° cylinder!
                    let mut r0 = a[..a.len() - 1].to_vec();
                    let mut r1 = b[..b.len() - 1].to_vec();
                    align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
                    return stitch_ring_strip(&r0, &r1, &rad_n);
                } else {
                    let mut b_ord = b.clone();
                    let direct_d = a[0].sub(b_ord[0]).len_sq()
                        + a.last().unwrap().sub(*b_ord.last().unwrap()).len_sq();
                    let rev_d = a[0].sub(*b_ord.last().unwrap()).len_sq()
                        + a.last().unwrap().sub(b_ord[0]).len_sq();
                    if direct_d > rev_d {
                        b_ord.reverse();
                    }
                    return stitch_arc_strip(a, &b_ord, &rad_n);
                }
            }
        }

        // Case C: General unwrapped (theta, z) cylinder with inner cutout holes or oblique cuts!
        self.tessellate_cylinder_general(c_orig, c_ax, c_x, c_y, radius, same_sense, &loops, &rad_n)
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_cylinder_general(
        &self,
        c_orig: Vec3d,
        c_ax: Vec3d,
        c_x: Vec3d,
        c_y: Vec3d,
        radius: f64,
        _same_sense: bool,
        loops: &[(bool, Vec<Vec3d>)],
        rad_n: &dyn Fn(Vec3d) -> Vec3d,
    ) -> Vec<TessTri> {
        if loops.is_empty() {
            return Vec::new();
        }
        let segs = adaptive_circle_segments(radius as f32, TAU as f32, 0.05).max(16);
        let max_dtheta = (TAU / segs as f64) as f32 * 1.35;

        let raw_tz = |p: Vec3d| -> (f64, f64) {
            let d = p.sub(c_orig);
            let z = d.dot(c_ax);
            let th = d.dot(c_y).atan2(d.dot(c_x));
            (th, z)
        };
        let from_tz = |th: f64, z: f64| -> Vec3d {
            c_orig
                .add(c_ax.scale(z))
                .add(c_x.scale(radius * th.cos()))
                .add(c_y.scale(radius * th.sin()))
        };

        // Identify full-wrap rings vs bounded hole/patch loops
        let mut full_rings: Vec<&Vec<Vec3d>> = Vec::new();
        let mut patches: Vec<(bool, &Vec<Vec3d>)> = Vec::new();
        for (is_outer, lp) in loops {
            let wind = unwrap_loop_winding(lp, &raw_tz);
            if wind.abs() > PI {
                full_rings.push(lp);
            } else {
                patches.push((*is_outer, lp));
            }
        }

        let mut lookup: HashMap<(i64, i64), Vec3d> = HashMap::new();
        let q2 = |q: Vec2| -> (i64, i64) {
            (
                (q.x as f64 * 100_000.0).round() as i64,
                (q.y as f64 * 100_000.0).round() as i64,
            )
        };

        let (outer_uv, holes_uv) = if full_rings.len() >= 2 {
            // Two full-wrap rings (top & bottom) plus optional side cutouts!
            // Pick a seam angle maximally separated from inner cutout centroids
            let mut hole_angles: Vec<f64> = patches
                .iter()
                .map(|(_, lp)| {
                    let sum = lp.iter().fold(Vec3d::ZERO, |acc, &p| acc.add(p));
                    let c = sum.scale(1.0 / lp.len() as f64);
                    raw_tz(c).0
                })
                .collect();
            hole_angles.sort_by(|a, b| a.total_cmp(b));
            let seam_th = if hole_angles.is_empty() {
                raw_tz(full_rings[0][0]).0
            } else {
                let mut best_gap = -1.0;
                let mut best_mid = 0.0;
                for i in 0..hole_angles.len() {
                    let a = hole_angles[i];
                    let b = if i + 1 < hole_angles.len() {
                        hole_angles[i + 1]
                    } else {
                        hole_angles[0] + TAU
                    };
                    if b - a > best_gap {
                        best_gap = b - a;
                        best_mid = 0.5 * (a + b);
                    }
                }
                best_mid
            };

            let ring_z = |r: &[Vec3d]| -> f64 {
                r.iter().map(|&p| raw_tz(p).1).sum::<f64>() / r.len().max(1) as f64
            };
            let (bot_ring, top_ring) = if ring_z(full_rings[0]) <= ring_z(full_rings[1]) {
                (full_rings[0], full_rings[1])
            } else {
                (full_rings[1], full_rings[0])
            };

            let sample_ring_sorted = |ring: &[Vec3d]| -> Vec<(f64, f64, Vec3d)> {
                let mut pts: Vec<(f64, f64, Vec3d)> = ring
                    .iter()
                    .map(|&p| {
                        let (mut th, z) = raw_tz(p);
                        while th < seam_th {
                            th += TAU;
                        }
                        while th >= seam_th + TAU {
                            th -= TAU;
                        }
                        (th, z, p)
                    })
                    .collect();
                pts.sort_by(|a, b| a.0.total_cmp(&b.0));
                if let Some(&(first_th, first_z, first_p)) = pts.first() {
                    pts.push((first_th + TAU, first_z, first_p));
                }
                pts
            };

            let bot_s = sample_ring_sorted(bot_ring);
            let top_s = sample_ring_sorted(top_ring);
            let mut outer = Vec::with_capacity(bot_s.len() + top_s.len());
            for &(th, z, p) in &bot_s {
                let v = Vec2::new(th as f32, z as f32);
                lookup.entry(q2(v)).or_insert(p);
                outer.push(v);
            }
            for &(th, z, p) in top_s.iter().rev() {
                let v = Vec2::new(th as f32, z as f32);
                lookup.entry(q2(v)).or_insert(p);
                outer.push(v);
            }

            let mut holes = Vec::with_capacity(patches.len());
            for (_, lp) in &patches {
                let mut h_uv = unwrap_continuous_loop(lp, &raw_tz);
                let mean_th: f64 =
                    h_uv.iter().map(|&(th, _, _)| th).sum::<f64>() / h_uv.len().max(1) as f64;
                let mut shift = 0.0;
                while mean_th + shift < seam_th {
                    shift += TAU;
                }
                while mean_th + shift >= seam_th + TAU {
                    shift -= TAU;
                }
                let mut poly = Vec::with_capacity(h_uv.len());
                for (th, z, p) in h_uv.drain(..) {
                    let v = Vec2::new((th + shift) as f32, z as f32);
                    lookup.entry(q2(v)).or_insert(p);
                    poly.push(v);
                }
                holes.push(poly);
            }
            (outer, holes)
        } else if !patches.is_empty() {
            // Bounded cylinder patch + optional inner holes
            let outer_idx = patches
                .iter()
                .position(|(is_outer, _)| *is_outer)
                .unwrap_or(0);
            let raw_outer = unwrap_continuous_loop(patches[outer_idx].1, &raw_tz);
            let outer_mid_th =
                raw_outer.iter().map(|&(th, _, _)| th).sum::<f64>() / raw_outer.len().max(1) as f64;
            let mut outer = Vec::with_capacity(raw_outer.len());
            for (th, z, p) in raw_outer {
                let v = Vec2::new(th as f32, z as f32);
                lookup.entry(q2(v)).or_insert(p);
                outer.push(v);
            }
            let mut holes = Vec::new();
            for (i, (_, lp)) in patches.iter().enumerate() {
                if i == outer_idx {
                    continue;
                }
                let raw_h = unwrap_continuous_loop(lp, &raw_tz);
                let mean_th =
                    raw_h.iter().map(|&(th, _, _)| th).sum::<f64>() / raw_h.len().max(1) as f64;
                let mut shift = 0.0;
                while mean_th + shift < outer_mid_th - PI {
                    shift += TAU;
                }
                while mean_th + shift > outer_mid_th + PI {
                    shift -= TAU;
                }
                let mut poly = Vec::with_capacity(raw_h.len());
                for (th, z, p) in raw_h {
                    let v = Vec2::new((th + shift) as f32, z as f32);
                    lookup.entry(q2(v)).or_insert(p);
                    poly.push(v);
                }
                holes.push(poly);
            }
            (outer, holes)
        } else {
            return Vec::new();
        };

        let mut bnd_edges = HashSet::new();
        collect_boundary_edge_keys(&outer_uv, &mut bnd_edges);
        for h in &holes_uv {
            collect_boundary_edge_keys(h, &mut bnd_edges);
        }

        let base_tris = triangulate_polygon_with_holes(&outer_uv, &holes_uv);
        let refined = refine_uv_tris_interior(base_tris, &bnd_edges, max_dtheta, f32::INFINITY, 5);

        let mut out = Vec::with_capacity(refined.len());
        for [a, b, c] in refined {
            let p0 = lookup
                .get(&q2(a))
                .copied()
                .unwrap_or_else(|| from_tz(a.x as f64, a.y as f64));
            let p1 = lookup
                .get(&q2(b))
                .copied()
                .unwrap_or_else(|| from_tz(b.x as f64, b.y as f64));
            let p2 = lookup
                .get(&q2(c))
                .copied()
                .unwrap_or_else(|| from_tz(c.x as f64, c.y as f64));
            let (n0, n1, n2) = (rad_n(p0), rad_n(p1), rad_n(p2));
            let exp_n = n0.add(n1).add(n2);
            if p1.sub(p0).cross(p2.sub(p0)).dot(exp_n) >= 0.0 {
                out.push(TessTri {
                    pts: [p0, p1, p2],
                    norms: [n0, n1, n2],
                });
            } else {
                out.push(TessTri {
                    pts: [p0, p2, p1],
                    norms: [n0, n2, n1],
                });
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn tessellate_cone(
        &self,
        c_orig: Vec3d,
        c_ax: Vec3d,
        c_x: Vec3d,
        r_ref: f64,
        semi: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let c_y = c_ax.cross(c_x).normalize();
        let cone_n = |p: Vec3d| -> Vec3d {
            let d = p.sub(c_orig);
            let r_vec = d.sub(c_ax.scale(d.dot(c_ax)));
            let r_dir = if r_vec.len_sq() > 1e-12 {
                r_vec.normalize()
            } else {
                c_x
            };
            let raw = r_dir
                .scale(semi.cos())
                .sub(c_ax.scale(semi.sin()))
                .normalize();
            if same_sense { raw } else { raw.scale(-1.0) }
        };
        let tan_semi = semi.tan();
        let apex_analytic = if tan_semi.abs() > 1e-7 {
            c_orig.sub(c_ax.scale(r_ref / tan_semi))
        } else {
            c_orig
        };

        let mut loops = Vec::new();
        let mut pole_pt: Option<Vec3d> = None;
        for &(_, lid, orient) in bounds {
            let (pts, vpt) = self.resolve_loop(lid, orient);
            if let Some(vp) = vpt {
                pole_pt = Some(vp);
            }
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }
        let apex = pole_pt.unwrap_or(apex_analytic);

        // 1. Two-ring frustum
        if loops.len() == 2 && loops[0].len() == loops[1].len() {
            let mut r0 = loops[0].clone();
            let mut r1 = loops[1].clone();
            align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
            return stitch_ring_strip(&r0, &r1, &cone_n);
        }

        // 2. Single ring pointed cone (1 circular edge loop + optional VERTEX_LOOP apex)
        if loops.len() == 1 {
            let (_, lid, orient) = bounds
                .iter()
                .copied()
                .find(|&(_, lid, _)| {
                    self.entities
                        .get(&lid)
                        .is_some_and(|e| e.has_sub("EDGE_LOOP") || e.has_sub("POLY_LOOP"))
                })
                .unwrap_or(bounds[0]);

            let arcs = self.loop_conic_arcs(lid, orient);
            if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let b = &arcs[1];
                let a_closed = a.len() >= 4 && a[0].dist(*a.last().unwrap()) < 1e-4;
                let b_closed = b.len() >= 4 && b[0].dist(*b.last().unwrap()) < 1e-4;
                if a_closed && b_closed {
                    let mut r0 = a[..a.len() - 1].to_vec();
                    let mut r1 = b[..b.len() - 1].to_vec();
                    align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
                    return stitch_ring_strip(&r0, &r1, &cone_n);
                } else {
                    let mut b_ord = b.clone();
                    let direct_d = a[0].sub(b_ord[0]).len_sq()
                        + a.last().unwrap().sub(*b_ord.last().unwrap()).len_sq();
                    let rev_d = a[0].sub(*b_ord.last().unwrap()).len_sq()
                        + a.last().unwrap().sub(b_ord[0]).len_sq();
                    if direct_d > rev_d {
                        b_ord.reverse();
                    }
                    return stitch_arc_strip(a, &b_ord, &cone_n);
                }
            }

            // Full pointed cone OR partial pointed cone
            if arcs.len() == 1 && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let n = a.len() - 1;
                let mut tris = Vec::with_capacity(n);
                for i in 0..n {
                    let a0 = a[i];
                    let a1 = a[i + 1];
                    let (n0, n1) = (cone_n(a0), cone_n(a1));
                    let n_apex = n0.add(n1).normalize();
                    let exp_n = n0.add(n1);
                    if a1.sub(a0).cross(apex.sub(a0)).dot(exp_n) >= 0.0 {
                        tris.push(TessTri {
                            pts: [a0, a1, apex],
                            norms: [n0, n1, n_apex],
                        });
                    } else {
                        tris.push(TessTri {
                            pts: [a0, apex, a1],
                            norms: [n0, n_apex, n1],
                        });
                    }
                }
                return tris;
            }

            // Fallback full ring fan to apex
            let ring = &loops[0];
            let n = ring.len();
            let mut tris = Vec::with_capacity(n);
            for i in 0..n {
                let a0 = ring[i];
                let a1 = ring[(i + 1) % n];
                let (n0, n1) = (cone_n(a0), cone_n(a1));
                let n_apex = n0.add(n1).normalize();
                if a1.sub(a0).cross(apex.sub(a0)).dot(n0.add(n1)) >= 0.0 {
                    tris.push(TessTri {
                        pts: [a0, a1, apex],
                        norms: [n0, n1, n_apex],
                    });
                } else {
                    tris.push(TessTri {
                        pts: [a0, apex, a1],
                        norms: [n0, n_apex, n1],
                    });
                }
            }
            return tris;
        }

        // General trimmed cone fallback: unwrap (theta, s) for cones with side holes or oblique cuts
        if !loops.is_empty() {
            let raw_ts = |p: Vec3d| -> (f64, f64) {
                let d = p.sub(c_orig);
                let s = d.dot(c_ax);
                let th = d.dot(c_y).atan2(d.dot(c_x));
                (th, s)
            };
            let from_ts = |th: f64, s: f64| -> Vec3d {
                let r = (r_ref + s * tan_semi).max(0.0);
                c_orig
                    .add(c_ax.scale(s))
                    .add(c_x.scale(r * th.cos()))
                    .add(c_y.scale(r * th.sin()))
            };
            let unwrapped = unwrap_continuous_loop(&loops[0], &raw_ts);
            let outer_uv: Vec<Vec2> = unwrapped
                .iter()
                .map(|&(th, s, _)| Vec2::new(th as f32, s as f32))
                .collect();
            if signed_area_2d(&outer_uv).abs() > 1e-4 {
                let mut lookup = HashMap::new();
                for &(th, s, p) in &unwrapped {
                    lookup
                        .entry(quantize_uv(Vec2::new(th as f32, s as f32)))
                        .or_insert(p);
                }
                let mut bnd = HashSet::new();
                collect_boundary_edge_keys(&outer_uv, &mut bnd);
                let base_tris = triangulate_polygon_with_holes(&outer_uv, &[]);
                let max_dth = (TAU / 24.0) as f32;
                let refined = refine_uv_tris_interior(base_tris, &bnd, max_dth, f32::INFINITY, 4);
                let mut out = Vec::with_capacity(refined.len());
                for [a, b, c] in refined {
                    let p0 = lookup
                        .get(&quantize_uv(a))
                        .copied()
                        .unwrap_or_else(|| from_ts(a.x as f64, a.y as f64));
                    let p1 = lookup
                        .get(&quantize_uv(b))
                        .copied()
                        .unwrap_or_else(|| from_ts(b.x as f64, b.y as f64));
                    let p2 = lookup
                        .get(&quantize_uv(c))
                        .copied()
                        .unwrap_or_else(|| from_ts(c.x as f64, c.y as f64));
                    let (n0, n1, n2) = (cone_n(p0), cone_n(p1), cone_n(p2));
                    let exp = n0.add(n1).add(n2);
                    if p1.sub(p0).cross(p2.sub(p0)).dot(exp) >= 0.0 {
                        out.push(TessTri {
                            pts: [p0, p1, p2],
                            norms: [n0, n1, n2],
                        });
                    } else {
                        out.push(TessTri {
                            pts: [p0, p2, p1],
                            norms: [n0, n2, n1],
                        });
                    }
                }
                return out;
            }
        }
        Vec::new()
    }
}
