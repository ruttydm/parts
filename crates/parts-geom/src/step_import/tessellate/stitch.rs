//! Align and stitch boundary strips and refine triangles in parameter space.

use super::TessTri;
use crate::nurbs::{Vec3d, ortho_basis_d};
use crate::profile2d::Vec2;
use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};

pub(super) fn is_planar_ring(pts: &[Vec3d], origin: Vec3d, axis: Vec3d, radius: f64) -> bool {
    if pts.len() < 3 {
        return false;
    }
    let z0 = pts[0].sub(origin).dot(axis);
    let tol = (0.01 * radius).max(1e-3);
    pts.iter()
        .all(|&p| (p.sub(origin).dot(axis) - z0).abs() <= tol)
}

pub(super) fn align_rings_d(r0: &mut [Vec3d], r1: &mut [Vec3d], origin: Vec3d, axis: Vec3d) {
    let n = r0.len();
    if n < 3 || r1.len() != n {
        return;
    }
    let (u, v) = ortho_basis_d(axis);
    let ang = |p: Vec3d| -> f64 {
        let d = p.sub(origin);
        d.dot(v).atan2(d.dot(u))
    };
    let step = |ring: &[Vec3d]| -> f64 {
        let mut da = ang(ring[1]) - ang(ring[0]);
        while da > PI {
            da -= TAU;
        }
        while da < -PI {
            da += TAU;
        }
        da
    };
    if step(r0) * step(r1) < 0.0 {
        r1.reverse();
    }
    let a0 = ang(r0[0]);
    let mut best_shift = 0usize;
    let mut best_err = f64::INFINITY;
    for (idx, &p) in r1.iter().enumerate() {
        let mut da = (ang(p) - a0).abs();
        if da > PI {
            da = TAU - da;
        }
        if da < best_err {
            best_err = da;
            best_shift = idx;
        }
    }
    r1.rotate_left(best_shift);
}

pub(super) fn stitch_ring_strip(
    r0: &[Vec3d],
    r1: &[Vec3d],
    norm_fn: &dyn Fn(Vec3d) -> Vec3d,
) -> Vec<TessTri> {
    let n = r0.len();
    let mut tris = Vec::with_capacity(n * 2);
    for i in 0..n {
        let j = (i + 1) % n;
        let (a0, a1, b1, b0) = (r0[i], r0[j], r1[j], r1[i]);
        let (na0, na1, nb1, nb0) = (norm_fn(a0), norm_fn(a1), norm_fn(b1), norm_fn(b0));
        let exp_n = na0.add(na1);
        let tri_n = a1.sub(a0).cross(b1.sub(a0));
        if tri_n.dot(exp_n) >= 0.0 {
            tris.push(TessTri {
                pts: [a0, a1, b1],
                norms: [na0, na1, nb1],
            });
            tris.push(TessTri {
                pts: [a0, b1, b0],
                norms: [na0, nb1, nb0],
            });
        } else {
            tris.push(TessTri {
                pts: [a0, b1, a1],
                norms: [na0, nb1, na1],
            });
            tris.push(TessTri {
                pts: [a0, b0, b1],
                norms: [na0, nb0, nb1],
            });
        }
    }
    tris
}

pub(super) fn stitch_arc_strip(
    a: &[Vec3d],
    b: &[Vec3d],
    norm_fn: &dyn Fn(Vec3d) -> Vec3d,
) -> Vec<TessTri> {
    let n = a.len().min(b.len());
    if n < 2 {
        return Vec::new();
    }
    let mut tris = Vec::with_capacity((n - 1) * 2);
    for i in 0..(n - 1) {
        let (a0, a1, b1, b0) = (a[i], a[i + 1], b[i + 1], b[i]);
        let (na0, na1, nb1, nb0) = (norm_fn(a0), norm_fn(a1), norm_fn(b1), norm_fn(b0));
        let exp_n = na0.add(na1);
        let tri_n = a1.sub(a0).cross(b1.sub(a0));
        if tri_n.dot(exp_n) >= 0.0 {
            tris.push(TessTri {
                pts: [a0, a1, b1],
                norms: [na0, na1, nb1],
            });
            tris.push(TessTri {
                pts: [a0, b1, b0],
                norms: [na0, nb1, nb0],
            });
        } else {
            tris.push(TessTri {
                pts: [a0, b1, a1],
                norms: [na0, nb1, na1],
            });
            tris.push(TessTri {
                pts: [a0, b0, b1],
                norms: [na0, nb0, nb1],
            });
        }
    }
    tris
}

pub(super) fn unwrap_loop_winding(lp: &[Vec3d], raw_tz: &dyn Fn(Vec3d) -> (f64, f64)) -> f64 {
    if lp.len() < 2 {
        return 0.0;
    }
    let mut total = 0.0;
    let mut prev = raw_tz(lp[0]).0;
    for i in 1..=lp.len() {
        let cur = raw_tz(lp[i % lp.len()]).0;
        let mut d = cur - prev;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        total += d;
        prev = cur;
    }
    total
}

pub(super) fn unwrap_continuous_loop(
    lp: &[Vec3d],
    raw_tz: &dyn Fn(Vec3d) -> (f64, f64),
) -> Vec<(f64, f64, Vec3d)> {
    let mut out = Vec::with_capacity(lp.len());
    if lp.is_empty() {
        return out;
    }
    let (mut cur_th, z0) = raw_tz(lp[0]);
    out.push((cur_th, z0, lp[0]));
    for &p in &lp[1..] {
        let (raw_th, z) = raw_tz(p);
        let mut d = raw_th - cur_th;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        cur_th += d;
        out.push((cur_th, z, p));
    }
    out
}

type UvEdgeKey = ((i64, i64), (i64, i64));

pub(super) fn quantize_uv(p: Vec2) -> (i64, i64) {
    (
        (p.x as f64 * 100_000.0).round() as i64,
        (p.y as f64 * 100_000.0).round() as i64,
    )
}

fn uv_edge_key(a: Vec2, b: Vec2) -> UvEdgeKey {
    let ka = quantize_uv(a);
    let kb = quantize_uv(b);
    if ka < kb { (ka, kb) } else { (kb, ka) }
}

pub(super) fn collect_boundary_edge_keys(poly: &[Vec2], out: &mut HashSet<UvEdgeKey>) {
    if poly.len() < 2 {
        return;
    }
    for i in 0..poly.len() {
        out.insert(uv_edge_key(poly[i], poly[(i + 1) % poly.len()]));
    }
}

/// Conformal interior-edge midpoint bisection (zero T-junctions, preserves exact boundary vertices).
pub(super) fn refine_uv_tris_interior(
    mut tris: Vec<[Vec2; 3]>,
    boundary_edges: &HashSet<UvEdgeKey>,
    max_du: f32,
    max_dv: f32,
    max_iters: usize,
) -> Vec<[Vec2; 3]> {
    for _ in 0..max_iters {
        let mut split_mids: HashMap<UvEdgeKey, Vec2> = HashMap::new();
        for &[a, b, c] in &tris {
            for (p, q) in [(a, b), (b, c), (c, a)] {
                let ek = uv_edge_key(p, q);
                if boundary_edges.contains(&ek) {
                    continue;
                }
                if (p.x - q.x).abs() > max_du || (p.y - q.y).abs() > max_dv {
                    split_mids
                        .entry(ek)
                        .or_insert_with(|| Vec2::new(0.5 * (p.x + q.x), 0.5 * (p.y + q.y)));
                }
            }
        }
        if split_mids.is_empty() {
            break;
        }
        let mut next = Vec::with_capacity(tris.len() * 2);
        for [p0, p1, p2] in tris {
            let m01 = split_mids.get(&uv_edge_key(p0, p1)).copied();
            let m12 = split_mids.get(&uv_edge_key(p1, p2)).copied();
            let m20 = split_mids.get(&uv_edge_key(p2, p0)).copied();
            match (m01, m12, m20) {
                (None, None, None) => next.push([p0, p1, p2]),
                (Some(a), Some(b), Some(c)) => {
                    next.push([p0, a, c]);
                    next.push([a, p1, b]);
                    next.push([c, b, p2]);
                    next.push([a, b, c]);
                }
                (Some(a), None, None) => {
                    next.push([p0, a, p2]);
                    next.push([a, p1, p2]);
                }
                (None, Some(b), None) => {
                    next.push([p0, p1, b]);
                    next.push([p0, b, p2]);
                }
                (None, None, Some(c)) => {
                    next.push([p0, p1, c]);
                    next.push([c, p1, p2]);
                }
                (Some(a), Some(b), None) => {
                    next.push([a, p1, b]);
                    next.push([p0, a, b]);
                    next.push([p0, b, p2]);
                }
                (None, Some(b), Some(c)) => {
                    next.push([c, b, p2]);
                    next.push([p0, p1, b]);
                    next.push([p0, b, c]);
                }
                (Some(a), None, Some(c)) => {
                    next.push([p0, a, c]);
                    next.push([a, p1, p2]);
                    next.push([a, p2, c]);
                }
            }
        }
        tris = next;
    }
    tris
}
