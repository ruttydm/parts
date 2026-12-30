//! Deterministic three-point hypotheses followed by robust radial least squares.
use super::Bore;
use crate::Vec2;
use std::f32::consts::TAU;

fn through(a: Vec2, b: Vec2, c: Vec2) -> Option<Bore> {
    let (u, v) = (b.sub(a), c.sub(a));
    let det = 2. * u.cross(v);
    if det.abs() < 0.03 * u.len() * v.len() || det == 0. {
        return None;
    }
    let rel = u
        .perp()
        .scale(v.len_sq())
        .sub(v.perp().scale(u.len_sq()))
        .scale(1. / det);
    Some(Bore {
        center_mm: a.add(rel),
        diameter_mm: 2. * rel.len(),
    })
}

/// Fit a shared center and radius. Eliminate the radius update by centering
/// the weighted normal equations, leaving a 2x2 system for the center.
pub(super) fn refine(pts: &[Vec2], mut circle: Bore, tol: f32) -> Bore {
    for _ in 0..6 {
        let mut sum = 0.;
        let mut avg = Vec2::ZERO;
        let (mut xx, mut xy, mut yy) = (0., 0., 0.);
        let mut rhs = Vec2::ZERO;
        let mut error = 0.;
        for p in pts {
            let v = p.sub(circle.center_mm);
            let d = v.len();
            let e = d - 0.5 * circle.diameter_mm;
            if e.abs() >= tol || d < 1e-6 {
                continue;
            }
            let w = (1. - (e / tol).powi(2)).powi(2);
            let n = v.scale(1. / d);
            avg = avg.add(n.scale(w));
            xx += n.x * n.x * w;
            xy += n.x * n.y * w;
            yy += n.y * n.y * w;
            rhs = rhs.add(n.scale(e * w));
            error += e * w;
            sum += w;
        }
        if sum < 4. {
            break;
        }
        avg = avg.scale(1. / sum);
        xx -= avg.x * avg.x * sum;
        xy -= avg.x * avg.y * sum;
        yy -= avg.y * avg.y * sum;
        rhs = rhs.sub(avg.scale(error));
        let det = xx * yy - xy * xy;
        if det < 1e-5 {
            break;
        }
        let delta = Vec2::new(yy * rhs.x - xy * rhs.y, xx * rhs.y - xy * rhs.x).scale(1. / det);
        if delta.len() > tol {
            break;
        }
        circle.center_mm = circle.center_mm.add(delta);
        circle.diameter_mm += 2. * (error / sum - avg.dot(delta));
        if delta.len() < 1e-5 {
            break;
        }
    }
    circle
}

fn coverage(pts: &[Vec2], circle: Bore, tol: f32) -> u32 {
    let r = circle.diameter_mm * 0.5;
    let mut mask = 0_u64;
    for p in pts {
        let v = p.sub(circle.center_mm);
        let d = v.len();
        if d < r - tol {
            return 0;
        }
        if d < r + tol {
            let index = (v.y.atan2(v.x).rem_euclid(TAU) * 48. / TAU) as u32;
            mask |= 1 << (index % 48);
        }
    }
    mask.count_ones()
}

/// Local hypotheses keep small mounting holes observable in dense scans.
/// Require angular support and an empty interior, so an outside arc or a
/// fillet cannot silently turn into a through-hole.
pub(super) fn find_bores(pts: &[Vec2]) -> Vec<Bore> {
    let mut found: Vec<(u32, Bore)> = Vec::new();
    let (lo, hi) = pts
        .iter()
        .fold((pts[0], pts[0]), |(a, b), &p| (a.min(p), b.max(p)));
    let limit = hi.dist(lo) * 0.72;
    let mut seed = 0x5ca1_ab1e_u32;
    let mut pick = |n: usize| {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        ((seed as u64 * n as u64) >> 32) as usize
    };
    let sample: Vec<_> = pts
        .iter()
        .step_by(pts.len().div_ceil(8000))
        .copied()
        .collect();
    let n = sample.len();
    let mut neighbors = Vec::new();
    for i in 0..n.min(420) {
        let a = sample[i * n / n.min(420)];
        neighbors.clear();
        neighbors.extend(sample.iter().map(|&p| (p.sub(a).len_sq(), p)));
        let k = n.min(96);
        neighbors.select_nth_unstable_by(k - 1, |a, b| a.0.total_cmp(&b.0));
        neighbors[..k].sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        for j in 0..20 {
            let count = if j < 12 { k } else { n };
            let Some(circle) = through(a, neighbors[pick(count)].1, neighbors[pick(count)].1)
            else {
                continue;
            };
            let r = circle.diameter_mm * 0.5;
            if r < 0.24 || circle.diameter_mm > limit || !r.is_finite() {
                continue;
            }
            let tol = (0.04 * r).clamp(0.06, 0.16);
            if found.iter().any(|(_, b)| {
                b.center_mm.dist(circle.center_mm) < tol
                    && (b.diameter_mm - circle.diameter_mm).abs() < 2. * tol
            }) {
                continue;
            }
            if coverage(&sample, circle, tol * 1.6) < 16 {
                continue;
            }
            let candidate = refine(pts, circle, tol * 1.8);
            let score = coverage(pts, candidate, tol);
            if score < 18 {
                continue;
            }
            if let Some(entry) = found
                .iter_mut()
                .find(|(_, b)| b.center_mm.dist(candidate.center_mm) < r)
            {
                if score > entry.0 {
                    *entry = (score, candidate);
                }
            } else {
                found.push((score, candidate));
            }
        }
    }
    found.sort_by_key(|(score, _)| std::cmp::Reverse(*score));
    found.into_iter().map(|(_, b)| b).collect()
}
