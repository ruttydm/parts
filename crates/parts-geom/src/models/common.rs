//! Shared material properties, parameter diffs and polygon triangulation.

use crate::DiffTag;
use std::collections::BTreeMap;

pub(super) const COLOR_BEARING_OUTER: [f32; 3] = [0.78, 0.81, 0.86];
pub(super) const COLOR_BEARING_SEAL: [f32; 3] = [0.16, 0.18, 0.22];
pub(super) const COLOR_BOLT_OXIDE: [f32; 3] = [0.24, 0.27, 0.33];
pub(super) const COLOR_BRASS_INSERT: [f32; 3] = [0.86, 0.70, 0.28];
pub(super) const COLOR_AL_6061_CNC: [f32; 3] = [0.71, 0.76, 0.83];
pub(super) const DENSITY_PETG: f32 = 1.27;
pub(super) const DENSITY_STEEL: f32 = 7.85;
pub(super) const DENSITY_BRASS: f32 = 8.50;
pub(super) const DENSITY_AL_6061: f32 = 2.70;
pub(super) const DENSITY_PA12_CF: f32 = 1.18;

pub(super) type PerimNode = (f32, f32, bool, Option<(f32, f32)>);

pub(super) fn param(params: &BTreeMap<String, f32>, key: &str, default: f32) -> f32 {
    params.get(key).copied().unwrap_or(default)
}

pub(super) fn diff_for(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
    key: &str,
    default: f32,
) -> DiffTag {
    let Some(base) = baseline else {
        return DiffTag::Unchanged;
    };
    let cur = param(params, key, default);
    let old = param(base, key, default);
    let d = cur - old;
    if d > 0.01 {
        DiffTag::Added
    } else if d < -0.01 {
        DiffTag::Removed
    } else {
        DiffTag::Unchanged
    }
}

pub(super) fn combine_diff(a: DiffTag, b: DiffTag) -> DiffTag {
    if a != DiffTag::Unchanged { a } else { b }
}

/// Simple deterministic ear-clipping triangulator for a non-self-intersecting CCW 2D polygon.
pub(super) fn triangulate_ccw_2d(pts: &[(f32, f32)]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    let cross2 = |a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> f32 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let point_in_tri = |p: (f32, f32), a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> bool {
        let c1 = cross2(a, b, p);
        let c2 = cross2(b, c, p);
        let c3 = cross2(c, a, p);
        c1 >= -1e-6 && c2 >= -1e-6 && c3 >= -1e-6
    };

    let mut poly: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n.saturating_sub(2));
    let mut guard = 0usize;

    while poly.len() > 3 && guard < n * n * 2 {
        guard += 1;
        let m = poly.len();
        let mut clipped = false;
        for i in 0..m {
            let ip = poly[(i + m - 1) % m];
            let ic = poly[i];
            let inx = poly[(i + 1) % m];
            let a = pts[ip];
            let b = pts[ic];
            let c = pts[inx];
            if cross2(a, b, c) <= 1e-7 {
                continue;
            }
            let mut inside = false;
            for &k in &poly {
                if k == ip || k == ic || k == inx {
                    continue;
                }
                if point_in_tri(pts[k], a, b, c) {
                    inside = true;
                    break;
                }
            }
            if !inside {
                tris.push([ip, ic, inx]);
                poly.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            // Relax collinearity if needed
            let mut best = None;
            let mut best_area = -1.0f32;
            for i in 0..m {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                let area = cross2(pts[ip], pts[ic], pts[inx]);
                if area > best_area {
                    best_area = area;
                    best = Some(i);
                }
            }
            if let Some(i) = best {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                tris.push([ip, ic, inx]);
                poly.remove(i);
            } else {
                break;
            }
        }
    }
    if poly.len() == 3 {
        tris.push([poly[0], poly[1], poly[2]]);
    }
    tris
}
