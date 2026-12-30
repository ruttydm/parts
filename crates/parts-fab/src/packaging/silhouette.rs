//! Orthographic union of mesh triangles. Remove shared edges, then clip
//! remaining edges against projected triangles. This retains re-entrant
//! corners, unlike a convex hull. Enclosed bores are left free of foam.
#![forbid(unsafe_code)]
use parts_geom::{Contour2D, SceneMesh, Vec2};
use std::collections::{BTreeMap, BTreeSet};

type Key = [i64; 2];
type P = [f64; 2];
const SCALE: f64 = 10000.;
fn key([x, y]: P) -> Key {
    [(x * SCALE).round() as i64, (y * SCALE).round() as i64]
}
fn point([x, y]: Key) -> P {
    [x as f64 / SCALE, y as f64 / SCALE]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn perp(p: P) -> P {
    [-p[1], p[0]]
}

pub(super) struct Projection {
    pub axes: [usize; 3],
    pub u: P,
    pub size: [f64; 3],
    pub center: [f64; 3],
    pub outline: Contour2D,
}

// Rotating the bounding rectangle until it touches a hull edge yields
// the minimum-area footprint for the chosen up axis.
fn rectangle(points: &[P]) -> (P, P, P) {
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    sorted.dedup();
    let mut hull = Vec::new();
    for _ in 0..2 {
        let start = hull.len();
        for &p in &sorted {
            while hull.len() >= start + 2 {
                let n = hull.len();
                let a = hull[n - 2];
                let b = hull[n - 1];
                if cross(sub(b, a), sub(p, b)) > 0. {
                    break;
                }
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
        sorted.reverse();
    }
    let mut best = ([1., 0.], [0.; 2], [f64::INFINITY; 2]);
    for (&a, &b) in hull.iter().zip(hull.iter().cycle().skip(1)) {
        let d = sub(b, a);
        let len = dot(d, d).sqrt();
        let mut u = [d[0] / len, d[1] / len];
        let bounds = |axis: P| {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for &p in &hull {
                lo = lo.min(dot(p, axis));
                hi = hi.max(dot(p, axis));
            }
            ((lo + hi) * 0.5, hi - lo)
        };
        let (cx, x) = bounds(u);
        let (cy, y) = bounds(perp(u));
        if x * y < best.2[0] * best.2[1] {
            if y > x {
                u = perp(u);
            }
            if u[0] < 0. || (u[0] == 0. && u[1] < 0.) {
                u = [-u[0], -u[1]];
            }
            let center = [
                cx * d[0] / len - cy * d[1] / len,
                cx * d[1] / len + cy * d[0] / len,
            ];
            best = (u, center, [x.max(y), x.min(y)]);
        }
    }
    best
}

pub(super) fn project(mesh: &SceneMesh) -> Result<Projection, String> {
    if mesh.indices.is_empty()
        || !mesh.indices.len().is_multiple_of(3)
        || mesh
            .indices
            .iter()
            .any(|&i| i as usize >= mesh.vertices.len())
        || mesh
            .vertices
            .iter()
            .flat_map(|v| v.pos)
            .any(|p| !p.is_finite())
    {
        return Err("#SOLID! invalid mesh for packaging".into());
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        for k in 0..3 {
            lo[k] = lo[k].min(v.pos[k] as f64);
            hi[k] = hi[k].max(v.pos[k] as f64);
        }
    }
    let mut best = None;
    let mut score = (f64::INFINITY, f64::INFINITY);
    for [i, j, k] in [[0, 1, 2], [1, 2, 0], [2, 0, 1]] {
        let h = hi[k] - lo[k];
        if h > score.0 {
            continue;
        }
        let xy: Vec<_> = mesh
            .vertices
            .iter()
            .map(|v| [v.pos[i] as f64, v.pos[j] as f64])
            .collect();
        let (u, center, [l, w]) = rectangle(&xy);
        if (h, l * w) < score {
            score = (h, l * w);
            best = Some(([i, j, k], u, center, [l, w, h], xy));
        }
    }
    let Some((axes, u, origin, size, xy)) = best else {
        return Err("#SOLID! empty projection".into());
    };
    if !size.iter().all(|v| v.is_finite() && *v > 0.001) {
        return Err("#SOLID! degenerate shipping bounds".into());
    }
    let mut center = [0.; 3];
    center[axes[0]] = origin[0];
    center[axes[1]] = origin[1];
    center[axes[2]] = (hi[axes[2]] + lo[axes[2]]) * 0.5;
    let points: Vec<_> = xy
        .into_iter()
        .map(|p| {
            let p = sub(p, origin);
            key([dot(u, p), cross(u, p)])
        })
        .collect();
    let outline = silhouette(&points, &mesh.indices)?;
    Ok(Projection {
        axes,
        u,
        size,
        center,
        outline,
    })
}

// Parameter interval covered on the *right* (exterior) side of ab.
// Collinear edges pointing the same way do not occlude one another.
fn covered(a: P, b: P, tri: [P; 3]) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (0_f64, 1_f64);
    for i in 0..3 {
        let p = tri[i];
        let e = sub(tri[(i + 1) % 3], p);
        let f = cross(e, sub(a, p));
        let g = cross(e, sub(b, p));
        if f.abs() < 1e-10 && g.abs() < 1e-10 {
            if dot(e, sub(b, a)) > 0. {
                return None;
            }
        } else if f < 0. && g < 0. {
            return None;
        } else if f < 0. {
            lo = lo.max(f / (f - g));
        } else if g < 0. {
            hi = hi.min(f / (f - g));
        }
        if lo >= hi {
            return None;
        }
    }
    Some((lo, hi))
}

fn silhouette(points: &[Key], indices: &[u32]) -> Result<Contour2D, String> {
    let mut triangles = Vec::new();
    let mut candidates = BTreeSet::new();
    for tri in indices.as_chunks::<3>().0 {
        let t = tri.map(|i| points[i as usize]);
        let [a, b, c] = t.map(point);
        // Every closed surface presents a positive-facing sheet to the viewer.
        if cross(sub(b, a), sub(c, a)) <= 1e-9 {
            continue;
        }
        triangles.push([a, b, c]);
        for i in 0..3 {
            candidates.insert((t[i], t[(i + 1) % 3]));
        }
    }
    let mut segments = BTreeSet::new();
    for &(p, q) in &candidates {
        if candidates.contains(&(q, p)) {
            continue;
        }
        let (a, b) = (point(p), point(q));
        let d = sub(b, a);
        let lerp = |t: f64| key([a[0] + t * d[0], a[1] + t * d[1]]);
        let mut intervals = Vec::new();
        for &tri in &triangles {
            if (0..2).any(|k| {
                tri.iter().all(|p| p[k] < a[k].min(b[k]))
                    || tri.iter().all(|p| p[k] > a[k].max(b[k]))
            }) {
                continue;
            }
            if let Some(pair) = covered(a, b, tri) {
                intervals.push(pair);
            }
        }
        intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut cursor = 0_f64;
        for (lo, hi) in intervals.into_iter().chain([(1., 1.)]) {
            if lo > cursor && lerp(cursor) != lerp(lo) {
                segments.insert((lerp(cursor), lerp(lo)));
            }
            cursor = cursor.max(hi);
        }
    }
    // Split partially coincident boundaries at all shared endpoints.
    let vertices: BTreeSet<_> = segments.iter().flat_map(|&(a, b)| [a, b]).collect();
    let mut next = BTreeMap::new();
    for (a, b) in segments {
        let ab = sub(point(b), point(a));
        let mut split = vec![a, b];
        for &p in &vertices {
            let ap = sub(point(p), point(a));
            if cross(ap, ab).abs() < 1e-9 && dot(ap, ab) > 0. && dot(ap, ab) < dot(ab, ab) {
                split.push(p);
            }
        }
        split.sort();
        if a > b {
            split.reverse();
        }
        for pair in split.windows(2) {
            if next
                .insert(pair[0], pair[1])
                .is_some_and(|end| end != pair[1])
            {
                return Err("#SOLID! branching projected boundary".into());
            }
        }
    }
    let mut outer: Option<Contour2D> = None;
    while let Some(&start) = next.keys().next() {
        let mut path = Vec::new();
        let mut p = start;
        loop {
            let [x, y] = point(p);
            path.push(Vec2::new(x as f32, y as f32));
            p = next.remove(&p).ok_or("#SOLID! open projected boundary")?;
            if p == start {
                break;
            }
        }
        let n = path.len();
        let corners: Vec<_> = (0..n)
            .filter_map(|i| {
                let a = path[i].sub(path[(i + n - 1) % n]);
                let b = path[(i + 1) % n].sub(path[i]);
                (a.cross(b).abs() > 1e-6 * a.len() * b.len()).then_some(path[i])
            })
            .collect();
        let contour = Contour2D::polygon(&corners);
        // The leftmost boundary is traversed first. Nested islands
        // (e.g. a bearing seated inside a bore) share its pocket.
        if contour.signed_area() > 1e-5 {
            if let Some(shell) = &outer {
                if !shell.contains_point(path[0]) {
                    return Err(
                        "#SOLID! disconnected product footprints need separate cradles".into(),
                    );
                }
            } else {
                outer = Some(contour);
            }
        }
    }
    outer.ok_or_else(|| "#SOLID! no exterior silhouette".into())
}

/// Sweep a 1 mm disk along the outside of each edge. Union the strips
/// and corner fans so narrow re-entrant gaps close without folded mitres.
/// The tangent polygon circumscribes the disk to within 0.003 mm.
pub(super) fn clearance(outline: &Contour2D) -> Result<Contour2D, String> {
    let path: Vec<_> = outline
        .points
        .iter()
        .map(|p| [p.x as f64, p.y as f64])
        .collect();
    let mut pts = Vec::new();
    let mut add = |a: P, b: P, c: P| pts.extend([key(a), key(b), key(c)]);
    let normal = |a: P, b: P| {
        let d = sub(b, a);
        let len = dot(d, d).sqrt();
        [d[1] / len, -d[0] / len]
    };
    let shift = |a: P, n: P| [a[0] + n[0], a[1] + n[1]];
    let n = path.len();
    for i in 0..n {
        let (a, b, c) = (path[i], path[(i + 1) % n], path[(i + 2) % n]);
        let u = normal(a, b);
        let v = normal(b, c);
        let start = shift(a, u);
        let end = shift(b, u);
        add(a, start, end);
        add(a, end, b);
        let turn = cross(u, v).atan2(dot(u, v));
        if turn <= 0. {
            continue;
        }
        let count = (turn / 0.14).ceil() as usize;
        let step = turn / count as f64;
        let r = 1. / (0.5 * step).cos();
        let mut last = end;
        for j in 0..count {
            let angle = u[1].atan2(u[0]) + (j as f64 + 0.5) * step;
            let p = shift(b, [r * angle.cos(), r * angle.sin()]);
            add(b, last, p);
            last = p;
        }
        add(b, last, shift(b, v));
    }
    silhouette(&pts, &(0..pts.len() as u32).collect::<Vec<_>>())
}
