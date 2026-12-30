//! Small-parts fixture using the requested metric approximations of 16 CFR
//! 1501.4 Fig. 1. The test is exact for each mesh pose since the fixture is
//! convex. A negative finite orientation search is not an all-orientations proof.
use super::{Audit, Code, ComplianceSpec, Severity};
use parts_geom::{PartKind, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};

const R: f64 = 15.85;
const MID: f64 = 25.4 + R;
const EPS: f64 = 1e-5;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmallPartMeasurement {
    pub part: String,
    pub axis: Vec3,
    pub diameter_mm: f64,
    pub length_mm: f64,
    pub fits: bool,
}

// Jacobi rotations on the centred vertex covariance. Work directly in the
// current basis to avoid unstable axis recovery for repeated eigenvalues.
fn principal(points: &[Vec3]) -> [Vec3; 3] {
    let center = points
        .iter()
        .fold(Vec3::ZERO, |a, &p| a.add(p))
        .scale(1. / points.len() as f32);
    let mut basis = [Vec3::X, Vec3::Y, Vec3::Z];
    for _ in 0..10 {
        let mut changed = false;
        for (i, j) in [(0, 1), (1, 2), (0, 2)] {
            let (mut xx, mut xy, mut yy) = (0., 0., 0.);
            let (u, v) = (basis[i], basis[j]);
            for p in points {
                let x = f64::from(p.sub(center).dot(u));
                let y = f64::from(p.sub(center).dot(v));
                xx += x * x;
                xy += x * y;
                yy += y * y;
            }
            if xy.abs() <= 1e-7 * (xx + yy) {
                continue;
            }
            changed = true;
            let (s, c) = (0.5 * (2. * xy).atan2(xx - yy) as f32).sin_cos();
            basis[i] = u.scale(c).add(v.scale(s)).normalize();
            basis[j] = v.scale(c).sub(u.scale(s)).normalize();
        }
        if !changed {
            break;
        }
    }
    basis
}

type Point = [f64; 3];

fn d2(p: Point, q: Point) -> f64 {
    (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)
}

// Incremental minimum enclosing disk. Each new extremal point fixes one
// boundary constraint, leaving at most two further support points.
fn disk(points: &[Point]) -> (Point, f64) {
    let mut center = points[0];
    let mut r2 = 0.;
    for (i, &p) in points.iter().enumerate() {
        if d2(center, p) <= r2 + 1e-10 {
            continue;
        }
        center = p;
        r2 = 0.;
        for (j, &q) in points[..i].iter().enumerate() {
            if d2(center, q) <= r2 + 1e-10 {
                continue;
            }
            center = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2., 0.];
            r2 = d2(center, p);
            for &t in &points[..j] {
                if d2(center, t) <= r2 + 1e-10 {
                    continue;
                }
                let (x, y) = (q[0] - p[0], q[1] - p[1]);
                let (u, v) = (t[0] - p[0], t[1] - p[1]);
                let det = 2. * (x * v - y * u);
                if det.abs() < 1e-14 {
                    continue;
                }
                center = [
                    p[0] + (v * d2(p, q) - y * d2(p, t)) / det,
                    p[1] + (x * d2(p, t) - u * d2(p, q)) / det,
                    0.,
                ];
                r2 = d2(center, p);
            }
        }
    }
    (
        center,
        points
            .iter()
            .map(|&p| d2(center, p))
            .fold(0., f64::max)
            .sqrt(),
    )
}

fn fits(points: &[Point], center: Point, low: f64) -> bool {
    // At fixed roll the floor z <= MID+x imposes a minimum translation in x.
    // The disk-centred pose is radially feasible. By convexity it suffices to
    // test the first acceptable x and intersect the remaining y intervals.
    (0..360).step_by(5).any(|angle| {
        let (s, c) = (angle as f64).to_radians().sin_cos();
        let x = |p: &Point| c * (p[0] - center[0]) + s * (p[1] - center[1]);
        let dx = points
            .iter()
            .map(|p| p[2] - low - MID - x(p))
            .fold(0., f64::max);
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for p in points {
            let y = c * (p[1] - center[1]) - s * (p[0] - center[0]);
            let room = (R + EPS).powi(2) - (x(p) + dx).powi(2);
            if room < 0. {
                return false;
            }
            lo = lo.max(-room.sqrt() - y);
            hi = hi.min(room.sqrt() - y);
            if lo > hi {
                return false;
            }
        }
        true
    })
}

fn measure(a: &Audit<'_>, id: u32, name: &str) -> SmallPartMeasurement {
    let mut points: Vec<_> = a
        .mesh
        .vertices
        .iter()
        .filter(|v| v.part_id == id)
        .map(|v| Vec3::from_array(v.pos))
        .collect();
    points.sort_by(|p, q| {
        p.x.total_cmp(&q.x)
            .then(p.y.total_cmp(&q.y))
            .then(p.z.total_cmp(&q.z))
    });
    points.dedup();
    // Deterministic shuffle avoids quadratic growth on sorted circular rims.
    let mut state = 42u64;
    for i in (1..points.len()).rev() {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        points.swap(i, (state >> 32) as usize % (i + 1));
    }
    let mut axes = vec![Vec3::X, Vec3::Y, Vec3::Z];
    axes.extend(principal(&points));
    for f in a.mesh.faces.iter().filter(|f| f.part_id == id) {
        if let SurfaceKind::Cylinder { axis, .. } = f.kind
            && axis.len_sq() > 1e-8
        {
            axes.push(axis.normalize());
        }
    }
    let mut best = SmallPartMeasurement {
        part: name.into(),
        axis: Vec3::Z,
        diameter_mm: f64::INFINITY,
        length_mm: 0.,
        fits: false,
    };
    let mut tested = Vec::<Vec3>::new();
    for n in axes {
        if tested.iter().any(|v| v.cross(n).len_sq() < 1e-12) {
            continue;
        }
        tested.push(n);
        let x = n
            .cross(if n.x.abs() < 0.8 { Vec3::X } else { Vec3::Y })
            .normalize();
        let y = n.cross(x).normalize();
        let mut local: Vec<Point> = points
            .iter()
            .map(|p| {
                let q = p.sub(points[0]);
                [q.dot(x).into(), q.dot(y).into(), q.dot(n).into()]
            })
            .collect();
        let (center, r) = disk(&local);
        let lo = local.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
        let hi = local.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
        if best.fits && 2. * r >= best.diameter_mm {
            continue;
        }
        if !best.fits && 2. * r < best.diameter_mm {
            best.axis = n;
            best.diameter_mm = 2. * r;
            best.length_mm = hi - lo;
        }
        if r > R + EPS || hi - lo > MID + R + EPS {
            continue;
        }
        for sign in [1., -1.] {
            if sign < 0. {
                for p in &mut local {
                    p[2] = -p[2];
                }
            }
            if fits(&local, center, if sign > 0. { lo } else { -hi }) {
                best = SmallPartMeasurement {
                    part: name.into(),
                    axis: n.scale(sign),
                    diameter_mm: 2. * r,
                    length_mm: hi - lo,
                    fits: true,
                };
                break;
            }
        }
    }
    best
}

pub(super) fn run(a: &mut Audit<'_>, s: &ComplianceSpec, out: &mut Vec<SmallPartMeasurement>) {
    for name in &s.detachable {
        a.part(name);
    }
    for p in &a.mesh.parts {
        if !(s.check_all_small_parts
            || s.detachable.contains(&p.name)
            || matches!(p.kind, PartKind::Bought { .. }))
        {
            continue;
        }
        let m = measure(a, p.part_id, &p.name);
        if m.fits {
            a.mark(p.part_id, None, 1.);
        }
        a.check(
            Code::Choke,
            if m.fits {
                Severity::Fail
            } else {
                Severity::Pass
            },
            &p.name,
            "Small-parts cylinder",
            format!("Ø{:.3} × {:.3} mm", m.diameter_mm, m.length_mm),
            "Must not fit Ø31.7 mm, floor depth 25.4–57.1 mm",
            if m.fits {
                "Fits the sloped fixture. Enlarge the part or make it captive."
            } else {
                "No fit on principal, cylindrical or world axes with 5° rolls. Verify physically."
            },
        );
        out.push(m);
    }
}
