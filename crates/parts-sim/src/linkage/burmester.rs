//! Exact RR dyads from a finite, deterministic search of the circle-point
//! locus. Three poses leave two free coordinates, four leave one. Failure
//! to find a pair in the search window is not a proof of infeasibility.
use super::{Branch, FourBar, Grashof, Point, Pose, Transmission, positive, transform};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug)]
pub struct SynthesisOptions {
    /// Conservative rectangular bounds for both complete pin circles.
    pub workspace: Option<(Point, Point)>,
    pub classification: Option<Grashof>,
    /// Require a full input revolution with at least this acute angle.
    /// None permits partial-motion double rockers and change points.
    pub min_transmission_deg: Option<f64>,
    /// Half width of the moving-pin search about the coupler datum.
    /// Defaults to twice the span of the prescribed positions.
    pub search_radius_mm: Option<f64>,
    pub divisions: usize,
}
impl Default for SynthesisOptions {
    fn default() -> Self {
        Self {
            workspace: None,
            classification: None,
            min_transmission_deg: Some(40.),
            search_radius_mm: None,
            divisions: 24,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Synthesis {
    pub mechanism: FourBar,
    pub classification: Grashof,
    pub transmission: Transmission,
    pub input_angles: Vec<f64>,
    /// World coordinates of the two moving pivots at the first pose.
    pub first_pins: [Point; 2],
}

#[derive(Clone, Copy)]
struct Dyad {
    local: Point,
    ground: Point,
    radius: f64,
}

pub(super) fn center(a: Point, b: Point, c: Point) -> Option<Point> {
    let (u, v) = (b - a, c - a);
    let det = u.cross(v);
    if det.abs() <= 1e-11 * u.norm() * v.norm() {
        return None;
    }
    // 2 [u;v] (G-A) = [u.u;v.v]
    let g = a + (u.perp() * v.dot(v) - v.perp() * u.dot(u)) * (0.5 / det);
    g.finite().then_some(g)
}

/// Real roots including reductions to quadratic/linear and repeated roots.
fn roots([d, c, b, a]: [f64; 4]) -> Vec<f64> {
    let eps = 1e-12 * a.abs().max(b.abs()).max(c.abs()).max(d.abs());
    if a.abs() <= eps {
        if b.abs() <= eps {
            return if c.abs() <= eps {
                Vec::new()
            } else {
                vec![-d / c]
            };
        }
        let disc = c * c - 4. * b * d;
        if disc < -eps * b.abs() {
            return Vec::new();
        }
        let q = -0.5 * (c + disc.max(0.).sqrt().copysign(c));
        return if q == 0. {
            vec![0.]
        } else {
            vec![q / b, d / q]
        };
    }
    let h = b / (3. * a);
    let p = c / (3. * a) - h * h;
    let q = (c * h - d) / (2. * a) - h * h * h;
    let delta = q * q + p * p * p;
    let mut xs = if delta > 0. {
        let u = (q + delta.sqrt().copysign(q)).cbrt();
        vec![u - p / u - h]
    } else if p < 0. {
        let r = (-p).sqrt();
        let angle = (q / (r * r * r)).clamp(-1., 1.).acos();
        (0..3)
            .map(|k| 2. * r * ((angle + TAU * k as f64) / 3.).cos() - h)
            .collect()
    } else {
        vec![-h]
    };
    for x in &mut xs {
        for _ in 0..4 {
            let slope = (3. * a * *x + 2. * b) * *x + c;
            if slope.abs() <= eps {
                break;
            }
            *x -= (((a * *x + b) * *x + c) * *x + d) / slope;
        }
    }
    xs
}

/// Substitute local = anchor + t*direction in det[dx, dy, dx²+dy²].
/// The nominal quartic coefficient vanishes: rotated copies of a point
/// without translations are always concyclic.
fn circle_points(poses: &[Pose], anchor: Point, direction: Point) -> Vec<f64> {
    let mut u = [Point::default(); 3];
    let mut v = u;
    for (i, &pose) in poses[1..].iter().enumerate() {
        u[i] = transform(pose, anchor) - transform(poses[0], anchor);
        v[i] = direction.rotate(pose.2) - direction.rotate(poses[0].2);
    }
    let mut coef = [0.; 4];
    for i in 0..3 {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        let area = [
            u[j].cross(u[k]),
            v[j].cross(u[k]) + u[j].cross(v[k]),
            v[j].cross(v[k]),
        ];
        let norm = [u[i].dot(u[i]), 2. * u[i].dot(v[i]), v[i].dot(v[i])];
        for (m, x) in area.iter().enumerate() {
            for (n, y) in norm.iter().enumerate().take(4 - m) {
                coef[m + n] += x * y;
            }
        }
    }
    if coef == [0.; 4] {
        // The entire line can belong to a reducible locus.
        return (-8..=8).map(|k| k as f64 / 8.).collect();
    }
    roots(coef)
}

fn make_dyad(local: Point, poses: &[Pose], options: &SynthesisOptions) -> Option<Dyad> {
    let mut pins = [Point::default(); 4];
    for (pin, &pose) in pins.iter_mut().zip(poses) {
        *pin = transform(pose, local);
    }
    let [a, b, c, d] = pins;
    let ground = if poses.len() == 3 {
        center(a, b, c)?
    } else {
        // Choose the most stable triangle for the two linear equations.
        let (p, q) = [(b, c), (b, d), (c, d)]
            .into_iter()
            .max_by(|&(p, q), &(r, s)| {
                (p - a)
                    .cross(q - a)
                    .abs()
                    .total_cmp(&(r - a).cross(s - a).abs())
            })?;
        center(a, p, q)?
    };
    let radius = (a - ground).norm();
    if !positive(radius)
        || pins[..poses.len()]
            .iter()
            .any(|&p| ((p - ground).norm() - radius).abs() > 1e-8 * radius)
    {
        return None;
    }
    if let Some((lo, hi)) = options.workspace
        && (ground.0 - radius < lo.0
            || ground.1 - radius < lo.1
            || ground.0 + radius > hi.0
            || ground.1 + radius > hi.1)
    {
        return None;
    }
    Some(Dyad {
        local,
        ground,
        radius,
    })
}

pub fn synthesize_burmester(
    poses: &[Pose],
    options: SynthesisOptions,
) -> Result<Synthesis, &'static str> {
    if !(3..=4).contains(&poses.len())
        || poses
            .iter()
            .any(|&(x, y, t)| !Point(x, y).finite() || !t.is_finite())
        || !(2..=64).contains(&options.divisions)
        || options
            .workspace
            .is_some_and(|(lo, hi)| !lo.finite() || !hi.finite() || lo.0 >= hi.0 || lo.1 >= hi.1)
        || options
            .min_transmission_deg
            .is_some_and(|m| !(0.0..=90.0).contains(&m))
    {
        return Err("#REF! expected 3 or 4 finite poses and valid search bounds");
    }
    let mut span: f64 = 0.;
    for (i, &(x, y, t)) in poses.iter().enumerate() {
        for &(xx, yy, tt) in &poses[..i] {
            let distance = (Point(x, y) - Point(xx, yy)).norm();
            if distance < 1e-10 && ((t - tt) / 2.).sin().abs() < 1e-10 {
                return Err("#REF! repeated pose");
            }
            span = span.max(distance);
        }
    }
    let size = options.search_radius_mm.unwrap_or(span * 2.);
    if !positive(size) {
        return Err("#REF! invalid search radius");
    }
    let n = options.divisions as i32;
    let mut dyads = Vec::new();
    let mut push = |local| {
        if let Some(d) = make_dyad(local, poses, &options) {
            dyads.push(d)
        }
    };
    for i in 0..=n {
        let x = size * (2. * i as f64 / n as f64 - 1.);
        if poses.len() == 3 {
            for j in 0..=n {
                push(Point(x, size * (2. * j as f64 / n as f64 - 1.)))
            }
        } else {
            for (origin, dir) in [
                (Point(x, 0.), Point(0., size)),
                (Point(0., x), Point(size, 0.)),
            ] {
                for t in circle_points(poses, origin, dir) {
                    if t.abs() <= 1. + 1e-10 {
                        push(origin + dir * t)
                    }
                }
            }
        }
    }
    let mut best = None;
    let mut score = f64::NEG_INFINITY;
    for a in &dyads {
        for b in &dyads {
            let mut bar = FourBar {
                o2: a.ground,
                o4: b.ground,
                crank: a.radius,
                rocker: b.radius,
                a_local: a.local,
                b_local: b.local,
                branch: Branch::Left,
            };
            let lengths = bar.lengths();
            let min = lengths.into_iter().fold(f64::INFINITY, f64::min);
            let max = lengths.into_iter().fold(0., f64::max);
            if min <= 0. || max > 6. * min {
                continue;
            }
            let Ok(classification) = bar.classify() else {
                continue;
            };
            if options.classification.is_some_and(|c| c != classification) {
                continue;
            }
            let transmission = bar.audit()?;
            if options
                .min_transmission_deg
                .is_some_and(|m| !transmission.full_rotation || transmission.margin_deg() < m)
            {
                continue;
            }
            let [p, q] = [transform(poses[0], a.local), transform(poses[0], b.local)];
            if (bar.o4 - p).cross(q - p) < 0. {
                bar.branch = Branch::Right
            }
            let quality = transmission.margin_deg() - max / size * 0.01;
            if quality <= score {
                continue;
            }
            let Ok(input_angles) = bar.check_poses(poses) else {
                continue;
            };
            score = quality;
            best = Some(Synthesis {
                mechanism: bar,
                classification,
                transmission,
                input_angles,
                first_pins: [p, q],
            });
        }
    }
    best.ok_or("#BINDING! no admissible same-branch dyad pair in search window")
}
