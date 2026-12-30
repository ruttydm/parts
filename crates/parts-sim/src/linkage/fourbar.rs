//! Analytical two-circle closures. Input angles are measured from world +X.
use super::{Point, Pose, positive, transform};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grashof {
    CrankRocker,
    DoubleCrank,
    DoubleRocker,
    ChangePoint,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Branch {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug)]
pub struct FourBar {
    pub o2: Point,
    pub o4: Point,
    pub crank: f64,
    pub rocker: f64,
    /// Pin locations in the target body's own coordinate system.
    pub a_local: Point,
    pub b_local: Point,
    pub branch: Branch,
}

#[derive(Clone, Copy, Debug)]
pub struct Configuration {
    pub theta2: f64,
    pub theta3: f64,
    pub theta4: f64,
    pub a: Point,
    pub b: Point,
    pub pose: Pose,
    pub mu_deg: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Transmission {
    pub min_deg: f64,
    pub max_deg: f64,
    pub full_rotation: bool,
}
impl Transmission {
    /// Acute angle at the worse of the two extrema.
    pub fn margin_deg(&self) -> f64 {
        self.min_deg.min(180. - self.max_deg)
    }
    pub fn diagnostic(&self) -> Option<&'static str> {
        (!self.full_rotation || self.margin_deg() < 40. - 1e-10).then_some("#BINDING!")
    }
}

fn mu(d: f64, b: f64, c: f64) -> f64 {
    ((b * b + c * c - d * d) / (2. * b * c))
        .clamp(-1., 1.)
        .acos()
        .to_degrees()
}

fn closure(
    a: Point,
    o: Point,
    b: f64,
    c: f64,
    branch: Branch,
) -> Result<(Point, f64), &'static str> {
    let baseline = o - a;
    let d = baseline.norm();
    let tol = 1e-12 * (b + c);
    if !positive(b)
        || !positive(c)
        || !d.is_finite()
        || d <= tol
        || d < (b - c).abs() - tol
        || d > b + c + tol
    {
        return Err("#BINDING! loop does not close uniquely on this branch");
    }
    let x = (b * b - c * c + d * d) / (2. * d);
    let y = ((b - x) * (b + x)).max(0.).sqrt();
    let sign = if branch == Branch::Left { 1. } else { -1. };
    let p = a + baseline * (x / d) + baseline.perp() * (sign * y / d);
    if !p.finite() {
        return Err("#REF! non-finite closure");
    }
    Ok((p, mu(d, b, c)))
}

impl FourBar {
    /// Ground, input, coupler and output center distances.
    pub fn lengths(&self) -> [f64; 4] {
        [
            (self.o4 - self.o2).norm(),
            self.crank,
            (self.b_local - self.a_local).norm(),
            self.rocker,
        ]
    }
    pub fn classify(&self) -> Result<Grashof, &'static str> {
        let mut lengths = self.lengths();
        let [g, _, b, _] = lengths;
        lengths.sort_by(f64::total_cmp);
        let [s, m, n, l] = lengths;
        if !lengths.into_iter().all(positive) || l >= s + m + n {
            return Err("#REF! invalid link lengths");
        }
        let diff = (s + l) - (m + n);
        Ok(if diff.abs() <= 1e-10 * l {
            Grashof::ChangePoint
        } else if diff > 0. || s == b {
            Grashof::DoubleRocker
        } else if s == g {
            Grashof::DoubleCrank
        } else {
            Grashof::CrankRocker
        })
    }
    /// Exact extrema since d² = g² + a² - 2ga cos(theta2 - ground angle).
    pub fn audit(&self) -> Result<Transmission, &'static str> {
        self.classify()?;
        let [g, a, b, c] = self.lengths();
        let lo = (g - a).abs();
        let hi = g + a;
        Ok(Transmission {
            min_deg: mu(lo, b, c),
            max_deg: mu(hi, b, c),
            full_rotation: lo > 0. && lo >= (b - c).abs() && hi <= b + c,
        })
    }
    pub fn forward(&self, theta2: f64) -> Result<Configuration, &'static str> {
        self.classify()?;
        let a = self.o2 + Point(self.crank, 0.).rotate(theta2);
        let ab = self.b_local - self.a_local;
        let (b, mu_deg) = closure(a, self.o4, ab.norm(), self.rocker, self.branch)?;
        let theta3 = (b - a).angle();
        let theta4 = (b - self.o4).angle();
        let theta = theta3 - ab.angle();
        let p = a - self.a_local.rotate(theta);
        Ok(Configuration {
            theta2,
            theta3,
            theta4,
            a,
            b,
            pose: (p.0, p.1, theta),
            mu_deg,
        })
    }
    /// Inverse crank angles with an independent forward check. The feasible
    /// angular interval splits at both 0 and pi when both extremes are excluded.
    pub fn check_poses(&self, poses: &[Pose]) -> Result<Vec<f64>, &'static str> {
        let [g, a, b, c] = self.lengths();
        let split = (g - a).abs() <= (b - c).abs() && g + a >= b + c;
        let mut side = None;
        if poses.is_empty() {
            return Err("#REF! missing poses");
        }
        poses
            .iter()
            .map(|&pose| {
                let pin = transform(pose, self.a_local);
                let input = pin - self.o2;
                let angle = input.angle();
                let state = self.forward(angle)?;
                let (x, y, t) = state.pose;
                if (Point(x, y) - Point(pose.0, pose.1)).norm() > 1e-7 * (g + a + b + c)
                    || ((t - pose.2) * 0.5).sin().abs() > 1e-7
                    || state.mu_deg.min(180. - state.mu_deg) < 1e-6
                {
                    return Err("#BINDING! unreachable, singular or opposite assembly branch");
                }
                let upper = (self.o4 - self.o2).cross(input) > 0.;
                if split && side.replace(upper).is_some_and(|prev| prev != upper) {
                    return Err("#BINDING! disconnected input circuits");
                }
                Ok(angle)
            })
            .collect()
    }
    pub fn sweep(&self, steps: usize) -> Result<Vec<Configuration>, &'static str> {
        if steps < 3 || !self.audit()?.full_rotation {
            return Err("#BINDING! full sweep unavailable");
        }
        (0..steps)
            .map(|i| self.forward(TAU * i as f64 / steps as f64))
            .collect()
    }
    /// Midpoint traces the classic approximate straight segment. Lengths
    /// (ground, input, coupler, output) = (4,5,2,5) times the unit.
    pub fn chebyshev(unit: f64) -> Self {
        Self::midpoint(4. * unit, 5. * unit, 2. * unit)
    }
    /// Opposed equal arms with a short floating link. Operate around
    /// the symmetric inflection, with input angle acos(31/32).
    pub fn watt(unit: f64) -> Self {
        Self::midpoint(4. * unit, 2. * unit, unit)
    }
    fn midpoint(g: f64, a: f64, b: f64) -> Self {
        Self {
            o2: Point(0., 0.),
            o4: Point(g, 0.),
            crank: a,
            rocker: a,
            a_local: Point(-b / 2., 0.),
            b_local: Point(b / 2., 0.),
            branch: Branch::Right,
        }
    }
}

/// Watt uses adjacent ternary links (ground and rocker), Stephenson
/// uses separated ones (ground and coupler).
#[derive(Clone, Copy, Debug)]
pub enum SixBarDrive {
    /// Pickup in rocker coordinates relative to O4, +X towards B.
    Watt(Point),
    /// Pickup in the moving body frame.
    Stephenson(Point),
}
#[derive(Clone, Copy, Debug)]
pub struct SixBar {
    pub base: FourBar,
    pub drive: SixBarDrive,
    pub ground: Point,
    pub connecting: f64,
    pub output: f64,
    pub branch: Branch,
}
#[derive(Clone, Copy, Debug)]
pub struct SixBarState {
    pub base: Configuration,
    pub pickup: Point,
    pub pin: Point,
    pub theta5: f64,
    pub theta6: f64,
    pub mu_deg: f64,
}
impl SixBar {
    pub fn forward(&self, theta2: f64) -> Result<SixBarState, &'static str> {
        let base = self.base.forward(theta2)?;
        let pickup = match self.drive {
            SixBarDrive::Watt(local) => self.base.o4 + local.rotate(base.theta4),
            SixBarDrive::Stephenson(local) => transform(base.pose, local),
        };
        let (pin, mu_deg) = closure(
            pickup,
            self.ground,
            self.connecting,
            self.output,
            self.branch,
        )?;
        Ok(SixBarState {
            base,
            pickup,
            pin,
            theta5: (pin - pickup).angle(),
            theta6: (pin - self.ground).angle(),
            mu_deg,
        })
    }
    /// First loop extrema are analytical. Second loop extrema are sampled
    /// at the requested resolution. Any missed closure aborts the sweep.
    pub fn audit(&self, steps: usize) -> Result<Transmission, &'static str> {
        let mut result = self.base.audit()?;
        if steps < 3 || !result.full_rotation {
            return Err("#BINDING! full sweep unavailable");
        }
        for i in 0..steps {
            let state = self.forward(TAU * i as f64 / steps as f64)?;
            result.min_deg = result.min_deg.min(state.mu_deg);
            result.max_deg = result.max_deg.max(state.mu_deg);
        }
        Ok(result)
    }
    /// Approximate dwell. Fit a circle through three pickup positions
    /// at -25°, 0° and +25°. The output pin returns to its center at each.
    pub fn dwell(scale: f64) -> Result<Self, &'static str> {
        let base = FourBar {
            o2: Point(0., 0.),
            o4: Point(60. * scale, 0.),
            crank: 15. * scale,
            rocker: 45. * scale,
            a_local: Point(0., 0.),
            b_local: Point(55. * scale, 0.),
            branch: Branch::Left,
        };
        let local = Point(27.5, 15.) * scale;
        let point = |deg: f64| {
            base.forward(deg.to_radians())
                .map(|s| transform(s.pose, local))
        };
        let p = point(0.)?;
        let center = super::burmester::center(p, point(-25.)?, point(25.)?)
            .ok_or("#REF! singular dwell fit")?;
        let r = (p - center).norm();
        Ok(Self {
            base,
            drive: SixBarDrive::Stephenson(local),
            ground: center + (p - center).perp(),
            connecting: r,
            output: r,
            branch: Branch::Left,
        })
    }
}
