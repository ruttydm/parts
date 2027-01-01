//! Full orbits in SI units. The guiding centre is a diagnostic of the orbit.
use super::{AMU, E_CHARGE, positive};
use serde::{Deserialize, Serialize};

pub type Vector = [f64; 3];
pub(super) fn dot(a: Vector, b: Vector) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn add(a: Vector, b: Vector) -> Vector {
    std::array::from_fn(|i| a[i] + b[i])
}
pub(super) fn scale(a: Vector, s: f64) -> Vector {
    a.map(|x| x * s)
}
fn cross([x, y, z]: Vector, [u, v, w]: Vector) -> Vector {
    [y * w - z * v, z * u - x * w, x * v - y * u]
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Particle {
    pub position_m: Vector,
    /// Proper velocity gamma*v for relativistic steps, ordinary v otherwise.
    pub u_m_s: Vector,
    pub mass_kg: f64,
    pub charge_c: f64,
}

impl Particle {
    pub fn velocity(&self, relativistic: bool) -> Vector {
        scale(self.u_m_s, 1. / gamma(self.u_m_s, relativistic))
    }

    pub fn magnetic_moment(&self, b: Vector) -> f64 {
        let w = cross(self.u_m_s, b);
        self.mass_kg * dot(w, w) / (2. * dot(b, b).powf(1.5))
    }

    pub fn guiding_center(&self, b: Vector) -> Vector {
        add(
            self.position_m,
            scale(
                cross(self.u_m_s, b),
                self.mass_kg / (self.charge_c * dot(b, b)),
            ),
        )
    }
}

fn gamma(u: Vector, rel: bool) -> f64 {
    if rel {
        (1. + dot(u, u) / 299_792_458_f64.powi(2)).sqrt()
    } else {
        1.
    }
}

/// Time-centred drift/kick/drift Boris map. Fields are sampled at the
/// half-drift position. The Cayley rotation preserves |u| in a pure B field.
/// Volume preserving, generally not canonical symplectic in nonuniform B.
pub fn boris_push(
    p: &mut Particle,
    dt_s: f64,
    relativistic: bool,
    fields: impl FnOnce(Vector) -> (Vector, Vector),
) {
    let half = 0.5 * dt_s;
    let mid = add(p.position_m, scale(p.velocity(relativistic), half));
    let (e, b) = fields(mid);
    let h = half * p.charge_c / p.mass_kg;
    let kick = scale(e, h);
    let u = add(p.u_m_s, kick);
    let t = scale(b, h / gamma(u, relativistic));
    let prime = add(u, cross(u, t));
    p.u_m_s = add(add(u, cross(prime, scale(t, 2. / (1. + dot(t, t))))), kick);
    p.position_m = add(mid, scale(p.velocity(relativistic), half));
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Mirror {
    pub midplane_t: f64,
    pub ratio: f64,
    pub half_length_m: f64,
}

impl Mirror {
    pub fn loss_cone_deg(self) -> f64 {
        self.ratio.sqrt().recip().asin().to_degrees()
    }
    /// Paraxial radial components enforce div B = 0 and produce reflection.
    pub fn field(self, [x, y, z]: Vector) -> Vector {
        let k = self.midplane_t * (self.ratio - 1.) / self.half_length_m.powi(2);
        [-x * k * z, -y * k * z, self.midplane_t + k * z * z]
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Tokamak {
    pub major_radius_m: f64,
    pub minor_radius_m: f64,
    pub axis_field_t: f64,
    /// None selects a purely toroidal field.
    pub safety_factor: Option<f64>,
}
impl Default for Tokamak {
    fn default() -> Self {
        Self {
            major_radius_m: 1.,
            minor_radius_m: 0.3,
            axis_field_t: 1.,
            safety_factor: Some(3.),
        }
    }
}
impl Tokamak {
    pub fn field(self, [x, y, z]: Vector) -> Vector {
        let r = x.hypot(y);
        let b = self.axis_field_t * self.major_radius_m / r;
        let dr = r - self.major_radius_m;
        // Exact flux-surface average of d(phi)/d(theta) is q on circular surfaces.
        let a2 = dr * dr + z * z;
        let twist = self
            .safety_factor
            .map_or(0., |q| b / (q * (self.major_radius_m.powi(2) - a2).sqrt()));
        [
            (-b * y - twist * z * x) / r,
            (b * x - twist * z * y) / r,
            twist * dr,
        ]
    }

    fn minor(self, [x, y, z]: Vector) -> f64 {
        (x.hypot(y) - self.major_radius_m).hypot(z)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Bottle {
    Mirror(Mirror),
    Tokamak(Tokamak),
}
impl Bottle {
    fn field(self, x: Vector) -> Vector {
        match self {
            Self::Mirror(m) => m.field(x),
            Self::Tokamak(t) => t.field(x),
        }
    }
    fn outside(self, x: Vector) -> bool {
        match self {
            Self::Mirror(m) => x[2].abs() >= m.half_length_m,
            Self::Tokamak(t) => t.minor(x) >= t.minor_radius_m,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct OrbitReport {
    pub final_particle: Particle,
    pub elapsed_s: f64,
    pub max_relative_mu_error: f64,
    pub parallel_reversals: usize,
    pub vertical_gc_drift_m: f64,
    pub wall_hit: bool,
    pub max_minor_radius_m: f64,
}

/// Trace through the first physical wall or mirror throat crossing.
/// Relative mu diagnostics require nonzero perpendicular injection speed.
pub fn trace_orbit(
    mut p: Particle,
    bottle: Bottle,
    dt_s: f64,
    steps: usize,
) -> Result<OrbitReport, &'static str> {
    let valid = match bottle {
        Bottle::Mirror(m) => positive(&[m.midplane_t, m.ratio, m.half_length_m]) && m.ratio >= 1.,
        Bottle::Tokamak(t) => {
            positive(&[t.major_radius_m, t.minor_radius_m, t.axis_field_t])
                && t.major_radius_m > t.minor_radius_m
                && t.safety_factor.is_none_or(|q| q.is_finite() && q != 0.)
        }
    };
    if !valid
        || !positive(&[dt_s, p.mass_kg, p.charge_c.abs()])
        || steps == 0
        || bottle.outside(p.position_m)
    {
        return Err("invalid orbit or injection outside vessel");
    }
    let b0 = bottle.field(p.position_m);
    let mu = p.magnetic_moment(b0);
    if !positive(&[mu]) {
        return Err("undefined relative magnetic moment");
    }
    let z0 = p.guiding_center(b0)[2];
    let mut sign = dot(p.u_m_s, b0).signum();
    let mut result = OrbitReport {
        final_particle: p,
        elapsed_s: 0.,
        max_relative_mu_error: 0.,
        parallel_reversals: 0,
        vertical_gc_drift_m: 0.,
        wall_hit: false,
        max_minor_radius_m: 0.,
    };
    for i in 1..=steps {
        boris_push(&mut p, dt_s, false, |x| ([0.; 3], bottle.field(x)));
        let b = bottle.field(p.position_m);
        let err = (p.magnetic_moment(b) / mu - 1.).abs();
        if !err.is_finite() {
            return Err("orbit left coordinate domain, reduce step");
        }
        result.elapsed_s = i as f64 * dt_s;
        result.max_relative_mu_error = result.max_relative_mu_error.max(err);
        result.vertical_gc_drift_m = p.guiding_center(b)[2] - z0;
        if let Bottle::Tokamak(t) = bottle {
            result.max_minor_radius_m = result.max_minor_radius_m.max(t.minor(p.position_m));
        }
        let parallel = dot(p.u_m_s, b);
        // Hysteresis suppresses gyro-scale sign changes near the bounce point.
        if sign * parallel < -0.01 * (dot(p.u_m_s, p.u_m_s) * dot(b, b)).sqrt() {
            result.parallel_reversals += 1;
            sign = -sign;
        }
        if bottle.outside(p.position_m) {
            result.wall_hit = true;
            break;
        }
    }
    result.final_particle = p;
    Ok(result)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ConfinementSpec {
    pub field: Tokamak,
    pub injection_radius_m: f64,
    pub pitch_deg: Vec<f64>,
    pub speed_m_s: f64,
    pub mass_kg: f64,
    pub charge_c: f64,
    pub dt_s: f64,
    pub steps: usize,
}
impl Default for ConfinementSpec {
    fn default() -> Self {
        Self {
            field: Tokamak::default(),
            injection_radius_m: 0.16,
            pitch_deg: vec![30., 55., 70., 80.],
            speed_m_s: 300_000.,
            mass_kg: 2.014 * AMU,
            charge_c: E_CHARGE,
            dt_s: 3e-9,
            steps: 100_000,
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ConfinementReport {
    pub orbits: Vec<OrbitReport>,
    pub contained_fraction: f64,
    pub trapped_fraction: f64,
    pub passing_fraction: f64,
}

/// Equal-weight outboard launches. Classify confined trajectories by observed
/// parallel reversal during the specified window. Fractions use all launches.
pub fn confinement(s: &ConfinementSpec) -> Result<ConfinementReport, &'static str> {
    if s.pitch_deg.is_empty()
        || !positive(&[s.speed_m_s])
        || !(0.0..s.field.minor_radius_m).contains(&s.injection_radius_m)
    {
        return Err("invalid tokamak injection");
    }
    let x = [s.field.major_radius_m + s.injection_radius_m, 0., 0.];
    let b = s.field.field(x);
    let mut orbits = vec![];
    for &deg in &s.pitch_deg {
        if !(0.0..180.).contains(&deg) || deg == 0. {
            return Err("pitch must be in (0,180) degrees");
        }
        let (sin, cos) = deg.to_radians().sin_cos();
        let v = add(
            [s.speed_m_s * sin, 0., 0.],
            scale(b, s.speed_m_s * cos / dot(b, b).sqrt()),
        );
        let p = Particle {
            position_m: x,
            u_m_s: v,
            mass_kg: s.mass_kg,
            charge_c: s.charge_c,
        };
        orbits.push(trace_orbit(p, Bottle::Tokamak(s.field), s.dt_s, s.steps)?);
    }
    let count = orbits.len() as f64;
    let confined = orbits.iter().filter(|o| !o.wall_hit).count();
    let trapped = orbits
        .iter()
        .filter(|o| !o.wall_hit && o.parallel_reversals > 0)
        .count();
    Ok(ConfinementReport {
        contained_fraction: confined as f64 / count,
        trapped_fraction: trapped as f64 / count,
        passing_fraction: (confined - trapped) as f64 / count,
        orbits,
    })
}
