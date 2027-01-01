use super::{Particle, V, add, cross, dot, mul, nonnegative, norm, positive, sub};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Homogeneous spheres, rigid non-adhesive walls. Gamma is the work of
/// adhesion (sum of the two surface energies minus interfacial energy).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ContactMaterial {
    pub young_pa: f64,
    pub poisson: f64,
    pub restitution: f64,
    pub friction: f64,
    pub rolling_friction: f64,
    pub gamma_j_m2: f64,
}
impl Default for ContactMaterial {
    fn default() -> Self {
        Self {
            young_pa: 1e6,
            poisson: 0.25,
            restitution: 0.5,
            friction: 0.45,
            rolling_friction: 0.04,
            gamma_j_m2: 0.,
        }
    }
}
impl ContactMaterial {
    pub(super) fn valid(self) -> bool {
        positive(&[self.young_pa, self.restitution])
            && self.restitution <= 1.
            && (0.0..0.5).contains(&self.poisson)
            && nonnegative(&[self.friction, self.rolling_friction, self.gamma_j_m2])
    }
    pub fn rayleigh_time_s(self, particle: &Particle) -> f64 {
        let rho = particle.mass_kg / (4. * PI / 3. * particle.radius_m.powi(3));
        PI * particle.radius_m * (rho / self.shear()).sqrt() / (0.1631 * self.poisson + 0.8766)
    }
    fn shear(self) -> f64 {
        self.young_pa / (2. * (1. + self.poisson))
    }
    fn modulus(self) -> f64 {
        self.young_pa / (1. - self.poisson.powi(2))
    }
    pub(super) fn range(self, r_max: f64) -> f64 {
        let r = r_max / 2.;
        let a = (PI * self.gamma_j_m2 * r * r / (4. * self.modulus())).cbrt();
        3. * a * a / r
    }
}

pub fn jkr_pull_off_n(gamma_j_m2: f64, effective_radius_m: f64) -> f64 {
    1.5 * PI * gamma_j_m2 * effective_radius_m
}

// Stable (larger-radius) JKR branch, including tensile unloading beyond
// first touch. At the fold, d(delta)/da = 0 and delta = -3 a_min²/R.
fn normal_law(delta: f64, r: f64, e: f64, gamma: f64) -> Option<(f64, f64)> {
    if gamma == 0. {
        if delta <= 0. {
            return None;
        }
        let a = (r * delta).sqrt();
        return Some((a, 4. / 3. * e * a * delta));
    }
    let mut lo = (PI * gamma * r * r / (8. * e)).cbrt();
    if delta < -3. * lo * lo / r {
        return None;
    }
    let mut hi = 4. * lo + (r * delta.max(0.)).sqrt();
    for _ in 0..40 {
        let a = (lo + hi) * 0.5;
        if a * a / r - (2. * PI * gamma * a / e).sqrt() < delta {
            lo = a
        } else {
            hi = a
        }
    }
    let a = (hi + lo) / 2.;
    let ea3 = e * a.powi(3);
    Some((a, 4. * ea3 / (3. * r) - (8. * PI * gamma * ea3).sqrt()))
}

#[derive(Clone, Copy, Default)]
pub(super) struct Wrench {
    pub force: V,
    pub torque: V,
}
#[derive(Clone, Copy)]
pub(super) struct History {
    normal: V,
    slip: V,
}
pub(super) struct Contact {
    pub n: V, // normal pointing into particle i
    pub delta: f64,
    pub old: Option<History>,
    pub dt: f64,
}

impl ContactMaterial {
    pub(super) fn resolve(
        self,
        i: &Particle,
        j: Option<&Particle>,
        c: Contact,
    ) -> Option<(Wrench, Wrench, History)> {
        let Contact { n, delta, old, dt } = c;
        if delta < 0. && old.is_none() {
            return None;
        }
        let (r, m, factor, gamma) = match j {
            Some(p) => (
                i.radius_m * p.radius_m / (i.radius_m + p.radius_m),
                i.mass_kg * p.mass_kg / (i.mass_kg + p.mass_kg),
                0.5,
                self.gamma_j_m2,
            ),
            None => (i.radius_m, i.mass_kg, 1., 0.),
        };
        let e = factor * self.modulus();
        let (a, elastic) = normal_law(delta, r, e, gamma)?;
        // Use a common force application point so spin plus orbital angular
        // momentum is conserved even during finite overlap.
        let arm = mul(n, -i.radius_m + delta * factor);
        let mut rel = add(i.velocity_m_s, cross(i.spin_rad_s, arm));
        let mut omega = i.spin_rad_s;
        let mut other_arm = [0.; 3];
        if let Some(p) = j {
            other_arm = mul(n, p.radius_m - delta * 0.5);
            rel = sub(rel, add(p.velocity_m_s, cross(p.spin_rad_s, other_arm)));
            omega = sub(omega, p.spin_rad_s);
        }
        let vn = dot(rel, n);
        let vt = sub(rel, mul(n, vn));
        let log_e = self.restitution.ln();
        let beta = -log_e / log_e.hypot(PI);
        let damping = 2. * (5. / 6_f64).sqrt() * beta * m.sqrt();
        // Keep the full dashpot through restitution until geometric separation.
        // Clipping the unloading tail would change the prescribed bounce speed.
        let fnormal = elastic - damping * (2. * e * a).sqrt() * vn;
        let kt = 8. * factor * self.shear() * a / (2. - self.poisson);
        let ct = damping * kt.sqrt();
        let mut slip = mul(vt, dt);
        if let Some(h) = old {
            // Parallel transport between tangent planes by the shortest rotation.
            let denom = 1. + dot(n, h.normal);
            if denom > 1e-10 {
                slip = add(
                    slip,
                    sub(h.slip, mul(add(n, h.normal), dot(h.slip, n) / denom)),
                );
            }
        }
        let mut ft = sub(mul(slip, -kt), mul(vt, ct));
        let limit = self.friction * fnormal.abs();
        let mag = norm(ft);
        if mag > limit {
            ft = mul(ft, limit / mag);
            slip = mul(add(ft, mul(vt, ct)), -1. / kt);
        }
        let roll = sub(omega, mul(n, dot(omega, n)));
        let mut moment = self.rolling_friction * r * fnormal.abs();
        // Limit the discrete impulse to stopping the relative rolling mode.
        let inv_inertia = i.inertia().recip() + j.map_or(0., |p| p.inertia().recip());
        let speed = norm(roll);
        if dt > 0. {
            moment = moment.min(speed / (dt * inv_inertia))
        }
        let tr = if speed > 0. {
            mul(roll, -moment / speed)
        } else {
            [0.; 3]
        };
        let force = add(mul(n, fnormal), ft);
        let first = Wrench {
            force,
            torque: add(cross(arm, ft), tr),
        };
        let second = Wrench {
            force: mul(force, -1.),
            torque: mul(add(cross(other_arm, ft), tr), -1.),
        };
        Some((first, second, History { normal: n, slip }))
    }
}
