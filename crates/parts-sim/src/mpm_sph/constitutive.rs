//! Finite-strain constitutive updates in the principal basis.
use std::array::from_fn;

pub type Vector = [f64; 3];
pub type Mat3 = [Vector; 3];
pub const IDENTITY: Mat3 = diagonal([1.; 3]);

pub const fn diagonal([x, y, z]: Vector) -> Mat3 {
    [[x, 0., 0.], [0., y, 0.], [0., 0., z]]
}
pub fn transpose(a: Mat3) -> Mat3 {
    from_fn(|i| from_fn(|j| a[j][i]))
}
pub(crate) fn dot(a: Vector, b: Vector) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vector, b: Vector) -> Vector {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(crate) fn norm(x: Vector) -> f64 {
    dot(x, x).sqrt()
}
pub(crate) fn sub(a: Vector, b: Vector) -> Vector {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn unit(a: Vector) -> Vector {
    let n = norm(a);
    a.map(|x| x / n)
}
pub fn determinant(a: Mat3) -> f64 {
    dot(cross(a[0], a[1]), a[2])
}
pub(crate) fn mv(a: Mat3, x: Vector) -> Vector {
    [dot(a[0], x), dot(a[1], x), dot(a[2], x)]
}
pub fn mat_mul(a: Mat3, b: Mat3) -> Mat3 {
    let bt = transpose(b);
    a.map(|r| mv(bt, r))
}
fn spectral(u: Mat3, s: Vector, vt: Mat3) -> Mat3 {
    mat_mul(u, from_fn(|i| vt[i].map(|x| s[i] * x)))
}

/// Both factors are proper rotations. Reflections carry a negative last stretch.
#[derive(Debug, Clone, Copy)]
pub struct Svd3 {
    pub u: Mat3,
    pub sigma: Vector,
    pub vt: Mat3,
}
impl Svd3 {
    pub fn reconstruct(self) -> Mat3 {
        spectral(self.u, self.sigma, self.vt)
    }
}

/// Cyclic symmetric Jacobi eigensolve of the scaled Gram matrix. Measure
/// stretches directly from Fv to avoid square roots of cancelled eigenvalues.
pub fn svd3(f: Mat3) -> Svd3 {
    let scale = f.iter().flatten().fold(0.0_f64, |m, &x| m.max(x.abs()));
    if scale == 0. {
        return Svd3 {
            u: IDENTITY,
            sigma: [0.; 3],
            vt: IDENTITY,
        };
    }
    let a = f.map(|row| row.map(|x| x / scale));
    let mut g = mat_mul(transpose(a), a);
    let mut v = IDENTITY;
    for _ in 0..16 {
        let mut changed = false;
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            let off = g[p][q];
            if off.abs() <= f64::EPSILON * (g[p][p] * g[q][q]).abs().sqrt() {
                continue;
            }
            changed = true;
            let t0 = (g[q][q] - g[p][p]) / (2. * off);
            let t = t0.signum() / (t0.abs() + t0.hypot(1.));
            let c = 1. / (1. + t * t).sqrt();
            let s = t * c;
            g[p][p] -= t * off;
            g[q][q] += t * off;
            g[p][q] = 0.;
            g[q][p] = 0.;
            let r = 3 - p - q;
            let (x, y) = (g[r][p], g[r][q]);
            g[r][p] = c * x - s * y;
            g[p][r] = g[r][p];
            g[r][q] = s * x + c * y;
            g[q][r] = g[r][q];
            for row in &mut v {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
        }
        if !changed {
            break;
        }
    }
    let mut vt = transpose(v);
    vt.sort_by(|x, y| norm(mv(a, *y)).total_cmp(&norm(mv(a, *x))));
    vt[2] = cross(vt[0], vt[1]);
    let [x, y, z] = vt.map(|r| mv(a, r));
    let u0 = unit(x);
    let perp = sub(y, u0.map(|e| e * dot(u0, y)));
    let u1 = if norm(perp) > 1e-14 {
        unit(perp)
    } else {
        unit(cross(u0, IDENTITY[usize::from(u0[0].abs() > 0.8)]))
    };
    let u2 = unit(cross(u0, u1));
    Svd3 {
        u: transpose([u0, u1, u2]),
        sigma: [norm(x) * scale, dot(u1, y) * scale, dot(u2, z) * scale],
        vt,
    }
}

/// Proper rotation R and symmetric right stretch S, including rank-deficient F.
pub fn polar_decomposition(f: Mat3) -> (Mat3, Mat3) {
    let Svd3 { u, sigma, vt } = svd3(f);
    (mat_mul(u, vt), spectral(transpose(vt), sigma, vt))
}

#[derive(Clone, Copy, Debug)]
pub enum SolidModel {
    NeoHookean,
    /// Single-term energy 2μ/α² Σ(sᵢ^α − 1) − 2μ/α ln J + λ/2 (ln J)².
    Ogden {
        alpha: f64,
    },
    /// Non-associated, zero dilation in shear, with a tensile apex cutoff.
    DruckerPrager {
        friction_deg: f64,
        cohesion_pa: f64,
    },
}
#[derive(Clone, Copy, Debug)]
pub enum DamageLaw {
    None,
    /// Local irreversible crack-band approximation with characteristic length h.
    Rankine {
        tensile_pa: f64,
        fracture_j_m2: f64,
    },
    /// Ductile softening between two equivalent deviatoric Hencky strains.
    Ductile {
        onset: f64,
        failure: f64,
    },
}
#[derive(Clone, Copy, Debug)]
pub struct MpmMaterial {
    pub density_kg_m3: f64,
    pub mu_pa: f64,
    pub lambda_pa: f64,
    pub model: SolidModel,
    pub damage: DamageLaw,
}
impl Default for MpmMaterial {
    fn default() -> Self {
        Self {
            density_kg_m3: 1150.,
            mu_pa: 2e6,
            lambda_pa: 8e6,
            model: SolidModel::NeoHookean,
            damage: DamageLaw::Ductile {
                onset: 1.2,
                failure: 2.5,
            },
        }
    }
}
impl MpmMaterial {
    pub(crate) fn valid(self) -> bool {
        let positive = |x: f64| x.is_finite() && x > 0.;
        positive(self.mu_pa)
            && positive(self.density_kg_m3)
            && self.lambda_pa.is_finite()
            && self.lambda_pa >= 0.
            && match self.model {
                SolidModel::NeoHookean => true,
                SolidModel::Ogden { alpha } => alpha.is_finite() && alpha != 0.,
                SolidModel::DruckerPrager {
                    friction_deg,
                    cohesion_pa,
                } => {
                    (0.0..90.).contains(&friction_deg)
                        && cohesion_pa.is_finite()
                        && cohesion_pa >= 0.
                }
            }
            && match self.damage {
                DamageLaw::None => true,
                DamageLaw::Rankine {
                    tensile_pa,
                    fracture_j_m2,
                } => positive(tensile_pa) && positive(fracture_j_m2),
                DamageLaw::Ductile { onset, failure } => {
                    onset >= 0. && failure.is_finite() && failure > onset
                }
            }
    }
}
#[derive(Debug, Clone, Copy)]
pub struct StressState {
    pub elastic_f: Mat3,
    pub first_piola: Mat3,
    pub cauchy: Mat3,
    pub principal_pa: Vector,
    pub damage: f64,
    pub equivalent_strain: f64,
}
fn deviator(e: Vector) -> Vector {
    let mean = e.iter().sum::<f64>() / 3.;
    e.map(|x| x - mean)
}
/// Project onto q ≤ M p + k in Kirchhoff stress (triaxial compression fit).
/// The returned stretches describe only the elastic part of F.
pub fn drucker_prager_return(
    stretches: Vector,
    mu: f64,
    lambda: f64,
    friction_deg: f64,
    cohesion_pa: f64,
) -> Vector {
    let phi = friction_deg.to_radians();
    let mut e = stretches.map(f64::ln);
    let dev = deviator(e);
    let bulk = lambda + 2. * mu / 3.;
    let p = -bulk * e.iter().sum::<f64>();
    let limit = 6. * (p * phi.sin() + cohesion_pa * phi.cos()) / (3. - phi.sin());
    if limit < 0. {
        return [(cohesion_pa / phi.tan() / (3. * bulk)).exp(); 3];
    }
    let q = 6f64.sqrt() * mu * norm(dev);
    if q <= limit {
        return stretches;
    }
    for i in 0..3 {
        e[i] -= dev[i] * (1. - limit / q)
    }
    e.map(f64::exp)
}

/// Undamaged compressible Neo-Hookean material. Returns None outside J > 0.
pub fn neo_hookean(f: Mat3, mu_pa: f64, lambda_pa: f64) -> Option<StressState> {
    constitutive_update(
        f,
        MpmMaterial {
            mu_pa,
            lambda_pa,
            damage: DamageLaw::None,
            ..Default::default()
        },
        0.,
        1.,
    )
}

/// Evaluate stress and advance the irreversible history. Reject invalid or
/// inverted configurations so the integrator can report a failed step.
pub fn constitutive_update(
    f: Mat3,
    m: MpmMaterial,
    previous_damage: f64,
    h_m: f64,
) -> Option<StressState> {
    if !m.valid()
        || !(0.0..=1.).contains(&previous_damage)
        || !h_m.is_finite()
        || h_m <= 0.
        || !f.iter().flatten().all(|x| x.is_finite())
    {
        return None;
    }
    let mut sv = svd3(f);
    if sv.sigma.iter().any(|&s| s <= 0.) {
        return None;
    }
    let (mu, lambda) = (m.mu_pa, m.lambda_pa);
    let elastic_f = if let SolidModel::DruckerPrager {
        friction_deg,
        cohesion_pa,
    } = m.model
    {
        sv.sigma = drucker_prager_return(sv.sigma, mu, lambda, friction_deg, cohesion_pa);
        sv.reconstruct()
    } else {
        f
    };
    let e = sv.sigma.map(f64::ln);
    let j = sv.sigma.iter().product::<f64>();
    let vol = lambda * j.ln();
    let mut stress = sv.sigma.map(|s| {
        let tau = match m.model {
            SolidModel::NeoHookean => mu * (s * s - 1.),
            SolidModel::Ogden { alpha } => 2. * mu / alpha * (alpha * s.ln()).exp_m1(),
            SolidModel::DruckerPrager { .. } => 2. * mu * s.ln(),
        };
        (tau + vol) / j
    });
    if !stress.iter().all(|x| x.is_finite()) {
        return None;
    }
    let eq = (2.0_f64 / 3.).sqrt() * norm(deviator(e));
    let trial = match m.damage {
        DamageLaw::None => 0.,
        DamageLaw::Ductile { onset, failure } => (eq - onset) / (failure - onset),
        DamageLaw::Rankine {
            tensile_pa,
            fracture_j_m2,
        } => {
            let peak = stress.into_iter().fold(0., f64::max);
            let young = mu * (3. * lambda + 2. * mu) / (lambda + mu);
            // Exponential post-peak traction vs crack opening. Squared degradation
            // reproduces σt exp(-σt w/Gf), with w ≈ h (σtrial − σt)/E.
            if peak > tensile_pa {
                let opening = h_m * (peak - tensile_pa) / young;
                1. - (tensile_pa / peak * (-tensile_pa * opening / fracture_j_m2).exp()).sqrt()
            } else {
                0.
            }
        }
    };
    let damage = previous_damage.max(trial).min(1.);
    for s in &mut stress {
        if *s > 0. {
            *s *= (1. - damage).powi(2)
        }
    }
    let first_piola = spectral(sv.u, from_fn(|i| stress[i] * j / sv.sigma[i]), sv.vt);
    let cauchy = spectral(sv.u, stress, transpose(sv.u));
    if !first_piola
        .iter()
        .chain(&cauchy)
        .flatten()
        .all(|x| x.is_finite())
    {
        return None;
    }
    Some(StressState {
        elastic_f,
        first_piola,
        cauchy,
        principal_pa: stress,
        damage,
        equivalent_strain: eq,
    })
}
