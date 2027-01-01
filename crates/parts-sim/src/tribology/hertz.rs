//! Frictionless Hertz half-spaces. x is the rolling direction (minor axis),
//! y is transverse. Positive z points into the first solid. Compression is negative.
use super::positive;
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Elastic {
    pub young_pa: f64,
    pub poisson: f64,
}

impl Elastic {
    pub const STEEL: Self = Self {
        young_pa: 210e9,
        poisson: 0.3,
    };
    pub fn reduced_modulus(self, other: Self) -> Result<f64, &'static str> {
        let mut compliance = 0.;
        for m in [self, other] {
            if !(positive(m.young_pa) && m.poisson > -1. && m.poisson < 0.5) {
                return Err("Invalid isotropic elastic constants");
            }
            compliance += (1. - m.poisson.powi(2)) / m.young_pa;
        }
        let e = compliance.recip();
        positive(e).then_some(e).ok_or("Invalid reduced modulus")
    }
}

/// Principal **relative** radii, e.g. (1/R1 + 1/R2)^-1 for external contact.
/// For a sphere set both point radii equal. Require ry >= rx.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum ContactGeometry {
    Line { radius_m: f64, length_m: f64 },
    Point { rx_m: f64, ry_m: f64 },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct HertzSpec {
    pub geometry: ContactGeometry,
    pub load_n: f64,
    pub solids: [Elastic; 2],
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Stress {
    pub z_m: f64,
    pub sigma_x_pa: f64,
    pub sigma_y_pa: f64,
    pub sigma_z_pa: f64,
    pub tau_max_pa: f64,
    pub von_mises_pa: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HertzReport {
    pub input: HertzSpec,
    pub reduced_modulus_pa: f64,
    /// Transverse semi-axis or half the effective roller length.
    pub a_m: f64,
    pub b_m: f64,
    pub p0_pa: f64,
    pub mean_pressure_pa: f64,
    pub max_shear: Stress,
    /// Centreline samples through 5 b, including the refined maximum.
    pub profile: Vec<Stress>,
}

// Integrate the angular spectrum of the elliptical pressure over one quadrant.
// Gauss-Legendre on dyadic panels resolves the narrow peak at theta=pi/2.
// Each node carries D=b|k|, kx²/|k|² and its normalized angular weight.
fn spectrum(aspect: f64) -> Vec<(f64, f64, f64)> {
    let mut nodes = Vec::new();
    let mut hi = FRAC_PI_2;
    while hi > 0. {
        let lo = if hi * aspect > 1. { hi / 2. } else { 0. };
        for (u, w) in [
            (0.1834346424956498, 0.362683783378362),
            (0.525532409916329, 0.3137066458778873),
            (0.7966664774136267, 0.2223810344533745),
            (0.9602898564975363, 0.1012285362903763),
        ] {
            for sign in [-1., 1.] {
                let (x, y) = ((hi + lo + sign * u * (hi - lo)) / 2.).sin_cos();
                let d = x.hypot(y / aspect);
                nodes.push((d, (x / d).powi(2), w * (hi - lo) / PI));
            }
        }
        hi = lo;
    }
    nodes
}

// Surface displacement transform 2 p(k)/(E* |k|). Matching its two second
// derivatives to 1/Rx and 1/Ry gives b^3=3 F Rx <D cos²(phi)>/(2 E* aspect).
fn curvature(aspect: f64) -> (f64, f64) {
    spectrum(aspect)
        .iter()
        .fold((0., 0.), |(x, y), &(d, c, w)| {
            (x + w * d * c, y + w * d * (1. - c))
        })
}

fn ellipse(rx: f64, ry: f64, load: f64, e: f64) -> Result<(f64, f64), &'static str> {
    let ratio = ry / rx;
    if !positive(rx) || !positive(ry) || !(1.0..=1e6).contains(&ratio) {
        return Err("Require positive radii and 1 <= Ry/Rx <= 1e6");
    }
    if rx == ry {
        let a = (0.75 * load * rx / e).cbrt();
        return Ok((a, a));
    }
    let (mut lo, mut hi) = (1., ratio);
    for _ in 0..60 {
        let mid = (lo + hi) / 2.;
        let (x, y) = curvature(mid);
        if x < ratio * y {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let b = (1.5 * load * rx * curvature(hi).0 / (e * hi)).cbrt();
    Ok((hi * b, b))
}

// Avoid subtractive cancellation in the far field.
fn attenuation(t: f64) -> f64 {
    if t < 100. {
        1. - t * 1_f64.atan2(t)
    } else {
        let q = t.recip().powi(2);
        q * (1. / 3. - q * (1. / 5. - q / 7.))
    }
}

struct Axis {
    nu: f64,
    p: f64,
    b: f64,
    geometry: ContactGeometry,
    nodes: Vec<(f64, f64, f64)>,
}

impl Axis {
    fn new(input: HertzSpec, p: f64, a: f64, b: f64) -> Self {
        let nodes = match input.geometry {
            ContactGeometry::Point { rx_m, ry_m } if rx_m != ry_m => spectrum(a / b),
            _ => Vec::new(),
        };
        Self {
            nu: input.solids[0].poisson,
            p,
            b,
            geometry: input.geometry,
            nodes,
        }
    }

    fn at(&self, depth: f64) -> Stress {
        let t = depth;
        let nu = self.nu;
        let [x, y, z] = match self.geometry {
            ContactGeometry::Line { .. } => {
                let r = t.hypot(1.);
                let x = 1. / (r * (r + t).powi(2));
                [x, nu * (x + 1. / r), 1. / r]
            }
            ContactGeometry::Point { rx_m, ry_m } if rx_m == ry_m => {
                let z = 1. / (1. + t * t);
                let x = (1. + nu) * attenuation(t) - 0.5 * z;
                [x, x, z]
            }
            ContactGeometry::Point { .. } => {
                // Boussinesq solution for each Fourier direction. Integrating
                // the radial wave number gives A=1-s atan(1/s). Normal stress
                // is A-sA', longitudinal A+sA', transverse 2 nu A.
                let mut sum = [0.; 3];
                for &(d, c, w) in &self.nodes {
                    let s = t * d;
                    let a = attenuation(s);
                    let normal = 1. / (1. + s * s);
                    let along = 2. * a - normal;
                    let across = 2. * nu * a;
                    sum[0] += w * (c * along + (1. - c) * across);
                    sum[1] += w * ((1. - c) * along + c * across);
                    sum[2] += w * normal;
                }
                sum
            }
        }
        .map(|v| -self.p * v);
        Stress {
            z_m: depth * self.b,
            sigma_x_pa: x,
            sigma_y_pa: y,
            sigma_z_pa: z,
            tau_max_pa: 0.5 * (x.max(y).max(z) - x.min(y).min(z)),
            von_mises_pa: ((x - y).hypot(y - z)).hypot(z - x) / 2_f64.sqrt(),
        }
    }
}

impl HertzReport {
    /// Evaluate the centreline field directly, including beyond the sampled profile.
    pub fn stress_at(&self, z_m: f64) -> Result<Stress, &'static str> {
        if !z_m.is_finite()
            || z_m < 0.
            || !positive(self.b_m)
            || !positive(self.a_m / self.b_m)
            || !(z_m / self.b_m).is_finite()
        {
            return Err("Invalid depth or contact axes");
        }
        Ok(Axis::new(self.input, self.p0_pa, self.a_m, self.b_m).at(z_m / self.b_m))
    }
}

pub fn hertz_contact(s: &HertzSpec) -> Result<HertzReport, &'static str> {
    let f = s.load_n;
    if !positive(f) {
        return Err("Require positive normal force");
    }
    let e = s.solids[0].reduced_modulus(s.solids[1])?;
    let (a, b, mean, p) = match s.geometry {
        ContactGeometry::Line {
            radius_m: r,
            length_m: l,
        } => {
            if !positive(r) || !positive(l) {
                return Err("Require positive roller radius and length");
            }
            let b = (4. * f * r / (PI * l * e)).sqrt();
            (l / 2., b, f / (2. * l * b), 2. * f / (PI * l * b))
        }
        ContactGeometry::Point { rx_m, ry_m } => {
            let (a, b) = ellipse(rx_m, ry_m, f, e)?;
            let mean = f / (PI * a * b);
            (a, b, mean, 1.5 * mean)
        }
    };
    if ![a, b, p, mean, 5. * b].into_iter().all(positive) {
        return Err("Unrepresentable Hertz solution");
    }
    let axis = Axis::new(*s, p, a, b);
    let mut profile: Vec<_> = (0..=200).map(|i| axis.at(i as f64 / 40.)).collect();
    let mut peak = profile[0];
    for sample in &profile {
        if sample.tau_max_pa > peak.tau_max_pa {
            peak = *sample;
        }
    }
    let mut lo = (peak.z_m / b - 0.025).max(0.);
    let mut hi = peak.z_m / b + 0.025;
    for _ in 0..54 {
        let l = (2. * lo + hi) / 3.;
        let r = (lo + 2. * hi) / 3.;
        if axis.at(l).tau_max_pa < axis.at(r).tau_max_pa {
            lo = l;
        } else {
            hi = r;
        }
    }
    let refined = axis.at((hi + lo) / 2.);
    if refined.tau_max_pa > peak.tau_max_pa {
        peak = refined;
        profile.insert(profile.partition_point(|s| s.z_m < peak.z_m), peak);
    }
    Ok(HertzReport {
        input: *s,
        reduced_modulus_pa: e,
        a_m: a,
        b_m: b,
        p0_pa: p,
        mean_pressure_pa: mean,
        max_shear: peak,
        profile,
    })
}
