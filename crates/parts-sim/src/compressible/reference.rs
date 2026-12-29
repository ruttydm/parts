//! Independent, inviscid analytical references.
use super::{Gas, State};

pub fn area_mach(m: f64, gamma: f64) -> f64 {
    ((2. + (gamma - 1.) * m * m) / (gamma + 1.)).powf(0.5 * (gamma + 1.) / (gamma - 1.)) / m
}

/// Invert A/A* on either side of the sonic point.
pub fn mach_from_area(ratio: f64, gamma: f64, supersonic: bool) -> Option<f64> {
    if !ratio.is_finite() || ratio < 1. || !gamma.is_finite() || gamma <= 1. {
        return None;
    }
    if ratio == 1. {
        return Some(1.);
    }
    let (mut lo, mut hi) = if supersonic { (1., 2.) } else { (0., 1.) };
    while supersonic && area_mach(hi, gamma) < ratio {
        hi *= 2.;
    }
    for _ in 0..90 {
        let mid = 0.5 * (lo + hi);
        if (area_mach(mid, gamma) < ratio) == supersonic {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(0.5 * (lo + hi))
}

#[derive(Clone, Copy, Debug)]
pub struct ObliqueShock {
    pub beta_rad: f64,
    pub pressure_ratio: f64,
    pub downstream_mach: f64,
}

/// Theta-beta-M equation. Returns None for detached shocks and invalid inputs.
pub fn oblique_shock(m: f64, theta_rad: f64, gamma: f64, strong: bool) -> Option<ObliqueShock> {
    if ![m, theta_rad, gamma].iter().all(|v| v.is_finite())
        || m <= 1.
        || gamma <= 1.
        || theta_rad < 0.
    {
        return None;
    }
    let turn = |b: f64| {
        (2. * ((m * b.sin()).powi(2) - 1.) / (b.tan() * (m * m * (gamma + (2. * b).cos()) + 2.)))
            .atan()
    };
    let mu = (1. / m).asin();
    let normal = std::f64::consts::FRAC_PI_2;
    let (mut a, mut b) = (mu, normal);
    for _ in 0..90 {
        let h = (b - a) / 3.;
        if turn(a + h) < turn(b - h) {
            a += h;
        } else {
            b -= h;
        }
    }
    if theta_rad > turn(a) {
        return None;
    }
    let (mut lo, mut hi) = if strong { (a, normal) } else { (mu, a) };
    for _ in 0..80 {
        let mid = (lo + hi) / 2.;
        if (turn(mid) < theta_rad) != strong {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let beta_rad = 0.5 * (lo + hi);
    let mn2 = (m * beta_rad.sin()).powi(2);
    Some(ObliqueShock {
        beta_rad,
        pressure_ratio: 1. + 2. * gamma / (gamma + 1.) * (mn2 - 1.),
        downstream_mach: ((1. + 0.5 * (gamma - 1.) * mn2) / (gamma * mn2 - 0.5 * (gamma - 1.)))
            .sqrt()
            / (beta_rad - theta_rad).sin(),
    })
}

/// Classic Sod data at x=0.5 on [0,1]. Solve the star pressure by matching
/// the left simple wave to the right Rankine-Hugoniot shock curve.
#[derive(Clone, Copy, Debug)]
pub struct SodExact {
    pub pressure: f64,
    pub contact_speed: f64,
    pub shock_speed: f64,
    pub left_density: f64,
    pub right_density: f64,
}

pub fn sod_exact() -> SodExact {
    let g = Gas::AIR.gamma;
    let k = (g - 1.) / (g + 1.);
    let rare = |p: f64| 2. * g.sqrt() / (g - 1.) * (1. - p.powf((g - 1.) / (2. * g)));
    let shock = |p: f64| (p - 0.1) * (2. / ((g + 1.) * 0.125 * (p + 0.1 * k))).sqrt();
    let (mut lo, mut hi) = (0.1, 1.);
    for _ in 0..70 {
        let p = (lo + hi) * 0.5;
        if rare(p) > shock(p) {
            lo = p;
        } else {
            hi = p;
        }
    }
    let p = (lo + hi) * 0.5;
    SodExact {
        pressure: p,
        contact_speed: rare(p),
        shock_speed: ((g + 1.) * (p + 0.1 * k) / (2. * 0.125)).sqrt(),
        left_density: p.powf(1. / g),
        right_density: 0.125 * (p + 0.1 * k) / (k * p + 0.1),
    }
}

impl SodExact {
    pub fn sample(self, x: f64, t: f64) -> State {
        let gas = Gas::AIR;
        let g = gas.gamma;
        let a = g.sqrt();
        let xi = (x - 0.5) / t;
        if t <= 0. {
            return if x < 0.5 {
                gas.state(1., 0., 0., 1.)
            } else {
                gas.state(0.125, 0., 0., 0.1)
            };
        }
        if xi < -a {
            return gas.state(1., 0., 0., 1.);
        }
        if xi < self.contact_speed - (g * self.pressure / self.left_density).sqrt() {
            let u = 2. * (a + xi) / (g + 1.);
            let c = 1. - 0.5 * (g - 1.) * u / a;
            return gas.state(c.powf(2. / (g - 1.)), u, 0., c.powf(2. * g / (g - 1.)));
        }
        if xi > self.shock_speed {
            return gas.state(0.125, 0., 0., 0.1);
        }
        let rho = if xi < self.contact_speed {
            self.left_density
        } else {
            self.right_density
        };
        gas.state(rho, self.contact_speed, 0., self.pressure)
    }
}
