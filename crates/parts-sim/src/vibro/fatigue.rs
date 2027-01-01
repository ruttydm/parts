//! One-sided frequency moments (Hz, not rad/s), stress amplitudes in MPa.
use super::positive;
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct SpectralMoments {
    pub m0: f64,
    pub m1: f64,
    pub m2: f64,
    pub m4: f64,
}

impl SpectralMoments {
    pub(super) fn accumulate(&mut self, f: f64, power: f64) {
        self.m0 += power;
        self.m1 += power * f;
        self.m2 += power * f * f;
        self.m4 += power * f.powi(4);
    }

    pub fn gamma(self) -> f64 {
        if self.m0 == 0. {
            return 0.;
        }
        (self.m2 / self.m0.sqrt() / self.m4.sqrt()).clamp(0., 1.)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FatigueSpec {
    /// Basquin N * (stress amplitude in MPa)^exponent = c.
    pub c: f64,
    pub exponent: f64,
    pub duration_s: f64,
    pub allowable_mpa: f64,
}

impl Default for FatigueSpec {
    /// Illustrative S-N data only. Replace with the actual detail category.
    fn default() -> Self {
        Self {
            c: 1e16,
            exponent: 5.,
            duration_s: 120.,
            allowable_mpa: 240.,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Dirlik {
    pub sigma_mpa: f64,
    pub x_m: f64,
    pub d1: f64,
    pub d2: f64,
    pub d3: f64,
    pub r: f64,
    pub q: f64,
}

impl Dirlik {
    fn from_moments(s: SpectralMoments) -> Self {
        let gamma = s.gamma();
        let sigma_mpa = s.m0.sqrt();
        let x_m = s.m1 / s.m0 * (s.m2 / s.m4).sqrt();
        // The fit has a removable singularity for a spectral line.
        if 1. - gamma < 1e-10 {
            return Self {
                sigma_mpa,
                x_m,
                d1: 0.,
                d2: 0.,
                d3: 1.,
                r: 1.,
                q: 0.,
            };
        }
        let d1 = 2. * (x_m - gamma * gamma) / (1. + gamma * gamma);
        let denom = 1. - gamma - d1 + d1 * d1;
        let r = (gamma - x_m - d1 * d1) / denom;
        let d2 = denom / (1. - r);
        let d3 = 1. - d1 - d2;
        // gamma - d3 - d2*r equals d1², avoiding cancellation for small d1.
        let q = 1.25 * d1;
        Self {
            sigma_mpa,
            x_m,
            d1,
            d2,
            d3,
            r,
            q,
        }
    }

    /// Density per MPa of alternating stress (half the rainflow range).
    pub fn amplitude_pdf(self, amplitude_mpa: f64) -> f64 {
        if amplitude_mpa < 0. {
            return 0.;
        }
        let z = amplitude_mpa / self.sigma_mpa;
        let exponential = if self.d1 == 0. {
            0.
        } else {
            self.d1 / self.q * (-z / self.q).exp()
        };
        let rayleigh = |scale: f64| z / scale.powi(2) * (-0.5 * (z / scale).powi(2)).exp();
        (exponential + self.d2 * rayleigh(self.r) + self.d3 * rayleigh(1.)) / self.sigma_mpa
    }

    // Closed integral of amplitude^m against the exponential and two Rayleigh components.
    fn moment(self, m: f64) -> f64 {
        let exponential = self.d1 * self.q.powf(m) * gamma_fn(1. + m);
        let rayleigh =
            (self.d2 * self.r.abs().powf(m) + self.d3) * 2_f64.powf(m / 2.) * gamma_fn(1. + m / 2.);
        self.sigma_mpa.powf(m) * (exponential + rayleigh)
    }
}

// Positive arguments only. Shift up via Γ(x+1) = xΓ(x), then log Stirling
// through the x^-9 term (next term below 3e-15 at x >= 12).
fn gamma_fn(mut x: f64) -> f64 {
    let mut scale = 1.;
    while x < 12. {
        scale *= x;
        x += 1.;
    }
    let y = 1. / (x * x);
    let series =
        (1. / 12. + y * (-1. / 360. + y * (1. / 1260. + y * (-1. / 1680. + y / 1188.)))) / x;
    ((x - 0.5) * x.ln() - x + 0.5 * TAU.ln() + series).exp() / scale
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct FatigueReport {
    pub dirlik: Option<Dirlik>,
    pub peaks_hz: f64,
    pub upcrossings_hz: f64,
    pub dirlik_damage: f64,
    pub steinberg_damage: f64,
    /// None denotes zero predicted damage rate.
    pub dirlik_life_s: Option<f64>,
    pub steinberg_life_s: Option<f64>,
}

/// Three-band Miner sum. The scene uses the mean positive zero-crossing rate.
pub fn steinberg_damage(sigma_mpa: f64, cycles_hz: f64, sn: FatigueSpec) -> f64 {
    let m = sn.exponent;
    cycles_hz * sn.duration_s / sn.c
        * sigma_mpa.powf(m)
        * (0.6831 + 0.271 * 2_f64.powf(m) + 0.0433 * 3_f64.powf(m))
}

pub fn spectral_fatigue(
    s: SpectralMoments,
    sn: FatigueSpec,
) -> Result<FatigueReport, &'static str> {
    if !positive(&[sn.c, sn.exponent, sn.duration_s, sn.allowable_mpa]) {
        return Err("Invalid Basquin parameters, duration or allowable");
    }
    if [s.m0, s.m1, s.m2, s.m4] == [0.; 4] {
        return Ok(FatigueReport::default());
    }
    if !positive(&[s.m0, s.m1, s.m2, s.m4])
        || s.m1 > s.m0.sqrt() * s.m2.sqrt() * (1. + 1e-10)
        || s.m2 > s.m0.sqrt() * s.m4.sqrt() * (1. + 1e-10)
    {
        return Err("Invalid stress spectrum");
    }
    let dirlik = Dirlik::from_moments(s);
    let peaks_hz = (s.m4 / s.m2).sqrt();
    let upcrossings_hz = (s.m2 / s.m0).sqrt();
    let dirlik_damage = peaks_hz * sn.duration_s / sn.c * dirlik.moment(sn.exponent);
    let steinberg_damage = steinberg_damage(dirlik.sigma_mpa, upcrossings_hz, sn);
    let life = sn.duration_s / dirlik_damage;
    let band_life = sn.duration_s / steinberg_damage;
    if !positive(&[
        dirlik_damage,
        steinberg_damage,
        life,
        band_life,
        dirlik.r.abs(),
    ]) || dirlik.q < 0.
    {
        return Err("Singular Dirlik fit or fatigue result outside numerical range");
    }
    Ok(FatigueReport {
        dirlik: Some(dirlik),
        peaks_hz,
        upcrossings_hz,
        dirlik_damage,
        steinberg_damage,
        dirlik_life_s: Some(life),
        steinberg_life_s: Some(band_life),
    })
}
