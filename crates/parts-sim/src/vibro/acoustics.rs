//! Rayleigh integral in the far field of a baffled rectangular panel.
//! Uniform RMS velocity magnitude, travelling bending wave along the length.
use super::positive;
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct RadiatingPanel {
    pub length_m: f64,
    pub width_m: f64,
    pub thickness_m: f64,
    pub young_pa: f64,
    pub poisson: f64,
    pub density_kg_m3: f64,
    pub sound_speed_m_s: f64,
    pub air_density_kg_m3: f64,
}

impl Default for RadiatingPanel {
    fn default() -> Self {
        Self {
            length_m: 0.3,
            width_m: 0.2,
            thickness_m: 0.002,
            young_pa: 69e9,
            poisson: 0.33,
            density_kg_m3: 2700.,
            sound_speed_m_s: 343.,
            air_density_kg_m3: 1.204,
        }
    }
}

fn sinc2(x: f64) -> f64 {
    if x.abs() < 1e-8 {
        1.
    } else {
        (x.sin() / x).powi(2)
    }
}

impl RadiatingPanel {
    pub fn coincidence_hz(self) -> f64 {
        let rigidity =
            self.young_pa * self.thickness_m.powi(3) / (12. * (1. - self.poisson.powi(2)));
        self.sound_speed_m_s.powi(2) / TAU
            * (self.density_kg_m3 * self.thickness_m / rigidity).sqrt()
    }

    /// The aperture transform is a product of two sinc functions. Integrate
    /// its squared magnitude over the outward hemisphere, including sidelobes.
    pub fn radiation_efficiency(self, f_hz: f64) -> Result<f64, &'static str> {
        if !positive(&[
            self.length_m,
            self.width_m,
            self.thickness_m,
            self.young_pa,
            self.density_kg_m3,
            self.air_density_kg_m3,
            self.sound_speed_m_s,
            f_hz,
            self.coincidence_hz(),
        ]) || !(-1. < self.poisson && self.poisson < 0.5)
        {
            return Err("Invalid panel or medium");
        }
        let k = TAU * f_hz / self.sound_speed_m_s;
        let kb = k * (self.coincidence_hz() / f_hz).sqrt();
        // Polar axis along the bending wave. Azimuthal symmetry about y=0.
        let extent = k * self.length_m.hypot(self.width_m);
        if extent > 2048. {
            return Err("Panel too large for angular quadrature");
        }
        let nt = 32 + (2. * extent).ceil() as usize;
        let np = 16 + (k * self.width_m).ceil() as usize;
        let dt = PI / nt as f64;
        let dp = FRAC_PI_2 / np as f64;
        let cosines: Vec<_> = (0..np).map(|j| ((j as f64 + 0.5) * dp).cos()).collect();
        let mut integral = 0.;
        for i in 0..nt {
            let (sin, cos) = ((i as f64 + 0.5) * dt).sin_cos();
            let x = (kb - k * cos) * self.length_m / 2.;
            let y = k * sin * self.width_m / 2.;
            integral += sin * sinc2(x) * cosines.iter().map(|c| sinc2(y * c)).sum::<f64>();
        }
        let efficiency = (k / TAU).powi(2) * self.length_m * self.width_m * 2. * dt * dp * integral;
        if !positive(&[efficiency]) {
            return Err("Invalid radiation integral");
        }
        Ok(efficiency)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SoundReport {
    pub coincidence_hz: f64,
    pub power_w: f64,
    /// Sound power levels re 1 pW, independent of receiver distance.
    pub lw_db: f64,
    pub lwa_db: f64,
    /// Hemispherical mean A-weighted free-field SPL re 20 µPa at 1 m.
    pub lpa_1m_db: f64,
}

// IEC A-weighting magnitude squared, normalized at 1 kHz.
fn a_weight(f: f64) -> f64 {
    let magnitude = |x: f64| {
        let s = x * x;
        12194_f64.powi(2) * s * s
            / ((s + 20.6_f64.powi(2))
                * ((s + 107.7_f64.powi(2)) * (s + 737.9_f64.powi(2))).sqrt()
                * (s + 12194_f64.powi(2)))
    };
    (magnitude(f) / magnitude(1000.)).powi(2)
}

/// Sum uncorrelated bands supplied as (frequency in Hz, RMS normal velocity
/// in m/s). A silent input has no finite logarithmic level.
pub fn radiated_sound(
    panel: &RadiatingPanel,
    bands: &[(f64, f64)],
) -> Result<SoundReport, &'static str> {
    let impedance = panel.air_density_kg_m3 * panel.sound_speed_m_s;
    let mut power_w = 0.;
    let mut weighted = 0.;
    for &(f, v) in bands {
        if v < 0. || !v.is_finite() {
            return Err("Invalid RMS velocity");
        }
        let power =
            impedance * panel.length_m * panel.width_m * v * v * panel.radiation_efficiency(f)?;
        power_w += power;
        weighted += a_weight(f) * power;
    }
    let pressure2 = weighted * impedance / TAU;
    if !positive(&[power_w, weighted, pressure2]) {
        return Err("Sound levels require finite nonzero radiated power");
    }
    Ok(SoundReport {
        coincidence_hz: panel.coincidence_hz(),
        power_w,
        lw_db: 10. * power_w.log10() + 120.,
        lwa_db: 10. * weighted.log10() + 120.,
        lpa_1m_db: 10. * (pressure2.log10() - (20e-6_f64).powi(2).log10()),
    })
}
