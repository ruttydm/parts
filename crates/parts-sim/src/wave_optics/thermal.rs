//! Axisymmetric, thickness-averaged conduction to an isothermal circular rim.
//! Neglects face cooling, photoelastic stress, and mount constraints.
use super::{Complex, THERMAL_LENS, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::{EULER_GAMMA, PI, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ThermalProperties {
    pub index: f64,
    pub conductivity_w_m_k: f64,
    pub dn_dt_per_k: f64,
    pub cte_per_k: f64,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum WindowMaterial {
    FusedSilica,
    BK7,
    ZnSe,
    Sapphire,
    Custom(ThermalProperties),
}

impl WindowMaterial {
    /// Representative room-temperature values (ZnSe at 10.6 μm, others
    /// near 1 μm). Use measured lot and orientation data for final designs.
    pub fn properties(self) -> ThermalProperties {
        let (index, conductivity_w_m_k, dn_dt_per_k, cte_per_k) = match self {
            Self::FusedSilica => (1.45, 1.38, 10e-6, 0.55e-6),
            Self::BK7 => (1.507, 1.114, 2.4e-6, 7.1e-6),
            Self::ZnSe => (2.403, 18., 61e-6, 7.1e-6),
            Self::Sapphire => (1.75, 35., 13e-6, 5.3e-6),
            Self::Custom(p) => return p,
        };
        ThermalProperties {
            index,
            conductivity_w_m_k,
            dn_dt_per_k,
            cte_per_k,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct LaserSpec {
    pub material: WindowMaterial,
    /// Full Gaussian power entering the material before aperture clipping.
    pub power_w: f64,
    /// Intensity attenuation coefficient in inverse metres.
    pub absorption_per_m: f64,
    /// Collimated beam 1/e² intensity radius at the window.
    pub waist_m: f64,
    pub thickness_m: f64,
    pub window_radius_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ThermalLensReport {
    pub laser: LaserSpec,
    /// Beer-Lambert loss for the full Gaussian, used for on-axis curvature.
    pub absorbed_power_w: f64,
    pub intercepted_heat_w: f64,
    pub center_rise_k: f64,
    pub chi_eff_per_k: f64,
    /// None represents zero lens power.
    pub thermal_focal_length_m: Option<f64>,
    pub focus_shift_m: f64,
    pub rayleigh_range_m: f64,
    /// On-axis at nominal focus, relative to the same cold truncated beam.
    pub strehl: f64,
    pub diagnostics: Vec<String>,
}

// Ein(x) = integral_0^x (1-exp(-t))/t dt. Series at the origin,
// Euler's constant + log(x) + E1(x) by continued fraction in the tail.
fn ein(x: f64) -> f64 {
    if x <= 4. {
        let mut term = x;
        let mut sum = x;
        for i in 2..64 {
            let k = i as f64;
            term *= -x / k;
            sum += term / k;
            if term.abs() < f64::EPSILON * sum {
                break;
            }
        }
        return sum;
    }
    let mut tail = 0.;
    for i in (1..=40).rev() {
        let k = i as f64;
        tail = k * k / (x + 2. * k + 1. - tail);
    }
    EULER_GAMMA + x.ln() + (-x).exp() / (x + 1. - tail)
}

impl ThermalLensReport {
    fn drop_k(&self, radius_m: f64) -> f64 {
        let l = self.laser;
        let k = l.material.properties().conductivity_w_m_k;
        self.absorbed_power_w / (4. * PI * k * l.thickness_m)
            * ein(2. * (radius_m / l.waist_m).powi(2))
    }

    /// Temperature relative to the cooled rim, inside the disk.
    pub fn temperature_rise_k(&self, radius_m: f64) -> f64 {
        self.center_rise_k - self.drop_k(radius_m)
    }

    /// Actual Gaussian solution relative to the center. Its near-axis term
    /// is -r²/(2 f_th), with the outer zones departing from a parabola.
    pub fn opd_m(&self, radius_m: f64) -> f64 {
        -self.chi_eff_per_k * self.laser.thickness_m * self.drop_k(radius_m)
    }
}

/// Thin lenses in contact, with an initially collimated fundamental mode.
/// The reference Rayleigh range uses the cold diffraction-limited waist.
pub fn thermal_lens(
    laser: LaserSpec,
    wavelength_m: f64,
    focal_length_m: f64,
) -> Result<ThermalLensReport, &'static str> {
    let p = laser.material.properties();
    if !positive(&[
        laser.waist_m,
        laser.thickness_m,
        laser.window_radius_m,
        wavelength_m,
        focal_length_m,
        p.index,
        p.conductivity_w_m_k,
    ]) || ![laser.power_w, laser.absorption_per_m]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.)
    {
        return Err("#REF! Invalid window or laser parameters");
    }
    let chi = p.dn_dt_per_k + (p.index - 1.) * p.cte_per_k;
    let absorbed = -laser.power_w * (-laser.absorption_per_m * laser.thickness_m).exp_m1();
    let power = absorbed * chi / (PI * p.conductivity_w_m_k * laser.waist_m.powi(2));
    let shift = -focal_length_m.powi(2) * power / (1. + focal_length_m * power);
    let zr = wavelength_m / PI * (focal_length_m / laser.waist_m).powi(2);
    let aperture = (laser.window_radius_m / laser.waist_m).powi(2);
    if !positive(&[zr, aperture])
        || !shift.is_finite()
        || (power != 0. && !power.recip().is_finite())
    {
        return Err("#REF! Invalid thermal power or afocal system");
    }
    let mut result = ThermalLensReport {
        laser,
        absorbed_power_w: absorbed,
        intercepted_heat_w: -absorbed * (-2. * aperture).exp_m1(),
        center_rise_k: 0.,
        chi_eff_per_k: chi,
        thermal_focal_length_m: (power != 0.).then(|| power.recip()),
        focus_shift_m: shift,
        rayleigh_range_m: zr,
        strehl: 1.,
        diagnostics: vec![],
    };
    result.center_rise_k = result.drop_k(laser.window_radius_m);
    // Area quadrature in u=(r/w)^2. Resolve the steepest phase gradient
    // near the origin and ignore only amplitudes below exp(-32).
    let end = aperture.min(32.);
    let slope = PI * laser.waist_m.powi(2) * power.abs() / wavelength_m;
    let count = (end * (1. + slope) * 128.).ceil() as usize;
    if count > 1_000_000 || !result.center_rise_k.is_finite() {
        return Err("#APPROX! Thermal phase exceeds radial quadrature resolution");
    }
    let count = count.max(512).next_multiple_of(2);
    let mut amplitude = Complex::default();
    let mut reference = 0.;
    // Composite Simpson weights. The common step cancels in the ratio.
    for i in 0..=count {
        let u = i as f64 * end / count as f64;
        let coefficient = if i == 0 || i == count {
            1.
        } else if i.is_multiple_of(2) {
            2.
        } else {
            4.
        };
        let weight = coefficient * (-u).exp();
        let phase = TAU * result.opd_m(laser.waist_m * u.sqrt()) / wavelength_m;
        amplitude = amplitude + Complex::cis(phase) * weight;
        reference += weight;
    }
    result.strehl = amplitude.norm_sq() / (reference * reference);
    if !result.strehl.is_finite() {
        return Err("#REF! Non-finite thermal phase");
    }
    if shift.abs() > zr || result.strehl < 0.8 {
        result.diagnostics.push(THERMAL_LENS.into());
    }
    Ok(result)
}
