//! Harmonic diffusion in an infinite conducting slab and a lumped brake.
use super::{EDDY_HEAT, MU_0};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

pub const COPPER_S_M: f64 = 5.96e7;

/// SI skin depth. DC has infinite penetration.
pub fn skin_depth_m(hz: f64, mu_r: f64, conductivity_s_m: f64) -> f64 {
    1. / (PI * hz * MU_0 * mu_r * conductivity_s_m).sqrt()
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct EddyPlate {
    pub thickness_m: f64,
    pub volume_m3: f64,
    pub conductivity_s_m: f64,
    pub mu_r: f64,
}

impl EddyPlate {
    /// Cycle-average Joule loss for equal sinusoidal peak *tangential*
    /// fields at both faces. Real part of k tanh(k t/2) with
    /// k=(1+i)/δ. Thin limit is π²σ f² B² t² V/6, thick limit is
    /// two independent resistive skins. No catastrophic cancellation at DC.
    pub fn joule_w(self, hz: f64, peak_t: f64) -> f64 {
        let d = skin_depth_m(hz, self.mu_r, self.conductivity_s_m);
        let x = self.thickness_m / d;
        if x < 0.01 {
            return self.volume_m3
                * self.conductivity_s_m
                * (PI * hz * peak_t * self.thickness_m).powi(2)
                / 6.;
        }
        let factor = if x > 40. {
            1.
        } else {
            (x.sinh() - x.sin()) / (x.cosh() + x.cos())
        };
        let h = peak_t / (MU_0 * self.mu_r);
        h * h * factor * self.volume_m3 / (self.thickness_m * self.conductivity_s_m * d)
    }

    /// Classical diffusion plus empirical Steinmetz hysteresis loss.
    /// k is in W/(m³ Hz T^alpha), excluding eddy losses to avoid double counting.
    pub fn core_loss_w(self, hz: f64, peak_t: f64, k: f64, alpha: f64) -> f64 {
        self.joule_w(hz, peak_t) + self.volume_m3 * k * hz * peak_t.abs().powf(alpha)
    }

    /// Single shorted-loop approximation for a travelling field with
    /// wavenumber 1/L. The loop time constant is μσL². Integrating an
    /// exponential J² profile reduces the active thickness at high slip.
    /// Signed torque opposes rotation. B is RMS over the active footprint.
    pub fn brake(self, rpm: f64, radius_m: f64, length_m: f64, rms_t: f64) -> BrakeLoad {
        let omega = TAU * rpm / 60.;
        let v = radius_m * omega;
        let reynolds = MU_0 * self.mu_r * self.conductivity_s_m * v.abs() * length_m;
        let x = 2. * self.thickness_m
            / skin_depth_m(v.abs() / (TAU * length_m), self.mu_r, self.conductivity_s_m);
        let active = if x == 0. { 1. } else { -(-x).exp_m1() / x };
        let torque_nm =
            -self.conductivity_s_m * rms_t.powi(2) * self.volume_m3 * v * radius_m * active
                / (1. + reynolds.powi(2));
        BrakeLoad {
            reynolds,
            torque_nm,
            joule_w: -omega * torque_nm,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BrakeLoad {
    pub reynolds: f64,
    pub torque_nm: f64,
    pub joule_w: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HeatCheck {
    pub rise_k: f64,
    pub diagnostics: Vec<String>,
}

/// Lumped steady-state temperature rise above coolant.
pub fn check_eddy_heat(power_w: f64, thermal_k_w: f64, budget_k: f64) -> HeatCheck {
    let rise_k = power_w * thermal_k_w;
    if !rise_k.is_finite()
        || !budget_k.is_finite()
        || power_w < 0.
        || thermal_k_w < 0.
        || budget_k < 0.
    {
        return HeatCheck {
            rise_k: 0.,
            diagnostics: vec!["#APPROX! invalid thermal inputs".into()],
        };
    }
    HeatCheck {
        rise_k,
        diagnostics: if rise_k > budget_k {
            vec![EDDY_HEAT.into()]
        } else {
            vec![]
        },
    }
}
