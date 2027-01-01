#![forbid(unsafe_code)]
//! Nonlinear magnetic fields and loads in SI units. Scene geometry enters in mm.
//! The material envelopes are reversible engineering approximations. They
//! exclude remanence, coercivity and any temperature or rolling-direction effects.

mod coils;
mod eddy;
mod fem;
mod scene;
mod stress;

pub use crate::magnetics::MU_0;
pub use coils::*;
pub use eddy::*;
pub use fem::*;
pub use scene::*;
pub use stress::*;

use serde::{Deserialize, Serialize};

pub const SATURATION: &str = "#SATURATION!";
pub const EDDY_HEAT: &str = "#EDDY_HEAT!";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MagneticMaterial {
    SiliconSteelM19,
    LowCarbonSteel1018,
    Permendur49,
    FerriteMnZn,
    Air,
}

impl MagneticMaterial {
    /// Nominal saturation polarization and initial relative permeability.
    /// These are design assumptions, not batch-specific measurement data.
    pub fn properties(self) -> (Option<f64>, f64) {
        match self {
            Self::SiliconSteelM19 => (Some(1.85), 4000.),
            Self::LowCarbonSteel1018 => (Some(1.95), 1000.),
            Self::Permendur49 => (Some(2.35), 2500.),
            Self::FerriteMnZn => (Some(0.45), 2000.),
            Self::Air => (None, 1.),
        }
    }

    /// Returns (H/B, d(H/B)/d(B²)). Monotone cubic Hermite knee in
    /// x = B/Bsat, y = μ₀H/Bsat, with C¹ joins to the low-field line
    /// and the fully polarized asymptote B = Bsat + μ₀H.
    pub fn reluctivity(self, b_squared: f64) -> (f64, f64) {
        let (sat, mur) = self.properties();
        let Some(bs) = sat else {
            return (1. / MU_0, 0.);
        };
        let x = b_squared.sqrt() / bs;
        let s = 1. / mur;
        if x <= 0.65 {
            return (s / MU_0, 0.);
        }
        let (y, dy) = if x >= 1.035 {
            (x - 1., 1.)
        } else {
            // In each interval the endpoint tangents are positive and
            // bounded by three times the secant (monotonicity criterion).
            let knots = [
                (0.65, 0.65 * s, s),
                (0.90, 1.5 * s, 6. * s),
                (1.00, 0.009 + 2. * s, 0.24),
                (1.035, 0.035, 1.),
            ];
            let i = if x < 0.90 {
                0
            } else if x < 1. {
                1
            } else {
                2
            };
            let (x0, y0, m0) = knots[i];
            let (x1, y1, m1) = knots[i + 1];
            let h = x1 - x0;
            let u = (x - x0) / h;
            let sec = (y1 - y0) / h;
            let a = m0 + m1 - 2. * sec;
            let b = 3. * sec - 2. * m0 - m1;
            (
                y0 + h * u * (m0 + u * (b + u * a)),
                m0 + u * (2. * b + 3. * u * a),
            )
        };
        (y / (MU_0 * x), (dy * x - y) / (2. * MU_0 * x * b_squared))
    }
}
