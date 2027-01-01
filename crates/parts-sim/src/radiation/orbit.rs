use super::SIGMA;
use parts_geom::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

pub const SOLAR_W_M2: f64 = 1361.;
pub const EARTH_ALBEDO: f64 = 0.30;
pub const EARTH_IR_W_M2: f64 = 237.;
pub const SPACE_K: f64 = 2.725;
pub const EARTH_RADIUS_KM: f64 = 6378.137;
const MU_KM3_S2: f64 = 398600.4418;

/// Circular orbit, cylindrical Earth shadow. Altitude is positive and
/// beta is the signed Sun elevation above the orbital plane (±90 degrees).
pub fn eclipse_fraction(altitude_km: f64, beta_deg: f64) -> f64 {
    let h = altitude_km;
    let r = EARTH_RADIUS_KM;
    let critical_cos = (h * (h + 2. * r)).sqrt() / (r + h);
    let beta_cos = beta_deg.to_radians().cos();
    if beta_cos <= critical_cos {
        0.
    } else {
        (critical_cos / beta_cos).acos() / PI
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Orbit {
    Leo {
        altitude_km: f64,
    },
    Geo,
    /// Equatorial station. Beta is solar declination.
    LunarSurface,
    /// Unobstructed 1 AU sunlight, one rotation per cycle.
    DeepSpace {
        rotation_s: f64,
    },
}

impl Orbit {
    fn altitude(self) -> Option<f64> {
        match self {
            Self::Leo { altitude_km } => Some(altitude_km),
            Self::Geo => Some(35_786.),
            _ => None,
        }
    }

    pub fn period_s(self) -> f64 {
        match self {
            Self::DeepSpace { rotation_s } => rotation_s,
            Self::LunarSurface => 29.53 * 86400.,
            _ => TAU * ((EARTH_RADIUS_KM + self.altitude().unwrap()).powi(3) / MU_KM3_S2).sqrt(),
        }
    }

    pub fn eclipse_fraction(self, beta_deg: f64) -> f64 {
        match self {
            Self::LunarSurface => 0.5,
            Self::DeepSpace { .. } => 0.,
            _ => eclipse_fraction(self.altitude().unwrap(), beta_deg),
        }
    }

    pub(super) fn nadir_cos(self) -> Result<f64, String> {
        if !self.period_s().is_finite() || self.period_s() <= 0. {
            return Err("invalid orbit period".into());
        }
        match self {
            Self::DeepSpace { .. } => Ok(1.),
            Self::LunarSurface => Ok(0.),
            _ => {
                let h = self.altitude().unwrap();
                if h <= 0. {
                    return Err("invalid orbital altitude".into());
                }
                Ok((1. - (EARTH_RADIUS_KM / (EARTH_RADIUS_KM + h)).powi(2)).sqrt())
            }
        }
    }

    // Local vertical frame: -Z nadir, Y orbit normal. At zero phase
    // the spacecraft is at local noon. Projected solid angle of the
    // disk is already included by the hemisphere ray estimator.
    pub(super) fn environment(self, beta_deg: f64, phase: f64) -> Environment {
        let (sb, cb) = beta_deg.to_radians().sin_cos();
        let (s, c) = (TAU * phase).sin_cos();
        let zenith_cos = (cb * c).max(0.);
        let sun = Vec3::new((cb * s) as f32, sb as f32, (cb * c) as f32);
        let (albedo, ir) = match self {
            // Approximate regolith radiance with a 95 K night floor
            // and 390 K peak (NASA Moon Fact Sheet, equatorial range).
            Self::LunarSurface => (
                0.12,
                SIGMA * (95_f64.powi(4) + (390_f64.powi(4) - 95_f64.powi(4)) * zenith_cos),
            ),
            Self::DeepSpace { .. } => (0., 0.),
            _ => (EARTH_ALBEDO, EARTH_IR_W_M2),
        };
        Environment {
            sun,
            reflected_w_m2: albedo * SOLAR_W_M2 * zenith_cos,
            ir_w_m2: ir,
        }
    }
}

pub(super) struct Environment {
    pub sun: Vec3,
    pub reflected_w_m2: f64,
    pub ir_w_m2: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Coating {
    BlackAnodize,
    WhiteThermalPaint,
    GoldMli,
    BareAluminum,
    SolarCellGaAs,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct OpticalProperties {
    pub alpha: f64,
    pub emissivity: f64,
}

impl Coating {
    pub fn properties(self) -> OpticalProperties {
        let (alpha, emissivity) = match self {
            Self::BlackAnodize => (0.88, 0.88),
            Self::WhiteThermalPaint => (0.22, 0.88),
            Self::GoldMli => (0.25, 0.02),
            Self::BareAluminum => (0.15, 0.05),
            Self::SolarCellGaAs => (0.91, 0.85),
        };
        OpticalProperties { alpha, emissivity }
    }
}

/// Idealized foil stack. Neglects seams, compression and spacer conduction.
pub fn mli_emissivity(foil: f64, layers: u32) -> f64 {
    foil / (2. * f64::from(layers) + 1.)
}
