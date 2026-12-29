//! Steady, uniformly heated parallel channels. Water properties are frozen
//! near 1 atm saturation. The chamber is a lumped evaporator/condenser with
//! equivalent channels, not a resolved porous wick or a pump curve.
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

const RHO_L: f64 = 958.4;
const RHO_V: f64 = 0.597;
const MU_L: f64 = 2.82e-4;
const MU_V: f64 = 1.23e-5;
const CP: f64 = 4217.;
const K: f64 = 0.679;
const LATENT: f64 = 2_257_000.;
const SIGMA: f64 = 0.0589;
const SAT: f64 = 373.15;
const GRAVITY: f64 = 9.81;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct LeeModel {
    pub evaporation_s_inv: f64,
    pub condensation_s_inv: f64,
    pub saturation_k: f64,
    pub liquid_density_kg_m3: f64,
    pub vapor_density_kg_m3: f64,
}
impl Default for LeeModel {
    fn default() -> Self {
        Self {
            evaporation_s_inv: 2000.,
            condensation_s_inv: 20000.,
            saturation_k: SAT,
            liquid_density_kg_m3: RHO_L,
            vapor_density_kg_m3: RHO_V,
        }
    }
}
impl LeeModel {
    /// Signed kg/(m³ s), positive for conversion to vapor.
    pub fn mass_source(&self, alpha_l: f64, temperature_k: f64) -> f64 {
        let delta = (temperature_k - self.saturation_k) / self.saturation_k;
        if delta > 0. {
            self.evaporation_s_inv * alpha_l * self.liquid_density_kg_m3 * delta
        } else {
            self.condensation_s_inv * (1. - alpha_l) * self.vapor_density_kg_m3 * delta
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CoolingMode {
    /// Pressurized liquid with boiling suppressed.
    SinglePhase,
    BoilingPlate,
    VaporChamber,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ColdPlateSpec {
    pub mode: CoolingMode,
    pub heat_w: f64,
    pub inlet_k: f64,
    pub heated_area_m2: f64,
    pub copper_thickness_m: f64,
    pub channel_count: usize,
    pub diameter_m: f64,
    pub length_m: f64,
    pub mass_flow_kg_s: f64,
    pub evaporation_s_inv: f64,
    pub condensation_s_inv: f64,
}
impl Default for ColdPlateSpec {
    fn default() -> Self {
        Self {
            mode: CoolingMode::VaporChamber,
            heat_w: 150.,
            inlet_k: SAT,
            heated_area_m2: 0.0025,
            copper_thickness_m: 0.0015,
            channel_count: 10,
            diameter_m: 0.002,
            length_m: 0.12,
            mass_flow_kg_s: 0.005,
            evaporation_s_inv: 2000.,
            condensation_s_inv: 20000.,
        }
    }
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ColdPlateReport {
    pub max_wall_k: f64,
    pub delta_t_k: f64,
    pub pressure_drop_pa: f64,
    pub liquid_only_drop_pa: f64,
    pub thermal_resistance_k_w: f64,
    pub htc_w_m2k: f64,
    pub outlet_quality: f64,
    pub evaporation_kg_s: f64,
    pub condensation_kg_s: f64,
    pub chf_w_m2: f64,
    /// Applied heat flux / Zuber critical heat flux.
    pub chf_ratio: f64,
    /// Smaller of remaining CHF and liquid inventory fractions.
    pub dryout_margin: f64,
    pub dryout: bool,
    pub outlet_bulk_k: f64,
}

fn liquid_fraction(quality: f64) -> f64 {
    let liquid = (1. - quality) / RHO_L;
    liquid / (liquid + quality / RHO_V)
}

impl ColdPlateSpec {
    fn sensible_w(&self) -> f64 {
        self.mass_flow_kg_s * CP * (SAT - self.inlet_k)
    }

    fn quality_at(&self, position: f64) -> f64 {
        if self.mode == CoolingMode::SinglePhase {
            return 0.;
        }
        ((self.heat_w * position - self.sensible_w()) / (self.mass_flow_kg_s * LATENT)).max(0.)
    }

    pub(super) fn local_state(&self, report: &ColdPlateReport, position: f64) -> (f64, f64) {
        let bulk = (self.inlet_k + position * self.heat_w / (self.mass_flow_kg_s * CP))
            .min(report.outlet_bulk_k);
        let wall = bulk + (report.max_wall_k - report.outlet_bulk_k);
        (wall, liquid_fraction(self.quality_at(position).min(1.)))
    }
}

// Smooth circular channels, Darcy friction (64/Re or Blasius).
fn gradient(flux: f64, d: f64, rho: f64, mu: f64) -> (f64, bool) {
    let re = flux * d / mu;
    if re == 0. {
        return (0., false);
    }
    let turbulent = re >= 2300.;
    let f = if turbulent {
        0.3164 / re.powf(0.25)
    } else {
        64. / re
    };
    (f * flux.powi(2) / (2. * rho * d), turbulent)
}

/// Frictional gradient in Pa/m, using the Chisholm form of Lockhart–Martinelli.
/// The expanded form stays finite at either pure-phase limit.
pub fn two_phase_gradient(mass_flux_kg_m2s: f64, diameter_m: f64, quality: f64) -> f64 {
    let (l, lt) = gradient(mass_flux_kg_m2s * (1. - quality), diameter_m, RHO_L, MU_L);
    let (v, vt) = gradient(mass_flux_kg_m2s * quality, diameter_m, RHO_V, MU_V);
    let c = match (lt, vt) {
        (false, false) => 5.,
        (true, false) => 10.,
        (false, true) => 12.,
        (true, true) => 20.,
    };
    l + c * (v * l).sqrt() + v
}

/// Rohsenow inversion for water on polished copper (Csf=0.013, n=1).
pub fn rohsenow_superheat_k(flux_w_m2: f64) -> f64 {
    let scale = MU_L * LATENT * (GRAVITY * (RHO_L - RHO_V) / SIGMA).sqrt();
    let pr = MU_L * CP / K;
    0.013 * LATENT * pr / CP * (flux_w_m2 / scale).cbrt()
}

/// The inlet is the temperature reference for the plate. For a chamber,
/// use the condenser wall as reference and include its Lee subcooling.
pub fn solve_cold_plate(s: &ColdPlateSpec) -> Result<ColdPlateReport, &'static str> {
    if [
        s.inlet_k,
        s.heat_w,
        s.heated_area_m2,
        s.diameter_m,
        s.length_m,
        s.mass_flow_kg_s,
        s.evaporation_s_inv,
        s.condensation_s_inv,
    ]
    .iter()
    .any(|v| !v.is_finite() || *v <= 0.)
        || s.channel_count == 0
        || s.inlet_k > SAT
        || s.copper_thickness_m < 0.
        || !s.copper_thickness_m.is_finite()
    {
        return Err("invalid plate or water conditions");
    }
    let area = PI * s.diameter_m.powi(2) * 0.25 * s.channel_count as f64;
    let flux = s.mass_flow_kg_s / area;
    let q = s.heat_w / s.heated_area_m2;
    let sensible = s.sensible_w();
    let x = s.quality_at(1.);
    let boiling = x > 0.;
    let dp_l = gradient(flux, s.diameter_m, RHO_L, MU_L).0 * s.length_m;
    let dp = if boiling {
        // Midpoint quadrature resolves the subcooled and boiling stretches.
        (0..64)
            .map(|i| {
                two_phase_gradient(
                    flux,
                    s.diameter_m,
                    s.quality_at((i as f64 + 0.5) / 64.).min(1.),
                )
            })
            .sum::<f64>()
            * s.length_m
            / 64.
    } else {
        dp_l
    };
    let outlet = if boiling {
        SAT
    } else {
        s.inlet_k + s.heat_w / (s.mass_flow_kg_s * CP)
    };
    let mut condensation = 0.;
    let mut subcool = 0.;
    let mut evaporation = 0.;
    let (film, htc) = if boiling {
        let lee = LeeModel {
            evaporation_s_inv: s.evaporation_s_inv,
            condensation_s_inv: s.condensation_s_inv,
            ..Default::default()
        };
        let volume = area * s.length_m;
        // Homogeneous void fraction at mean boiling-zone quality.
        let mean_x = 0.5 * x.min(1.);
        let alpha_l = liquid_fraction(mean_x);
        let active_volume = volume * (1. - sensible / s.heat_w);
        let mdot = s.mass_flow_kg_s * x.min(1.);
        // Solve the Lee latent-energy balance for the fluid temperature.
        let excess = mdot / (active_volume * lee.mass_source(alpha_l, SAT + 1.));
        evaporation = active_volume * lee.mass_source(alpha_l, SAT + excess);
        if s.mode == CoolingMode::VaporChamber {
            subcool = -evaporation / (volume * lee.mass_source(0., SAT - 1.));
            condensation = -volume * lee.mass_source(0., SAT - subcool);
        }
        let wall_superheat = rohsenow_superheat_k(q);
        // Both kinetic transfer and wall heat transfer must support the load.
        (wall_superheat.max(excess), q / wall_superheat)
    } else {
        let re = flux * s.diameter_m / MU_L;
        let nu = if re < 2300. {
            4.36
        } else {
            0.023 * re.powf(0.8) * (MU_L * CP / K).powf(0.4)
        };
        let h = nu * K / s.diameter_m;
        (q / h, h)
    };
    let wall = outlet + film + q * s.copper_thickness_m / 400.;
    let reference = if boiling && s.mode == CoolingMode::VaporChamber {
        SAT - subcool
    } else {
        s.inlet_k
    };
    let delta = wall - reference;
    let chf = 0.131 * LATENT * RHO_V.sqrt() * (SIGMA * GRAVITY * (RHO_L - RHO_V)).powf(0.25);
    let margin = 1. - (q / chf).max(x);
    if ![
        wall,
        delta,
        dp,
        dp_l,
        htc,
        evaporation,
        condensation,
        margin,
        delta / s.heat_w,
    ]
    .iter()
    .all(|v| v.is_finite())
        || subcool >= SAT
    {
        return Err("thermal balance outside model domain");
    }
    Ok(ColdPlateReport {
        max_wall_k: wall,
        delta_t_k: delta,
        pressure_drop_pa: dp,
        liquid_only_drop_pa: dp_l,
        thermal_resistance_k_w: delta / s.heat_w,
        htc_w_m2k: htc,
        outlet_quality: x.min(1.),
        evaporation_kg_s: evaporation,
        condensation_kg_s: condensation,
        chf_w_m2: chf,
        chf_ratio: q / chf,
        dryout_margin: margin,
        dryout: boiling && margin <= 0.,
        outlet_bulk_k: outlet,
    })
}
