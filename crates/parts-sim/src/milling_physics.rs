#![forbid(unsafe_code)]

//! Mean Kienzle cutting loads and single-mode regenerative chatter screening.
//! Assumes conventional peripheral milling, a 90 degree lead angle, a rigid holder
//! and a dominant feed-direction mode. The Altintas–Budak zero-order approximation
//! averages tooth engagement. Strongly intermittent cuts and coupled modes require
//! measured frequency responses and higher harmonics for production qualification.
//!
//! See <https://doi.org/10.1016/S0007-8506(07)62342-7>.

use crate::CANTILEVER_BETA_L;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WorkpieceAlloy {
    Aluminum6061T6,
    Aluminum7075T6,
    MildSteel1018,
    Stainless304,
    Brass360,
    DelrinPom,
}

impl WorkpieceAlloy {
    // Nominal zero-rake metal coefficients and carbide speed bands from
    // https://www.cnc-machining-hub.com/tools/machining-calculator/
    // Radial ratios and unfilled acetal coefficients are engineering estimates.
    // Cutter-specific measurements should supersede these starting values.
    fn data(self) -> (f32, f32, f32, f32, f64, f64) {
        // kc1.1 (MPa), mc, Kr, carbide SFM, E (MPa), density (kg/m³).
        match self {
            Self::Aluminum6061T6 => (800.0, 0.23, 0.30, 1400.0, 69_000.0, 2700.0),
            Self::Aluminum7075T6 => (900.0, 0.23, 0.32, 1200.0, 71_700.0, 2810.0),
            Self::MildSteel1018 => (1800.0, 0.25, 0.40, 600.0, 205_000.0, 7870.0),
            Self::Stainless304 => (2050.0, 0.24, 0.45, 350.0, 193_000.0, 8000.0),
            Self::Brass360 => (750.0, 0.23, 0.25, 1500.0, 97_000.0, 8500.0),
            Self::DelrinPom => (150.0, 0.20, 0.25, 600.0, 3100.0, 1410.0),
        }
    }

    pub fn kc1_1_mpa(self) -> f32 {
        self.data().0
    }
    pub fn mc(self) -> f32 {
        self.data().1
    }
    pub fn kr(self) -> f32 {
        self.data().2
    }
    pub fn recommended_sfm(self) -> f32 {
        self.data().3
    }
}

fn default_damping() -> f32 {
    0.03
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MillingCutSpec {
    pub alloy: WorkpieceAlloy,
    pub tool_dia_mm: f32,
    pub tool_stickout_mm: f32,
    pub flutes: u8,
    pub rpm: u32,
    pub feed_mm_min: f32,
    pub axial_doc_ap_mm: f32,
    pub radial_woc_ae_mm: f32,
    pub wall_thickness_mm: Option<f32>,
    pub wall_height_mm: Option<f32>,
    /// Effective loaded strip width. Defaults to one cutter diameter.
    pub wall_length_mm: Option<f32>,
    /// Measured dominant mode. Overrides the cantilever frequency estimate.
    pub natural_freq_hz: Option<f32>,
    #[serde(default = "default_damping")]
    pub damping_ratio: f32,
}

impl Default for MillingCutSpec {
    fn default() -> Self {
        Self {
            alloy: WorkpieceAlloy::Aluminum6061T6,
            tool_dia_mm: 10.0,
            tool_stickout_mm: 30.0,
            flutes: 3,
            rpm: 12000,
            feed_mm_min: 1800.0,
            axial_doc_ap_mm: 2.0,
            radial_woc_ae_mm: 1.0,
            wall_thickness_mm: None,
            wall_height_mm: None,
            wall_length_mm: None,
            natural_freq_hz: None,
            damping_ratio: default_damping(),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct StabilityLobePoint {
    pub rpm: u32,
    pub ap_lim_mm: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MillingPhysicsReport {
    pub chipload_mm: f32,
    /// Maximum uncut chip thickness over the engagement arc.
    pub effective_chipload_mm: f32,
    pub mrr_cm3_min: f32,
    /// Equivalent mean tangential load over a complete revolution, all flutes.
    pub tangential_force_n: f32,
    pub radial_force_n: f32,
    pub spindle_power_kw: f32,
    pub spindle_torque_nm: f32,
    pub endmill_deflection_um: f32,
    pub thin_wall_deflection_um: f32,
    pub critical_ap_lim_mm: f32,
    pub chatter_margin: f32,
    pub chatter_risk: bool,
    /// Nearest stable lobe peak at fixed feed, or zero if none was found.
    /// This recommendation addresses chatter only, independently of deflection.
    pub recommended_rpm: u32,
    pub stability_lobes: Vec<StabilityLobePoint>,
    pub diagnostic: Option<String>,
}

struct Mode {
    stiffness: f64, // N/mm
    hz: f64,
}

fn cantilever(e_mpa: f64, density: f64, length: f64, inertia: f64, area: f64) -> Mode {
    // mm and MPa to SI inside the square root, then L² in m².
    let hz = CANTILEVER_BETA_L[0].powi(2) * (e_mpa * inertia / (density * area)).sqrt()
        / (TAU * (length * 1e-3).powi(2));
    Mode {
        stiffness: 3.0 * e_mpa * inertia / length.powi(3),
        hz,
    }
}

/// Solve the single-mode delay equation 1 + ap K alpha_xx G (1 - exp(-i w T)) = 0.
/// For G = 1/[k (1-r²+i 2 zeta r)], r = chatter frequency / natural frequency,
/// only r > 1 has a negative real response. The phase equation is monotone in r.
/// The depth envelope has its minimum at r²-1 = 2 zeta, so only the two tooth
/// orders bracketing that minimum can govern, even at very low spindle speeds.
fn limit_depth(mode: &Mode, zeta: f64, tooth_hz: f64, directional_k: f64) -> f64 {
    let cycles = mode.hz / tooth_hz;
    let order = |r: f64| cycles * r + (r * r - 1.0).atan2(2.0 * zeta * r) / PI;
    let below = order((1.0 + 2.0 * zeta).sqrt()).floor();
    let mut limit = f64::INFINITY;
    for target in [below, below + 1.0] {
        if target <= cycles {
            continue;
        }
        let mut low = 1.0;
        let mut high = target / cycles;
        for _ in 0..48 {
            let r = 0.5 * (low + high);
            if order(r) < target {
                low = r;
            } else {
                high = r;
            }
        }
        let r = 0.5 * (low + high);
        let d = r * r - 1.0;
        let ap = mode.stiffness * (d + (2.0 * zeta * r).powi(2) / d) / (2.0 * directional_k);
        limit = limit.min(ap);
    }
    limit
}

fn nearest_peak(lobes: &[StabilityLobePoint], rpm: u32, ap: f32) -> u32 {
    lobes
        .iter()
        .enumerate()
        .filter(|(i, p)| {
            p.ap_lim_mm >= ap
                && (*i == 0 || p.ap_lim_mm >= lobes[i - 1].ap_lim_mm)
                && (*i + 1 == lobes.len() || p.ap_lim_mm >= lobes[i + 1].ap_lim_mm)
        })
        .min_by_key(|(_, p)| p.rpm.abs_diff(rpm))
        .map_or(0, |(_, p)| p.rpm)
}

/// Predict mean loads, free-end deflections and a stability envelope at constant feed.
/// A wall is modeled as a rectangular cantilever strip with a free-edge radial load.
/// Invalid geometry or missing members of a wall dimension pair return #APPROX!
/// with no speed recommendation. Wall deflection takes diagnostic priority when
/// chatter and a wall tolerance violation occur together.
pub fn analyze_milling_cut(spec: &MillingCutSpec) -> MillingPhysicsReport {
    let positive = |v: f32| v.is_finite() && v > 0.0;
    let valid_wall = match (spec.wall_thickness_mm, spec.wall_height_mm) {
        (Some(t), Some(h)) => {
            positive(t) && positive(h) && spec.wall_length_mm.is_none_or(positive)
        }
        (None, None) => spec.wall_length_mm.is_none(),
        _ => false,
    };
    if !valid_wall
        || !spec.natural_freq_hz.is_none_or(positive)
        || spec.rpm == 0
        || spec.flutes == 0
        || spec.radial_woc_ae_mm > spec.tool_dia_mm
        || ![
            spec.tool_dia_mm,
            spec.tool_stickout_mm,
            spec.feed_mm_min,
            spec.axial_doc_ap_mm,
            spec.radial_woc_ae_mm,
            spec.damping_ratio,
        ]
        .into_iter()
        .all(positive)
    {
        return MillingPhysicsReport {
            chipload_mm: 0.0,
            effective_chipload_mm: 0.0,
            mrr_cm3_min: 0.0,
            tangential_force_n: 0.0,
            radial_force_n: 0.0,
            spindle_power_kw: 0.0,
            spindle_torque_nm: 0.0,
            endmill_deflection_um: 0.0,
            thin_wall_deflection_um: 0.0,
            critical_ap_lim_mm: 0.0,
            chatter_margin: 0.0,
            chatter_risk: true,
            recommended_rpm: 0,
            stability_lobes: Vec::new(),
            diagnostic: Some("#APPROX!".into()),
        };
    }

    let d = spec.tool_dia_mm as f64;
    let ap = spec.axial_doc_ap_mm as f64;
    let ae = spec.radial_woc_ae_mm as f64;
    let feed = spec.feed_mm_min as f64;
    let teeth = spec.flutes as f64;
    let rpm = spec.rpm as f64;
    let fz = feed / (teeth * rpm);
    let phi = (1.0 - 2.0 * ae / d).acos();
    let h_max = fz * phi.min(PI / 2.0).sin();
    // Mean h = integral of fz sin(theta) from 0 to phi, divided by phi.
    let h_mean = fz * (2.0 * ae / d) / phi;
    let mc = spec.alloy.mc() as f64;
    let kr = spec.alloy.kr() as f64;
    let kc = spec.alloy.kc1_1_mpa() as f64 * h_mean.powf(-mc);
    let ft = kc * ap * h_mean * teeth * phi / TAU;
    let fr = kr * ft;
    let torque = ft * d / 2000.0;
    let core = 0.8 * d;
    let tool = cantilever(
        600_000.0,
        14_500.0,
        spec.tool_stickout_mm as f64,
        PI * core.powi(4) / 64.0,
        PI * core.powi(2) / 4.0,
    );
    let tool_um = 1000.0 * fr / tool.stiffness;
    let mut mode = tool;
    let mut wall_um = 0.0;
    if let (Some(t), Some(h)) = (spec.wall_thickness_mm, spec.wall_height_mm) {
        let width = spec.wall_length_mm.unwrap_or(spec.tool_dia_mm) as f64;
        let t = t as f64;
        let (_, _, _, _, e, density) = spec.alloy.data();
        let wall = cantilever(e, density, h as f64, width * t.powi(3) / 12.0, width * t);
        wall_um = 1000.0 * fr / wall.stiffness;
        // Retain the greater static compliance in the single-mode approximation.
        if wall.stiffness < mode.stiffness {
            mode = wall;
        }
    }
    if let Some(hz) = spec.natural_freq_hz {
        mode.hz = hz as f64;
    }

    // Average sin(theta) (cos(theta) + Kr sin(theta)) over the engaged flutes.
    let alpha_xx =
        teeth / TAU * (0.5 * phi.sin().powi(2) + kr * (0.5 * phi - 0.25 * (2.0 * phi).sin()));
    let limit_at = |speed: u32| {
        // Regeneration uses d(kc h)/dh. At fixed feed, kc scales as rpm^mc.
        let tangent_k = (1.0 - mc) * kc * (speed as f64 / rpm).powf(mc);
        limit_depth(
            &mode,
            spec.damping_ratio as f64,
            teeth * speed as f64 / 60.0,
            tangent_k * alpha_xx,
        ) as f32
    };
    let critical = limit_at(spec.rpm);
    let risk = critical < spec.axial_doc_ap_mm;
    let lobes: Vec<_> = (4000..=24000)
        .step_by(50)
        .map(|rpm| StabilityLobePoint {
            rpm,
            ap_lim_mm: limit_at(rpm),
        })
        .collect();
    let recommended_rpm = if risk {
        nearest_peak(&lobes, spec.rpm, spec.axial_doc_ap_mm)
    } else {
        spec.rpm
    };
    let diagnostic = if wall_um > 25.0 {
        Some("#DEFLECT!".into())
    } else if risk {
        Some("#CHATTER!".into())
    } else if tool_um > 25.0 {
        Some("#DEFLECT!".into())
    } else {
        None
    };
    MillingPhysicsReport {
        chipload_mm: fz as f32,
        effective_chipload_mm: h_max as f32,
        mrr_cm3_min: (feed * ae * ap / 1000.0) as f32,
        tangential_force_n: ft as f32,
        radial_force_n: fr as f32,
        spindle_power_kw: (torque * TAU * rpm / 60_000.0) as f32,
        spindle_torque_nm: torque as f32,
        endmill_deflection_um: tool_um as f32,
        thin_wall_deflection_um: wall_um as f32,
        critical_ap_lim_mm: critical,
        chatter_margin: critical / spec.axial_doc_ap_mm,
        chatter_risk: risk,
        recommended_rpm,
        stability_lobes: lobes,
        diagnostic,
    }
}
