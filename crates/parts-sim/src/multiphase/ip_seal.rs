//! Pressure screening of an equally spaced bolted perimeter. This does not
//! certify an IP rating or model defects, creep, vents, or gasket ageing.
use serde::{Deserialize, Serialize};

pub const IP_LEAK: &str = "#IP_LEAK!";

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum GasketKind {
    ORing,
    Flat,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Immersion {
    Ip67,
    Ip68 { depth_m: f64 },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SealSpec {
    pub immersion: Immersion,
    pub velocity_m_s: f64,
    pub gasket: GasketKind,
    pub shore_a: f64,
    pub free_height_mm: f64,
    /// Assembled gap before differential pressure, including preload bow.
    pub gap_mm: f64,
    pub perimeter_mm: f64,
    pub bolt_count: usize,
    pub flange_width_mm: f64,
    pub flange_thickness_mm: f64,
    pub flange_modulus_mpa: f64,
    /// Tributary width loaded by the opening pressure.
    pub loaded_width_mm: f64,
    pub micro_gap_um: f64,
    pub contact_angle_deg: f64,
    pub surface_tension_n_m: f64,
}
impl Default for SealSpec {
    fn default() -> Self {
        Self {
            immersion: Immersion::Ip67,
            velocity_m_s: 0.,
            gasket: GasketKind::ORing,
            shore_a: 70.,
            free_height_mm: 2.,
            gap_mm: 1.5,
            perimeter_mm: 240.,
            bolt_count: 12,
            flange_width_mm: 8.,
            flange_thickness_mm: 3.,
            flange_modulus_mpa: 2200.,
            loaded_width_mm: 12.,
            micro_gap_um: 20.,
            contact_angle_deg: 90.,
            surface_tension_n_m: 0.072,
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SealReport {
    pub water_pa: f64,
    pub capillary_pa: f64,
    pub required_contact_pa: f64,
    pub nominal_squeeze: f64,
    pub min_squeeze: f64,
    pub min_contact_pa: f64,
    pub peak_bow_mm: f64,
    pub open_gap_mm: f64,
    /// Arc length from bolt 0 to the first minimum. Repeats every pitch.
    pub breach_at_mm: Option<f64>,
    /// Minimum bolt count at present squeeze, if attainable.
    pub required_bolt_count: Option<usize>,
    /// Minimum nominal squeeze at present pitch. Values above 1 are infeasible.
    pub required_squeeze: f64,
    pub diagnostic: Option<String>,
}

/// Gent estimate of small-strain Young's modulus.
pub fn gent_modulus_pa(shore_a: f64) -> f64 {
    98100. * (56. + 7.62336 * shore_a) / (0.137505 * (254. - 2.54 * shore_a))
}
/// Nominal pressure over one undeformed section width. Lindley line load
/// divided by diameter for rings, unconfined neo-Hookean stress for sheets.
pub fn contact_pressure_pa(kind: GasketKind, shore_a: f64, squeeze: f64) -> f64 {
    let e = squeeze.max(0.);
    let modulus = gent_modulus_pa(shore_a);
    match kind {
        GasketKind::ORing => modulus * (1.25 * e.powf(1.5) + 50. * e.powi(6)),
        GasketKind::Flat => modulus / 3. * ((1. - e).powi(-2) - (1. - e)),
    }
}

pub fn analyze_seal(s: &SealSpec) -> Result<SealReport, &'static str> {
    let depth = match s.immersion {
        Immersion::Ip67 => 1.,
        Immersion::Ip68 { depth_m } => depth_m,
    };
    if [
        depth,
        s.free_height_mm,
        s.gap_mm,
        s.perimeter_mm,
        s.flange_width_mm,
        s.flange_thickness_mm,
        s.flange_modulus_mpa,
        s.loaded_width_mm,
        s.micro_gap_um,
        s.surface_tension_n_m,
    ]
    .iter()
    .any(|a| !a.is_finite() || *a <= 0.)
        || !(0.0..100.).contains(&s.shore_a)
        || !(0.0..=180.).contains(&s.contact_angle_deg)
        || !s.velocity_m_s.is_finite()
        || s.velocity_m_s < 0.
        || s.bolt_count < 2
    {
        return Err("invalid seal dimensions, material or exposure");
    }
    let water = 1000. * (9.81 * depth + 0.5 * s.velocity_m_s.powi(2));
    let capillary = 2. * s.surface_tension_n_m * s.contact_angle_deg.to_radians().cos()
        / (s.micro_gap_um * 1e-6);
    // Wetting suction adds ingress drive. A non-wetting surface gets no
    // credit against the minimum 1.5x hydrostatic + dynamic requirement.
    let target = 1.5 * (water + capillary.max(0.));
    let squeeze = (s.free_height_mm - s.gap_mm) / s.free_height_mm;
    let pitch = s.perimeter_mm / s.bolt_count as f64;
    let inertia = s.flange_width_mm * s.flange_thickness_mm.powi(3) / 12.;
    // Simply supported strip under uniform load, N and mm. Midspan is
    // the analytic maximum, so a coarse perimeter sampling cannot miss it.
    let factor = 5. * water * 1e-6 * s.loaded_width_mm / (384. * s.flange_modulus_mpa * inertia);
    let bow = factor * pitch.powi(4);
    let min_squeeze = squeeze - bow / s.free_height_mm;
    let contact = |e| contact_pressure_pa(s.gasket, s.shore_a, e);
    let pressure = contact(min_squeeze);
    if ![target, bow, min_squeeze, pressure]
        .iter()
        .all(|v| v.is_finite())
        || factor <= 0.
    {
        return Err("seal inputs exceed numeric range");
    }
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..64 {
        let mid = (lo + hi) * 0.5;
        if contact(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    if contact(hi) < target {
        return Err("#IP_LEAK! required contact pressure exceeds gasket model");
    }
    let required_squeeze = hi + bow / s.free_height_mm;
    let required_bolt_count = if squeeze > hi {
        let max_pitch = ((squeeze - hi) * s.free_height_mm / factor).sqrt().sqrt();
        Some(((s.perimeter_mm / max_pitch).ceil() as usize).max(2))
    } else {
        None
    };
    let leak = min_squeeze <= 0. || pressure < target;
    let breach_at_mm = leak.then_some(pitch / 2.);
    let diagnostic = breach_at_mm.map(|arc| {
        let bolts =
            required_bolt_count.map_or_else(|| "increase squeeze first".into(), |n| n.to_string());
        format!(
            "{IP_LEAK} at {arc:.3} mm along perimeter, minimum contact {pressure:.1} Pa, \
             required {target:.1} Pa. Required bolts at current squeeze = {bolts}. \
             Required squeeze at current pitch = {:.2}%.",
            100. * required_squeeze
        )
    });
    Ok(SealReport {
        water_pa: water,
        capillary_pa: capillary,
        required_contact_pa: target,
        nominal_squeeze: squeeze,
        min_squeeze,
        min_contact_pa: pressure,
        peak_bow_mm: bow,
        open_gap_mm: (-min_squeeze * s.free_height_mm).max(0.),
        breach_at_mm,
        required_bolt_count,
        required_squeeze,
        diagnostic,
    })
}
