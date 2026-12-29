//! Magnetoquasistatic air-core filaments. SI units. The spiral excludes
//! return leads. AC resistances include skin/proximity losses at the operating
//! frequency and must be provided by the caller.
use super::MU_0;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Coil {
    pub inner_radius_m: f64,
    pub turns: usize,
    /// Radial advance per revolution. Use zero for a circular loop.
    pub pitch_m: f64,
    pub wire_radius_m: f64,
    pub resistance_ohm: f64,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct QiSpec {
    pub gap_m: f64,
    pub offset_m: [f64; 2],
    pub frequency_hz: f64,
    pub load_ohm: f64,
    /// Measured amplitude transmission (0..=1) through the shield stack.
    pub shield_factor: f64,
    pub panels_per_turn: usize,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct QiReport {
    pub mutual_h: f64,
    pub primary_h: f64,
    pub secondary_h: f64,
    pub coupling: f64,
    pub efficiency: f64,
}

struct Element {
    x: f64,
    y: f64,
    dx: f64,
    dy: f64,
}
fn winding(coil: Coil, panels: usize) -> Result<Vec<Element>, String> {
    let Coil {
        inner_radius_m: r,
        turns,
        pitch_m,
        wire_radius_m: w,
        resistance_ohm: rs,
    } = coil;
    if !(w > 0.
        && r.is_finite()
        && r > w
        && rs.is_finite()
        && rs >= 0.
        && pitch_m.is_finite()
        && pitch_m >= 0.)
        || turns == 0
        || (turns > 1 && pitch_m < 2. * w)
        || !(16..=16384).contains(&panels)
        || turns > 16384 / panels
    {
        return Err("#REF! Invalid coil or quadrature size".into());
    }
    let h = TAU / panels as f64;
    let dr = pitch_m / TAU;
    Ok((0..panels * turns)
        .map(|j| {
            let angle = h * (j as f64 + 0.5);
            let (s, c) = angle.sin_cos();
            let radius = r + dr * angle;
            Element {
                x: radius * c,
                y: radius * s,
                dx: h * (dr * c - radius * s),
                dy: h * (dr * s + radius * c),
            }
        })
        .collect())
}

// Composite midpoint quadrature of the Neumann kernel. For self terms
// integrate the near-singular local straight tangent analytically, replacing
// the midpoint contribution. Use wire radius as the HF geometric mean distance.
fn integral(
    first: &[Element],
    second: &[Element],
    offset: [f64; 2],
    z: f64,
    self_term: bool,
) -> f64 {
    let mut total = 0.;
    for (i, p) in first.iter().enumerate() {
        let x = p.x - offset[0];
        let y = p.y - offset[1];
        for (j, q) in second.iter().enumerate() {
            let dx = x - q.x;
            let dy = y - q.y;
            let distance = (dx * dx + dy * dy + z * z).sqrt();
            let dot = p.dx * q.dx + p.dy * q.dy;
            if self_term && i == j {
                let length = dot.sqrt();
                total += 2. * length * (0.5 * length / z).asinh();
            } else {
                total += dot / distance;
            }
        }
    }
    MU_0 / (4. * PI) * total
}

/// Numerical evaluation of the full double line integral, retaining the
/// sign of the mutual inductance even outside the central coupling lobe.
pub fn neumann_mutual_h(
    a: Coil,
    b: Coil,
    gap_m: f64,
    offset_m: [f64; 2],
    panels: usize,
) -> Result<f64, String> {
    if gap_m <= 0. || !gap_m.is_finite() || !offset_m.into_iter().all(f64::is_finite) {
        return Err("#REF! Invalid separation".into());
    }
    Ok(integral(
        &winding(a, panels)?,
        &winding(b, panels)?,
        offset_m,
        gap_m,
        false,
    ))
}

/// Series/series tuned link at resonance. Reflected resistance is
/// (omega M)^2 / (R2 + RL). Efficiency excludes inverter/rectifier losses.
pub fn qi_coupling(a: Coil, b: Coil, spec: QiSpec) -> Result<QiReport, String> {
    let QiSpec {
        gap_m,
        offset_m,
        frequency_hz,
        load_ohm,
        shield_factor,
        panels_per_turn: p,
    } = spec;
    if !(frequency_hz.is_finite()
        && frequency_hz > 0.
        && load_ohm.is_finite()
        && load_ohm > 0.
        && (0.0..=1.).contains(&shield_factor))
    {
        return Err("#REF! Invalid frequency, load or shield transmission".into());
    }
    let mutual_h = shield_factor * neumann_mutual_h(a, b, gap_m, offset_m, p)?;
    let own = |coil: Coil| -> Result<f64, String> {
        let points = winding(coil, p)?;
        Ok(integral(
            &points,
            &points,
            [0.; 2],
            coil.wire_radius_m,
            true,
        ))
    };
    let primary_h = own(a)?;
    let secondary_h = own(b)?;
    let coupling = mutual_h / (primary_h * secondary_h).sqrt();
    if !coupling.is_finite() || coupling.abs() > 1. {
        return Err("#APPROX! Nonphysical coupling, check clearance and quadrature".into());
    }
    let secondary_r = load_ohm + b.resistance_ohm;
    let reflected = (TAU * frequency_hz * mutual_h).powi(2) / secondary_r;
    let efficiency = reflected / (reflected + a.resistance_ohm) * load_ohm / secondary_r;
    if !efficiency.is_finite() {
        return Err("#REF! Undefined power transfer".into());
    }
    Ok(QiReport {
        mutual_h,
        primary_h,
        secondary_h,
        coupling,
        efficiency,
    })
}
