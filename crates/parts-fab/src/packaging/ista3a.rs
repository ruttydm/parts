//! Ten independent compression impacts for package design. This screening schedule
//! uses the project's 760/910 mm design loads. For qualification, ISTA 3A also
//! requires conditioning, vibration and separate shock blocks (ista.org/docs/3Aoverview.pdf).
#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};

const G: f64 = 9.80665;
pub const PACK_SHOCK: &str = "#PACK_SHOCK!";

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum FoamMaterial {
    Eva33,
    Eva45,
    Epe28,
    PuOpenCell,
}

/// Nominal engineering assumptions. Replace with dynamic coupon measurements
/// before qualifying stock. The knee and the limiting strain are distinct.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FoamCurve {
    pub density_kg_m3: f64,
    pub modulus_pa: f64,
    pub plateau_pa: f64,
    pub knee: f64,
    pub lock: f64,
    pub exponent: f64,
}

impl FoamMaterial {
    pub fn curve(self) -> FoamCurve {
        let (density, modulus, plateau, knee, lock, exponent) = match self {
            Self::Eva33 => (33., 1.4e6, 80000., 0.62, 0.82, 2.),
            Self::Eva45 => (45., 2.1e6, 120000., 0.58, 0.78, 2.),
            Self::Epe28 => (28., 0.9e6, 55000., 0.64, 0.85, 1.8),
            Self::PuOpenCell => (24., 0.25e6, 18000., 0.68, 0.9, 1.6),
        };
        FoamCurve {
            density_kg_m3: density,
            modulus_pa: modulus,
            plateau_pa: plateau,
            knee,
            lock,
            exponent,
        }
    }
}

impl FoamCurve {
    /// Compression positive. The specified unshifted power law has a jump
    /// at the plateau knee and an asymptote at epsilon_D (lock).
    pub fn stress_pa(self, strain: f64) -> f64 {
        if strain >= self.lock {
            return f64::INFINITY;
        }
        if strain > self.knee {
            self.plateau_pa * (self.lock / (self.lock - strain)).powf(self.exponent)
        } else {
            (self.modulus_pa * strain.max(0.)).min(self.plateau_pa)
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct DropSpec {
    pub mass_kg: f64,
    pub height_mm: f64,
    pub cushion_mm: f64,
    pub contact_area_mm2: f64,
    pub material: FoamMaterial,
    pub damping_ns_m: f64,
    pub fragility_g: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DropResult {
    pub input: DropSpec,
    /// Net deceleration, (contact force / weight) - 1.
    pub peak_g: f64,
    pub max_strain: f64,
    pub compression_mm: f64,
    pub foam_work_j: f64,
    pub damping_work_j: f64,
    pub margin_g: f64,
    pub densified: bool,
    pub diagnostic: Option<String>,
    /// First passing whole mm at or above the specified cushion, if found
    /// within the 2 m search limit. None means change area, damping or foam.
    pub recommended_cushion_mm: Option<f64>,
}

// Integrate the compression half-cycle using x as the independent variable:
// dK/dx = mg - A sigma(x/h) - c sqrt(2K/m). Midpoint quadrature with
// strain steps split at material transitions and refined near lockup.
// Accumulate the two work integrals separately from the stopping condition.
fn impact(input: DropSpec) -> Result<DropResult, String> {
    let DropSpec {
        mass_kg: m,
        height_mm,
        cushion_mm,
        contact_area_mm2,
        material,
        damping_ns_m: c,
        fragility_g,
    } = input;
    if ![m, height_mm, cushion_mm, contact_area_mm2, fragility_g]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
        || !c.is_finite()
        || c < 0.
    {
        return Err("#PACK! invalid drop parameters".into());
    }
    let curve = material.curve();
    let area = contact_area_mm2 * 1e-6;
    let h = cushion_mm * 1e-3;
    let weight = m * G;
    let mut kinetic = weight * height_mm * 1e-3;
    let mut strain = 0.;
    let mut foam_work_j = 0.;
    let mut damping_work_j = 0.;
    let mut peak_force = c * (2. * kinetic / m).sqrt();
    for _ in 0..20000 {
        let mut next = (strain + 0.0005_f64).min(strain + 0.01 * (curve.lock - strain));
        for boundary in [curve.plateau_pa / curve.modulus_pa, curve.knee] {
            if strain < boundary {
                next = next.min(boundary);
            }
        }
        if next <= strain {
            break;
        }
        let dx = (next - strain) * h;
        let elastic = area * curve.stress_pa((strain + next) * 0.5);
        let speed = (2. * kinetic / m).sqrt();
        let k_mid = (kinetic + 0.5 * dx * (weight - elastic - c * speed)).max(0.);
        let viscous = c * (2. * k_mid / m).sqrt();
        let loss = elastic + viscous - weight;
        peak_force = peak_force.max(elastic + viscous);
        let stopping = loss * dx >= kinetic;
        let travel = if stopping { kinetic / loss } else { dx };
        foam_work_j += elastic * travel;
        damping_work_j += viscous * travel;
        if stopping {
            strain += travel / h;
            peak_force = peak_force.max(area * curve.stress_pa(strain));
            let peak_g = peak_force / weight - 1.;
            let densified = strain > curve.knee;
            if !peak_g.is_finite() || !strain.is_finite() {
                break;
            }
            return Ok(DropResult {
                input,
                peak_g,
                max_strain: strain,
                compression_mm: strain * cushion_mm,
                foam_work_j,
                damping_work_j,
                margin_g: fragility_g - peak_g,
                densified,
                diagnostic: (peak_g > fragility_g || densified).then(|| PACK_SHOCK.to_owned()),
                recommended_cushion_mm: None,
            });
        }
        kinetic -= loss * dx;
        strain = next;
        peak_force = peak_force.max(area * curve.stress_pa(strain) + c * (2. * kinetic / m).sqrt());
    }
    Err("#PACK_SHOCK! impact failed to converge before lockup".into())
}

pub fn simulate_drop(input: DropSpec) -> Result<DropResult, String> {
    let mut result = impact(input)?;
    if result.diagnostic.is_none() {
        result.recommended_cushion_mm = Some(input.cushion_mm);
    } else {
        let passes = |mm: f64| -> Result<bool, String> {
            Ok(impact(DropSpec {
                cushion_mm: mm,
                ..input
            })?
            .diagnostic
            .is_none())
        };
        let mut lo = input.cushion_mm.floor();
        let mut hi = 2000.;
        if lo < hi && passes(hi)? {
            while hi - lo > 1. {
                let mid = ((lo + hi) * 0.5).floor();
                if passes(mid)? {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            result.recommended_cushion_mm = Some(hi);
        }
    }
    Ok(result)
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum DropOrientation {
    Corner,
    EdgeX,
    EdgeY,
    EdgeZ,
    Bottom,
    Top,
    Left,
    Right,
    Front,
    Back,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TransitDrop {
    pub orientation: DropOrientation,
    pub result: DropResult,
}

/// Gross mass selects the design height. The supported product supplies
/// inertia. `base.contact_area_mm2` is the effective flat bearing area.
/// Edge and corner factors model progressive engagement of a smaller patch.
pub fn simulate_ista3a(base: DropSpec, gross_kg: f64) -> Result<Vec<TransitDrop>, String> {
    use DropOrientation::*;
    if !gross_kg.is_finite() || gross_kg < base.mass_kg || gross_kg > 70. {
        return Err("#PACK! parcel gross mass must include the product and be <=70 kg".into());
    }
    let height_mm = if gross_kg <= 10. {
        910.
    } else if gross_kg <= 20. {
        760.
    } else if gross_kg <= 32. {
        610.
    } else {
        460.
    };
    [
        Corner, EdgeX, EdgeY, EdgeZ, Bottom, Top, Left, Right, Front, Back,
    ]
    .into_iter()
    .map(|orientation| {
        let factor = match orientation {
            Corner => 0.60,
            EdgeX | EdgeY | EdgeZ => 0.80,
            _ => 1.,
        };
        let result = simulate_drop(DropSpec {
            height_mm,
            contact_area_mm2: base.contact_area_mm2 * factor,
            ..base
        })?;
        Ok(TransitDrop {
            orientation,
            result,
        })
    })
    .collect()
}
