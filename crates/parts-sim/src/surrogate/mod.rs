//! Offline physics previews. Train once per document/load case and cache
//! with [TrainedSurrogate::to_bytes]. A preview is never a proof verdict.
//!
//! The document path learns on irregular mesh vertices with a three-member
//! DeepONet ensemble. [Fno] is a separate operator for periodic grid data.
//! Rebuild sidecars whenever the source, dependencies, material or loads
//! change. A checksum cannot detect a stale but intact model.
#![forbid(unsafe_code)]
mod cache;
mod conformal;
mod deeponet;
mod distill;
pub mod fno;
pub mod tensor;

use conformal::{Calibration, estimate};
use deeponet::{DeepONet, Heads};
pub use distill::{SurrogateTrainSpec, distill_surrogate_for_doc};
pub use fno::Fno;
use std::{collections::BTreeMap, time::Instant};

pub const SURROGATE_OOD: &str = "#SURROGATE_OOD!";

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Physics {
    pub safety_factor_xy: f32,
    pub safety_factor_z: f32,
    pub max_deflection_mm: f32,
    /// Entire scene including bought parts.
    pub mass_g: f32,
    pub peak_temp_c: f32,
}

impl From<Heads> for Physics {
    fn from(
        [
            safety_factor_xy,
            safety_factor_z,
            max_deflection_mm,
            mass_g,
            peak_temp_c,
        ]: Heads,
    ) -> Self {
        Self {
            safety_factor_xy,
            safety_factor_z,
            max_deflection_mm,
            mass_g,
            peak_temp_c,
        }
    }
}
impl Physics {
    pub fn as_array(self) -> [f32; 5] {
        [
            self.safety_factor_xy,
            self.safety_factor_z,
            self.max_deflection_mm,
            self.mass_g,
            self.peak_temp_c,
        ]
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RelativeL2 {
    pub globals: Physics,
    pub field: f32,
    pub designs: usize,
    pub field_designs: usize,
}

#[derive(Clone, Debug)]
pub struct SurrogatePrediction {
    /// Absent on abstention. Never substitute a passing result.
    pub globals: Option<Physics>,
    pub bands_90: Option<[Physics; 2]>,
    pub field: Vec<f32>,
    pub field_bands_90: Vec<[f32; 2]>,
    pub latency_us: u64,
    pub ood_triggered: bool,
    pub ood: bool,
    pub requires_exact_verify: bool,
    pub diagnostic: Option<&'static str>,
}

#[derive(Clone, Debug)]
struct Domain {
    bounds: Vec<(String, f32, f32)>,
    bearing: bool,
}

impl Domain {
    fn features(&self, params: &BTreeMap<String, f32>) -> Option<Vec<f32>> {
        if params.len() != self.bounds.len() {
            return None;
        }
        let mut x = Vec::with_capacity(self.bounds.len() * 2 + 1);
        for (name, lo, hi) in &self.bounds {
            let &v = params.get(name)?;
            if !(*lo..=*hi).contains(&v) {
                return None;
            }
            let z = if hi == lo {
                0.0
            } else {
                2.0 * ((v - lo) / (hi - lo)) - 1.0
            };
            if !z.is_finite() || z.abs() > 1.05 {
                return None;
            }
            x.push(z);
            // Positive dimensions often have power-law responses.
            let span = hi.ln() - lo.ln();
            x.push(if *lo > 0.0 && span > 1e-6 {
                2.0 * (v.ln() - lo.ln()) / span - 1.0
            } else {
                0.0
            });
        }
        if self.bearing {
            // Discrete geometry transition also used in simulate_bearing_block.
            // Expose topology, never a simulation result, to the learner.
            let p = |name: &str, d| params.get(name).copied().unwrap_or(d);
            let room = p("pitch", 54.0) * 0.5 - 3.9 - 0.8;
            let rib = room >= p("bore_d", 22.2) * 0.5 + p("wall", 5.0) + 2.2;
            x.push(if rib { 1.0 } else { -1.0 });
        }
        Some(x)
    }
}

#[derive(Clone, Debug)]
pub struct TrainedSurrogate {
    domain: Domain,
    models: [DeepONet; 3],
    calibration: Calibration,
    pub train: RelativeL2,
    pub validation: RelativeL2,
    /// Fraction inside each marginal band across ALL validation designs,
    /// including any which would have been flagged for exact simulation.
    pub validation_coverage_90: Physics,
}

impl TrainedSurrogate {
    /// Supply all document parameters and normalized scene AABB coordinates
    /// in [-1,1]^3. Missing, unknown and non-finite inputs fail closed.
    pub fn predict_fast(
        &self,
        params: &BTreeMap<String, f32>,
        query_coords: &[[f32; 3]],
    ) -> SurrogatePrediction {
        let start = Instant::now();
        let abstain = || SurrogatePrediction {
            globals: None,
            bands_90: None,
            field: vec![],
            field_bands_90: vec![],
            latency_us: start.elapsed().as_micros() as u64,
            ood: true,
            ood_triggered: true,
            requires_exact_verify: true,
            diagnostic: Some(SURROGATE_OOD),
        };
        let Some(x) = self.domain.features(params) else {
            return abstain();
        };
        if query_coords
            .iter()
            .flatten()
            .any(|v| !(-1.0..=1.0).contains(v))
        {
            return abstain();
        }
        let e = estimate(&self.models, &x, query_coords);
        let c = &self.calibration;
        if c.rejects(&e) {
            return abstain();
        }
        let bounds = [-1.0, 1.0].map(|sign| {
            Physics::from(std::array::from_fn::<_, 5, _>(|i| {
                e.mean[i] + sign * c.radius[i]
            }))
        });
        let field_bands_90 = e
            .field
            .iter()
            .map(|&v| [(v - c.field_radius).max(0.0), (v + c.field_radius).min(1.0)])
            .collect();
        SurrogatePrediction {
            globals: Some(e.mean.into()),
            bands_90: Some(bounds),
            field: e.field,
            field_bands_90,
            latency_us: start.elapsed().as_micros() as u64,
            ood: false,
            ood_triggered: false,
            requires_exact_verify: false,
            diagnostic: None,
        }
    }

    /// Requests an exact solve from the caller on abstention. This method
    /// cannot issue a proof or run a simulation without a source document.
    pub fn predict_with_fallback(
        &self,
        params: &BTreeMap<String, f32>,
        coords: &[[f32; 3]],
    ) -> SurrogatePrediction {
        self.predict_fast(params, coords)
    }
}
