//! Multiphase & Phase-Change CFD (P12.3 / GIN-5890).
#![forbid(unsafe_code)]
pub mod shan_chen;
pub use shan_chen::*;
pub mod vof;
pub use vof::*;
pub mod phase_change;
pub use phase_change::*;
pub mod ip_seal;
pub use ip_seal::*;
pub mod wgsl;
pub use wgsl::MULTIPHASE_VOF_WGSL;

use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MultiphaseSpec {
    pub seal: SealSpec,
    pub plate: ColdPlateSpec,
    /// Reference surface in mesh coordinates (mm).
    pub waterline_z_mm: f64,
    pub wall_limit_k: f64,
}
impl Default for MultiphaseSpec {
    fn default() -> Self {
        Self {
            seal: SealSpec::default(),
            plate: ColdPlateSpec::default(),
            waterline_z_mm: 0.,
            wall_limit_k: 393.15,
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiphaseReport {
    pub part: String,
    pub seal: Option<SealReport>,
    pub plate: Option<ColdPlateReport>,
    pub diagnostics: Vec<String>,
    /// Remaining margin. Zero represents a flooded location, dryout,
    /// an exceeded temperature limit, or an invalid analysis.
    pub vertex_field_01: Vec<f32>,
}

/// Project a uniformly heated +X flow path and the exposure waterline.
/// An opened seal floods vertices below the waterline. The gasket proof
/// covers only the given perimeter, not other openings in the CAD model.
pub fn analyze_multiphase_and_seal(
    doc: &PartDoc,
    mesh: &SceneMesh,
    spec: &MultiphaseSpec,
) -> MultiphaseReport {
    let mut diagnostics = Vec::new();
    let seal = analyze_seal(&spec.seal)
        .map_err(|e| diagnostics.push(format!("#APPROX! {e}")))
        .ok();
    let plate = solve_cold_plate(&spec.plate)
        .map_err(|e| diagnostics.push(format!("#APPROX! {e}")))
        .ok();
    if let Some(msg) = seal.as_ref().and_then(|s| s.diagnostic.as_ref()) {
        diagnostics.push(msg.clone());
    }
    if plate.is_some_and(|p| p.dryout) {
        diagnostics.push("#DRYOUT! CHF or liquid inventory exceeded".into());
    }
    if plate.is_some_and(|p| p.max_wall_k > spec.wall_limit_k) {
        diagnostics.push("#THERMAL! wall temperature exceeded".into());
    }
    let span = spec.wall_limit_k - spec.plate.inlet_k;
    let min = mesh.bounds.min.x;
    let length = mesh.bounds.max.x - min;
    let valid = span > 0.
        && span.is_finite()
        && spec.waterline_z_mm.is_finite()
        && length.is_finite()
        && length > 0.
        && !mesh.vertices.is_empty()
        && mesh
            .vertices
            .iter()
            .all(|v| v.pos.iter().all(|x| x.is_finite()));
    if !valid {
        diagnostics.push("#REF! invalid mesh bounds, coordinates, or thermal reference".into());
    }
    let vertex_field_01 = mesh
        .vertices
        .iter()
        .map(|v| {
            let (Some(seal), Some(p)) = (&seal, plate) else {
                return 0.;
            };
            if !valid
                || p.dryout
                || (seal.breach_at_mm.is_some() && f64::from(v.pos[2]) <= spec.waterline_z_mm)
            {
                return 0.;
            }
            let x = f64::from(((v.pos[0] - min) / length).clamp(0., 1.));
            let (wall, liquid) = spec.plate.local_state(&p, x);
            let thermal = (spec.wall_limit_k - wall) / span;
            thermal.min(liquid).clamp(0., 1.) as f32
        })
        .collect();
    MultiphaseReport {
        part: doc.title.clone(),
        seal,
        plate,
        diagnostics,
        vertex_field_01,
    }
}
