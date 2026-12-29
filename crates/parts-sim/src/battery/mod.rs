//! Lithium-ion cell and enclosure screening (P12.4 / GIN-5891).
//!
//! These deterministic scenarios are estimates. Validate cell, barrier and
//! housing inputs against physical tests before making safety decisions.
#![forbid(unsafe_code)]

pub mod chemistry;
pub mod electrochem;
pub mod runaway;
pub mod swelling;

pub use chemistry::*;
pub use electrochem::*;
pub use runaway::*;
pub use swelling::*;

use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BatteryPackSpec {
    pub cell: CellChemistry,
    pub firewall: FirewallSpec,
    pub swelling: SwellingSpec,
    /// Continuous load in C, per cell. Abuse is a separate full-charge case.
    pub discharge_c: f64,
    pub service_cooling_w_k: f64,
}

impl Default for BatteryPackSpec {
    fn default() -> Self {
        Self {
            cell: CellChemistry::Nmc811Cyl21700,
            firewall: FirewallSpec::default(),
            swelling: SwellingSpec::default(),
            discharge_c: 1.,
            service_cooling_w_k: 0.18,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BatteryPackReport {
    pub title: String,
    pub discharge: Option<DischargeReport>,
    pub propagation: Option<PropagationReport>,
    /// Per independent x-directed stack.
    pub swelling: Option<SwellingReport>,
    pub minimum_firewall_mm: Option<f64>,
    pub diagnostics: Vec<String>,
    pub vertex_field_01: Vec<f32>,
}

/// Assume the module fills the axis-aligned mesh bounding box. Interpolate
/// neighboring cell peaks at each vertex and combine with x-wall loading.
/// This visualization does not infer a battery placement from arbitrary CAD.
pub fn analyze_battery_pack(
    doc: &PartDoc,
    mesh: &SceneMesh,
    spec: &BatteryPackSpec,
) -> BatteryPackReport {
    let mut diagnostics = Vec::new();
    if !doc.unit_errors.is_empty() {
        diagnostics.push("#UNIT!".into());
    }
    if !doc.ref_errors.is_empty() {
        diagnostics.push("#REF!".into());
    }
    let fw = &spec.firewall;
    let op = OperatingPoint {
        ambient_c: fw.ambient_c,
        cooling_w_k: spec.service_cooling_w_k,
        cycles: spec.swelling.cycles,
        calendar_days: spec.swelling.calendar_days,
        aging_temp_c: spec.swelling.aging_temp_c,
        ..OperatingPoint::default()
    };
    let discharge = simulate_discharge(spec.cell, spec.discharge_c, op)
        .map_err(|why| diagnostics.push(format!("#CAL! {why}")))
        .ok();
    if let Some(run) = &discharge
        && matches!(
            run.stop,
            StopReason::OverTemperature | StopReason::SurfaceLimit
        )
    {
        diagnostics.push(format!("#CAL! discharge stopped at {:?}", run.stop));
    }
    let propagation = simulate_propagation(spec.cell, fw)
        .map_err(|why| diagnostics.push(format!("#CAL! {why}")))
        .ok();
    let mut minimum = None;
    if let Some(run) = &propagation {
        diagnostics.extend(run.diagnostic.clone());
        if run.cells.len() > 1 {
            match minimum_firewall_mm(spec.cell, fw) {
                Ok(Some(mm)) => minimum = Some(mm),
                Ok(None) => diagnostics.push("#APPROX! no containing barrier through 20 mm".into()),
                Err(why) => diagnostics.push(format!("#CAL! {why}")),
            }
        }
    }
    let swelling = analyze_swelling(spec.cell, fw.grid[0], &spec.swelling)
        .map_err(|why| diagnostics.push(format!("#CAL! {why}")))
        .ok();
    let wall_severity = swelling.as_ref().map_or(1., |s| {
        diagnostics.extend(s.diagnostic.clone());
        (s.pressure_mpa / spec.cell.properties().pressure_limit_mpa)
            .max(s.wall_safety_factor.map_or(0., |sf| 1.5 / sf))
            .min(1.)
    });

    let low = mesh.bounds.min;
    let size = mesh.bounds.size();
    let origin = [low.x, low.y, low.z];
    let span = [size.x, size.y, size.z];
    let mut invalid = mesh.vertices.is_empty();
    let vertex_field_01 = mesh
        .vertices
        .iter()
        .map(|vertex| {
            let Some(run) = &propagation else {
                return 1.;
            };
            let mut xyz = [0.; 3];
            for i in 0..3 {
                if !vertex.pos[i].is_finite()
                    || !origin[i].is_finite()
                    || !span[i].is_finite()
                    || span[i] < 0.
                {
                    invalid = true;
                    return 1.;
                }
                xyz[i] = if span[i] > 0. {
                    ((vertex.pos[i] as f64 - origin[i] as f64) / span[i] as f64).clamp(0., 1.)
                } else {
                    0.5
                };
            }
            let peak = interpolate_peak(run, fw.grid, xyz);
            let service = discharge
                .as_ref()
                .map_or(1., |d| (d.peak_c - fw.ambient_c) / (90. - fw.ambient_c));
            let thermal =
                ((peak - fw.ambient_c) / (run.trigger_peak_c - fw.ambient_c)).max(service);
            thermal
                .max(wall_severity * (2. * xyz[0] - 1.).abs())
                .clamp(0., 1.) as f32
        })
        .collect();
    if invalid {
        diagnostics.push("#REF! empty mesh or invalid vertex coordinates".into());
    }
    BatteryPackReport {
        title: doc.title.clone(),
        discharge,
        propagation,
        swelling,
        minimum_firewall_mm: minimum,
        diagnostics,
        vertex_field_01,
    }
}

fn interpolate_peak(run: &PropagationReport, grid: [usize; 3], xyz: [f64; 3]) -> f64 {
    let mut peak = 0.;
    let [nx, ny, _] = grid;
    for corner in 0..8 {
        let mut index = 0;
        let mut weight = 1.;
        for (i, stride) in [1, nx, nx * ny].into_iter().enumerate() {
            let last = grid[i] - 1;
            let x = (xyz[i] * grid[i] as f64 - 0.5).clamp(0., last as f64);
            let bit = (corner >> i) & 1;
            weight *= if bit == 0 { 1. - x.fract() } else { x.fract() };
            index += stride * (x as usize + bit).min(last);
        }
        peak += weight * run.cells[index].peak_c;
    }
    peak
}
