#![forbid(unsafe_code)]
//! P15.8 — Electrostatic PIC plasma, ion-thruster sputtering life, tokamak confinement and Bird DSMC.
//!
//! SI units throughout, except for explicitly named fields. The CAD overlay
//! is a projection of prescribed operating conditions, not a reconstruction
//! of electrodes, field coils or flow boundaries from tessellation.

mod dsmc;
mod flow;
mod orbit;
mod pic;
mod thrust;
pub use dsmc::*;
pub use flow::*;
pub use orbit::*;
pub use pic::*;
pub use thrust::*;

use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};

pub const SPUTTER_LIFE: &str = "#SPUTTER_LIFE!";
pub const KNUDSEN_HEAT: &str = "#KNUDSEN_HEAT!";
pub const E_CHARGE: f64 = 1.602_176_634e-19;
pub const AMU: f64 = 1.660_539_066_60e-27;
pub const KB: f64 = 1.380_649e-23;
pub const EPSILON_0: f64 = 8.854_187_812_8e-12;

fn positive(xs: &[f64]) -> bool {
    xs.iter().all(|&x| x > 0. && x.is_finite())
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PlasmaSpec {
    pub thruster: Option<ThrusterSpec>,
    pub tokamak: Option<ConfinementSpec>,
    pub flow: Option<FlowSpec>,
}
impl Default for PlasmaSpec {
    fn default() -> Self {
        Self {
            thruster: Some(ThrusterSpec::default()),
            tokamak: None,
            flow: None,
        }
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PlasmaReport {
    pub thruster: Option<ThrusterReport>,
    pub tokamak: Option<ConfinementReport>,
    pub flow: Option<FlowReport>,
    pub diagnostics: Vec<String>,
    pub vertex_risk_01: Vec<f32>,
}

/// Project erosion along +Z from the named plasma part (or top of the
/// envelope), escape onto the nearest toroidal wall azimuth and heating
/// onto faces looking into the +X flow. Combine simultaneous risks by max.
pub fn analyze_plasma_and_rarefied(mesh: &SceneMesh, spec: &PlasmaSpec) -> PlasmaReport {
    let mut report = PlasmaReport {
        vertex_risk_01: vec![0.; mesh.vertices.len()],
        ..Default::default()
    };
    if mesh.vertices.is_empty() {
        report.diagnostics.push("#REF! empty scene".into());
    }
    if spec.thruster.is_none() && spec.tokamak.is_none() && spec.flow.is_none() {
        report
            .diagnostics
            .push("#PLASMA! no operating conditions".into());
    }
    if let Some(s) = &spec.thruster {
        match analyze_thruster(s) {
            Err(e) => report.diagnostics.push(format!("#PLASMA! {e}")),
            Ok(r) => {
                let loading = r.sputter_life_hours.map_or(0., |h| s.mission_hours / h);
                let plane = mesh
                    .parts
                    .iter()
                    .find(|p| p.name == "plasma")
                    .map_or(mesh.bounds.max.z, |p| p.bounds.center().z);
                let depth = (mesh.bounds.size().z * 0.1).max(1e-6);
                for (vertex, risk) in mesh.vertices.iter().zip(&mut report.vertex_risk_01) {
                    let distance = (vertex.pos[2] - plane) / depth;
                    *risk = loading.min(1.) as f32 * (-distance * distance).exp();
                }
                report.diagnostics.extend(r.diagnostics.iter().cloned());
                report.thruster = Some(r);
            }
        }
    }
    if let Some(s) = &spec.tokamak {
        match confinement(s) {
            Err(e) => report.diagnostics.push(format!("#PLASMA! {e}")),
            Ok(r) => {
                let center = mesh.bounds.center();
                for (vertex, risk) in mesh.vertices.iter().zip(&mut report.vertex_risk_01) {
                    let angle = (vertex.pos[1] - center.y).atan2(vertex.pos[0] - center.x);
                    let lost: f64 = r
                        .orbits
                        .iter()
                        .filter(|o| o.wall_hit)
                        .map(|o| {
                            let [x, y, _] = o.final_particle.position_m;
                            (8. * ((y.atan2(x) - angle as f64).cos() - 1.)).exp()
                        })
                        .sum();
                    *risk = risk.max((lost / r.orbits.len() as f64) as f32);
                }
                report.tokamak = Some(r);
            }
        }
    }
    if let Some(s) = &spec.flow {
        match simulate_plate(s) {
            Err(e) => report.diagnostics.push(format!("#PLASMA! {e}")),
            Ok(r) => {
                let load = (r.sampled.heat_w_m2 / s.heat_limit_w_m2).clamp(0., 1.) as f32;
                for (vertex, risk) in mesh.vertices.iter().zip(&mut report.vertex_risk_01) {
                    *risk = risk.max(load * (-vertex.normal[0]).clamp(0., 1.));
                }
                report.diagnostics.extend(r.diagnostics.iter().cloned());
                report.flow = Some(r);
            }
        }
    }
    if report.vertex_risk_01.iter().any(|r| !r.is_finite()) {
        report
            .diagnostics
            .push("#REF! nonfinite scene projection".into());
        report
            .vertex_risk_01
            .iter_mut()
            .filter(|x| !x.is_finite())
            .for_each(|x| *x = 0.);
    }
    report
}
