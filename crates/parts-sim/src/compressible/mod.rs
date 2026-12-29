//! Compressible flow (P12.6 / GIN-5893). SI unless otherwise specified.
//! The CPU solvers use double precision. The GPU kernels are single precision
//! and require host-side buffer setup, CFL control and dispatch.
#![forbid(unsafe_code)]

pub mod dg_1d;
pub mod flow_2d;
pub mod flux;
pub mod nozzle;
mod reference;
mod sa;
pub mod wgsl;

pub use dg_1d::*;
pub use flow_2d::*;
pub use flux::*;
pub use nozzle::*;
pub use reference::*;
pub use wgsl::*;

use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum CompressibleSpec {
    Nozzle(NozzleSpec),
    /// Unit-depth planar model in the XY plane.
    Planar(FlowSpec),
}

impl Default for CompressibleSpec {
    fn default() -> Self {
        Self::Nozzle(NozzleSpec::default())
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct CompressibleReport {
    pub title: String,
    pub peak_mach: f64,
    pub shock_pressure_jump_pa: f64,
    pub choked_mass_flow_kg_s: f64,
    pub mass_flow_kg_s: f64,
    pub throat_mach: f64,
    pub exit_mach: f64,
    pub thrust_n: f64,
    pub isp_s: f64,
    pub diagnostics: Vec<String>,
    pub vertex_mach_01: Vec<f32>,
    pub vertex_pressure_01: Vec<f32>,
}

/// Project a prescribed stream tube along +Z, or a planar solution onto XY.
/// The CAD envelope supplies display coordinates only. The caller prescribes
/// the fluid domain, gas and boundary conditions. Unavailable fields on an
/// invalid solve are empty and carry an explicit diagnostic.
pub fn analyze_compressible_flow(
    doc: &PartDoc,
    mesh: &SceneMesh,
    spec: &CompressibleSpec,
) -> CompressibleReport {
    let mut report = CompressibleReport {
        title: doc.title.clone(),
        ..Default::default()
    };
    let (gas, nx, ny, states) = match spec {
        CompressibleSpec::Nozzle(s) => {
            let result = match solve_nozzle(s) {
                Ok(r) => r,
                Err(err) => {
                    report.diagnostics.push(format!("#FLOW! {err}"));
                    return report;
                }
            };
            report.throat_mach = result.throat_mach;
            report.exit_mach = result.exit_mach;
            report.shock_pressure_jump_pa = result.shock_pressure_jump_pa;
            report.mass_flow_kg_s = result.mass_flow_kg_s;
            if result.choked {
                report.choked_mass_flow_kg_s = result.mass_flow_kg_s;
            }
            report.thrust_n = result.thrust_n;
            report.isp_s = result.isp_s;
            report.diagnostics = result.diagnostics;
            (s.gas, s.cells, 1, result.states)
        }
        CompressibleSpec::Planar(s) => {
            let result = match solve_flow_2d(s) {
                Ok(r) => r,
                Err(err) => {
                    report.diagnostics.push(format!("#FLOW! {err}"));
                    return report;
                }
            };
            report.diagnostics = result.diagnostics;
            report.shock_pressure_jump_pa = result.shock_pressure_jump_pa;
            let height = |i: usize| s.walls_m[i][1] - s.walls_m[i][0];
            let section = |i: usize| {
                let mut flow = 0.;
                let mut mach = 0.;
                for j in 0..result.ny {
                    let q = result.states[j * result.nx + i];
                    flow += q.mx;
                    mach += q.u() / q.sound_speed(s.gas);
                }
                (
                    flow * 0.5 * (height(i) + height(i + 1)) / result.ny as f64,
                    mach / result.ny as f64,
                )
            };
            (report.mass_flow_kg_s, report.exit_mach) = section(result.nx - 1);
            if !s.open_top {
                let throat = (0..result.nx)
                    .min_by(|&a, &b| {
                        (height(a) + height(a + 1)).total_cmp(&(height(b) + height(b + 1)))
                    })
                    .unwrap();
                let (flow, m) = section(throat);
                report.throat_mach = m;
                if s.inlet.mach(s.gas) < 1. && m >= 0.95 && height(throat) < height(0) {
                    report.choked_mass_flow_kg_s = flow;
                    report.diagnostics.push("#CHOKED!".into());
                }
            }
            (s.gas, result.nx, result.ny, result.states)
        }
    };
    report.peak_mach = states
        .iter()
        .map(|q| q.mach(gas))
        .fold(0., f64::max)
        .max(report.exit_mach);
    let pmax = states.iter().map(|q| q.pressure(gas)).fold(0., f64::max);
    if mesh.vertices.is_empty()
        || mesh
            .vertices
            .iter()
            .any(|v| v.pos.iter().any(|x| !x.is_finite()))
    {
        report
            .diagnostics
            .push("#REF! invalid mesh envelope".into());
        return report;
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        for a in 0..3 {
            lo[a] = lo[a].min(v.pos[a] as f64);
            hi[a] = hi[a].max(v.pos[a] as f64);
        }
    }
    report
        .diagnostics
        .push("#APPROX! prescribed flow domain projected onto CAD envelope".into());
    let (ymin, ymax) = if let CompressibleSpec::Planar(s) = spec {
        let ymin = s.walls_m.iter().map(|w| w[0]).fold(f64::INFINITY, f64::min);
        let ymax = s
            .walls_m
            .iter()
            .map(|w| w[1])
            .fold(f64::NEG_INFINITY, f64::max);
        (ymin, ymax)
    } else {
        (0., 1.)
    };
    report.vertex_mach_01.reserve(mesh.vertices.len());
    report.vertex_pressure_01.reserve(mesh.vertices.len());
    for v in &mesh.vertices {
        let fraction =
            |axis: usize| (v.pos[axis] as f64 - lo[axis]) / (hi[axis] - lo[axis]).max(f64::EPSILON);
        let x = fraction(if ny == 1 { 2 } else { 0 });
        let i = ((x * nx as f64) as usize).min(nx - 1);
        let j = if let CompressibleSpec::Planar(s) = spec {
            let wall = |k: usize| 0.5 * (s.walls_m[i][k] + s.walls_m[i + 1][k]);
            let eta = (ymin + fraction(1) * (ymax - ymin) - wall(0)) / (wall(1) - wall(0));
            ((eta * ny as f64) as usize).min(ny - 1)
        } else {
            0
        };
        let q = states[j * nx + i];
        report
            .vertex_mach_01
            .push((q.mach(gas) / report.peak_mach.max(f64::EPSILON)).clamp(0., 1.) as f32);
        report
            .vertex_pressure_01
            .push((q.pressure(gas) / pmax).clamp(0., 1.) as f32);
    }
    report
}
