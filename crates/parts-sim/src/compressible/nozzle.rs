//! Quasi-1D stream-tube models. The plug is an annular passage with a
//! shrinking inner radius and a prescribed outer streamline, without base drag.
use super::{Degree, Gas, State, dg_1d::Grid};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum NozzleKind {
    DeLaval,
    Aerospike,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct NozzleSpec {
    pub kind: NozzleKind,
    pub gas: Gas,
    pub chamber_pressure_pa: f64,
    pub chamber_temperature_k: f64,
    pub ambient_pressure_pa: f64,
    pub throat_area_m2: f64,
    pub exit_area_ratio: f64,
    pub length_m: f64,
    pub cells: usize,
    pub degree: Degree,
    /// Integration time in chamber acoustic crossing times.
    pub crossings: f64,
}
impl Default for NozzleSpec {
    fn default() -> Self {
        Self {
            kind: NozzleKind::DeLaval,
            gas: Gas::AIR,
            chamber_pressure_pa: 1e6,
            chamber_temperature_k: 600.,
            ambient_pressure_pa: 5e4,
            throat_area_m2: 0.001,
            exit_area_ratio: 2.,
            length_m: 0.3,
            cells: 64,
            degree: Degree::P1,
            crossings: 8.,
        }
    }
}

impl NozzleSpec {
    /// Throat at half length. The annular model takes r_inner^2 proportional
    /// to (1-s²)², with s the fractional downstream distance from the throat.
    pub fn area(&self, x_m: f64) -> f64 {
        let s = 2. * x_m / self.length_m - 1.;
        let shape = if s < 0. {
            s * s
        } else {
            (self.exit_area_ratio - 1.)
                * match self.kind {
                    NozzleKind::DeLaval => s * s,
                    NozzleKind::Aerospike => s * s * (2. - s * s),
                }
        };
        self.throat_area_m2 * (1. + shape)
    }

    pub fn choked_mass_flow(&self) -> f64 {
        let g = self.gas.gamma;
        self.throat_area_m2
            * self.chamber_pressure_pa
            * (g / (self.gas.r * self.chamber_temperature_k)).sqrt()
            * (2. / (g + 1.)).powf((g + 1.) / (2. * (g - 1.)))
    }
}

#[derive(Clone, Debug)]
pub struct NozzleSolution {
    pub states: Vec<State>,
    pub throat_mach: f64,
    pub exit_mach: f64,
    pub mass_flow_kg_s: f64,
    pub thrust_n: f64,
    pub isp_s: f64,
    pub choked: bool,
    pub overexpanded: bool,
    /// Largest compression across a short group of cells or the exit adjustment.
    pub shock_pressure_jump_pa: f64,
    /// Relative span of section mass flow, a steady-state residual indicator.
    pub mass_flow_spread: f64,
    pub diagnostics: Vec<String>,
}

pub fn solve_nozzle(spec: &NozzleSpec) -> Result<NozzleSolution, &'static str> {
    let s = *spec;
    let gas = s.gas;
    let g = gas.gamma;
    let t0 = s.chamber_temperature_k;
    let p0 = s.chamber_pressure_pa;
    let pa = s.ambient_pressure_pa;
    if ![p0, t0, s.throat_area_m2, s.crossings]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
        || !(0. ..p0).contains(&pa)
        || s.exit_area_ratio <= 1.
        || !s.exit_area_ratio.is_finite()
        || !s.cells.is_multiple_of(2)
        || s.cells < 8
        || !gas.valid()
    {
        return Err("invalid reservoir, nozzle or grid");
    }
    let a0 = (g * gas.r * t0).sqrt();
    let grid = Grid {
        gas,
        degree: s.degree,
        cells: s.cells,
        length: s.length_m,
        duration: s.crossings * s.length_m / a0,
    };
    // Start from a piecewise linear Mach ramp, independent of the area-Mach reference.
    let initial = |x: f64| {
        let z = 2. * x / s.length_m - 1.;
        let m = if pa > 0.6 * p0 {
            0.25
        } else if z < 0. {
            1. + 0.7 * z
        } else {
            1. + z
        };
        gas.isentropic(p0, t0, m)
    };
    let boundary = |l: State, r: State| {
        // Preserve the outgoing Riemann invariant at a subsonic inlet while
        // prescribing reservoir enthalpy and entropy.
        let k = 0.5 * (g - 1.);
        let j = k * l.u() - l.sound_speed(gas);
        let u = (j + (((1. + k) * a0 * a0 - j * j) / k).max(0.).sqrt()) / (1. + k);
        let m = (u / (a0 * a0 - k * u * u).max(1e-20).sqrt()).clamp(0., 1.);
        let inlet = gas.isentropic(p0, t0, m);
        let p = r.pressure(gas);
        // Allow a back-pressure shock to enter even from a supersonic exit.
        let shock_p = p * (1. + 2. * g / (g + 1.) * (r.mach(gas).powi(2) - 1.));
        let outlet = if r.mach(gas) >= 1. && pa <= shock_p {
            r
        } else {
            let pb = pa.max(0.1 * p);
            let rho = r.rho * (pb / p).powf(1. / g);
            let velocity = r.u() + (r.sound_speed(gas) - (g * pb / rho).sqrt()) / k;
            gas.state(rho, velocity, 0., pb)
        };
        (inlet, outlet)
    };
    let sol = grid.solve(|x| s.area(x), initial, boundary)?;
    let throat = sol.nodes[sol.nodes.len() / 2];
    let exit = *sol.nodes.last().unwrap();
    let throat_mach = throat.mach(gas);
    let exit_mach = exit.mach(gas);
    let pe = exit.pressure(gas);
    let ae = s.exit_area_ratio * s.throat_area_m2;
    let mass_flow_kg_s = exit.mx * ae;
    if mass_flow_kg_s <= 0. {
        return Err("no forward discharge");
    }
    let thrust_n = mass_flow_kg_s * exit.u() + (pe - pa) * ae;
    let isp_s = thrust_n / (mass_flow_kg_s * 9.80665);
    let choked = throat_mach >= 0.95;
    let overexpanded = exit_mach > 1. && pa > pe * 1.01;
    let mut shock_pressure_jump_pa = if overexpanded { pa - pe } else { 0. };
    let mut min_flow = mass_flow_kg_s;
    let mut max_flow = mass_flow_kg_s;
    for (i, q) in sol.averages.iter().enumerate() {
        let flow = q.mx * s.area((i as f64 + 0.5) * sol.dx);
        min_flow = min_flow.min(flow);
        max_flow = max_flow.max(flow);
        let post = sol.averages[(i + 5).min(s.cells - 1)];
        if q.mach(gas) > 1. && post.mach(gas) < 1. && post.pressure(gas) > 1.05 * q.pressure(gas) {
            shock_pressure_jump_pa =
                shock_pressure_jump_pa.max(post.pressure(gas) - q.pressure(gas));
        }
    }
    let mass_flow_spread = (max_flow - min_flow) / mass_flow_kg_s;
    let mut diagnostics = Vec::new();
    if choked {
        diagnostics.push("#CHOKED!".into());
    }
    if shock_pressure_jump_pa > 0. {
        diagnostics.push("#SHOCK!".into());
    }
    if mass_flow_spread > 0.025 {
        diagnostics.push("#APPROX! unsteady section mass flow".into());
    }
    Ok(NozzleSolution {
        states: sol.averages,
        throat_mach,
        exit_mach,
        mass_flow_kg_s,
        thrust_n,
        isp_s,
        choked,
        overexpanded,
        shock_pressure_jump_pa,
        mass_flow_spread,
        diagnostics,
    })
}
