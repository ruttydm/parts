//! Fully charged abuse scenarios. A screening model, not a compliance test.
//! No external flame, vent-gas transport, busbar paths or loss of barrier integrity.
use super::chemistry::{CellChemistry, REFERENCE_REACTIONS, Reaction};
use crate::cfd_thermal::STEFAN_BOLTZMANN;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RunawayStage {
    pub reaction: Reaction,
    pub loading: f64,
    pub activation_c: f64,
}

impl CellChemistry {
    /// Effective cell loadings and gates are estimates. Stage 3 replaces
    /// free electrolyte decomposition with an electrical energy inventory.
    /// LFP uses a smaller reactive inventory and slower effective kinetics.
    pub fn runaway_stages(self) -> [RunawayStage; 4] {
        let lfp = self.is_lfp();
        let p = self.properties();
        let [sei, mut neg, mut pos, _] = REFERENCE_REACTIONS;
        if lfp {
            neg.ea_j_mol += 7000.;
            pos.ea_j_mol += 10000.;
        }
        let electrical_j_kg = self.ocv_v(0.5, 25.) * p.capacity_ah * 3600. / p.mass_kg;
        [
            RunawayStage {
                reaction: sei,
                loading: 0.045,
                activation_c: 90.,
            },
            RunawayStage {
                reaction: neg,
                loading: if lfp { 0.042 } else { 0.16 },
                activation_c: 120.,
            },
            RunawayStage {
                reaction: Reaction {
                    frequency_hz: 1e16,
                    ea_j_mol: if lfp { 165000. } else { 150000. },
                    heat_j_kg: electrical_j_kg,
                },
                loading: if lfp { 0.12 } else { 0.25 },
                activation_c: 135.,
            },
            RunawayStage {
                reaction: pos,
                loading: if lfp { 0.18 } else { 0.4 },
                activation_c: if lfp { 230. } else { 170. },
            },
        ]
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CellHistory {
    pub peak_c: f64,
    pub final_c: f64,
    /// First reaction-only heating rate >= 1 K/s. External heat is excluded.
    pub onset_c: Option<f64>,
    pub onset_s: Option<f64>,
    pub conversion: [f64; 4],
    pub reaction_j: f64,
}

impl CellHistory {
    fn new(temp: f64) -> Self {
        Self {
            peak_c: temp,
            final_c: temp,
            onset_c: None,
            onset_s: None,
            conversion: [0.; 4],
            reaction_j: 0.,
        }
    }

    /// Exponential reactant depletion with frozen rates over each substep.
    /// Limit reaction temperature increments during ignition to resolve onset.
    fn advance(&mut self, model: &Kinetics, now: f64, dt: f64, external_k_s: f64, oven: bool) {
        let mut elapsed = 0.;
        while elapsed < dt {
            let t = self.final_c;
            let [sei, _, _, positive] = self.conversion;
            // Loss of passivation exposes graphite. Cathode autocatalysis
            // has a small initial seed. All stages share local temperature.
            let exposure = [1., 0.1 + 0.9 * sei, 1., 0.04 + 0.96 * positive];
            let mut rates = [0.; 4];
            let mut self_heat = 0.;
            for (i, stage) in model.stages.iter().enumerate() {
                if t >= stage.activation_c && self.conversion[i] < 1. {
                    rates[i] = stage.reaction.rate_per_s(t) * exposure[i];
                    self_heat += (1. - self.conversion[i]) * rates[i] * model.rise[i];
                }
            }
            if self_heat >= 1. && self.onset_s.is_none() {
                self.onset_s = Some(now + elapsed);
                self.onset_c = Some(t);
            }
            let h = (dt - elapsed).min(0.5 / self_heat.max(0.001));
            let mut rise = 0.;
            for (i, rate) in rates.iter().enumerate() {
                let progress = (1. - self.conversion[i]) * (-(-rate * h).exp_m1());
                self.conversion[i] += progress;
                rise += progress * model.rise[i];
            }
            self.reaction_j += rise * model.heat_capacity;
            self.final_c += rise;
            if !oven || self.onset_s.is_none() {
                self.final_c += external_k_s * h;
            }
            self.peak_c = self.peak_c.max(self.final_c);
            elapsed += h;
        }
    }
}

struct Kinetics {
    stages: [RunawayStage; 4],
    rise: [f64; 4],
    heat_capacity: f64,
}

impl Kinetics {
    fn new(cell: CellChemistry) -> Self {
        let p = cell.properties();
        let stages = cell.runaway_stages();
        Self {
            stages,
            rise: stages.map(|s| s.loading * s.reaction.heat_j_kg / p.cp_j_kg_k),
            heat_capacity: p.mass_kg * p.cp_j_kg_k,
        }
    }
}

/// Apply constant heater power corresponding to the unloaded ramp from
/// 25 °C. Turn it off at onset and follow the adiabatic excursion for 600 s.
pub fn simulate_oven(cell: CellChemistry, ramp_c_min: f64) -> Result<CellHistory, &'static str> {
    if !(0.1..=60.).contains(&ramp_c_min) {
        return Err("oven ramp outside 0.1–60 K/min");
    }
    let model = Kinetics::new(cell);
    let mut history = CellHistory::new(25.);
    let mut now = 0.;
    while now < history.onset_s.unwrap_or(300. * 60. / ramp_c_min) + 600. {
        history.advance(&model, now, 0.25, ramp_c_min / 60., true);
        now += 0.25;
    }
    Ok(history)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Barrier {
    AirGap,
    Fr4,
    SiliconePad,
    Mica,
    SilicaAerogel,
    PhaseChangeWax,
}

impl Barrier {
    pub fn conductivity_w_m_k(self) -> f64 {
        match self {
            Self::AirGap => 0.0265,
            Self::Fr4 => 0.30,
            Self::SiliconePad => 1.2,
            Self::Mica => 0.30,
            Self::SilicaAerogel => 0.018,
            Self::PhaseChangeWax => 0.22,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct FirewallSpec {
    /// x varies fastest. Only the bottom z layer touches the cold plate.
    pub grid: [usize; 3],
    pub trigger: usize,
    pub barrier: Barrier,
    pub thickness_mm: f64,
    pub ambient_c: f64,
    pub plate_w_k_per_cell: f64,
    pub window_s: f64,
}

impl Default for FirewallSpec {
    fn default() -> Self {
        Self {
            grid: [4, 1, 1],
            trigger: 0,
            barrier: Barrier::SilicaAerogel,
            thickness_mm: 3.,
            ambient_c: 25.,
            plate_w_k_per_cell: 0.04,
            window_s: 900.,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PropagationReport {
    pub cells: Vec<CellHistory>,
    pub trigger_peak_c: f64,
    /// Maximum across all cells except the trigger.
    pub neighbor_peak_c: Option<f64>,
    pub propagation_delay_s: Option<f64>,
    pub contained: bool,
    pub window_s: f64,
    pub diagnostic: Option<String>,
}

struct Link {
    a: usize,
    b: usize,
    area: f64,
    cell_resistance_m2_k_w: f64,
    wax_j: f64,
}

impl Link {
    // Implicit enthalpy balance at the midplane of the wax. Isothermal
    // phase change at 58 °C, latent heat 180 kJ/kg. Equal half-resistances.
    fn transfer(&mut self, spec: &FirewallSpec, ta: f64, tb: f64, dt: f64) -> (f64, f64) {
        let thickness = spec.thickness_mm * 0.001;
        let mut h = spec.barrier.conductivity_w_m_k() / thickness;
        if spec.barrier == Barrier::AirGap {
            let (a, b) = (ta + 273.15, tb + 273.15);
            h += 0.65 * STEFAN_BOLTZMANN * (a + b) * (a * a + b * b);
        }
        let g = self.area / (self.cell_resistance_m2_k_w + h.recip());
        if spec.barrier != Barrier::PhaseChangeWax {
            let q = g * (ta - tb);
            return (-q, q);
        }
        let mass = self.area * thickness * 850.;
        let c = mass * 2100.;
        let latent = mass * 180000.;
        let at_melt = self.wax_j + 2. * g * dt * (ta + tb - 2. * 58.);
        let tw = 58. + (at_melt - at_melt.clamp(0., latent)) / (c + 4. * g * dt);
        let qa = 2. * g * (tw - ta);
        let qb = 2. * g * (tw - tb);
        self.wax_j -= (qa + qb) * dt;
        (qa, qb)
    }
}

/// Face-connected 3D finite-volume network, one thermal mass per cell.
/// A localized abuse pulse starts the trigger above ignition. No continued
/// forcing. The plate is held at ambient through a per-cell conductance.
pub fn simulate_propagation(
    cell: CellChemistry,
    spec: &FirewallSpec,
) -> Result<PropagationReport, &'static str> {
    let count = spec
        .grid
        .iter()
        .try_fold(1usize, |n, &dim| n.checked_mul(dim))
        .filter(|&n| (1..=4096).contains(&n))
        .ok_or("invalid module dimensions")?;
    if spec.trigger >= count
        || !(0.05..=100.).contains(&spec.thickness_mm)
        || !(-40.0..=55.).contains(&spec.ambient_c)
        || !(0.0..=50.).contains(&spec.plate_w_k_per_cell)
        || !(0.1..=86400.).contains(&spec.window_s)
    {
        return Err("invalid firewall or cooling conditions");
    }
    let model = Kinetics::new(cell);
    let p = cell.properties();
    let mut cells = vec![CellHistory::new(spec.ambient_c); count];
    cells[spec.trigger] = CellHistory::new(if cell.is_lfp() { 255. } else { 180. });
    let [nx, ny, _] = spec.grid;
    let mut links = Vec::new();
    let mut conductance = vec![spec.plate_w_k_per_cell; count];
    let size = p.size_mm.map(|mm| mm * 0.001);
    for a in 0..count {
        for (axis, stride) in [1, nx, nx * ny].into_iter().enumerate() {
            if (a / stride) % spec.grid[axis] + 1 == spec.grid[axis] {
                continue;
            }
            let b = a + stride;
            let k = if axis == 0 || (cell.cylindrical() && axis == 1) {
                p.k_through_plane_w_m_k
            } else {
                p.k_in_plane_w_m_k
            };
            // Mean-to-surface resistance of two internally heated slabs.
            let resistance = size[axis] / (3. * k);
            let area = size[(axis + 1) % 3]
                * size[(axis + 2) % 3]
                * if cell.cylindrical() && axis == 2 {
                    std::f64::consts::FRAC_PI_4
                } else {
                    1.
                };
            let wax_j = area * spec.thickness_mm * 0.001 * 850. * 2100. * (spec.ambient_c - 58.);
            links.push(Link {
                a,
                b,
                area,
                cell_resistance_m2_k_w: resistance,
                wax_j,
            });
            let bound = 2. * area / resistance;
            conductance[a] += bound;
            conductance[b] += bound;
        }
    }
    let max_g = conductance.into_iter().fold(0., f64::max);
    let step = (0.4 * model.heat_capacity / max_g).min(0.5);
    let mut power = vec![0.; count];
    let mut time = 0.;
    while time < spec.window_s {
        let dt = step.min(spec.window_s - time);
        power.fill(0.);
        for link in &mut links {
            let (qa, qb) = link.transfer(spec, cells[link.a].final_c, cells[link.b].final_c, dt);
            power[link.a] += qa;
            power[link.b] += qb;
        }
        for (i, node) in cells.iter_mut().enumerate() {
            if i < nx * ny {
                power[i] -= spec.plate_w_k_per_cell * (node.final_c - spec.ambient_c);
            }
            node.advance(&model, time, dt, power[i] / model.heat_capacity, false);
        }
        time += dt;
    }
    let start = cells[spec.trigger]
        .onset_s
        .ok_or("trigger did not ignite")?;
    let others = cells
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != spec.trigger)
        .map(|(_, c)| c);
    let neighbor_peak_c = others.clone().map(|c| c.peak_c).reduce(f64::max);
    let delay = others
        .filter_map(|c| c.onset_s)
        .reduce(f64::min)
        .map(|s| s - start);
    Ok(PropagationReport {
        trigger_peak_c: cells[spec.trigger].peak_c,
        cells,
        neighbor_peak_c,
        propagation_delay_s: delay,
        contained: delay.is_none(),
        window_s: spec.window_s,
        diagnostic: delay.map(|_| "#RUNAWAY!".to_owned()),
    })
}

/// Smallest passing thickness on a 0.05 mm grid up to 20 mm, assuming
/// monotone containment. None means no tested solution, e.g. radiative bypass.
pub fn minimum_firewall_mm(
    cell: CellChemistry,
    spec: &FirewallSpec,
) -> Result<Option<f64>, &'static str> {
    let passes = |i: u32| {
        simulate_propagation(
            cell,
            &FirewallSpec {
                thickness_mm: f64::from(i) / 20.,
                ..*spec
            },
        )
        .map(|report| report.contained)
    };
    let (mut lo, mut hi) = (0, 400);
    if !passes(hi)? {
        return Ok(None);
    }
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if passes(mid)? {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Ok(Some(f64::from(hi) / 20.))
}
