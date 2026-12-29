#![forbid(unsafe_code)]
//! Dense modified nodal analysis for small DC networks. All currents are positive
//! from the first terminal to the second. "0" is the common return.
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub type CircuitNode = String;
pub const GROUND: &str = "0";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum CircuitComponent {
    VoltageSource {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        volts: f64,
    },
    CurrentSource {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        amps: f64,
    },
    Resistor {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        ohms: f64,
    },
    /// High-side switch. Transition energy is supplied by the input rail to ground.
    MosfetSwitch {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        on: bool,
        r_ds_on_ohm: f64,
        switching_s: f64,
        frequency_hz: f64,
    },
    /// Controlled current sink with equivalent DC winding resistance.
    MotorLoad {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        amps: f64,
        winding_ohm: f64,
    },
    /// Non-regenerative converter referenced to common ground.
    BuckRegulator {
        name: String,
        input: CircuitNode,
        output: CircuitNode,
        volts: f64,
        efficiency: f64,
    },
    WireSegment {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        awg: u8,
        length_mm: f64,
    },
    ConstantPower {
        name: String,
        from: CircuitNode,
        to: CircuitNode,
        watts: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BranchResult {
    /// Output current delivered for a buck, otherwise signed terminal current.
    pub current_a: f64,
    /// Buck input or additional high-side switching current to common return.
    pub auxiliary_a: f64,
    pub drop_v: f64,
    /// Magnitude relative to sending voltage. Undefined at zero potential.
    pub drop_pct: Option<f64>,
    pub heat_w: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MnaSolution {
    pub node_volts: BTreeMap<CircuitNode, f64>,
    pub branches: BTreeMap<String, BranchResult>,
    pub iterations: usize,
}

/// Annealed copper at 20 °C, ρ = 1.724e-8 Ω m, nominal AWG diameter.
pub fn wire_resistance_ohm(awg: u8, length_mm: f64) -> Result<f64, String> {
    if awg > 40 || !positive(length_mm) {
        return Err("invalid AWG or cut length".into());
    }
    let diameter_mm = 0.127 * 92_f64.powf((36. - f64::from(awg)) / 39.);
    Ok(1.724e-5 * length_mm / (std::f64::consts::FRAC_PI_4 * diameter_mm.powi(2)))
}
pub(super) fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.
}
fn nonnegative(v: f64) -> bool {
    v.is_finite() && v >= 0.
}

use CircuitComponent::*;
impl CircuitComponent {
    pub fn name(&self) -> &str {
        self.terminals().0
    }
    fn terminals(&self) -> (&str, &str, &str) {
        match self {
            VoltageSource { name, from, to, .. }
            | CurrentSource { name, from, to, .. }
            | Resistor { name, from, to, .. }
            | MosfetSwitch { name, from, to, .. }
            | MotorLoad { name, from, to, .. }
            | WireSegment { name, from, to, .. }
            | ConstantPower { name, from, to, .. } => (name, from, to),
            BuckRegulator {
                name,
                input,
                output,
                ..
            } => (name, input, output),
        }
    }
    fn validate(&self) -> Result<(), String> {
        let (name, a, b) = self.terminals();
        let valid = match *self {
            VoltageSource { volts, .. } => volts.is_finite(),
            CurrentSource { amps, .. } => amps.is_finite(),
            Resistor { ohms, .. } => positive(ohms),
            MosfetSwitch {
                r_ds_on_ohm,
                switching_s,
                frequency_hz,
                ..
            } => positive(r_ds_on_ohm) && nonnegative(switching_s) && nonnegative(frequency_hz),
            MotorLoad {
                amps, winding_ohm, ..
            } => nonnegative(amps) && nonnegative(winding_ohm),
            BuckRegulator {
                volts, efficiency, ..
            } => {
                positive(volts)
                    && positive(efficiency)
                    && efficiency <= 1.
                    && a != GROUND
                    && b != GROUND
            }
            WireSegment { awg, length_mm, .. } => positive(wire_resistance_ohm(awg, length_mm)?),
            ConstantPower { watts, .. } => positive(watts),
        };
        if !valid || a == b || [a, b, name].iter().any(|s| s.trim().is_empty()) {
            return Err(format!("invalid circuit branch {name}"));
        }
        Ok(())
    }
}

// One extra unknown per branch keeps currents observable even across ideal
// sources or a very small series resistance. Row 0 pins the reference node.
fn eliminate(mut rows: Vec<Vec<f64>>) -> Result<Vec<f64>, String> {
    let n = rows.len();
    for k in 0..n {
        let pivot = (k..n)
            .max_by(|&a, &b| rows[a][k].abs().total_cmp(&rows[b][k].abs()))
            .unwrap();
        rows.swap(k, pivot);
        let (head, tail) = rows.split_at_mut(k + 1);
        let p = &head[k];
        if p[k] == 0. || !p[k].is_finite() {
            return Err("singular MNA system (floating node or conflicting sources)".into());
        }
        for row in tail {
            let f = row[k] / p[k];
            for j in k + 1..=n {
                row[j] -= f * p[j];
            }
        }
    }
    let mut x = vec![0.; n];
    for (i, row) in rows.iter().enumerate().rev() {
        x[i] = (row[n] - (i + 1..n).map(|j| row[j] * x[j]).sum::<f64>()) / row[i];
        if !x[i].is_finite() {
            return Err("non-finite MNA result".into());
        }
    }
    Ok(x)
}

/// Solve the linear stamps, iterating converter input, switching and constant
/// power currents to a 1e-11 A absolute + relative residual. Reject brownouts.
pub fn solve_dc_mna(parts: &[CircuitComponent]) -> Result<MnaSolution, String> {
    let mut nodes = BTreeMap::from([(GROUND.to_owned(), 0usize)]);
    let mut names = BTreeSet::new();
    let mut ends = Vec::new();
    for part in parts {
        part.validate()?;
        let (name, a, b) = part.terminals();
        if !names.insert(name) {
            return Err(format!("duplicate branch {name}"));
        }
        ends.push([a, b].map(|s| {
            let next = nodes.len();
            *nodes.entry(s.into()).or_insert(next)
        }));
    }
    let m = nodes.len();
    let n = m + parts.len();
    let mut draw = vec![0_f64; parts.len()];
    let mut base = vec![vec![0.; n + 1]; n];
    base[0][0] = 1.;
    for (i, part) in parts.iter().enumerate() {
        let [a, b] = ends[i];
        let k = m + i;
        let (p, q) = if matches!(part, BuckRegulator { .. }) {
            (b, 0)
        } else {
            (a, b)
        };
        if p != 0 {
            base[p][k] += 1.;
        }
        if q != 0 {
            base[q][k] -= 1.;
        }
        let row = &mut base[k];
        match *part {
            CurrentSource { amps, .. } | MotorLoad { amps, .. } => {
                row[k] = 1.;
                row[n] = amps;
            }
            ConstantPower { .. } | MosfetSwitch { on: false, .. } => row[k] = 1.,
            _ => {
                row[p] = 1.;
                row[q] = -1.;
                match *part {
                    VoltageSource { volts, .. } | BuckRegulator { volts, .. } => row[n] = volts,
                    Resistor { ohms, .. } => row[k] = -ohms,
                    WireSegment { awg, length_mm, .. } => {
                        row[k] = -wire_resistance_ohm(awg, length_mm)?
                    }
                    MosfetSwitch { r_ds_on_ohm, .. } => row[k] = -r_ds_on_ohm,
                    _ => unreachable!(),
                }
            }
        }
    }
    for iterations in 1..=256 {
        let mut rows = base.clone();
        for (i, part) in parts.iter().enumerate() {
            let a = ends[i][0];
            if matches!(part, ConstantPower { .. }) {
                rows[m + i][n] = draw[i];
            } else if a != 0 {
                rows[a][n] -= draw[i];
            }
        }
        let x = eliminate(rows)?;
        let mut branches = BTreeMap::new();
        let mut converged = true;
        for (i, part) in parts.iter().enumerate() {
            let [a, b] = ends[i];
            let v = x[a] - x[b];
            let mut current = x[m + i];
            let mut auxiliary = 0.;
            let mut next = 0.;
            let heat = match *part {
                Resistor { .. } | WireSegment { .. } => v * current,
                VoltageSource { .. } | CurrentSource { .. } => 0.,
                MotorLoad { winding_ohm, .. } => current.powi(2) * winding_ohm,
                MosfetSwitch { on: false, .. } => 0.,
                MosfetSwitch {
                    switching_s,
                    frequency_hz,
                    r_ds_on_ohm,
                    ..
                } => {
                    next = 0.5 * current.abs() * switching_s * frequency_hz;
                    auxiliary = next;
                    current.powi(2) * r_ds_on_ohm + x[a].abs() * next
                }
                BuckRegulator {
                    volts, efficiency, ..
                } => {
                    current = -current;
                    if x[a] < volts || current < -1e-11 {
                        return Err(format!("{}: buck dropout or reverse power", part.name()));
                    }
                    next = volts * current / (efficiency * x[a]);
                    auxiliary = next;
                    volts * current * (1. / efficiency - 1.)
                }
                ConstantPower { watts, .. } => {
                    if v <= 0. {
                        return Err(format!("{}: unpowered load", part.name()));
                    }
                    next = watts / v;
                    watts
                }
            };
            if !heat.is_finite() || !next.is_finite() {
                return Err("non-finite load power".into());
            }
            converged &= (next - draw[i]).abs() <= 1e-11 * (1. + next.abs());
            draw[i] = next;
            branches.insert(
                part.name().into(),
                BranchResult {
                    current_a: current,
                    auxiliary_a: auxiliary,
                    drop_v: v,
                    drop_pct: (x[a] != 0.).then(|| 100. * (v / x[a]).abs()),
                    heat_w: heat,
                },
            );
        }
        if converged {
            let node_volts = nodes.into_iter().map(|(key, i)| (key, x[i])).collect();
            return Ok(MnaSolution {
                node_volts,
                branches,
                iterations,
            });
        }
    }
    Err("DC operating point did not converge".into())
}
