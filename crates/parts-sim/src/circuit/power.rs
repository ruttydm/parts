#![forbid(unsafe_code)]
use super::mna::*;
use crate::HeatSource;
use parts_geom::{HarnessReport, KicadBoard, WireGauge};
use serde::{Deserialize, Serialize};

pub const BUS: &str = "BUS";
const PACK: &str = "battery";
const CELL: &str = "battery.internal";

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum LipoPack {
    S3 = 3,
    S4 = 4,
    S6 = 6,
    S12 = 12,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BatterySpec {
    pub pack: LipoPack,
    pub capacity_mah: f64,
    pub internal_ohm: f64,
}
impl BatterySpec {
    pub fn nominal_v(self) -> f64 {
        3.7 * f64::from(self.pack as u8)
    }
}

/// KiCad geometry retains net names but no trace cross sections. Associate
/// each declared section with the branch carrying its current.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TraceSpec {
    pub net: String,
    pub branch: String,
    pub width_mm: f64,
    pub thickness_um: f64,
    pub rise_c: f64,
    pub internal: bool,
}
impl TraceSpec {
    /// IPC-2221 empirical screening curve with copper area in square mils.
    pub fn ampacity_a(&self) -> Result<f64, String> {
        if ![self.width_mm, self.thickness_um, self.rise_c]
            .into_iter()
            .all(positive)
        {
            return Err(format!(
                "invalid dimensions or temperature rise on {}",
                self.net
            ));
        }
        let area = self.width_mm * self.thickness_um * 0.001 / 0.0254_f64.powi(2);
        Ok(if self.internal { 0.024 } else { 0.048 } * self.rise_c.powf(0.44) * area.powf(0.725))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PowerBudgetSpec {
    pub battery: BatterySpec,
    /// Connect loads to BUS and 0, or to the harness endpoint labels.
    /// A named component replaces any KiCad thermal estimate with that refdes.
    pub components: Vec<CircuitComponent>,
    pub board_supply: CircuitNode,
    pub traces: Vec<TraceSpec>,
    /// Fraction of mission spent with all motors under peak load, rest idle.
    pub nominal_duty: f64,
    pub peak_duty: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalLoadCoupling {
    pub name: String,
    pub power_w: f64,
    pub footprint_mm2: Option<f64>,
}
impl ThermalLoadCoupling {
    /// Preserve the user's package and thermal interface model for CHT.
    pub fn heat_source(&self, package: &HeatSource) -> HeatSource {
        HeatSource {
            name: self.name.clone(),
            power_w: self.power_w,
            area_mm2: self.footprint_mm2.unwrap_or(package.area_mm2),
            ..package.clone()
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AmpacityCheck {
    pub name: String,
    pub current_a: f64,
    pub limit_a: f64,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitPowerReport {
    pub peak: MnaSolution,
    pub bus_v: f64,
    pub sag_v: f64,
    pub peak_current_a: f64,
    pub idle_current_a: f64,
    pub nominal_minutes: f64,
    pub peak_minutes: f64,
    /// Useful motor conversion plus power delivered to IC loads / cell power.
    pub efficiency_pct: f64,
    pub thermal_loads: Vec<ThermalLoadCoupling>,
    pub ampacity: Vec<AmpacityCheck>,
    pub diagnostics: Vec<String>,
}

/// Thevenin pack at nominal open-circuit voltage. Each routed conductor appears
/// once, including a return only if one is routed. Capacity is ideal coulomb count.
pub fn analyze_mechatronic_power(
    board: &KicadBoard,
    harness: &HarnessReport,
    spec: &PowerBudgetSpec,
) -> Result<CircuitPowerReport, String> {
    let battery = spec.battery;
    let voc = battery.nominal_v();
    if !positive(battery.capacity_mah)
        || !battery.internal_ohm.is_finite()
        || battery.internal_ohm < 0.
        || !(0.0..=1.).contains(&spec.nominal_duty)
        || !(spec.nominal_duty..=1.).contains(&spec.peak_duty)
    {
        return Err("invalid pack or mission duty".into());
    }
    let mut diagnostics = Vec::new();
    let mut parts = spec.components.clone();
    if parts
        .iter()
        .any(|c| matches!(c, CircuitComponent::VoltageSource { .. }))
    {
        return Err("battery budget requires a single source".into());
    }
    let source = if battery.internal_ohm > 0. {
        parts.push(CircuitComponent::Resistor {
            name: CELL.into(),
            from: CELL.into(),
            to: BUS.into(),
            ohms: battery.internal_ohm,
        });
        CELL
    } else {
        BUS
    };
    parts.push(CircuitComponent::VoltageSource {
        name: PACK.into(),
        from: source.into(),
        to: GROUND.into(),
        volts: voc,
    });
    for wire in &harness.wires {
        let w = &wire.spec;
        parts.push(CircuitComponent::WireSegment {
            name: w.name.clone(),
            from: w.from_label.clone(),
            to: w.to_label.clone(),
            awg: w.awg,
            length_mm: wire.cut_length_mm.into(),
        });
    }
    for site in &board.thermal_sources {
        if parts.iter().any(|p| p.name() == site.refdes) {
            continue;
        }
        if !board
            .components
            .iter()
            .any(|p| p.refdes == site.refdes && p.power_watts.is_some())
        {
            diagnostics.push(format!("#APPROX! estimated IC load {}", site.refdes));
        }
        parts.push(CircuitComponent::ConstantPower {
            name: site.refdes.clone(),
            from: spec.board_supply.clone(),
            to: GROUND.into(),
            watts: site.power_watts.into(),
        });
    }
    let peak = solve_dc_mna(&parts)?;
    let bus_v = peak.node_volts[BUS];
    let peak_current_a = -peak.branches[PACK].current_a;
    if !positive(bus_v) || !positive(peak_current_a) {
        return Err("invalid battery operating point".into());
    }
    let mut losses = 0.;
    let mut thermal_loads = Vec::new();
    let mut ampacity = Vec::new();
    for p in &mut parts {
        let name = p.name().to_owned();
        let branch = &peak.branches[&name];
        let mut heat = branch.heat_w;
        match p {
            CircuitComponent::VoltageSource { .. } => continue,
            CircuitComponent::ConstantPower { .. } => {}
            CircuitComponent::CurrentSource { .. } => {
                heat = branch.current_a * branch.drop_v;
                if heat < 0. {
                    return Err(format!("unexpected power source {name}"));
                }
            }
            CircuitComponent::MotorLoad { amps, .. } => {
                if branch.current_a * branch.drop_v < heat {
                    diagnostics.push(format!("#POWER! insufficient winding voltage for {name}"));
                }
                losses += heat;
                *amps = 0.;
            }
            CircuitComponent::WireSegment { awg, .. } => {
                let g = WireGauge::from_awg(*awg)
                    .ok_or_else(|| format!("#AMPACITY! unknown AWG {awg}"))?;
                ampacity.push(AmpacityCheck {
                    name: name.clone(),
                    current_a: branch.current_a.abs(),
                    limit_a: g.ampacity_a.into(),
                });
                losses += heat;
            }
            _ => losses += heat,
        }
        let footprint_mm2 = board
            .thermal_sources
            .iter()
            .find(|p| p.refdes == name)
            .map(|p| p.footprint_area_mm2.into());
        thermal_loads.push(ThermalLoadCoupling {
            name,
            power_w: heat,
            footprint_mm2,
        });
    }
    if spec.traces.is_empty() && !board.nets.is_empty() {
        diagnostics.push("#APPROX! no board trace dimensions supplied".into());
    }
    for t in &spec.traces {
        if t.net.is_empty() || !board.nets.values().any(|s| s == &t.net) {
            return Err(format!("#REF! unknown board net {}", t.net));
        }
        let b = peak
            .branches
            .get(&t.branch)
            .ok_or_else(|| format!("#REF! missing branch {}", t.branch))?;
        ampacity.push(AmpacityCheck {
            name: t.net.clone(),
            current_a: b.current_a.abs(),
            limit_a: t.ampacity_a()?,
        });
    }
    for c in &ampacity {
        if c.current_a > c.limit_a {
            diagnostics.push(format!(
                "#AMPACITY! {} {:.3} A exceeds {:.3} A",
                c.name, c.current_a, c.limit_a
            ));
        }
    }
    let idle = solve_dc_mna(&parts)?;
    let idle_current_a = -idle.branches[PACK].current_a;
    let runtime = |d: f64| -> Result<f64, String> {
        let amps = d * peak_current_a + (1. - d) * idle_current_a;
        if !positive(amps) {
            return Err("mission has no positive discharge current".into());
        }
        Ok(0.06 * battery.capacity_mah / amps)
    };
    Ok(CircuitPowerReport {
        bus_v,
        sag_v: voc - bus_v,
        peak_current_a,
        idle_current_a,
        nominal_minutes: runtime(spec.nominal_duty)?,
        peak_minutes: runtime(spec.peak_duty)?,
        efficiency_pct: 100. * (1. - losses / (voc * peak_current_a)),
        thermal_loads,
        ampacity,
        diagnostics,
        peak,
    })
}
