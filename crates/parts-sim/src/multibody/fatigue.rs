#![forbid(unsafe_code)]
use parts_geom::{HarnessReport, WireGauge};
use serde::{Deserialize, Serialize};

/// Fully reversed bending at a moving joint. Supply calibrated copper
/// ductility coefficient and exponent for the strand temper and construction.
/// This is a plastic-strain screening model, without a high-cycle elastic term.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HarnessFlexSpec {
    pub wire: String,
    pub joint: String,
    pub cycles: u64,
    /// Radius of one strand. None models a solid AWG conductor.
    pub strand_radius_mm: Option<f64>,
    /// Minimum dynamic radius over the joint sweep. The tighter of this and
    /// the static routed radius governs.
    pub sweep_radius_mm: f64,
    pub ductility_coefficient: f64,
    pub ductility_exponent: f64,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HarnessFlexFatigueReport {
    pub wire: String,
    pub joint: String,
    pub cycles: u64,
    pub bend_radius_mm: f64,
    pub strain_amplitude: f64,
    pub cycles_to_failure: f64,
    pub damage_fraction: f64,
    pub diagnostic: Option<String>,
}
pub fn analyze_harness_flex_fatigue(
    harness: &HarnessReport,
    spec: &HarnessFlexSpec,
) -> Result<HarnessFlexFatigueReport, String> {
    let mut wires = harness.wires.iter().filter(|w| w.spec.name == spec.wire);
    let wire = wires
        .next()
        .ok_or_else(|| format!("#REF! missing wire {}", spec.wire))?;
    if wires.next().is_some() || spec.joint.trim().is_empty() {
        return Err("#REF! ambiguous wire or missing joint".into());
    }
    let gauge = WireGauge::from_awg(wire.spec.awg).ok_or("#REF! unknown conductor gauge")?;
    let solid = f64::from(gauge.conductor_diameter_mm) / 2.;
    let r = spec.strand_radius_mm.unwrap_or(solid);
    let routed = f64::from(wire.min_achieved_bend_radius_mm);
    if ![
        r,
        routed,
        spec.sweep_radius_mm,
        spec.ductility_coefficient,
        -spec.ductility_exponent,
    ]
    .into_iter()
    .all(|v| v > 0. && v.is_finite())
        || r > solid
        || spec.cycles == 0
    {
        return Err("invalid wire geometry, cycles or copper calibration".into());
    }
    let bend_radius_mm = routed.min(spec.sweep_radius_mm);
    let strain_amplitude = r / bend_radius_mm;
    // ε_a = ε'_f (2 N_f)^c. One cycle comprises two reversals.
    let cycles_to_failure =
        0.5 * (strain_amplitude / spec.ductility_coefficient).powf(1. / spec.ductility_exponent);
    let damage_fraction = spec.cycles as f64 / cycles_to_failure;
    if !cycles_to_failure.is_finite() || !damage_fraction.is_finite() {
        return Err("fatigue life outside model range".into());
    }
    let diagnostic = (damage_fraction >= 1.).then(|| {
        format!(
            "#FATIGUE! {} at {}: predicted strand failure after {:.1} cycles",
            spec.wire, spec.joint, cycles_to_failure
        )
    });
    Ok(HarnessFlexFatigueReport {
        wire: spec.wire.clone(),
        joint: spec.joint.clone(),
        cycles: spec.cycles,
        bend_radius_mm,
        strain_amplitude,
        cycles_to_failure,
        damage_fraction,
        diagnostic,
    })
}
