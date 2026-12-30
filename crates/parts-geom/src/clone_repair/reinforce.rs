//! Nominal elastic bending estimates for a specified load, not material allowables.
//! A hub boss changes the section at the shaft, never the tooth root.
//! No credit for fillets, stress concentrations, fatigue or layer adhesion.
use super::{CloneRepairReport, CloneRepairSpec, Fracture, GearDimensions, PartKind, finish};
use crate::{BoreSpec, add_bore, add_boss, advanced_ops::involute_gear_2d, extrude};

#[derive(Clone, Debug)]
pub struct Reinforcement {
    /// Bending at the bracket neck, or the gear web at the hub.
    pub baseline_stress_mpa: f32,
    pub reinforced_stress_mpa: f32,
    /// Relative SF change at this section with the same load and allowable.
    pub sf_gain_pct: f32,
    /// Lewis tooth bending estimate. A hub boss gives no improvement here.
    pub tooth_root_stress_mpa: Option<f32>,
    pub hub_boss_h: f32,
    pub hub_wall_mm: f32,
    pub neck_before_mm: f32,
    pub neck_after_mm: f32,
}

impl Reinforcement {
    /// Equal force and lever arm. For a rectangular section S = b*t²/6.
    pub(super) fn bending(moment: f32, b: f32, before: f32, after: f32) -> Self {
        let baseline = 6. * moment / (b * before * before);
        let reinforced = 6. * moment / (b * after * after);
        Self {
            baseline_stress_mpa: baseline,
            reinforced_stress_mpa: reinforced,
            sf_gain_pct: 100. * ((after / before).powi(2) - 1.),
            tooth_root_stress_mpa: None,
            hub_boss_h: 0.,
            hub_wall_mm: 0.,
            neck_before_mm: before,
            neck_after_mm: after,
        }
    }
}

pub(super) fn gear(
    g: GearDimensions,
    fracture: Fracture,
    spec: &CloneRepairSpec,
) -> Result<CloneRepairReport, String> {
    let h = g.face_width_mm;
    let bore = g.bore_diameter_mm;
    let wall = (2. * g.module_mm).min((g.root_diameter_mm - bore) * 0.35);
    let extra = if spec.reinforce { 0.2 * h } else { 0. };
    // Equivalent diametral strip under a transverse rim load.
    let mut reinforcement = Reinforcement::bending(
        spec.load_n * (g.pitch_diameter_mm - bore) * 0.5,
        2. * wall,
        h,
        h + extra,
    );
    let lewis = 0.484 - 2.87 / g.teeth as f32;
    reinforcement.tooth_root_stress_mpa = Some(spec.load_n / (h * g.module_mm * lewis));
    let profile = involute_gear_2d(g.teeth, g.module_mm, 20., 0.);
    let mut solid = extrude(&profile, h, "replacement")?;
    let mut body = format!(
        "    extrude(gear({}, {} mm), {h} mm)\n",
        g.teeth, g.module_mm
    );
    if spec.reinforce {
        let outer = bore + 2. * wall;
        reinforcement.hub_wall_mm = wall;
        reinforcement.hub_boss_h = extra;
        solid = add_boss(&solid, "hub", [0.; 2], outer, 0., extra)?;
        body.push_str(&format!("    hub = boss(od: {outer} mm, h: {extra} mm)\n"));
    }
    solid = add_bore(&solid, BoreSpec::through("shaft", [0.; 2], bore))?;
    body.push_str(&format!(
        "    shaft = bore({bore} mm, at: (0 mm, 0 mm), depth: through)\n"
    ));
    let (mesh, parts_source) = finish(solid, body)?;
    Ok(CloneRepairReport {
        part_kind: PartKind::SpurGear,
        thickness_mm: h,
        gear: Some(g),
        bracket: None,
        fracture,
        reinforcement,
        mesh,
        parts_source,
    })
}
