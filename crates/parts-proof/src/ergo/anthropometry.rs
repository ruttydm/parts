//! ANSUR II design cases supplied for this audit. The joint model is a planar
//! engineering approximation, not an ANSUR measurement or a clinical limit.
use super::{DiagnosticCode, ErgoReport, finite};
use parts_geom::{SceneMesh, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HandProfile {
    pub percentile: u8,
    pub length_mm: f32,
    pub breadth_mm: f32,
}

pub const ANSUR_II: [HandProfile; 3] = [
    HandProfile {
        percentile: 5,
        length_mm: 165.,
        breadth_mm: 72.,
    }, // female
    HandProfile {
        percentile: 50,
        length_mm: 184.,
        breadth_mm: 84.,
    }, // neutral
    HandProfile {
        percentile: 95,
        length_mm: 206.,
        breadth_mm: 97.,
    }, // male
];

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub enum DutyCycle {
    #[default]
    Continuous,
    Intermittent,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct GripSpec {
    pub center_mm: Vec3,
    /// If omitted, use the mass and signed-volume centroid of each solid.
    pub mass_g: Option<f32>,
    pub center_of_mass_mm: Option<Vec3>,
    pub duty: DutyCycle,
    pub diameter_mm: f32,
    pub usable_length_mm: f32,
    pub finger_clearance_mm: f32,
    pub gloved: bool,
    /// Smallest clear opening of a recessed button or port.
    pub recess_width_mm: Option<f32>,
    /// Thumb target `[forward, lateral]` relative to the thumb base in the grip plane.
    pub thumb_target_mm: Option<[f32; 2]>,
}

impl Default for GripSpec {
    fn default() -> Self {
        Self {
            center_mm: Vec3::ZERO,
            mass_g: None,
            center_of_mass_mm: None,
            duty: DutyCycle::Continuous,
            diameter_mm: 36.,
            usable_length_mm: 110.,
            finger_clearance_mm: 36.,
            gloved: false,
            recess_width_mm: None,
            thumb_target_mm: None,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HandFit {
    pub hand: HandProfile,
    pub thumb_radius_mm: f32,
    pub thumb_flexion_deg: Option<f32>,
    pub thumb_reachable: bool,
    pub fits: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GripResult {
    pub mass_g: f32,
    pub center_of_mass_mm: Vec3,
    pub moment_arm_mm: f32,
    pub wrist_torque_nm: f32,
    pub limit_nm: f32,
    pub required_clearance_mm: f32,
    pub hands: [HandFit; 3],
}

// Uniform density within each part. Integrate tetrahedra about a nearby
// reference point to avoid cancellation for translated assemblies.
fn center_of_mass(mesh: &SceneMesh) -> Option<Vec3> {
    let mut weighted = Vec3::ZERO;
    let mut total = 0.;
    for p in &mesh.parts {
        if !p.watertight || !p.mass_g.is_finite() || p.mass_g <= 0. {
            return None;
        }
        let origin = p.bounds.center();
        let mut volume = 0_f64;
        let mut moment = [0_f64; 3];
        for t in mesh.indices.as_chunks::<3>().0 {
            if mesh.vertices[t[0] as usize].part_id != p.part_id {
                continue;
            }
            let [a, b, c] = t.map(|i| Vec3::from_array(mesh.vertices[i as usize].pos).sub(origin));
            let v = a.dot(b.cross(c)) as f64;
            volume += v;
            for (m, x) in moment.iter_mut().zip(a.add(b).add(c).to_array()) {
                *m += v * x as f64;
            }
        }
        if volume.abs() < 1e-10 {
            return None;
        }
        let center = origin.add(Vec3::from_array(moment.map(|m| (m / (4. * volume)) as f32)));
        weighted = weighted.add(center.scale(p.mass_g));
        total += p.mass_g;
    }
    (total > 0.).then(|| weighted.scale(total.recip()))
}

fn fit(hand: HandProfile, g: &GripSpec, clearance: f32) -> HandFit {
    // Two links with 55:45 length split, +/-60° opposition and 120° flexion.
    let radius = 0.36 * hand.length_mm;
    let a = 0.55 * radius;
    let b = radius - a;
    let mut flexion = None;
    let thumb_reachable = g.thumb_target_mm.is_none_or(|[x, y]| {
        let cosine = (x * x + y * y - a * a - b * b) / (2. * a * b);
        if !(-0.50001..=1.00001).contains(&cosine) {
            return false;
        }
        flexion = Some(cosine.min(1.).acos().to_degrees());
        y.atan2(x).abs().to_degrees() <= 60.
    });
    let fits = thumb_reachable
        && g.usable_length_mm >= hand.breadth_mm
        && (30.0..=45.0).contains(&g.diameter_mm)
        && g.finger_clearance_mm >= clearance
        && g.recess_width_mm.is_none_or(|w| w >= clearance);
    HandFit {
        hand,
        thumb_radius_mm: radius,
        thumb_flexion_deg: flexion,
        thumb_reachable,
        fits,
    }
}

pub(super) fn evaluate(mesh: &SceneMesh, g: &GripSpec, r: &mut ErgoReport) -> Option<GripResult> {
    let clearance = if g.gloved { 36. } else { 28. };
    let hands = ANSUR_II.map(|h| fit(h, g, clearance));
    if hands.iter().any(|h| !h.fits) {
        let failed: Vec<_> = hands
            .iter()
            .filter(|h| !h.fits)
            .map(|h| h.hand.percentile)
            .collect();
        r.fail(
            DiagnosticCode::ToolAccess,
            "grip",
            "Hand envelope or thumb reach",
            format!(
                "percentiles {failed:?}, Ø{} × {} mm, gap {} mm, recess {:?}, thumb {:?}",
                g.diameter_mm,
                g.usable_length_mm,
                g.finger_clearance_mm,
                g.recess_width_mm,
                g.thumb_target_mm
            ),
            &format!("Ø30–45 mm, length ≥97 mm, openings ≥{clearance} mm, thumb within reach arc"),
        );
    }
    let mass = g
        .mass_g
        .unwrap_or_else(|| mesh.parts.iter().map(|p| p.mass_g).sum());
    let Some(com) = g.center_of_mass_mm.or_else(|| center_of_mass(mesh)) else {
        r.unknown("grip", "supply CoM for missing or non-solid mass geometry");
        return None;
    };
    let delta = com.sub(g.center_mm);
    let arm = delta.x.hypot(delta.y);
    let torque = mass * 9.80665 * arm / 1e6;
    if !(mass > 0.
        && torque.is_finite()
        && finite(delta)
        && g.usable_length_mm.is_finite()
        && g.finger_clearance_mm.is_finite()
        && g.recess_width_mm.is_none_or(f32::is_finite))
    {
        r.unknown("grip", "invalid load or grip dimensions");
        return None;
    }
    let limit = match g.duty {
        DutyCycle::Continuous => 0.85,
        DutyCycle::Intermittent => 1.8,
    };
    if torque > limit {
        r.fail(
            DiagnosticCode::ErgoTorque,
            "grip",
            "Unbalanced one-hand wrist load",
            format!("{torque:.4} N·m at {arm:.2} mm, ΔX {:+.2} mm", delta.x),
            &format!("≤ {limit} N·m"),
        );
    }
    let load = if hands.iter().any(|h| !h.fits) {
        1.
    } else {
        (torque / limit).min(1.)
    };
    for (risk, v) in r.vertex_risk_01.iter_mut().zip(&mesh.vertices) {
        let d = Vec3::from_array(v.pos).sub(g.center_mm).len();
        *risk = load * (1. - d / 110.).max(0.);
    }
    Some(GripResult {
        mass_g: mass,
        center_of_mass_mm: com,
        moment_arm_mm: arm,
        wrist_torque_nm: torque,
        limit_nm: limit,
        required_clearance_mm: clearance,
        hands,
    })
}
