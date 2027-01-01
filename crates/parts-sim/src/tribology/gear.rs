//! AGMA 2001 external spur pair at the pitch point, SI throughout.
//! Supply the governing tooth-root J and adjusted allowable stress numbers
//! (life, temperature, reliability and hardness corrections already applied).
use super::{ContactGeometry, Elastic, HertzSpec, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct GearSpec {
    pub pinion_teeth: u32,
    pub wheel_teeth: u32,
    pub module_m: f64,
    pub face_width_m: f64,
    pub pressure_angle_deg: f64,
    pub tangential_load_n: f64,
    pub solids: [Elastic; 2],
    pub allowable_bending_pa: f64,
    pub allowable_contact_pa: f64,
    pub j: f64,
    pub k_o: f64,
    pub k_v: f64,
    pub k_s: f64,
    pub k_h: f64,
    pub k_b: f64,
}

impl Default for GearSpec {
    fn default() -> Self {
        Self {
            pinion_teeth: 18,
            wheel_teeth: 24,
            module_m: 0.001,
            face_width_m: 0.010,
            pressure_angle_deg: 20.,
            tangential_load_n: 100.,
            solids: [Elastic::STEEL; 2],
            allowable_bending_pa: 350e6,
            allowable_contact_pa: 1500e6,
            j: 0.30,
            k_o: 1.25,
            k_v: 1.1,
            k_s: 1.,
            k_h: 1.15,
            k_b: 1.,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct GearReport {
    pub pitch_diameter_m: f64,
    pub i: f64,
    pub cp_sqrt_pa: f64,
    pub bending_pa: f64,
    pub contact_pa: f64,
    pub s_h: f64,
    pub s_f: f64,
    pub pitting: bool,
    pub hertz_input: HertzSpec,
}

pub fn agma_2001(s: &GearSpec) -> Result<GearReport, &'static str> {
    if s.pinion_teeth < 3
        || s.wheel_teeth < 3
        || !positive(s.pressure_angle_deg)
        || s.pressure_angle_deg >= 90.
        || ![
            s.module_m,
            s.face_width_m,
            s.tangential_load_n,
            s.allowable_bending_pa,
            s.allowable_contact_pa,
            s.j,
            s.k_o,
            s.k_v,
            s.k_s,
            s.k_h,
            s.k_b,
        ]
        .into_iter()
        .all(positive)
    {
        return Err("Invalid spur gear geometry, load, AGMA factors or allowables");
    }
    let (sin, cos) = s.pressure_angle_deg.to_radians().sin_cos();
    let d = s.module_m * f64::from(s.pinion_teeth);
    let ratio = f64::from(s.wheel_teeth) / f64::from(s.pinion_teeth);
    let share = ratio / (1. + ratio);
    let i = sin * cos * share / 2.;
    let cp = (s.solids[0].reduced_modulus(s.solids[1])? / PI).sqrt();
    let wt = s.tangential_load_n * s.k_o * s.k_v * s.k_s * s.k_h;
    let bending_pa = wt * s.k_b / (s.face_width_m * s.module_m * s.j);
    let contact_pa = cp * (wt / (s.face_width_m * d * i)).sqrt();
    let s_h = s.allowable_contact_pa / contact_pa;
    let s_f = s.allowable_bending_pa / bending_pa;
    // Involute curvature radii r sin(phi) in series. This same factored
    // normal line load recovers the AGMA contact stress as Hertz p0.
    let radius_m = 0.5 * d * sin * share;
    let load_n = wt / cos;
    if ![s_h, s_f, load_n, radius_m].into_iter().all(positive) {
        return Err("Unrepresentable gear rating");
    }
    let hertz_input = HertzSpec {
        geometry: ContactGeometry::Line {
            radius_m,
            length_m: s.face_width_m,
        },
        load_n,
        solids: s.solids,
    };
    Ok(GearReport {
        pitch_diameter_m: d,
        i,
        cp_sqrt_pa: cp,
        bending_pa,
        contact_pa,
        s_h,
        s_f,
        pitting: s_h < 1.1,
        hertz_input,
    })
}
