//! Air-gap stress quadrature and a thin-gap PM machine model.
use super::MU_0;
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct StressPatch {
    pub normal_t: f64,
    pub tangent_t: f64,
    pub area_m2: f64,
}

/// Sum radial Maxwell shear about the rotor axis. Tangent points in
/// increasing azimuth, and the normal points out of the rotor.
pub fn maxwell_torque_nm(radius_m: f64, contour: &[StressPatch]) -> f64 {
    radius_m
        * contour
            .iter()
            .map(|p| p.normal_t * p.tangent_t * p.area_m2)
            .sum::<f64>()
        / MU_0
}

/// Net normal force across a planar air cut through a keeper/solenoid.
/// Include return-face contributions by reversing their signed area.
pub fn keeper_force_n(patches: &[StressPatch]) -> f64 {
    patches
        .iter()
        .map(|p| (p.normal_t.powi(2) - p.tangent_t.powi(2)) * p.area_m2)
        .sum::<f64>()
        / (2. * MU_0)
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PmRotor {
    pub radius_m: f64,
    pub length_m: f64,
    pub gap_m: f64,
    pub pole_pairs: usize,
    pub slots: usize,
    /// Fractional modulation of the effective gap, in [0,1).
    pub slot_depth: f64,
    /// Excitation scales in tesla, referred to the unslotted gap.
    pub magnet_t: f64,
    pub stator_t: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RotorLoad {
    pub torque_nm: f64,
    pub cogging_nm: f64,
    /// Mechanical potential at fixed excitation (negative magnetic coenergy).
    pub potential_j: f64,
}

impl PmRotor {
    /// Thin-gap scalar potential. The rounded alternating PM poles have
    /// harmonics which interact with the slotted permeance. Br follows the
    /// potential drop across the gap, Bθ the rotor surface gradient.
    /// Sample densely enough to resolve both the slots and pole edges.
    pub fn load(self, angle_rad: f64, samples: usize) -> Result<RotorLoad, &'static str> {
        if !(self.radius_m > self.gap_m
            && self.gap_m > 0.
            && self.length_m > 0.
            && self.pole_pairs > 0
            && (0.0..1.0).contains(&self.slot_depth)
            && samples / 16 >= self.slots.max(self.pole_pairs))
            || ![
                self.radius_m,
                self.length_m,
                self.magnet_t,
                self.stator_t,
                angle_rad,
            ]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err("invalid rotor dimensions, excitation or quadrature");
        }
        let p = self.pole_pairs as f64;
        let area_m2 = self.radius_m * self.length_m * TAU / samples as f64;
        let mut loaded = Vec::with_capacity(samples);
        let mut open = Vec::with_capacity(samples);
        let mut potential_j = 0.;
        for i in 0..samples {
            let a = TAU * i as f64 / samples as f64;
            let (sin, cos) = (p * (a - angle_rad)).sin_cos();
            let shape = (2. * cos).tanh();
            let pm = self.magnet_t * shape;
            let tangent_t =
                self.gap_m / self.radius_m * self.magnet_t * 2. * p * sin * (1. - shape * shape);
            let gap = if self.slots == 0 {
                self.gap_m
            } else {
                self.gap_m * (1. - self.slot_depth * (a * self.slots as f64).cos())
            };
            let normal_t = (pm + self.stator_t * (p * a).cos()) * self.gap_m / gap;
            potential_j -= area_m2 * gap * normal_t.powi(2) / (2. * MU_0);
            loaded.push(StressPatch {
                normal_t,
                tangent_t,
                area_m2,
            });
            open.push(StressPatch {
                normal_t: pm * self.gap_m / gap,
                tangent_t,
                area_m2,
            });
        }
        Ok(RotorLoad {
            torque_nm: maxwell_torque_nm(self.radius_m, &loaded),
            cogging_nm: maxwell_torque_nm(self.radius_m, &open),
            potential_j,
        })
    }
}
