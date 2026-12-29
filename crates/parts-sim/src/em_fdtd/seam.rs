//! Thin-screen capacitive slot approximation. The across-slot degree of
//! freedom is a *voltage* distributed over the corresponding Yee edge.
//! A shunt conductance and an optional bond inductance load each segment.
use super::{EPS_0, Material, Point, YeeGrid};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SlotSeam {
    /// First transverse edge on an existing, grid-aligned PEC sheet.
    pub start: Point,
    pub along: usize,
    pub across: usize,
    pub segments: usize,
    pub width_m: f64,
    /// Lip thickness for the parallel plate part of the slot capacitance.
    pub wall_m: f64,
    /// Parallel contact conductance per segment (S).
    pub contact_s: f64,
    /// Optional parallel bond inductance per segment (H).
    pub bridge_h: Option<f64>,
}

#[derive(Clone)]
pub(super) struct Bridge {
    pub index: usize,
    pub axis: usize,
    pub old: f64,
    current: f64,
    inductance: f64,
    area: f64,
    length: f64,
}
impl Bridge {
    // Trapezoidal L di/dt = V, coupled implicitly to Ampere's law.
    pub fn advance(&mut self, free: &mut f64, scale: f64, dt: f64) {
        let factor = 0.25 * dt * self.length / self.inductance;
        let beta = scale / self.area;
        *free = (*free - beta * (self.current + factor * self.old)) / (1. + beta * factor);
        self.current += 2. * factor * (self.old + *free);
    }
}

impl YeeGrid {
    /// Capacitive thin-slot formalism with a quasi-static fringing estimate.
    /// The grid resolves propagation along the seam. For widths >= one cell
    /// the opening is rasterized to the nearest whole number of cells.
    pub fn open_seam(&mut self, seam: SlotSeam) -> Result<(), String> {
        let SlotSeam {
            start,
            along: a,
            across: b,
            segments,
            width_m,
            wall_m,
            contact_s,
            bridge_h,
        } = seam;
        if a >= 3
            || b >= 3
            || a == b
            || segments == 0
            || !width_m.is_finite()
            || width_m <= 0.
            || !(wall_m.is_finite() && wall_m >= 0. && contact_s.is_finite() && contact_s >= 0.)
            || bridge_h.is_some_and(|l| !l.is_finite() || l <= 0.)
        {
            return Err("#REF! Invalid seam".into());
        }
        let n = 3 - a - b;
        let rows = (width_m / self.dx[b]).round().max(1.) as usize;
        if (0..3).any(|k| start[k] == 0 || start[k] >= self.cells[k])
            || segments >= self.cells[a] - start[a]
            || rows >= self.cells[b] - start[b]
        {
            return Err("#REF! Seam outside grid".into());
        }
        // Validate the entire cut before mutating any edge. A second cut on
        // the same edges would otherwise install duplicate shunt loads.
        for u in 0..segments {
            for v in 0..rows {
                let mut p = start;
                p[a] += u;
                p[b] += v;
                if !self.is_pec(p, b) {
                    return Err("#REF! Seam must lie on a continuous PEC sheet".into());
                }
            }
        }
        let area = self.dx[a] * self.dx[n];
        let length = self.dx[b];
        let fringe = 2. / PI * (length / width_m).max(1.).ln();
        let extra_c = EPS_0 * self.dx[a] * (fringe + wall_m / width_m);
        let medium = Material::Medium {
            eps_r: 1. + extra_c * length * rows as f64 / (EPS_0 * area),
            sigma_s_m: contact_s * length * rows as f64 / area,
        };
        for u in 0..segments {
            for v in 0..rows {
                let mut p = start;
                p[a] += u;
                p[b] += v;
                self.set_edge(p, b, medium);
                if v > 0 && u + 1 < segments {
                    self.set_edge(p, a, Material::AIR);
                }
                if let Some(l) = bridge_h {
                    self.bridges.push(Bridge {
                        index: self.index(p),
                        axis: b,
                        old: 0.,
                        current: 0.,
                        inductance: l / rows as f64,
                        area,
                        length,
                    });
                }
            }
        }
        Ok(())
    }
}
