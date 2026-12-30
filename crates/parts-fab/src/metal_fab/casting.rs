//! Chvorinov cooling and modulus feeding screen. Times are seconds.
use super::grid::Grid;
use parts_geom::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub enum CastingAlloy {
    #[default]
    A356,
    GrayIron,
    Cast316L,
    Bronze,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub enum Mold {
    #[default]
    Sand,
    PermanentDie,
}

impl CastingAlloy {
    /// Nominal B in s/mm². Semi-infinite mold heat balance using approximate
    /// alloy volumetric latent heat (MJ/m³), freezing temperature (°C), and
    /// effective mold effusivity (J/m²/K/sqrt(s)). These are starting estimates.
    pub fn mold_constant(self, mold: Mold) -> f64 {
        let (latent, freeze) = match self {
            Self::A356 => (1040., 615.),
            Self::GrayIron => (1500., 1150.),
            Self::Cast316L => (2070., 1400.),
            Self::Bronze => (1710., 1020.),
        };
        let (effusivity, initial) = match mold {
            Mold::Sand => (1100., 25.),
            Mold::PermanentDie => (6500., 200.),
        };
        PI / 4. * (1000_f64 * latent / (effusivity * (freeze - initial))).powi(2)
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct CastingSpec {
    pub alloy: CastingAlloy,
    pub mold: Mold,
    /// Use a measured coupon constant in s/mm² for the actual foundry.
    pub measured_b: Option<f64>,
}

impl CastingSpec {
    /// Fit B at n=2 from one timed coupon cast with this alloy and mold.
    pub fn calibrated(
        mut self,
        volume_mm3: f64,
        area_mm2: f64,
        freeze_s: f64,
    ) -> Result<Self, &'static str> {
        let b = freeze_s / (volume_mm3 / area_mm2).powi(2);
        if ![volume_mm3, area_mm2, freeze_s, b]
            .into_iter()
            .all(|v| v > 0. && v.is_finite())
        {
            return Err("invalid coupon volume, area or freeze time");
        }
        self.measured_b = Some(b);
        Ok(self)
    }

    pub fn mold_constant(self) -> f64 {
        self.measured_b
            .unwrap_or_else(|| self.alloy.mold_constant(self.mold))
    }
}

/// B has units s/mm^n. Use n=2 for the preset mold constants.
pub fn chvorinov_seconds(volume_mm3: f64, area_mm2: f64, b: f64, n: f64) -> f64 {
    b * (volume_mm3 / area_mm2).powf(n)
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Section {
    Sphere,
    Cylinder,
    Plate,
}

impl Section {
    pub fn modulus_mm(self, inscribed_radius_mm: f64) -> f64 {
        inscribed_radius_mm
            / match self {
                Self::Sphere => 3.,
                Self::Cylinder => 2.,
                Self::Plate => 1.,
            }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Riser {
    pub base_mm: Vec3,
    pub diameter_mm: f64,
    pub height_mm: f64,
    pub modulus_mm: f64,
    pub volume_mm3: f64,
    pub freeze_s: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Hotspot {
    pub center_mm: Vec3,
    pub radius_mm: f64,
    pub section: Section,
    pub modulus_mm: f64,
    pub freeze_s: f64,
    pub riser: Riser,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CastingReport {
    pub mold_constant: f64,
    pub volume_mm3: f64,
    pub cooling_area_mm2: f64,
    pub modulus_mm: f64,
    pub freeze_s: f64,
    pub hotspots: Vec<Hotspot>,
    /// Net casting / (casting + feeders), excluding sprues and runners.
    pub yield_percent: f64,
}

pub(super) fn analyze(grid: &Grid, distance: &[f32], spec: CastingSpec) -> CastingReport {
    let b = spec.mold_constant();
    let step = grid.step as f64;
    let mut cells = 0usize;
    let mut faces = 0usize;
    for (i, &solid) in grid.solid.iter().enumerate() {
        if solid {
            cells += 1;
            faces += grid.neighbors(i).filter(|&j| !grid.solid[j]).count();
        }
    }
    let volume_mm3 = cells as f64 * step.powi(3);
    let cooling_area_mm2 = faces as f64 * step.powi(2);
    let modulus_mm = volume_mm3 / cooling_area_mm2;
    let mut hotspots = Vec::new();
    let mut seen = vec![false; distance.len()];
    let mut plateau = Vec::new();
    // Reject shallow layers before tracking connected regional maxima.
    for (seed, &d) in distance.iter().enumerate() {
        if seen[seed] || d as f64 + step * 0.5 <= 1.2 * modulus_mm {
            continue;
        }
        plateau.clear();
        plateau.push(seed);
        seen[seed] = true;
        let mut higher = false;
        let mut lo = grid.point(seed);
        let mut hi = lo;
        let mut k = 0;
        while k < plateau.len() {
            let i = plateau[k];
            let p = grid.point(i);
            lo = lo.min(p);
            hi = hi.max(p);
            for j in grid.neighbors(i) {
                higher |= distance[j] > d;
                if !seen[j] && distance[j] == d {
                    seen[j] = true;
                    plateau.push(j);
                }
            }
            k += 1;
        }
        if higher {
            continue;
        }
        // A medial point, line or sheet approximates a sphere, cylinder or
        // plate. A two-cell maximum straddles the actual section midplane.
        let mut span = hi.sub(lo).to_array();
        span.sort_by(f32::total_cmp);
        let radius_mm = d as f64
            + if span[0] > grid.step * 0.5 {
                step * 0.5
            } else {
                0.
            };
        let section = if span[1] as f64 > radius_mm.max(step * 1.1) {
            Section::Plate
        } else if span[2] as f64 > radius_mm.max(step * 1.1) {
            Section::Cylinder
        } else {
            Section::Sphere
        };
        let local = section.modulus_mm(radius_mm);
        if local <= 1.2 * modulus_mm {
            continue;
        }
        let mid = lo.add(hi).scale(0.5);
        let idx = *plateau
            .iter()
            .min_by(|&&i, &&j| {
                let norm = |k| grid.point(k).sub(mid).len_sq();
                norm(i).total_cmp(&norm(j))
            })
            .unwrap();
        let center_mm = grid.point(idx);
        let mut top = idx;
        let z = grid.strides()[2];
        while grid.solid[top + z] {
            top += z;
        }
        let m = 1.2 * local;
        let diameter_mm = 6. * m;
        let riser = Riser {
            base_mm: grid.point(top).add(Vec3::Z.scale(grid.step * 0.5)),
            diameter_mm,
            height_mm: diameter_mm,
            modulus_mm: m,
            volume_mm3: PI * diameter_mm.powi(3) / 4.,
            freeze_s: b * m * m,
        };
        hotspots.push(Hotspot {
            center_mm,
            radius_mm,
            section,
            modulus_mm: local,
            freeze_s: b * local * local,
            riser,
        });
    }
    let feeders = hotspots.iter().map(|h| h.riser.volume_mm3).sum::<f64>();
    CastingReport {
        mold_constant: b,
        volume_mm3,
        cooling_area_mm2,
        modulus_mm,
        freeze_s: chvorinov_seconds(volume_mm3, cooling_area_mm2, b, 2.),
        hotspots,
        yield_percent: 100. * volume_mm3 / (volume_mm3 + feeders),
    }
}
