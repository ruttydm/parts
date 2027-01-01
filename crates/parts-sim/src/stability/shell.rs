//! Simply supported Kirchhoff plates and Donnell cylinders, uniform axial
//! membrane compression. The Navier basis diagonalizes these energy forms.
use super::{BucklingMatrices, StabilityDiagnostic, check_load, eigen::MAX_DOF, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum PanelGeometry {
    Plate { width_mm: f64 },
    Cylinder { radius_mm: f64 },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct PanelSpec {
    pub geometry: PanelGeometry,
    pub length_mm: f64,
    pub thickness_mm: f64,
    pub e_mpa: f64,
    pub poisson: f64,
    /// Total axial force over width or circumference.
    pub compression_n: f64,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ShellSpec {
    pub radius_mm: f64,
    pub thickness_mm: f64,
    pub e_mpa: f64,
    pub poisson: f64,
    pub compression_n: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ShellReport {
    pub classical_stress_mpa: f64,
    pub knockdown: f64,
    pub adjusted_stress_mpa: f64,
    pub adjusted_load_n: f64,
    pub load_factor: f64,
    pub diagnostics: Vec<StabilityDiagnostic>,
}

fn validate(e: f64, nu: f64, t: f64, p: f64) -> Result<(), &'static str> {
    if !positive(&[e, t, p]) || !(nu > -1. && nu < 0.5) {
        return Err("Invalid isotropic material, thickness or compression");
    }
    Ok(())
}

impl PanelSpec {
    /// L²-normalized sin(mπx/L) times sin(nπy/b) or cos(nθ).
    /// Index (m-1)*transverse_terms+j gives n=j+1 for plates and n=j
    /// for shells. Sine/cosine circumferential partners are degenerate.
    pub fn assemble(
        &self,
        axial_terms: usize,
        transverse_terms: usize,
    ) -> Result<BucklingMatrices, &'static str> {
        let n = axial_terms.saturating_mul(transverse_terms);
        let t = self.thickness_mm;
        validate(self.e_mpa, self.poisson, t, self.compression_n)?;
        let (width, curvature) = match self.geometry {
            PanelGeometry::Plate { width_mm } => (width_mm, 0.),
            PanelGeometry::Cylinder { radius_mm } => (TAU * radius_mm, 1. / radius_mm),
        };
        if !positive(&[width, self.length_mm]) || !(1..=MAX_DOF).contains(&n) {
            return Err("Invalid geometry or spectral size (1 to 384 terms)");
        }
        let d = self.e_mpa * t.powi(3) / (12. * (1. - self.poisson.powi(2)));
        let mut elastic = vec![vec![0.; n]; n];
        let mut geometric = elastic.clone();
        for i in 0..n {
            let a = PI * (i / transverse_terms + 1) as f64 / self.length_mm;
            let j = i % transverse_terms;
            let b = if curvature == 0. {
                PI * (j + 1) as f64 / width
            } else {
                j as f64 * curvature
            };
            let q2 = a * a + b * b;
            // Eliminate the in-plane Airy stress function by compatibility.
            elastic[i][i] = d * q2 * q2 + self.e_mpa * t * (curvature * a * a / q2).powi(2);
            geometric[i][i] = -self.compression_n / width * a * a;
        }
        Ok(BucklingMatrices {
            elastic,
            geometric,
            free_dofs: (0..n).collect(),
        })
    }
}

impl ShellSpec {
    /// Classical continuous-wave minimum and SP-8007 axial knockdown for
    /// unstiffened isotropic shells. No end restraint or plasticity correction.
    pub fn solve(&self) -> Result<ShellReport, &'static str> {
        let t = self.thickness_mm;
        validate(self.e_mpa, self.poisson, t, self.compression_n)?;
        let ratio = self.radius_mm / t;
        if !positive(&[ratio]) || ratio < 10. {
            return Err("Expected thin shell R/t >= 10");
        }
        let classical_stress_mpa = self.e_mpa / (3. * (1. - self.poisson.powi(2))).sqrt() / ratio;
        let knockdown = 1. - 0.901 * (1. - (-ratio.sqrt() / 16.).exp());
        let adjusted_stress_mpa = classical_stress_mpa * knockdown;
        let adjusted_load_n = TAU * self.radius_mm * t * adjusted_stress_mpa;
        let load_factor = adjusted_load_n / self.compression_n;
        if !positive(&[adjusted_load_n, load_factor]) {
            return Err("Non-finite shell capacity");
        }
        let mut diagnostics = check_load(load_factor);
        if ratio > 1500. {
            diagnostics.push(StabilityDiagnostic::new(
                "#APPROX!",
                "SP-8007 curve extrapolated above R/t = 1500",
            ));
        }
        Ok(ShellReport {
            classical_stress_mpa,
            knockdown,
            adjusted_stress_mpa,
            adjusted_load_n,
            load_factor,
            diagnostics,
        })
    }
}
