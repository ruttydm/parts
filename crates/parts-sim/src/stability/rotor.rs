//! Isotropic, overhung rigid disk on a massless Euler–Bernoulli shaft.
//! The root has a guided elastic support. Damping acts at the disk station.
//! Campbell frequencies and critical speeds are undamped. The synchronous
//! orbit uses the full damped dynamic stiffness, including disk precession.
use super::{StabilityDiagnostic, WHIRL, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub enum BalanceGrade {
    #[default]
    #[serde(rename = "G2.5")]
    G2_5,
    #[serde(rename = "G1.0")]
    G1_0,
    #[serde(rename = "G6.3")]
    G6_3,
}

impl BalanceGrade {
    /// ISO 1940-1 specific residual unbalance. Hold this eccentricity
    /// constant through a sweep, using the rated service speed.
    pub fn eccentricity_mm(self, rated_rpm: f64) -> Result<f64, &'static str> {
        let grade = match self {
            Self::G1_0 => 1.,
            Self::G2_5 => 2.5,
            Self::G6_3 => 6.3,
        };
        let e = grade / (rated_rpm * TAU / 60.);
        if !positive(&[e]) {
            return Err("Expected positive finite service speed");
        }
        Ok(e)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RotorSpec {
    pub shaft_length_mm: f64,
    pub shaft_diameter_mm: f64,
    pub e_mpa: f64,
    pub bearing_stiffness_n_m: f64,
    pub damping_ns_m: f64,
    pub disk_mass_kg: f64,
    pub diametral_inertia_kg_m2: f64,
    pub polar_inertia_kg_m2: f64,
    pub grade: BalanceGrade,
    pub rated_rpm: f64,
}

impl Default for RotorSpec {
    fn default() -> Self {
        Self {
            shaft_length_mm: 200.,
            shaft_diameter_mm: 16.,
            e_mpa: 210000.,
            bearing_stiffness_n_m: 1e7,
            damping_ns_m: 8.,
            disk_mass_kg: 2.,
            diametral_inertia_kg_m2: 0.005,
            polar_inertia_kg_m2: 0.009,
            grade: BalanceGrade::G2_5,
            rated_rpm: 6000.,
        }
    }
}

type Matrix4 = [[f64; 4]; 4];

/// Coordinates [x, y, dx/dz, dy/dz], in m and rad. G multiplies Ω in rad/s.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RotorMatrices {
    pub mass: Matrix4,
    pub gyro: Matrix4,
    pub damping: Matrix4,
    pub stiffness: Matrix4,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct CampbellPoint {
    pub rpm: f64,
    pub forward_whirl_hz: f64,
    pub backward_whirl_hz: f64,
    pub excitation_1x_hz: f64,
    pub amplitude_mm: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RotorReport {
    pub campbell: Vec<CampbellPoint>,
    pub critical_speeds_rpm: Vec<f64>,
    /// Minimum |operating - critical| / critical.
    pub separation_margin: f64,
    pub operating: CampbellPoint,
    pub diagnostics: Vec<StabilityDiagnostic>,
}

impl RotorSpec {
    pub fn assemble(&self) -> Result<RotorMatrices, &'static str> {
        let l = self.shaft_length_mm * 1e-3;
        let d = self.shaft_diameter_mm * 1e-3;
        let ip = self.polar_inertia_kg_m2;
        if !positive(&[
            l,
            d,
            self.e_mpa,
            self.bearing_stiffness_n_m,
            self.damping_ns_m,
            self.disk_mass_kg,
            self.diametral_inertia_kg_m2,
        ]) || !ip.is_finite()
            || ip < 0.
        {
            return Err("Invalid shaft, bearing or disk parameters");
        }
        let ei = self.e_mpa * 1e6 * TAU * d.powi(4) / 128.;
        // Invert the cantilever tip compliance plus root translation.
        let a = l.powi(3) / (3. * ei) + 1. / self.bearing_stiffness_n_m;
        let b = l * l / (2. * ei);
        let c = l / ei;
        let det = a * c - b * b;
        if !positive(&[a / det, b / det, c / det]) {
            return Err("Singular rotor support");
        }
        let mut mass = [[0.; 4]; 4];
        let mut gyro = mass;
        let mut stiffness = mass;
        let mut damping = mass;
        for i in 0..2 {
            mass[i][i] = self.disk_mass_kg;
            mass[i + 2][i + 2] = self.diametral_inertia_kg_m2;
            damping[i][i] = self.damping_ns_m;
            stiffness[i][i] = c / det;
            stiffness[i][i + 2] = -b / det;
            stiffness[i + 2][i] = -b / det;
            stiffness[i + 2][i + 2] = a / det;
        }
        gyro[2][3] = ip;
        gyro[3][2] = -ip;
        Ok(RotorMatrices {
            mass,
            gyro,
            damping,
            stiffness,
        })
    }

    pub fn sweep(
        &self,
        speeds_rpm: &[f64],
        operating_rpm: f64,
    ) -> Result<RotorReport, &'static str> {
        let matrices = self.assemble()?;
        let e = self.grade.eccentricity_mm(self.rated_rpm)?;
        let critical_speeds_rpm = matrices.critical_speeds()?;
        let operating = matrices.point(operating_rpm, e)?;
        let separation_margin = critical_speeds_rpm
            .iter()
            .map(|w| (operating_rpm - w).abs() / w)
            .fold(f64::INFINITY, f64::min);
        if !separation_margin.is_finite() {
            return Err("Invalid critical speed separation");
        }
        let mut diagnostics = Vec::new();
        if separation_margin < 0.15 {
            diagnostics.push(StabilityDiagnostic::new(
                WHIRL,
                format!(
                    "Operating at {operating_rpm:.1} rpm, {:.2}% from synchronous critical",
                    separation_margin * 100.
                ),
            ));
        }
        let campbell = speeds_rpm
            .iter()
            .map(|&rpm| matrices.point(rpm, e))
            .collect::<Result<_, _>>()?;
        Ok(RotorReport {
            campbell,
            critical_speeds_rpm,
            separation_margin,
            operating,
            diagnostics,
        })
    }
}

impl RotorMatrices {
    // Circular polarization reduces the 4-DOF quadratic pencil to a real
    // 2×2 system. K/ω - ωM ± Ω diag(0,Ip) decreases strictly with ω,
    // so the first loss of positive definiteness brackets the lower branch.
    fn whirl(&self, spin: f64) -> f64 {
        let k = &self.stiffness;
        let mut lo = 0.;
        let mut hi = (k[0][0] / self.mass[0][0]).sqrt();
        for _ in 0..72 {
            let w = 0.5 * (lo + hi);
            let x = k[0][0] - self.mass[0][0] * w * w;
            let y = k[2][2] - self.mass[2][2] * w * w + self.gyro[2][3] * spin * w;
            if x > 0. && x * y > k[0][2].powi(2) {
                lo = w;
            } else {
                hi = w;
            }
        }
        (lo + hi) * 0.5
    }

    // At 1×, det(K - Ω² diag(m,Id-Ip)) = 0. The reciprocal form
    // avoids cancellation and covers Ip=Id (only one finite crossing).
    fn critical_speeds(&self) -> Result<Vec<f64>, &'static str> {
        let k = &self.stiffness;
        let m = self.mass[0][0];
        let j = self.mass[2][2] - self.gyro[2][3];
        let a = m * j;
        let b = k[0][0] * j + k[2][2] * m;
        let c = k[0][0] * k[2][2] - k[0][2].powi(2);
        let root = (b * b - 4. * a * c).sqrt();
        let q = 0.5 * (b + root.copysign(b));
        let mut speeds = vec![];
        for squared in [c / q, if a == 0. { 0. } else { q / a }] {
            if squared > 0. {
                speeds.push(squared.sqrt() * (60. / TAU));
            }
        }
        if speeds.is_empty() || !positive(&speeds) {
            return Err("Unresolved critical speed");
        }
        speeds.sort_by(f64::total_cmp);
        Ok(speeds)
    }

    fn point(&self, rpm: f64, e_mm: f64) -> Result<CampbellPoint, &'static str> {
        if !rpm.is_finite() || rpm < 0. {
            return Err("Invalid spin speed");
        }
        let spin = rpm * TAU / 60.;
        let w2 = spin * spin;
        let k = &self.stiffness;
        let m = self.mass[0][0];
        let x = k[0][0] - m * w2;
        let y = k[2][2] - (self.mass[2][2] - self.gyro[2][3]) * w2;
        // |D⁻¹₁₁ m e Ω²|, with iΩC on the translational diagonal.
        let amplitude_mm = m * e_mm * w2 * y.abs()
            / (x * y - k[0][2].powi(2)).hypot(spin * self.damping[0][0] * y);
        let forward_whirl_hz = self.whirl(spin) / TAU;
        let backward_whirl_hz = self.whirl(-spin) / TAU;
        if !amplitude_mm.is_finite() || !positive(&[forward_whirl_hz, backward_whirl_hz]) {
            return Err("Non-finite rotor response");
        }
        Ok(CampbellPoint {
            rpm,
            forward_whirl_hz,
            backward_whirl_hz,
            excitation_1x_hz: rpm / 60.,
            amplitude_mm,
        })
    }
}
