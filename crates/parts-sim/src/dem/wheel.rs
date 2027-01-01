//! Bekker pressure on the leading circular arc and an optional flat footprint.
//! Fully plastic rut, no unloading pressure on the trailing arc.
use super::{SINKAGE, nonnegative, positive};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum SoilPreset {
    LunarRegolithSimulant,
    DryQuartzSand,
    LooseClay,
    WetLoam,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Soil {
    /// N/m^(n+1)
    pub k_c: f64,
    /// N/m^(n+2)
    pub k_phi: f64,
    pub n: f64,
    pub cohesion_pa: f64,
    pub friction_deg: f64,
    pub shear_modulus_m: f64,
    pub bulk_density_kg_m3: f64,
}

impl SoilPreset {
    /// Lunar trafficability reference: Carrier (2006), section 1.
    /// Earth pressure and strength: NASA/TM-20250006958 table 1, dry sand,
    /// 55% clayey soil and 51% upland sandy loam. Densities and terrestrial
    /// shear lengths are representative engineering estimates. Calibrate to site.
    pub fn parameters(self) -> Soil {
        let (k_c, k_phi, n, cohesion_pa, friction_deg, shear_modulus_m, bulk_density_kg_m3) =
            match self {
                Self::LunarRegolithSimulant => (1400., 820000., 1., 170., 35., 0.0178, 1600.),
                Self::DryQuartzSand => (990., 1528430., 1.1, 1040., 28., 0.020, 1600.),
                Self::LooseClay => (16030., 1262530., 0.7, 2070., 10., 0.025, 1500.),
                Self::WetLoam => (74600., 2080000., 1.10, 3300., 33.7, 0.015, 1750.),
            };
        Soil {
            k_c,
            k_phi,
            n,
            cohesion_pa,
            friction_deg,
            shear_modulus_m,
            bulk_density_kg_m3,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WheelSpec {
    pub radius_mm: f64,
    pub width_mm: f64,
    /// Already the force at local gravity, per wheel.
    pub load_n: f64,
    pub gravity_m_s2: f64,
    pub slip_ratio: f64,
    /// Additional contact length due to compliance. Zero for a rigid tire.
    pub flat_length_mm: f64,
    /// Empirical increase in deformation at equal pressure at full slip.
    pub slip_sinkage_gain: f64,
    pub soil: Soil,
}
impl Default for WheelSpec {
    fn default() -> Self {
        Self {
            radius_mm: 90.,
            width_mm: 46.,
            load_n: 8.,
            gravity_m_s2: 1.62,
            slip_ratio: 0.45,
            flat_length_mm: 0.,
            slip_sinkage_gain: 0.6,
            soil: SoilPreset::LunarRegolithSimulant.parameters(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WheelReport {
    pub radius_mm: f64,
    pub width_mm: f64,
    pub slip_ratio: f64,
    pub static_sinkage_mm: f64,
    pub sinkage_mm: f64,
    pub sinkage_ratio: f64,
    pub supported_load_n: f64,
    pub compaction_n: f64,
    pub bulldozing_n: f64,
    pub thrust_n: f64,
    pub drawbar_pull_n: f64,
    pub driving_torque_nm: f64,
    pub diagnostics: Vec<String>,
}

#[derive(Default)]
struct Integral {
    load: f64,
    thrust: f64,
    torque: f64,
    compaction: f64,
}

impl WheelSpec {
    fn valid(self) -> bool {
        let s = self.soil;
        positive(&[
            self.radius_mm,
            self.width_mm,
            self.load_n,
            self.gravity_m_s2,
            s.n,
            s.shear_modulus_m,
            s.bulk_density_kg_m3,
            s.k_c + s.k_phi,
        ]) && nonnegative(&[
            self.flat_length_mm,
            self.slip_sinkage_gain,
            s.cohesion_pa,
            s.k_c,
            s.k_phi,
        ]) && (0.0..90.).contains(&s.friction_deg)
            && (0.0..=1.).contains(&self.slip_ratio)
    }

    fn integrate(self, z: f64, slip: Option<f64>) -> Integral {
        let s = self.soil;
        let r = self.radius_mm / 1000.;
        let b = self.width_mm / 1000.;
        let flat = self.flat_length_mm / 1000.;
        let i = slip.unwrap_or_default();
        let k = (s.k_c / b + s.k_phi) / (1. + self.slip_sinkage_gain * i).powf(s.n);
        let friction = s.friction_deg.to_radians().tan();
        let entry = (1. - z / r).clamp(0., 1.).acos();
        let x0 = r * entry.sin();
        let mut out = Integral {
            compaction: b * k * z.powf(s.n + 1.) / (s.n + 1.),
            ..Default::default()
        };
        // Simpson's rule on the true cylinder. Janosi-Hanamoto displacement
        // is surface travel minus forward translation projected onto the tangent.
        const N: usize = 128;
        let step = entry / N as f64;
        for l in 0..=N {
            let theta = step * l as f64;
            let (sin, cos) = theta.sin_cos();
            let depth = (z - r * (1. - cos)).max(0.);
            let pressure = k * depth.powf(s.n);
            let j = (r * (entry - theta) - (1. - i) * (x0 - r * sin)).max(0.);
            let tau = if slip.is_some() {
                (s.cohesion_pa + pressure * friction) * (-(-j / s.shear_modulus_m).exp_m1())
            } else {
                0.
            };
            let weight = if l == 0 || l == N {
                1.
            } else if l % 2 == 0 {
                2.
            } else {
                4.
            };
            let area = b * r * step * weight / 3.;
            out.load += (pressure * cos + tau * sin) * area;
            out.thrust += tau * cos * area;
            out.torque += tau * r * area;
        }
        // Uniform depth under the flexible patch. Integrate the exponential
        // analytically from j(0) to j(0)+i*flat, including the zero-slip limit.
        let p = k * z.powf(s.n);
        out.load += b * flat * p;
        if slip.is_some() && flat > 0. {
            let j0 = r * entry - (1. - i) * x0;
            let t = i * flat / s.shear_modulus_m;
            let factor = if t == 0. { 1. } else { -(-t).exp_m1() / t };
            let shear = b
                * flat
                * (s.cohesion_pa + p * friction)
                * (1. - (-j0 / s.shear_modulus_m).exp() * factor);
            out.thrust += shear;
            out.torque += r * shear;
        }
        out
    }

    fn equilibrium(self, slip: Option<f64>) -> f64 {
        let mut low = 0.;
        let mut high = self.radius_mm / 1000.;
        for _ in 0..48 {
            let z = (low + high) / 2.;
            if self.integrate(z, slip).load < self.load_n {
                low = z
            } else {
                high = z
            }
        }
        high
    }
}

/// Solves vertical force balance twice, once stationary and once driven.
/// When support is exhausted at axle depth the result is explicitly flagged.
pub fn analyze_wheel(w: &WheelSpec) -> Result<WheelReport, &'static str> {
    if !w.valid() {
        return Err("#UNIT!");
    }
    let static_z = w.equilibrium(None);
    let z = w.equilibrium(Some(w.slip_ratio));
    let f = w.integrate(z, Some(w.slip_ratio));
    let s = w.soil;
    // Passive Rankine wedge per unit width, integrated from zero to rut depth.
    let root_kp = (std::f64::consts::FRAC_PI_4 + 0.5 * s.friction_deg.to_radians()).tan();
    let bulldozing_n = w.width_mm / 1000.
        * (0.5 * s.bulk_density_kg_m3 * w.gravity_m_s2 * (root_kp * z).powi(2)
            + 2. * s.cohesion_pa * root_kp * z);
    let drawbar_pull_n = f.thrust - f.compaction - bulldozing_n;
    let sinkage_ratio = z * 1000. / w.radius_mm;
    let mut diagnostics = Vec::new();
    if ![static_z, z, f.load, f.torque, drawbar_pull_n, sinkage_ratio]
        .iter()
        .all(|x| x.is_finite())
    {
        return Err("#UNSTABLE!");
    }
    if sinkage_ratio > 0.2 || drawbar_pull_n <= 0. {
        diagnostics.push(SINKAGE.to_owned())
    }
    if f.load < w.load_n * (1. - 1e-8) {
        diagnostics.push("#OVERLOAD!".to_owned())
    }
    Ok(WheelReport {
        radius_mm: w.radius_mm,
        width_mm: w.width_mm,
        slip_ratio: w.slip_ratio,
        static_sinkage_mm: static_z * 1000.,
        sinkage_mm: z * 1000.,
        sinkage_ratio,
        supported_load_n: f.load,
        compaction_n: f.compaction,
        bulldozing_n,
        thrust_n: f.thrust,
        drawbar_pull_n,
        driving_torque_nm: f.torque,
        diagnostics,
    })
}

pub fn slip_sweep(w: &WheelSpec, slips: &[f64]) -> Result<Vec<WheelReport>, &'static str> {
    slips
        .iter()
        .map(|&slip_ratio| analyze_wheel(&WheelSpec { slip_ratio, ..*w }))
        .collect()
}
