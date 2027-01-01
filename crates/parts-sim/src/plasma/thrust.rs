//! Singly ionized, parallel beam. Pressures and all geometric inputs in SI.
use super::{AMU, E_CHARGE, KB, SPUTTER_LIFE, positive, solve_diode};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Ion {
    Xe,
    Kr,
    Ar,
}
impl Ion {
    fn properties(self) -> (f64, f64) {
        match self {
            Self::Xe => (54., 131.293),
            Self::Kr => (36., 83.798),
            Self::Ar => (18., 39.948),
        }
    }
    pub fn mass_kg(self) -> f64 {
        self.properties().1 * AMU
    }
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum GridMaterial {
    Molybdenum,
    PyrolyticCarbon,
}
impl GridMaterial {
    // Atomic number, mass in u, solid density, binding energy, Q, W, s.
    // Mo fit as tabulated by Wu et al. (2009), Table II. For pyrolytic
    // carbon use the generic Y-T coefficients with graphite binding energy.
    fn properties(self) -> (f64, f64, f64, f64, f64, f64, f64) {
        match self {
            Self::Molybdenum => (42., 95.95, 10280., 6.82, 0.85, 2.39, 2.8),
            Self::PyrolyticCarbon => (6., 12.011, 2200., 7.37, 1., 0.35 * 7.37, 2.5),
        }
    }
}

/// Normal-incidence atoms per ion, Yamamura & Tawara (1996),
/// doi:10.1006/adnd.1996.0005, Eqs. 4, 15–22. The nuclear stopping
/// prefactor uses the units of the worked example on p. 156.
pub fn yamamura_tawara(ion: Ion, material: GridMaterial, energy_ev: f64) -> f64 {
    let (z1, m1) = ion.properties();
    let (z2, m2, _, us, q, w, s) = material.properties();
    let r = m2 / m1;
    let transfer = 4. * r / (1. + r).powi(2);
    let threshold = us * (1. + 5.7 / r.max(1.)) / transfer;
    if energy_ev <= threshold {
        return 0.;
    }
    let alpha = if r >= 1. {
        0.249 * r.powf(0.56) + 0.0035 * r.powf(1.5)
    } else {
        0.0875 * r.powf(-0.15) + 0.165 * r
    };
    let screening = z1.powf(2. / 3.) + z2.powf(2. / 3.);
    let eps = 0.03255 * energy_ev * m2 / ((m1 + m2) * z1 * z2 * screening.sqrt());
    let root = eps.sqrt();
    let reduced = 3.441 * root * (eps + std::f64::consts::E).ln()
        / (1. + 6.355 * root + eps * (6.882 * root - 1.708));
    let sn = 84.78 * z1 * z2 * m1 * reduced / ((m1 + m2) * screening.sqrt());
    let ke = 0.079 * (1. + r).powf(1.5) * z1.powf(2. / 3.) * z2.sqrt()
        / (m2.sqrt() * screening.powf(0.75));
    let gamma = w / (1. + (m1 / 7.).powi(3));
    0.042 * q * alpha * sn / us / (1. + gamma * ke * eps.powf(0.3))
        * (1. - (threshold / energy_ev).sqrt()).powf(s)
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ThrusterSpec {
    pub ion: Ion,
    pub screen_v: f64,
    pub accel_v: f64,
    pub gap_m: f64,
    pub open_area_m2: f64,
    pub grid: GridMaterial,
    pub grid_thickness_m: f64,
    pub neutral_pressure_pa: f64,
    pub neutral_temp_k: f64,
    pub cex_cross_section_m2: f64,
    pub cex_path_m: f64,
    /// Fraction collected on grid times beam area / exposed erosion area.
    pub collection_area_ratio: f64,
    pub mission_hours: f64,
}
impl Default for ThrusterSpec {
    fn default() -> Self {
        Self {
            ion: Ion::Xe,
            screen_v: 1000.,
            accel_v: -200.,
            gap_m: 0.001,
            open_area_m2: 0.003,
            grid: GridMaterial::Molybdenum,
            grid_thickness_m: 0.0005,
            neutral_pressure_pa: 0.0001,
            neutral_temp_k: 400.,
            cex_cross_section_m2: 5e-19,
            cex_path_m: 0.005,
            collection_area_ratio: 0.1,
            mission_hours: 10000.,
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ThrusterReport {
    pub current_density_a_m2: f64,
    pub current_a: f64,
    pub mass_flow_kg_s: f64,
    pub exhaust_m_s: f64,
    pub thrust_n: f64,
    pub isp_s: f64,
    pub cex_probability: f64,
    pub yield_atoms_per_ion: f64,
    pub erosion_m_s: f64,
    /// None means zero predicted erosion.
    pub sputter_life_hours: Option<f64>,
    pub diagnostics: Vec<String>,
}

pub fn analyze_thruster(s: &ThrusterSpec) -> Result<ThrusterReport, &'static str> {
    if !positive(&[
        s.screen_v,
        s.gap_m,
        s.open_area_m2,
        s.grid_thickness_m,
        s.neutral_temp_k,
        s.cex_cross_section_m2,
        s.cex_path_m,
        s.collection_area_ratio,
        s.mission_hours,
    ]) || !s.neutral_pressure_pa.is_finite()
        || s.neutral_pressure_pa < 0.
        || !s.accel_v.is_finite()
        || s.accel_v > 0.
    {
        return Err("invalid beam or erosion parameters");
    }
    let j = solve_diode(s.ion, s.screen_v, s.accel_v, s.gap_m, 256)?.current_density_a_m2;
    let current = j * s.open_area_m2;
    let mass_flow = current * s.ion.mass_kg() / E_CHARGE;
    // Beam decelerates after extraction to the grounded plume potential.
    let exhaust = (2. * E_CHARGE * s.screen_v / s.ion.mass_kg()).sqrt();
    let optical_depth =
        s.neutral_pressure_pa * s.cex_cross_section_m2 * s.cex_path_m / (KB * s.neutral_temp_k);
    let prob = -(-optical_depth).exp_m1();
    let yield_atoms = yamamura_tawara(s.ion, s.grid, -s.accel_v);
    let (_, mass, density, ..) = s.grid.properties();
    let erosion =
        j / E_CHARGE * prob * s.collection_area_ratio * yield_atoms * mass * AMU / density;
    let life = (erosion > 0.).then(|| s.grid_thickness_m / erosion / 3600.);
    if ![current, mass_flow, exhaust, erosion, mass_flow * exhaust]
        .iter()
        .all(|n| n.is_finite())
        || life.is_some_and(|h| !h.is_finite())
    {
        return Err("nonfinite beam or erosion rate");
    }
    let mut diagnostics = vec![];
    if life.is_some_and(|h| h < s.mission_hours) {
        diagnostics.push(SPUTTER_LIFE.to_string());
    }
    Ok(ThrusterReport {
        current_density_a_m2: j,
        current_a: current,
        mass_flow_kg_s: mass_flow,
        exhaust_m_s: exhaust,
        thrust_n: mass_flow * exhaust,
        isp_s: exhaust / 9.80665,
        cex_probability: prob,
        yield_atoms_per_ion: yield_atoms,
        erosion_m_s: erosion,
        sputter_life_hours: life,
        diagnostics,
    })
}
