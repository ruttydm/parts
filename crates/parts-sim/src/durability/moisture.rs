//! Initially dry solids at fixed ambient temperature and surface activity.
//! Moisture is kg water per kg dry solid. All coefficients are illustrative
//! grade-level estimates, with linear sorption, swelling and plasticization.
use super::{Diagnostic, MOISTURE, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

pub const TEN_YEARS_S: f64 = 10. * 365.25 * 86400.;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum MoistureMaterial {
    Pa6,
    Pa12,
    Pa12Cf,
    Petg,
    Abs,
    Asa,
    Aluminum6061T6,
    CarbonEpoxy,
    GlassEpoxy,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct MoistureProperties {
    pub saturation_fraction: f64,
    pub d23_m2_s: f64,
    pub activation_j_mol: f64,
    pub beta: f64,
    pub dry_modulus_mpa: f64,
    pub saturated_modulus_loss: f64,
    pub dry_tg_c: Option<f64>,
    pub saturated_tg_drop_c: f64,
}

impl MoistureMaterial {
    pub fn properties(self) -> MoistureProperties {
        use MoistureMaterial::*;
        // Saturation, diffusivity (23 C), activation energy, beta, E, loss, Tg, depression.
        let (
            saturation_fraction,
            d23_m2_s,
            activation_j_mol,
            beta,
            dry_modulus_mpa,
            saturated_modulus_loss,
            dry_tg_c,
            saturated_tg_drop_c,
        ) = match self {
            Pa6 => (0.08, 5e-14, 48000., 0.30, 3000., 0.60, Some(60.), 80.),
            Pa12 => (0.015, 4e-14, 41000., 0.26, 1700., 0.23, Some(45.), 20.),
            Pa12Cf => (0.012, 3e-14, 41000., 0.17, 7500., 0.16, Some(45.), 16.),
            Petg => (0.005, 1.5e-13, 36000., 0.20, 2100., 0.05, Some(80.), 6.),
            Abs => (0.004, 1.1e-13, 38000., 0.20, 2200., 0.06, Some(105.), 6.),
            Asa => (0.003, 1e-13, 38000., 0.20, 2100., 0.05, Some(105.), 5.),
            Aluminum6061T6 => (0., 0., 0., 0., 69000., 0., None, 0.),
            CarbonEpoxy => (0.012, 2e-14, 42000., 0.10, 135000., 0.07, Some(130.), 18.),
            GlassEpoxy => (0.013, 3e-14, 42000., 0.12, 45000., 0.09, Some(120.), 18.),
        };
        MoistureProperties {
            saturation_fraction,
            d23_m2_s,
            activation_j_mol,
            beta,
            dry_modulus_mpa,
            saturated_modulus_loss,
            dry_tg_c,
            saturated_tg_drop_c,
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        use MoistureMaterial::*;
        match name
            .to_ascii_lowercase()
            .replace([' ', '-', '_', '/'], "")
            .as_str()
        {
            "pa6" | "nylon6" => Some(Pa6),
            "pa12" | "nylon12" => Some(Pa12),
            "pa12cf" | "nylon12cf" | "continuouspa12cf" => Some(Pa12Cf),
            "petg" => Some(Petg),
            "abs" => Some(Abs),
            "asa" => Some(Asa),
            "al6061" | "al6061t6" | "6061t6" | "aluminum6061t6" | "6061t6aluminum" => {
                Some(Aluminum6061T6)
            }
            "carbonepoxy" | "cfepoxy" => Some(CarbonEpoxy),
            "eglassepoxy" | "glassepoxy" => Some(GlassEpoxy),
            _ => None,
        }
    }

    pub fn diffusivity_m2_s(self, temp_c: f64) -> Result<f64, &'static str> {
        if !temp_c.is_finite() || temp_c <= -273.15 {
            return Err("Invalid ambient temperature");
        }
        let p = self.properties();
        let d = p.d23_m2_s
            * (p.activation_j_mol / 8.314462618 * (1. / 296.15 - 1. / (273.15 + temp_c))).exp();
        if p.d23_m2_s > 0. && !positive(d) {
            return Err("Diffusivity outside numeric range");
        }
        Ok(d)
    }
}

/// Free expansion increases diameter. For a fixed exterior, each opposing
/// wall grows inward by beta*M*wall, a kinematic bound ignoring elastic relief.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum BoreRestraint {
    Free,
    FixedExterior { wall_mm: f64 },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct BoreFit {
    pub diameter_mm: f64,
    pub dry_diametral_gap_mm: f64,
    pub restraint: BoreRestraint,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct MoistureSpec {
    pub temp_c: f64,
    pub rh_percent: f64,
    pub bore: Option<BoreFit>,
    pub max_modulus_loss: f64,
}

impl Default for MoistureSpec {
    fn default() -> Self {
        Self {
            temp_c: 40.,
            rh_percent: 85.,
            bore: None,
            max_modulus_loss: 0.35,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MoistureReport {
    pub material: MoistureMaterial,
    pub diffusivity_m2_s: f64,
    pub equilibrium_fraction: f64,
    pub moisture_fraction_10yr: f64,
    pub linear_swelling: f64,
    pub bore_drift_mm_10yr: Option<f64>,
    pub remaining_gap_mm: Option<f64>,
    pub seized: bool,
    pub tg_c: Option<f64>,
    pub modulus_mpa: f64,
    pub modulus_loss: f64,
    pub diagnostics: Vec<Diagnostic>,
}

pub(super) fn conditioned(
    material: MoistureMaterial,
    spec: &MoistureSpec,
    uptake: f64,
) -> Result<MoistureReport, &'static str> {
    if !(0.0..=100.0).contains(&spec.rh_percent)
        || !(0.0..=1.0).contains(&spec.max_modulus_loss)
        || !(0.0..=1.0).contains(&uptake)
    {
        return Err("Invalid RH, modulus loss limit or uptake");
    }
    let diffusivity_m2_s = material.diffusivity_m2_s(spec.temp_c)?;
    let p = material.properties();
    let activity = spec.rh_percent / 100.;
    let equilibrium_fraction = activity * p.saturation_fraction;
    let moisture_fraction_10yr = equilibrium_fraction * uptake;
    let linear_swelling = p.beta * moisture_fraction_10yr;
    let modulus_loss = p.saturated_modulus_loss * activity * uptake;
    let mut diagnostics = Vec::new();
    let mut drift = None;
    let mut gap = None;
    if let Some(b) = spec.bore {
        if !positive(b.diameter_mm)
            || !positive(b.dry_diametral_gap_mm)
            || b.dry_diametral_gap_mm >= b.diameter_mm
        {
            return Err("Bore check requires positive dry clearance below the bore diameter");
        }
        let length = match b.restraint {
            BoreRestraint::Free => b.diameter_mm,
            BoreRestraint::FixedExterior { wall_mm } if positive(wall_mm) => -2. * wall_mm,
            _ => return Err("Invalid restrained bore wall thickness"),
        };
        drift = Some(length * linear_swelling);
        gap = Some(b.dry_diametral_gap_mm + length * linear_swelling);
    }
    let seized = gap.is_some_and(|g| g <= 0.);
    if seized {
        diagnostics.push(Diagnostic::new(
            MOISTURE,
            "#FIT! Moisture closes the dry bore clearance",
        ));
    }
    if modulus_loss > spec.max_modulus_loss {
        diagnostics.push(Diagnostic::new(
            MOISTURE,
            format!(
                "Modulus loss {:.2}% exceeds {:.2}%",
                100. * modulus_loss,
                100. * spec.max_modulus_loss
            ),
        ));
    }
    Ok(MoistureReport {
        material,
        diffusivity_m2_s,
        equilibrium_fraction,
        moisture_fraction_10yr,
        linear_swelling,
        bore_drift_mm_10yr: drift,
        remaining_gap_mm: gap,
        seized,
        tg_c: p
            .dry_tg_c
            .map(|v| v - p.saturated_tg_drop_c * activity * uptake),
        modulus_mpa: p.dry_modulus_mpa * (1. - modulus_loss),
        modulus_loss,
        diagnostics,
    })
}

fn fourier(d: f64, t: f64, l: f64) -> Result<f64, &'static str> {
    if !positive(l) || !t.is_finite() || t < 0. || !d.is_finite() || d < 0. {
        return Err("Invalid diffusivity, time or full slab thickness");
    }
    let fo = d * t / l.powi(2);
    fo.is_finite().then_some(fo).ok_or("Invalid Fourier number")
}

/// Crank series, two exposed faces, full thickness in metres. Below Fo=1e-4
/// the two semi-infinite fronts overlap by less than machine precision.
pub fn slab_uptake_series(d_m2_s: f64, time_s: f64, thickness_m: f64) -> Result<f64, &'static str> {
    let fo = fourier(d_m2_s, time_s, thickness_m)?;
    if fo < 1e-4 {
        return Ok(4. * (fo / PI).sqrt());
    }
    let mut sum = 0.;
    for i in 0..1024 {
        let k2 = ((2 * i + 1) as f64 * PI).powi(2);
        let term = 8. * (-fo * k2).exp() / k2;
        sum += term;
        if term < 1e-16 {
            break;
        }
    }
    Ok(1. - sum)
}

/// Thomas solve with off-diagonal -r. Cell-centred exposed boundaries
/// have half the diffusion distance, so add r per exposed face.
pub(super) fn tridiagonal(values: &mut [f64], upper: &mut [f64], r: f64) {
    let n = values.len();
    for i in 0..n {
        let faces = usize::from(i == 0) + usize::from(i + 1 == n);
        let mut diag = 1. + (2. + faces as f64) * r;
        if i > 0 {
            diag -= r * upper[i - 1];
            values[i] += r * values[i - 1];
        }
        values[i] /= diag;
        upper[i] = r / diag;
    }
    for i in (0..n - 1).rev() {
        values[i] += upper[i] * values[i + 1];
    }
}

/// Finite difference Crank-Nicolson with two backward Euler half-steps
/// at startup (Rannacher smoothing). Solve the deficit 1-c/c_surface.
pub fn slab_uptake_cn(
    d_m2_s: f64,
    time_s: f64,
    thickness_m: f64,
    intervals: usize,
    steps: usize,
) -> Result<f64, &'static str> {
    let fo = fourier(d_m2_s, time_s, thickness_m)?;
    if !(2..=16384).contains(&intervals) || steps == 0 || steps > 100_000 {
        return Err("Invalid slab discretization");
    }
    if fo == 0. {
        return Ok(0.);
    }
    let r = 0.5 * fo * (intervals as f64).powi(2) / steps as f64;
    // Odd reflection across each cell face fixes the surface deficit at zero.
    let mut deficit = vec![1.; intervals + 2];
    let mut rhs = vec![0.; intervals];
    let mut upper = rhs.clone();
    for k in 0..=steps {
        deficit[0] = -deficit[1];
        deficit[intervals + 1] = -deficit[intervals];
        for (v, w) in rhs.iter_mut().zip(deficit.windows(3)) {
            *v = w[1]
                + if k < 2 {
                    0.
                } else {
                    r * (w[0] - 2. * w[1] + w[2])
                };
        }
        tridiagonal(&mut rhs, &mut upper, r);
        deficit[1..=intervals].copy_from_slice(&rhs);
    }
    let uptake = 1. - rhs.iter().sum::<f64>() / intervals as f64;
    uptake
        .is_finite()
        .then(|| uptake.clamp(0., 1.))
        .ok_or("Non-finite slab uptake")
}

pub fn analyze_slab_10yr(
    material: MoistureMaterial,
    thickness_mm: f64,
    spec: &MoistureSpec,
) -> Result<MoistureReport, &'static str> {
    let d = material.diffusivity_m2_s(spec.temp_c)?;
    let uptake = slab_uptake_series(d, TEN_YEARS_S, thickness_mm * 1e-3)?;
    conditioned(material, spec, uptake)
}
