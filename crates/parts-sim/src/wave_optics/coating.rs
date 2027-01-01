//! Coherent planar layers with time dependence exp(-iωt), passive index n+iκ.
//! The substrate is semi-infinite. T is the flux entering it at the interface.
use super::{Complex, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum OpticalMaterial {
    MgF2,
    SiO2,
    TiO2,
    Ta2O5,
    BK7,
    FusedSilica,
    ZnSe,
    Sapphire,
    /// Supply measured wavelength-specific constants, including metal films.
    Custom(Complex),
}

impl OpticalMaterial {
    /// Nominal design indices without dispersion. For spectral work provide
    /// n(λ) and κ(λ) through Custom at each wavelength.
    pub fn index(self) -> Complex {
        Complex::new(
            match self {
                Self::MgF2 => 1.38,
                Self::SiO2 => 1.46,
                Self::TiO2 => 2.35,
                Self::Ta2O5 => 2.10,
                Self::BK7 => 1.517,
                Self::FusedSilica => 1.45,
                Self::ZnSe => 2.403,
                Self::Sapphire => 1.75,
                Self::Custom(n) => return n,
            },
            0.,
        )
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Polarization {
    TE,
    TM,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Film {
    pub material: OpticalMaterial,
    pub thickness_m: f64,
}

impl Film {
    /// Normal incidence optical thickness λ/4.
    pub fn quarter_wave(material: OpticalMaterial, design_m: f64) -> Self {
        Self {
            material,
            thickness_m: design_m / (4. * material.index().re),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Coating {
    pub incident_index: f64,
    pub substrate: OpticalMaterial,
    pub angle_rad: f64,
    pub polarization: Polarization,
    /// Incident side first.
    pub layers: Vec<Film>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FilmResponse {
    pub reflectance: f64,
    pub transmittance: f64,
    pub absorptance: f64,
}

const ONE: Complex = Complex::new(1., 0.);
const ZERO: Complex = Complex::new(0., 0.);

// q = n cos θ on the forward, decaying branch. The field pair is (E,H)
// for TE and (H,E) for TM. This keeps both admittances finite at grazing.
fn medium(
    n: Complex,
    parallel: f64,
    pol: Polarization,
) -> Result<(Complex, Complex), &'static str> {
    if !n.finite() || n.re < 0. || n.im < 0. || n == ZERO {
        return Err("#REF! Expected a passive nonzero refractive index");
    }
    let n2 = n * n;
    let z = n2 - Complex::new(parallel * parallel, 0.);
    let large = ((z.re.hypot(z.im) + z.re.abs()) * 0.5).sqrt();
    let small = if large == 0. { 0. } else { z.im / (2. * large) };
    let q = if z.re >= 0. {
        Complex::new(large, small)
    } else {
        Complex::new(small, large)
    };
    let factor = match pol {
        Polarization::TE => ONE,
        Polarization::TM => n2,
    };
    Ok((q, factor))
}

/// Multiply characteristic matrices, scaling out exponential growth in thick
/// absorbing layers. The accumulated scale is restored in the transmitted flux.
pub fn thin_film(stack: &Coating, wavelength_m: f64) -> Result<FilmResponse, &'static str> {
    if !positive(&[wavelength_m, stack.incident_index])
        || !(0.0..FRAC_PI_2).contains(&stack.angle_rad)
    {
        return Err("#REF! Invalid wavelength, incident index or angle");
    }
    let parallel = stack.incident_index * stack.angle_rad.sin();
    let y0 = stack.angle_rad.cos()
        * match stack.polarization {
            Polarization::TE => stack.incident_index,
            Polarization::TM => stack.incident_index.recip(),
        };
    let (qs, fs) = medium(stack.substrate.index(), parallel, stack.polarization)?;
    let ys = qs / fs;
    let mut m = [ONE, ZERO, ZERO, ONE];
    let mut log_scale = 0.;
    for layer in &stack.layers {
        if layer.thickness_m < 0. || !layer.thickness_m.is_finite() {
            return Err("#REF! Invalid coating thickness");
        }
        let (q, f) = medium(layer.material.index(), parallel, stack.polarization)?;
        let phase = TAU * layer.thickness_m / wavelength_m;
        let delta = q * phase;
        let backward = Complex::cis(-delta.re) * 0.5;
        let forward = Complex::cis(delta.re) * (0.5 * (-2. * delta.im).exp());
        let c = backward + forward;
        // -i sin(delta) / q, evaluated by its limit at the critical angle.
        let s = if delta.norm_sq() < 1e-16 {
            Complex::new(0., -phase * (-delta.im).exp())
        } else {
            (backward - forward) / q
        };
        let b = s * f;
        let d = s * q * q / f;
        let [a00, a01, a10, a11] = m;
        m = [
            a00 * c + a01 * d,
            a00 * b + a01 * c,
            a10 * c + a11 * d,
            a10 * b + a11 * c,
        ];
        let scale = m.iter().map(|v| v.re.hypot(v.im)).fold(0., f64::max);
        log_scale += delta.im + scale.ln();
        m = m.map(|v| v * scale.recip());
    }
    let u = (m[0] + m[1] * ys) * y0;
    let v = m[2] + m[3] * ys;
    let denominator = (u + v).norm_sq();
    let r = (u - v).norm_sq() / denominator;
    let t = 4. * y0 * ys.re * (-2. * log_scale).exp() / denominator;
    if !(r + t).is_finite() || r + t > 1. + 1e-9 || t < -1e-12 {
        return Err("#APPROX! Ill-conditioned coating matrix");
    }
    Ok(FilmResponse {
        reflectance: r,
        transmittance: t,
        absorptance: (1. - r - t).max(0.),
    })
}
