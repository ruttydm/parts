use super::{Complex, DIFFRACTION, fft_2d, marechal_strehl, positive, rms_waves, zernike_modes};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct PupilSpec {
    pub wavelength_m: f64,
    pub focal_length_m: f64,
    pub diameter_m: f64,
    /// Number of cells per side including zero padding.
    pub grid_size: usize,
    /// Cells across the entrance pupil. At least 2x padding avoids MTF aliasing.
    pub pupil_samples: usize,
    /// Coefficient at offset j-1 multiplies Noll mode j.
    pub zernike_waves: [f64; 15],
}

impl Default for PupilSpec {
    fn default() -> Self {
        Self {
            wavelength_m: 550e-9,
            focal_length_m: 0.1,
            diameter_m: 0.01,
            grid_size: 256,
            pupil_samples: 96,
            zernike_waves: [0.; 15],
        }
    }
}

impl PupilSpec {
    pub(crate) fn validate(&self) -> Result<(), &'static str> {
        if !positive(&[self.wavelength_m, self.focal_length_m, self.diameter_m])
            || !self.grid_size.is_power_of_two()
            || self.grid_size > 2048
            || !(8..=self.grid_size / 2).contains(&self.pupil_samples)
            || !self.zernike_waves.iter().all(|v| v.is_finite())
        {
            return Err("#REF! Invalid optics or pupil sampling (8..N/2, radix-2 N <= 2048)");
        }
        Ok(())
    }

    pub(crate) fn wavefront(&self, x: f64, y: f64) -> f64 {
        zernike_modes(x, y)
            .iter()
            .zip(self.zernike_waves)
            .skip(1)
            .map(|(z, c)| z * c)
            .sum()
    }
}

/// Both arrays are row-major with DC / optical axis at (N/2,N/2).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FocalPlane {
    pub grid_size: usize,
    pub pixel_m: f64,
    pub frequency_step_per_m: f64,
    /// Reference circular clear-aperture values, independent of aberration.
    pub airy_radius_m: f64,
    pub cutoff_per_m: f64,
    /// Unit integrated energy.
    pub psf: Vec<f64>,
    /// Incoherent MTF, normalized to unity at DC.
    pub mtf: Vec<f64>,
    /// Sampled peak relative to an unaberrated pupil of identical amplitude.
    pub strehl: f64,
    pub on_axis_strehl: f64,
}

impl FocalPlane {
    /// Integrate whole pixels with centers within radius_m of the optical axis.
    pub fn encircled_energy(&self, radius_m: f64) -> f64 {
        let n = self.grid_size;
        self.psf
            .iter()
            .enumerate()
            .filter(|(i, _)| {
                let dx = (i % n).abs_diff(n / 2) as f64;
                let dy = (i / n).abs_diff(n / 2) as f64;
                dx.hypot(dy) * self.pixel_m <= radius_m
            })
            .map(|(_, v)| *v)
            .sum()
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DiffractionReport {
    pub focal_plane: FocalPlane,
    pub rms_waves: f64,
    pub marechal_strehl: f64,
    pub diagnostics: Vec<String>,
}

fn shift(i: usize, n: usize) -> usize {
    // Radix two: toggling the high bit adds half a period modulo N.
    i ^ (n / 2) ^ (n * n / 2)
}

/// Transform an arbitrary padded complex pupil. The spec supplies the physical
/// scale only. Phase (including any aberration) is already present in field.
pub fn fraunhofer(mut field: Vec<Complex>, spec: &PupilSpec) -> Result<FocalPlane, &'static str> {
    spec.validate()?;
    let n = spec.grid_size;
    if field.len() != n * n {
        return Err("#REF! Pupil size mismatch");
    }
    let reference = field
        .iter()
        .map(|z| z.norm_sq().sqrt())
        .sum::<f64>()
        .powi(2);
    fft_2d(&mut field, n, n, false)?;
    let total = field.iter().map(|v| v.norm_sq()).sum::<f64>();
    let pixel_m = spec.wavelength_m * spec.focal_length_m / spec.diameter_m
        * spec.pupil_samples as f64
        / n as f64;
    let cutoff_per_m = spec.diameter_m / (spec.wavelength_m * spec.focal_length_m);
    if !positive(&[reference, total, pixel_m, cutoff_per_m, 1.22 / cutoff_per_m]) {
        return Err("#REF! Empty or non-finite optical field");
    }
    let on_axis_strehl = (field[0].norm_sq() / reference).min(1.);
    let mut psf = vec![0.; n * n];
    let mut peak = 0_f64;
    for (i, v) in field.iter_mut().enumerate() {
        let power = v.norm_sq();
        peak = peak.max(power);
        psf[shift(i, n)] = power / total;
        *v = Complex::new(power / total, 0.);
    }
    fft_2d(&mut field, n, n, false)?;
    let dc = field[0].norm_sq().sqrt();
    let mut mtf = vec![0.; n * n];
    for (i, v) in field.iter().enumerate() {
        mtf[shift(i, n)] = (v.norm_sq().sqrt() / dc).min(1.);
    }
    Ok(FocalPlane {
        grid_size: n,
        pixel_m,
        frequency_step_per_m: cutoff_per_m / spec.pupil_samples as f64,
        airy_radius_m: 1.22 / cutoff_per_m,
        cutoff_per_m,
        psf,
        mtf,
        strehl: (peak / reference).min(1.),
        on_axis_strehl,
    })
}

pub fn circular_pupil(spec: &PupilSpec) -> Result<DiffractionReport, &'static str> {
    evaluate(spec, None, |_, _| (1., 0.))
}

/// Optional CAD footprint and an additional (amplitude, phase in waves)
/// for each sample. Use the same amplitude weights as the coherent peak.
pub(crate) fn evaluate(
    spec: &PupilSpec,
    mask: Option<&[bool]>,
    illumination: impl Fn(f64, f64) -> (f64, f64),
) -> Result<DiffractionReport, &'static str> {
    spec.validate()?;
    let n = spec.grid_size;
    let mut field = vec![Complex::default(); n * n];
    let mut weight = 0.;
    let mut mean = 0.;
    let mut variance = 0.;
    let coord = |i: usize| (2. * i as f64 + 1. - n as f64) / spec.pupil_samples as f64;
    for (i, v) in field.iter_mut().enumerate() {
        let (x, y) = (coord(i % n), coord(i / n));
        if x * x + y * y > 1. || mask.is_some_and(|m| !m[i]) {
            continue;
        }
        let (a, extra) = illumination(x, y);
        if a == 0. {
            continue;
        }
        let waves = spec.wavefront(x, y) + extra;
        *v = Complex::cis(TAU * waves) * a;
        weight += a;
        let delta = waves - mean;
        mean += a / weight * delta;
        variance += a * delta * (waves - mean);
    }
    let focal_plane = fraunhofer(field, spec)?;
    let rms = if mask.is_none() {
        rms_waves(&spec.zernike_waves)
    } else {
        (variance / weight).sqrt()
    };
    if !rms.is_finite() {
        return Err("#REF! Invalid wavefront variance");
    }
    let mut diagnostics = vec![];
    if focal_plane.strehl < 0.8 {
        diagnostics.push(DIFFRACTION.into());
    }
    Ok(DiffractionReport {
        focal_plane,
        rms_waves: rms,
        marechal_strehl: marechal_strehl(rms),
        diagnostics,
    })
}
