//! Relative modal audio preview. Material damping and contact durations are
//! nominal estimates, unsuitable for predicting calibrated sound pressure.
#![forbid(unsafe_code)]

use super::spectrum;
use crate::{FilamentKind, dynamics_v2::solve_mesh_modal_vibration};
use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

pub const SAMPLE_RATE_HZ: u32 = 44_100;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SoundMaterial {
    Aluminum6061,
    Steel,
    Abs,
    Petg,
    Pa12Cf,
    Tpu,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SoundCharacter {
    MetallicRing,
    CrispClack,
    WarmThock,
    DampedThud,
}

impl SoundMaterial {
    pub fn from_name(name: &str) -> Option<Self> {
        let label = name.to_ascii_uppercase();
        if label.contains("6061") {
            Some(Self::Aluminum6061)
        } else if label.contains("STEEL") {
            Some(Self::Steel)
        } else if label.contains("ABS") {
            Some(Self::Abs)
        } else if label.contains("PETG") {
            Some(Self::Petg)
        } else if label.contains("PA12") && label.contains("CF") {
            Some(Self::Pa12Cf)
        } else if label.contains("TPU") {
            Some(Self::Tpu)
        } else {
            None
        }
    }

    pub fn damping_ratio(self) -> f64 {
        match self {
            Self::Aluminum6061 => 0.0025,
            Self::Steel => 0.0018,
            Self::Abs => 0.022,
            Self::Petg => 0.036,
            Self::Pa12Cf => 0.018,
            Self::Tpu => 0.14,
        }
    }

    fn modulus_density(self) -> (f64, f64) {
        let filament = match self {
            Self::Steel => return (200_000., 7.85),
            Self::Tpu => return (35., 1.21),
            Self::Abs => return (2100., 1.04),
            Self::Petg => FilamentKind::Petg,
            Self::Aluminum6061 => FilamentKind::Aluminum6061,
            Self::Pa12Cf => FilamentKind::Pa12Cf,
        }
        .props();
        (filament.e_xy_mpa, f64::from(filament.density_g_cm3))
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SoundDescriptors {
    pub material: SoundMaterial,
    /// Full structural spectrum, including modes excluded from playback.
    pub frequencies_hz: Vec<f64>,
    pub spectral_centroid_hz: f64,
    pub dominant_ring_hz: f64,
    /// Analytical 60 dB decay of the longest-lived rendered mode.
    pub t60_ms: f64,
    pub sharpness_acum: f64,
    pub character: SoundCharacter,
}

#[derive(Clone, Debug)]
pub struct ModalSound {
    pub sound: SoundDescriptors,
    pub samples: Vec<f32>,
}

pub(super) fn structural_modes(
    mesh: &SceneMesh,
    material: SoundMaterial,
) -> Result<(Vec<f64>, Vec<f32>), &'static str> {
    let size = mesh.bounds.size();
    if mesh.vertices.is_empty()
        || ![size.x, size.y, size.z]
            .iter()
            .all(|d| d.is_finite() && *d > 0.)
        || mesh
            .vertices
            .iter()
            .any(|v| v.pos.iter().any(|x| !x.is_finite()))
    {
        return Err("Modal analysis needs a finite, nonempty solid mesh");
    }
    let (e, density) = material.modulus_density();
    let modes = solve_mesh_modal_vibration(mesh, e, density, 0.);
    let mut frequencies = modes.frequencies_hz;
    if frequencies.len() != 10 {
        return Err("Incomplete cantilever eigenspectrum");
    }
    // Clamped-free high modes have beta_n L ≈ (n - 1/2)π and f ∝ beta².
    let f10 = frequencies[9];
    for n in [11., 12.] {
        frequencies.push(f10 * ((n - 0.5_f64) / 9.5).powi(2));
    }
    // Undo the renderer's signed nodal offset to obtain absolute participation.
    let field = modes
        .mode_field
        .vertex_stress_01
        .into_iter()
        .map(|v| (2. * v - 1.).abs().clamp(0., 1.))
        .collect();
    Ok((frequencies, field))
}

/// Synthesize a unit impact for a supplied spectrum (1–12 modes). The clip is
/// limited to ten seconds. Frequencies at or above Nyquist are never folded.
pub fn synthesize_modal_impulse(
    frequencies_hz: &[f64],
    material: SoundMaterial,
    duration_s: f64,
) -> Result<ModalSound, &'static str> {
    let rate = f64::from(SAMPLE_RATE_HZ);
    if !(1..=12).contains(&frequencies_hz.len())
        || frequencies_hz.iter().any(|f| !f.is_finite() || *f <= 0.)
    {
        return Err("Expected one to twelve positive, finite modal frequencies");
    }
    if !(2. / rate..=10.).contains(&duration_s) {
        return Err("Impulse duration must span at least two samples and at most ten seconds");
    }
    let mut audible: Vec<_> = frequencies_hz
        .iter()
        .copied()
        .filter(|&f| f < rate / 2.)
        .collect();
    audible.sort_by(f64::total_cmp);
    let Some(&low) = audible.first() else {
        return Err("No structural mode below Nyquist");
    };
    let high = audible[audible.len() - 1];
    let loss = material.damping_ratio();
    let count = (duration_s * rate).round() as usize;
    let mut signal = vec![0.; count];
    // Half-sine indentation, Hertz F ∝ indentation^(3/2). Soft materials
    // spread contact in time and excite less high-frequency ringing.
    let contact_s = 0.00010 + 0.008 * loss;
    let pulse = |phase: f64| (PI * phase).sin().max(0.).powf(1.5);
    for (i, y) in signal
        .iter_mut()
        .enumerate()
        .take((rate * contact_s).ceil() as usize)
    {
        *y = 0.18 * pulse(i as f64 / (rate * contact_s));
    }
    let mut t60_ms: f64 = 0.;
    for f in audible {
        // Rayleigh damping fitted to the same loss ratio at both band edges.
        let zeta = loss * (low * (high / f) + f) / (low + high);
        let decay = TAU * f * zeta;
        let omega = TAU * f * (1. - zeta * zeta).sqrt();
        let ring_ms = 1000. * 1000_f64.ln() / decay;
        if !ring_ms.is_finite() {
            return Err("Modal decay time outside numeric range");
        }
        // Normalized Fourier magnitude of the symmetric contact pulse.
        let (mut projection, mut area) = (0., 0.);
        for j in 0..64 {
            let phase = (j as f64 + 0.5) / 64.;
            let weight = pulse(phase);
            area += weight;
            projection += weight * (TAU * f * contact_s * (phase - 0.5)).cos();
        }
        let amplitude = projection.abs() / area;
        t60_ms = t60_ms.max(ring_ms);
        for (i, y) in signal.iter_mut().enumerate() {
            let t = i as f64 / rate;
            *y += amplitude * (-decay * t).exp() * (omega * t).sin();
        }
    }
    let peak = signal.iter().map(|x| x.abs()).fold(0., f64::max);
    if !peak.is_finite() || peak <= 0. {
        return Err("No finite impulse response");
    }
    let samples: Vec<_> = signal.into_iter().map(|v| (v / peak) as f32).collect();
    let (spectral_centroid_hz, dominant_ring_hz, sharpness_acum) = spectrum::descriptors(&samples);
    // Qualitative damping classes for a unit impact.
    let character = if loss < 0.01 {
        SoundCharacter::MetallicRing
    } else if loss < 0.03 {
        SoundCharacter::CrispClack
    } else if loss < 0.08 {
        SoundCharacter::WarmThock
    } else {
        SoundCharacter::DampedThud
    };
    Ok(ModalSound {
        sound: SoundDescriptors {
            material,
            frequencies_hz: frequencies_hz.to_vec(),
            spectral_centroid_hz,
            dominant_ring_hz,
            t60_ms,
            sharpness_acum,
            character,
        },
        samples,
    })
}
