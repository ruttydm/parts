#![forbid(unsafe_code)]
//! Common-base random vibration, spectral fatigue, shock and sound radiation.
//! Screening estimates. Replace default pulse, material, panel and S-N data
//! with measured input and the actual qualification requirements.
mod acoustics;
mod fatigue;
mod psd;
mod shock;

pub use acoustics::{RadiatingPanel, SoundReport, radiated_sound};
pub use fatigue::{
    Dirlik, FatigueReport, FatigueSpec, SpectralMoments, spectral_fatigue, steinberg_damage,
};
pub use psd::{PsdProfile, PsdReport, VibroMode, miles_rms_g, solve_psd};
pub use shock::{
    ShockPulse, SmallwoodCoefficients, SrsBin, SrsReport, SrsSpec, smallwood_coefficients,
    smallwood_srs,
};

use crate::{dynamics_v2::CANTILEVER_BETA_L, solve_mesh_modal_vibration};
use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};

pub const VIBE_PSD: &str = "#VIBE_PSD!";
pub const SRS_EXCEED: &str = "#SRS_EXCEED!";

fn positive(values: &[f64]) -> bool {
    values.iter().all(|x| x.is_finite() && *x > 0.)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct VibroSpec {
    pub profile: PsdProfile,
    /// Empty selects the mesh-derived clamped-free beam approximation.
    pub modes: Vec<VibroMode>,
    pub modal_q: f64,
    pub young_mpa: f64,
    pub density_g_cm3: f64,
    pub fatigue: FatigueSpec,
    pub srs: SrsSpec,
    pub pulse: ShockPulse,
    /// If supplied, replaces the generated pulse at the specified sample rate.
    pub shock_record_g: Option<Vec<f64>>,
    /// Representative radiating skin, excited by the response velocity.
    pub panel: RadiatingPanel,
}

impl Default for VibroSpec {
    fn default() -> Self {
        Self {
            profile: Default::default(),
            modes: vec![],
            modal_q: 10.,
            young_mpa: 69000.,
            density_g_cm3: 2.7,
            fatigue: Default::default(),
            // Example comparison only: Falcon User's Guide (May 2025),
            // Table 5-8, standard fairing LV-induced MPE.
            srs: SrsSpec {
                min_hz: 100.,
                limit_g: vec![(100., 30.), (500., 300.), (10000., 300.)],
                ..Default::default()
            },
            pulse: ShockPulse::HalfSine {
                peak_g: 10.,
                duration_s: 0.011,
            },
            shock_record_g: None,
            panel: Default::default(),
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct VibroReport {
    pub mass_kg: f64,
    pub modes: Vec<VibroMode>,
    pub psd: Option<PsdReport>,
    pub srs: Option<SrsReport>,
    pub sound: Option<SoundReport>,
    pub diagnostics: Vec<String>,
    pub passed: bool,
    pub summary: String,
    /// Root bending utilization projected along the longest span, not local FEA.
    pub vertex_risk_01: Vec<f32>,
}

fn structural_response(
    mesh: &SceneMesh,
    spec: &VibroSpec,
    report: &mut VibroReport,
) -> Result<(), &'static str> {
    let mass_kg = f64::from(mesh.total_mass_g) * 0.001;
    let size = mesh.bounds.size();
    let mut dims = [
        (f64::from(size.x), 0),
        (f64::from(size.y), 1),
        (f64::from(size.z), 2),
    ];
    dims.sort_by(|a, b| a.0.total_cmp(&b.0));
    let [(height, _), (width, _), (span, axis)] = dims;
    let origin = [mesh.bounds.min.x, mesh.bounds.min.y, mesh.bounds.min.z][axis];
    if mesh.vertices.is_empty()
        || !positive(&[mass_kg, height, width, span])
        || !origin.is_finite()
        || mesh
            .vertices
            .iter()
            .any(|v| v.pos.iter().any(|x| !x.is_finite()))
        || mesh
            .indices
            .iter()
            .any(|&i| i as usize >= mesh.vertices.len())
    {
        return Err("Expected a finite nonempty mesh with positive mass and solid bounds");
    }
    let modes = if spec.modes.is_empty() {
        if !positive(&[spec.young_mpa, spec.density_g_cm3, spec.modal_q]) {
            return Err("Invalid beam properties");
        }
        let modal = solve_mesh_modal_vibration(mesh, spec.young_mpa, spec.density_g_cm3, 0.);
        if modal.frequencies_hz.len() != CANTILEVER_BETA_L.len() {
            return Err("Incomplete beam modes");
        }
        // Effective modal mass fraction (∫φ dx)² and root moment fraction
        // 2∫φ dx ∫xφ dx for unit-length, unit-norm cantilever eigenfunctions.
        let section_mm3 = width * height.powi(2) / 6.;
        let static_mpa_per_g = mass_kg * 9.80665 * span / (2. * section_mm3);
        modal
            .frequencies_hz
            .into_iter()
            .zip(CANTILEVER_BETA_L)
            .map(|(frequency_hz, beta)| {
                let alpha = (beta.cosh() + beta.cos()) / (beta.sinh() + beta.sin());
                let participation = (2. * alpha / beta).powi(2);
                let moment_fraction = 8. * alpha / beta.powi(3);
                VibroMode {
                    frequency_hz,
                    q: spec.modal_q,
                    participation,
                    stress_mpa_per_g: static_mpa_per_g * moment_fraction / participation,
                }
            })
            .collect()
    } else {
        spec.modes.clone()
    };
    report.mass_kg = mass_kg;
    report.modes = modes;
    let psd = solve_psd(&spec.profile, &report.modes, spec.fatigue)?;
    report.diagnostics.extend_from_slice(&psd.diagnostics);
    let utilization = (psd.peak_von_mises_mpa / spec.fatigue.allowable_mpa).max(
        psd.fatigue
            .dirlik_damage
            .max(psd.fatigue.steinberg_damage)
            .powf(1. / spec.fatigue.exponent),
    );
    if !utilization.is_finite() {
        return Err("Bending utilization outside numerical range");
    }
    report.vertex_risk_01 = mesh
        .vertices
        .iter()
        .map(|v| {
            let x = ((f64::from(v.pos[axis]) - f64::from(origin)) / span).clamp(0., 1.);
            (utilization * (1. - x).powi(2)).clamp(0., 1.) as f32
        })
        .collect();
    report.psd = Some(psd);
    Ok(())
}

fn shock_response(spec: &VibroSpec) -> Result<SrsReport, &'static str> {
    if spec.srs.limit_g.is_empty() {
        return Err("Qualification needs an SRS limit curve");
    }
    match &spec.shock_record_g {
        Some(record) => smallwood_srs(record, &spec.srs),
        None => smallwood_srs(&spec.pulse.sample(spec.srs.sample_rate_hz)?, &spec.srs),
    }
}

/// Independent checks retain their diagnostics even when another input is
/// invalid. A missing result always prevents a successful qualification.
pub fn analyze_vibro_qualification(mesh: &SceneMesh, spec: &VibroSpec) -> VibroReport {
    let mut report = VibroReport::default();
    let mut notes = Vec::new();
    if let Err(reason) = structural_response(mesh, spec, &mut report) {
        report.vertex_risk_01 = vec![0.; mesh.vertices.len()];
        notes.push(reason.to_owned());
    }
    if let Some(psd) = &report.psd {
        notes.push(format!(
            "{:.2} g RMS, 3σ {:.2} MPa, Dirlik D={:.4e}, Steinberg D={:.4e}",
            psd.response_rms_g,
            psd.peak_von_mises_mpa,
            psd.fatigue.dirlik_damage,
            psd.fatigue.steinberg_damage
        ));
        match radiated_sound(&spec.panel, &psd.velocity_bands) {
            Ok(sound) => {
                notes.push(format!("LWA {:.1} dB", sound.lwa_db));
                report.sound = Some(sound);
            }
            Err(reason) => notes.push(reason.to_owned()),
        }
    }
    match shock_response(spec) {
        Ok(srs) => {
            report.diagnostics.extend_from_slice(&srs.diagnostics);
            if let Some(ratio) = srs.max_limit_ratio {
                notes.push(format!("max SRS/limit {ratio:.3}"));
            }
            report.srs = Some(srs);
        }
        Err(reason) => notes.push(reason.to_owned()),
    }
    if report.psd.is_none() || report.sound.is_none() || report.srs.is_none() {
        report.diagnostics.push("#UNIT!".to_owned());
    }
    report.passed = report.diagnostics.is_empty();
    report.summary = format!(
        "{} ({}): {}",
        if report.passed { "PASS" } else { "FAIL" },
        if spec.modes.is_empty() {
            "equivalent beam"
        } else {
            "supplied modes"
        },
        notes.join(", ")
    );
    report
}
