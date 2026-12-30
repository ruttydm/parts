//! Tactile force–travel and modal impulse preview (P13.2 / GIN-5898).
//! The mechanism dimensions describe the switch and the document material
//! and mesh describe its radiating body. Defaults are illustrative.
#![forbid(unsafe_code)]

pub mod acoustics;
mod spectrum;
pub mod tactile;
pub mod wav;

pub use acoustics::{
    ModalSound, SAMPLE_RATE_HZ, SoundCharacter, SoundDescriptors, SoundMaterial,
    synthesize_modal_impulse,
};
pub use tactile::{
    BallDetentSpec, CantileverSpec, FeelClass, ForceTravelPoint, MechanismFeelKind, SnapDomeSpec,
    TactileMetrics, compile_force_travel,
};
pub use wav::{encode_wav_pcm16, write_wav_file};

use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

pub const FEEL: &str = "#FEEL!";

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct FeelSpec {
    pub kind: MechanismFeelKind,
    pub snap_dome: SnapDomeSpec,
    pub cantilever: CantileverSpec,
    pub ball_detent: BallDetentSpec,
    /// None selects the document material.
    pub material: Option<SoundMaterial>,
    pub duration_s: f64,
    pub target: Option<FeelClass>,
    pub peak_range_n: Option<[f64; 2]>,
    pub min_snap_ratio: Option<f64>,
    pub max_travel_mm: Option<f64>,
}

impl Default for FeelSpec {
    fn default() -> Self {
        Self {
            kind: MechanismFeelKind::default(),
            snap_dome: SnapDomeSpec::default(),
            cantilever: CantileverSpec::default(),
            ball_detent: BallDetentSpec::default(),
            material: None,
            duration_s: 0.25,
            target: None,
            peak_range_n: None,
            min_snap_ratio: None,
            max_travel_mm: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FeelDiagnostic {
    pub code: String,
    pub message: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FeelReport {
    pub curve: Vec<ForceTravelPoint>,
    /// Absent for invalid mechanism inputs. Target failures retain the metrics.
    pub tactile: Option<TactileMetrics>,
    /// Absent if the material, mesh or impulse cannot be resolved.
    pub sound: Option<SoundDescriptors>,
    pub sample_rate_hz: u32,
    #[serde(skip)]
    pub samples: Vec<f32>,
    #[serde(skip)]
    pub wav_bytes: Vec<u8>,
    pub vertex_field_01: Vec<f32>,
    pub diagnostics: Vec<FeelDiagnostic>,
    pub passed: bool,
}

impl TactileMetrics {
    pub fn check_targets(&self, spec: &FeelSpec) -> Vec<FeelDiagnostic> {
        let mut diagnostics = Vec::new();
        let mut fail = |message| {
            diagnostics.push(FeelDiagnostic {
                code: FEEL.into(),
                message,
            })
        };
        if let Some([min, max]) = spec.peak_range_n
            && (!min.is_finite()
                || !max.is_finite()
                || min < 0.
                || !(min..=max).contains(&self.peak_force_n))
        {
            fail(format!(
                "Peak {:.4} N outside [{min}, {max}] N",
                self.peak_force_n
            ));
        }
        if let Some(min) = spec.min_snap_ratio
            && (!(0.0..=1.0).contains(&min) || self.snap_ratio < min)
        {
            fail(format!(
                "Snap ratio {:.4} fails minimum {min}",
                self.snap_ratio
            ));
        }
        if let Some(max) = spec.max_travel_mm
            && (!max.is_finite() || self.total_travel_mm > max)
        {
            fail(format!(
                "Travel {:.4} mm fails maximum {max} mm",
                self.total_travel_mm
            ));
        }
        if let Some(target) = spec.target
            && self.classification != target
        {
            fail(format!(
                "Expected {target:?}, measured {:?}",
                self.classification
            ));
        }
        diagnostics
    }
}

pub fn analyze_tactile_and_sound(doc: &PartDoc, mesh: &SceneMesh, spec: &FeelSpec) -> FeelReport {
    let mut diagnostics = Vec::new();
    let mut curve = Vec::new();
    let tactile = match compile_force_travel(spec) {
        Ok((points, metrics)) => {
            diagnostics.extend(metrics.check_targets(spec));
            curve = points;
            Some(metrics)
        }
        Err(message) => {
            diagnostics.push(FeelDiagnostic {
                code: FEEL.into(),
                message: message.into(),
            });
            None
        }
    };
    let mut vertex_field_01 = Vec::new();
    let impulse = spec
        .material
        .or_else(|| SoundMaterial::from_name(&doc.material))
        .ok_or("Unsupported sound material. Specify a material override")
        .and_then(|material| {
            let (frequencies, field) = acoustics::structural_modes(mesh, material)?;
            vertex_field_01 = field;
            synthesize_modal_impulse(&frequencies, material, spec.duration_s)
        });
    let (sound, samples, wav_bytes) = match impulse {
        Ok(ModalSound { sound, samples }) => {
            let wav = encode_wav_pcm16(&samples, SAMPLE_RATE_HZ);
            (Some(sound), samples, wav)
        }
        Err(message) => {
            diagnostics.push(FeelDiagnostic {
                code: FEEL.into(),
                message: message.into(),
            });
            (None, Vec::new(), Vec::new())
        }
    };
    FeelReport {
        curve,
        tactile,
        sound,
        sample_rate_hz: SAMPLE_RATE_HZ,
        samples,
        wav_bytes,
        vertex_field_01,
        passed: diagnostics.is_empty(),
        diagnostics,
    }
}
