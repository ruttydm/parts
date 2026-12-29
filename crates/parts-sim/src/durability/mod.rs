//! Ten-year durability screening (P12.7). Independent load-controlled fatigue,
//! linear laminate failure and constant-environment moisture scenarios. The
//! defaults illustrate a duty cycle and are not material qualification data.
#![forbid(unsafe_code)]

pub mod composites;
pub mod moisture;
pub mod paris;
mod voxel;

pub use composites::*;
pub use moisture::*;
pub use paris::*;
pub use voxel::{MoistureField, solve_mesh_moisture};

use parts_geom::{PartKind, SceneMesh};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

pub const FATIGUE_LIFE: &str = "#FATIGUE_LIFE!";
pub const DELAM: &str = "#DELAM!";
pub const MOISTURE: &str = "#MOISTURE!";

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Diagnostic {
    pub code: String,
    pub message: String,
}

impl Diagnostic {
    fn new(code: &str, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            message: message.into(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DurabilitySpec {
    /// None selects by document material.
    pub material: Option<MoistureMaterial>,
    pub paris: ParisSpec,
    /// Explicit schedule and loading override the illustrative composite preset.
    pub laminate: Option<LaminateSpec>,
    pub moisture: MoistureSpec,
    pub voxels_longest: usize,
}

impl Default for DurabilitySpec {
    fn default() -> Self {
        Self {
            material: None,
            paris: ParisSpec::default(),
            laminate: None,
            moisture: MoistureSpec::default(),
            voxels_longest: 24,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DurabilityReport {
    pub fatigue: Option<ParisReport>,
    pub laminate: Option<LaminateReport>,
    pub moisture: Option<MoistureReport>,
    pub field: Option<MoistureField>,
    pub diagnostics: Vec<Diagnostic>,
    /// Maximum utilization of duty, laminate reserve, and local moisture
    /// limits. Saturated at one. Bought hardware is outside the load model.
    pub vertex_risk_01: Vec<f32>,
}

fn preset(material: Option<MoistureMaterial>, doc: &PartDoc) -> Option<LaminateSpec> {
    let ply = match material? {
        MoistureMaterial::CarbonEpoxy => Lamina::CARBON_EPOXY,
        MoistureMaterial::GlassEpoxy => Lamina::E_GLASS_EPOXY,
        MoistureMaterial::Pa12Cf if doc.material.to_ascii_lowercase().contains("continuous") => {
            Lamina::CONTINUOUS_PA12_CF
        }
        MoistureMaterial::Pa12Cf => Lamina::SHORT_PA12_CF,
        _ => return None,
    };
    let mut s = LaminateSpec::quasi_isotropic(ply, 0.125);
    if material == Some(MoistureMaterial::Pa12Cf) {
        for p in &mut s.plies {
            p.thickness_mm = f64::from(doc.layer_mm);
        }
    }
    Some(s)
}

fn collect<T>(result: Result<T, &'static str>, diagnostics: &mut Vec<Diagnostic>) -> Option<T> {
    match result {
        Ok(v) => Some(v),
        Err(message) => {
            diagnostics.push(Diagnostic::new("#APPROX!", message));
            None
        }
    }
}

pub fn analyze_durability_10yr(
    doc: &PartDoc,
    mesh: &SceneMesh,
    spec: &DurabilitySpec,
) -> DurabilityReport {
    let mut diagnostics = Vec::new();
    let mut paris = spec.paris;
    if let CrackGeometry::FdmSeam { layer_mm, .. } = &mut paris.geometry {
        layer_mm.get_or_insert(f64::from(doc.layer_mm));
    }
    let fatigue = collect(analyze_paris(&paris), &mut diagnostics);
    let mut risk = 0.0_f64;
    if let Some(r) = &fatigue {
        diagnostics.extend_from_slice(&r.diagnostics);
        if let Some(years) = r.remaining_life_years {
            risk = (10. / years).min(1.);
        }
    }
    let material = spec
        .material
        .or_else(|| MoistureMaterial::from_name(&doc.material));
    let schedule = spec.laminate.clone().or_else(|| preset(material, doc));
    let laminate = schedule.as_ref().and_then(|s| {
        if spec.laminate.is_none() {
            diagnostics.push(Diagnostic::new(
                "#APPROX!",
                "Using illustrative quasi-isotropic layup and membrane load",
            ));
        }
        let r = collect(analyze_laminate(s), &mut diagnostics)?;
        diagnostics.extend_from_slice(&r.diagnostics);
        if let Some(f) = r.first_ply_load_factor {
            risk = risk.max(s.target_load_factor / f);
        }
        Some(r)
    });

    let mut exposure = spec.moisture;
    // The sample's 608 has 22 mm nominal OD. Assume free expansion unless
    // the caller specifies a constraint and calibrated diametral clearance.
    if exposure.bore.is_none()
        && doc
            .bought
            .iter()
            .any(|b| b.sku.eq_ignore_ascii_case("skf/608-2rs"))
        && let Some(d) = doc.current_params().get("bore_d")
    {
        exposure.bore = Some(BoreFit {
            diameter_mm: f64::from(*d),
            dry_diametral_gap_mm: f64::from(*d) - 22.,
            restraint: BoreRestraint::Free,
        });
    }
    let mut field = None;
    let mut local_scale = 0.;
    let moisture = collect(
        material.ok_or("Unknown moisture material"),
        &mut diagnostics,
    )
    .and_then(|m| {
        let d = collect(m.diffusivity_m2_s(exposure.temp_c), &mut diagnostics)?;
        let grid = collect(
            solve_mesh_moisture(mesh, d, TEN_YEARS_S, spec.voxels_longest),
            &mut diagnostics,
        )?;
        let r = collect(
            conditioned(m, &exposure, grid.mean_uptake_01),
            &mut diagnostics,
        )?;
        if let (Some(b), Some(drift)) = (exposure.bore, r.bore_drift_mm_10yr) {
            risk = risk.max(-drift / b.dry_diametral_gap_mm);
        }
        local_scale = m.properties().saturated_modulus_loss * (exposure.rh_percent / 100.)
            / exposure.max_modulus_loss.max(f64::MIN_POSITIVE);
        diagnostics.extend_from_slice(&r.diagnostics);
        field = Some(grid);
        Some(r)
    });
    let missing =
        fatigue.is_none() || moisture.is_none() || (schedule.is_some() && laminate.is_none());
    let vertex_risk_01 = mesh
        .vertices
        .iter()
        .map(|v| {
            if mesh
                .parts
                .iter()
                .any(|p| p.part_id == v.part_id && matches!(p.kind, PartKind::Bought { .. }))
            {
                return 0.;
            }
            if missing {
                return 1.;
            }
            let uptake = field.as_ref().and_then(|g| g.sample(v.pos)).unwrap_or(1.);
            risk.max(local_scale * uptake).clamp(0., 1.) as f32
        })
        .collect();
    DurabilityReport {
        fatigue,
        laminate,
        moisture,
        field,
        diagnostics,
        vertex_risk_01,
    }
}
