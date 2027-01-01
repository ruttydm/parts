#![forbid(unsafe_code)]
//! Lazy assessments for the current model revision. Headless rendering uses the
//! same field selection, normalization and unsimulated sentinel as Studio.
use super::AppState;
use crate::cli::{
    V4Args,
    continuum_v8::{Assessment, Inputs},
};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use parts_sim::{
    dem::DemReport, magneto::MagnetoReport, plasma::PlasmaReport, radiation::RadiationReport,
    stability::StabilityReport, tribology::TribologyReport, vibro::VibroReport,
    wave_optics::WaveOpticsReport,
};
use parts_view::RenderMode;
use std::sync::OnceLock;

pub(crate) fn supports(mode: RenderMode) -> bool {
    matches!(
        mode,
        RenderMode::BuckleWhirl
            | RenderMode::TribologyContact
            | RenderMode::OrbitalRadiation
            | RenderMode::MagneticPlasma
    )
}

macro_rules! reports {
    ($($method:ident => $getter:ident, $summary:ident: $ty:ty),+ $(,)?) => {
        #[derive(Default)]
        pub(crate) struct Cache {
            $($method: OnceLock<Result<Assessment<$ty>, String>>,)+
        }
        impl Cache {
            $(
                fn $method(&self, doc: &PartDoc, mesh: &SceneMesh) -> Result<&Assessment<$ty>, String> {
                    self.$method.get_or_init(|| {
                        Inputs::new(doc, mesh, &V4Args::default())?.$method()
                    }).as_ref().map_err(Clone::clone)
                }
            )+
        }
        impl AppState {
            $(
                pub fn $getter(&self) -> Result<&$ty, String> {
                    self.v8_cache.$method(&self.doc, &self.mesh).map(|a| &a.report)
                }
                pub fn $summary(&self) -> String {
                    self.v8_cache.$method(&self.doc, &self.mesh)
                        .map(Assessment::summary).unwrap_or_else(|e| e)
                }
            )+
        }
    }
}
reports! {
    stability => v8_stability_report, v8_stability_summary: StabilityReport,
    dem => v8_dem_report, v8_dem_summary: DemReport,
    tribology => v8_tribology_report, v8_tribology_summary: TribologyReport,
    vibro => v8_vibro_report, v8_vibro_summary: VibroReport,
    radiation => v8_radiation_report, v8_radiation_summary: RadiationReport,
    magneto => v8_magneto_report, v8_magneto_summary: MagnetoReport,
    wave_optics => v8_wave_optics_report, v8_wave_optics_summary: WaveOpticsReport,
    plasma => v8_plasma_report, v8_plasma_summary: PlasmaReport,
}

impl Cache {
    pub(crate) fn scalars(
        &self,
        mode: RenderMode,
        doc: &PartDoc,
        mesh: &SceneMesh,
    ) -> Result<Vec<f32>, String> {
        let field = match mode {
            RenderMode::BuckleWhirl => &self.stability(doc, mesh)?.report.vertex_risk_01,
            RenderMode::TribologyContact => &self.tribology(doc, mesh)?.report.vertex_risk_01,
            RenderMode::OrbitalRadiation => &self.radiation(doc, mesh)?.report.vertex_risk_01,
            RenderMode::MagneticPlasma => &self.magneto(doc, mesh)?.report.vertex_risk_01,
            _ => return Err("Expected continuum overlay".into()),
        };
        if field.len() != mesh.vertices.len()
            || !field.iter().any(|&v| v >= 0.)
            || field.iter().any(|v| !v.is_finite())
        {
            return Err(format!("No valid {mode:?} field for this model"));
        }
        Ok(field
            .iter()
            .map(|&v| if v < 0. { -1. } else { v.min(1.) })
            .collect())
    }
}

impl AppState {
    pub fn run_v8_overlay(&mut self, mode: RenderMode) {
        if supports(mode) {
            self.set_render_mode(mode);
        }
    }
    pub fn refresh_v8(&mut self, mode: RenderMode) {
        self.preview_error = None;
        match self.v8_cache.scalars(mode, &self.doc, &self.mesh) {
            Ok(values) => {
                if let Ok(mut vp) = self.viewport.lock() {
                    vp.clear_cam_stock_preview();
                    vp.set_custom_vertex_scalars(&values);
                }
            }
            Err(e) => {
                self.clear_scalar_field();
                self.preview_error = Some(e.clone());
                self.status_toast = Some(e);
            }
        }
    }
    pub fn v8_overlay_readout(&self, mode: RenderMode) -> Option<String> {
        Some(match mode {
            RenderMode::BuckleWhirl => self.v8_stability_summary(),
            RenderMode::TribologyContact => self.v8_tribology_summary(),
            RenderMode::OrbitalRadiation => self.v8_radiation_summary(),
            RenderMode::MagneticPlasma => self.v8_magneto_summary(),
            _ => return None,
        })
    }
}
