#![forbid(unsafe_code)]
//! Lazy lifecycle reports bound to the exact, unexploded model revision.
use super::AppState;
use crate::cli::{
    V4Args,
    lifecycle_v7::{self, Assessment, Inputs},
};
use parts_fab::{metal_fab::MetalFabReport, packaging::PackagingReport};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use parts_proof::{
    comply::ComplianceReport,
    env_audit::EnvAuditReport,
    ergo::ErgoReport,
    lifecycle::{LcaReport, RepairReport},
};
use parts_sim::feel::FeelReport;
use parts_view::RenderMode;
use std::{collections::HashSet, path::PathBuf, sync::OnceLock};

pub(crate) fn supports(mode: RenderMode) -> bool {
    matches!(
        mode,
        RenderMode::SafetyCompliance | RenderMode::EnvCorrosion | RenderMode::MetalFabRisk
    )
}

// Successes and errors both belong to the current geometry revision.
// Each solver runs at most once, even when a summary precedes its overlay.
macro_rules! reports {
    ($($method:ident => $access:ident : $ty:ty),+ $(,)?) => {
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
                pub fn $access(&self) -> Result<&$ty, String> {
                    self.v7_cache.$method(&self.doc, &self.mesh).map(|a| &a.report)
                }
            )+
        }
    }
}

reports! {
    comply => v7_compliance_report: ComplianceReport,
    env => v7_env_report: EnvAuditReport,
    metal => v7_metal_fab_report: MetalFabReport,
    feel => v7_feel_report: FeelReport,
    ergo => v7_ergo_report: ErgoReport,
    pack => v7_packaging_report: PackagingReport,
    repair => v7_repair_report: RepairReport,
    lca => v7_lca_report: LcaReport,
}

impl Cache {
    pub(crate) fn scalars(
        &self,
        mode: RenderMode,
        doc: &PartDoc,
        mesh: &SceneMesh,
    ) -> Result<Vec<f32>, String> {
        let mut assessed = HashSet::new();
        let field = match mode {
            RenderMode::SafetyCompliance => {
                let r = &self.comply(doc, mesh)?.report;
                for t in &r.touches {
                    if let Some(f) = mesh.face_by_path(&t.touch.face) {
                        assessed.insert(f.part_id);
                    }
                }
                for c in &r.checks {
                    if let Some(name) = &c.face
                        && let Some(part) = mesh.parts.iter().find(|p| &p.name == name)
                    {
                        assessed.insert(part.part_id);
                    }
                }
                &r.vertex_risk_01
            }
            RenderMode::EnvCorrosion => {
                let r = &self.env(doc, mesh)?.report;
                for p in &mesh.parts {
                    if r.pairs
                        .iter()
                        .any(|pair| pair.anode == p.name || pair.cathode == p.name)
                        || r.polymers.iter().any(|v| v.part == p.name)
                    {
                        assessed.insert(p.part_id);
                    }
                }
                &r.vertex_risk_01
            }
            RenderMode::MetalFabRisk => &self.metal(doc, mesh)?.report.vertex_risk_01,
            _ => return Err("Expected lifecycle overlay".into()),
        };
        if field.is_empty()
            || field.len() != mesh.vertices.len()
            || field.iter().any(|v| !v.is_finite())
        {
            return Err(format!("Invalid {mode:?} field"));
        }
        Ok(field
            .iter()
            .zip(&mesh.vertices)
            .map(|(&risk, v)| {
                if risk < 0.
                    || (mode != RenderMode::MetalFabRisk
                        && risk == 0.
                        && !assessed.contains(&v.part_id))
                {
                    -1.
                } else {
                    risk.min(1.)
                }
            })
            .collect())
    }
}

fn summary<T>(result: Result<&Assessment<T>, String>) -> String {
    match result {
        Ok(a) if a.passed() => a.summary.clone(),
        Ok(a) => format!("{} · review", a.summary),
        Err(e) => e,
    }
}

impl AppState {
    pub fn run_v7_overlay(&mut self, mode: RenderMode) {
        if supports(mode) {
            self.set_render_mode(mode);
        }
    }
    pub(super) fn refresh_v7(&mut self, mode: RenderMode) {
        self.preview_error = None;
        match self.v7_cache.scalars(mode, &self.doc, &self.mesh) {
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
    pub fn v7_compliance_summary(&self) -> String {
        summary(self.v7_cache.comply(&self.doc, &self.mesh))
    }
    pub fn v7_feel_summary(&self) -> String {
        summary(self.v7_cache.feel(&self.doc, &self.mesh))
    }
    pub fn v7_repair_summary(&self) -> String {
        summary(self.v7_cache.repair(&self.doc, &self.mesh))
    }
    pub fn v7_lca_summary(&self) -> String {
        summary(self.v7_cache.lca(&self.doc, &self.mesh))
    }
    pub fn v7_pack_summary(&self) -> String {
        summary(self.v7_cache.pack(&self.doc, &self.mesh))
    }
    pub fn v7_overlay_readout(&self, mode: RenderMode) -> Option<String> {
        Some(match mode {
            RenderMode::SafetyCompliance => self.v7_compliance_summary(),
            RenderMode::EnvCorrosion => summary(self.v7_cache.env(&self.doc, &self.mesh)),
            RenderMode::MetalFabRisk => summary(self.v7_cache.metal(&self.doc, &self.mesh)),
            _ => return None,
        })
    }

    pub fn export_feel_wav(&mut self) -> Result<PathBuf, String> {
        self.finish_v6_drag();
        let out = PathBuf::from("exports").join(format!("{}-feel.wav", self.export_stem()));
        lifecycle_v7::wav(self.v7_feel_report()?, &out)?;
        Ok(out)
    }
    pub fn export_packaging_pack(&mut self) -> Result<PathBuf, String> {
        self.finish_v6_drag();
        let dir = PathBuf::from("exports").join(format!("{}-packaging", self.export_stem()));
        lifecycle_v7::package(
            self.v7_packaging_report()?,
            Some(&dir.join("box.dxf")),
            Some(&dir.join("foam.dxf")),
            Some(&dir.join("cradle.step")),
        )?;
        Ok(dir)
    }
}
