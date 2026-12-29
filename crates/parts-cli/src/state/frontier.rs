#![forbid(unsafe_code)]

use super::AppState;
use crate::cli::{V4Args, frontier_v6::Inputs};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use parts_sim::{battery, compressible, durability, em_fdtd, mpm_sph, multiphase, surrogate};
use parts_view::RenderMode;
use std::{borrow::Cow, path::Path};

pub(crate) enum V6Preview {
    Em(Box<em_fdtd::EmFdtdReport>),
    Mpm(Box<mpm_sph::MpmReport>),
    Seal(Box<multiphase::MultiphaseReport>),
    Battery(Box<battery::BatteryPackReport>),
    Mach(Box<compressible::CompressibleReport>),
    Risk(Box<durability::DurabilityReport>),
}

impl V6Preview {
    const MODES: [(&'static str, RenderMode); 6] = [
        ("--em-field", RenderMode::EmField),
        ("--mpm-damage", RenderMode::MpmDamage),
        ("--multiphase", RenderMode::MultiphaseSeal),
        ("--battery-thermal", RenderMode::BatteryThermal),
        ("--mach", RenderMode::CompressibleMach),
        ("--durability", RenderMode::DurabilityRisk),
    ];
    pub fn from_flag(flag: &str) -> Option<RenderMode> {
        Self::MODES
            .iter()
            .find(|(f, _)| *f == flag)
            .map(|(_, m)| *m)
    }
    pub fn supports(mode: RenderMode) -> bool {
        Self::MODES.iter().any(|(_, m)| *m == mode)
    }

    pub fn compute(mode: RenderMode, doc: &PartDoc, mesh: &SceneMesh) -> Result<Self, String> {
        let args = V4Args::default();
        let input = Inputs::new(doc, &args)?;
        let result = match mode {
            RenderMode::EmField => {
                let r = input.analyze_em(doc, mesh, &input.em(doc, mesh)?);
                if r.radiation.is_none() {
                    return Err(r.diagnostics.join("\n"));
                }
                Self::Em(Box::new(r))
            }
            RenderMode::MpmDamage => Self::Mpm(Box::new(mpm_sph::simulate_mpm_impact(
                doc,
                mesh,
                &input.mpm()?.0,
            ))),
            RenderMode::MultiphaseSeal => {
                let r = multiphase::analyze_multiphase_and_seal(doc, mesh, &input.multiphase()?);
                if r.seal.is_none() || r.plate.is_none() {
                    return Err(r.diagnostics.join("\n"));
                }
                Self::Seal(Box::new(r))
            }
            RenderMode::BatteryThermal => {
                let r = battery::analyze_battery_pack(doc, mesh, &input.battery()?);
                if r.propagation.is_none() || r.swelling.is_none() || r.discharge.is_none() {
                    return Err(r.diagnostics.join("\n"));
                }
                Self::Battery(Box::new(r))
            }
            RenderMode::CompressibleMach => {
                let r = compressible::analyze_compressible_flow(doc, mesh, &input.flow(doc)?);
                if r.vertex_mach_01.is_empty() {
                    return Err(r.diagnostics.join("\n"));
                }
                Self::Mach(Box::new(r))
            }
            RenderMode::DurabilityRisk => Self::Risk(Box::new(
                durability::analyze_durability_10yr(doc, mesh, &input.durability(doc)?.0),
            )),
            _ => return Err("expected a frontier overlay".into()),
        };
        let values = result.field();
        if values.is_empty()
            || values.len() != mesh.vertices.len()
            || values.iter().any(|v| !v.is_finite())
        {
            return Err(format!("no valid {mode:?} field for this mesh"));
        }
        Ok(result)
    }

    fn field(&self) -> &[f32] {
        match self {
            Self::Em(r) => &r.vertex_field_01,
            Self::Mpm(r) => &r.vertex_damage_01,
            Self::Seal(r) => &r.vertex_field_01,
            Self::Battery(r) => &r.vertex_field_01,
            Self::Mach(r) => &r.vertex_mach_01,
            Self::Risk(r) => &r.vertex_risk_01,
        }
    }

    pub fn scalars(&self) -> Cow<'_, [f32]> {
        match self {
            // The solver gives remaining margin. The shader shows risk.
            Self::Seal(r) => r.vertex_field_01.iter().map(|m| 1. - m).collect(),
            // The solver normalizes by peak Mach. The renderer puts Mach 1 at 0.45.
            Self::Mach(r) => r
                .vertex_mach_01
                .iter()
                .map(|t| {
                    let m = *t * r.peak_mach as f32;
                    if m <= 1. {
                        0.45 * m
                    } else {
                        0.45 + 0.55 * (m - 1.) / (r.peak_mach as f32 - 1.).max(1.)
                    }
                })
                .collect(),
            _ => Cow::Borrowed(self.field()),
        }
    }
}

impl AppState {
    /// The v6 blocks of the file, read once per build.
    pub fn v6_declarations(&self) -> &parts_lang::V6Declarations {
        self.v6_declared_cache
            .get_or_init(|| parts_lang::parse_v6_declarations(&self.doc.source))
    }

    /// The same report the overlay shows, for a bench that does not colour the model by it.
    pub fn v6_battery_bench(&self) -> Result<&battery::BatteryPackReport, &str> {
        if let Some(report) = &self.v6_battery_report {
            return Ok(report);
        }
        let solve = || V6Preview::compute(RenderMode::BatteryThermal, &self.doc, &self.mesh);
        match self.v6_battery_cache.get_or_init(solve) {
            Ok(V6Preview::Battery(report)) => Ok(report),
            Ok(_) => Err("expected a battery report"),
            Err(why) => Err(why),
        }
    }

    /// As [`Self::v6_battery_bench`], for ten years of service.
    pub fn v6_durability_bench(&self) -> Result<&durability::DurabilityReport, &str> {
        if let Some(report) = &self.v6_durability_report {
            return Ok(report);
        }
        let solve = || V6Preview::compute(RenderMode::DurabilityRisk, &self.doc, &self.mesh);
        match self.v6_durability_cache.get_or_init(solve) {
            Ok(V6Preview::Risk(report)) => Ok(report),
            Ok(_) => Err("expected a durability report"),
            Err(why) => Err(why),
        }
    }

    /// While true, figures from the last full build still describe the old mesh.
    pub fn v6_drag_pending(&self) -> bool {
        self.v6_last_drag.is_some()
    }

    pub(super) fn finish_v6_drag(&mut self) {
        if self.v6_drag_pending() {
            self.rebuild_geometry();
            if self.code_show_diff {
                self.refresh_code_diff();
            }
        }
    }

    pub fn run_v6_overlay(&mut self, mode: RenderMode) {
        if V6Preview::supports(mode) {
            self.set_render_mode(mode);
        }
    }

    pub(super) fn refresh_v6(&mut self, mode: RenderMode) {
        self.preview_error = None;
        let p = match V6Preview::compute(mode, &self.doc, &self.mesh) {
            Ok(p) => p,
            Err(e) => {
                self.clear_scalar_field();
                self.preview_error = Some(e.clone());
                self.status_toast = Some(e);
                return;
            }
        };
        if let Ok(mut vp) = self.viewport.lock() {
            vp.clear_cam_stock_preview();
            vp.set_custom_vertex_scalars(&p.scalars());
        }
        match p {
            V6Preview::Em(r) => self.v6_em_report = Some(*r),
            V6Preview::Mpm(r) => self.v6_mpm_report = Some(*r),
            V6Preview::Seal(r) => self.v6_multiphase_report = Some(*r),
            V6Preview::Battery(r) => self.v6_battery_report = Some(*r),
            V6Preview::Mach(r) => self.v6_compressible_report = Some(*r),
            V6Preview::Risk(r) => self.v6_durability_report = Some(*r),
        }
    }

    pub(super) fn clear_v6_surrogate(&mut self) {
        self.v6_surrogate = None;
        self.v6_surrogate_pred = None;
        self.v6_surrogate_enabled = false;
        self.v6_ood_radius = None;
    }

    pub fn train_v6_surrogate(&mut self) -> Result<(), String> {
        let args = V4Args::default();
        let input = Inputs::new(&self.doc, &args)?;
        let mut spec = input.training()?;
        spec.inputs = self.sim_inputs;
        let model = surrogate::distill_surrogate_for_doc(&self.doc, &spec)?;
        self.install_v6_surrogate(model, input.decl);
        Ok(())
    }

    /// The checksum verifies file integrity. Callers must select the model for
    /// this document and load case. Never reuse it across document switches.
    pub fn load_v6_surrogate(&mut self, path: &Path) -> Result<(), String> {
        let model = surrogate::TrainedSurrogate::from_bytes(
            &std::fs::read(path).map_err(|e| e.to_string())?,
        )?;
        let decl = Inputs::new(&self.doc, &V4Args::default())?.decl;
        self.install_v6_surrogate(model, decl);
        Ok(())
    }

    fn install_v6_surrogate(
        &mut self,
        model: surrogate::TrainedSurrogate,
        decl: parts_lang::V6Declarations,
    ) {
        self.v6_ood_radius = decl.surrogate.and_then(|s| s.max_ood_radius);
        self.v6_surrogate = Some(model);
        self.v6_surrogate_enabled = true;
        self.predict_v6_surrogate();
    }

    /// Only global heads run on a drag. A vertex query or an exact solve would
    /// make the hot path scale with mesh size. Proofs stay independent.
    pub fn predict_v6_surrogate(&mut self) {
        self.v6_surrogate_pred = None;
        if !self.v6_surrogate_enabled {
            return;
        }
        if let Some(model) = &self.v6_surrogate {
            let params = self.effective_params();
            let mut prediction = model.predict_fast(&params, &[]);
            // A declaration can tighten the normalized parameter box, never
            // expand it past the model's training bounds or ensemble checks.
            if let Some(limit) = self.v6_ood_radius
                && self.doc.params.iter().any(|p| {
                    let span = p.max - p.min;
                    span > 0.
                        && f64::from((2. * (params[&p.name] - p.min) / span - 1.).abs()) > limit
                })
            {
                prediction.globals = None;
                prediction.bands_90 = None;
                prediction.ood = true;
                prediction.ood_triggered = true;
                prediction.requires_exact_verify = true;
                prediction.diagnostic = Some(surrogate::SURROGATE_OOD);
            }
            self.v6_surrogate_pred = Some(prediction);
        }
    }
}
