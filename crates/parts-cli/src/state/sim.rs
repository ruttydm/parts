#![forbid(unsafe_code)]

//! Simulation, FEA, multi-physics solvers, topology optimization, autonomous solve,
//! and articulated joint playback on [`AppState`].

use super::{AppState, Tab, working_load_n};
use crate::multiphysics;
use parts_geom::SceneMesh;
use parts_lang::{DagStats, ModelKind, PartDoc};
use parts_proof::Severity;
use parts_sim::{
    DeclaredLoadVerdict, FeaConfig, FilamentKind, MfgFilter, PrintOrientation, SolveObjective,
};
use parts_view::RenderMode;
use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

/// A v2.0 `must` rule that a physics solver answers, taken apart.
#[derive(Debug, Clone, PartialEq)]
pub enum PhysicsRule {
    /// `must keep pcb_soc.die below 75 C`
    Temperature { face: String, max_c: f64 },
    /// `must keep warp below 0.25 mm`
    Warp { max_mm: f64 },
    /// `must resonate above 180 Hz`
    Resonance { min_hz: f64 },
    /// `must survive drop 1.5 m onto concrete`
    Drop { height_m: f64 },
    /// `must pull 2.0 N on mag_lid.magnet`
    Pull { face: String, min_n: f64 },
    /// `must assemble 99.5% across 15..55 C`
    Assembly {
        min_yield_pct: f64,
        range: Option<String>,
    },
}

impl PhysicsRule {
    /// Whether a rule is about physics at all, including the ones [`Self::parse`] can't answer.
    pub fn covers(raw: &str) -> bool {
        let mut words = raw.split_whitespace();
        words.next() == Some("must")
            && matches!(
                words.next(),
                Some("keep" | "resonate" | "survive" | "pull" | "assemble")
            )
    }

    /// `None` for every other rule, and for a unit or a surface the solvers don't model.
    pub fn parse(raw: &str) -> Option<Self> {
        let rule = raw.split('#').next()?;
        let words: Vec<&str> = rule.split_whitespace().collect();
        let number = |word: &str| word.parse::<f64>().ok().filter(|v| v.is_finite());
        match words[..] {
            ["must", "keep", "warp", "below", max, unit] => Some(Self::Warp {
                max_mm: number(max)? * mm_per(unit)?,
            }),
            ["must", "keep", face, "below", max, "C" | "°C"] => Some(Self::Temperature {
                face: face.to_string(),
                max_c: number(max)?,
            }),
            ["must", "resonate", "above", min, "Hz"] => Some(Self::Resonance {
                min_hz: number(min)?,
            }),
            ["must", "survive", "drop", height, unit]
            | ["must", "survive", "drop", height, unit, "onto", "concrete"] => {
                let height_m = number(height)? * mm_per(unit)? / 1000.0;
                // Outside this range the solver would quietly drop it from somewhere else.
                (0.1..=5.0)
                    .contains(&height_m)
                    .then_some(Self::Drop { height_m })
            }
            ["must", "pull", min, "N", "on", face] => Some(Self::Pull {
                face: face.to_string(),
                min_n: number(min)?,
            }),
            ["must", "assemble", min, ref rest @ ..] => {
                let range = match rest {
                    [] => None,
                    ["across", range, "C" | "°C"] => Some(range.to_string()),
                    _ => return None,
                };
                Some(Self::Assembly {
                    min_yield_pct: number(min.strip_suffix('%')?)?,
                    range,
                })
            }
            _ => None,
        }
    }
}

fn mm_per(unit: &str) -> Option<f64> {
    match unit {
        "mm" => Some(1.0),
        "cm" => Some(10.0),
        "m" => Some(1000.0),
        _ => None,
    }
}

impl AppState {
    pub fn run_autonomous_solve(&mut self) {
        match multiphysics::run_parametric_solve(&self.doc, self.solve_objective, 64) {
            Ok(rep) => {
                self.solve_report = Some(rep);
                self.status_toast = self.solve_summary();
            }
            Err(err) => {
                self.status_toast = Some(format!("Solve unavailable: {err}"));
            }
        }
    }

    /// The solve in one line, for the footer of a tab that does not show its card.
    pub fn solve_summary(&self) -> Option<String> {
        let rep = self.solve_report.as_ref()?;
        Some(if rep.converged {
            let change = format!("{:+.1}%", rep.mass_delta_pct).replace('-', "−");
            format!(
                "Converged · Mass {change} · {} fixed",
                rep.constraints_fixed
            )
        } else {
            format!("Best effort · {} evals", rep.evaluations_used)
        })
    }

    pub fn set_solve_objective(&mut self, obj: SolveObjective) {
        self.solve_objective = obj;
        if self.solve_report.is_some() {
            self.run_autonomous_solve();
        }
    }

    pub fn keep_best_solve(&mut self) {
        let Some(best_params) = self.solve_report.as_ref().map(|r| r.best_param_map.clone()) else {
            return;
        };
        if best_params.is_empty() {
            return;
        }
        for (name, val) in best_params {
            self.overrides.insert(name, val);
        }
        self.keep_edits();
    }

    pub(super) fn upload_scalar_field(&mut self, values: Vec<f32>) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_scalar_field(Some(Arc::new(values)));
        }
    }

    pub(super) fn clear_scalar_field(&mut self) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_scalar_field(None);
            vp.dirty = true;
        }
    }

    pub fn refresh_thermal_cfd(&mut self, show_thermal: bool) {
        if !multiphysics::doc_has_thermal_source(&self.doc) {
            self.cht_report = None;
            self.cfd_report = None;
            if matches!(
                self.render_mode(),
                RenderMode::Thermal | RenderMode::FlowVelocity
            ) {
                self.clear_scalar_field();
            }
            return;
        }
        let effective = self.effective_params();
        let bundle = multiphysics::run_thermal_and_cfd(&self.doc, &self.mesh, &effective);
        let field = if show_thermal {
            bundle.cht.thermal_field.vertex_stress_01.clone()
        } else {
            bundle.cfd.velocity_field.vertex_stress_01.clone()
        };
        if (show_thermal && self.render_mode() == RenderMode::Thermal)
            || (!show_thermal && self.render_mode() == RenderMode::FlowVelocity)
        {
            self.upload_scalar_field(field);
        }
        self.cht_report = Some(bundle.cht);
        self.cfd_report = Some(bundle.cfd);
    }

    pub fn refresh_modal(&mut self) {
        let rep = multiphysics::run_modal(&self.doc, &self.mesh);
        if self.render_mode() == RenderMode::ModalMode {
            self.upload_scalar_field(rep.mode_field.vertex_stress_01.clone());
        }
        self.modal_report = Some(rep);
    }

    /// Drops every multi-physics result; the solid they were solved on is gone.
    pub(super) fn clear_physics_reports(&mut self) {
        self.v6_em_report = None;
        self.v6_mpm_report = None;
        self.v6_multiphase_report = None;
        self.v6_battery_report = None;
        self.v6_compressible_report = None;
        self.v6_durability_report = None;
        self.v4_scan_report = None;
        self.v4_scan_source = None;
        self.v4_mold_report = None;
        self.v4_optics_reports.clear();
        self.v4_rf_reports.clear();
        self.circuit_cache.take();
        self.factory_cache.take();
        self.declared_cache.take();
        self.v7_cache = Default::default();
        self.v8_cache = Default::default();
        self.v6_declared_cache.take();
        self.v6_battery_cache.take();
        self.v6_durability_cache.take();
        self.preview_error = None;
        self.cht_report = None;
        self.cfd_report = None;
        self.modal_report = None;
        self.drop_report = None;
        self.mc_report = None;
        self.mag_report = None;
        self.gradients_report = None;
        self.warp_report = None;
        self.topo_report = None;
        self.topo_applied = false;
        self.toolpath_fea_report = None;
        self.toolpath_field_shown = false;
        self.mouse_ear_disks.clear();
    }

    /// Runs manufacturing-aware SIMP topology optimization (`vol_frac = 0.45`, 45° overhang),
    /// projects its density grid onto the active mesh, and switches the viewport to `TopoDensity`.
    pub fn run_topo_optimize(&mut self) {
        let rep = parts_sim::optimize_part_for_doc(
            &self.doc,
            &self.mesh,
            0.45,
            MfgFilter::PrintOverhang {
                max_angle_deg: 45.0,
            },
        );
        let field = multiphysics::project_topo_density_to_field(&rep, &self.mesh);
        self.topo_report = Some(rep);
        self.toolpath_field_shown = false;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.mode = RenderMode::TopoDensity;
            vp.set_scalar_field(Some(Arc::new(field.vertex_stress_01)));
        }
        self.status_toast = self.topo_summary();
    }

    /// The optimizer's result in one line: `−52.3% compliance · vol 45% · 0% overhang`.
    pub fn topo_summary(&self) -> Option<String> {
        let rep = self.topo_report.as_ref()?;
        let change = format!("{:+.1}%", -rep.compliance_reduction_pct).replace('-', "−");
        Some(format!(
            "{change} compliance · vol {:.0}% · {:.0}% overhang",
            rep.achieved_vol_frac * 100.0,
            rep.overhang_violation_pct
        ))
    }

    /// Transfers high-density SIMP load paths from `topo_report` into `slice_options.stress_zones`
    /// and enables graded reinforcement for Build It slicing.
    pub fn apply_topo_to_build(&mut self) {
        if self.topo_report.is_none() {
            self.run_topo_optimize();
        }
        if let Some(ref rep) = self.topo_report {
            let field = multiphysics::project_topo_density_to_field(rep, &self.mesh);
            let zone_count = field.zones.len();
            if zone_count == 0 {
                self.status_toast = Some("No load path is dense enough to reinforce".into());
                return;
            }
            self.slice_options.stress_zones = field.zones;
            self.fea_reinforce_enabled = true;
            self.topo_applied = true;
            self.build_oracle = None;
            if self.tab == Tab::BuildIt {
                self.refresh_slicer_preview();
            }
            self.status_toast = Some(format!(
                "Graded infill follows {zone_count} optimized load path{}",
                if zone_count == 1 { "" } else { "s" }
            ));
        }
    }

    /// Slices with `parts-fab` respecting active Build It slicer options (`seam_style`,
    /// `infill_pattern`, `support_style`, `supports`), extracts toolpath roads & seams, runs
    /// toolpath-exact anisotropic H8 FEA, and renders the seam-aware stress heatmap in the viewport.
    pub fn run_toolpath_fea(&mut self) {
        let bundle = multiphysics::run_toolpath_exact_fea_with_options(
            &self.doc,
            &self.mesh,
            self.sim_inputs.load_n,
            &self.slice_options,
        );
        let stress_01 = bundle.result.per_vertex_stress.vertex_stress_01.clone();
        self.toolpath_fea_report = Some(bundle.result);
        self.toolpath_field_shown = true;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.mode = RenderMode::FeaStress;
            vp.set_scalar_field(Some(Arc::new(stress_01)));
        }
        self.status_toast = self.toolpath_fea_summary();
    }

    /// Recomputes cached toolpath-exact FEA when slicer settings (such as `Scarf` seams,
    /// infill pattern, or support style) change so live Seam SF stays synchronized.
    pub(super) fn refresh_toolpath_fea_if_active(&mut self) {
        if self.toolpath_fea_report.is_none() {
            return;
        }
        let bundle = multiphysics::run_toolpath_exact_fea_with_options(
            &self.doc,
            &self.mesh,
            self.sim_inputs.load_n,
            &self.slice_options,
        );
        let stress_01 = bundle.result.per_vertex_stress.vertex_stress_01.clone();
        self.toolpath_fea_report = Some(bundle.result);
        if self.shows_toolpath_fea()
            && let Ok(mut vp) = self.viewport.lock()
        {
            vp.set_scalar_field(Some(Arc::new(stress_01)));
        }
    }

    /// The toolpath solve in one line, its weakest suspect first:
    /// `Seam SF 3.2× · XY 5.1× · Z 2.4× · 9.8 MPa`.
    pub fn toolpath_fea_summary(&self) -> Option<String> {
        let res = self.toolpath_fea_report.as_ref()?;
        Some(format!(
            "Seam SF {:.1}× · XY {:.1}× · Z {:.1}× · {:.1} MPa",
            res.seam_safety_factor,
            res.xy_safety_factor,
            res.z_safety_factor,
            res.peak_von_mises_mpa
        ))
    }

    /// Whether the model wears the toolpath-exact stress field. Its render mode is the same as
    /// the plain one's, so the mode alone can't tell the two apart.
    pub fn shows_toolpath_fea(&self) -> bool {
        self.toolpath_field_shown
            && self.toolpath_fea_report.is_some()
            && self.render_mode() == RenderMode::FeaStress
    }

    /// Solves what the Try It bench reads out, keeping every result that is still current.
    pub fn refresh_multiphysics_summaries(&mut self) {
        self.solve_modal();
        self.solve_montecarlo();
        let pod = matches!(self.doc.model_kind, ModelKind::ActuatorPod);
        let has_thermal = multiphysics::doc_has_thermal_source(&self.doc);
        if has_thermal {
            self.solve_thermal();
        }
        if pod || !self.doc.magnets.is_empty() {
            self.solve_magnet();
        }
        if has_thermal || self.declares(|rule| matches!(rule, PhysicsRule::Drop { .. })) {
            self.solve_drop();
        }
        if self.gradients_report.is_none() {
            self.refresh_gradients();
        }
    }

    /// Solves only what the file's own `must` rules ask about, so the Code tab can answer them.
    pub(super) fn solve_declared_rules(&mut self) {
        for rule in self.physics_rules() {
            match rule {
                PhysicsRule::Temperature { .. } => {
                    if !self.doc.heat_sources.is_empty() {
                        self.solve_thermal();
                    }
                }
                PhysicsRule::Warp { .. } => {
                    if self.warp_report.is_none() {
                        self.warp_report = Some(multiphysics::run_warpage(&self.doc, &self.mesh));
                    }
                }
                PhysicsRule::Resonance { .. } => self.solve_modal(),
                PhysicsRule::Drop { .. } => self.solve_drop(),
                PhysicsRule::Pull { .. } => self.solve_magnet(),
                PhysicsRule::Assembly { .. } => self.solve_montecarlo(),
            }
        }
    }

    fn solve_modal(&mut self) {
        if self.modal_report.is_none() {
            self.modal_report = Some(multiphysics::run_modal(&self.doc, &self.mesh));
        }
    }

    fn solve_montecarlo(&mut self) {
        if self.mc_report.is_none() {
            let effective = self.effective_params();
            self.mc_report = Some(multiphysics::run_montecarlo(
                &self.doc, &effective, &self.cal, 1_000,
            ));
        }
    }

    fn solve_thermal(&mut self) {
        if !multiphysics::doc_has_thermal_source(&self.doc) {
            self.cht_report = None;
            self.cfd_report = None;
            return;
        }
        if self.cht_report.is_none() {
            let effective = self.effective_params();
            let bundle = multiphysics::run_thermal_and_cfd(&self.doc, &self.mesh, &effective);
            self.cht_report = Some(bundle.cht);
            self.cfd_report = Some(bundle.cfd);
        }
    }

    fn solve_magnet(&mut self) {
        if self.mag_report.is_none() {
            let effective = self.effective_params();
            self.mag_report = Some(multiphysics::run_magnetics(&self.doc, &effective).pull);
        }
    }

    fn solve_drop(&mut self) {
        if self.drop_report.is_none() {
            let effective = self.effective_params();
            self.drop_report = Some(multiphysics::run_drop_test(
                &self.doc,
                &self.mesh,
                &effective,
                self.drop_height_m(),
            ));
        }
    }

    /// Which parameter buys the most margin at the load on the bench.
    fn refresh_gradients(&mut self) {
        self.gradients_report = Some(multiphysics::run_gradients(
            &self.doc,
            &self.mesh,
            self.sim_inputs.load_n,
        ));
    }

    /// The multi-physics rules this file declares, in file order.
    pub fn physics_rules(&self) -> Vec<PhysicsRule> {
        let rules = self.doc.must_rules.iter();
        rules.filter_map(|r| PhysicsRule::parse(&r.raw)).collect()
    }

    fn declares(&self, wanted: fn(&PhysicsRule) -> bool) -> bool {
        self.physics_rules().iter().any(wanted)
    }

    /// The height the drop test runs at: the first one the file declares, or 1.5 m.
    pub fn drop_height_m(&self) -> f64 {
        self.physics_rules()
            .iter()
            .find_map(|rule| match rule {
                PhysicsRule::Drop { height_m } => Some(*height_m),
                _ => None,
            })
            .unwrap_or(1.5)
    }

    /// Answers one multi-physics rule from the solved reports, with the number behind the answer.
    /// `None` when nothing has been solved for it, or it names something the solvers don't cover:
    /// unknown never reads as a pass.
    pub fn judge_rule(&self, rule: &PhysicsRule) -> Option<(Severity, String)> {
        // A missed rule fails, unless the proof engine has already called the same face a near
        // miss: the badge and the check beside it say one thing.
        let verdict = |holds: bool, near: bool| match (holds, near) {
            (true, _) => Severity::Pass,
            (false, true) => Severity::Warn,
            (false, false) => Severity::Fail,
        };
        let near_miss = |face: &str, unit: &str| {
            self.proof.checks.iter().any(|c| {
                c.severity == Severity::Warn
                    && c.face.as_deref() == Some(face)
                    && c.limit.trim_end().ends_with(unit)
            })
        };
        match rule {
            PhysicsRule::Temperature { face, max_c } => {
                let cht = self.cht_report.as_ref()?;
                // The solver follows the first heat source and the housing wall around it.
                let source = self.doc.heat_sources.first()?;
                let temp_c = if source.target_face == *face {
                    cht.max_soc_c
                } else if face.ends_with(".wall") {
                    cht.max_wall_c
                } else {
                    return None;
                };
                Some((
                    verdict(temp_c <= *max_c, near_miss(face, "°C")),
                    format!("{temp_c:.1} °C"),
                ))
            }
            PhysicsRule::Warp { max_mm } => {
                let lift_mm = f64::from(self.warp_report.as_ref()?.max_corner_lift_mm);
                Some((
                    verdict(lift_mm <= *max_mm, false),
                    format!("{lift_mm:.2} mm"),
                ))
            }
            PhysicsRule::Resonance { min_hz } => {
                let hz = self.modal_report.as_ref()?.fundamental_hz;
                Some((verdict(hz >= *min_hz, false), format!("{hz:.0} Hz")))
            }
            PhysicsRule::Drop { height_m } => {
                let drop = self.drop_report.as_ref()?;
                if (height_m - self.drop_height_m()).abs() > 1e-6 {
                    return None;
                }
                // Between 1× and the engine's own floor the bosses hold, but only just.
                Some((
                    verdict(drop.passed, drop.boss_shear_sf >= 1.0),
                    format!("{:.2}×", drop.boss_shear_sf),
                ))
            }
            PhysicsRule::Pull { face, min_n } => {
                let mag = self.mag_report.as_ref()?;
                if self.doc.magnets.first()?.target_face != *face {
                    return None;
                }
                Some((
                    verdict(mag.pull_force_n >= *min_n, near_miss(face, " N")),
                    format!("{:.1} N", mag.pull_force_n),
                ))
            }
            PhysicsRule::Assembly {
                min_yield_pct,
                range,
            } => {
                let mc = self.mc_report.as_ref()?;
                if range.as_ref().is_some_and(|range| !mc.name.contains(range)) {
                    return None;
                }
                let severity = match verdict(mc.assembly_yield_pct >= *min_yield_pct, false) {
                    Severity::Pass if mc.cpk < 1.0 => Severity::Warn,
                    severity => severity,
                };
                Some((severity, format!("{:.1}%", mc.assembly_yield_pct)))
            }
        }
    }

    /// The top of the Try It load slider: past any declared load, with room to find the limit.
    pub fn max_load_n(&self) -> f32 {
        (working_load_n(&self.doc) * 2.5).max(120.0).round()
    }

    pub fn set_load_n(&mut self, load_n: f32) {
        self.finish_v6_drag();
        let load_n = load_n.clamp(10., self.max_load_n());
        if self.sim_inputs.load_n != load_n {
            self.clear_v6_surrogate();
        }
        self.sim_inputs.load_n = load_n;
        // Solved at the old load.
        self.toolpath_fea_report = None;
        self.toolpath_field_shown = false;
        let effective = self.effective_params();
        self.sim = parts_sim::simulate(&self.doc, &self.mesh, &effective, &self.sim_inputs);
        if self.tab == Tab::TryIt
            || self.render_mode() == RenderMode::FeaStress
            || self.fea_reinforce_enabled
        {
            self.refresh_fea();
            self.gradients_report = None;
            if self.tab == Tab::TryIt {
                self.refresh_gradients();
            }
            if self.fea_reinforce_enabled && self.tab == Tab::BuildIt {
                self.refresh_slicer_preview();
            }
        } else {
            self.fea_result = None;
            self.gradients_report = None;
        }
    }

    /// Whether the active model has an articulated built-in or declarative kinematic joint.
    pub fn has_articulated_joint(&self) -> bool {
        matches!(
            self.doc.model_kind,
            ModelKind::CableClip | ModelKind::GearedLatch
        ) || self
            .doc
            .joints
            .iter()
            .any(|j| !j.kind.eq_ignore_ascii_case("fixed"))
    }

    /// Min/max motion range for the active joint (degrees for revolute/helical, mm for prismatic).
    pub fn joint_range_deg(&self) -> (f32, f32) {
        match self.doc.model_kind {
            ModelKind::GearedLatch => (0.0, 95.0),
            ModelKind::CableClip => (0.0, 45.0),
            _ => {
                if let Some(j) = self
                    .doc
                    .joints
                    .iter()
                    .find(|j| !j.kind.eq_ignore_ascii_case("fixed"))
                    && (j.range_max - j.range_min).abs() > 1e-3
                {
                    (j.range_min, j.range_max)
                } else {
                    (0.0, 90.0)
                }
            }
        }
    }

    pub fn toggle_joint_playback(&mut self) {
        self.joint_playing = !self.joint_playing;
        self.status_toast = Some(if self.joint_playing {
            "Joint playback running".into()
        } else {
            "Joint playback paused".into()
        });
    }

    /// Smoothly advances `sim_inputs.latch_angle_deg` across the active model's joint range,
    /// oscillating cleanly between `[range_min, range_max]` at smooth 60 fps without re-running
    /// expensive FEA / SIMP solvers on every animation tick.
    pub fn step_joint_playback(&mut self, dt_sec: f32) {
        if !self.has_articulated_joint() {
            self.joint_playing = false;
            return;
        }
        let (lo, hi) = self.joint_range_deg();
        let span = (hi - lo).max(1.0);
        let speed = span * 0.45;
        let dt = dt_sec.clamp(0.0, 0.25);
        let mut next = self.sim_inputs.latch_angle_deg + self.joint_play_dir * speed * dt;
        if next >= hi {
            next = hi;
            self.joint_play_dir = -1.0;
        } else if next <= lo {
            next = lo;
            self.joint_play_dir = 1.0;
        }
        self.clear_v6_surrogate();
        self.sim_inputs.latch_angle_deg = next;
        self.rebuild_geometry_only_for_playback();
    }

    /// Lightweight geometry-only mesh update used during continuous `Play` joint articulation
    /// so cached FEA / SIMP readouts stay visible without stalling the 60 fps animation loop.
    pub fn rebuild_geometry_only_for_playback(&mut self) {
        let t0 = Instant::now();
        let built = match &self.doc.model_kind {
            ModelKind::External(path) => {
                parts_geom::load_external_cad(path).map(|m| (m, DagStats::default()))
            }
            _ => parts_lang::build_scene_incremental(
                &self.doc,
                &self.overrides,
                self.sim_inputs.latch_angle_deg,
                &mut self.dag_cache,
            ),
        };
        if let Ok((mesh, dag_stats)) = built {
            let mesh = Arc::new(mesh);
            let effective = self.effective_params();
            self.dag_stats = dag_stats;
            self.sim = parts_sim::simulate(&self.doc, &mesh, &effective, &self.sim_inputs);
            self.mesh = mesh.clone();
            if let Ok(mut vp) = self.viewport.lock() {
                let part_count = mesh.parts.len();
                if vp.hidden_parts.len() != part_count {
                    vp.hidden_parts.resize(part_count, false);
                }
                vp.mesh = mesh;
                vp.mesh_rev = vp.mesh_rev.wrapping_add(1);
                vp.dirty = true;
            }
            self.rebuild_ms = t0.elapsed().as_secs_f32() * 1000.0;
        }
    }

    pub fn set_latch_angle(&mut self, deg: f32) {
        let (lo, hi) = match self.doc.model_kind {
            ModelKind::CableClip | ModelKind::GearedLatch => (0.0, 95.0),
            _ => self.joint_range_deg(),
        };
        let angle = deg.clamp(lo, hi);
        if self.sim_inputs.latch_angle_deg != angle {
            self.clear_v6_surrogate();
        }
        self.sim_inputs.latch_angle_deg = angle;
        self.rebuild_geometry();
    }

    pub fn refresh_fea(&mut self) {
        let cfg = FeaConfig {
            material: self.fea_material,
            orientation: self.fea_orientation,
            wall_loops: self.slice_options.wall_loops.max(1) as u32,
            infill_density: self.slice_options.infill_density.clamp(0.15, 1.0),
            creep_hours: self.creep_hours,
            load_n: self.sim_inputs.load_n,
            target_voxels_longest: 16,
        };
        let res = parts_sim::solve_h8_mesh_fea(&self.doc, &self.mesh, &cfg);
        if self.render_mode() == RenderMode::FeaStress
            && let Ok(mut vp) = self.viewport.lock()
        {
            vp.stress_values = Some(Arc::new(res.stress_field.vertex_stress_01.clone()));
            vp.stress_rev = vp.stress_rev.wrapping_add(1);
            vp.dirty = true;
            self.toolpath_field_shown = false;
        }
        self.orient_rec = Some(parts_fab::recommend_orientation(
            &self.mesh,
            &res.stress_field.zones,
        ));
        if self.fea_reinforce_enabled && !self.topo_applied {
            self.slice_options.stress_zones = res.stress_field.zones.clone();
        }
        self.fea_result = Some(res);
    }

    pub fn refresh_try_it(&mut self) {
        let effective = self.effective_params();
        let report =
            parts_sim::run_try_it_suite(&self.doc, &self.mesh, &effective, &self.sim_inputs);
        let len = report.trajectory.len();
        if len > 0 {
            self.xpbd_frame_idx = self.xpbd_frame_idx.min(len - 1);
        } else {
            self.xpbd_frame_idx = 0;
        }
        self.try_it_suite = Some(report);
        self.refresh_multiphysics_summaries();
    }

    pub fn set_fea_orientation(&mut self, orientation: PrintOrientation) {
        if self.fea_orientation == orientation {
            return;
        }
        self.fea_orientation = orientation;
        self.refresh_fea();
    }

    pub fn set_fea_material(&mut self, material: FilamentKind) {
        if self.fea_material == material {
            return;
        }
        self.fea_material = material;
        self.refresh_fea();
    }

    pub fn set_creep_hours(&mut self, hours: f32) {
        let clamped = hours.clamp(0.0, 50_000.0);
        if (self.creep_hours - clamped).abs() < 1e-3 {
            return;
        }
        self.creep_hours = clamped;
        self.refresh_fea();
    }

    pub fn step_xpbd_frame(&mut self) {
        if self.try_it_suite.is_none() {
            self.refresh_try_it();
        }
        let next_angle = {
            let Some(suite) = self.try_it_suite.as_ref() else {
                return;
            };
            if suite.trajectory.is_empty() {
                return;
            }
            self.xpbd_frame_idx = (self.xpbd_frame_idx + 1) % suite.trajectory.len();
            let frame = &suite.trajectory[self.xpbd_frame_idx];
            frame
                .angles_deg
                .get("latch")
                .or_else(|| frame.angles_deg.get("latch_pawl"))
                .or_else(|| frame.angles_deg.get("drive_gear"))
                .copied()
        };
        if let Some(angle) = next_angle
            && matches!(
                self.doc.model_kind,
                ModelKind::CableClip | ModelKind::GearedLatch
            )
        {
            self.sim_inputs.latch_angle_deg = angle.abs().clamp(0.0, 95.0);
            if let Ok((mesh, dag_stats)) = parts_lang::build_scene_incremental(
                &self.doc,
                &self.overrides,
                self.sim_inputs.latch_angle_deg,
                &mut self.dag_cache,
            ) {
                let mesh = Arc::new(mesh);
                self.dag_stats = dag_stats;
                self.mesh = mesh.clone();
                if let Ok(mut vp) = self.viewport.lock() {
                    vp.mesh = mesh;
                    vp.mesh_rev = vp.mesh_rev.wrapping_add(1);
                    vp.dirty = true;
                }
            }
        }
    }
}

pub fn compute_declared_hold_verdicts(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> Vec<(String, DeclaredLoadVerdict)> {
    parts_proof::extract_must_hold_rules(doc)
        .into_iter()
        .map(|spec| {
            let verdict = parts_sim::evaluate_declared_load_with_params(
                doc,
                mesh,
                params,
                spec.force_n,
                spec.min_safety_factor,
                latch_deg,
            );
            (spec.raw, verdict)
        })
        .collect()
}

/// Vertex fields are projected from the nearest sample on the same face (scan)
/// or in the selected cavity (fill). Median splits avoid quadratic projection.
type Sample = ([f32; 3], f32);
fn partition(samples: &mut [Sample], axis: usize) {
    if samples.len() < 2 {
        return;
    }
    let (a, _, b) =
        samples.select_nth_unstable_by(samples.len() / 2, |x, y| x.0[axis].total_cmp(&y.0[axis]));
    partition(a, (axis + 1) % 3);
    partition(b, (axis + 1) % 3);
}
fn nearest(samples: &[Sample], point: [f32; 3], axis: usize, best: &mut (f32, f32)) {
    if samples.is_empty() {
        return;
    }
    let (a, b) = samples.split_at(samples.len() / 2);
    let (p, v) = b[0];
    let d = parts_geom::Vec3::from_array(p)
        .sub(parts_geom::Vec3::from_array(point))
        .len_sq();
    if d < best.0 {
        *best = (d, v)
    }
    let delta = point[axis] - p[axis];
    let (near, far) = if delta < 0. {
        (a, &b[1..])
    } else {
        (&b[1..], a)
    };
    nearest(near, point, (axis + 1) % 3, best);
    if delta * delta < best.0 {
        nearest(far, point, (axis + 1) % 3, best)
    }
}

pub(crate) fn project(
    mesh: &SceneMesh,
    mut groups: BTreeMap<u32, Vec<Sample>>,
    by_face: bool,
) -> Vec<f32> {
    for samples in groups.values_mut() {
        partition(samples, 0)
    }
    mesh.vertices
        .iter()
        .map(|v| {
            let key = if by_face { v.face_id } else { v.part_id };
            if let Some(samples) = groups.get(&key) {
                let mut best = (f32::INFINITY, if by_face { 0.5 } else { 0. });
                nearest(samples, v.pos, 0, &mut best);
                best.1.clamp(0., 1.)
            } else if by_face {
                0.5
            } else {
                // Sentinel for unsimulated assembly context parts (e.g. non-molded parts in MoldFill).
                -1.0
            }
        })
        .collect()
}

/// Discovers a sibling real scan file next to a `.parts` file (`<stem>.scan.ply`, `<stem>.ply`,
/// `<stem>.scan.xyz`, `<stem>.scan.csv`, `<stem>.scan.stl`), if present.
pub(crate) fn discover_sibling_scan(doc: &PartDoc) -> Option<std::path::PathBuf> {
    let source = doc.source_path.as_ref()?;
    let parent = source.parent()?;
    let stem = source.file_stem()?.to_str()?;
    for suffix in ["scan.ply", "ply", "scan.xyz", "scan.csv", "scan.stl"] {
        let candidate = parent.join(format!("{stem}.{suffix}"));
        if candidate.is_file() {
            return Some(candidate);
        }
    }
    None
}

#[derive(Default)]
pub(crate) struct V4Preview {
    pub values: Vec<f32>,
    pub rays: Vec<parts_view::RaySegment>,
    pub cone: Option<parts_view::ClearanceCone>,
    pub scan: Option<parts_proof::ScanDiffReport>,
    pub scan_source: Option<String>,
    pub mold: Option<parts_fab::MoldToolingResult>,
    pub optics: Vec<parts_view::OpticsReport>,
    pub rf: Vec<parts_view::RfKeepoutReport>,
}
impl V4Preview {
    pub fn compute(mode: RenderMode, doc: &PartDoc, mesh: &SceneMesh) -> Result<Self, String> {
        use crate::cli::{V4Args, lab_sim_v4, physics_factory_v4};
        let mut preview = Self::default();
        match mode {
            RenderMode::MetrologyDev => {
                let (r, scan_source) = if let Some(scan_path) = discover_sibling_scan(doc) {
                    let cloud = parts_proof::load_point_cloud(&scan_path)?;
                    let report = parts_proof::run_scan_diff(
                        mesh,
                        &cloud,
                        &parts_proof::ScanDiffOptions {
                            tolerance_mm: 0.10,
                            ..Default::default()
                        },
                    );
                    let label = scan_path
                        .file_name()
                        .and_then(|n| n.to_str())
                        .map(str::to_string)
                        .unwrap_or_else(|| scan_path.display().to_string());
                    (report, Some(label))
                } else {
                    (lab_sim_v4::synthetic(mesh, 0.10), None)
                };
                if r.points.is_empty() {
                    return Err(format!("#METROLOGY! {:?}", r.diagnostics));
                }
                let mut groups = BTreeMap::<_, Vec<_>>::new();
                for p in &r.points {
                    groups
                        .entry(p.face_id)
                        .or_default()
                        .push((p.nominal.to_array(), 0.5 + p.signed_dev_mm / 0.2));
                }
                preview.values = project(mesh, groups, true);
                preview.scan = Some(r);
                preview.scan_source = scan_source;
            }
            RenderMode::MoldFill => return super::fab::mold_preview(doc, mesh),
            RenderMode::OpticsRf => {
                let args = V4Args::default();
                for s in physics_factory_v4::sensors(&args, doc, mesh)? {
                    preview.cone.get_or_insert(s.cone);
                    preview.rays.extend(s.report.ray_overlay());
                    preview.optics.push(s.report);
                }
                for (_, _, r) in physics_factory_v4::antennas(&args, doc, mesh)? {
                    preview.rays.extend_from_slice(&r.rays);
                    preview.rf.push(r);
                }
            }
            _ => return Err("unsupported preview mode".into()),
        }
        Ok(preview)
    }
}

impl AppState {
    /// The `mold`, `circuit`, `optics`, `rf` and `factory` blocks of the file, read once per build.
    pub fn v4_declarations(&self) -> &parts_lang::V4Declarations {
        self.declared_cache
            .get_or_init(|| parts_lang::parse_v4_declarations(&self.doc.source))
    }
    fn circuit_result(&self) -> &Result<parts_sim::CircuitPowerReport, String> {
        self.circuit_cache.get_or_init(|| {
            crate::cli::lab_sim_v4::power(&Default::default(), &self.doc, &self.mesh)
        })
    }
    pub fn v4_circuit_report(&self) -> Option<&parts_sim::CircuitPowerReport> {
        self.circuit_result().as_ref().ok()
    }
    /// Why the circuit could not be solved, so that a declared one never goes quiet.
    pub fn v4_circuit_error(&self) -> Option<&str> {
        self.circuit_result().as_ref().err().map(String::as_str)
    }
    pub fn run_v4_metrology_preview(&mut self) {
        self.set_render_mode(RenderMode::MetrologyDev);
    }
    pub fn run_v4_optics_rf_preview(&mut self) {
        self.set_render_mode(RenderMode::OpticsRf);
    }
    pub(super) fn refresh_v4(&mut self, mode: RenderMode) {
        self.preview_error = None;
        let p = match V4Preview::compute(mode, &self.doc, &self.mesh) {
            Ok(p) => p,
            Err(e) => {
                self.preview_error = Some(e.clone());
                self.status_toast = Some(e);
                V4Preview::default()
            }
        };
        if let Ok(mut vp) = self.viewport.lock() {
            vp.clear_cam_stock_preview();
            vp.set_custom_vertex_scalars(&p.values);
            vp.set_ray_overlay(&p.rays);
            vp.set_clearance_cone(p.cone);
            if p.cone.is_some() {
                vp.fit_clearance(parts_view::ViewPreset::Iso);
            }
        }
        self.v4_scan_report = p.scan;
        self.v4_scan_source = p.scan_source;
        self.v4_mold_report = p.mold;
        self.v4_optics_reports = p.optics;
        self.v4_rf_reports = p.rf;
    }
}
