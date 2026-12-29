use crate::multiphysics;
use crate::theme::{Palette, ThemePreset, omarchy_colors_path};
use parts_fab::{
    AssemblyGuide, CncPostProcessor, DrawingOptions, FabReport, GcodeOracleReport, InfillPattern,
    LayerToolpath, MouseEarDisk, OrientationRecommendation, PlateLayout, SeamStyle,
    SheetUnfoldReport, SliceOptions, SupportStyle,
};
use parts_geom::{
    BoreDrift, DiffTag, HarnessReport, PmiKind, SceneMesh, StepPmiAnnotation, StepStyleColor,
    SurfaceKind, Vec3,
};
use parts_lang::{DagCache, DagStats, ModelKind, PartDoc, ReviewPin, SidecarView};
use parts_proof::{
    CalibrationProfile, CncDfmConfig, CncDfmReport, CncMachineMode, CncMaterial, MonteCarloReport,
    ProofReport, Severity,
};
use parts_sim::{
    ChtReport, DeclaredLoadVerdict, DropTestReport, FeaConfig, FeaResult, FilamentKind,
    LbmDuctReport, MagnetPullReport, MfgFilter, ModalVibrationReport, ModelGradientReport,
    PrintOrientation, SimInputs, SimReport, SolveObjective, SolveReport, ToolpathFeaResult,
    TopoOptReport, TryItSuiteReport, WarpReport,
};

/// Alias for [`parts_sim::ModalVibrationReport`] exposed on [`AppState`].
pub type ModalReport = ModalVibrationReport;
use parts_view::{CaliperMeasurement, RenderMode, SectionAxis, ViewPreset, ViewportState};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::{Instant, SystemTime};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffLineKind {
    Context,
    Added,
    Removed,
    HunkHeader,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CodeDiffLine {
    pub kind: DiffLineKind,
    pub old_line: Option<usize>,
    pub new_line: Option<usize>,
    pub text: String,
}

/// What the Code tab's changes are measured against.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodeDiffBase {
    /// Edits not yet written to the file.
    KeptFile,
    /// The file on disk against the last commit.
    GitHead,
}

/// The figures behind the `Changes` view: the unsaved edits measured against the kept file.
#[derive(Debug, Clone)]
pub struct ChangeReport {
    pub iou: f32,
    /// Bores in printed parts whose axis moved.
    pub bores_shifted: usize,
    /// Bores in printed parts that kept their axis but changed diameter.
    pub bores_resized: usize,
    /// Every cylindrical face that moved or changed size, bought hardware included.
    pub drifts: Vec<BoreDrift>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    View,
    Code,
    TryIt,
    BuildIt,
}

impl Tab {
    pub const ALL: [Self; 4] = [Self::View, Self::Code, Self::TryIt, Self::BuildIt];

    pub fn label(self) -> &'static str {
        match self {
            Self::View => "View",
            Self::Code => "Code",
            Self::TryIt => "Try It",
            Self::BuildIt => "Build It",
        }
    }

    pub fn from_str_name(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "view" | "1" => Some(Self::View),
            "code" | "2" => Some(Self::Code),
            "try" | "try-it" | "tryit" | "3" => Some(Self::TryIt),
            "build" | "build-it" | "buildit" | "4" => Some(Self::BuildIt),
            _ => None,
        }
    }
}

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

/// Where the Build It scrubber stands: a layer of the build plate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlateLayer {
    pub index: usize,
    pub total: usize,
    pub z_mm: f32,
}

pub struct AppState {
    pub active_sample: usize,
    pub external_path: Option<PathBuf>,
    pub doc: PartDoc,
    pub source_error: Option<String>,
    /// `source_error` came from building the solid rather than from reading the source, so the
    /// next solid that builds clears it.
    build_failed: bool,
    pub overrides: BTreeMap<String, f32>,
    pub dag_cache: DagCache,
    pub dag_stats: DagStats,
    pub mesh: Arc<SceneMesh>,
    pub proof: ProofReport,
    pub cnc_dfm: CncDfmReport,
    pub sheet_unfold: SheetUnfoldReport,
    pub declared_hold_verdicts: Vec<(String, DeclaredLoadVerdict)>,
    pub sim: SimReport,
    pub fab: FabReport,
    pub slice_options: SliceOptions,
    pub layer_toolpath: Option<LayerToolpath>,
    pub plate_layout: Option<PlateLayout>,
    /// The oracle's verdict on the G-code of the one layer on screen.
    pub gcode_oracle: Option<GcodeOracleReport>,
    /// Its verdict on the whole build, known once that has been exported and dropped as soon as
    /// anything that shapes the G-code changes.
    pub build_oracle: Option<GcodeOracleReport>,
    pub active_plate: usize,
    pub gcode_show_travel: bool,
    pub cal: CalibrationProfile,
    pub sidecar: SidecarView,
    pub selected_face: Option<u32>,
    pub hovered_face: Option<u32>,
    pub highlighted_code_line: Option<usize>,
    pub code_show_diff: bool,
    pub code_diff_lines: Vec<CodeDiffLine>,
    pub code_diff_base: CodeDiffBase,
    /// Measured only while the `Changes` view is showing unsaved edits.
    pub changes: Option<ChangeReport>,
    /// The kept file's solid and the latch angle it was built at.
    baseline: Option<(f32, Arc<SceneMesh>)>,
    pub viewport: Arc<Mutex<ViewportState>>,
    pub viewport_rect: [f32; 4],
    pub tab: Tab,
    pub theme_preset: ThemePreset,
    pub palette: Palette,
    pub sim_inputs: SimInputs,
    pub fea_orientation: PrintOrientation,
    pub fea_material: FilamentKind,
    pub creep_hours: f32,
    pub fea_result: Option<FeaResult>,
    pub try_it_suite: Option<TryItSuiteReport>,
    pub cht_report: Option<ChtReport>,
    pub cfd_report: Option<LbmDuctReport>,
    pub modal_report: Option<ModalReport>,
    pub drop_report: Option<DropTestReport>,
    pub mc_report: Option<MonteCarloReport>,
    pub mag_report: Option<MagnetPullReport>,
    pub gradients_report: Option<ModelGradientReport>,
    pub warp_report: Option<WarpReport>,
    pub topo_report: Option<TopoOptReport>,
    /// `slice_options.stress_zones` holds the load paths of `topo_report`, not the FEA peaks.
    pub topo_applied: bool,
    pub toolpath_fea_report: Option<ToolpathFeaResult>,
    /// The stress colours on the model come from `toolpath_fea_report`, not from `fea_result`.
    toolpath_field_shown: bool,
    pub cam_bundle: Option<multiphysics::CamSuiteBundle>,
    pub cam_post: CncPostProcessor,
    pub cam_sim_progress: f32,
    pub solve_report: Option<SolveReport>,
    pub solve_objective: SolveObjective,
    pub harness_report: Option<HarnessReport>,
    pub pre_warp_enabled: bool,
    pub mouse_ears_enabled: bool,
    pub mouse_ear_disks: Vec<MouseEarDisk>,
    pub caliper_mode: bool,
    pub caliper_anchor_face: Option<u32>,
    pub caliper_measurement: Option<CaliperMeasurement>,
    pub joint_playing: bool,
    joint_play_dir: f32,
    pub last_play_secs: f64,
    pub xpbd_frame_idx: usize,
    pub orient_rec: Option<OrientationRecommendation>,
    pub fea_reinforce_enabled: bool,
    pub assembly_guide: Option<AssemblyGuide>,
    pub active_guide_step: Option<usize>,
    pub layer_frac: f32,
    pub rebuild_ms: f32,
    pub status_toast: Option<String>,
    /// When the poll first saw the copy confirmation, which leaves on its own.
    copied_since: Option<f64>,
    pub drag_last: [f32; 2],
    pub file_mtime: Option<SystemTime>,
    pub omarchy_mtime: Option<SystemTime>,
    pub last_poll_secs: f64,
}

/// The footer's answer to a copy, and how long it stays.
const COPIED: &str = "Copied to clipboard";
const COPIED_SECS: f64 = 3.0;

impl AppState {
    pub fn new_default() -> Self {
        Self::new_with_sample(0, ThemePreset::Omarchy)
    }

    pub fn new_with_sample(sample_idx: usize, theme_preset: ThemePreset) -> Self {
        let palette = theme_preset.resolve();
        let cal = parts_proof::default_calibration();
        let (doc, source_error, sidecar, file_mtime) = load_sample_doc(sample_idx);
        let mesh = Arc::new(SceneMesh::default());
        let viewport = Arc::new(Mutex::new(ViewportState::new(mesh.clone())));
        let mut slice_options = SliceOptions::for_doc(&doc);
        slice_options.vertical_bore_undersize_mm = cal
            .vertical_bore
            .map(|b| b.undersize_mm)
            .unwrap_or(cal.xy_hole_shrink_mm);
        let fea_material = FilamentKind::from_material_str(&doc.material);
        let cam_post = multiphysics::cam_options_for_doc(&doc, None).post;
        let empty_params = BTreeMap::new();
        let mut state = Self {
            active_sample: sample_idx.min(6),
            external_path: None,
            doc: doc.clone(),
            source_error,
            build_failed: false,
            overrides: BTreeMap::new(),
            dag_cache: DagCache::new(),
            dag_stats: DagStats::default(),
            mesh: mesh.clone(),
            proof: parts_proof::evaluate(&doc, &mesh, &empty_params, &cal),
            cnc_dfm: placeholder_cnc_dfm(),
            sheet_unfold: compute_sheet_unfold_for_doc(&doc, &mesh, &empty_params),
            declared_hold_verdicts: compute_declared_hold_verdicts(&doc, &mesh, &empty_params, 0.0),
            sim: parts_sim::simulate(&doc, &mesh, &empty_params, &working_inputs(&doc)),
            fab: parts_fab::plan_build(&doc, &mesh, 0.58),
            slice_options,
            layer_toolpath: None,
            plate_layout: None,
            gcode_oracle: None,
            build_oracle: None,
            active_plate: 0,
            gcode_show_travel: false,
            cal,
            sidecar,
            selected_face: None,
            hovered_face: None,
            highlighted_code_line: None,
            code_show_diff: false,
            code_diff_lines: Vec::new(),
            code_diff_base: CodeDiffBase::KeptFile,
            changes: None,
            baseline: None,
            viewport,
            viewport_rect: [0.0; 4],
            tab: Tab::View,
            theme_preset,
            palette,
            sim_inputs: working_inputs(&doc),
            fea_orientation: PrintOrientation::UprightZ,
            fea_material,
            creep_hours: 0.0,
            fea_result: None,
            try_it_suite: None,
            cht_report: None,
            cfd_report: None,
            modal_report: None,
            drop_report: None,
            mc_report: None,
            mag_report: None,
            gradients_report: None,
            warp_report: None,
            topo_report: None,
            topo_applied: false,
            toolpath_fea_report: None,
            toolpath_field_shown: false,
            cam_bundle: None,
            cam_post,
            cam_sim_progress: 0.65,
            solve_report: None,
            solve_objective: SolveObjective::MinimizeMass,
            harness_report: None,
            pre_warp_enabled: false,
            mouse_ears_enabled: false,
            mouse_ear_disks: Vec::new(),
            caliper_mode: false,
            caliper_anchor_face: None,
            caliper_measurement: None,
            joint_playing: false,
            joint_play_dir: 1.0,
            last_play_secs: 0.0,
            xpbd_frame_idx: 0,
            orient_rec: None,
            fea_reinforce_enabled: false,
            assembly_guide: None,
            active_guide_step: None,
            layer_frac: 0.58,
            rebuild_ms: 0.0,
            status_toast: None,
            copied_since: None,
            drag_last: [0.0; 2],
            file_mtime,
            omarchy_mtime: omarchy_colors_path().and_then(|p| file_mtime_of(&p)),
            last_poll_secs: 0.0,
        };
        state.sync_viewport_theme();
        state.rebuild_geometry_and_frame_camera(true);
        state.ensure_demo_pins_if_in_memory();
        state.refresh_code_diff();
        state
    }

    pub fn from_target(target: Option<&str>, theme_preset: ThemePreset) -> Result<Self, String> {
        let Some(target) = target else {
            return Ok(Self::new_with_sample(0, theme_preset));
        };
        let lower = target.to_ascii_lowercase();
        if !Path::new(target).exists() {
            if lower == "bearing-block" || lower == "bearing-block.parts" {
                return Ok(Self::new_with_sample(0, theme_preset));
            }
            if lower == "cable-clip" || lower == "cable-clip.parts" {
                return Ok(Self::new_with_sample(1, theme_preset));
            }
            if lower == "electronics-enclosure" || lower == "electronics-enclosure.parts" {
                return Ok(Self::new_with_sample(2, theme_preset));
            }
            if lower == "geared-latch" || lower == "geared-latch.parts" {
                return Ok(Self::new_with_sample(3, theme_preset));
            }
            if lower == "servo-bracket"
                || lower == "servo-bracket.parts"
                || lower == "cnc-bracket"
                || lower == "cnc-bracket.parts"
            {
                return Ok(Self::new_with_sample(4, theme_preset));
            }
            if lower == "actuator-pod" || lower == "actuator-pod.parts" || lower == "pod" {
                return Ok(Self::new_with_sample(5, theme_preset));
            }
            if lower == "rover-actuator" || lower == "rover-actuator.parts" || lower == "rover" {
                return Ok(Self::new_with_sample(6, theme_preset));
            }
        }
        let path = resolve_existing_path(target)?;
        let (mut doc, sidecar, file_mtime) = load_doc_from_path(&path)?;
        let palette = theme_preset.resolve();
        let cal = parts_proof::default_calibration();
        let mesh = Arc::new(SceneMesh::default());
        let viewport = Arc::new(Mutex::new(ViewportState::new(mesh.clone())));
        let file_name = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if file_name == "geared-latch.parts"
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::GearedLatch;
        }
        if file_name == "servo-bracket.parts"
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::ServoBracket;
        }
        if file_name == "actuator-pod.parts"
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::ActuatorPod;
        }
        let (active_sample, external_path) = match (&doc.model_kind, file_name.as_str()) {
            (ModelKind::BearingBlock, "bearing-block.parts") => (0, None),
            (ModelKind::CableClip, "cable-clip.parts") => (1, None),
            (ModelKind::ElectronicsEnclosure, "electronics-enclosure.parts")
            | (_, "electronics-enclosure.parts") => (2, None),
            (ModelKind::GearedLatch, "geared-latch.parts") | (_, "geared-latch.parts") => (3, None),
            (ModelKind::ServoBracket, "servo-bracket.parts") | (_, "servo-bracket.parts") => {
                (4, None)
            }
            (ModelKind::ActuatorPod, "actuator-pod.parts") | (_, "actuator-pod.parts") => (5, None),
            (_, "rover-actuator.parts") => (6, None),
            _ => (7, Some(path)),
        };
        let mut slice_options = SliceOptions::for_doc(&doc);
        slice_options.vertical_bore_undersize_mm = cal
            .vertical_bore
            .map(|b| b.undersize_mm)
            .unwrap_or(cal.xy_hole_shrink_mm);
        let fea_material = FilamentKind::from_material_str(&doc.material);
        let cam_post = multiphysics::cam_options_for_doc(&doc, None).post;
        let empty_params = BTreeMap::new();
        let mut state = Self {
            active_sample,
            external_path,
            doc: doc.clone(),
            source_error: None,
            build_failed: false,
            overrides: BTreeMap::new(),
            dag_cache: DagCache::new(),
            dag_stats: DagStats::default(),
            mesh: mesh.clone(),
            proof: parts_proof::evaluate(&doc, &mesh, &empty_params, &cal),
            cnc_dfm: placeholder_cnc_dfm(),
            sheet_unfold: compute_sheet_unfold_for_doc(&doc, &mesh, &empty_params),
            declared_hold_verdicts: compute_declared_hold_verdicts(&doc, &mesh, &empty_params, 0.0),
            sim: parts_sim::simulate(&doc, &mesh, &empty_params, &working_inputs(&doc)),
            fab: parts_fab::plan_build(&doc, &mesh, 0.58),
            slice_options,
            layer_toolpath: None,
            plate_layout: None,
            gcode_oracle: None,
            build_oracle: None,
            active_plate: 0,
            gcode_show_travel: false,
            cal,
            sidecar,
            selected_face: None,
            hovered_face: None,
            highlighted_code_line: None,
            code_show_diff: false,
            code_diff_lines: Vec::new(),
            code_diff_base: CodeDiffBase::KeptFile,
            changes: None,
            baseline: None,
            viewport,
            viewport_rect: [0.0; 4],
            tab: Tab::View,
            theme_preset,
            palette,
            sim_inputs: working_inputs(&doc),
            fea_orientation: PrintOrientation::UprightZ,
            fea_material,
            creep_hours: 0.0,
            fea_result: None,
            try_it_suite: None,
            cht_report: None,
            cfd_report: None,
            modal_report: None,
            drop_report: None,
            mc_report: None,
            mag_report: None,
            gradients_report: None,
            warp_report: None,
            topo_report: None,
            topo_applied: false,
            toolpath_fea_report: None,
            toolpath_field_shown: false,
            cam_bundle: None,
            cam_post,
            cam_sim_progress: 0.65,
            solve_report: None,
            solve_objective: SolveObjective::MinimizeMass,
            harness_report: None,
            pre_warp_enabled: false,
            mouse_ears_enabled: false,
            mouse_ear_disks: Vec::new(),
            caliper_mode: false,
            caliper_anchor_face: None,
            caliper_measurement: None,
            joint_playing: false,
            joint_play_dir: 1.0,
            last_play_secs: 0.0,
            xpbd_frame_idx: 0,
            orient_rec: None,
            fea_reinforce_enabled: false,
            assembly_guide: None,
            active_guide_step: None,
            layer_frac: 0.58,
            rebuild_ms: 0.0,
            status_toast: None,
            copied_since: None,
            drag_last: [0.0; 2],
            file_mtime,
            omarchy_mtime: omarchy_colors_path().and_then(|p| file_mtime_of(&p)),
            last_poll_secs: 0.0,
        };
        state.sync_viewport_theme();
        state.rebuild_geometry_and_frame_camera(true);
        state.refresh_code_diff();
        Ok(state)
    }

    pub fn effective_params(&self) -> BTreeMap<String, f32> {
        let mut params = self.doc.current_params();
        for (k, v) in &self.overrides {
            params.insert(k.clone(), *v);
        }
        params
    }

    pub fn param_value(&self, name: &str) -> f32 {
        if let Some(&v) = self.overrides.get(name) {
            return v;
        }
        self.doc
            .params
            .iter()
            .find(|p| p.name == name)
            .map(|p| p.value)
            .unwrap_or(0.0)
    }

    pub fn is_param_modified(&self, name: &str) -> bool {
        let Some(&over) = self.overrides.get(name) else {
            return false;
        };
        let base = self
            .doc
            .params
            .iter()
            .find(|p| p.name == name)
            .map(|p| p.value)
            .unwrap_or(over);
        (over - base).abs() > 1e-4
    }

    pub fn has_unsaved_edits(&self) -> bool {
        self.overrides.keys().any(|k| self.is_param_modified(k))
    }

    pub fn rebuild_geometry(&mut self) {
        self.rebuild_geometry_and_frame_camera(false);
    }

    fn rebuild_geometry_and_frame_camera(&mut self, reset_camera: bool) {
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
        match built {
            Ok((mesh, dag_stats)) => {
                let mesh = Arc::new(mesh);
                let effective = self.effective_params();
                self.dag_stats = dag_stats;
                self.changes = None;
                if !self.has_unsaved_edits() {
                    self.baseline = Some((self.sim_inputs.latch_angle_deg, mesh.clone()));
                }
                if std::mem::take(&mut self.build_failed) {
                    self.source_error = None;
                }
                self.proof = parts_proof::evaluate(&self.doc, &mesh, &effective, &self.cal);
                if matches!(self.doc.model_kind, ModelKind::ServoBracket)
                    || self.tab == Tab::BuildIt
                {
                    self.cnc_dfm = compute_cnc_dfm_for_doc(&self.doc, &mesh);
                } else {
                    self.cnc_dfm = placeholder_cnc_dfm();
                }
                self.sheet_unfold = compute_sheet_unfold_for_doc(&self.doc, &mesh, &effective);
                self.declared_hold_verdicts = compute_declared_hold_verdicts(
                    &self.doc,
                    &mesh,
                    &effective,
                    self.sim_inputs.latch_angle_deg,
                );
                self.sim = parts_sim::simulate(&self.doc, &mesh, &effective, &self.sim_inputs);
                self.fab = parts_fab::plan_build(&self.doc, &mesh, self.layer_frac);
                self.harness_report = parts_lang::evaluate_doc_harness(&self.doc, &mesh);
                self.mesh = mesh.clone();
                self.build_oracle = None;
                self.fea_result = None;
                self.try_it_suite = None;
                self.clear_physics_reports();
                self.cam_bundle = None;
                self.solve_report = None;
                self.xpbd_frame_idx = 0;
                self.orient_rec = None;
                self.assembly_guide = None;

                if let Some(sel) = self.selected_face
                    && self.mesh.face_by_id(sel).is_none()
                {
                    self.selected_face = None;
                    self.highlighted_code_line = None;
                }
                if let Some(hov) = self.hovered_face
                    && self.mesh.face_by_id(hov).is_none()
                {
                    self.hovered_face = None;
                }

                if let Ok(mut vp) = self.viewport.lock() {
                    let part_count = mesh.parts.len();
                    if vp.hidden_parts.len() != part_count {
                        vp.hidden_parts.resize(part_count, false);
                    }
                    vp.mesh = mesh.clone();
                    vp.mesh_rev = vp.mesh_rev.wrapping_add(1);
                    vp.stress_values = None;
                    vp.stress_rev = vp.stress_rev.wrapping_add(1);
                    vp.selected_face = self.selected_face;
                    vp.hovered_face = self.hovered_face;
                    if reset_camera {
                        vp.camera.set_preset(ViewPreset::Iso, &mesh.bounds);
                        if let Some(yaw) = self.sidecar.camera_yaw {
                            vp.camera.yaw = yaw;
                        }
                        if let Some(pitch) = self.sidecar.camera_pitch {
                            vp.camera.pitch = pitch;
                        }
                        if let Some(dist) = self.sidecar.camera_distance {
                            vp.camera.distance = dist;
                        }
                    }
                    vp.dirty = true;
                }
                if let Some(prev_cal) = self.caliper_measurement.clone() {
                    match parts_view::measure_face_paths(
                        &self.mesh,
                        &prev_cal.face_a,
                        &prev_cal.face_b,
                    ) {
                        Ok(updated) => {
                            self.caliper_anchor_face = Some(updated.face_id_a);
                            self.caliper_measurement = Some(updated.clone());
                            if let Ok(mut vp) = self.viewport.lock() {
                                vp.set_caliper(Some(updated));
                            }
                        }
                        Err(_) => {
                            self.clear_caliper();
                        }
                    }
                }
                let mode = self.render_mode();
                if mode == RenderMode::FeaStress
                    || self.tab == Tab::TryIt
                    || self.fea_reinforce_enabled
                {
                    self.refresh_fea();
                } else {
                    self.slice_options.stress_zones.clear();
                }
                match mode {
                    RenderMode::Thermal => self.refresh_thermal_cfd(true),
                    RenderMode::FlowVelocity => self.refresh_thermal_cfd(false),
                    RenderMode::ModalMode => self.refresh_modal(),
                    RenderMode::TopoDensity => self.run_topo_optimize(),
                    RenderMode::CamStock => self.refresh_cam(),
                    _ => {}
                }
                if self.tab == Tab::TryIt {
                    self.refresh_try_it();
                }
                if self.tab == Tab::Code {
                    self.solve_declared_rules();
                }
                if self.tab == Tab::BuildIt {
                    if self.has_cam_or_cnc() {
                        self.refresh_cam();
                    }
                    self.refresh_slicer_preview();
                    self.refresh_guide();
                }
                self.measure_changes();
                self.rebuild_ms = t0.elapsed().as_secs_f32() * 1000.0;
            }
            Err(err) => {
                // Preserve the last good watertight solid in `self.mesh` while surfacing the error.
                if !self.has_unsaved_edits() {
                    self.baseline = None;
                }
                self.build_failed = true;
                self.source_error = Some(err);
            }
        }
    }

    /// Tags every face against the kept file, exactly as `parts diff` does. Comparing two solids
    /// costs more than building one, so this runs only while the `Changes` view shows the answer.
    fn measure_changes(&mut self) {
        if self.changes.is_some() || self.render_mode() != RenderMode::SpatialDiff {
            return;
        }
        let tagged = if self.has_unsaved_edits() {
            let Some(baseline) = self.baseline_mesh() else {
                return;
            };
            let report = parts_geom::compute_spatial_diff(&self.mesh, &baseline);
            let (bores_shifted, bores_resized) = count_bores(&self.mesh, &report.bore_drifts);
            self.changes = Some(ChangeReport {
                iou: report.volumetric_iou,
                bores_shifted,
                bores_resized,
                drifts: report.bore_drifts,
            });
            report.diff_mesh
        } else {
            // The model builders tag against the values the file was opened with, which go stale
            // once edits are kept. A solid that matches its file has no changes.
            if self.mesh.faces.iter().all(|f| f.diff == DiffTag::Unchanged) {
                return;
            }
            let mut mesh = SceneMesh::clone(&self.mesh);
            for face in &mut mesh.faces {
                face.diff = DiffTag::Unchanged;
            }
            for vertex in &mut mesh.vertices {
                vertex.diff_tag = DiffTag::Unchanged.as_f32();
            }
            mesh
        };
        self.mesh = Arc::new(tagged);
        if let Ok(mut vp) = self.viewport.lock() {
            vp.mesh = self.mesh.clone();
            vp.mesh_rev = vp.mesh_rev.wrapping_add(1);
            vp.dirty = true;
        }
    }

    /// The kept file's solid at the current latch angle, so opening a latch is not a change.
    fn baseline_mesh(&mut self) -> Option<Arc<SceneMesh>> {
        let latch = self.sim_inputs.latch_angle_deg;
        if let Some((built_at, mesh)) = &self.baseline
            && (built_at - latch).abs() < 1e-4
        {
            return Some(mesh.clone());
        }
        let (mesh, _) = parts_lang::build_scene_incremental(
            &self.doc,
            &BTreeMap::new(),
            latch,
            &mut self.dag_cache,
        )
        .ok()?;
        let mesh = Arc::new(mesh);
        self.baseline = Some((latch, mesh.clone()));
        Some(mesh)
    }

    /// Re-parses a new source string in-place, preserving the last valid 3D solid on parse error.
    pub fn reload_source_str(&mut self, source: &str) -> Result<(), String> {
        let path_ref = self.doc.source_path.as_deref();
        let parsed = if parts_lang::is_partdown_source(source, path_ref) {
            parts_lang::parse_partdown2(source, path_ref)
        } else {
            parts_lang::parse_parts(source, path_ref)
        };
        match parsed {
            Ok(doc) => {
                // A bench still at the declared load follows the file; one a person moved stays.
                let at_declared = (self.sim_inputs.load_n - working_load_n(&self.doc)).abs() < 1e-3;
                self.doc = doc;
                self.sim_inputs.load_n = if at_declared {
                    working_load_n(&self.doc)
                } else {
                    self.sim_inputs.load_n.min(self.max_load_n())
                };
                self.source_error = None;
                self.build_failed = false;
                self.overrides.clear();
                self.sync_slice_options_from_doc();
                self.rebuild_geometry();
                self.refresh_code_diff();
                Ok(())
            }
            Err(err) => {
                self.source_error = Some(err.clone());
                self.build_failed = false;
                Err(err)
            }
        }
    }

    fn ensure_demo_pins_if_in_memory(&mut self) {
        if self.doc.source_path.is_some() || !self.sidecar.pins.is_empty() {
            return;
        }
        let candidates: &[(&str, &str)] = match self.doc.model_kind {
            ModelKind::BearingBlock => &[
                (
                    "housing.seat",
                    "Verify 608-2RS press fit after −0.14 mm PETG shrink",
                ),
                ("base.top", "Check M4 washer clearance near gusset"),
            ],
            ModelKind::CableClip => &[
                ("latch.lip", "Check snap overhang & flex clearance"),
                ("clamp.inner_top", "Verify 25 mm desk thickness fit"),
            ],
            ModelKind::ElectronicsEnclosure => &[
                (
                    "body.usbc_port",
                    "Verify USB-C cable shroud clearance on front wall",
                ),
                ("body.rim", "Check lid alignment lip engagement"),
            ],
            ModelKind::GearedLatch => &[
                (
                    "body.pawl",
                    "Inspect compliant spring pawl root fillet and detent clearance",
                ),
                (
                    "cam_gear.pivot_bore",
                    "Verify Ø3 mm DIN 6325 dowel pin sliding clearance",
                ),
            ],
            ModelKind::ServoBracket => &[
                (
                    "cnc_base.bearing_bore",
                    "Verify Ø20.00 H7/g6 bearing bore (+0.021 / 0.000 mm, Ra 0.8 um).",
                ),
                (
                    "sheet_gusset.bend_line",
                    "Confirm 2.0 mm 5052-H32 90 deg bend (R2.5, K=0.40) clears rear M4 SHCS.",
                ),
                (
                    "nurbs_shroud.port",
                    "Check trimmed-NURBS lofted cable shroud Ø10 mm pass-through cutout.",
                ),
            ],
            ModelKind::ActuatorPod => &[
                (
                    "pcb_soc.die",
                    "Verify 15 W SoC die stays < 75 °C under 6.5 CFM 4010 forced-air cooling.",
                ),
                (
                    "mag_lid.magnet",
                    "Confirm N52 Ø6×3 mm recessed magnet pocket holds ≥ 2.0 N keeper pull.",
                ),
                (
                    "pod_housing.flange",
                    "Check 4× M3 mounting tabs carry 0.45 N·m torque and survive 1.5 m drop.",
                ),
            ],
            ModelKind::Declarative | ModelKind::External(_) => &[],
        };
        let mut next_id = 1usize;
        for (face_path, note) in candidates {
            if self.mesh.face_by_path(face_path).is_some() {
                self.sidecar.pins.push(ReviewPin {
                    id: next_id.to_string(),
                    face: (*face_path).to_string(),
                    author: "review".to_string(),
                    text: (*note).to_string(),
                    resolved: false,
                });
                next_id += 1;
            }
        }
    }

    pub fn set_param_exact(&mut self, name: &str, val: f32) {
        let clamped = match self.doc.params.iter().find(|p| p.name == name) {
            Some(spec) => val.clamp(spec.min, spec.max),
            None => val,
        };
        self.apply_param(name, clamped);
    }

    pub fn set_param(&mut self, name: &str, val: f32) {
        let snapped = match self.doc.params.iter().find(|p| p.name == name) {
            Some(spec) if spec.step > 0.0 => {
                let steps = ((val.clamp(spec.min, spec.max) - spec.min) / spec.step).round();
                (spec.min + steps * spec.step).clamp(spec.min, spec.max)
            }
            Some(spec) => val.clamp(spec.min, spec.max),
            None => val,
        };
        self.apply_param(name, snapped);
    }

    fn apply_param(&mut self, name: &str, val: f32) {
        // A drag reports every pixel, but most pixels stay on the same step.
        if self.overrides.get(name) == Some(&val) {
            return;
        }
        self.overrides.insert(name.to_string(), val);
        self.status_toast = None;
        self.rebuild_geometry();
        if self.code_show_diff {
            self.refresh_code_diff();
        }
    }

    pub fn step_param(&mut self, name: &str, delta_steps: f32) {
        let step = self
            .doc
            .params
            .iter()
            .find(|p| p.name == name)
            .map(|p| if p.step > 0.0 { p.step } else { 0.5 })
            .unwrap_or(0.5);
        let cur = self.param_value(name);
        self.set_param(name, cur + delta_steps * step);
    }

    pub fn keep_edits(&mut self) {
        if !self.has_unsaved_edits() {
            return;
        }
        let mut updated_source = self.doc.source.clone();
        let edits: Vec<(String, f32)> = self
            .overrides
            .iter()
            .filter(|(k, _)| self.is_param_modified(k))
            .map(|(k, &v)| (k.clone(), v))
            .collect();

        let mut rewrite_failed = None;
        for (name, val) in &edits {
            match parts_lang::rewrite_param_in_source(&updated_source, name, *val) {
                Ok(next) => updated_source = next,
                Err(e) => {
                    rewrite_failed = Some(e);
                    break;
                }
            }
        }

        if let Some(err) = rewrite_failed {
            // Update in-memory param values cleanly even if source couldn't be rewritten.
            for (name, val) in &edits {
                if let Some(p) = self.doc.params.iter_mut().find(|p| p.name == *name) {
                    p.value = *val;
                }
            }
            self.overrides.clear();
            self.status_toast = Some(format!("Kept in memory ({err})"));
            self.rebuild_geometry();
            return;
        }

        self.doc.source = updated_source.clone();
        for (name, val) in &edits {
            if let Some(p) = self.doc.params.iter_mut().find(|p| p.name == *name) {
                p.value = *val;
            }
        }
        self.overrides.clear();

        if let Some(path) = self.doc.source_path.clone() {
            match std::fs::write(&path, &updated_source) {
                Ok(()) => {
                    self.file_mtime = file_mtime_of(&path);
                    self.status_toast = Some(format!(
                        "Saved {} edit{} to {}",
                        edits.len(),
                        if edits.len() == 1 { "" } else { "s" },
                        path.file_name().and_then(|n| n.to_str()).unwrap_or("file")
                    ));
                }
                Err(e) => {
                    self.status_toast = Some(format!("Write failed: {e}"));
                }
            }
        } else {
            self.status_toast = Some(format!(
                "Kept {} edit{} in document",
                edits.len(),
                if edits.len() == 1 { "" } else { "s" }
            ));
        }
        self.rebuild_geometry();
        self.refresh_code_diff();
    }

    pub fn reset_edits(&mut self) {
        if self.overrides.is_empty() {
            return;
        }
        self.overrides.clear();
        self.status_toast = Some("Reset parameter tweaks".into());
        self.rebuild_geometry();
        self.refresh_code_diff();
    }

    pub fn select_face(&mut self, id: Option<u32>) {
        self.selected_face = id;
        self.highlighted_code_line = id
            .and_then(|fid| self.mesh.face_by_id(fid))
            .map(|f| f.path.clone())
            .and_then(|path| self.code_line_for_face(&path));
        if let Ok(mut vp) = self.viewport.lock() {
            vp.selected_face = id;
            vp.dirty = true;
        }
        if self.caliper_mode
            && let Some(clicked) = id
        {
            match (self.caliper_anchor_face, self.caliper_measurement.is_some()) {
                (None, _) | (Some(_), true) => {
                    self.caliper_anchor_face = Some(clicked);
                    self.caliper_measurement = None;
                    if let Ok(mut vp) = self.viewport.lock() {
                        vp.set_caliper(None);
                    }
                    self.status_toast = None;
                }
                (Some(anchor), false) if anchor != clicked => {
                    let _ = self.measure_face_pair(anchor, clicked);
                }
                (Some(_), false) => {}
            }
        }
    }

    /// Toggles 3D digital caliper mode; turning it off clears any active measurement overlay.
    pub fn toggle_caliper_mode(&mut self) {
        self.caliper_mode = !self.caliper_mode;
        if self.caliper_mode {
            self.caliper_anchor_face = None;
            self.caliper_measurement = None;
            if let Ok(mut vp) = self.viewport.lock() {
                vp.set_caliper(None);
            }
        } else {
            self.clear_caliper();
        }
        // The pill under the toolbar says what to do next; the footer would only repeat it.
        self.status_toast = None;
    }

    /// Clears the active 3D caliper anchor & measurement overlay from viewport and state.
    pub fn clear_caliper(&mut self) {
        self.caliper_anchor_face = None;
        self.caliper_measurement = None;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_caliper(None);
        }
    }

    /// Computes exact 3D caliper measurement between `face_a` and `face_b` and renders the amber
    /// 3D dimension line in the viewport.
    pub fn measure_face_pair(
        &mut self,
        face_a: u32,
        face_b: u32,
    ) -> Result<CaliperMeasurement, String> {
        let m = parts_view::measure_faces(&self.mesh, face_a, face_b)?;
        self.caliper_mode = true;
        self.caliper_anchor_face = Some(face_a);
        self.caliper_measurement = Some(m.clone());
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_caliper(Some(m.clone()));
        }
        self.status_toast = None;
        Ok(m)
    }

    /// Computes exact 3D caliper measurement by semantic face paths and syncs the viewport overlay.
    pub fn measure_face_paths(
        &mut self,
        path_a: &str,
        path_b: &str,
    ) -> Result<CaliperMeasurement, String> {
        let m = parts_view::measure_face_paths(&self.mesh, path_a, path_b)?;
        self.caliper_mode = true;
        self.caliper_anchor_face = Some(m.face_id_a);
        self.caliper_measurement = Some(m.clone());
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_caliper(Some(m.clone()));
        }
        self.status_toast = None;
        Ok(m)
    }

    /// Copies the active caliper measurement's agent snippet to the system clipboard.
    pub fn copy_caliper_snippet(&mut self) {
        let Some(snippet) = self
            .caliper_measurement
            .as_ref()
            .map(|m| m.agent_snippet.clone())
        else {
            return;
        };
        #[cfg(not(test))]
        let copied = copy_to_system_clipboard(&snippet);
        #[cfg(test)]
        let copied = !snippet.is_empty();
        self.copied_since = None;
        self.status_toast = Some(if copied {
            COPIED.into()
        } else {
            "No clipboard tool found (wl-copy, xclip, xsel or pbcopy)".into()
        });
    }

    pub fn select_face_by_path(&mut self, path: &str) {
        if let Some(face) = self.mesh.face_by_path(path) {
            self.select_face(Some(face.face_id));
        }
    }

    /// Selects a 1-based source line in the Code tab and bidirectionally selects its mapped 3D face.
    pub fn select_code_line(&mut self, line: usize) {
        self.highlighted_code_line = Some(line);
        if let Some(face_id) = self.face_for_code_line(line) {
            self.selected_face = Some(face_id);
            if let Ok(mut vp) = self.viewport.lock() {
                vp.selected_face = Some(face_id);
                vp.dirty = true;
            }
        }
    }

    /// Resolves a semantic face path (e.g. `housing.seat`, `housing.mounts[left]`) to a 1-based source line.
    pub fn code_line_for_face(&self, face_path: &str) -> Option<usize> {
        if let Some(&line) = self.doc.face_source_lines.get(face_path) {
            return Some(line);
        }
        // `body.standoff[0]_floor` belongs to the feature `body.standoff[0]`.
        if let Some(end) = face_path.find(']')
            && let Some(&line) = self.doc.face_source_lines.get(&face_path[..=end])
        {
            return Some(line);
        }
        let base_path = face_path.split('[').next().unwrap_or(face_path);
        if let Some(&line) = self.doc.face_source_lines.get(base_path) {
            return Some(line);
        }
        let leaf = base_path.rsplit('.').next().unwrap_or(base_path);
        if let Some((&_, &line)) = self
            .doc
            .face_source_lines
            .iter()
            .find(|(k, _)| k.as_str() == leaf || k.ends_with(&format!(".{leaf}")))
        {
            return Some(line);
        }

        // Fall back to `must` rules referencing this face path or base path.
        if let Some(rule) = self
            .doc
            .must_rules
            .iter()
            .find(|r| r.raw.contains(face_path) || r.raw.contains(base_path))
        {
            return Some(rule.line);
        }

        // Fall back to source lines explicitly naming the face path.
        for (idx, line) in self.doc.source.lines().enumerate() {
            if line.contains(face_path) || line.contains(base_path) {
                return Some(idx + 1);
            }
        }

        // Semantic parameter fallback for built-in flagship models.
        let param_hint = match leaf {
            "seat" | "seat_rim_front" | "seat_rim_back" => Some("bore_d"),
            "mounts" => Some("pitch"),
            "tower" | "inner" | "outer" | "rim" | "floor" => Some("wall"),
            "tower_front" | "tower_back" => Some("depth"),
            "inner_top" | "inner_bottom" | "jaw" => Some("desk"),
            "lip" | "saddle" | "cable" => Some("cable"),
            "usbc_port" | "lid" => Some("length"),
            _ => None,
        };
        if let Some(pname) = param_hint
            && let Some(spec) = self.doc.params.iter().find(|p| p.name == pname)
        {
            return Some(spec.line);
        }

        // Last resort: the line that declares the part this face belongs to.
        let part = &self.mesh.face_by_path(face_path)?.part_name;
        self.doc.face_source_lines.get(part).copied()
    }

    /// Resolves a 1-based source line in the Code tab to a matching 3D face ID.
    pub fn face_for_code_line(&self, line: usize) -> Option<u32> {
        // 1. Explicit face-to-line table emitted by the declarative compiler.
        for (face_path, &ln) in &self.doc.face_source_lines {
            if ln == line {
                if let Some(face) = self.mesh.face_by_path(face_path) {
                    return Some(face.face_id);
                }
                if let Some(face) = self
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.path.starts_with(face_path.as_str()))
                {
                    return Some(face.face_id);
                }
            }
        }

        let raw_line = self.doc.source.lines().nth(line.checked_sub(1)?)?;
        let trimmed = raw_line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with("//") {
            return None;
        }

        // 2. Direct face path mentioned on the line (longest match wins).
        if let Some(face) = self
            .mesh
            .faces
            .iter()
            .filter(|f| {
                let base = f.path.split('[').next().unwrap_or(&f.path);
                trimmed.contains(f.path.as_str()) || trimmed.contains(base)
            })
            .max_by_key(|f| f.path.len())
        {
            return Some(face.face_id);
        }

        // 3. `param <name>` semantic mapping to its primary affected face.
        if let Some(spec) = self.doc.params.iter().find(|p| p.line == line) {
            let candidates: &[&str] = match spec.name.as_str() {
                "bore_d" => &["housing.seat"],
                "pitch" => &["housing.mounts[left]", "housing.mounts[right]"],
                "wall" => &["housing.tower", "body.outer", "clamp.back", "clamp.outer"],
                "height" => &["housing.tower", "body.rim", "body.outer"],
                "depth" => &["housing.tower_front", "body.outer"],
                "desk" => &["clamp.inner_top", "clamp.jaw"],
                "cable" => &["latch.lip", "clamp.saddle"],
                "width" => &["clamp.side_left", "body.outer", "lid.top"],
                "length" | "corner_r" => &["body.outer", "body.rim"],
                _ => &[],
            };
            for path in candidates {
                if let Some(face) = self.mesh.face_by_path(path) {
                    return Some(face.face_id);
                }
            }
        }

        // 4. `buy <name>` mapping to bought part or its mating bore face.
        if let Some(sku) = self.doc.bought.iter().find(|b| b.line == line) {
            let candidates: &[&str] = match sku.name.as_str() {
                "bearing" => &["housing.seat", "bearing.outer"],
                "bolts" | "screw" | "screws" => {
                    &["housing.mounts[left]", "lid.mount[0]", "screw_fl.head"]
                }
                "insert" | "inserts" => &["clamp.insert_bore", "body.boss[0].bore", "body.boss[0]"],
                "pin" => &["clamp.hinge_bore", "latch.pivot_bore"],
                _ => &[],
            };
            for path in candidates {
                if let Some(face) = self.mesh.face_by_path(path) {
                    return Some(face.face_id);
                }
            }
            if let Some(face) = self
                .mesh
                .faces
                .iter()
                .find(|f| f.part_name.contains(sku.name.as_str()))
            {
                return Some(face.face_id);
            }
        }

        // 5. `must` rule mentioning a part name.
        if trimmed.starts_with("must ")
            && let Some(face) = self
                .mesh
                .faces
                .iter()
                .find(|f| trimmed.contains(f.part_name.as_str()))
        {
            return Some(face.face_id);
        }

        None
    }

    pub fn toggle_code_diff(&mut self) {
        self.show_code_diff(!self.code_show_diff);
    }

    pub fn show_code_diff(&mut self, on: bool) {
        self.code_show_diff = on;
        if on {
            self.refresh_code_diff();
        }
    }

    /// Refreshes `code_diff_lines` from pending unsaved slider edits (against the file/doc)
    /// or from `git diff -U3 HEAD -- <path>` when the file is git-tracked.
    pub fn refresh_code_diff(&mut self) {
        if self.has_unsaved_edits() {
            let mut preview = self.doc.source.clone();
            for (k, &v) in &self.overrides {
                if self.is_param_modified(k)
                    && let Ok(next) = parts_lang::rewrite_param_in_source(&preview, k, v)
                {
                    preview = next;
                }
            }
            let base = self
                .doc
                .source_path
                .as_ref()
                .and_then(|p| std::fs::read_to_string(p).ok())
                .unwrap_or_else(|| self.doc.source.clone());
            self.code_diff_lines = compute_unified_diff(&base, &preview, 3);
            self.code_diff_base = CodeDiffBase::KeptFile;
            return;
        }

        if let Some(path) = self.doc.source_path.as_deref() {
            if let Some(git_lines) = run_git_diff_head(path) {
                self.code_diff_lines = git_lines;
                self.code_diff_base = CodeDiffBase::GitHead;
                return;
            }
            if let Ok(disk) = std::fs::read_to_string(path)
                && disk != self.doc.source
            {
                self.code_diff_lines = compute_unified_diff(&disk, &self.doc.source, 3);
                self.code_diff_base = CodeDiffBase::KeptFile;
                return;
            }
        }

        self.code_diff_lines.clear();
        self.code_diff_base = CodeDiffBase::KeptFile;
    }

    /// Spawns `$VISUAL` or `$EDITOR` non-blocking on the active document's file path,
    /// jumping directly to `highlighted_code_line` for `code`/`cursor`/`zed` (`--goto path:line`)
    /// and `nvim`/`vim`/`nano`/`emacs` (`+line path`). Guarded under `#[cfg(test)]` so unit tests
    /// never spawn real external editor processes.
    pub fn open_in_editor(&mut self) {
        let Some(path) = self.doc.source_path.clone() else {
            self.status_toast = Some("Built-in sample has no file on disk".into());
            return;
        };
        let editor = std::env::var("VISUAL")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .or_else(|| {
                std::env::var("EDITOR")
                    .ok()
                    .filter(|s| !s.trim().is_empty())
            });
        let Some(editor_cmd) = editor else {
            self.status_toast = Some("Set $VISUAL or $EDITOR to open files externally".into());
            return;
        };
        let Some((program, args)) =
            editor_launch_spec(&editor_cmd, &path, self.highlighted_code_line)
        else {
            self.status_toast = Some("Set $VISUAL or $EDITOR to open files externally".into());
            return;
        };
        #[cfg(test)]
        {
            let _ = args;
            self.status_toast = Some(format!("Opened {} in {program}", self.display_filename()));
        }
        #[cfg(not(test))]
        {
            match Command::new(&program).args(&args).spawn() {
                Ok(_) => {
                    self.status_toast =
                        Some(format!("Opened {} in {program}", self.display_filename()));
                }
                Err(err) => {
                    self.status_toast = Some(format!("Failed to launch {program}: {err}"));
                }
            }
        }
    }

    pub fn set_hovered_face(&mut self, id: Option<u32>) -> bool {
        if self.hovered_face == id {
            return false;
        }
        self.hovered_face = id;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.hovered_face = id;
            vp.dirty = true;
        }
        true
    }

    pub fn add_pin_on_selected(&mut self, text: impl Into<String>) {
        let Some(face_id) = self.selected_face else {
            return;
        };
        let Some(face) = self.mesh.face_by_id(face_id) else {
            return;
        };
        let face_path = face.path.clone();
        let next_num = self.sidecar.pins.len() + 1;
        let note = text.into();
        let text = if note.trim().is_empty() {
            format!("Inspect {} ({:.1} mm²)", face_path, face.area_mm2)
        } else {
            note
        };
        self.sidecar.pins.push(ReviewPin {
            id: next_num.to_string(),
            face: face_path.clone(),
            author: "reviewer".into(),
            text,
            resolved: false,
        });
        if let Some(path) = &self.doc.source_path {
            let _ = parts_lang::save_sidecar(path, &self.sidecar);
        }
        self.status_toast = Some(format!("Pinned #{next_num} on @{face_path}"));
    }

    pub fn toggle_pin_resolved(&mut self, pin_id: &str) {
        if let Some(pin) = self.sidecar.pins.iter_mut().find(|p| p.id == pin_id) {
            pin.resolved = !pin.resolved;
            if let Some(path) = &self.doc.source_path {
                let _ = parts_lang::save_sidecar(path, &self.sidecar);
            }
        }
    }

    /// Hides the given parts together, or shows them all once none is visible.
    pub fn toggle_parts_visibility(&mut self, parts: &[usize]) {
        if let Ok(mut vp) = self.viewport.lock() {
            let hidden = &mut vp.hidden_parts;
            let hide = parts.iter().any(|&i| hidden.get(i) == Some(&false));
            for &i in parts {
                if let Some(slot) = hidden.get_mut(i) {
                    *slot = hide;
                }
            }
            vp.dirty = true;
        }
    }

    pub fn is_part_hidden(&self, idx: usize) -> bool {
        self.viewport
            .lock()
            .ok()
            .and_then(|vp| vp.hidden_parts.get(idx).copied())
            .unwrap_or(false)
    }

    pub fn cycle_theme(&mut self) {
        let next = self.theme_preset.next();
        self.apply_theme(next);
    }

    pub fn apply_theme(&mut self, preset: ThemePreset) {
        self.theme_preset = preset;
        self.palette = preset.resolve();
        self.sync_viewport_theme();
    }

    pub fn sync_viewport_theme(&mut self) {
        let (bg, grid, edge, accent) = self.palette.to_viewport_colors();
        if let Ok(mut vp) = self.viewport.lock() {
            vp.bg_color = bg;
            vp.grid_color = grid;
            vp.edge_color = edge;
            vp.accent_color = accent;
            vp.dirty = true;
        }
    }

    pub fn switch_model(&mut self, idx: usize) {
        if idx == self.active_sample {
            return;
        }
        if idx == 7 {
            if let Some(path) = self.external_path.clone()
                && let Ok((doc, sidecar, mtime)) = load_doc_from_path(&path)
            {
                self.active_sample = 7;
                self.doc = doc;
                self.sidecar = sidecar;
                self.file_mtime = mtime;
                self.source_error = None;
                self.overrides.clear();
                self.selected_face = None;
                self.hovered_face = None;
                self.highlighted_code_line = None;
                self.clear_caliper();
                self.caliper_mode = false;
                self.joint_playing = false;
                self.joint_play_dir = 1.0;
                self.sim_inputs.latch_angle_deg = 0.0;
                self.sim_inputs.load_n = working_load_n(&self.doc);
                self.fea_material = FilamentKind::from_material_str(&self.doc.material);
                self.cam_post = multiphysics::cam_options_for_doc(&self.doc, None).post;
                self.cam_bundle = None;
                self.solve_report = None;
                self.harness_report = None;
                self.fea_result = None;
                self.try_it_suite = None;
                self.clear_physics_reports();
                self.xpbd_frame_idx = 0;
                self.orient_rec = None;
                self.assembly_guide = None;
                self.active_guide_step = None;
                self.sync_slice_options_from_doc();
                if self.tab != Tab::BuildIt {
                    self.layer_toolpath = None;
                    self.plate_layout = None;
                    self.gcode_oracle = None;
                    self.active_plate = 0;
                }
                if let Ok(mut vp) = self.viewport.lock() {
                    vp.hidden_parts.clear();
                    vp.explode = 0.0;
                    vp.section_axis = SectionAxis::None;
                    vp.mode = RenderMode::Shaded;
                    vp.stress_values = None;
                    vp.stress_rev = vp.stress_rev.wrapping_add(1);
                    vp.clear_cam_stock_preview();
                }
                self.rebuild_geometry_and_frame_camera(true);
                self.refresh_code_diff();
            }
            return;
        }
        let sample_idx = idx.min(6);
        let (doc, source_error, sidecar, file_mtime) = load_sample_doc(sample_idx);
        self.active_sample = sample_idx;
        self.doc = doc;
        self.source_error = source_error;
        self.sidecar = sidecar;
        self.file_mtime = file_mtime;
        self.overrides.clear();
        self.selected_face = None;
        self.hovered_face = None;
        self.highlighted_code_line = None;
        self.clear_caliper();
        self.caliper_mode = false;
        self.joint_playing = false;
        self.joint_play_dir = 1.0;
        self.sim_inputs.latch_angle_deg = 0.0;
        self.sim_inputs.load_n = working_load_n(&self.doc);
        self.fea_material = FilamentKind::from_material_str(&self.doc.material);
        self.cam_post = multiphysics::cam_options_for_doc(&self.doc, None).post;
        self.cam_bundle = None;
        self.solve_report = None;
        self.harness_report = None;
        self.fea_result = None;
        self.try_it_suite = None;
        self.clear_physics_reports();
        self.xpbd_frame_idx = 0;
        self.orient_rec = None;
        self.assembly_guide = None;
        self.active_guide_step = None;
        self.status_toast = None;
        self.sync_slice_options_from_doc();
        if self.tab != Tab::BuildIt {
            self.layer_toolpath = None;
            self.plate_layout = None;
            self.gcode_oracle = None;
            self.active_plate = 0;
        }
        if let Ok(mut vp) = self.viewport.lock() {
            vp.hidden_parts.clear();
            vp.explode = 0.0;
            vp.section_axis = SectionAxis::None;
            vp.mode = RenderMode::Shaded;
            vp.stress_values = None;
            vp.stress_rev = vp.stress_rev.wrapping_add(1);
            vp.clear_cam_stock_preview();
        }
        self.rebuild_geometry_and_frame_camera(true);
        self.ensure_demo_pins_if_in_memory();
        self.refresh_code_diff();
    }

    pub fn set_viewport_rect(&mut self, rect: [f32; 4]) {
        self.viewport_rect = rect;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.last_viewport_rect = rect;
            vp.dirty = true;
        }
    }

    pub fn set_view_preset(&mut self, preset: ViewPreset) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.camera.set_preset(preset, &self.mesh.bounds);
            vp.dirty = true;
        }
    }

    pub fn set_render_mode(&mut self, mode: RenderMode) {
        self.toolpath_field_shown = false;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.mode = mode;
            vp.dirty = true;
        }
        match mode {
            RenderMode::FeaStress => {
                if let Some(ref fea) = self.fea_result {
                    self.upload_scalar_field(fea.stress_field.vertex_stress_01.clone());
                } else {
                    self.refresh_fea();
                }
            }
            RenderMode::Thermal => {
                if !multiphysics::doc_has_thermal_source(&self.doc) {
                    self.cht_report = None;
                    self.cfd_report = None;
                    self.clear_scalar_field();
                } else if let Some(ref cht) = self.cht_report {
                    self.upload_scalar_field(cht.thermal_field.vertex_stress_01.clone());
                } else {
                    self.refresh_thermal_cfd(true);
                }
            }
            RenderMode::FlowVelocity => {
                if !multiphysics::doc_has_thermal_source(&self.doc) {
                    self.cht_report = None;
                    self.cfd_report = None;
                    self.clear_scalar_field();
                } else if let Some(ref cfd) = self.cfd_report {
                    self.upload_scalar_field(cfd.velocity_field.vertex_stress_01.clone());
                } else {
                    self.refresh_thermal_cfd(false);
                }
            }
            RenderMode::ModalMode => {
                if let Some(ref modal) = self.modal_report {
                    self.upload_scalar_field(modal.mode_field.vertex_stress_01.clone());
                } else {
                    self.refresh_modal();
                }
            }
            RenderMode::TopoDensity => {
                if let Some(ref rep) = self.topo_report {
                    let field = multiphysics::project_topo_density_to_field(rep, &self.mesh);
                    self.upload_scalar_field(field.vertex_stress_01);
                } else {
                    self.run_topo_optimize();
                }
            }
            RenderMode::CamStock => {
                if self.cam_bundle.is_none() {
                    self.refresh_cam();
                } else {
                    self.upload_cam_preview();
                }
            }
            _ => {
                if let Ok(mut vp) = self.viewport.lock() {
                    vp.clear_cam_stock_preview();
                }
            }
        }
        self.measure_changes();
    }

    pub fn has_cam_or_cnc(&self) -> bool {
        multiphysics::doc_has_cam_or_cnc(&self.doc, &self.mesh)
    }

    pub fn refresh_cam(&mut self) {
        let bundle = multiphysics::run_cam_suite(&self.doc, &self.mesh, Some(self.cam_post));
        self.cam_bundle = Some(bundle);
        if self.render_mode() == RenderMode::CamStock {
            self.upload_cam_preview();
        }
    }

    fn upload_cam_preview(&mut self) {
        let Some(ref bundle) = self.cam_bundle else {
            return;
        };
        let overlay = multiphysics::build_cam_preview_overlay(&bundle.program, self.cam_sim_progress);
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_cam_preview(if overlay.is_empty() {
                None
            } else {
                Some(Arc::new(overlay))
            });
        }
    }

    pub fn set_cam_post(&mut self, post: CncPostProcessor) {
        if self.cam_post == post && self.cam_bundle.is_some() {
            return;
        }
        self.cam_post = post;
        self.refresh_cam();
    }

    pub fn set_cam_sim_progress(&mut self, progress: f32) {
        let clamped = progress.clamp(0.0, 1.0);
        if (self.cam_sim_progress - clamped).abs() < 1e-4 && self.cam_bundle.is_some() {
            return;
        }
        self.cam_sim_progress = clamped;
        if self.cam_bundle.is_none() {
            self.refresh_cam();
        } else {
            self.upload_cam_preview();
        }
    }

    pub fn enter_cam_stock_preview(&mut self, progress: Option<f32>) {
        if let Some(p) = progress {
            self.cam_sim_progress = p.clamp(0.0, 1.0);
        }
        if self.cam_bundle.is_none() {
            self.refresh_cam();
        }
        self.set_render_mode(RenderMode::CamStock);
        self.upload_cam_preview();
    }

    pub fn preview_cam_in_3d(&mut self) {
        self.tab = Tab::View;
        self.enter_cam_stock_preview(None);
        self.status_toast = Some(format!(
            "3D CNC stock simulation ({:.0}% · {})",
            self.cam_sim_progress * 100.0,
            multiphysics::cam_post_display(self.cam_post)
        ));
    }

    pub fn export_cam_gcode(&mut self) -> Result<PathBuf, String> {
        if self.cam_bundle.is_none() {
            self.refresh_cam();
        }
        let bundle = self
            .cam_bundle
            .as_ref()
            .ok_or_else(|| "CNC CAM program unavailable".to_string())?;
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let post_slug = multiphysics::cam_post_label(bundle.program.post);
        let nc_path = out_dir.join(format!("{}-{post_slug}.nc", self.export_stem()));
        let sheet_path = out_dir.join(format!("{}-{post_slug}-setup.md", self.export_stem()));
        parts_fab::write_cnc_gcode(&nc_path, &bundle.program)?;
        std::fs::write(&sheet_path, bundle.program.setup_sheet_md.as_bytes())
            .map_err(|e| format!("failed to write {}: {e}", sheet_path.display()))?;
        self.status_toast = Some(format!(
            "Exported {} ({} ops · {:.1} min)",
            nc_path.display(),
            bundle.program.operations.len(),
            bundle.program.total_time_min
        ));
        Ok(nc_path)
    }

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
        let Some(best_params) = self
            .solve_report
            .as_ref()
            .map(|r| r.best_param_map.clone())
        else {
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

    fn upload_scalar_field(&mut self, values: Vec<f32>) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.set_scalar_field(Some(Arc::new(values)));
        }
    }

    fn clear_scalar_field(&mut self) {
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
    fn clear_physics_reports(&mut self) {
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
    fn refresh_toolpath_fea_if_active(&mut self) {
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

    /// Toggles inverse thermal pre-warp compensation for Build It slicing & G-code export.
    pub fn toggle_pre_warp(&mut self) {
        self.pre_warp_enabled = !self.pre_warp_enabled;
        self.build_oracle = None;
        if self.pre_warp_enabled {
            let warp = multiphysics::run_warpage(&self.doc, &self.mesh);
            let lift = warp.max_corner_lift_mm;
            self.warp_report = Some(warp);
            self.status_toast = Some(format!(
                "Pre-warp compensation on (predicted lift {lift:.2} mm)"
            ));
        } else {
            self.status_toast = Some("Pre-warp compensation off".into());
        }
        if self.tab == Tab::BuildIt {
            self.refresh_slicer_preview();
        }
    }

    /// Toggles anti-warp corner mouse-ear adhesion disks for Build It slicing & G-code export.
    pub fn toggle_mouse_ears(&mut self) {
        self.mouse_ears_enabled = !self.mouse_ears_enabled;
        self.build_oracle = None;
        if self.mouse_ears_enabled {
            self.refresh_mouse_ears();
            self.status_toast = Some(format!(
                "Anti-warp mouse ears on ({} disk{})",
                self.mouse_ear_disks.len(),
                if self.mouse_ear_disks.len() == 1 {
                    ""
                } else {
                    "s"
                }
            ));
        } else {
            self.mouse_ear_disks.clear();
            self.status_toast = Some("Anti-warp mouse ears off".into());
        }
        if self.tab == Tab::BuildIt {
            self.refresh_slicer_preview();
        }
    }

    fn refresh_mouse_ears(&mut self) {
        if !self.mouse_ears_enabled {
            self.mouse_ear_disks.clear();
            return;
        }
        let mut raw_ears = parts_fab::generate_anti_warp_mouse_ears(
            &self.mesh,
            115.0,
            6.0,
            self.slice_options.layer_height_mm,
        );
        if raw_ears.is_empty() {
            raw_ears = parts_fab::generate_anti_warp_mouse_ears(
                &self.mesh,
                165.0,
                6.0,
                self.slice_options.layer_height_mm,
            );
        }
        if let Some(ref plate) = self.plate_layout {
            for ear in &mut raw_ears {
                let offset = plate
                    .placements
                    .iter()
                    .find(|pl| pl.part_id == ear.part_id || pl.part_name == ear.part_name)
                    .or_else(|| plate.placements.first())
                    .map(|pl| pl.offset_xy)
                    .unwrap_or([plate.plate_mm[0] * 0.5, plate.plate_mm[1] * 0.5]);
                ear.center_xy[0] =
                    (ear.center_xy[0] + offset[0]).clamp(8.0, plate.plate_mm[0] - 8.0);
                ear.center_xy[1] =
                    (ear.center_xy[1] + offset[1]).clamp(8.0, plate.plate_mm[1] - 8.0);
            }
        }
        self.mouse_ear_disks = raw_ears;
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
    fn solve_declared_rules(&mut self) {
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

    pub fn render_mode(&self) -> RenderMode {
        self.viewport
            .lock()
            .map(|vp| vp.mode)
            .unwrap_or(RenderMode::Shaded)
    }

    pub fn toggle_explode(&mut self) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.explode = if vp.explode > 0.01 { 0.0 } else { 1.0 };
            vp.dirty = true;
        }
    }

    pub fn explode_amount(&self) -> f32 {
        self.viewport.lock().map(|vp| vp.explode).unwrap_or(0.0)
    }

    pub fn cycle_section(&mut self) {
        let next = match self.section_axis() {
            SectionAxis::None => SectionAxis::X,
            SectionAxis::X => SectionAxis::Y,
            SectionAxis::Y => SectionAxis::Z,
            SectionAxis::Z => SectionAxis::None,
        };
        self.set_section(next);
    }

    pub fn set_section(&mut self, axis: SectionAxis) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.section_axis = axis;
            vp.dirty = true;
        }
    }

    pub fn section_axis(&self) -> SectionAxis {
        self.viewport
            .lock()
            .map(|vp| vp.section_axis)
            .unwrap_or(SectionAxis::None)
    }

    pub fn toggle_grid(&mut self) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.show_grid = !vp.show_grid;
            vp.dirty = true;
        }
    }

    pub fn show_grid(&self) -> bool {
        self.viewport.lock().map(|vp| vp.show_grid).unwrap_or(true)
    }

    pub fn toggle_edges(&mut self) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.show_edges = !vp.show_edges;
            vp.dirty = true;
        }
    }

    pub fn show_edges(&self) -> bool {
        self.viewport.lock().map(|vp| vp.show_edges).unwrap_or(true)
    }

    /// The top of the Try It load slider: past any declared load, with room to find the limit.
    pub fn max_load_n(&self) -> f32 {
        (working_load_n(&self.doc) * 2.5).max(120.0).round()
    }

    pub fn set_load_n(&mut self, load_n: f32) {
        self.sim_inputs.load_n = load_n.clamp(10.0, self.max_load_n());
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
        self.sim_inputs.latch_angle_deg = deg.clamp(lo, hi);
        self.rebuild_geometry();
    }

    pub fn set_tab(&mut self, tab: Tab) {
        self.tab = tab;
        match tab {
            Tab::TryIt => {
                if self.fea_result.is_none() {
                    self.refresh_fea();
                }
                if self.try_it_suite.is_none() {
                    self.refresh_try_it();
                } else {
                    self.refresh_multiphysics_summaries();
                }
            }
            Tab::BuildIt => {
                if self.fea_reinforce_enabled && self.fea_result.is_none() {
                    self.refresh_fea();
                }
                self.cnc_dfm = compute_cnc_dfm_for_doc(&self.doc, &self.mesh);
                if self.has_cam_or_cnc() && self.cam_bundle.is_none() {
                    self.refresh_cam();
                }
                self.refresh_slicer_preview();
                self.refresh_guide();
            }
            Tab::Code => self.solve_declared_rules(),
            Tab::View => {}
        }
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

    pub fn refresh_guide(&mut self) {
        if self.orient_rec.is_none() {
            let zones = self
                .fea_result
                .as_ref()
                .map(|r| r.stress_field.zones.as_slice())
                .unwrap_or(&[]);
            self.orient_rec = Some(parts_fab::recommend_orientation(&self.mesh, zones));
        }
        let guide = parts_fab::build_assembly_guide(
            &self.doc,
            &self.mesh,
            &self.fab,
            self.orient_rec.as_ref(),
        );
        if let Some(step) = self.active_guide_step {
            if guide.steps.is_empty() {
                self.active_guide_step = None;
            } else {
                self.active_guide_step = Some(step.min(guide.steps.len() - 1));
            }
        }
        self.assembly_guide = Some(guide);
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

    pub fn set_support_style(&mut self, style: SupportStyle) {
        if self.slice_options.support_style == style {
            return;
        }
        self.slice_options.support_style = style;
        self.build_oracle = None;
        self.refresh_slicer_preview();
        self.refresh_toolpath_fea_if_active();
    }

    /// `None` prints without supports, and keeps the last style for when they come back.
    pub fn set_supports(&mut self, style: Option<SupportStyle>) {
        let next = (
            style.is_some(),
            style.unwrap_or(self.slice_options.support_style),
        );
        if next
            == (
                self.slice_options.supports,
                self.slice_options.support_style,
            )
        {
            return;
        }
        (
            self.slice_options.supports,
            self.slice_options.support_style,
        ) = next;
        self.build_oracle = None;
        self.refresh_slicer_preview();
        self.refresh_toolpath_fea_if_active();
    }

    pub fn set_seam_style(&mut self, style: SeamStyle) {
        if self.slice_options.seam_style == style {
            return;
        }
        self.slice_options.seam_style = style;
        self.build_oracle = None;
        self.refresh_slicer_preview();
        self.refresh_toolpath_fea_if_active();
    }

    pub fn toggle_fea_reinforce(&mut self) {
        self.fea_reinforce_enabled = !self.fea_reinforce_enabled;
        self.topo_applied = false;
        self.build_oracle = None;
        if self.fea_reinforce_enabled {
            if self.fea_result.is_none() {
                self.refresh_fea();
            }
            self.slice_options.stress_zones = self
                .fea_result
                .as_ref()
                .map(|r| r.stress_field.zones.clone())
                .unwrap_or_default();
        } else {
            self.slice_options.stress_zones.clear();
        }
        self.refresh_slicer_preview();
    }

    pub fn step_guide(&mut self, delta: isize) {
        if self.assembly_guide.is_none() {
            self.refresh_guide();
        }
        let total = self
            .assembly_guide
            .as_ref()
            .map(|g| g.steps.len())
            .unwrap_or(0);
        if total == 0 {
            self.active_guide_step = None;
            return;
        }
        let cur = self.active_guide_step.unwrap_or(0) as isize;
        let next = (cur + delta).clamp(0, (total - 1) as isize) as usize;
        self.active_guide_step = Some(next);
    }

    pub fn export_guide_pdf(&mut self) -> Result<PathBuf, String> {
        if self.fea_result.is_none() {
            self.refresh_fea();
        }
        self.refresh_guide();
        let guide = self
            .assembly_guide
            .as_ref()
            .ok_or_else(|| "assembly guide unavailable".to_string())?;
        let pdf_bytes = parts_fab::export_guide_pdf(guide, &self.mesh);
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-guide.pdf", self.export_stem()));
        std::fs::write(&out_path, &pdf_bytes)
            .map_err(|e| format!("failed to write {}: {e}", out_path.display()))?;
        self.status_toast = Some(format!(
            "Exported {} ({} steps)",
            out_path.display(),
            guide.steps.len()
        ));
        Ok(out_path)
    }

    pub fn export_guide_md(&mut self) -> Result<PathBuf, String> {
        if self.fea_result.is_none() {
            self.refresh_fea();
        }
        self.refresh_guide();
        let guide = self
            .assembly_guide
            .as_ref()
            .ok_or_else(|| "assembly guide unavailable".to_string())?;
        let md = parts_fab::export_guide_markdown(guide);
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-guide.md", self.export_stem()));
        std::fs::write(&out_path, md.as_bytes())
            .map_err(|e| format!("failed to write {}: {e}", out_path.display()))?;
        self.status_toast = Some(format!("Exported {}", out_path.display()));
        Ok(out_path)
    }

    fn sync_slice_options_from_doc(&mut self) {
        let mut opts = SliceOptions::for_doc(&self.doc);
        opts.infill_pattern = self.slice_options.infill_pattern;
        opts.supports = self.slice_options.supports;
        opts.support_style = self.slice_options.support_style;
        opts.seam_style = self.slice_options.seam_style;
        opts.scarf_length_mm = self.slice_options.scarf_length_mm;
        opts.vertical_bore_undersize_mm = self
            .cal
            .vertical_bore
            .map(|b| b.undersize_mm)
            .unwrap_or(self.cal.xy_hole_shrink_mm);
        self.slice_options = opts;
        self.build_oracle = None;
    }

    pub fn refresh_slicer_preview(&mut self) {
        self.slice_options.vertical_bore_undersize_mm = self
            .cal
            .vertical_bore
            .map(|b| b.undersize_mm)
            .unwrap_or(self.cal.xy_hole_shrink_mm);
        let working_mesh = if self.pre_warp_enabled {
            let warp = self
                .warp_report
                .clone()
                .unwrap_or_else(|| multiphysics::run_warpage(&self.doc, &self.mesh));
            let samples = multiphysics::warp_report_to_fab_samples(&warp);
            self.warp_report = Some(warp);
            let (comp_mesh, _) =
                parts_fab::apply_inverse_prewarp_to_mesh(&self.mesh, &samples, 1.5);
            comp_mesh
        } else {
            SceneMesh::clone(&self.mesh)
        };
        let (tp, plate, oracle) = parts_fab::slice_layer_preview(
            &self.doc,
            &working_mesh,
            self.layer_frac,
            &self.slice_options,
        );
        self.active_plate = self.active_plate.min(plate.plate_index);
        self.layer_toolpath = Some(tp);
        self.plate_layout = Some(plate);
        self.gcode_oracle = Some(oracle);
        if self.mouse_ears_enabled {
            self.refresh_mouse_ears();
        }
    }

    /// Height of a printed part as it stands on the plate.
    pub fn part_height_mm(&self, part_id: u32) -> f32 {
        self.mesh
            .parts
            .iter()
            .find(|part| part.part_id == part_id)
            .map_or(0.0, |part| part.bounds.size().z)
    }

    /// The layer the plate shows. Parts print side by side, so a lid adds nothing to the height of
    /// the box it closes: `fab.active_layer` cuts the assembled model and counts more layers.
    pub fn plate_layer(&self) -> PlateLayer {
        let (Some(tp), Some(plate)) = (&self.layer_toolpath, &self.plate_layout) else {
            let layer = &self.fab.active_layer;
            return PlateLayer {
                index: layer.layer_index,
                total: layer.total_layers.max(1),
                z_mm: layer.z_mm,
            };
        };
        let tallest = plate
            .placements
            .iter()
            .map(|placed| self.part_height_mm(placed.part_id))
            .fold(0.0, f32::max);
        let layers = (tallest / self.slice_options.layer_height_mm.max(0.05)).ceil();
        PlateLayer {
            index: tp.layer_index,
            total: (layers as usize).max(tp.layer_index + 1),
            z_mm: tp.z_mm,
        }
    }

    pub fn set_infill_pattern(&mut self, pattern: InfillPattern) {
        if self.slice_options.infill_pattern == pattern {
            return;
        }
        self.build_oracle = None;
        self.slice_options.infill_pattern = pattern;
        self.refresh_slicer_preview();
        self.refresh_toolpath_fea_if_active();
    }

    pub fn toggle_supports(&mut self) {
        self.slice_options.supports = !self.slice_options.supports;
        self.build_oracle = None;
        self.refresh_slicer_preview();
        self.refresh_toolpath_fea_if_active();
    }

    pub fn toggle_gcode_travel(&mut self) {
        self.gcode_show_travel = !self.gcode_show_travel;
    }

    pub fn select_plate(&mut self, idx: usize) {
        self.active_plate = idx;
        self.refresh_slicer_preview();
    }

    pub fn set_layer_frac(&mut self, frac: f32) {
        self.layer_frac = frac.clamp(0.0, 1.0);
        self.fab = parts_fab::plan_build(&self.doc, &self.mesh, self.layer_frac);
        if self.tab == Tab::BuildIt {
            self.refresh_slicer_preview();
        }
    }

    pub fn step_layer(&mut self, delta: isize) {
        let PlateLayer { index, total, .. } = self.plate_layer();
        let cur = index as isize;
        let next = (cur + delta).clamp(0, (total.saturating_sub(1)) as isize) as usize;
        let frac = if total <= 1 {
            0.5
        } else {
            (next as f32 + 0.5) / total as f32
        };
        self.set_layer_frac(frac);
    }

    /// Where a height on the plate falls in the assembled model, as a fraction of its height. The
    /// tallest part on the plate decides, because it is the one every layer runs through.
    fn model_frac_of_plate_z(&self, z_mm: f32) -> Option<f32> {
        let plate = self.plate_layout.as_ref()?;
        let tallest = plate
            .placements
            .iter()
            .filter_map(|placed| self.mesh.parts.iter().find(|m| m.part_id == placed.part_id))
            .max_by(|a, b| a.bounds.size().z.total_cmp(&b.bounds.size().z))?;
        let (model, span) = (self.mesh.bounds, self.mesh.bounds.size().z);
        (span > 1e-3).then(|| (tallest.bounds.min.z + z_mm - model.min.z) / span)
    }

    pub fn preview_layer_in_3d(&mut self) {
        let layer = self.plate_layer();
        let frac = self.model_frac_of_plate_z(layer.z_mm);
        if let Ok(mut vp) = self.viewport.lock() {
            vp.section_axis = SectionAxis::Z;
            vp.section_frac = frac.unwrap_or(self.layer_frac).clamp(0.05, 0.95);
            vp.dirty = true;
        }
        self.tab = Tab::View;
        self.status_toast = Some(format!(
            "Z-section at {:.2} mm (layer {}/{})",
            layer.z_mm,
            layer.index + 1,
            layer.total
        ));
    }

    pub fn orbit_viewport(&mut self, dx: f32, dy: f32) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.camera.orbit(dx, dy);
            vp.dirty = true;
        }
    }

    pub fn pan_viewport(&mut self, dx: f32, dy: f32) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.camera.pan(dx, dy);
            vp.dirty = true;
        }
    }

    pub fn zoom_viewport(&mut self, factor: f32) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.camera.zoom(factor);
            vp.dirty = true;
        }
    }

    pub fn pick_at_local(
        &mut self,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        commit_selection: bool,
    ) -> bool {
        if w <= 1.0 || h <= 1.0 {
            return false;
        }
        let (origin, dir, explode, hidden, section_plane) = {
            let Ok(vp) = self.viewport.lock() else {
                return false;
            };
            let (o, d) = vp.camera.screen_ray(x / w, y / h, w / h);
            (
                o,
                d,
                vp.explode,
                vp.hidden_parts.clone(),
                vp.section_plane(),
            )
        };
        let hit = self
            .mesh
            .ray_pick(origin, dir, explode, &hidden, section_plane);
        let face_id = hit.as_ref().map(|h| h.face_id);
        if commit_selection {
            self.select_face(face_id);
            true
        } else {
            self.set_hovered_face(face_id)
        }
    }

    pub fn project_point_in_viewport(&self, point: Vec3) -> Option<[f32; 2]> {
        let vp = self.viewport.lock().ok()?;
        let [_, _, mut w, mut h] = self.viewport_rect;
        if w <= 1.0 || h <= 1.0 {
            w = vp.last_viewport_rect[2];
            h = vp.last_viewport_rect[3];
        }
        if w <= 1.0 || h <= 1.0 {
            return None;
        }
        vp.camera.project(point, [0.0, 0.0, w, h])
    }

    pub fn active_viewport_size(&self) -> [f32; 2] {
        if self.viewport_rect[2] > 1.0 && self.viewport_rect[3] > 1.0 {
            return [self.viewport_rect[2], self.viewport_rect[3]];
        }
        if let Ok(vp) = self.viewport.lock()
            && vp.last_viewport_rect[2] > 1.0
            && vp.last_viewport_rect[3] > 1.0
        {
            return [vp.last_viewport_rect[2], vp.last_viewport_rect[3]];
        }
        [0.0, 0.0]
    }

    fn export_stem(&self) -> String {
        self.doc
            .source_path
            .as_ref()
            .and_then(|p| p.file_stem())
            .and_then(|s| s.to_str())
            .map(str::to_string)
            .unwrap_or_else(|| match self.doc.model_kind {
                ModelKind::BearingBlock => "bearing-block".into(),
                ModelKind::CableClip => "cable-clip".into(),
                ModelKind::ElectronicsEnclosure => "electronics-enclosure".into(),
                ModelKind::GearedLatch => "geared-latch".into(),
                ModelKind::ServoBracket => "servo-bracket".into(),
                ModelKind::ActuatorPod => "actuator-pod".into(),
                ModelKind::Declarative | ModelKind::External(_) => "model".into(),
            })
    }

    pub fn export_artifact(&mut self, fmt: &str) -> Result<PathBuf, String> {
        match fmt.to_ascii_lowercase().as_str() {
            "ap242" | "step-ap242" => return self.export_ap242(),
            "dxf" => return self.export_dxf(),
            "cut-pdf" | "cut_pdf" => return self.export_cut_pdf(),
            "drawing" | "drawing-pdf" | "blueprint" => return self.export_drawing_pdf(),
            "urdf" => return self.export_urdf(),
            _ => {}
        }
        let ext = match fmt.to_ascii_lowercase().as_str() {
            "step" | "stp" => "step",
            "3mf" => "3mf",
            "stl" => "stl",
            other => return Err(format!("unsupported export format: {other}")),
        };
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}.{ext}", self.export_stem()));
        export_mesh_to_path(&self.mesh, ext, &out_path)?;
        self.status_toast = Some(format!("Exported {}", out_path.display()));
        Ok(out_path)
    }

    pub fn export_ap242(&mut self) -> Result<PathBuf, String> {
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-ap242.step", self.export_stem()));
        export_ap242_for_doc(&self.doc, &self.mesh, &self.overrides, &out_path)?;
        self.status_toast = Some(format!("Exported AP242 {}", out_path.display()));
        Ok(out_path)
    }

    pub fn export_dxf(&mut self) -> Result<PathBuf, String> {
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-flat.dxf", self.export_stem()));
        parts_fab::write_flat_pattern_dxf(&self.sheet_unfold, &out_path)?;
        self.status_toast = Some(format!("Exported DXF {}", out_path.display()));
        Ok(out_path)
    }

    pub fn export_cut_pdf(&mut self) -> Result<PathBuf, String> {
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-cut-1to1.pdf", self.export_stem()));
        parts_fab::write_cut_template_pdf(&self.sheet_unfold, &out_path)?;
        self.status_toast = Some(format!("Exported 1:1 PDF {}", out_path.display()));
        Ok(out_path)
    }

    pub fn export_urdf(&mut self) -> Result<PathBuf, String> {
        let out_dir = PathBuf::from("exports").join(format!("{}-urdf", self.export_stem()));
        let stem = self.export_stem();
        let joints = urdf_joints_for_doc(&self.doc, &stem, &self.mesh);
        let rep = parts_fab::write_urdf_bundle(&out_dir, &stem, &self.mesh, &joints)?;
        self.status_toast = Some(format!(
            "Exported URDF {} ({} links, {} joints)",
            rep.urdf_path.display(),
            rep.validation.link_count,
            rep.validation.joint_count
        ));
        Ok(out_dir)
    }

    pub fn export_drawing_pdf(&mut self) -> Result<PathBuf, String> {
        let out_dir = PathBuf::from("dist");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create dist directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-drawing.pdf", self.export_stem()));
        let opts = DrawingOptions::default();
        let report = parts_fab::write_engineering_drawing_pdf(
            &out_path, &self.doc, &self.mesh, &self.fab, &opts,
        )?;
        let kb = (report.pdf_bytes as f64 / 1024.0).max(0.1);
        self.status_toast = Some(format!(
            "Saved {} ({kb:.1} KB · {})",
            out_path.display(),
            report.scale_label
        ));
        Ok(out_path)
    }

    pub fn export_gcode(&mut self) -> Result<PathBuf, String> {
        self.slice_options.vertical_bore_undersize_mm = self
            .cal
            .vertical_bore
            .map(|b| b.undersize_mm)
            .unwrap_or(self.cal.xy_hole_shrink_mm);
        let working_mesh = if self.pre_warp_enabled {
            let warp = self
                .warp_report
                .clone()
                .unwrap_or_else(|| multiphysics::run_warpage(&self.doc, &self.mesh));
            let samples = multiphysics::warp_report_to_fab_samples(&warp);
            self.warp_report = Some(warp);
            let (comp_mesh, _) =
                parts_fab::apply_inverse_prewarp_to_mesh(&self.mesh, &samples, 1.5);
            comp_mesh
        } else {
            SceneMesh::clone(&self.mesh)
        };
        let mut build = parts_fab::slice_model(&self.doc, &working_mesh, &self.slice_options);
        if self.mouse_ears_enabled {
            self.refresh_mouse_ears();
            if !self.mouse_ear_disks.is_empty() {
                let ears_gcode = parts_fab::mouse_ears_to_gcode(
                    &self.mouse_ear_disks,
                    self.slice_options.nozzle_mm,
                    1200.0,
                );
                if let Some(pos) = build.gcode.find("; LAYER:0") {
                    build.gcode.insert_str(pos, &ears_gcode);
                } else {
                    build.gcode.push_str(&ears_gcode);
                }
            }
        }
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}.gcode", self.export_stem()));
        std::fs::write(&out_path, &build.gcode)
            .map_err(|e| format!("failed to write {}: {e}", out_path.display()))?;
        self.build_oracle = Some(build.oracle.clone());
        self.status_toast = Some(format!(
            "Exported {} ({} layers · {} arcs)",
            out_path.display(),
            build.total_layers,
            build.oracle.g2_g3_arcs
        ));
        Ok(out_path)
    }

    pub fn export_bom_file(&mut self, fmt: &str) -> Result<PathBuf, String> {
        let (ext, body) = match fmt.to_ascii_lowercase().as_str() {
            "toml" => ("toml", parts_fab::export_bom_toml(&self.fab, &self.doc)),
            "csv" => ("csv", parts_fab::export_bom_csv(&self.fab)),
            "md" | "markdown" => ("md", parts_fab::export_bom_markdown(&self.fab, &self.doc)),
            other => return Err(format!("unsupported BOM format: {other}")),
        };
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-bom.{ext}", self.export_stem()));
        std::fs::write(&out_path, body)
            .map_err(|e| format!("failed to write {}: {e}", out_path.display()))?;
        self.status_toast = Some(format!("Exported {}", out_path.display()));
        Ok(out_path)
    }

    pub fn export_bundle_dir(&mut self) -> Result<PathBuf, String> {
        self.slice_options.vertical_bore_undersize_mm = self
            .cal
            .vertical_bore
            .map(|b| b.undersize_mm)
            .unwrap_or(self.cal.xy_hole_shrink_mm);
        let build = parts_fab::slice_model(&self.doc, &self.mesh, &self.slice_options);
        let proof_json = serde_json::to_string_pretty(&self.proof)
            .map_err(|e| format!("failed to serialize proof report: {e}"))?;
        let out_dir = PathBuf::from("exports").join(format!("{}-bundle", self.export_stem()));
        parts_fab::export_build_bundle(
            &out_dir,
            &self.doc,
            &self.mesh,
            &self.fab,
            &build,
            &proof_json,
        )?;
        self.build_oracle = Some(build.oracle.clone());
        self.status_toast = Some(format!("Exported bundle {}", out_dir.display()));
        Ok(out_dir)
    }

    pub fn poll_watchers(&mut self, now_secs: f64) -> bool {
        if now_secs - self.last_poll_secs < 0.35 {
            return false;
        }
        self.last_poll_secs = now_secs;
        let mut changed = false;

        if self.status_toast.as_deref() == Some(COPIED) {
            let since = *self.copied_since.get_or_insert(now_secs);
            if now_secs - since >= COPIED_SECS {
                self.status_toast = None;
                self.copied_since = None;
                changed = true;
            }
        }

        if let Some(path) = self.doc.source_path.clone() {
            let cur_mtime = file_mtime_of(&path);
            if cur_mtime.is_some() && cur_mtime != self.file_mtime {
                self.file_mtime = cur_mtime;
                match load_doc_from_path(&path) {
                    Ok((doc, sidecar, _)) => {
                        self.doc = doc;
                        self.sidecar = sidecar;
                        self.source_error = None;
                        self.overrides.clear();
                        self.rebuild_geometry();
                        self.refresh_code_diff();
                        self.status_toast = Some("Reloaded from file".into());
                    }
                    Err(err) => {
                        // Keep the last valid solid visible while reporting the parse error.
                        self.source_error = Some(err);
                        self.build_failed = false;
                    }
                }
                changed = true;
            }
        }

        if self.theme_preset == ThemePreset::Omarchy {
            let cur_omarchy = omarchy_colors_path().and_then(|p| file_mtime_of(&p));
            if cur_omarchy != self.omarchy_mtime {
                self.omarchy_mtime = cur_omarchy;
                self.palette = ThemePreset::Omarchy.resolve();
                self.sync_viewport_theme();
                changed = true;
            }
        }

        changed
    }

    pub fn display_filename(&self) -> String {
        if let Some(path) = &self.doc.source_path
            && let Some(name) = path.file_name().and_then(|n| n.to_str())
        {
            return name.to_string();
        }
        match self.doc.model_kind {
            ModelKind::BearingBlock => "bearing-block.parts".into(),
            ModelKind::CableClip => "cable-clip.parts".into(),
            ModelKind::ElectronicsEnclosure => "electronics-enclosure.parts".into(),
            ModelKind::GearedLatch => "geared-latch.parts".into(),
            ModelKind::ServoBracket => "servo-bracket.parts".into(),
            ModelKind::ActuatorPod => "actuator-pod.parts".into(),
            ModelKind::Declarative => "design.parts".into(),
            ModelKind::External(_) => "external.cad".into(),
        }
    }
}

/// Splits drifted cylinders into shifted and resized bores. Only an inward-facing wall that runs
/// all the way round, in a printed part, is a bore: bolt shanks, corner radii and slot ends drift
/// too, but nobody drills them.
fn count_bores(mesh: &SceneMesh, drifts: &[BoreDrift]) -> (usize, usize) {
    struct Wall {
        centre: Vec3,
        /// Two directions across the axis.
        across: [Vec3; 2],
        shifted: bool,
        facing: f32,
        /// One bit for each eighth of a turn the wall covers.
        octants: u8,
    }
    let mut walls: HashMap<u32, Wall> = HashMap::new();
    for drift in drifts {
        if let Some(face) = mesh.face_by_path(&drift.face_path)
            && !face.is_bought
            && let SurfaceKind::Cylinder { axis, .. } = face.kind
        {
            let aside = if axis.x.abs() < 0.7 {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            let u = axis.cross(aside);
            let wall = Wall {
                centre: face.centroid,
                across: [u, axis.cross(u)],
                shifted: drift.center_shift_mm > 0.05,
                facing: 0.0,
                octants: 0,
            };
            walls.insert(face.face_id, wall);
        }
    }
    for vertex in &mesh.vertices {
        let Some(wall) = walls.get_mut(&vertex.face_id) else {
            continue;
        };
        let normal = Vec3::from_array(vertex.normal);
        let [x, y] = wall.across.map(|dir| normal.dot(dir));
        // Skip flats that share the face, such as the ring a counterbore leaves.
        if x.hypot(y) < 0.5 {
            continue;
        }
        let turn = y.atan2(x) / std::f32::consts::TAU + 0.5;
        wall.octants |= 1 << ((turn * 8.0) as u32).min(7);
        wall.facing += normal.dot(Vec3::from_array(vertex.pos).sub(wall.centre));
    }
    let bores = walls
        .values()
        .filter(|w| w.octants == u8::MAX && w.facing < 0.0);
    let (shifted, resized): (Vec<_>, Vec<_>) = bores.partition(|w| w.shifted);
    (shifted.len(), resized.len())
}

/// The load the Try It bench opens at: the largest one a `must hold` rule declares, and never
/// less than the default hand load, so a light rule still gets a real push.
fn working_load_n(doc: &PartDoc) -> f32 {
    parts_proof::extract_must_hold_rules(doc)
        .iter()
        .map(|rule| rule.force_n)
        .fold(SimInputs::default().load_n, f32::max)
}

fn working_inputs(doc: &PartDoc) -> SimInputs {
    SimInputs {
        load_n: working_load_n(doc),
        ..SimInputs::default()
    }
}

fn placeholder_cnc_dfm() -> CncDfmReport {
    CncDfmReport {
        passed: true,
        mode: CncMachineMode::Indexed3Plus2,
        recommended_setups: vec!["+Z".into()],
        accessible_face_pct: 100.0,
        undercut_faces: Vec::new(),
        min_internal_radius_mm: None,
        max_pocket_ld_ratio: 0.0,
        min_wall_mm: 0.0,
        iso286_results: Vec::new(),
        findings: Vec::new(),
        checks: Vec::new(),
    }
}

pub fn compute_cnc_dfm_for_doc(doc: &PartDoc, mesh: &SceneMesh) -> CncDfmReport {
    let iso286_fits = if matches!(doc.model_kind, ModelKind::ServoBracket) {
        vec![(
            "cnc_base.bearing_bore".to_string(),
            20.0,
            "H7/g6".to_string(),
        )]
    } else {
        Vec::new()
    };
    let cfg = CncDfmConfig {
        mode: CncMachineMode::Indexed3Plus2,
        material: CncMaterial::Aluminum6061,
        min_tool_diameter_mm: 3.0,
        max_pocket_ld_ratio: 6.0,
        iso286_fits,
    };
    parts_proof::evaluate_cnc_dfm(doc, mesh, &cfg)
}

pub fn urdf_joints_for_doc(
    doc: &PartDoc,
    stem: &str,
    mesh: &SceneMesh,
) -> Vec<parts_fab::UrdfJointSpec> {
    if !doc.joints.is_empty() {
        let declared = parts_fab::urdf_joints_from_decls(&doc.joints, mesh);
        if !declared.is_empty() {
            return declared;
        }
    }
    parts_fab::infer_urdf_joints(stem, mesh)
}

pub fn sheet_spec_for_doc(
    doc: &PartDoc,
    stem: &str,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
) -> parts_fab::SheetPartSpec {
    if !doc.sheet_decls.is_empty() {
        // Re-evaluate declarative sheet dimensions when live param overrides differ from defaults.
        let evaluated_decl = if matches!(doc.model_kind, ModelKind::Declarative)
            && !params.is_empty()
            && !doc.source.is_empty()
            && let Ok(prog) = parts_lang::ast::parse_program(&doc.source, false)
            && let Ok(ev) =
                parts_lang::eval::eval_program(&prog, params, doc.source_path.as_deref())
            && let Some(first) = ev.sheet_decls.into_iter().next()
        {
            first
        } else {
            doc.sheet_decls[0].clone()
        };
        return parts_fab::sheet_spec_from_decl(stem, &evaluated_decl);
    }

    let mut spec = parts_fab::default_sheet_spec_for_scene(stem, mesh);
    if matches!(doc.model_kind, ModelKind::ServoBracket) {
        if let Some(&t) = params.get("sheet_t") {
            spec.thickness_mm = f64::from(t.clamp(0.5, 10.0));
        }
        if let Some(&r) = params.get("bend_r") {
            let r64 = f64::from(r.clamp(0.5, 25.0));
            for fl in &mut spec.flanges {
                fl.inner_radius_mm = r64;
            }
        }
    }
    spec
}

pub fn compute_sheet_unfold_for_doc(
    doc: &PartDoc,
    mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
) -> SheetUnfoldReport {
    let stem = doc
        .source_path
        .as_ref()
        .and_then(|p| p.file_stem())
        .and_then(|s| s.to_str())
        .unwrap_or(&doc.title);
    let spec = sheet_spec_for_doc(doc, stem, mesh, params);
    parts_fab::unfold_sheet_metal(&spec)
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

pub fn export_ap242_for_doc(
    doc: &PartDoc,
    mesh: &SceneMesh,
    overrides: &BTreeMap<String, f32>,
    out_path: &Path,
) -> Result<(), String> {
    let mut effective = doc.current_params();
    for (k, v) in overrides {
        effective.insert(k.clone(), *v);
    }
    let baseline = doc.default_params();

    match &doc.model_kind {
        ModelKind::ServoBracket => {
            let sp = parts_lang::servo_bracket_params_from_map(&effective);
            let (solids, nurbs_faces, pmi, colors) = parts_geom::build_servo_bracket_ap242(&sp);
            parts_geom::export_ap242_step(&solids, &nurbs_faces, &pmi, &colors, out_path)
        }
        _ => {
            let solids = match &doc.model_kind {
                ModelKind::ElectronicsEnclosure => {
                    parts_geom::build_electronics_enclosure_brep(&effective, Some(&baseline))
                }
                ModelKind::GearedLatch => {
                    parts_geom::build_geared_latch_brep(&effective, 0.0, Some(&baseline))
                }
                ModelKind::Declarative => {
                    let is_pd =
                        parts_lang::is_partdown_source(&doc.source, doc.source_path.as_deref());
                    if let Ok(prog) = parts_lang::ast::parse_program(&doc.source, is_pd)
                        && let Ok(eval) = parts_lang::eval::eval_program(
                            &prog,
                            &effective,
                            doc.source_path.as_deref(),
                        )
                        && !eval.solids.is_empty()
                    {
                        eval.solids
                    } else {
                        parts_geom::brep_solids_from_scene_mesh(mesh)
                    }
                }
                _ => parts_geom::brep_solids_from_scene_mesh(mesh),
            };
            let colors: Vec<StepStyleColor> = solids
                .iter()
                .map(|s| StepStyleColor {
                    face_or_part: s.name.clone(),
                    rgb: s.color,
                })
                .collect();
            let pmi = build_pmi_from_doc(doc, mesh);
            parts_geom::export_ap242_step(&solids, &[], &pmi, &colors, out_path)
        }
    }
}

fn build_pmi_from_doc(doc: &PartDoc, mesh: &SceneMesh) -> Vec<StepPmiAnnotation> {
    let default_target = mesh
        .parts
        .first()
        .map(|p| p.name.clone())
        .unwrap_or_else(|| "model".into());
    let mut pmi = Vec::new();
    if let Some(datum_face) = mesh
        .faces
        .iter()
        .find(|f| !f.is_bought && f.path.contains("bottom"))
    {
        pmi.push(StepPmiAnnotation {
            id: "PMI-DATUM-A".into(),
            kind: PmiKind::Datum,
            target_face: datum_face.path.clone(),
            label: "DATUM A (Primary Base)".into(),
            nominal_mm: None,
            lower_tol_mm: None,
            upper_tol_mm: None,
            datum_ref: Some("A".into()),
        });
    }
    for (idx, rule) in doc.must_rules.iter().enumerate() {
        let target_face = mesh
            .faces
            .iter()
            .find(|f| rule.raw.contains(&f.path))
            .map(|f| f.path.clone())
            .unwrap_or_else(|| default_target.clone());
        let kind = if rule.raw.contains("fit(") {
            PmiKind::Iso286Fit
        } else {
            PmiKind::MustRule
        };
        pmi.push(StepPmiAnnotation {
            id: format!("PMI-{:02}", idx + 1),
            kind,
            target_face,
            label: rule.raw.clone(),
            nominal_mm: None,
            lower_tol_mm: None,
            upper_tol_mm: None,
            datum_ref: None,
        });
    }
    pmi
}

pub fn export_mesh_to_path(mesh: &SceneMesh, fmt: &str, out_path: &Path) -> Result<(), String> {
    if let Some(parent) = out_path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
    }
    match fmt.to_ascii_lowercase().as_str() {
        "step" | "stp" => parts_geom::export_step(mesh, out_path),
        "3mf" => parts_geom::export_3mf(mesh, out_path),
        "stl" => parts_geom::export_stl(mesh, out_path),
        other => Err(format!(
            "unsupported export format '{other}' (expected step, 3mf, or stl)"
        )),
    }
}

pub fn resolve_existing_path(input: &str) -> Result<PathBuf, String> {
    let direct = PathBuf::from(input);
    if direct.is_file() {
        return Ok(direct);
    }
    let in_samples = PathBuf::from("samples").join(input);
    if in_samples.is_file() {
        return Ok(in_samples);
    }
    Err(format!("file not found: {input}"))
}

pub fn load_doc_from_path(
    path: &Path,
) -> Result<(PartDoc, SidecarView, Option<SystemTime>), String> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let mtime = file_mtime_of(path);
    let sidecar = parts_lang::load_sidecar(path);
    if ext == "stl" || ext == "3mf" || ext == "step" || ext == "stp" {
        let title = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("External Model")
            .to_string();
        let doc = PartDoc {
            source_path: Some(path.to_path_buf()),
            title,
            model_kind: ModelKind::External(path.to_path_buf()),
            source: format!("// Imported external CAD file: {}\n", path.display()),
            params: Vec::new(),
            bought: Vec::new(),
            must_rules: Vec::new(),
            printer_profile: "Bambu Lab P1S".into(),
            material: "PETG".into(),
            nozzle_mm: 0.4,
            layer_mm: 0.20,
            face_source_lines: BTreeMap::new(),
            unit_errors: Vec::new(),
            ref_errors: Vec::new(),
            heat_sources: Vec::new(),
            fans: Vec::new(),
            magnets: Vec::new(),
            motors: Vec::new(),
            sheet_decls: Vec::new(),
            joints: Vec::new(),
            ..PartDoc::default()
        };
        return Ok((doc, sidecar, mtime));
    }

    let source = std::fs::read_to_string(path)
        .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
    let doc = if ext == "part" || parts_lang::is_partdown_source(&source, Some(path)) {
        parts_lang::parse_partdown2(&source, Some(path))?
    } else {
        parts_lang::parse_parts(&source, Some(path))?
    };
    Ok((doc, sidecar, mtime))
}

fn load_sample_doc(
    sample_idx: usize,
) -> (PartDoc, Option<String>, SidecarView, Option<SystemTime>) {
    let (sample_file, embedded_src, kind, fallback_title) = match sample_idx {
        1 => (
            "samples/cable-clip.parts",
            parts_lang::sample_cable_clip_source(),
            ModelKind::CableClip,
            "PETG Desk Cable Clip",
        ),
        2 => (
            "samples/electronics-enclosure.parts",
            parts_lang::sample_electronics_enclosure_source(),
            ModelKind::ElectronicsEnclosure,
            "ESP32 Sensor Enclosure",
        ),
        3 => (
            "samples/geared-latch.parts",
            parts_lang::sample_geared_latch_source(),
            ModelKind::GearedLatch,
            "Geared Compliant Latch",
        ),
        4 => (
            "samples/servo-bracket.parts",
            parts_lang::sample_servo_bracket_source(),
            ModelKind::ServoBracket,
            "Precision CNC Servo Bracket",
        ),
        5 => (
            "samples/actuator-pod.parts",
            parts_lang::sample_actuator_pod_source(),
            ModelKind::ActuatorPod,
            "Forced-Air Robotic Actuator Pod",
        ),
        6 => (
            "samples/rover-actuator/rover-actuator.parts",
            include_str!("../../../samples/rover-actuator/rover-actuator.parts"),
            ModelKind::Declarative,
            "Rover Joint Actuator v3",
        ),
        _ => (
            "samples/bearing-block.parts",
            parts_lang::sample_bearing_block_source(),
            ModelKind::BearingBlock,
            "608-2RS Bearing Block",
        ),
    };

    let sample_path = {
        let rel = PathBuf::from(sample_file);
        if rel.is_file() || sample_idx != 6 {
            rel
        } else {
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../..")
                .join(sample_file)
        }
    };
    if sample_path.is_file()
        && let Ok((mut doc, sidecar, mtime)) = load_doc_from_path(&sample_path)
    {
        if sample_idx == 2
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::ElectronicsEnclosure;
        }
        if sample_idx == 3
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::GearedLatch;
        }
        if sample_idx == 4
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::ServoBracket;
        }
        if sample_idx == 5
            && let ModelKind::External(ref p) = doc.model_kind
            && !p.is_file()
        {
            doc.model_kind = ModelKind::ActuatorPod;
        }
        return (doc, None, sidecar, mtime);
    }

    match parts_lang::parse_parts(embedded_src, None) {
        Ok(mut doc) => {
            if sample_idx == 2
                && let ModelKind::External(ref p) = doc.model_kind
                && !p.is_file()
            {
                doc.model_kind = ModelKind::ElectronicsEnclosure;
            }
            if sample_idx == 3
                && let ModelKind::External(ref p) = doc.model_kind
                && !p.is_file()
            {
                doc.model_kind = ModelKind::GearedLatch;
            }
            if sample_idx == 4
                && let ModelKind::External(ref p) = doc.model_kind
                && !p.is_file()
            {
                doc.model_kind = ModelKind::ServoBracket;
            }
            if sample_idx == 5
                && let ModelKind::External(ref p) = doc.model_kind
                && !p.is_file()
            {
                doc.model_kind = ModelKind::ActuatorPod;
            }
            (doc, None, SidecarView::default(), None)
        }
        Err(err) => {
            let fallback = PartDoc {
                source_path: None,
                title: fallback_title.into(),
                model_kind: kind,
                source: embedded_src.to_string(),
                params: Vec::new(),
                bought: Vec::new(),
                must_rules: Vec::new(),
                printer_profile: "Bambu Lab P1S".into(),
                material: "PETG".into(),
                nozzle_mm: 0.4,
                layer_mm: 0.20,
                face_source_lines: BTreeMap::new(),
                unit_errors: Vec::new(),
                ref_errors: Vec::new(),
                heat_sources: Vec::new(),
                fans: Vec::new(),
                magnets: Vec::new(),
                motors: Vec::new(),
                sheet_decls: Vec::new(),
                joints: Vec::new(),
                ..PartDoc::default()
            };
            (fallback, Some(err), SidecarView::default(), None)
        }
    }
}

fn file_mtime_of(path: &Path) -> Option<SystemTime> {
    std::fs::metadata(path).ok()?.modified().ok()
}

fn run_git_diff_head(path: &Path) -> Option<Vec<CodeDiffLine>> {
    let abs = std::fs::canonicalize(path).ok()?;
    let dir = abs.parent()?;
    // An untracked file has an empty diff too, which must not read as "no changes".
    let tracked = Command::new("git")
        .current_dir(dir)
        .args(["ls-files", "--error-unmatch", "--"])
        .arg(&abs)
        .output()
        .ok()?;
    if !tracked.status.success() {
        return None;
    }
    let out = Command::new("git")
        .current_dir(dir)
        .args(["diff", "-U3", "HEAD", "--"])
        .arg(&abs)
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let stdout = String::from_utf8_lossy(&out.stdout);
    if stdout.trim().is_empty() {
        return Some(Vec::new());
    }
    Some(parse_unified_diff(&stdout))
}

/// Parses standard unified diff output (`git diff -U3`) into structured `CodeDiffLine`s.
pub fn parse_unified_diff(raw: &str) -> Vec<CodeDiffLine> {
    let mut out = Vec::new();
    let mut old_ln = 0usize;
    let mut new_ln = 0usize;
    let mut in_hunk = false;

    for line in raw.lines() {
        if line.starts_with("@@ ") {
            if let Some((o, n)) = parse_hunk_header(line) {
                old_ln = o;
                new_ln = n;
                in_hunk = true;
                out.push(CodeDiffLine {
                    kind: DiffLineKind::HunkHeader,
                    old_line: None,
                    new_line: None,
                    text: line.to_string(),
                });
            }
            continue;
        }
        if !in_hunk {
            continue;
        }
        if let Some(rest) = line.strip_prefix('+') {
            out.push(CodeDiffLine {
                kind: DiffLineKind::Added,
                old_line: None,
                new_line: Some(new_ln),
                text: rest.to_string(),
            });
            new_ln += 1;
        } else if let Some(rest) = line.strip_prefix('-') {
            out.push(CodeDiffLine {
                kind: DiffLineKind::Removed,
                old_line: Some(old_ln),
                new_line: None,
                text: rest.to_string(),
            });
            old_ln += 1;
        } else if let Some(rest) = line.strip_prefix(' ') {
            out.push(CodeDiffLine {
                kind: DiffLineKind::Context,
                old_line: Some(old_ln),
                new_line: Some(new_ln),
                text: rest.to_string(),
            });
            old_ln += 1;
            new_ln += 1;
        } else if line.starts_with('\\') {
            continue;
        }
    }
    out
}

fn parse_hunk_header(line: &str) -> Option<(usize, usize)> {
    let rest = line.strip_prefix("@@ ")?;
    let end = rest.find(" @@")?;
    let header = &rest[..end];
    let mut parts = header.split_whitespace();
    let old_tok = parts.next()?.strip_prefix('-')?;
    let new_tok = parts.next()?.strip_prefix('+')?;
    let old_start: usize = old_tok.split(',').next()?.parse().ok()?;
    let new_start: usize = new_tok.split(',').next()?.parse().ok()?;
    Some((old_start, new_start))
}

/// Computes a clean unified diff with `context` surrounding lines between `old` and `new`.
pub fn compute_unified_diff(old: &str, new: &str, context: usize) -> Vec<CodeDiffLine> {
    if old == new {
        return Vec::new();
    }
    let old_lines: Vec<&str> = old.lines().collect();
    let new_lines: Vec<&str> = new.lines().collect();
    let n = old_lines.len();
    let m = new_lines.len();

    // Trim shared prefix and suffix so LCS stays small and fast on large files.
    let mut prefix = 0usize;
    while prefix < n && prefix < m && old_lines[prefix] == new_lines[prefix] {
        prefix += 1;
    }
    let mut suffix = 0usize;
    while suffix + prefix < n
        && suffix + prefix < m
        && old_lines[n - 1 - suffix] == new_lines[m - 1 - suffix]
    {
        suffix += 1;
    }

    let old_mid = &old_lines[prefix..n - suffix];
    let new_mid = &new_lines[prefix..m - suffix];
    let a_len = old_mid.len();
    let b_len = new_mid.len();

    let mut ops: Vec<CodeDiffLine> = Vec::with_capacity(n + m);
    for (i, &ln) in old_lines[..prefix].iter().enumerate() {
        ops.push(CodeDiffLine {
            kind: DiffLineKind::Context,
            old_line: Some(i + 1),
            new_line: Some(i + 1),
            text: ln.to_string(),
        });
    }

    // LCS DP over the changed middle slice (bounded fallback for very huge files).
    if a_len.saturating_mul(b_len) <= 400_000 {
        let cols = b_len + 1;
        let mut dp = vec![0u32; (a_len + 1) * cols];
        for i in (0..a_len).rev() {
            for j in (0..b_len).rev() {
                dp[i * cols + j] = if old_mid[i] == new_mid[j] {
                    dp[(i + 1) * cols + (j + 1)] + 1
                } else {
                    dp[(i + 1) * cols + j].max(dp[i * cols + (j + 1)])
                };
            }
        }
        let mut i = 0usize;
        let mut j = 0usize;
        while i < a_len || j < b_len {
            if i < a_len && j < b_len && old_mid[i] == new_mid[j] {
                ops.push(CodeDiffLine {
                    kind: DiffLineKind::Context,
                    old_line: Some(prefix + i + 1),
                    new_line: Some(prefix + j + 1),
                    text: old_mid[i].to_string(),
                });
                i += 1;
                j += 1;
            } else if i < a_len && (j == b_len || dp[(i + 1) * cols + j] >= dp[i * cols + (j + 1)])
            {
                ops.push(CodeDiffLine {
                    kind: DiffLineKind::Removed,
                    old_line: Some(prefix + i + 1),
                    new_line: None,
                    text: old_mid[i].to_string(),
                });
                i += 1;
            } else {
                ops.push(CodeDiffLine {
                    kind: DiffLineKind::Added,
                    old_line: None,
                    new_line: Some(prefix + j + 1),
                    text: new_mid[j].to_string(),
                });
                j += 1;
            }
        }
    } else {
        for (i, &ln) in old_mid.iter().enumerate() {
            ops.push(CodeDiffLine {
                kind: DiffLineKind::Removed,
                old_line: Some(prefix + i + 1),
                new_line: None,
                text: ln.to_string(),
            });
        }
        for (j, &ln) in new_mid.iter().enumerate() {
            ops.push(CodeDiffLine {
                kind: DiffLineKind::Added,
                old_line: None,
                new_line: Some(prefix + j + 1),
                text: ln.to_string(),
            });
        }
    }

    for k in 0..suffix {
        ops.push(CodeDiffLine {
            kind: DiffLineKind::Context,
            old_line: Some(n - suffix + k + 1),
            new_line: Some(m - suffix + k + 1),
            text: old_lines[n - suffix + k].to_string(),
        });
    }

    // Group changed runs with `context` surrounding lines into unified hunks.
    let changed_indices: Vec<usize> = ops
        .iter()
        .enumerate()
        .filter_map(|(idx, op)| (op.kind != DiffLineKind::Context).then_some(idx))
        .collect();
    if changed_indices.is_empty() {
        return Vec::new();
    }

    let mut ranges: Vec<(usize, usize)> = Vec::new();
    for idx in changed_indices {
        let start = idx.saturating_sub(context);
        let end = (idx + context + 1).min(ops.len());
        if let Some(last) = ranges.last_mut()
            && start <= last.1
        {
            last.1 = last.1.max(end);
        } else {
            ranges.push((start, end));
        }
    }

    let mut out = Vec::new();
    for (start, end) in ranges {
        let slice = &ops[start..end];
        let old_start = slice.iter().find_map(|l| l.old_line).unwrap_or(1);
        let new_start = slice.iter().find_map(|l| l.new_line).unwrap_or(1);
        let old_count = slice.iter().filter(|l| l.old_line.is_some()).count();
        let new_count = slice.iter().filter(|l| l.new_line.is_some()).count();
        out.push(CodeDiffLine {
            kind: DiffLineKind::HunkHeader,
            old_line: None,
            new_line: None,
            text: format!("@@ -{old_start},{old_count} +{new_start},{new_count} @@"),
        });
        out.extend(slice.iter().cloned());
    }
    out
}

/// Builds `(program, args)` to launch an external editor at an optional 1-based line number.
pub fn editor_launch_spec(
    editor_cmd: &str,
    path: &Path,
    line: Option<usize>,
) -> Option<(String, Vec<String>)> {
    let mut parts = editor_cmd.split_whitespace();
    let program = parts.next()?.to_string();
    let mut args: Vec<String> = parts.map(str::to_string).collect();
    let base = Path::new(&program)
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or(&program)
        .to_ascii_lowercase();
    let path_str = path.display().to_string();
    match (base.as_str(), line) {
        ("code" | "code-insiders" | "codium" | "cursor" | "windsurf", Some(ln)) => {
            args.push("--goto".into());
            args.push(format!("{path_str}:{ln}"));
        }
        ("zed" | "hx" | "helix", Some(ln)) => {
            args.push(format!("{path_str}:{ln}"));
        }
        ("nvim" | "vim" | "vi" | "nano" | "emacs" | "emacsclient", Some(ln)) => {
            args.push(format!("+{ln}"));
            args.push(path_str);
        }
        _ => {
            args.push(path_str);
        }
    }
    Some((program, args))
}

#[cfg(not(test))]
fn copy_to_system_clipboard(text: &str) -> bool {
    use std::io::Write;
    use std::process::Stdio;
    let candidates: &[(&str, &[&str])] = &[
        ("wl-copy", &[]),
        ("xclip", &["-selection", "clipboard"]),
        ("xsel", &["--clipboard", "--input"]),
        ("pbcopy", &[]),
    ];
    for &(prog, args) in candidates {
        if let Ok(mut child) = Command::new(prog)
            .args(args)
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
        {
            if let Some(mut stdin) = child.stdin.take() {
                let _ = stdin.write_all(text.as_bytes());
            }
            let _ = child.wait();
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unified_diff_computes_and_parses_single_line_param_edit() {
        let old = parts_lang::sample_bearing_block_source();
        let new = parts_lang::rewrite_param_in_source(old, "pitch", 60.0).unwrap();
        let diff = compute_unified_diff(old, &new, 2);
        assert!(diff.iter().any(|l| l.kind == DiffLineKind::HunkHeader));
        assert_eq!(
            diff.iter()
                .filter(|l| l.kind == DiffLineKind::Removed)
                .count(),
            1
        );
        assert_eq!(
            diff.iter()
                .filter(|l| l.kind == DiffLineKind::Added)
                .count(),
            1
        );

        let raw =
            "@@ -10,3 +10,3 @@\n context\n-param pitch = 54.0 mm\n+param pitch = 60.0 mm\n after\n";
        let parsed = parse_unified_diff(raw);
        assert_eq!(parsed.len(), 5);
        assert_eq!(parsed[0].kind, DiffLineKind::HunkHeader);
        assert_eq!(parsed[2].old_line, Some(11));
        assert_eq!(parsed[3].new_line, Some(11));
    }

    #[test]
    fn bidirectional_face_code_sync_and_third_sample_work() {
        let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
        st.select_face_by_path("housing.seat");
        let line = st
            .highlighted_code_line
            .expect("housing.seat maps to a line");
        assert!(line >= 1);

        // Reverse lookup: clicking the `pitch` param line selects a mount face.
        let pitch_line = st
            .doc
            .params
            .iter()
            .find(|p| p.name == "pitch")
            .unwrap()
            .line;
        st.select_code_line(pitch_line);
        let selected_path = st
            .selected_face
            .and_then(|id| st.mesh.face_by_id(id))
            .map(|f| f.path.clone())
            .unwrap_or_default();
        assert!(
            selected_path.starts_with("housing.mounts"),
            "expected mount face for pitch line, got {selected_path}"
        );

        // Switch to 3rd flagship sample (ESP32 Sensor Enclosure).
        st.switch_model(2);
        assert_eq!(st.active_sample, 2);
        assert!(!st.mesh.vertices.is_empty());
        assert!(st.mesh.watertight);
    }

    #[test]
    fn reload_source_str_preserves_last_good_solid_on_error() {
        let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
        let good_verts = st.mesh.vertices.len();
        assert!(good_verts > 0);
        assert!(st.mesh.watertight);

        let err = st
            .reload_source_str("parts 1\nparam bore_d = 22.2 in 21..23 \"Missing mm\"\n")
            .unwrap_err();
        assert!(err.contains("#UNIT!"), "expected #UNIT! error, got: {err}");
        assert!(st.source_error.is_some());
        assert_eq!(st.mesh.vertices.len(), good_verts);
        assert!(st.mesh.watertight);
    }

    #[test]
    fn changes_view_measures_the_same_diff_as_the_cli() {
        let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
        let kept = st.mesh.clone();
        st.set_param_exact("pitch", 62.0);
        assert!(
            st.changes.is_none(),
            "nothing is measured until it is shown"
        );

        st.set_render_mode(RenderMode::SpatialDiff);
        let cli = parts_geom::compute_spatial_diff(&st.mesh, &kept);
        let tag = |path: &str| st.mesh.face_by_path(path).map(|f| f.diff);
        for path in ["bolt_left.head", "bolt_right.shank", "housing.rib_left"] {
            assert_eq!(tag(path), Some(DiffTag::Shifted), "{path}");
        }
        for face in &cli.diff_mesh.faces {
            assert_eq!(tag(&face.path), Some(face.diff), "{}", face.path);
        }
        let shown = st.viewport.lock().unwrap().mesh.clone();
        assert!(
            Arc::ptr_eq(&shown, &st.mesh),
            "the viewport draws the measured solid"
        );

        let report = st.changes.as_ref().expect("measured");
        assert!((report.iou - cli.volumetric_iou).abs() < 1e-6);
        // Six cylinders move; four of them are bolts.
        assert_eq!((report.bores_shifted, report.bores_resized), (2, 0));
        assert_eq!(report.drifts.len(), 6);

        // Dragging on while the view is open keeps measuring; a resized seat is not a shift.
        st.reset_edits();
        assert!(st.changes.is_none());
        st.set_param_exact("bore_d", 22.6);
        let report = st.changes.as_ref().expect("measured on rebuild");
        assert_eq!((report.bores_shifted, report.bores_resized), (0, 1));
    }

    #[test]
    fn kept_values_and_open_latches_are_not_changes() {
        let clean = |st: &AppState| st.mesh.faces.iter().all(|f| f.diff == DiffTag::Unchanged);

        let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
        st.doc.source_path = None;
        st.set_render_mode(RenderMode::SpatialDiff);
        st.set_param_exact("pitch", 62.0);
        assert!(!clean(&st));
        st.keep_edits();
        assert!(clean(&st), "a kept value is the new baseline");

        let mut st = AppState::new_with_sample(1, ThemePreset::Graphite);
        st.set_render_mode(RenderMode::SpatialDiff);
        st.set_param_exact("width", 20.0);
        let at_rest = st.changes.as_ref().expect("measured").drifts.len();
        st.set_latch_angle(40.0);
        let swung = st.changes.as_ref().expect("measured").drifts.len();
        assert_eq!(swung, at_rest, "the baseline swings with the latch");
    }

    #[test]
    fn every_named_face_leads_to_a_source_line() {
        for sample in 0..3 {
            let st = AppState::new_with_sample(sample, ThemePreset::Graphite);
            for face in &st.mesh.faces {
                assert!(
                    st.code_line_for_face(&face.path).is_some(),
                    "{} has no source line",
                    face.path
                );
            }
        }
        let st = AppState::new_with_sample(2, ThemePreset::Graphite);
        let line = |path: &str| st.code_line_for_face(path);
        assert_eq!(line("body.boss[0]_floor"), line("body.boss[0]"));
        assert_eq!(line("lid.mount[1]_cbore"), line("lid.mount[1]"));
        let screws = st
            .doc
            .bought
            .iter()
            .find(|b| b.name == "screws")
            .map(|b| b.line);
        assert_eq!(line("screw_fl.revolve[2]"), screws);
    }

    #[test]
    fn a_file_without_a_commit_never_reads_as_unchanged() {
        let dir = std::env::temp_dir().join(format!("parts_untracked_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let git = |args: &[&str]| {
            let out = Command::new("git").current_dir(&dir).args(args).output();
            assert!(out.expect("git runs").status.success(), "git {args:?}");
        };
        let file = dir.join("block.parts");
        std::fs::write(&file, parts_lang::sample_bearing_block_source()).unwrap();
        git(&["init", "-q"]);
        git(&[
            "-c",
            "user.name=t",
            "-c",
            "user.email=t@example.invalid",
            "commit",
            "-q",
            "--allow-empty",
            "-m",
            "start",
        ]);

        let mut st =
            AppState::from_target(Some(file.to_str().unwrap()), ThemePreset::Graphite).unwrap();
        assert_eq!(st.code_diff_base, CodeDiffBase::KeptFile);
        git(&["add", "block.parts"]);
        git(&[
            "-c",
            "user.name=t",
            "-c",
            "user.email=t@example.invalid",
            "commit",
            "-q",
            "-m",
            "block",
        ]);
        st.refresh_code_diff();
        assert_eq!(st.code_diff_base, CodeDiffBase::GitHead);
        assert!(st.code_diff_lines.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn grouped_parts_hide_and_show_together() {
        let mut st = AppState::new_with_sample(2, ThemePreset::Graphite);
        st.toggle_parts_visibility(&[2]);
        st.toggle_parts_visibility(&[2, 3, 4, 5]);
        assert!(
            (2..6).all(|i| st.is_part_hidden(i)),
            "a mixed group hides first"
        );
        st.toggle_parts_visibility(&[2, 3, 4, 5]);
        assert!((0..10).all(|i| !st.is_part_hidden(i)));
    }

    #[test]
    fn build_errors_clear_with_the_next_good_solid_but_source_errors_stay() {
        let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
        let _ = st.reload_source_str("hello");
        st.set_param_exact("pitch", 60.0);
        assert!(
            st.source_error.is_some(),
            "the file on disk is still broken"
        );

        let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
        st.source_error = Some("#SOLID! wall is thicker than the block".into());
        st.build_failed = true;
        st.set_param_exact("pitch", 60.0);
        assert!(st.source_error.is_none());
    }

    #[test]
    fn the_bench_load_follows_the_file_until_someone_moves_it() {
        let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
        let source = state.doc.source.clone();
        let heavier = source.replace("must hold 120 N", "must hold 160 N");
        state.reload_source_str(&heavier).expect("valid source");
        assert_eq!(
            (state.sim_inputs.load_n, state.max_load_n()),
            (160.0, 400.0)
        );

        state.set_load_n(90.0);
        state.reload_source_str(&source).expect("valid source");
        assert_eq!(state.sim_inputs.load_n, 90.0);

        // A load past the new end of the slider comes back onto it.
        state.set_load_n(300.0);
        let lighter = source.replace("must hold 120 N", "must hold 20 N");
        state.reload_source_str(&lighter).expect("valid source");
        assert_eq!(state.sim_inputs.load_n, 120.0);
    }

    #[test]
    fn physics_rules_are_read_with_their_units() {
        let read = PhysicsRule::parse;
        assert_eq!(
            read("must keep pcb_soc.die below 75 C"),
            Some(PhysicsRule::Temperature {
                face: "pcb_soc.die".into(),
                max_c: 75.0
            })
        );
        assert_eq!(
            read("must keep warp below 0.25 mm  # after cooling"),
            Some(PhysicsRule::Warp { max_mm: 0.25 })
        );
        assert_eq!(
            read("must survive drop 150 cm"),
            Some(PhysicsRule::Drop { height_m: 1.5 })
        );
        assert_eq!(
            read("must assemble 99.5% across 15..55 C"),
            Some(PhysicsRule::Assembly {
                min_yield_pct: 99.5,
                range: Some("15..55".into())
            })
        );
        for unanswered in [
            "must wall >= 2.0 mm",
            "must keep pcb_soc.die below 348 K",
            "must resonate above 180",
            "must survive drop 40 m onto concrete",
            "must pull 2.0 kg on mag_lid.magnet",
            "must assemble most of the time",
        ] {
            assert_eq!(read(unanswered), None, "{unanswered}");
        }
        assert!(PhysicsRule::covers("must keep pcb_soc.die below 348 K"));
        assert!(!PhysicsRule::covers("must wall >= 2.0 mm"));
    }

    #[test]
    fn physics_results_follow_the_model_and_the_load() {
        let mut state = AppState::new_with_sample(5, ThemePreset::Graphite);
        state.set_tab(Tab::Code);
        let die = PhysicsRule::parse("must keep pcb_soc.die below 75 C").expect("a rule");
        let (severity, cool) = state.judge_rule(&die).expect("solved for the Code tab");
        assert_eq!(severity, Severity::Pass);

        // Less air over fewer, shorter fins: the badge moves with the parameters.
        state.set_param_exact("fan_cfm", 2.0);
        state.set_param_exact("fin_count", 3.0);
        let (severity, hot) = state.judge_rule(&die).expect("solved again");
        assert_ne!(cool, hot);
        assert_ne!(severity, Severity::Pass, "{hot}");

        // Another model never inherits this one's results.
        state.set_tab(Tab::View);
        state.switch_model(0);
        assert!(state.cht_report.is_none() && state.warp_report.is_none());
        assert_eq!(state.judge_rule(&die), None);
    }

    #[test]
    fn v22_caliper_joint_playback_topo_toolpath_and_editor_spec() {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);

        // 1. Caliper mode 2-click flow & viewport sync
        state.toggle_caliper_mode();
        assert!(state.caliper_mode);
        let id_l = state
            .mesh
            .face_by_path("housing.mounts[left]")
            .unwrap()
            .face_id;
        let id_r = state
            .mesh
            .face_by_path("housing.mounts[right]")
            .unwrap()
            .face_id;
        state.select_face(Some(id_l));
        assert_eq!(state.caliper_anchor_face, Some(id_l));
        assert!(state.caliper_measurement.is_none());
        state.select_face(Some(id_r));
        let m = state
            .caliper_measurement
            .as_ref()
            .expect("caliper measurement computed on second click");
        assert!((m.primary_mm - 54.0).abs() < 0.05);
        assert!(state.viewport.lock().unwrap().caliper.is_some());
        state.copy_caliper_snippet();
        assert_eq!(state.status_toast.as_deref(), Some("Copied to clipboard"));
        state.poll_watchers(10.0);
        state.poll_watchers(12.0);
        assert!(state.status_toast.is_some(), "long enough to read");
        state.poll_watchers(13.5);
        assert!(
            state.status_toast.is_none(),
            "then the footer is quiet again"
        );
        state.clear_caliper();
        assert!(state.caliper_measurement.is_none());
        assert!(state.viewport.lock().unwrap().caliper.is_none());

        // 2. SIMP TopoDensity + apply to build + toolpath FEA + pre-warp / mouse-ears
        state.run_topo_optimize();
        assert!(state.topo_report.is_some());
        assert_eq!(state.render_mode(), RenderMode::TopoDensity);
        assert!(state.viewport.lock().unwrap().stress_values.is_some());
        state.apply_topo_to_build();
        assert!(state.fea_reinforce_enabled && state.topo_applied);
        // Another load solves the stress again, and leaves the applied load paths alone.
        let centers = |st: &AppState| -> Vec<Vec3> {
            let zones = &st.slice_options.stress_zones;
            zones.iter().map(|z| z.center).collect()
        };
        let applied = centers(&state);
        assert!(!applied.is_empty());
        state.set_load_n(60.0);
        assert_eq!(centers(&state), applied);
        state.toggle_fea_reinforce();
        assert!(!state.topo_applied && state.slice_options.stress_zones.is_empty());

        state.run_toolpath_fea();
        assert!(state.toolpath_fea_report.is_some());
        assert_eq!(state.render_mode(), RenderMode::FeaStress);
        assert!(state.shows_toolpath_fea());
        state.set_render_mode(RenderMode::FeaStress);
        assert!(
            !state.shows_toolpath_fea(),
            "the plain field is another one"
        );
        state.run_toolpath_fea();
        state.set_load_n(35.0);
        assert!(
            state.toolpath_fea_report.is_none(),
            "solved at the old load"
        );

        state.toggle_pre_warp();
        assert!(state.pre_warp_enabled);
        state.toggle_mouse_ears();
        assert!(state.mouse_ears_enabled);

        // 3. Joint playback on geared latch & declarative revolute joint articulation
        state.switch_model(3);
        assert!(state.has_articulated_joint());
        state.toggle_joint_playback();
        assert!(state.joint_playing);
        state.step_joint_playback(0.1);
        assert!(state.sim_inputs.latch_angle_deg > 0.0);

        let decl_src = r#"parts 1
name = "Hinge Demo"
part base {
  solid = box(40 mm, 20 mm, 6 mm)
}
part arm {
  solid = box(30 mm, 12 mm, 4 mm) |> translate(0 mm, 0 mm, 8 mm)
}
assembly hinge_asm {
  place base at (0 mm, 0 mm, 0 mm)
  place arm  at (0 mm, 0 mm, 0 mm)
  joint swing = revolute(base, arm, axis: z, origin: (0 mm, 0 mm, 8 mm), range: 0 deg..90 deg)
}
"#;
        state
            .reload_source_str(decl_src)
            .expect("parse hinged decl");
        assert!(state.has_articulated_joint());
        let before_c = state
            .mesh
            .parts
            .iter()
            .find(|p| p.name == "arm")
            .unwrap()
            .bounds
            .center();
        state.set_latch_angle(90.0);
        let after_c = state
            .mesh
            .parts
            .iter()
            .find(|p| p.name == "arm")
            .unwrap()
            .bounds
            .center();
        // Rotating a 30x12 box 90 deg around Z swaps X and Y extents!
        let before_sz = state
            .mesh
            .parts
            .iter()
            .find(|p| p.name == "arm")
            .unwrap()
            .bounds
            .size();
        assert!(
            (before_sz.y - 30.0).abs() < 0.5 && (before_sz.x - 12.0).abs() < 0.5,
            "expected arm rotated 90 deg around Z, got size {:?} (center {:?} -> {:?})",
            before_sz,
            before_c,
            after_c
        );

        // 4. Editor launch spec formatting
        let p = Path::new("/tmp/bracket.parts");
        assert_eq!(
            editor_launch_spec("code -r", p, Some(42)),
            Some((
                "code".into(),
                vec!["-r".into(), "--goto".into(), "/tmp/bracket.parts:42".into()]
            ))
        );
        assert_eq!(
            editor_launch_spec("nvim", p, Some(17)),
            Some((
                "nvim".into(),
                vec!["+17".into(), "/tmp/bracket.parts".into()]
            ))
        );
    }
}
