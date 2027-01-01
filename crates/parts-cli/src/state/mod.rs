#![forbid(unsafe_code)]

//! Studio application state, document loading, live file watching, and parameter editing.

pub(crate) mod continuum;
mod fab;
mod frontier;
pub(crate) mod lifecycle;
pub(crate) use frontier::V6Preview;
mod hand;
mod review;
use crate::hand::{HandCadController, HolosClient, HolosDeviceInfo, HolosHandsSnapshot};
mod sim;
#[cfg(test)]
mod tests;

pub use fab::{
    compute_cnc_dfm_for_doc, compute_sheet_unfold_for_doc, export_ap242_for_doc,
    export_mesh_to_path, sheet_spec_for_doc, urdf_joints_for_doc,
};
pub use review::{compute_unified_diff, editor_launch_spec, parse_unified_diff};
pub(crate) use sim::V4Preview;
pub use sim::{PhysicsRule, compute_declared_hold_verdicts};

use crate::multiphysics;
use crate::theme::{Palette, ThemePreset, omarchy_colors_path};
use fab::placeholder_cnc_dfm;
use parts_fab::{
    AssemblyGuide, CncPostProcessor, FabReport, GcodeOracleReport, LayerToolpath, MouseEarDisk,
    OrientationRecommendation, PlateLayout, SheetUnfoldReport, SliceOptions,
};
use parts_geom::{BoreDrift, DiffTag, HarnessReport, SceneMesh, SurfaceKind, Vec3};
use parts_lang::{DagCache, DagStats, ModelKind, PartDoc, SidecarView};
use parts_proof::{CalibrationProfile, CncDfmReport, MonteCarloReport, ProofReport};
use parts_sim::{
    ChtReport, DeclaredLoadVerdict, DropTestReport, FeaResult, FilamentKind, LbmDuctReport,
    MagnetPullReport, ModalVibrationReport, ModelGradientReport, PrintOrientation, SimInputs,
    SimReport, SolveObjective, SolveReport, ToolpathFeaResult, TopoOptReport, TryItSuiteReport,
    WarpReport,
};
use parts_view::{CaliperMeasurement, RenderMode, SectionAxis, ViewPreset, ViewportState};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Instant, SystemTime};

/// Alias for [`parts_sim::ModalVibrationReport`] exposed on [`AppState`].
pub type ModalReport = ModalVibrationReport;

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

/// Where the Build It scrubber stands: a layer of the build plate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlateLayer {
    pub index: usize,
    pub total: usize,
    pub z_mm: f32,
}

pub struct AppState {
    pub hand_enabled: bool,
    pub hand_xr_parallax: bool,
    pub hand_focused_param: Option<String>,
    pub hand_snapshot: HolosHandsSnapshot,
    pub hand_glasses: Option<HolosDeviceInfo>,
    pub hand_status_label: String,
    pub hand_cursor_norm: Option<[f32; 2]>,
    pub hand_dwell_progress: f32,
    pub hand_sleeping: bool,
    pub hand_demo_active: bool,
    hand_controller: HandCadController,
    hand_client: Option<HolosClient>,
    hand_parallax: [f32; 2],
    hand_last_frame: Option<f64>,
    pub(crate) hand_poll_secs: f64,
    pub v6_em_report: Option<parts_sim::em_fdtd::EmFdtdReport>,
    pub v6_mpm_report: Option<parts_sim::mpm_sph::MpmReport>,
    pub v6_multiphase_report: Option<parts_sim::multiphase::MultiphaseReport>,
    pub v6_battery_report: Option<parts_sim::battery::BatteryPackReport>,
    pub v6_compressible_report: Option<parts_sim::compressible::CompressibleReport>,
    pub v6_durability_report: Option<parts_sim::durability::DurabilityReport>,
    pub v6_surrogate: Option<parts_sim::surrogate::TrainedSurrogate>,
    pub v6_surrogate_enabled: bool,
    pub v6_surrogate_pred: Option<parts_sim::surrogate::SurrogatePrediction>,
    v6_ood_radius: Option<f64>,
    v6_last_drag: Option<Instant>,
    pub v4_scan_report: Option<parts_proof::ScanDiffReport>,
    pub v4_scan_source: Option<String>,
    pub v4_mold_report: Option<parts_fab::MoldToolingResult>,
    pub v4_optics_reports: Vec<parts_view::OpticsReport>,
    pub v4_rf_reports: Vec<parts_view::RfKeepoutReport>,
    pub(crate) preview_error: Option<String>,
    circuit_cache: std::sync::OnceLock<Result<parts_sim::CircuitPowerReport, String>>,
    factory_cache: std::sync::OnceLock<parts_lang::AssemblyFactoryReport>,
    declared_cache: std::sync::OnceLock<parts_lang::V4Declarations>,
    v7_cache: lifecycle::Cache,
    v8_cache: continuum::Cache,
    v6_declared_cache: std::sync::OnceLock<parts_lang::V6Declarations>,
    v6_battery_cache: std::sync::OnceLock<Result<V6Preview, String>>,
    v6_durability_cache: std::sync::OnceLock<Result<V6Preview, String>>,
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
    /// The model list under the top bar is open.
    pub model_menu_open: bool,
    /// The list of analysis overlays under the viewport toolbar is open.
    pub lens_menu_open: bool,
    /// The parameter tray, once someone opened or closed it. Until then its length decides.
    pub params_expanded: Option<bool>,
    /// A long parts list shows every row instead of its first few.
    pub parts_expanded: bool,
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
            hand_enabled: false,
            hand_xr_parallax: true,
            hand_focused_param: None,
            hand_snapshot: Default::default(),
            hand_glasses: None,
            hand_status_label: "Hands off".into(),
            hand_cursor_norm: None,
            hand_dwell_progress: 0.,
            hand_sleeping: false,
            hand_demo_active: false,
            hand_controller: Default::default(),
            hand_client: None,
            hand_parallax: [0.; 2],
            hand_last_frame: None,
            hand_poll_secs: 0.,
            v6_em_report: None,
            v6_mpm_report: None,
            v6_multiphase_report: None,
            v6_battery_report: None,
            v6_compressible_report: None,
            v6_durability_report: None,
            v6_surrogate: None,
            v6_surrogate_enabled: false,
            v6_surrogate_pred: None,
            v6_ood_radius: None,
            v6_last_drag: None,
            v4_scan_report: None,
            v4_scan_source: None,
            v4_mold_report: None,
            v4_optics_reports: vec![],
            v4_rf_reports: vec![],
            preview_error: None,
            circuit_cache: Default::default(),
            factory_cache: Default::default(),
            declared_cache: Default::default(),
            v7_cache: Default::default(),
            v8_cache: Default::default(),
            v6_declared_cache: Default::default(),
            v6_battery_cache: Default::default(),
            v6_durability_cache: Default::default(),
            active_sample: if matches!(sample_idx, 8..=10) {
                sample_idx
            } else {
                sample_idx.min(6)
            },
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
            model_menu_open: false,
            lens_menu_open: false,
            params_expanded: None,
            parts_expanded: false,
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
            if matches!(
                lower.as_str(),
                "ev-battery-module" | "ev-battery-module.parts"
            ) {
                return Ok(Self::new_with_sample(9, theme_preset));
            }
            if matches!(lower.as_str(), "field-synth" | "field-synth.parts") {
                return Ok(Self::new_with_sample(10, theme_preset));
            }
            if matches!(lower.as_str(), "quad-drone-pod" | "quad-drone-pod.parts") {
                return Ok(Self::new_with_sample(8, theme_preset));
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
            (_, "field-synth.parts") => (10, None),
            (_, "ev-battery-module.parts") => (9, None),
            (_, "quad-drone-pod.parts") => (8, None),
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
            hand_enabled: false,
            hand_xr_parallax: true,
            hand_focused_param: None,
            hand_snapshot: Default::default(),
            hand_glasses: None,
            hand_status_label: "Hands off".into(),
            hand_cursor_norm: None,
            hand_dwell_progress: 0.,
            hand_sleeping: false,
            hand_demo_active: false,
            hand_controller: Default::default(),
            hand_client: None,
            hand_parallax: [0.; 2],
            hand_last_frame: None,
            hand_poll_secs: 0.,
            v6_em_report: None,
            v6_mpm_report: None,
            v6_multiphase_report: None,
            v6_battery_report: None,
            v6_compressible_report: None,
            v6_durability_report: None,
            v6_surrogate: None,
            v6_surrogate_enabled: false,
            v6_surrogate_pred: None,
            v6_ood_radius: None,
            v6_last_drag: None,
            v4_scan_report: None,
            v4_scan_source: None,
            v4_mold_report: None,
            v4_optics_reports: vec![],
            v4_rf_reports: vec![],
            preview_error: None,
            circuit_cache: Default::default(),
            factory_cache: Default::default(),
            declared_cache: Default::default(),
            v7_cache: Default::default(),
            v8_cache: Default::default(),
            v6_declared_cache: Default::default(),
            v6_battery_cache: Default::default(),
            v6_durability_cache: Default::default(),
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
            model_menu_open: false,
            lens_menu_open: false,
            params_expanded: None,
            parts_expanded: false,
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
        self.v6_last_drag = None;
        self.predict_v6_surrogate();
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
                    vp.set_ray_overlay(&[]);
                    vp.set_clearance_cone(None);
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
                    mode if lifecycle::supports(mode) => self.refresh_v7(mode),
                    mode if continuum::supports(mode) => self.refresh_v8(mode),
                    mode if V6Preview::supports(mode) => self.refresh_v6(mode),
                    RenderMode::Thermal => self.refresh_thermal_cfd(true),
                    RenderMode::FlowVelocity => self.refresh_thermal_cfd(false),
                    RenderMode::ModalMode => self.refresh_modal(),
                    RenderMode::TopoDensity => self.run_topo_optimize(),
                    RenderMode::CamStock => self.refresh_cam(),
                    RenderMode::MetrologyDev | RenderMode::MoldFill | RenderMode::OpticsRf => {
                        self.refresh_v4(mode)
                    }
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
                self.clear_v6_surrogate();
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
        // Coalesce slider events while the preview is enabled. Keep the last
        // verified mesh and proofs together until the next exact rebuild.
        if self.v6_surrogate_enabled && self.v6_surrogate.is_some() {
            if self.overrides.get(name) != Some(&snapped) {
                self.overrides.insert(name.into(), snapped);
                self.v7_cache = Default::default();
                self.v8_cache = Default::default();
                self.v6_last_drag = Some(Instant::now());
                self.predict_v6_surrogate();
            }
            return;
        }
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
        self.close_menus();
        if idx == self.active_sample {
            return;
        }
        self.params_expanded = None;
        self.parts_expanded = false;
        if idx == 7 {
            if let Some(path) = self.external_path.clone()
                && let Ok((doc, sidecar, mtime)) = load_doc_from_path(&path)
            {
                self.active_sample = 7;
                self.clear_v6_surrogate();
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
                    vp.set_ray_overlay(&[]);
                    vp.set_clearance_cone(None);
                    vp.stress_rev = vp.stress_rev.wrapping_add(1);
                    vp.clear_cam_stock_preview();
                }
                self.rebuild_geometry_and_frame_camera(true);
                self.refresh_code_diff();
            }
            return;
        }
        let sample_idx = if matches!(idx, 8..=10) {
            idx
        } else {
            idx.min(6)
        };
        let (doc, source_error, sidecar, file_mtime) = load_sample_doc(sample_idx);
        self.active_sample = sample_idx;
        self.clear_v6_surrogate();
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

    /// Closes whichever dropdown is open, and says whether one was.
    pub fn close_menus(&mut self) -> bool {
        let model = std::mem::take(&mut self.model_menu_open);
        let lens = std::mem::take(&mut self.lens_menu_open);
        model || lens
    }

    pub fn set_tab(&mut self, tab: Tab) {
        self.finish_v6_drag();
        self.close_menus();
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

    pub fn poll_watchers(&mut self, now_secs: f64) -> bool {
        let mut changed = self.poll_hand_input(now_secs);
        if self
            .v6_last_drag
            .is_some_and(|last| last.elapsed().as_millis() >= 80)
        {
            self.finish_v6_drag();
            changed = true;
        }
        if now_secs - self.last_poll_secs < 0.35 {
            return changed;
        }
        self.last_poll_secs = now_secs;

        if self
            .status_toast
            .as_deref()
            .is_some_and(|t| t == COPIED || t.starts_with("Copied "))
        {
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
                        self.clear_v6_surrogate();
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

pub fn resolve_existing_path(input: &str) -> Result<PathBuf, String> {
    crate::cli::resolve_model_disk_path(input).ok_or_else(|| format!("file not found: {input}"))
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
        10 => (
            "samples/field-synth/field-synth.parts",
            include_str!("../../../../samples/field-synth/field-synth.parts"),
            ModelKind::Declarative,
            "Field Synth v7",
        ),
        9 => (
            "samples/ev-battery-module/ev-battery-module.parts",
            include_str!("../../../../samples/ev-battery-module/ev-battery-module.parts"),
            ModelKind::Declarative,
            "EV Battery Module v6",
        ),
        // Index 7 is reserved for the external file in Studio.
        8 => (
            "samples/quad-drone-pod/quad-drone-pod.parts",
            parts_lang::sample_actuator_pod_source(),
            ModelKind::ActuatorPod,
            "Quad Drone Pod v4",
        ),
        6 => (
            "samples/rover-actuator/rover-actuator.parts",
            include_str!("../../../../samples/rover-actuator/rover-actuator.parts"),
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
        if rel.is_file() || !matches!(sample_idx, 6 | 8..=10) {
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

    if sample_idx == 8 {
        let (doc, _, sidecar, time) = load_sample_doc(5);
        return (
            doc,
            Some("Quad Drone Pod v4 unavailable, showing Actuator Pod".into()),
            sidecar,
            time,
        );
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
