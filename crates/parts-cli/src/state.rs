use crate::theme::{Palette, ThemePreset, omarchy_colors_path};
use parts_fab::FabReport;
use parts_geom::{SceneMesh, Vec3};
use parts_lang::{ModelKind, PartDoc, ReviewPin, SidecarView};
use parts_proof::{CalibrationProfile, ProofReport};
use parts_sim::{SimInputs, SimReport};
use parts_view::{RenderMode, SectionAxis, ViewPreset, ViewportState};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Instant, SystemTime};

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

pub struct AppState {
    pub active_sample: usize,
    pub external_path: Option<PathBuf>,
    pub doc: PartDoc,
    pub source_error: Option<String>,
    pub overrides: BTreeMap<String, f32>,
    pub mesh: Arc<SceneMesh>,
    pub proof: ProofReport,
    pub sim: SimReport,
    pub fab: FabReport,
    pub cal: CalibrationProfile,
    pub sidecar: SidecarView,
    pub selected_face: Option<u32>,
    pub hovered_face: Option<u32>,
    pub viewport: Arc<Mutex<ViewportState>>,
    pub viewport_rect: [f32; 4],
    pub tab: Tab,
    pub theme_preset: ThemePreset,
    pub palette: Palette,
    pub sim_inputs: SimInputs,
    pub layer_frac: f32,
    pub rebuild_ms: f32,
    pub status_toast: Option<String>,
    pub drag_last: [f32; 2],
    pub file_mtime: Option<SystemTime>,
    pub omarchy_mtime: Option<SystemTime>,
    pub last_poll_secs: f64,
}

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
        let mut state = Self {
            active_sample: sample_idx.min(1),
            external_path: None,
            doc: doc.clone(),
            source_error,
            overrides: BTreeMap::new(),
            mesh: mesh.clone(),
            proof: parts_proof::evaluate(&doc, &mesh, &BTreeMap::new(), &cal),
            sim: parts_sim::simulate(&doc, &mesh, &BTreeMap::new(), &SimInputs::default()),
            fab: parts_fab::plan_build(&doc, &mesh, 0.58),
            cal,
            sidecar,
            selected_face: None,
            hovered_face: None,
            viewport,
            viewport_rect: [0.0; 4],
            tab: Tab::View,
            theme_preset,
            palette,
            sim_inputs: SimInputs::default(),
            layer_frac: 0.58,
            rebuild_ms: 0.0,
            status_toast: None,
            drag_last: [0.0; 2],
            file_mtime,
            omarchy_mtime: omarchy_colors_path().and_then(|p| file_mtime_of(&p)),
            last_poll_secs: 0.0,
        };
        state.sync_viewport_theme();
        state.rebuild_geometry_and_frame_camera(true);
        state.ensure_demo_pins_if_in_memory();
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
        }
        let path = resolve_existing_path(target)?;
        let (doc, sidecar, file_mtime) = load_doc_from_path(&path)?;
        let palette = theme_preset.resolve();
        let cal = parts_proof::default_calibration();
        let mesh = Arc::new(SceneMesh::default());
        let viewport = Arc::new(Mutex::new(ViewportState::new(mesh.clone())));
        let file_name = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let (active_sample, external_path) = match (&doc.model_kind, file_name.as_str()) {
            (ModelKind::BearingBlock, "bearing-block.parts") => (0, None),
            (ModelKind::CableClip, "cable-clip.parts") => (1, None),
            _ => (2, Some(path)),
        };
        let mut state = Self {
            active_sample,
            external_path,
            doc: doc.clone(),
            source_error: None,
            overrides: BTreeMap::new(),
            mesh: mesh.clone(),
            proof: parts_proof::evaluate(&doc, &mesh, &BTreeMap::new(), &cal),
            sim: parts_sim::simulate(&doc, &mesh, &BTreeMap::new(), &SimInputs::default()),
            fab: parts_fab::plan_build(&doc, &mesh, 0.58),
            cal,
            sidecar,
            selected_face: None,
            hovered_face: None,
            viewport,
            viewport_rect: [0.0; 4],
            tab: Tab::View,
            theme_preset,
            palette,
            sim_inputs: SimInputs::default(),
            layer_frac: 0.58,
            rebuild_ms: 0.0,
            status_toast: None,
            drag_last: [0.0; 2],
            file_mtime,
            omarchy_mtime: omarchy_colors_path().and_then(|p| file_mtime_of(&p)),
            last_poll_secs: 0.0,
        };
        state.sync_viewport_theme();
        state.rebuild_geometry_and_frame_camera(true);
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
            ModelKind::External(path) => parts_geom::load_external_cad(path),
            _ => parts_lang::build_scene_for_doc(
                &self.doc,
                &self.overrides,
                self.sim_inputs.latch_angle_deg,
            ),
        };
        match built {
            Ok(mesh) => {
                let mesh = Arc::new(mesh);
                let effective = self.effective_params();
                self.proof = parts_proof::evaluate(&self.doc, &mesh, &effective, &self.cal);
                self.sim = parts_sim::simulate(&self.doc, &mesh, &effective, &self.sim_inputs);
                self.fab = parts_fab::plan_build(&self.doc, &mesh, self.layer_frac);
                self.mesh = mesh.clone();

                if let Some(sel) = self.selected_face
                    && self.mesh.face_by_id(sel).is_none()
                {
                    self.selected_face = None;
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
                self.rebuild_ms = t0.elapsed().as_secs_f32() * 1000.0;
            }
            Err(err) => {
                self.source_error = Some(err);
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
            ModelKind::External(_) => &[],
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
        let clamped = if let Some(spec) = self.doc.params.iter().find(|p| p.name == name) {
            val.clamp(spec.min, spec.max)
        } else {
            val
        };
        self.overrides.insert(name.to_string(), clamped);
        self.status_toast = None;
        self.rebuild_geometry();
    }

    pub fn set_param(&mut self, name: &str, val: f32) {
        let clamped = if let Some(spec) = self.doc.params.iter().find(|p| p.name == name) {
            let v = val.clamp(spec.min, spec.max);
            if spec.step > 0.0 {
                let steps = ((v - spec.min) / spec.step).round();
                (spec.min + steps * spec.step).clamp(spec.min, spec.max)
            } else {
                v
            }
        } else {
            val
        };
        self.overrides.insert(name.to_string(), clamped);
        self.status_toast = None;
        self.rebuild_geometry();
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
                        path.file_name()
                            .and_then(|n| n.to_str())
                            .unwrap_or("file")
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
    }

    pub fn reset_edits(&mut self) {
        if self.overrides.is_empty() {
            return;
        }
        self.overrides.clear();
        self.status_toast = Some("Reset parameter tweaks".into());
        self.rebuild_geometry();
    }

    pub fn select_face(&mut self, id: Option<u32>) {
        self.selected_face = id;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.selected_face = id;
            vp.dirty = true;
        }
    }

    pub fn select_face_by_path(&mut self, path: &str) {
        if let Some(face) = self.mesh.face_by_path(path) {
            self.select_face(Some(face.face_id));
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

    pub fn toggle_part_visibility(&mut self, idx: usize) {
        if let Ok(mut vp) = self.viewport.lock()
            && idx < vp.hidden_parts.len()
        {
            vp.hidden_parts[idx] = !vp.hidden_parts[idx];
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
        if idx == 2 {
            if let Some(path) = self.external_path.clone()
                && let Ok((doc, sidecar, mtime)) = load_doc_from_path(&path)
            {
                self.active_sample = 2;
                self.doc = doc;
                self.sidecar = sidecar;
                self.file_mtime = mtime;
                self.source_error = None;
                self.overrides.clear();
                self.selected_face = None;
                self.hovered_face = None;
                self.sim_inputs.latch_angle_deg = 0.0;
                if let Ok(mut vp) = self.viewport.lock() {
                    vp.hidden_parts.clear();
                    vp.explode = 0.0;
                    vp.section_axis = SectionAxis::None;
                }
                self.rebuild_geometry_and_frame_camera(true);
            }
            return;
        }
        let sample_idx = idx.min(1);
        let (doc, source_error, sidecar, file_mtime) = load_sample_doc(sample_idx);
        self.active_sample = sample_idx;
        self.doc = doc;
        self.source_error = source_error;
        self.sidecar = sidecar;
        self.file_mtime = file_mtime;
        self.overrides.clear();
        self.selected_face = None;
        self.hovered_face = None;
        self.sim_inputs.latch_angle_deg = 0.0;
        self.status_toast = None;
        if let Ok(mut vp) = self.viewport.lock() {
            vp.hidden_parts.clear();
            vp.explode = 0.0;
            vp.section_axis = SectionAxis::None;
            vp.mode = RenderMode::Shaded;
        }
        self.rebuild_geometry_and_frame_camera(true);
        self.ensure_demo_pins_if_in_memory();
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
        if let Ok(mut vp) = self.viewport.lock() {
            vp.mode = mode;
            vp.dirty = true;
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

    pub fn set_load_n(&mut self, load_n: f32) {
        self.sim_inputs.load_n = load_n.clamp(10.0, 120.0);
        let effective = self.effective_params();
        self.sim = parts_sim::simulate(&self.doc, &self.mesh, &effective, &self.sim_inputs);
    }

    pub fn set_latch_angle(&mut self, deg: f32) {
        self.sim_inputs.latch_angle_deg = deg.clamp(0.0, 65.0);
        self.rebuild_geometry();
    }

    pub fn set_layer_frac(&mut self, frac: f32) {
        self.layer_frac = frac.clamp(0.02, 0.98);
        self.fab = parts_fab::plan_build(&self.doc, &self.mesh, self.layer_frac);
    }

    pub fn step_layer(&mut self, delta: isize) {
        let total = self.fab.total_layers.max(1);
        let cur = self.fab.active_layer.layer_index as isize;
        let next = (cur + delta).clamp(0, (total.saturating_sub(1)) as isize) as usize;
        let frac = if total <= 1 {
            0.5
        } else {
            (next as f32 + 0.5) / total as f32
        };
        self.set_layer_frac(frac);
    }

    pub fn preview_layer_in_3d(&mut self) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.section_axis = SectionAxis::Z;
            vp.section_frac = self.layer_frac.clamp(0.05, 0.95);
            vp.dirty = true;
        }
        self.tab = Tab::View;
        self.status_toast = Some(format!(
            "Z-section at {:.2} mm (layer {}/{})",
            self.fab.active_layer.z_mm,
            self.fab.active_layer.layer_index + 1,
            self.fab.total_layers.max(1)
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
            (o, d, vp.explode, vp.hidden_parts.clone(), vp.section_plane())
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

    pub fn export_artifact(&mut self, fmt: &str) -> Result<PathBuf, String> {
        let ext = match fmt.to_ascii_lowercase().as_str() {
            "step" | "stp" => "step",
            "3mf" => "3mf",
            "stl" => "stl",
            other => return Err(format!("unsupported export format: {other}")),
        };
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let stem = self
            .doc
            .source_path
            .as_ref()
            .and_then(|p| p.file_stem())
            .and_then(|s| s.to_str())
            .map(str::to_string)
            .unwrap_or_else(|| match self.doc.model_kind {
                ModelKind::BearingBlock => "bearing-block".into(),
                ModelKind::CableClip => "cable-clip".into(),
                ModelKind::External(_) => "model".into(),
            });
        let out_path = out_dir.join(format!("{stem}.{ext}"));
        export_mesh_to_path(&self.mesh, ext, &out_path)?;
        self.status_toast = Some(format!("Exported {}", out_path.display()));
        Ok(out_path)
    }

    pub fn poll_watchers(&mut self, now_secs: f64) -> bool {
        if now_secs - self.last_poll_secs < 0.35 {
            return false;
        }
        self.last_poll_secs = now_secs;
        let mut changed = false;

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
                        self.status_toast = Some("Reloaded from file".into());
                    }
                    Err(err) => {
                        // Keep the last valid solid visible while reporting the parse error.
                        self.source_error = Some(err);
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
            ModelKind::External(_) => "external.cad".into(),
        }
    }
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

pub fn load_doc_from_path(path: &Path) -> Result<(PartDoc, SidecarView, Option<SystemTime>), String> {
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
        };
        return Ok((doc, sidecar, mtime));
    }

    let source = std::fs::read_to_string(path)
        .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
    let doc = parts_lang::parse_parts(&source, Some(path))?;
    Ok((doc, sidecar, mtime))
}

fn load_sample_doc(sample_idx: usize) -> (PartDoc, Option<String>, SidecarView, Option<SystemTime>) {
    let (sample_file, embedded_src, kind, fallback_title) = if sample_idx == 1 {
        (
            "samples/cable-clip.parts",
            parts_lang::sample_cable_clip_source(),
            ModelKind::CableClip,
            "PETG Desk Cable Clip",
        )
    } else {
        (
            "samples/bearing-block.parts",
            parts_lang::sample_bearing_block_source(),
            ModelKind::BearingBlock,
            "608-2RS Bearing Block",
        )
    };

    let sample_path = PathBuf::from(sample_file);
    if sample_path.is_file()
        && let Ok((doc, sidecar, mtime)) = load_doc_from_path(&sample_path)
    {
        return (doc, None, sidecar, mtime);
    }

    match parts_lang::parse_parts(embedded_src, None) {
        Ok(doc) => (doc, None, SidecarView::default(), None),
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
            };
            (fallback, Some(err), SidecarView::default(), None)
        }
    }
}

fn file_mtime_of(path: &Path) -> Option<SystemTime> {
    std::fs::metadata(path).ok()?.modified().ok()
}
