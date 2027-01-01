#![forbid(unsafe_code)]

//! Calm review state: face selection, 3D caliper, review pins, code↔face sync,
//! viewport camera controls, unified diffs, and agent review handoff helpers.

use super::{AppState, COPIED, CodeDiffBase, CodeDiffLine, DiffLineKind};
use crate::multiphysics;
use parts_geom::Vec3;
use parts_lang::{ModelKind, ReviewPin};
use parts_proof::Severity;
use parts_view::{CaliperMeasurement, RenderMode, SectionAxis, ViewPreset};
use std::path::Path;
use std::process::Command;

impl AppState {
    pub(super) fn ensure_demo_pins_if_in_memory(&mut self) {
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
        self.finish_v6_drag();
        self.toolpath_field_shown = false;
        if let Ok(mut vp) = self.viewport.lock() {
            if vp.mode == RenderMode::OpticsRf && mode != RenderMode::OpticsRf {
                vp.set_ray_overlay(&[]);
                vp.set_clearance_cone(None);
                // The rays reach far beyond the part, and the camera backed off to show them.
                let bounds = vp.mesh.bounds;
                vp.camera.set_preset(ViewPreset::Iso, &bounds);
            }
            vp.mode = mode;
            vp.dirty = true;
        }
        match mode {
            mode if super::lifecycle::supports(mode) => self.refresh_v7(mode),
            mode if super::continuum::supports(mode) => self.refresh_v8(mode),
            mode if super::V6Preview::supports(mode) => self.refresh_v6(mode),
            RenderMode::MetrologyDev | RenderMode::MoldFill | RenderMode::OpticsRf => {
                self.refresh_v4(mode)
            }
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

    /// Builds a crisp copy-pasteable `parts set <file> param=val ... --check` command
    /// reflecting all previewed slider overrides, or `None` if no parameters are modified.
    pub fn build_agent_set_command(&self) -> Option<String> {
        let mut assignments = Vec::new();
        for p in &self.doc.params {
            if self.is_param_modified(&p.name) {
                let val = self.param_value(&p.name);
                assignments.push(format_param_assignment(&p.name, val, &p.unit));
            }
        }
        for (name, &val) in &self.overrides {
            if self.is_param_modified(name) && !self.doc.params.iter().any(|p| p.name == *name) {
                assignments.push(format_param_assignment(name, val, ""));
            }
        }
        if assignments.is_empty() {
            return None;
        }
        let target = self.agent_target_path();
        Some(format!(
            "parts set {} {} --check",
            shell_quote_if_needed(&target),
            assignments.join(" ")
        ))
    }

    /// Builds a concise Markdown/plain-text engineering handoff prompt for a coding agent
    /// containing file path, open review pins, failing/warning proofs, active caliper or
    /// selected face context, and any previewed slider changes (`parts set ...`).
    pub fn build_agent_review_brief(&self) -> String {
        let target = self.agent_target_path();
        let mut out = String::new();
        out.push_str(&format!("# CAD Review Brief: {}\n", self.doc.title));
        out.push_str(&format!("File: `{target}`\n"));
        out.push_str(&format!(
            "Proofs: {} pass · {} warn · {} fail (watertight: {}, mass: {:.1} g)\n",
            self.proof.pass_count,
            self.proof.warn_count,
            self.proof.fail_count,
            self.proof.watertight,
            self.mesh.total_mass_g
        ));

        let open_pins: Vec<&ReviewPin> = self.sidecar.pins.iter().filter(|p| !p.resolved).collect();
        if !open_pins.is_empty() {
            out.push_str("\n## Open Review Pins\n");
            for pin in &open_pins {
                out.push_str(&format!("- `{}`: {}\n", pin.face, pin.text));
            }
        }

        let issues: Vec<_> = self
            .proof
            .checks
            .iter()
            .filter(|c| c.severity != Severity::Pass)
            .collect();
        if !issues.is_empty() {
            out.push_str("\n## Active Checks (Fail / Warn)\n");
            for c in issues {
                let sev = match c.severity {
                    Severity::Fail => "FAIL",
                    Severity::Warn => "WARN",
                    Severity::Pass => "PASS",
                };
                let face = c.face.as_deref().unwrap_or("model");
                out.push_str(&format!(
                    "- [{sev}] {} {} (`{face}`): measured {}, limit {} — {}\n",
                    c.code.as_str(),
                    c.title,
                    c.measured,
                    c.limit,
                    c.detail
                ));
            }
        }

        if let Some(ref cal) = self.caliper_measurement {
            out.push_str("\n## Active Caliper Measurement\n");
            out.push_str(&format!(
                "- `{}` <-> `{}`: {} ({})\n",
                cal.face_a, cal.face_b, cal.summary, cal.agent_snippet
            ));
        } else if let Some(fid) = self.selected_face
            && let Some(face) = self.mesh.face_by_id(fid)
        {
            out.push_str("\n## Selected Face\n");
            if let Some(line) = self.code_line_for_face(&face.path) {
                out.push_str(&format!(
                    "- `{}` (line {line}, area {:.1} mm²)\n",
                    face.path, face.area_mm2
                ));
            } else {
                out.push_str(&format!(
                    "- `{}` (area {:.1} mm²)\n",
                    face.path, face.area_mm2
                ));
            }
        }

        if let Some(set_cmd) = self.build_agent_set_command() {
            out.push_str("\n## Previewed Parameter Edits\n");
            out.push_str(&format!("```bash\n{set_cmd}\n```\n"));
        }

        out.push_str("\n## Suggested Next Step\n");
        out.push_str(&format!(
            "```bash\nparts review {} --json\n```\n",
            shell_quote_if_needed(&target)
        ));
        out
    }

    /// Copies [`Self::build_agent_review_brief`] to the system clipboard and sets a transient toast.
    pub fn copy_agent_review_brief(&mut self) -> String {
        let brief = self.build_agent_review_brief();
        #[cfg(not(test))]
        let copied = copy_to_system_clipboard(&brief);
        #[cfg(test)]
        let copied = !brief.is_empty();
        self.copied_since = None;
        self.status_toast = Some(if copied {
            "Copied review brief for agent".into()
        } else {
            "No clipboard tool found (wl-copy, xclip, xsel or pbcopy)".into()
        });
        brief
    }

    /// Copies [`Self::build_agent_set_command`] to the system clipboard if parameters were modified.
    pub fn copy_agent_set_command(&mut self) -> Option<String> {
        let Some(cmd) = self.build_agent_set_command() else {
            self.status_toast = Some("No modified parameters to copy".into());
            return None;
        };
        #[cfg(not(test))]
        let copied = copy_to_system_clipboard(&cmd);
        #[cfg(test)]
        let copied = !cmd.is_empty();
        self.copied_since = None;
        self.status_toast = Some(if copied {
            "Copied parts set command".into()
        } else {
            "No clipboard tool found (wl-copy, xclip, xsel or pbcopy)".into()
        });
        Some(cmd)
    }

    fn agent_target_path(&self) -> String {
        if let Some(ref p) = self.doc.source_path {
            p.display().to_string()
        } else if let Some(ref p) = self.external_path {
            p.display().to_string()
        } else {
            self.display_filename()
        }
    }
}

fn format_param_assignment(name: &str, val: f32, unit: &str) -> String {
    let mut num = format!("{val:.3}");
    if num.contains('.') {
        while num.ends_with('0') {
            num.pop();
        }
        if num.ends_with('.') {
            num.pop();
        }
    }
    if unit.is_empty() {
        format!("{name}={num}")
    } else {
        format!("{name}={num}{unit}")
    }
}

fn shell_quote_if_needed(s: &str) -> String {
    if s.chars().any(char::is_whitespace) {
        format!("'{}'", s.replace('\'', "'\\''"))
    } else {
        s.to_string()
    }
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
