#![forbid(unsafe_code)]

//! Fabrication & export workflows on [`AppState`]: slicer plate preview, CNC CAM,
//! sheet-metal unfold, assembly guide, drawings, AP242, DXF, URDF, BOM, and bundles.

use super::{AppState, PlateLayer, Tab};
use crate::multiphysics;
use parts_fab::{
    CncPostProcessor, DrawingOptions, InfillPattern, SeamStyle, SheetUnfoldReport, SliceOptions,
    SupportStyle,
};
use parts_geom::{PmiKind, SceneMesh, StepPmiAnnotation, StepStyleColor};
use parts_lang::{ModelKind, PartDoc};
use parts_proof::{CncDfmConfig, CncDfmReport, CncMachineMode, CncMaterial};
use parts_view::{RenderMode, SectionAxis};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

impl AppState {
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

    pub(super) fn upload_cam_preview(&mut self) {
        let Some(ref bundle) = self.cam_bundle else {
            return;
        };
        let overlay =
            multiphysics::build_cam_preview_overlay(&bundle.program, self.cam_sim_progress);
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

    pub(super) fn sync_slice_options_from_doc(&mut self) {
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

    pub(super) fn export_stem(&self) -> String {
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
}

pub(super) fn placeholder_cnc_dfm() -> CncDfmReport {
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

pub(super) fn mold_preview(doc: &PartDoc, mesh: &SceneMesh) -> Result<super::V4Preview, String> {
    let mold = crate::cli::tooling_v4::mold_preview(doc, mesh)?;
    let fill = &mold.fill;
    let samples = fill
        .positions
        .iter()
        .zip(&fill.arrival_s)
        .map(|(p, t)| (p.to_array(), t / fill.fill_time_s.max(f32::EPSILON)))
        .collect();
    let groups = BTreeMap::from([(mold.parting.part_id, samples)]);
    Ok(super::V4Preview {
        values: super::sim::project(mesh, groups, false),
        mold: Some(mold),
        ..Default::default()
    })
}

impl AppState {
    pub fn run_v4_mold_preview(&mut self) {
        self.set_render_mode(RenderMode::MoldFill);
    }
    pub fn v4_factory_report(&self) -> Option<&parts_lang::AssemblyFactoryReport> {
        let r = self.factory_cache.get_or_init(|| {
            parts_lang::compile_factory_economics(&self.doc, &self.mesh, &[], None)
        });
        (!r.batch_curve.is_empty()).then_some(r)
    }

    pub fn export_assembly_html(&mut self) -> Result<PathBuf, String> {
        let html = parts_lang::generate_interactive_assembly_manual_html(&self.doc, &self.mesh);
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-assembly.html", self.export_stem()));
        std::fs::write(&out_path, html)
            .map_err(|e| format!("failed to write {}: {e}", out_path.display()))?;
        self.status_toast = Some(format!("Exported {}", out_path.display()));
        Ok(out_path)
    }

    /// What `parts pr-pack` writes: the file on disk against its last commit. Previewed values
    /// are not part of it.
    pub fn export_pr_bundle(&mut self) -> Result<PathBuf, String> {
        let source = self
            .doc
            .source_path
            .clone()
            .ok_or("this model has no file to compare")?;
        let spec = crate::cli::schema::v4_command("pr-pack").ok_or("pr-pack is unavailable")?;
        let out_dir = PathBuf::from("exports");
        std::fs::create_dir_all(&out_dir)
            .map_err(|e| format!("failed to create exports directory: {e}"))?;
        let out_path = out_dir.join(format!("{}-pr.html", self.export_stem()));
        let tail = [
            source.display().to_string(),
            "--out".to_string(),
            out_path.display().to_string(),
        ];
        crate::cli::v4_payload(spec, &tail)?;
        self.status_toast = Some(format!("Exported {}", out_path.display()));
        Ok(out_path)
    }
}
