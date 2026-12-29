#![forbid(unsafe_code)]

pub mod caliper;
pub mod compute;
mod engine;
mod geometry;
mod shaders;

pub use caliper::{
    CaliperKind, CaliperMeasurement, CaliperOverlayLine, measure_face_paths, measure_faces,
};
pub use compute::{
    ComputeBackend, GpuPhysicsCompute, LBM_D3Q19_WGSL, LbmGpuConfig, LbmGpuResult,
    THERMAL_JACOBI_WGSL, THERMAL_MASK_AIR, THERMAL_MASK_FIXED_TEMP, THERMAL_MASK_SOLID,
    ThermalGpuConfig, ThermalGpuResult, run_lbm_d3q19_cpu, run_thermal_jacobi_cpu,
};

use parts_geom::{Aabb, Mat4, SceneMesh, Vec3};
use rune::compose::{CacheTrim, Compositor, DeviceKey, Frame};
use std::marker::PhantomData;
use std::sync::{Arc, Mutex};

pub const VIEWPORT_SLOT: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RenderMode {
    Shaded,
    DfmOverhang,
    SpatialDiff,
    FeaStress,
    Thermal,
    FlowVelocity,
    ModalMode,
    TopoDensity,
    CamStock,
}

impl RenderMode {
    /// Returns `true` for scalar-field multi-physics visualization modes that consume normalized
    /// `[0.0, 1.0]` per-vertex values from `stress_values`.
    #[inline]
    pub const fn uses_scalar_field(self) -> bool {
        matches!(
            self,
            Self::FeaStress
                | Self::Thermal
                | Self::FlowVelocity
                | Self::ModalMode
                | Self::TopoDensity
        )
    }

    /// Default fallback scalar value when a scalar-field mode is active with `stress_values: None`.
    /// `ModalMode` and `TopoDensity` default to `0.5`; sequential colormaps default to `0.0`.
    #[inline]
    pub const fn default_scalar(self) -> f32 {
        match self {
            Self::ModalMode | Self::TopoDensity => 0.5,
            _ => 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewPreset {
    Iso,
    Front,
    Right,
    Top,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionAxis {
    None,
    X,
    Y,
    Z,
}

#[derive(Debug, Clone, Copy)]
pub struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub target: Vec3,
    pub fov_y: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            yaw: 0.72,
            pitch: 0.46,
            distance: 130.0,
            target: Vec3::new(0.0, 0.0, 18.0),
            fov_y: 36.0_f32.to_radians(),
        }
    }
}

impl OrbitCamera {
    pub fn from_bounds(bounds: &Aabb) -> Self {
        let mut cam = Self::default();
        cam.set_preset(ViewPreset::Iso, bounds);
        cam
    }

    pub fn set_preset(&mut self, preset: ViewPreset, bounds: &Aabb) {
        self.target = bounds.center();
        let r = bounds.radius().max(10.0);
        self.distance = (r / (self.fov_y * 0.5).sin()) * 1.18;
        match preset {
            ViewPreset::Iso => {
                self.yaw = 0.70;
                self.pitch = 0.46;
            }
            ViewPreset::Front => {
                self.yaw = 0.0;
                self.pitch = 0.02;
            }
            ViewPreset::Right => {
                self.yaw = std::f32::consts::FRAC_PI_2;
                self.pitch = 0.02;
            }
            ViewPreset::Top => {
                self.yaw = 0.0;
                self.pitch = 1.48;
            }
        }
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.008;
        self.pitch = (self.pitch + dy * 0.008).clamp(-1.48, 1.48);
    }

    pub fn pan(&mut self, dx: f32, dy: f32) {
        let eye = self.eye();
        let fwd = self.target.sub(eye).normalize();
        let right = fwd.cross(Vec3::Z).normalize();
        let up = right.cross(fwd).normalize();
        let scale = self.distance * 0.0016;
        self.target = self
            .target
            .sub(right.scale(dx * scale))
            .add(up.scale(dy * scale));
    }

    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance * factor).clamp(18.0, 1200.0);
    }

    pub fn eye(&self) -> Vec3 {
        let cp = self.pitch.cos();
        Vec3::new(
            self.target.x + self.distance * cp * self.yaw.sin(),
            self.target.y - self.distance * cp * self.yaw.cos(),
            self.target.z + self.distance * self.pitch.sin(),
        )
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let near = (self.distance * 0.01).max(0.2);
        let far = (self.distance * 12.0).max(1000.0);
        let view = Mat4::look_at(self.eye(), self.target, Vec3::Z);
        let proj = Mat4::perspective(self.fov_y, aspect, near, far);
        proj.mul(view)
    }

    pub fn screen_ray(&self, norm_x: f32, norm_y: f32, aspect: f32) -> (Vec3, Vec3) {
        let eye = self.eye();
        let fwd = self.target.sub(eye).normalize();
        let right = fwd.cross(Vec3::Z).normalize();
        let up = right.cross(fwd).normalize();
        let half_h = (self.fov_y * 0.5).tan();
        let half_w = half_h * aspect.max(0.01);
        let ndc_x = norm_x * 2.0 - 1.0;
        let ndc_y = 1.0 - norm_y * 2.0;
        let dir = fwd
            .add(right.scale(ndc_x * half_w))
            .add(up.scale(ndc_y * half_h))
            .normalize();
        (eye, dir)
    }

    pub fn project(&self, point: Vec3, viewport_rect: [f32; 4]) -> Option<[f32; 2]> {
        let [vx, vy, vw, vh] = viewport_rect;
        if vw <= 1.0 || vh <= 1.0 {
            return None;
        }
        let vp = self.view_proj(vw / vh);
        let clip = vp.mul_vec4([point.x, point.y, point.z, 1.0]);
        if clip[3] <= 1e-4 {
            return None;
        }
        let ndc_x = clip[0] / clip[3];
        let ndc_y = clip[1] / clip[3];
        if !(-1.1..=1.1).contains(&ndc_x) || !(-1.1..=1.1).contains(&ndc_y) {
            return None;
        }
        let sx = vx + (ndc_x * 0.5 + 0.5) * vw;
        let sy = vy + (0.5 - ndc_y * 0.5) * vh;
        Some([sx, sy])
    }
}

/// Decoupled 3D CNC dexel stock-removal mesh and colored toolpath overlay for [`RenderMode::CamStock`].
///
/// Uses plain slice/vec geometry so `parts-view` stays cleanly decoupled from `parts-fab`:
/// - `stock_positions` / `stock_colors` / `stock_indices`: per-vertex RGB colored dexel stock
///   (virgin aluminum, satin machined, amber rest material, red gouge).
/// - `toolpath_segments`: 3D CNC toolpath line segments `(start_xyz, end_xyz, rgb_color)`
///   (teal rapids, cyan/blue roughing, gold helical bores, red gouges).
#[derive(Debug, Clone, Default)]
pub struct CamPreviewOverlay {
    pub stock_positions: Vec<[f32; 3]>,
    pub stock_colors: Vec<[f32; 3]>,
    pub stock_indices: Vec<u32>,
    pub toolpath_segments: Vec<([f32; 3], [f32; 3], [f32; 3])>,
}

impl CamPreviewOverlay {
    pub fn from_slices(
        stock_positions: &[[f32; 3]],
        stock_colors: &[[f32; 3]],
        stock_indices: &[u32],
        toolpath_segments: &[([f32; 3], [f32; 3], [f32; 3])],
    ) -> Self {
        Self {
            stock_positions: stock_positions.to_vec(),
            stock_colors: stock_colors.to_vec(),
            stock_indices: stock_indices.to_vec(),
            toolpath_segments: toolpath_segments.to_vec(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.stock_indices.is_empty() && self.toolpath_segments.is_empty()
    }

    pub fn bounds(&self) -> Option<Aabb> {
        let mut b = Aabb::EMPTY;
        for &p in &self.stock_positions {
            b.include_point(Vec3::from_array(p));
        }
        for &(a, c, _) in &self.toolpath_segments {
            b.include_point(Vec3::from_array(a));
            b.include_point(Vec3::from_array(c));
        }
        b.is_valid().then_some(b)
    }
}

pub struct ViewportState {
    pub mesh: Arc<SceneMesh>,
    pub mesh_rev: u64,
    pub camera: OrbitCamera,
    pub bg_color: [f32; 4],
    pub grid_color: [f32; 4],
    pub edge_color: [f32; 4],
    pub accent_color: [f32; 3],
    pub mode: RenderMode,
    pub explode: f32,
    pub section_axis: SectionAxis,
    pub section_frac: f32,
    pub selected_face: Option<u32>,
    pub hovered_face: Option<u32>,
    pub hidden_parts: Vec<bool>,
    pub show_grid: bool,
    pub show_edges: bool,
    pub stress_values: Option<Arc<Vec<f32>>>,
    pub stress_rev: u64,
    pub caliper: Option<CaliperMeasurement>,
    pub cam_preview: Option<Arc<CamPreviewOverlay>>,
    pub cam_preview_rev: u64,
    pub dirty: bool,
    pub last_viewport_rect: [f32; 4],
}

impl ViewportState {
    pub fn new(mesh: Arc<SceneMesh>) -> Self {
        let camera = OrbitCamera::from_bounds(&mesh.bounds);
        let hidden_parts = vec![false; mesh.parts.len()];
        Self {
            mesh,
            mesh_rev: 1,
            camera,
            bg_color: [0.11, 0.12, 0.14, 1.0],
            grid_color: [0.24, 0.27, 0.31, 0.55],
            edge_color: [0.06, 0.07, 0.09, 0.92],
            accent_color: [0.95, 0.52, 0.24],
            mode: RenderMode::Shaded,
            explode: 0.0,
            section_axis: SectionAxis::None,
            section_frac: 0.52,
            selected_face: None,
            hovered_face: None,
            hidden_parts,
            show_grid: true,
            show_edges: true,
            stress_values: None,
            stress_rev: 0,
            caliper: None,
            cam_preview: None,
            cam_preview_rev: 0,
            dirty: true,
            last_viewport_rect: [0.0; 4],
        }
    }

    pub fn section_plane(&self) -> Option<[f32; 4]> {
        geometry::compute_section_plane(&self.mesh.bounds, self.section_axis, self.section_frac)
    }

    /// Sets or clears the live 3D digital caliper measurement overlay and marks the viewport dirty.
    pub fn set_caliper(&mut self, m: Option<CaliperMeasurement>) {
        self.caliper = m;
        self.dirty = true;
    }

    /// Sets live 3D CNC stock-removal mesh & colored toolpath segments for [`RenderMode::CamStock`].
    pub fn set_cam_stock_preview(
        &mut self,
        stock_positions: &[[f32; 3]],
        stock_colors: &[[f32; 3]],
        stock_indices: &[u32],
        toolpath_segments: &[([f32; 3], [f32; 3], [f32; 3])],
    ) {
        let overlay = CamPreviewOverlay::from_slices(
            stock_positions,
            stock_colors,
            stock_indices,
            toolpath_segments,
        );
        self.set_cam_preview(if overlay.is_empty() {
            None
        } else {
            Some(Arc::new(overlay))
        });
    }

    /// Sets or clears a pre-built [`CamPreviewOverlay`] and marks the viewport dirty.
    pub fn set_cam_preview(&mut self, overlay: Option<Arc<CamPreviewOverlay>>) {
        self.cam_preview = overlay;
        self.cam_preview_rev = self.cam_preview_rev.wrapping_add(1).max(1);
        self.dirty = true;
    }

    /// Clears any active 3D CNC stock/toolpath preview overlay.
    pub fn clear_cam_stock_preview(&mut self) {
        self.set_cam_preview(None);
    }

    /// Sets normalized `[0.0, 1.0]` per-vertex FEA stress values and marks the viewport dirty.
    pub fn set_stress_field(&mut self, values: Option<Arc<Vec<f32>>>) {
        self.stress_values = values;
        self.stress_rev = self.stress_rev.wrapping_add(1).max(1);
        self.dirty = true;
    }

    /// Alias for [`Self::set_stress_field`] covering all multi-physics scalar fields
    /// (FEA stress, thermal temperature, flow velocity, and modal displacement).
    pub fn set_scalar_field(&mut self, values: Option<Arc<Vec<f32>>>) {
        self.set_stress_field(values);
    }
}

pub struct CadCompositor<S> {
    pub shared: Arc<Mutex<ViewportState>>,
    device_key: Option<DeviceKey>,
    engine: Option<engine::CadGpuEngine>,
    _marker: PhantomData<S>,
}

impl<S> CadCompositor<S> {
    pub fn new(shared: Arc<Mutex<ViewportState>>) -> Self {
        Self {
            shared,
            device_key: None,
            engine: None,
            _marker: PhantomData,
        }
    }

    /// Convenience proxy forwarding [`ViewportState::set_cam_stock_preview`] into the shared viewport.
    pub fn set_cam_stock_preview(
        &mut self,
        stock_positions: &[[f32; 3]],
        stock_colors: &[[f32; 3]],
        stock_indices: &[u32],
        toolpath_segments: &[([f32; 3], [f32; 3], [f32; 3])],
    ) {
        let mut state = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        state.set_cam_stock_preview(
            stock_positions,
            stock_colors,
            stock_indices,
            toolpath_segments,
        );
    }
}

impl<S: 'static> Compositor<S> for CadCompositor<S> {
    fn features(&self) -> rune_gpu::Features {
        rune_gpu::Features::IMMEDIATES
    }

    fn render(&mut self, f: &mut Frame<'_, S>) {
        // Synchronously initialize pipelines on device creation / recovery so even frame 0
        // (including headless Rune snapshots) renders the complete 3D CAD scene immediately.
        if self.device_key != Some(f.device_key()) {
            let cache = f.pipeline_cache();
            self.engine = Some(engine::CadGpuEngine::new(f.device, cache.as_ref()));
            self.device_key = Some(f.device_key());
            f.note_pipeline_compiled();
        }

        let slot_info = f
            .effect_slot(VIEWPORT_SLOT)
            .map(|slot| (slot.rect, if slot.scale > 0.01 { slot.scale } else { 1.0 }));

        if let (Some(engine), Some((rect, scale))) = (self.engine.as_mut(), slot_info) {
            let logical_rect = [
                rect[0] / scale,
                rect[1] / scale,
                rect[2] / scale,
                rect[3] / scale,
            ];
            let slot_w = rect[2].round().max(1.0) as u32;
            let slot_h = rect[3].round().max(1.0) as u32;
            let target_w = slot_w.saturating_mul(2).clamp(256, 1920);
            let target_h = slot_h.saturating_mul(2).clamp(256, 1280);
            let aspect = (rect[2] / rect[3].max(1.0)).max(0.01);

            let snapshot = {
                let mut state = self.shared.lock().unwrap_or_else(|e| e.into_inner());
                state.last_viewport_rect = logical_rect;
                state.dirty = false;
                (
                    Arc::clone(&state.mesh),
                    state.mesh_rev,
                    state.camera,
                    state.bg_color,
                    state.grid_color,
                    state.edge_color,
                    state.accent_color,
                    state.mode,
                    state.explode,
                    state.section_plane(),
                    state.selected_face,
                    state.hovered_face,
                    state.hidden_parts.clone(),
                    state.show_grid,
                    state.show_edges,
                    state.stress_values.clone(),
                    state.stress_rev,
                    state.caliper.clone(),
                    state.cam_preview.clone(),
                    state.cam_preview_rev,
                )
            };

            let (
                mesh,
                mesh_rev,
                camera,
                bg_color,
                grid_color,
                edge_color,
                accent_color,
                mode,
                explode,
                section_plane,
                selected_face,
                hovered_face,
                hidden_parts,
                show_grid,
                show_edges,
                stress_values,
                stress_rev,
                caliper,
                cam_preview,
                cam_preview_rev,
            ) = snapshot;

            let params = engine::DrawParams {
                mesh: &mesh,
                mesh_rev,
                camera,
                aspect,
                bg_color,
                grid_color,
                edge_color,
                accent_color,
                mode,
                explode,
                section_plane,
                selected_face,
                hovered_face,
                hidden_parts: &hidden_parts,
                show_grid,
                show_edges,
                stress_values: if mode.uses_scalar_field() {
                    stress_values.as_deref().map(Vec::as_slice)
                } else {
                    None
                },
                stress_rev,
                caliper: caliper.as_ref(),
                cam_preview: cam_preview.as_deref(),
                cam_preview_rev,
            };

            let (device, queue, ui) = (f.device, f.queue, &mut *f.ui);
            let encoder = &mut *f.encoder;
            engine.encode_scene(
                device,
                encoder,
                target_w,
                target_h,
                &params,
                |enc, buf, data| {
                    ui.write_buffer(device, queue, enc, buf, 0, data);
                },
            );
        }

        let (device, clear) = (f.device, f.rt.clear_color());
        f.prepare_ui();
        let mut engine_opt = self.engine.as_mut();
        let shared = &self.shared;
        f.ui.draw_with(f.encoder, f.target, clear, &mut |pass, site| {
            if site.mark != VIEWPORT_SLOT {
                return;
            }
            let [x, y, w, h] = site.instance.rect;
            let scale = if site.scale > 0.01 { site.scale } else { 1.0 };
            if let Ok(mut state) = shared.lock() {
                state.last_viewport_rect = [x / scale, y / scale, w / scale, h / scale];
            }
            if let Some(engine) = engine_opt.as_deref_mut() {
                engine.blit_into_pass(
                    device,
                    pass,
                    site.format,
                    [x - site.origin[0], y - site.origin[1], w, h],
                    [site.size[0] as f32, site.size[1] as f32],
                    site.srgb_blend,
                );
            }
        });
    }

    fn release_gpu(&mut self) {
        self.engine = None;
        self.device_key = None;
    }

    fn trim_caches(&mut self, trim: CacheTrim) -> bool {
        if matches!(trim, CacheTrim::MemoryWarning { all: true }) {
            return self
                .engine
                .as_mut()
                .is_some_and(engine::CadGpuEngine::drop_targets);
        }
        false
    }

    fn animating(&self) -> bool {
        self.shared.lock().map(|s| s.dirty).unwrap_or(false)
    }
}

#[derive(Debug, Clone)]
pub struct HeadlessRenderOpts {
    pub width: u32,
    pub height: u32,
    pub quad: bool,
    pub preset: ViewPreset,
    pub mode: RenderMode,
    pub explode: f32,
    pub section_axis: SectionAxis,
    pub section_frac: f32,
    pub bg_color: [f32; 4],
    pub grid_color: [f32; 4],
    pub edge_color: [f32; 4],
    pub accent_color: [f32; 3],
    pub selected_face: Option<u32>,
    pub hidden_parts: Vec<bool>,
    pub stress_values: Option<Arc<Vec<f32>>>,
    pub caliper: Option<CaliperMeasurement>,
    pub cam_preview: Option<Arc<CamPreviewOverlay>>,
}

impl Default for HeadlessRenderOpts {
    fn default() -> Self {
        Self {
            width: 1200,
            height: 840,
            quad: false,
            preset: ViewPreset::Iso,
            mode: RenderMode::Shaded,
            explode: 0.0,
            section_axis: SectionAxis::None,
            section_frac: 0.52,
            bg_color: [0.10, 0.11, 0.13, 1.0],
            grid_color: [0.24, 0.27, 0.32, 0.55],
            edge_color: [0.05, 0.06, 0.08, 0.90],
            accent_color: [0.95, 0.52, 0.24],
            selected_face: None,
            hidden_parts: Vec::new(),
            stress_values: None,
            caliper: None,
            cam_preview: None,
        }
    }
}

impl HeadlessRenderOpts {
    /// Sets normalized `[0.0, 1.0]` per-vertex scalar field values (FEA stress, thermal
    /// temperature, flow velocity, modal displacement, or topology density).
    pub fn set_scalar_field(&mut self, values: Option<Arc<Vec<f32>>>) -> &mut Self {
        self.stress_values = values;
        self
    }

    /// Alias for [`Self::set_scalar_field`] matching FEA stress naming.
    pub fn set_stress_field(&mut self, values: Option<Arc<Vec<f32>>>) -> &mut Self {
        self.set_scalar_field(values)
    }

    /// Builder-style helper attaching normalized `[0.0, 1.0]` per-vertex scalar field values.
    pub fn with_scalar_field(mut self, values: Arc<Vec<f32>>) -> Self {
        self.stress_values = Some(values);
        self
    }

    /// Sets or clears a live 3D digital caliper dimension-line overlay for headless rendering.
    pub fn set_caliper(&mut self, m: Option<CaliperMeasurement>) -> &mut Self {
        self.caliper = m;
        self
    }

    /// Builder-style helper attaching a 3D digital caliper dimension-line overlay.
    pub fn with_caliper(mut self, m: CaliperMeasurement) -> Self {
        self.caliper = Some(m);
        self
    }

    /// Sets live 3D CNC stock-removal mesh & colored toolpath segments for headless [`RenderMode::CamStock`].
    pub fn set_cam_stock_preview(
        &mut self,
        stock_positions: &[[f32; 3]],
        stock_colors: &[[f32; 3]],
        stock_indices: &[u32],
        toolpath_segments: &[([f32; 3], [f32; 3], [f32; 3])],
    ) -> &mut Self {
        let overlay = CamPreviewOverlay::from_slices(
            stock_positions,
            stock_colors,
            stock_indices,
            toolpath_segments,
        );
        self.cam_preview = if overlay.is_empty() {
            None
        } else {
            Some(Arc::new(overlay))
        };
        self
    }

    /// Builder-style helper attaching 3D CNC stock-removal mesh & colored toolpath segments.
    pub fn with_cam_stock_preview(
        mut self,
        stock_positions: &[[f32; 3]],
        stock_colors: &[[f32; 3]],
        stock_indices: &[u32],
        toolpath_segments: &[([f32; 3], [f32; 3], [f32; 3])],
    ) -> Self {
        self.set_cam_stock_preview(
            stock_positions,
            stock_colors,
            stock_indices,
            toolpath_segments,
        );
        self
    }

    /// Builder-style helper attaching a pre-built [`CamPreviewOverlay`].
    pub fn with_cam_preview(mut self, overlay: Arc<CamPreviewOverlay>) -> Self {
        self.cam_preview = Some(overlay);
        self
    }
}

pub fn render_mesh_rgba(
    mesh: &SceneMesh,
    opts: &HeadlessRenderOpts,
) -> Result<(u32, u32, Vec<u8>), String> {
    engine::render_headless_rgba(mesh, opts)
}

pub fn render_mesh_png(mesh: &SceneMesh, opts: &HeadlessRenderOpts) -> Result<Vec<u8>, String> {
    let (w, h, rgba) = render_mesh_rgba(mesh, opts)?;
    encode_png(w, h, &rgba)
}

pub fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut out, width, height);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().map_err(|e| e.to_string())?;
        writer.write_image_data(rgba).map_err(|e| e.to_string())?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts_geom::{DiffTag, EdgeSegment, FaceMeta, PartInstance, PartKind, SurfaceKind, Vertex};
    use std::collections::HashSet;

    struct QuadMeta {
        normal: [f32; 3],
        color: [f32; 3],
        face_id: u32,
        part_id: u32,
        overhang_deg: f32,
        diff_tag: f32,
    }

    fn push_quad(mesh: &mut SceneMesh, corners: [[f32; 3]; 4], meta: QuadMeta) {
        let base = mesh.vertices.len() as u32;
        for pos in corners {
            mesh.bounds.include_point(Vec3::from_array(pos));
            mesh.vertices.push(Vertex {
                pos,
                normal: meta.normal,
                color: meta.color,
                face_id: meta.face_id,
                part_id: meta.part_id,
                overhang_deg: meta.overhang_deg,
                diff_tag: meta.diff_tag,
            });
        }
        mesh.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        for i in 0..4 {
            mesh.edges.push(EdgeSegment {
                a: corners[i],
                b: corners[(i + 1) % 4],
                part_id: meta.part_id,
                face_id: meta.face_id,
            });
        }
    }

    fn make_shaded_box_and_occluder_scene() -> SceneMesh {
        let mut mesh = SceneMesh {
            name: "test_cad_studio".into(),
            bounds: Aabb::EMPTY,
            watertight: true,
            ..Default::default()
        };

        // Part 1: Printed pedestal box with multi-angled faces + bright red back plate
        // and vivid blue near plate overlapping along the Front camera ray to verify depth occlusion.
        let (hx, hy, hz) = (24.0f32, 18.0f32, 32.0f32);
        push_quad(
            &mut mesh,
            [[-hx, hy, 0.0], [-hx, hy, hz], [hx, hy, hz], [hx, hy, 0.0]],
            QuadMeta {
                normal: [0.0, -1.0, 0.0],
                color: [0.92, 0.14, 0.14],
                face_id: 1,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Removed.as_f32(),
            },
        );
        // Near BLUE face drawn BEFORE far RED plane below.
        push_quad(
            &mut mesh,
            [
                [-hx, -hy, 0.0],
                [hx, -hy, 0.0],
                [hx, -hy, hz],
                [-hx, -hy, hz],
            ],
            QuadMeta {
                normal: [0.0, -1.0, 0.0],
                color: [0.14, 0.42, 0.94],
                face_id: 2,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Added.as_f32(),
            },
        );
        // Farther RED plane submitted AFTER the near BLUE face (tests true depth-buffer rejection).
        push_quad(
            &mut mesh,
            [
                [-hx * 1.1, hy * 0.6, 2.0],
                [hx * 1.1, hy * 0.6, 2.0],
                [hx * 1.1, hy * 0.6, hz - 2.0],
                [-hx * 1.1, hy * 0.6, hz - 2.0],
            ],
            QuadMeta {
                normal: [0.0, -1.0, 0.0],
                color: [0.95, 0.12, 0.12],
                face_id: 3,
                part_id: 1,
                overhang_deg: 55.0,
                diff_tag: DiffTag::Removed.as_f32(),
            },
        );
        push_quad(
            &mut mesh,
            [[-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]],
            QuadMeta {
                normal: [0.0, 0.0, 1.0],
                color: [0.72, 0.78, 0.86],
                face_id: 4,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Unchanged.as_f32(),
            },
        );
        push_quad(
            &mut mesh,
            [[hx, -hy, 0.0], [hx, hy, 0.0], [hx, hy, hz], [hx, -hy, hz]],
            QuadMeta {
                normal: [1.0, 0.0, 0.0],
                color: [0.35, 0.68, 0.82],
                face_id: 5,
                part_id: 1,
                overhang_deg: 38.0,
                diff_tag: DiffTag::Unchanged.as_f32(),
            },
        );
        push_quad(
            &mut mesh,
            [
                [-hx, hy, 0.0],
                [-hx, -hy, 0.0],
                [-hx, -hy, hz],
                [-hx, hy, hz],
            ],
            QuadMeta {
                normal: [-1.0, 0.0, 0.0],
                color: [0.42, 0.60, 0.78],
                face_id: 6,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Unchanged.as_f32(),
            },
        );

        let segs = 24usize;
        let cyl_r = 12.0f32;
        let z0 = hz;
        let z1 = hz + 16.0;
        for i in 0..segs {
            let a0 = (i as f32 / segs as f32) * std::f32::consts::TAU;
            let a1 = ((i + 1) as f32 / segs as f32) * std::f32::consts::TAU;
            let (c0, s0) = (a0.cos(), a0.sin());
            let (c1, s1) = (a1.cos(), a1.sin());
            let base = mesh.vertices.len() as u32;
            let pts = [
                ([cyl_r * c0, cyl_r * s0, z0], [c0, s0, 0.0]),
                ([cyl_r * c1, cyl_r * s1, z0], [c1, s1, 0.0]),
                ([cyl_r * c1, cyl_r * s1, z1], [c1, s1, 0.0]),
                ([cyl_r * c0, cyl_r * s0, z1], [c0, s0, 0.0]),
            ];
            for (pos, normal) in pts {
                mesh.bounds.include_point(Vec3::from_array(pos));
                mesh.vertices.push(Vertex {
                    pos,
                    normal,
                    color: [0.76, 0.79, 0.84],
                    face_id: 7,
                    part_id: 2,
                    overhang_deg: 0.0,
                    diff_tag: DiffTag::Unchanged.as_f32(),
                });
            }
            mesh.indices
                .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
            mesh.edges.push(EdgeSegment {
                a: [cyl_r * c0, cyl_r * s0, z1],
                b: [cyl_r * c1, cyl_r * s1, z1],
                part_id: 2,
                face_id: 7,
            });
        }

        mesh.parts.push(PartInstance {
            part_id: 1,
            name: "body".into(),
            label: "Body".into(),
            material: "PETG".into(),
            kind: PartKind::Printed,
            color: [0.35, 0.68, 0.82],
            explode_dir: Vec3::new(0.0, 0.0, -10.0),
            mass_g: 24.0,
            volume_mm3: 18000.0,
            bounds: mesh.bounds,
            watertight: true,
            visible: true,
        });
        mesh.parts.push(PartInstance {
            part_id: 2,
            name: "bearing".into(),
            label: "608 Bearing".into(),
            material: "Steel".into(),
            kind: PartKind::Bought {
                sku: "608-2RS".into(),
            },
            color: [0.76, 0.79, 0.84],
            explode_dir: Vec3::new(0.0, 0.0, 22.0),
            mass_g: 12.0,
            volume_mm3: 1500.0,
            bounds: mesh.bounds,
            watertight: true,
            visible: true,
        });

        mesh.faces.push(FaceMeta {
            face_id: 7,
            path: "bearing/outer".into(),
            part_id: 2,
            part_name: "bearing".into(),
            kind: SurfaceKind::Cylinder {
                radius: cyl_r,
                axis: Vec3::Z,
            },
            area_mm2: 1200.0,
            centroid: Vec3::new(0.0, 0.0, (z0 + z1) * 0.5),
            normal: Vec3::X,
            overhang_deg: 0.0,
            min_wall_mm: None,
            color: [0.76, 0.79, 0.84],
            is_bought: true,
            diff: DiffTag::Unchanged,
        });

        mesh
    }

    fn distinct_luma_count(rgba: &[u8]) -> usize {
        let mut lumas = HashSet::new();
        for px in rgba.as_chunks::<4>().0 {
            let y = ((px[0] as u32 * 54 + px[1] as u32 * 183 + px[2] as u32 * 19) >> 8) as u8;
            lumas.insert(y);
        }
        lumas.len()
    }

    #[test]
    fn headless_single_view_shading_and_depth_occlusion() {
        let mesh = make_shaded_box_and_occluder_scene();

        // 1. Iso view: verify rich 3D lighting (>20 distinct luma values), not all background/black.
        let iso_opts = HeadlessRenderOpts {
            width: 360,
            height: 260,
            quad: false,
            preset: ViewPreset::Iso,
            mode: RenderMode::Shaded,
            ..Default::default()
        };
        let (w, h, rgba) = render_mesh_rgba(&mesh, &iso_opts).expect("iso render succeeds");
        assert_eq!((w, h), (360, 260));
        assert_eq!(rgba.len(), (w * h * 4) as usize);

        let bg_sample = [rgba[0], rgba[1], rgba[2], rgba[3]];
        let non_bg = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| {
                (px[0] as i32 - bg_sample[0] as i32).abs() > 14
                    || (px[1] as i32 - bg_sample[1] as i32).abs() > 14
                    || (px[2] as i32 - bg_sample[2] as i32).abs() > 14
            })
            .count();
        assert!(
            non_bg > 2500,
            "expected substantial shaded mesh pixels, got {non_bg}"
        );
        assert!(
            rgba.as_chunks::<4>()
                .0
                .iter()
                .any(|px| px[0] > 40 || px[1] > 40 || px[2] > 40),
            "render must not be all black"
        );
        let luma_bins = distinct_luma_count(&rgba);
        assert!(
            luma_bins > 20,
            "expected >20 distinct shaded luma values proving 3D lighting, got {luma_bins}"
        );

        // 2. Front view depth-buffer occlusion test:
        // The near BLUE face (face 2, Y = -18) is drawn BEFORE the far RED plane (face 3, Y = +10.8).
        // With Depth32Float + CompareFunction::Less, the center pixel MUST stay blue (B > R + 40).
        let front_opts = HeadlessRenderOpts {
            width: 320,
            height: 240,
            quad: false,
            preset: ViewPreset::Front,
            mode: RenderMode::Shaded,
            ..Default::default()
        };
        let (fw, fh, frgba) = render_mesh_rgba(&mesh, &front_opts).expect("front render succeeds");
        let cx = fw / 2;
        let cy = (fh as f32 * 0.62) as u32;
        let idx = ((cy * fw + cx) * 4) as usize;
        let [r, g, b, a] = [frgba[idx], frgba[idx + 1], frgba[idx + 2], frgba[idx + 3]];
        assert_eq!(a, 255);
        assert!(
            b > r.saturating_add(40) && b > 80,
            "depth buffer must keep near blue face in front of later-drawn far red plane; center pixel rgba=({r},{g},{b},{a})"
        );
    }

    #[test]
    fn headless_quad_sheet_and_png_encoding() {
        let mesh = make_shaded_box_and_occluder_scene();
        let quad_opts = HeadlessRenderOpts {
            width: 480,
            height: 360,
            quad: true,
            mode: RenderMode::Shaded,
            ..Default::default()
        };
        let (w, h, rgba) = render_mesh_rgba(&mesh, &quad_opts).expect("quad render succeeds");
        assert_eq!((w, h), (480, 360));
        assert_eq!(rgba.len(), (w * h * 4) as usize);

        let luma_bins = distinct_luma_count(&rgba);
        assert!(
            luma_bins > 20,
            "quad sheet should have >20 distinct shaded luma values, got {luma_bins}"
        );

        let half_w = w / 2;
        let half_h = h / 2;
        for (name, x0, y0, x1, y1) in [
            ("Iso TL", 8, 8, half_w - 8, half_h - 8),
            ("Front TR", half_w + 8, 8, w - 8, half_h - 8),
            ("Right BL", 8, half_h + 8, half_w - 8, h - 8),
            ("Top BR", half_w + 8, half_h + 8, w - 8, h - 8),
        ] {
            let corner_i = ((y0 * w + x0) * 4) as usize;
            let bg = [rgba[corner_i], rgba[corner_i + 1], rgba[corner_i + 2]];
            let mut varied = 0usize;
            for y in y0..y1 {
                for x in x0..x1 {
                    let i = ((y * w + x) * 4) as usize;
                    if (rgba[i] as i32 - bg[0] as i32).abs() > 16
                        || (rgba[i + 1] as i32 - bg[1] as i32).abs() > 16
                        || (rgba[i + 2] as i32 - bg[2] as i32).abs() > 16
                    {
                        varied += 1;
                    }
                }
            }
            assert!(
                varied > 400,
                "quadrant {name} must render visible shaded geometry, got only {varied} varied pixels"
            );
        }

        let png_bytes = render_mesh_png(&mesh, &quad_opts).expect("png encode succeeds");
        assert!(png_bytes.len() > 128);
        assert_eq!(
            &png_bytes[..8],
            &[137, 80, 78, 71, 13, 10, 26, 10],
            "render_mesh_png must emit valid PNG magic header"
        );
    }

    #[test]
    fn headless_modes_section_and_compositor_frame() {
        let mesh = make_shaded_box_and_occluder_scene();

        for (mode, section, sel) in [
            (RenderMode::DfmOverhang, SectionAxis::None, None),
            (RenderMode::SpatialDiff, SectionAxis::None, Some(2)),
            (RenderMode::Shaded, SectionAxis::Y, Some(4)),
        ] {
            let opts = HeadlessRenderOpts {
                width: 240,
                height: 180,
                quad: false,
                preset: ViewPreset::Iso,
                mode,
                explode: 1.0,
                section_axis: section,
                section_frac: 0.50,
                selected_face: sel,
                ..Default::default()
            };
            let (_, _, rgba) = render_mesh_rgba(&mesh, &opts).expect("mode render succeeds");
            assert!(distinct_luma_count(&rgba) > 15);
        }

        // Exercise CadCompositor inside a real Rune Offscreen frame.
        let Ok(gpu) = rune::render::Gpu::try_with_features(
            rune::render::Gpu::instance(),
            None,
            rune_gpu::Features::IMMEDIATES,
        ) else {
            return;
        };
        let (w, h) = (320u32, 220u32);
        let shared = Arc::new(Mutex::new(ViewportState::new(Arc::new(mesh))));
        let mut comp = CadCompositor::<()>::new(Arc::clone(&shared));
        assert!(comp.animating(), "initial ViewportState starts dirty");

        let mut rt = rune::Runtime::new(
            (),
            |_: &(), _: &mut rune::Cx<()>| {
                rune::col()
                    .w_full()
                    .h_full()
                    .child(rune::effect(VIEWPORT_SLOT).key("cad").w_full().h_full())
            },
            (w as f32, h as f32),
            rune::Env {
                system_dark: true,
                scale: 1.0,
            },
        );
        let mut ui = rune::render::Renderer::new(&gpu.device, rune::render::OFFSCREEN_FORMAT);
        ui.attach_text(&mut rt.text.atlas);
        let off = rune::render::Offscreen::new(&gpu.device, w, h);

        rt.frame(0.0);
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        let mut f = Frame {
            device: &gpu.device,
            queue: &gpu.queue,
            encoder: &mut encoder,
            target: &off.view,
            format: rune::render::OFFSCREEN_FORMAT,
            size: (off.width, off.height),
            dt: 0.0,
            update_ms: 0.0,
            rt: &mut rt,
            ui: &mut ui,
        };
        comp.render(&mut f);
        off.copy(&mut encoder);
        ui.submit(&gpu.queue, encoder);
        let px = off.read(&gpu.device);

        assert!(!comp.animating(), "dirty flag clears after render");
        let rect = shared.lock().unwrap().last_viewport_rect;
        assert!(
            rect[2] > 200.0 && rect[3] > 150.0,
            "last_viewport_rect updated from effect slot: {rect:?}"
        );
        assert!(
            distinct_luma_count(&px) > 20,
            "compositor frame must contain shaded 3D viewport pixels"
        );
    }

    #[test]
    fn headless_spatial_diff_renders_emerald_crimson_and_amber() {
        let mut mesh = SceneMesh {
            name: "test_spatial_diff_tags".into(),
            bounds: Aabb::EMPTY,
            watertight: true,
            ..Default::default()
        };

        // Four side-by-side front-facing panels (same base color so only SpatialDiff shader decides hue):
        // Unchanged (neutral), Added (emerald), Removed (crimson), Shifted (warm amber).
        let panels = [
            (-46.0f32, -26.0f32, 1u32, DiffTag::Unchanged),
            (-22.0f32, -2.0f32, 2u32, DiffTag::Added),
            (2.0f32, 22.0f32, 3u32, DiffTag::Removed),
            (26.0f32, 46.0f32, 4u32, DiffTag::Shifted),
        ];
        for (x0, x1, face_id, tag) in panels {
            push_quad(
                &mut mesh,
                [
                    [x0, -8.0, 4.0],
                    [x1, -8.0, 4.0],
                    [x1, -8.0, 34.0],
                    [x0, -8.0, 34.0],
                ],
                QuadMeta {
                    normal: [0.0, -1.0, 0.0],
                    color: [0.55, 0.55, 0.55],
                    face_id,
                    part_id: 1,
                    overhang_deg: 0.0,
                    diff_tag: tag.as_f32(),
                },
            );
        }

        mesh.parts.push(PartInstance {
            part_id: 1,
            name: "diff_panels".into(),
            label: "Diff Panels".into(),
            material: "PETG".into(),
            kind: PartKind::Printed,
            color: [0.55, 0.55, 0.55],
            explode_dir: Vec3::ZERO,
            mass_g: 10.0,
            volume_mm3: 5000.0,
            bounds: mesh.bounds,
            watertight: true,
            visible: true,
        });

        for (label, bg_color) in [
            ("dark", [0.10, 0.11, 0.13, 1.0]),
            ("light", [0.93, 0.94, 0.96, 1.0]),
        ] {
            let opts = HeadlessRenderOpts {
                width: 400,
                height: 240,
                quad: false,
                preset: ViewPreset::Front,
                mode: RenderMode::SpatialDiff,
                bg_color,
                ..Default::default()
            };
            let (w, h, rgba) =
                render_mesh_rgba(&mesh, &opts).expect("spatial diff render succeeds");
            assert_eq!((w, h), (400, 240));

            let mut emerald_px = 0usize;
            let mut crimson_px = 0usize;
            let mut amber_px = 0usize;
            let mut neutral_panel_px = 0usize;

            // Restrict vertical scan to the panel band (middle of the frame, avoiding bottom-left triad).
            let y_lo = h / 4;
            let y_hi = (h * 3) / 4;
            for y in y_lo..y_hi {
                for x in 0..w {
                    let i = ((y * w + x) * 4) as usize;
                    let (r, g, b) = (rgba[i], rgba[i + 1], rgba[i + 2]);
                    if g > r.saturating_add(60) && g > b.saturating_add(40) && g > 120 {
                        emerald_px += 1;
                    } else if r > g.saturating_add(80)
                        && r > b.saturating_add(80)
                        && (g as i32 - b as i32).abs() < 35
                        && r > 140
                    {
                        crimson_px += 1;
                    } else if r > g.saturating_add(25)
                        && g > b.saturating_add(50)
                        && r > 150
                        && g > 95
                        && b < 110
                    {
                        amber_px += 1;
                    } else if x < w / 3
                        && (r as i32 - g as i32).abs() < 20
                        && (g as i32 - b as i32).abs() < 20
                        && (80..=215).contains(&r)
                    {
                        neutral_panel_px += 1;
                    }
                }
            }

            assert!(
                emerald_px > 400,
                "[{label}] expected >400 emerald Added pixels, got {emerald_px}"
            );
            assert!(
                crimson_px > 400,
                "[{label}] expected >400 crimson Removed pixels, got {crimson_px}"
            );
            assert!(
                amber_px > 400,
                "[{label}] expected >400 warm amber Shifted pixels, got {amber_px}"
            );
            assert!(
                neutral_panel_px > 400,
                "[{label}] expected >400 calm neutral Unchanged pixels, got {neutral_panel_px}"
            );
        }
    }

    #[test]
    fn headless_fea_stress_heatmap_renders_cobalt_and_crimson() {
        let mut mesh = SceneMesh {
            name: "test_fea_stress_heatmap".into(),
            bounds: Aabb::EMPTY,
            watertight: true,
            ..Default::default()
        };

        // Three printed panels (low stress = 0.0 cobalt, mid stress = 0.5 lime-emerald,
        // peak stress = 1.0 crimson) plus one bought steel panel (neutral titanium).
        // Set non-zero overhang_deg on the low-stress panel so we verify FEA mode overwrites slot 10!
        let panels = [
            (-46.0f32, -26.0f32, 1u32, 1u32, 85.0f32), // printed low-stress
            (-22.0f32, -2.0f32, 2u32, 1u32, 0.0f32),   // printed mid-stress
            (2.0f32, 22.0f32, 3u32, 1u32, 0.0f32),     // printed peak-stress
            (26.0f32, 46.0f32, 4u32, 2u32, 0.0f32),    // bought hardware (neutral titanium)
        ];
        for (x0, x1, face_id, part_id, overhang_deg) in panels {
            push_quad(
                &mut mesh,
                [
                    [x0, -8.0, 4.0],
                    [x1, -8.0, 4.0],
                    [x1, -8.0, 34.0],
                    [x0, -8.0, 34.0],
                ],
                QuadMeta {
                    normal: [0.0, -1.0, 0.0],
                    color: [0.55, 0.55, 0.55],
                    face_id,
                    part_id,
                    overhang_deg,
                    diff_tag: DiffTag::Unchanged.as_f32(),
                },
            );
        }

        mesh.parts.push(PartInstance {
            part_id: 1,
            name: "printed_body".into(),
            label: "Printed Body".into(),
            material: "PETG".into(),
            kind: PartKind::Printed,
            color: [0.55, 0.55, 0.55],
            explode_dir: Vec3::ZERO,
            mass_g: 12.0,
            volume_mm3: 6000.0,
            bounds: mesh.bounds,
            watertight: true,
            visible: true,
        });
        mesh.parts.push(PartInstance {
            part_id: 2,
            name: "steel_pin".into(),
            label: "Steel Pin".into(),
            material: "Steel".into(),
            kind: PartKind::Bought {
                sku: "din6325/d3x16-steel".into(),
            },
            color: [0.76, 0.78, 0.82],
            explode_dir: Vec3::ZERO,
            mass_g: 4.0,
            volume_mm3: 500.0,
            bounds: mesh.bounds,
            watertight: true,
            visible: true,
        });

        // Per-vertex stress values aligned to original `mesh.vertices` indices (4 verts per quad):
        // quad 0 -> 0.0 (cobalt), quad 1 -> 0.5 (lime-emerald), quad 2 -> 1.0 (crimson), quad 3 -> 1.0 (ignored because bought)
        let mut stress = Vec::with_capacity(mesh.vertices.len());
        stress.extend_from_slice(&[0.0; 4]);
        stress.extend_from_slice(&[0.5; 4]);
        stress.extend_from_slice(&[1.0; 4]);
        stress.extend_from_slice(&[1.0; 4]);
        let stress_arc = Arc::new(stress);

        for (label, bg_color) in [
            ("dark", [0.10, 0.11, 0.13, 1.0]),
            ("light", [0.93, 0.94, 0.96, 1.0]),
        ] {
            let opts = HeadlessRenderOpts {
                width: 400,
                height: 240,
                quad: false,
                preset: ViewPreset::Front,
                mode: RenderMode::FeaStress,
                bg_color,
                stress_values: Some(Arc::clone(&stress_arc)),
                ..Default::default()
            };
            let (w, h, rgba) = render_mesh_rgba(&mesh, &opts).expect("FEA stress render succeeds");
            assert_eq!((w, h), (400, 240));

            let mut cobalt_px = 0usize;
            let mut lime_px = 0usize;
            let mut crimson_px = 0usize;
            let y_lo = h / 4;
            let y_hi = (h * 3) / 4;
            for y in y_lo..y_hi {
                for x in 0..w {
                    let i = ((y * w + x) * 4) as usize;
                    let (r, g, b) = (rgba[i], rgba[i + 1], rgba[i + 2]);
                    if b > r.saturating_add(70) && b > g.saturating_add(30) && b > 140 {
                        cobalt_px += 1;
                    } else if g > b.saturating_add(70) && g > 130 && r > 70 {
                        lime_px += 1;
                    } else if r > g.saturating_add(80)
                        && r > b.saturating_add(80)
                        && (g as i32 - b as i32).abs() < 35
                        && r > 140
                    {
                        crimson_px += 1;
                    }
                }
            }

            assert!(
                cobalt_px > 400,
                "[{label}] expected >400 deep cobalt low-stress pixels, got {cobalt_px}"
            );
            assert!(
                lime_px > 400,
                "[{label}] expected >400 vibrant lime-emerald mid-stress pixels, got {lime_px}"
            );
            assert!(
                crimson_px > 400,
                "[{label}] expected >400 vivid crimson peak-stress pixels, got {crimson_px}"
            );
        }

        // Verify graceful fallback when stress_values is None in FeaStress mode:
        // all printed panels render low-stress cobalt blue with 0 crimson pixels!
        let none_opts = HeadlessRenderOpts {
            width: 320,
            height: 200,
            quad: false,
            preset: ViewPreset::Front,
            mode: RenderMode::FeaStress,
            stress_values: None,
            ..Default::default()
        };
        let (nw, nh, nrgba) =
            render_mesh_rgba(&mesh, &none_opts).expect("FEA render with None stress succeeds");
        let mut none_cobalt = 0usize;
        let mut none_crimson = 0usize;
        for y in (nh / 4)..((nh * 3) / 4) {
            for x in 0..nw {
                let i = ((y * nw + x) * 4) as usize;
                let (r, g, b) = (nrgba[i], nrgba[i + 1], nrgba[i + 2]);
                if b > r.saturating_add(70) && b > g.saturating_add(30) && b > 140 {
                    none_cobalt += 1;
                } else if r > g.saturating_add(80) && r > b.saturating_add(80) && r > 140 {
                    none_crimson += 1;
                }
            }
        }
        assert!(
            none_cobalt > 800,
            "FeaStress with stress_values=None should render cobalt blue, got {none_cobalt}"
        );
        assert_eq!(
            none_crimson, 0,
            "FeaStress with stress_values=None must not leak overhang_deg as crimson, got {none_crimson}"
        );
    }

    #[test]
    fn headless_cam_stock_renders_colored_dexel_stock_and_toolpath_overlay() {
        let mut stock_positions: Vec<[f32; 3]> = Vec::new();
        let mut stock_colors: Vec<[f32; 3]> = Vec::new();
        let mut stock_indices: Vec<u32> = Vec::new();

        let mut push_stock_box =
            |x0: f32, x1: f32, y0: f32, y1: f32, z0: f32, z1: f32, rgb: [f32; 3]| {
                let faces = [
                    // Top (+Z)
                    [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
                    // Front (-Y)
                    [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
                    // Right (+X)
                    [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
                    // Back (+Y)
                    [[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
                    // Left (-X)
                    [[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
                    // Bottom (-Z)
                    [[x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0]],
                ];
                for quad in faces {
                    let base = stock_positions.len() as u32;
                    stock_positions.extend_from_slice(&quad);
                    stock_colors.extend_from_slice(&[rgb; 4]);
                    stock_indices.extend_from_slice(&[
                        base,
                        base + 1,
                        base + 2,
                        base,
                        base + 2,
                        base + 3,
                    ]);
                }
            };

        // Four stepped CNC dexel stock regions:
        // Virgin aluminum, satin machined, amber rest material, and vivid red gouge.
        push_stock_box(-36.0, -18.0, -22.0, 22.0, 0.0, 24.0, [0.47, 0.52, 0.57]); // virgin billet
        push_stock_box(-18.0, 0.0, -22.0, 22.0, 0.0, 18.0, [0.75, 0.83, 0.87]); // satin machined
        push_stock_box(0.0, 18.0, -22.0, 22.0, 0.0, 22.0, [0.96, 0.61, 0.17]); // amber rest
        push_stock_box(18.0, 36.0, -22.0, 22.0, 0.0, 14.0, [0.94, 0.12, 0.08]); // red gouge

        // Colored 3D CNC toolpath lines: teal rapid, cyan roughing, gold helical bore, red gouge.
        let mut toolpath_segments: Vec<([f32; 3], [f32; 3], [f32; 3])> = vec![
            (
                [-32.0, -14.0, 28.0],
                [32.0, -14.0, 28.0],
                [0.08, 0.86, 0.82],
            ), // teal rapid
            ([-32.0, 0.0, 24.0], [14.0, 0.0, 24.0], [0.10, 0.58, 0.98]), // cyan roughing
            ([18.0, 4.0, 16.0], [34.0, 4.0, 16.0], [0.98, 0.16, 0.16]),  // red gouge move
        ];
        // Gold helical bore descending into machined region
        let helix_steps = 16usize;
        for i in 0..helix_steps {
            let a0 = (i as f32 / helix_steps as f32) * std::f32::consts::TAU * 2.0;
            let a1 = ((i + 1) as f32 / helix_steps as f32) * std::f32::consts::TAU * 2.0;
            let z0 = 25.0 - (i as f32 / helix_steps as f32) * 10.0;
            let z1 = 25.0 - ((i + 1) as f32 / helix_steps as f32) * 10.0;
            let p0 = [-9.0 + 6.0 * a0.cos(), 6.0 * a0.sin(), z0];
            let p1 = [-9.0 + 6.0 * a1.cos(), 6.0 * a1.sin(), z1];
            toolpath_segments.push((p0, p1, [0.98, 0.82, 0.14]));
        }

        let dummy_mesh = SceneMesh::default();
        let stock_only_opts = HeadlessRenderOpts {
            width: 400,
            height: 280,
            preset: ViewPreset::Iso,
            mode: RenderMode::CamStock,
            ..Default::default()
        }
        .with_cam_stock_preview(&stock_positions, &stock_colors, &stock_indices, &[]);

        let full_opts = HeadlessRenderOpts {
            width: 400,
            height: 280,
            preset: ViewPreset::Iso,
            mode: RenderMode::CamStock,
            ..Default::default()
        }
        .with_cam_stock_preview(
            &stock_positions,
            &stock_colors,
            &stock_indices,
            &toolpath_segments,
        );

        let (w, h, stock_rgba) =
            render_mesh_rgba(&dummy_mesh, &stock_only_opts).expect("CamStock stock render");
        let (_, _, full_rgba) =
            render_mesh_rgba(&dummy_mesh, &full_opts).expect("CamStock stock+toolpath render");
        assert_eq!((w, h), (400, 280));
        assert!(
            distinct_luma_count(&full_rgba) > 20,
            "CamStock render must exhibit rich 3D lighting"
        );

        let mut amber_stock_px = 0usize;
        let mut red_gouge_px = 0usize;
        let mut teal_toolpath_px = 0usize;
        let mut diff_px = 0usize;

        for (p_stock, p_full) in stock_rgba
            .as_chunks::<4>()
            .0
            .iter()
            .zip(full_rgba.as_chunks::<4>().0)
        {
            if (p_stock[0] as i32 - p_full[0] as i32).abs()
                + (p_stock[1] as i32 - p_full[1] as i32).abs()
                + (p_stock[2] as i32 - p_full[2] as i32).abs()
                > 30
            {
                diff_px += 1;
            }
            let (r, g, b) = (p_full[0], p_full[1], p_full[2]);
            if r > 140 && g > 85 && r > g.saturating_add(20) && g > b.saturating_add(40) {
                amber_stock_px += 1;
            } else if r > 145 && r > g.saturating_add(75) && r > b.saturating_add(75) {
                red_gouge_px += 1;
            } else if g > 130 && b > 130 && g > r.saturating_add(50) && b > r.saturating_add(50) {
                teal_toolpath_px += 1;
            }
        }

        assert!(
            amber_stock_px > 400,
            "expected >400 amber rest-material stock pixels, got {amber_stock_px}"
        );
        assert!(
            red_gouge_px > 400,
            "expected >400 red gouge stock pixels, got {red_gouge_px}"
        );
        assert!(
            teal_toolpath_px > 60,
            "expected >60 teal/cyan CNC toolpath overlay pixels, got {teal_toolpath_px}"
        );
        assert!(
            diff_px > 200,
            "expected toolpath overlay to visibly paint >200 pixels over stock, got {diff_px}"
        );

        let png = render_mesh_png(&dummy_mesh, &full_opts).expect("CamStock PNG encode");
        assert!(png.len() > 256);
        assert_eq!(&png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

        // Also verify ViewportState::set_cam_stock_preview updates rev & dirty flag cleanly
        let mut vp = ViewportState::new(Arc::new(make_shaded_box_and_occluder_scene()));
        vp.dirty = false;
        vp.set_cam_stock_preview(
            &stock_positions,
            &stock_colors,
            &stock_indices,
            &toolpath_segments,
        );
        assert!(vp.dirty);
        assert!(vp.cam_preview_rev >= 1);
        assert!(vp.cam_preview.is_some());
    }
}
