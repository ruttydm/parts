#![forbid(unsafe_code)]

pub mod caliper;
pub mod compute;
pub mod physics_v2;
pub mod pr_pack;
pub use physics_v2::*;
pub use pr_pack::*;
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

pub use render_mesh_png as render_png;

pub const VIEWPORT_SLOT: u32 = 1;

/// Validate a WGSL compute module and build each named pipeline without dispatching it.
/// Returns `Ok(false)` when no headless adapter is available. The physics kernels use
/// uniform and storage buffers with literal group and binding indices.
pub fn validate_compute_wgsl_on_gpu(
    wgsl_source: &str,
    entry_points: &[&str],
) -> Result<bool, String> {
    use rune_gpu::{
        BindGroupLayoutDescriptor, ComputePipelineDescriptor, ErrorFilter,
        PipelineLayoutDescriptor, ShaderModuleDescriptor, ShaderSource,
    };

    if entry_points.is_empty() {
        return Err("expected at least one compute entry point".into());
    }
    rune::gpu::register_wgsl_compiler();
    let (device, _, _) = match engine::shared_headless_device() {
        Ok(ctx) => ctx,
        Err(_) if rune::gpu_adapters().is_empty() => {
            // Still report malformed kernels and missing entry points on adapterless hosts.
            let hooks = rune_gpu::wgsl_hooks::get().ok_or("WGSL compiler unavailable")?;
            #[cfg(not(any(target_vendor = "apple", target_os = "windows")))]
            {
                use rune_gpu::wgsl_hooks::{HookShaderStage, SpvStageEmitRequest};
                let parsed = (hooks.parse_spv)("parts_compute", wgsl_source, false)?;
                for &entry in entry_points {
                    (hooks.emit_spv_stage)(
                        &parsed,
                        &SpvStageEmitRequest {
                            stage: HookShaderStage::Compute,
                            entry_point: Some(entry),
                            constants: &[],
                            shader_f16: false,
                        },
                    )?;
                }
            }
            #[cfg(target_vendor = "apple")]
            (hooks.parse_msl)("parts_compute", wgsl_source)?;
            #[cfg(target_os = "windows")]
            for &entry in entry_points {
                (hooks.emit_hlsl)(&rune_gpu::wgsl_hooks::HlslEmitRequest {
                    source: wgsl_source,
                    entry_point: Some(entry),
                    resource_map: &[],
                    sampler_index_buffers: &[],
                    immediates_register: None,
                    special_constants_register: None,
                    constants: &[],
                })?;
            }
            return Ok(false);
        }
        Err(err) => return Err(err),
    };

    // Rune reports shader compilation errors as Internal on Vulkan, and invalid
    // pipelines as Validation. Capture both so a failed compile cannot escape as a panic.
    fn checked<T>(device: &rune_gpu::Device, create: impl FnOnce() -> T) -> Result<T, String> {
        let internal = device.push_error_scope(ErrorFilter::Internal);
        let validation = device.push_error_scope(ErrorFilter::Validation);
        let value = create();
        let invalid = rune::task::block_on(validation.pop());
        let failed = rune::task::block_on(internal.pop());
        match failed.or(invalid) {
            Some(err) => Err(err.to_string()),
            None => Ok(value),
        }
    }
    let groups = compute_buffer_bindings(wgsl_source, device.limits().max_bind_groups)?;
    let (module, layout) = checked(&device, || {
        let module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_compute"),
            source: ShaderSource::Wgsl(wgsl_source.into()),
        });
        let layouts: Vec<_> = groups
            .iter()
            .map(|entries| {
                device.create_bind_group_layout(&BindGroupLayoutDescriptor {
                    label: None,
                    entries,
                })
            })
            .collect();
        let layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &layouts.iter().map(Some).collect::<Vec<_>>(),
            immediate_size: 0,
        });
        (module, layout)
    })?;
    for &entry in entry_points {
        checked(&device, || {
            device.create_compute_pipeline(&ComputePipelineDescriptor {
                label: Some(entry),
                layout: Some(&layout),
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        })
        .map_err(|err| format!("{entry}: {err}"))?;
    }
    Ok(true)
}

// Rune requires explicit pipeline layouts. Read only the resource declarations,
// leaving all syntax, type and entry point validation to the WGSL compiler.
fn compute_buffer_bindings(
    source: &str,
    max_groups: u32,
) -> Result<Vec<Vec<rune_gpu::BindGroupLayoutEntry>>, String> {
    use rune_gpu::{BindGroupLayoutEntry, BindingType, BufferBindingType, ShaderStages};

    fn index(decl: &str, attr: &str) -> Result<u32, String> {
        decl.split_once(attr)
            .and_then(|(_, rest)| rest.split_once(')'))
            .and_then(|(n, _)| n.trim_end_matches(['u', 'i']).parse().ok())
            .ok_or_else(|| format!("expected literal index for {attr}…)"))
    }
    let mut compact = String::new();
    let mut chars = source.chars().peekable();
    let mut depth = 0;
    while let Some(c) = chars.next() {
        if c == '/' && chars.next_if_eq(&'*').is_some() {
            depth += 1;
        } else if depth > 0 {
            if c == '*' && chars.next_if_eq(&'/').is_some() {
                depth -= 1;
            }
        } else if c == '/' && chars.next_if_eq(&'/').is_some() {
            chars.find(|c| matches!(c, '\n' | '\r'));
        } else if !c.is_whitespace() {
            compact.push(c);
        }
    }
    let mut groups = Vec::new();
    for decl in compact.split(';').filter(|s| s.contains("@binding(")) {
        let group = index(decl, "@group(")?;
        let binding = index(decl, "@binding(")?;
        if group >= max_groups {
            return Err(format!("compute bind group {group} exceeds device limits"));
        }
        let ty = if decl.contains("var<uniform>") {
            BufferBindingType::Uniform
        } else if decl.contains("var<storage,read_write>") {
            BufferBindingType::Storage { read_only: false }
        } else if decl.contains("var<storage,read>") || decl.contains("var<storage>") {
            BufferBindingType::Storage { read_only: true }
        } else {
            return Err(format!(
                "unsupported compute resource at group {group}, binding {binding}"
            ));
        };
        if groups.len() <= group as usize {
            groups.resize_with(group as usize + 1, Vec::new);
        }
        groups[group as usize].push(BindGroupLayoutEntry {
            binding,
            visibility: ShaderStages::COMPUTE,
            ty: BindingType::Buffer {
                ty,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        });
    }
    Ok(groups)
}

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
    MetrologyDev,
    MoldFill,
    OpticsRf,
    /// Maxwell electric field magnitude and EMI leakage.
    EmField,
    /// Plastic strain and brittle crack damage.
    MpmDamage,
    /// Wetting, boiling dryout and seal breach risk.
    MultiphaseSeal,
    /// Cell temperature (25–175 °C) or normalized swelling stress.
    BatteryThermal,
    /// Mach number with the sonic transition at a normalized value of 0.45.
    CompressibleMach,
    /// Ten-year fatigue, delamination and moisture swelling risk.
    DurabilityRisk,
    /// IEC 62368 finger-probe, pinch, burn and ergonomic tool-access hazards.
    SafetyCompliance,
    /// Galvanic corrosion, chemical attack and UV degradation risk.
    EnvCorrosion,
    /// Casting hotspots, weld warp, LPBF recoater curl and trapped powder risk.
    MetalFabRisk,
    /// Buckling instability and rotordynamic whirl risk relative to the critical load or speed.
    BuckleWhirl,
    /// Hertzian shear, EHL oil-film starvation, scuffing and pitting risk.
    TribologyContact,
    /// Vacuum radiative equilibrium temperature, normalized linearly from 120 to 420 K.
    OrbitalRadiation,
    /// Magnetic saturation, eddy heating, coil hoop stress and ion sputter flux.
    MagneticPlasma,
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
                | Self::MetrologyDev
                | Self::MoldFill
                | Self::OpticsRf
                | Self::EmField
                | Self::MpmDamage
                | Self::MultiphaseSeal
                | Self::BatteryThermal
                | Self::CompressibleMach
                | Self::DurabilityRisk
                | Self::SafetyCompliance
                | Self::EnvCorrosion
                | Self::MetalFabRisk
                | Self::BuckleWhirl
                | Self::TribologyContact
                | Self::OrbitalRadiation
                | Self::MagneticPlasma
        )
    }

    /// Default fallback scalar value when a scalar-field mode is active with `stress_values: None`.
    /// Diverging fields use a neutral midpoint.
    #[inline]
    pub const fn default_scalar(self) -> f32 {
        match self {
            Self::ModalMode | Self::TopoDensity | Self::MetrologyDev => 0.5,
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

/// A spherical sector (full aperture of 180 degrees for an RF hemisphere).
#[derive(Debug, Clone, Copy)]
pub struct ClearanceCone {
    pub origin: Vec3,
    pub axis: Vec3,
    pub fov_deg: f32,
    pub radius_mm: f32,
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
    pub rays: Arc<Vec<RaySegment>>,
    pub clearance_cone: Option<ClearanceCone>,
    pub cam_preview_rev: u64,
    pub dirty: bool,
    pub last_viewport_rect: [f32; 4],
}

impl ViewportState {
    /// Normalized values in original mesh order. Metrology uses 0.5 for zero deviation
    /// and 0/1 for the negative/positive micron limits. Mold fill uses 0/1 for gate/trap.
    /// Use `-1.0` on every vertex of an unsimulated part in mold fill and contoured fields.
    pub fn set_custom_vertex_scalars(&mut self, values: &[f32]) {
        self.set_scalar_field((!values.is_empty()).then(|| Arc::new(values.to_vec())));
    }
    pub fn set_ray_overlay(&mut self, rays: &[RaySegment]) {
        self.rays = Arc::new(rays.to_vec());
        self.dirty = true;
    }
    pub fn set_clearance_cone(&mut self, cone: Option<ClearanceCone>) {
        self.clearance_cone = cone;
        self.dirty = true;
    }

    /// Match the headless framing after changing rays, without resetting the camera on each update.
    pub fn fit_clearance(&mut self, preset: ViewPreset) {
        let mut bounds = geometry::effective_bounds(&self.mesh);
        geometry::include_clearance(&mut bounds, &self.rays, self.clearance_cone);
        self.camera.set_preset(preset, &bounds);
        self.dirty = true;
    }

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
            rays: Arc::default(),
            clearance_cone: None,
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

    pub fn set_custom_vertex_scalars(&mut self, values: &[f32]) {
        self.shared
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_custom_vertex_scalars(values);
    }
    pub fn set_ray_overlay(&mut self, rays: &[RaySegment]) {
        self.shared
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_ray_overlay(rays);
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
                    state.rays.clone(),
                    state.clearance_cone,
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
                rays,
                clearance_cone,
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
                rays: &rays,
                clearance_cone,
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
    pub rays: Arc<Vec<RaySegment>>,
    pub clearance_cone: Option<ClearanceCone>,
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
            rays: Arc::default(),
            clearance_cone: None,
        }
    }
}

impl HeadlessRenderOpts {
    /// Normalized values in original mesh order. Metrology uses 0.5 for zero deviation
    /// and 0/1 for the negative/positive micron limits. Mold fill uses 0/1 for gate/trap.
    /// Use `-1.0` on every vertex of an unsimulated part in mold fill and contoured fields.
    pub fn set_custom_vertex_scalars(&mut self, values: &[f32]) {
        self.set_scalar_field((!values.is_empty()).then(|| Arc::new(values.to_vec())));
    }
    pub fn set_ray_overlay(&mut self, rays: &[RaySegment]) {
        self.rays = Arc::new(rays.to_vec());
    }
    pub fn set_clearance_cone(&mut self, cone: Option<ClearanceCone>) {
        self.clearance_cone = cone;
    }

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
    use std::collections::HashSet;

    #[test]
    fn scene_shaders_and_pipelines_compile_without_gpu_errors() {
        use rune::render::Gpu;
        use rune_gpu::{ErrorFilter, Features};

        let gpu = Gpu::try_with_features(Gpu::instance(), None, Features::IMMEDIATES).unwrap();
        let internal = gpu.device.push_error_scope(ErrorFilter::Internal);
        let validation = gpu.device.push_error_scope(ErrorFilter::Validation);
        let _engine = engine::CadGpuEngine::new(&gpu.device, None);
        let invalid = rune::task::block_on(validation.pop());
        let failed = rune::task::block_on(internal.pop());
        assert!(
            invalid.is_none() && failed.is_none(),
            "{invalid:?} {failed:?}"
        );
    }

    #[test]
    fn m13_and_m15_modes_pack_their_shader_ids() {
        for (mode, id) in [
            (RenderMode::SafetyCompliance, 18.0),
            (RenderMode::EnvCorrosion, 19.0),
            (RenderMode::MetalFabRisk, 20.0),
            (RenderMode::BuckleWhirl, 21.0),
            (RenderMode::TribologyContact, 22.0),
            (RenderMode::OrbitalRadiation, 23.0),
            (RenderMode::MagneticPlasma, 24.0),
        ] {
            let uniforms = geometry::pack_uniforms(&geometry::UniformParams {
                camera: OrbitCamera::default(),
                aspect: 1.6,
                mode,
                section_plane: None,
                accent_color: [0.0; 3],
                is_light: false,
                selected_face: None,
                hovered_face: None,
                grid_fade_radius: 1.0,
            });
            assert_eq!(uniforms[19], id, "{mode:?}");
        }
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
        let mut vp = ViewportState::new(Arc::new(dummy_mesh));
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
