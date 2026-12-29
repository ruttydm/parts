#![forbid(unsafe_code)]

//! Pure-Rust depth-buffered 3D `rune_gpu` engine and headless standalone renderer.

use std::collections::HashMap;
use std::sync::{Mutex, OnceLock};

use parts_geom::SceneMesh;
use rune::render::{Gpu, Offscreen};

use crate::caliper::{CaliperMeasurement, CaliperOverlayLine};
use crate::geometry::{
    CALIPER_VERTEX_FLOATS, CALIPER_VERTEX_STRIDE, GridUploadKey, LINE_VERTEX_FLOATS,
    LINE_VERTEX_STRIDE, MeshUploadKey, SOLID_VERTEX_STRIDE, TRIAD_VERTEX_FLOATS,
    TRIAD_VERTEX_STRIDE, UniformParams, build_caliper_overlay_geometry,
    build_cam_toolpath_overlay_geometry, build_ground_grid, build_triad_geometry,
    compute_section_plane, effective_bounds, grid_extent_for_bounds, is_light_bg,
    pack_cam_stock_geometry, pack_scene_geometry, pack_uniforms,
};
use crate::shaders::{
    BG_WGSL, CALIPER_OVERLAY_WGSL, LINE_WGSL, PAINT_WGSL, SOLID_WGSL, TRIAD_WGSL,
};
use crate::{CamPreviewOverlay, HeadlessRenderOpts, OrbitCamera, RenderMode, ViewPreset};

/// Offscreen supersampled color (`Rgba8Unorm`) + depth (`Depth32Float`) targets.
struct OffscreenTargets {
    width: u32,
    height: u32,
    _color_tex: rune_gpu::Texture,
    color_view: rune_gpu::TextureView,
    _depth_tex: rune_gpu::Texture,
    depth_view: rune_gpu::TextureView,
    paint_bind_group: rune_gpu::BindGroup,
}

/// Snapshot of scene draw parameters needed to encode one 3D frame.
pub struct DrawParams<'a> {
    pub mesh: &'a SceneMesh,
    pub mesh_rev: u64,
    pub camera: OrbitCamera,
    pub aspect: f32,
    pub bg_color: [f32; 4],
    pub grid_color: [f32; 4],
    pub edge_color: [f32; 4],
    pub accent_color: [f32; 3],
    pub mode: RenderMode,
    pub explode: f32,
    pub section_plane: Option<[f32; 4]>,
    pub selected_face: Option<u32>,
    pub hovered_face: Option<u32>,
    pub hidden_parts: &'a [bool],
    pub show_grid: bool,
    pub show_edges: bool,
    pub stress_values: Option<&'a [f32]>,
    pub stress_rev: u64,
    pub caliper: Option<&'a CaliperMeasurement>,
    pub cam_preview: Option<&'a CamPreviewOverlay>,
    pub cam_preview_rev: u64,
}

/// All pipelines, buffers, and resizable offscreen targets bound to one `rune_gpu::Device`.
pub struct CadGpuEngine {
    bg_pipeline: rune_gpu::RenderPipeline,
    solid_pipeline: rune_gpu::RenderPipeline,
    line_pipeline: rune_gpu::RenderPipeline,
    caliper_pipeline: rune_gpu::RenderPipeline,
    triad_pipeline: rune_gpu::RenderPipeline,
    uniform_buf: rune_gpu::Buffer,
    uniform_bind_group: rune_gpu::BindGroup,

    solid_vb: rune_gpu::Buffer,
    solid_ib: rune_gpu::Buffer,
    solid_index_count: u32,
    edge_vb: rune_gpu::Buffer,
    edge_vertex_count: u32,
    mesh_key: Option<MeshUploadKey>,

    grid_vb: rune_gpu::Buffer,
    grid_vertex_count: u32,
    grid_key: Option<GridUploadKey>,
    grid_extent: f32,

    caliper_vb: rune_gpu::Buffer,
    caliper_vertex_count: u32,

    cam_toolpath_vb: rune_gpu::Buffer,
    cam_toolpath_vertex_count: u32,
    cam_toolpath_rev: u64,

    triad_vb: rune_gpu::Buffer,
    triad_vertex_count: u32,

    paint_module: rune_gpu::ShaderModule,
    paint_bgl: rune_gpu::BindGroupLayout,
    paint_sampler: rune_gpu::Sampler,
    paint_pipelines: HashMap<rune_gpu::TextureFormat, rune_gpu::RenderPipeline>,
    targets: Option<OffscreenTargets>,
}

impl CadGpuEngine {
    /// Synchronously builds all CAD pipelines and initial buffers on `device`.
    pub fn new(device: &rune_gpu::Device, cache: Option<&rune_gpu::PipelineCache>) -> Self {
        use rune_gpu::{
            BindGroupDescriptor, BindGroupEntry, BindGroupLayoutDescriptor, BindGroupLayoutEntry,
            BindingType, BlendState, BufferBindingType, BufferDescriptor, BufferUsages,
            ColorTargetState, ColorWrites, CompareFunction, DepthBiasState, DepthStencilState,
            FilterMode, FragmentState, FrontFace, PipelineLayoutDescriptor, PrimitiveState,
            PrimitiveTopology, RenderPipelineDescriptor, SamplerBindingType, SamplerDescriptor,
            ShaderModuleDescriptor, ShaderSource, ShaderStages, StencilState, TextureFormat,
            TextureSampleType, TextureViewDimension, VertexAttribute, VertexBufferLayout,
            VertexFormat, VertexState, VertexStepMode,
        };

        rune::gpu::register_wgsl_compiler();

        let uniform_bgl = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
            label: Some("parts_uniform_bgl"),
            entries: &[BindGroupLayoutEntry {
                binding: 0,
                visibility: ShaderStages::VERTEX_FRAGMENT,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        let uniform_buf = device.create_buffer(&BufferDescriptor {
            label: Some("parts_uniform_buf"),
            size: 128,
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let uniform_bind_group = device.create_bind_group(&BindGroupDescriptor {
            label: Some("parts_uniform_bg"),
            layout: &uniform_bgl,
            entries: &[BindGroupEntry {
                binding: 0,
                resource: uniform_buf.as_entire_binding(),
            }],
        });

        // Pass 0: Studio backdrop gradient (depth test Always, depth write disabled).
        let bg_module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_bg_wgsl"),
            source: ShaderSource::Wgsl(BG_WGSL.into()),
        });
        let bg_layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some("parts_bg_layout"),
            bind_group_layouts: &[],
            immediate_size: 16,
        });
        let bg_pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("parts_bg_pipeline"),
            layout: Some(&bg_layout),
            vertex: VertexState {
                module: &bg_module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(FragmentState {
                module: &bg_module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(TextureFormat::Rgba8Unorm.into())],
            }),
            primitive: PrimitiveState {
                topology: PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: Some(DepthStencilState {
                format: TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(CompareFunction::Always),
                stencil: StencilState::default(),
                bias: DepthBiasState::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache,
        });

        // Shared layout for solid + line 3D passes.
        let scene_layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some("parts_scene_layout"),
            bind_group_layouts: &[Some(&uniform_bgl)],
            immediate_size: 0,
        });

        // Pass 1: Depth-buffered studio solid CAD shader (`cull_mode: None` for clean section cuts).
        let solid_module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_solid_wgsl"),
            source: ShaderSource::Wgsl(SOLID_WGSL.into()),
        });
        let solid_attrs = [
            VertexAttribute {
                format: VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            VertexAttribute {
                format: VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            VertexAttribute {
                format: VertexFormat::Float32x3,
                offset: 24,
                shader_location: 2,
            },
            VertexAttribute {
                format: VertexFormat::Float32x4,
                offset: 36,
                shader_location: 3,
            },
        ];
        let solid_pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("parts_solid_pipeline"),
            layout: Some(&scene_layout),
            vertex: VertexState {
                module: &solid_module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(VertexBufferLayout {
                    array_stride: SOLID_VERTEX_STRIDE,
                    step_mode: VertexStepMode::Vertex,
                    attributes: &solid_attrs,
                })],
            },
            fragment: Some(FragmentState {
                module: &solid_module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(TextureFormat::Rgba8Unorm.into())],
            }),
            primitive: PrimitiveState {
                topology: PrimitiveTopology::TriangleList,
                front_face: FrontFace::Ccw,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(DepthStencilState {
                format: TextureFormat::Depth32Float,
                depth_write_enabled: Some(true),
                depth_compare: Some(CompareFunction::Less),
                stencil: StencilState::default(),
                bias: DepthBiasState::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache,
        });

        // Pass 2: Crisp 3D feature edges + Z=0 ground grid (`LineList`, depth test LessEqual, no write).
        let line_module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_line_wgsl"),
            source: ShaderSource::Wgsl(LINE_WGSL.into()),
        });
        let line_attrs = [
            VertexAttribute {
                format: VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            VertexAttribute {
                format: VertexFormat::Float32x4,
                offset: 12,
                shader_location: 1,
            },
            VertexAttribute {
                format: VertexFormat::Float32x2,
                offset: 28,
                shader_location: 2,
            },
        ];
        let line_pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("parts_line_pipeline"),
            layout: Some(&scene_layout),
            vertex: VertexState {
                module: &line_module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(VertexBufferLayout {
                    array_stride: LINE_VERTEX_STRIDE,
                    step_mode: VertexStepMode::Vertex,
                    attributes: &line_attrs,
                })],
            },
            fragment: Some(FragmentState {
                module: &line_module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(ColorTargetState {
                    format: TextureFormat::Rgba8Unorm,
                    blend: Some(BlendState::ALPHA_BLENDING),
                    write_mask: ColorWrites::ALL,
                })],
            }),
            primitive: PrimitiveState {
                topology: PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: Some(DepthStencilState {
                format: TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(CompareFunction::LessEqual),
                stencil: StencilState::default(),
                bias: DepthBiasState::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache,
        });

        // Pass 2a: Always-on-top 3D digital caliper dimension overlay (`CompareFunction::Always`).
        let caliper_module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_caliper_wgsl"),
            source: ShaderSource::Wgsl(CALIPER_OVERLAY_WGSL.into()),
        });
        let caliper_layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some("parts_caliper_layout"),
            bind_group_layouts: &[Some(&uniform_bgl)],
            immediate_size: 16,
        });
        let caliper_attrs = [
            VertexAttribute {
                format: VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            VertexAttribute {
                format: VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            VertexAttribute {
                format: VertexFormat::Float32x4,
                offset: 24,
                shader_location: 2,
            },
            VertexAttribute {
                format: VertexFormat::Float32x2,
                offset: 40,
                shader_location: 3,
            },
        ];
        let caliper_pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("parts_caliper_pipeline"),
            layout: Some(&caliper_layout),
            vertex: VertexState {
                module: &caliper_module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(VertexBufferLayout {
                    array_stride: CALIPER_VERTEX_STRIDE,
                    step_mode: VertexStepMode::Vertex,
                    attributes: &caliper_attrs,
                })],
            },
            fragment: Some(FragmentState {
                module: &caliper_module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(ColorTargetState {
                    format: TextureFormat::Rgba8Unorm,
                    blend: Some(BlendState::ALPHA_BLENDING),
                    write_mask: ColorWrites::ALL,
                })],
            }),
            primitive: PrimitiveState {
                topology: PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(DepthStencilState {
                format: TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(CompareFunction::Always),
                stencil: StencilState::default(),
                bias: DepthBiasState::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache,
        });

        // Pass 2b: Screen-corner NDC XYZ orientation triad (`TriangleList`, alpha-blended).
        let triad_module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_triad_wgsl"),
            source: ShaderSource::Wgsl(TRIAD_WGSL.into()),
        });
        let triad_layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some("parts_triad_layout"),
            bind_group_layouts: &[],
            immediate_size: 0,
        });
        let triad_attrs = [
            VertexAttribute {
                format: VertexFormat::Float32x2,
                offset: 0,
                shader_location: 0,
            },
            VertexAttribute {
                format: VertexFormat::Float32x4,
                offset: 8,
                shader_location: 1,
            },
        ];
        let triad_pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("parts_triad_pipeline"),
            layout: Some(&triad_layout),
            vertex: VertexState {
                module: &triad_module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(VertexBufferLayout {
                    array_stride: TRIAD_VERTEX_STRIDE,
                    step_mode: VertexStepMode::Vertex,
                    attributes: &triad_attrs,
                })],
            },
            fragment: Some(FragmentState {
                module: &triad_module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(ColorTargetState {
                    format: TextureFormat::Rgba8Unorm,
                    blend: Some(BlendState::ALPHA_BLENDING),
                    write_mask: ColorWrites::ALL,
                })],
            }),
            primitive: PrimitiveState {
                topology: PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(DepthStencilState {
                format: TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(CompareFunction::Always),
                stencil: StencilState::default(),
                bias: DepthBiasState::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache,
        });

        // Pass 3: Zero-copy linear-filtered blit into Rune / headless target.
        let paint_module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("parts_paint_wgsl"),
            source: ShaderSource::Wgsl(PAINT_WGSL.into()),
        });
        let paint_bgl = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
            label: Some("parts_paint_bgl"),
            entries: &[
                BindGroupLayoutEntry {
                    binding: 0,
                    visibility: ShaderStages::FRAGMENT,
                    ty: BindingType::Texture {
                        sample_type: TextureSampleType::Float { filterable: true },
                        view_dimension: TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                BindGroupLayoutEntry {
                    binding: 1,
                    visibility: ShaderStages::FRAGMENT,
                    ty: BindingType::Sampler(SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let paint_sampler = device.create_sampler(&SamplerDescriptor {
            label: Some("parts_paint_sampler"),
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            ..Default::default()
        });

        let make_buf = |label, size, usage| {
            device.create_buffer(&BufferDescriptor {
                label: Some(label),
                size,
                usage,
                mapped_at_creation: false,
            })
        };

        let mut engine = Self {
            bg_pipeline,
            solid_pipeline,
            line_pipeline,
            caliper_pipeline,
            triad_pipeline,
            uniform_buf,
            uniform_bind_group,
            solid_vb: make_buf(
                "parts_solid_vb",
                256,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            ),
            solid_ib: make_buf(
                "parts_solid_ib",
                256,
                BufferUsages::INDEX | BufferUsages::COPY_DST,
            ),
            solid_index_count: 0,
            edge_vb: make_buf(
                "parts_edge_vb",
                256,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            ),
            edge_vertex_count: 0,
            mesh_key: None,
            grid_vb: make_buf(
                "parts_grid_vb",
                256,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            ),
            grid_vertex_count: 0,
            grid_key: None,
            grid_extent: 120.0,
            caliper_vb: make_buf(
                "parts_caliper_vb",
                4096,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            ),
            caliper_vertex_count: 0,
            cam_toolpath_vb: make_buf(
                "parts_cam_toolpath_vb",
                4096,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            ),
            cam_toolpath_vertex_count: 0,
            cam_toolpath_rev: 0,
            triad_vb: make_buf(
                "parts_triad_vb",
                16384,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            ),
            triad_vertex_count: 0,
            paint_module,
            paint_bgl,
            paint_sampler,
            paint_pipelines: HashMap::new(),
            targets: None,
        };

        // Pre-warm common window and offscreen surface formats ahead of the first frame.
        for fmt in [
            TextureFormat::Rgba8Unorm,
            TextureFormat::Rgba8UnormSrgb,
            TextureFormat::Bgra8Unorm,
            TextureFormat::Bgra8UnormSrgb,
        ] {
            engine.paint_pipeline_for(device, fmt, cache);
        }

        engine
    }

    /// Drops offscreen render targets to reclaim VRAM on memory pressure.
    pub fn drop_targets(&mut self) -> bool {
        self.targets.take().is_some()
    }

    /// Ensures supersampled offscreen color + depth targets match `(width, height)`.
    fn ensure_targets(&mut self, device: &rune_gpu::Device, width: u32, height: u32) {
        let w = width.max(1);
        let h = height.max(1);
        if self
            .targets
            .as_ref()
            .is_some_and(|t| t.width == w && t.height == h)
        {
            return;
        }
        use rune_gpu::{
            BindGroupDescriptor, BindGroupEntry, BindingResource, Extent3d, TextureDescriptor,
            TextureDimension, TextureFormat, TextureUsages,
        };
        let size = Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        };
        let color_tex = device.create_texture(&TextureDescriptor {
            label: Some("parts_3d_color"),
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: TextureFormat::Rgba8Unorm,
            usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let color_view = color_tex.create_view(&Default::default());
        let depth_tex = device.create_texture(&TextureDescriptor {
            label: Some("parts_3d_depth"),
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: TextureFormat::Depth32Float,
            usage: TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let paint_bind_group = device.create_bind_group(&BindGroupDescriptor {
            label: Some("parts_paint_bg"),
            layout: &self.paint_bgl,
            entries: &[
                BindGroupEntry {
                    binding: 0,
                    resource: BindingResource::TextureView(&color_view),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: BindingResource::Sampler(&self.paint_sampler),
                },
            ],
        });
        self.targets = Some(OffscreenTargets {
            width: w,
            height: h,
            _color_tex: color_tex,
            color_view,
            _depth_tex: depth_tex,
            depth_view,
            paint_bind_group,
        });
    }

    fn paint_pipeline_for(
        &mut self,
        device: &rune_gpu::Device,
        format: rune_gpu::TextureFormat,
        cache: Option<&rune_gpu::PipelineCache>,
    ) -> &rune_gpu::RenderPipeline {
        let module = &self.paint_module;
        let bgl = &self.paint_bgl;
        self.paint_pipelines.entry(format).or_insert_with(|| {
            let layout = device.create_pipeline_layout(&rune_gpu::PipelineLayoutDescriptor {
                label: Some("parts_paint_layout"),
                bind_group_layouts: &[Some(bgl)],
                immediate_size: 32,
            });
            device.create_render_pipeline(&rune_gpu::RenderPipelineDescriptor {
                label: Some("parts_paint_pipeline"),
                layout: Some(&layout),
                vertex: rune_gpu::VertexState {
                    module,
                    entry_point: Some("vs"),
                    compilation_options: Default::default(),
                    buffers: &[],
                },
                fragment: Some(rune_gpu::FragmentState {
                    module,
                    entry_point: Some("fs"),
                    compilation_options: Default::default(),
                    targets: &[Some(format.into())],
                }),
                primitive: rune_gpu::PrimitiveState {
                    topology: rune_gpu::PrimitiveTopology::TriangleStrip,
                    ..Default::default()
                },
                depth_stencil: None,
                multisample: Default::default(),
                multiview_mask: None,
                cache,
            })
        })
    }

    /// Uploads mesh and grid buffers only when their signature changes, uploads per-frame uniforms
    /// and triad vertices, and records the full depth-buffered 3D scene pass into `encoder`.
    pub fn encode_scene(
        &mut self,
        device: &rune_gpu::Device,
        encoder: &mut rune_gpu::CommandEncoder,
        target_w: u32,
        target_h: u32,
        params: &DrawParams<'_>,
        mut write_buf: impl FnMut(&mut rune_gpu::CommandEncoder, &rune_gpu::Buffer, &[u8]),
    ) {
        use rune_gpu::{
            BufferUsages, Color, IndexFormat, LoadOp, Operations, RenderPassColorAttachment,
            RenderPassDepthStencilAttachment, RenderPassDescriptor, StoreOp,
        };

        self.ensure_targets(device, target_w, target_h);

        // 1. Sync mesh geometry buffers only when mesh/explode/hidden/edge-color/scalar-field/CAM-stock changed.
        // Leave Thermal / FlowVelocity neutral (shaded) when no scalar field has been uploaded,
        // and fall back CamStock to Shaded when no dexel stock preview has been supplied yet.
        let cam_stock_active = params.mode == RenderMode::CamStock
            && params
                .cam_preview
                .is_some_and(|p| !p.stock_indices.is_empty());
        let effective_mode = if (matches!(
            params.mode,
            crate::RenderMode::Thermal | crate::RenderMode::FlowVelocity
        ) && params.stress_values.is_none())
            || (params.mode == RenderMode::CamStock && !cam_stock_active)
        {
            crate::RenderMode::Shaded
        } else {
            params.mode
        };
        let scalar_mode = effective_mode.uses_scalar_field();
        let default_scalar = effective_mode.default_scalar();
        let mkey = MeshUploadKey::new(
            params.mesh_rev,
            params.explode,
            params.hidden_parts,
            params.edge_color,
            params.stress_rev,
            scalar_mode,
            default_scalar,
            cam_stock_active,
            if cam_stock_active {
                params.cam_preview_rev
            } else {
                0
            },
        );
        if self.mesh_key.as_ref() != Some(&mkey) {
            let (solid_f, indices, edge_f) = if cam_stock_active {
                let cam = params.cam_preview.expect("cam_stock_active checked above");
                let (sf, idx) = pack_cam_stock_geometry(cam);
                (sf, idx, Vec::new())
            } else {
                let scalar_field = if scalar_mode {
                    Some((params.stress_values.unwrap_or(&[]), default_scalar))
                } else {
                    None
                };
                pack_scene_geometry(
                    params.mesh,
                    params.explode,
                    params.hidden_parts,
                    params.edge_color,
                    scalar_field,
                )
            };
            let solid_bytes: &[u8] = bytemuck::cast_slice(&solid_f);
            if !solid_bytes.is_empty() {
                ensure_buffer_cap(
                    device,
                    &mut self.solid_vb,
                    "parts_solid_vb",
                    solid_bytes.len() as u64,
                    BufferUsages::VERTEX | BufferUsages::COPY_DST,
                );
                write_buf(encoder, &self.solid_vb, solid_bytes);
            }
            let idx_bytes: &[u8] = bytemuck::cast_slice(&indices);
            if !idx_bytes.is_empty() {
                ensure_buffer_cap(
                    device,
                    &mut self.solid_ib,
                    "parts_solid_ib",
                    idx_bytes.len() as u64,
                    BufferUsages::INDEX | BufferUsages::COPY_DST,
                );
                write_buf(encoder, &self.solid_ib, idx_bytes);
            }
            self.solid_index_count = indices.len() as u32;

            let edge_bytes: &[u8] = bytemuck::cast_slice(&edge_f);
            if !edge_bytes.is_empty() {
                ensure_buffer_cap(
                    device,
                    &mut self.edge_vb,
                    "parts_edge_vb",
                    edge_bytes.len() as u64,
                    BufferUsages::VERTEX | BufferUsages::COPY_DST,
                );
                write_buf(encoder, &self.edge_vb, edge_bytes);
            }
            self.edge_vertex_count = (edge_f.len() / LINE_VERTEX_FLOATS) as u32;
            self.mesh_key = Some(mkey);
        }

        // 2. Sync ground grid only when extent, grid color, or light/dark theme changes.
        let is_light = is_light_bg(params.bg_color);
        let mut bounds = effective_bounds(params.mesh);
        if params.mode == RenderMode::CamStock
            && let Some(cam_b) = params.cam_preview.and_then(CamPreviewOverlay::bounds)
        {
            bounds.include_aabb(cam_b);
        }
        let extent = grid_extent_for_bounds(&bounds);
        let gkey = GridUploadKey::new(extent, params.grid_color, is_light);
        if self.grid_key.as_ref() != Some(&gkey) {
            let grid_f = build_ground_grid(extent, params.grid_color, is_light);
            let grid_bytes: &[u8] = bytemuck::cast_slice(&grid_f);
            if !grid_bytes.is_empty() {
                ensure_buffer_cap(
                    device,
                    &mut self.grid_vb,
                    "parts_grid_vb",
                    grid_bytes.len() as u64,
                    BufferUsages::VERTEX | BufferUsages::COPY_DST,
                );
                write_buf(encoder, &self.grid_vb, grid_bytes);
            }
            self.grid_vertex_count = (grid_f.len() / LINE_VERTEX_FLOATS) as u32;
            self.grid_extent = extent;
            self.grid_key = Some(gkey);
        }

        // 3. Upload per-frame uniforms (128 bytes) and screen-corner XYZ triad vertices.
        let uniforms = pack_uniforms(&UniformParams {
            camera: params.camera,
            aspect: params.aspect,
            mode: effective_mode,
            section_plane: params.section_plane,
            accent_color: params.accent_color,
            is_light,
            selected_face: params.selected_face,
            hovered_face: params.hovered_face,
            grid_fade_radius: self.grid_extent,
        });
        write_buf(encoder, &self.uniform_buf, bytemuck::cast_slice(&uniforms));

        if params.mode == RenderMode::CamStock
            && let Some(cam) = params.cam_preview
            && !cam.toolpath_segments.is_empty()
        {
            if self.cam_toolpath_rev != params.cam_preview_rev
                || self.cam_toolpath_vertex_count == 0
            {
                let tp_f = build_cam_toolpath_overlay_geometry(&cam.toolpath_segments);
                let tp_bytes: &[u8] = bytemuck::cast_slice(&tp_f);
                if !tp_bytes.is_empty() {
                    ensure_buffer_cap(
                        device,
                        &mut self.cam_toolpath_vb,
                        "parts_cam_toolpath_vb",
                        tp_bytes.len() as u64,
                        BufferUsages::VERTEX | BufferUsages::COPY_DST,
                    );
                    write_buf(encoder, &self.cam_toolpath_vb, tp_bytes);
                }
                self.cam_toolpath_vertex_count = (tp_f.len() / CALIPER_VERTEX_FLOATS) as u32;
                self.cam_toolpath_rev = params.cam_preview_rev;
            }
        } else {
            self.cam_toolpath_vertex_count = 0;
            self.cam_toolpath_rev = 0;
        }

        if let Some(m) = params.caliper {
            let overlay = CaliperOverlayLine::from_measurement(m);
            let caliper_f = build_caliper_overlay_geometry(&overlay);
            let caliper_bytes: &[u8] = bytemuck::cast_slice(&caliper_f);
            if !caliper_bytes.is_empty() {
                ensure_buffer_cap(
                    device,
                    &mut self.caliper_vb,
                    "parts_caliper_vb",
                    caliper_bytes.len() as u64,
                    BufferUsages::VERTEX | BufferUsages::COPY_DST,
                );
                write_buf(encoder, &self.caliper_vb, caliper_bytes);
            }
            self.caliper_vertex_count = (caliper_f.len() / CALIPER_VERTEX_FLOATS) as u32;
        } else {
            self.caliper_vertex_count = 0;
        }

        let triad_f =
            build_triad_geometry(&params.camera, target_w as f32, target_h as f32, is_light);
        let triad_bytes: &[u8] = bytemuck::cast_slice(&triad_f);
        if !triad_bytes.is_empty() {
            ensure_buffer_cap(
                device,
                &mut self.triad_vb,
                "parts_triad_vb",
                triad_bytes.len() as u64,
                BufferUsages::VERTEX | BufferUsages::COPY_DST,
            );
            write_buf(encoder, &self.triad_vb, triad_bytes);
        }
        self.triad_vertex_count = (triad_f.len() / TRIAD_VERTEX_FLOATS) as u32;

        // 4. Record single depth-buffered 3D render pass (backdrop -> solid -> grid/edges -> triad).
        let targets = self
            .targets
            .as_ref()
            .expect("offscreen targets initialized");
        let bg_imm: [f32; 4] = [
            params.bg_color[0],
            params.bg_color[1],
            params.bg_color[2],
            if is_light { 1.0 } else { 0.0 },
        ];

        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("parts_cad_3d_pass"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &targets.color_view,
                depth_slice: None,
                resolve_target: None,
                ops: Operations {
                    load: LoadOp::Clear(Color {
                        r: params.bg_color[0] as f64,
                        g: params.bg_color[1] as f64,
                        b: params.bg_color[2] as f64,
                        a: 1.0,
                    }),
                    store: StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &targets.depth_view,
                depth_ops: Some(Operations {
                    load: LoadOp::Clear(1.0),
                    store: StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });

        // Studio backdrop gradient
        pass.set_pipeline(&self.bg_pipeline);
        pass.set_immediates(0, bytemuck::cast_slice(&bg_imm));
        pass.draw(0..3, 0..1);

        // Pass 1: Solid shaded CAD geometry
        if self.solid_index_count > 0 {
            pass.set_pipeline(&self.solid_pipeline);
            pass.set_bind_group(0, &self.uniform_bind_group, &[]);
            pass.set_vertex_buffer(0, self.solid_vb.slice(..));
            pass.set_index_buffer(self.solid_ib.slice(..), IndexFormat::Uint32);
            pass.draw_indexed(0..self.solid_index_count, 0, 0..1);
        }

        // Pass 2: Z=0 build-plate ground grid & sharp CAD feature edges
        let has_grid = params.show_grid && self.grid_vertex_count > 0;
        let has_edges = params.show_edges && self.edge_vertex_count > 0;
        if has_grid || has_edges {
            pass.set_pipeline(&self.line_pipeline);
            pass.set_bind_group(0, &self.uniform_bind_group, &[]);
            if has_grid {
                pass.set_vertex_buffer(0, self.grid_vb.slice(..));
                pass.draw(0..self.grid_vertex_count, 0..1);
            }
            if has_edges {
                pass.set_vertex_buffer(0, self.edge_vb.slice(..));
                pass.draw(0..self.edge_vertex_count, 0..1);
            }
        }

        // Pass 2a: 3D colored CNC toolpath overlay (CamStock mode) & always-on-top digital caliper
        if self.cam_toolpath_vertex_count > 0 || self.caliper_vertex_count > 0 {
            let overlay_imm: [f32; 4] = [target_w as f32, target_h as f32, 0.0, 0.0];
            pass.set_pipeline(&self.caliper_pipeline);
            pass.set_bind_group(0, &self.uniform_bind_group, &[]);
            pass.set_immediates(0, bytemuck::cast_slice(&overlay_imm));
            if self.cam_toolpath_vertex_count > 0 {
                pass.set_vertex_buffer(0, self.cam_toolpath_vb.slice(..));
                pass.draw(0..self.cam_toolpath_vertex_count, 0..1);
            }
            if self.caliper_vertex_count > 0 {
                pass.set_vertex_buffer(0, self.caliper_vb.slice(..));
                pass.draw(0..self.caliper_vertex_count, 0..1);
            }
        }

        // Pass 2b: Compact screen-corner XYZ orientation triad
        if self.triad_vertex_count > 0 {
            pass.set_pipeline(&self.triad_pipeline);
            pass.set_vertex_buffer(0, self.triad_vb.slice(..));
            pass.draw(0..self.triad_vertex_count, 0..1);
        }
    }

    /// Blits the supersampled offscreen 3D texture into an open render pass at `place_rect`.
    pub fn blit_into_pass(
        &mut self,
        device: &rune_gpu::Device,
        pass: &mut rune_gpu::RenderPass<'_>,
        format: rune_gpu::TextureFormat,
        place_rect: [f32; 4],
        viewport_size: [f32; 2],
        srgb_encoded: bool,
    ) {
        if self.targets.is_none() {
            return;
        }
        // Ensure paint pipeline exists before borrowing targets immutably.
        let _ = self.paint_pipeline_for(device, format, None);
        let pipeline = &self.paint_pipelines[&format];
        let targets = self.targets.as_ref().expect("targets checked above");
        let place: [f32; 8] = [
            place_rect[0],
            place_rect[1],
            place_rect[2],
            place_rect[3],
            viewport_size[0],
            viewport_size[1],
            if srgb_encoded { 1.0 } else { 0.0 },
            0.0,
        ];
        pass.set_pipeline(pipeline);
        pass.set_bind_group(0, &targets.paint_bind_group, &[]);
        pass.set_immediates(0, bytemuck::cast_slice(&place));
        pass.draw(0..4, 0..1);
    }
}

fn ensure_buffer_cap(
    device: &rune_gpu::Device,
    buf: &mut rune_gpu::Buffer,
    label: &str,
    needed_bytes: u64,
    usage: rune_gpu::BufferUsages,
) {
    if needed_bytes <= buf.size() {
        return;
    }
    let aligned = needed_bytes.next_power_of_two().max(256);
    let aligned = (aligned + 3) & !3;
    *buf = device.create_buffer(&rune_gpu::BufferDescriptor {
        label: Some(label),
        size: aligned,
        usage,
        mapped_at_creation: false,
    });
}

/// Process-wide reusable headless GPU context so repeated CLI/test renders share one Vulkan device
/// and compiled pipelines, serialized cleanly across threads.
struct HeadlessContext {
    gpu: Gpu,
    engine: CadGpuEngine,
    next_rev: u64,
}

static HEADLESS_CTX: OnceLock<Mutex<Option<HeadlessContext>>> = OnceLock::new();

fn with_headless_ctx<R>(
    f: impl FnOnce(&mut HeadlessContext) -> Result<R, String>,
) -> Result<R, String> {
    let lock = HEADLESS_CTX.get_or_init(|| Mutex::new(None));
    let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
    if guard.is_none() {
        let gpu = Gpu::try_with_features(Gpu::instance(), None, rune_gpu::Features::IMMEDIATES)
            .map_err(|e| format!("failed to acquire headless GPU adapter/device: {e}"))?;
        let engine = CadGpuEngine::new(&gpu.device, None);
        *guard = Some(HeadlessContext {
            gpu,
            engine,
            next_rev: 1,
        });
    }
    let ctx = guard.as_mut().expect("headless context initialized");
    f(ctx)
}

/// Clones `(device, queue, adapter_name)` from the process-wide shared headless `rune_gpu`
/// context so GPU compute pipelines share the exact same Vulkan/Metal/DX12 device as the 3D CAD
/// viewport renderer without spawning a duplicate device.
pub(crate) fn shared_headless_device() -> Result<(rune_gpu::Device, rune_gpu::Queue, String), String>
{
    with_headless_ctx(|ctx| {
        let info = ctx.gpu.adapter.get_info();
        let label = format!("{} ({:?})", info.name, info.backend);
        Ok((ctx.gpu.device.clone(), ctx.gpu.queue.clone(), label))
    })
}

/// Renders `mesh` headlessly into tightly packed sRGB `RGBA8` pixels (single view or 2x2 quad sheet).
pub fn render_headless_rgba(
    mesh: &SceneMesh,
    opts: &HeadlessRenderOpts,
) -> Result<(u32, u32, Vec<u8>), String> {
    if opts.width == 0 || opts.height == 0 {
        return Err("headless render dimensions must be non-zero".into());
    }
    if opts.width > 4096 || opts.height > 4096 {
        return Err("headless render dimensions exceed 4096 px limit".into());
    }

    with_headless_ctx(|ctx| {
        let mut bounds = effective_bounds(mesh);
        if opts.mode == RenderMode::CamStock
            && let Some(cam_b) = opts
                .cam_preview
                .as_deref()
                .and_then(CamPreviewOverlay::bounds)
        {
            if bounds.is_valid() {
                bounds.include_aabb(cam_b);
            } else {
                bounds = cam_b;
            }
        }
        let section_plane = compute_section_plane(&bounds, opts.section_axis, opts.section_frac);
        let rev = ctx.next_rev;
        ctx.next_rev = ctx.next_rev.wrapping_add(1).max(1);

        let w = opts.width;
        let h = opts.height;
        let off = Offscreen::new(&ctx.gpu.device, w, h);

        if !opts.quad {
            let mut camera = OrbitCamera::from_bounds(&bounds);
            camera.set_preset(opts.preset, &bounds);
            let ss_w = w.saturating_mul(2).clamp(256, 1920);
            let ss_h = h.saturating_mul(2).clamp(256, 1280);
            let aspect = (w as f32 / h as f32).max(0.01);

            let params = DrawParams {
                mesh,
                mesh_rev: rev,
                camera,
                aspect,
                bg_color: opts.bg_color,
                grid_color: opts.grid_color,
                edge_color: opts.edge_color,
                accent_color: opts.accent_color,
                mode: opts.mode,
                explode: opts.explode,
                section_plane,
                selected_face: opts.selected_face,
                hovered_face: None,
                hidden_parts: &opts.hidden_parts,
                show_grid: true,
                show_edges: true,
                stress_values: if opts.mode.uses_scalar_field() {
                    opts.stress_values.as_deref().map(Vec::as_slice)
                } else {
                    None
                },
                stress_rev: rev,
                caliper: opts.caliper.as_ref(),
                cam_preview: opts.cam_preview.as_deref(),
                cam_preview_rev: rev,
            };

            let mut encoder = ctx.gpu.device.create_command_encoder(&Default::default());
            let queue = &ctx.gpu.queue;
            ctx.engine.encode_scene(
                &ctx.gpu.device,
                &mut encoder,
                ss_w,
                ss_h,
                &params,
                |_enc, buf, data| queue.write_buffer(buf, 0, data),
            );

            {
                let mut blit_pass = encoder.begin_render_pass(&rune_gpu::RenderPassDescriptor {
                    label: Some("parts_headless_blit"),
                    color_attachments: &[Some(rune_gpu::RenderPassColorAttachment {
                        view: &off.view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: rune_gpu::Operations {
                            load: rune_gpu::LoadOp::Clear(rune_gpu::Color {
                                r: opts.bg_color[0] as f64,
                                g: opts.bg_color[1] as f64,
                                b: opts.bg_color[2] as f64,
                                a: 1.0,
                            }),
                            store: rune_gpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                ctx.engine.blit_into_pass(
                    &ctx.gpu.device,
                    &mut blit_pass,
                    off.format(),
                    [0.0, 0.0, w as f32, h as f32],
                    [w as f32, h as f32],
                    true,
                );
            }

            off.copy(&mut encoder);
            ctx.gpu.queue.submit([encoder.finish()]);
            let rgba = off.read(&ctx.gpu.device);
            return Ok((w, h, rgba));
        }

        // 2x2 Quad Engineering Sheet: Iso (TL), Front (TR), Right (BL), Top (BR) with 2 px dividers.
        let div = if w >= 64 && h >= 64 { 2 } else { 0 };
        let left_w = (w - div) / 2;
        let right_w = w - div - left_w;
        let top_h = (h - div) / 2;
        let bot_h = h - div - top_h;

        let is_light = is_light_bg(opts.bg_color);
        let divider_color = if is_light {
            rune_gpu::Color {
                r: (opts.bg_color[0] * 0.72) as f64,
                g: (opts.bg_color[1] * 0.72) as f64,
                b: (opts.bg_color[2] * 0.74) as f64,
                a: 1.0,
            }
        } else {
            rune_gpu::Color {
                r: (opts.bg_color[0] + 0.14).min(1.0) as f64,
                g: (opts.bg_color[1] + 0.15).min(1.0) as f64,
                b: (opts.bg_color[2] + 0.18).min(1.0) as f64,
                a: 1.0,
            }
        };

        let quadrants = [
            (ViewPreset::Iso, [0, 0, left_w, top_h]),
            (ViewPreset::Front, [left_w + div, 0, right_w, top_h]),
            (ViewPreset::Right, [0, top_h + div, left_w, bot_h]),
            (ViewPreset::Top, [left_w + div, top_h + div, right_w, bot_h]),
        ];

        for (qi, (preset, [qx, qy, qw, qh])) in quadrants.into_iter().enumerate() {
            if qw == 0 || qh == 0 {
                continue;
            }
            let mut camera = OrbitCamera::from_bounds(&bounds);
            camera.set_preset(preset, &bounds);
            let ss_w = qw.saturating_mul(2).clamp(256, 1280);
            let ss_h = qh.saturating_mul(2).clamp(256, 960);
            let aspect = (qw as f32 / qh as f32).max(0.01);

            let params = DrawParams {
                mesh,
                mesh_rev: rev,
                camera,
                aspect,
                bg_color: opts.bg_color,
                grid_color: opts.grid_color,
                edge_color: opts.edge_color,
                accent_color: opts.accent_color,
                mode: opts.mode,
                explode: opts.explode,
                section_plane,
                selected_face: opts.selected_face,
                hovered_face: None,
                hidden_parts: &opts.hidden_parts,
                show_grid: true,
                show_edges: true,
                stress_values: if opts.mode.uses_scalar_field() {
                    opts.stress_values.as_deref().map(Vec::as_slice)
                } else {
                    None
                },
                stress_rev: rev,
                caliper: opts.caliper.as_ref(),
                cam_preview: opts.cam_preview.as_deref(),
                cam_preview_rev: rev,
            };

            let mut encoder = ctx.gpu.device.create_command_encoder(&Default::default());
            let queue = &ctx.gpu.queue;
            ctx.engine.encode_scene(
                &ctx.gpu.device,
                &mut encoder,
                ss_w,
                ss_h,
                &params,
                |_enc, buf, data| queue.write_buffer(buf, 0, data),
            );

            let load = if qi == 0 {
                rune_gpu::LoadOp::Clear(divider_color)
            } else {
                rune_gpu::LoadOp::Load
            };

            {
                let mut blit_pass = encoder.begin_render_pass(&rune_gpu::RenderPassDescriptor {
                    label: Some("parts_headless_quad_blit"),
                    color_attachments: &[Some(rune_gpu::RenderPassColorAttachment {
                        view: &off.view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: rune_gpu::Operations {
                            load,
                            store: rune_gpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                ctx.engine.blit_into_pass(
                    &ctx.gpu.device,
                    &mut blit_pass,
                    off.format(),
                    [qx as f32, qy as f32, qw as f32, qh as f32],
                    [w as f32, h as f32],
                    true,
                );
            }

            if qi == quadrants.len() - 1 {
                off.copy(&mut encoder);
            }
            ctx.gpu.queue.submit([encoder.finish()]);
        }

        let rgba = off.read(&ctx.gpu.device);
        Ok((w, h, rgba))
    })
}
