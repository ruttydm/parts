#![forbid(unsafe_code)]

//! Screening models. Geometry uses millimetres. Loads, fields and time use SI units.
//! Explicit CPU entry points are deterministic. GPU variants dispatch on the shared renderer.

pub mod acoustics_rf;
pub mod fsi_aero;
pub mod optics;

pub use acoustics_rf::*;
pub use fsi_aero::*;
pub use optics::*;

use parts_geom::{SceneMesh, Vec3};

pub type RaySegment = ([f32; 3], [f32; 3], [f32; 3]);

fn face_path(mesh: &SceneMesh, id: u32) -> String {
    mesh.face_by_id(id)
        .map(|f| f.path.clone())
        .unwrap_or_else(|| format!("#REF! face {id}"))
}

// MeshBvh assumes complete triangles with valid indices. Reject corrupt inputs before
// traversal so a bad import cannot look like empty space or panic in the solver.
fn validate_mesh(mesh: &SceneMesh) -> Result<(), String> {
    if !mesh.indices.len().is_multiple_of(3)
        || mesh
            .indices
            .iter()
            .any(|&i| i as usize >= mesh.vertices.len())
        || mesh
            .vertices
            .iter()
            .any(|v| v.pos.iter().any(|p| !p.is_finite()))
    {
        return Err("#SOLID! invalid mesh triangle or position".into());
    }
    Ok(())
}

fn validate_axis(origin: Vec3, axis: Vec3) -> Result<(), String> {
    if origin.to_array().iter().all(|v| v.is_finite())
        && axis.len().is_finite()
        && axis.len() > 1e-6
    {
        Ok(())
    } else {
        Err("invalid origin or direction".into())
    }
}

// Equal solid angle spiral quadrature over a spherical cap.
fn direction(axis: Vec3, min_cos: f32, i: u32, n: u32) -> Vec3 {
    let w = axis.normalize();
    let u = w
        .cross(if w.z.abs() < 0.9 { Vec3::Z } else { Vec3::X })
        .normalize();
    let v = w.cross(u);
    let z = 1.0 - (1.0 - min_cos) * (i as f32 + 0.5) / n as f32;
    let r = (1.0 - z * z).max(0.0).sqrt();
    let (s, c) = (i as f32 * 2.399_963_1).sin_cos();
    w.scale(z).add(u.scale(r * c)).add(v.scale(r * s))
}

type Cell = [f32; 4];

/// Both kernels ping-pong vec4 state and share immutable coefficients and a result buffer.
/// Each dispatch is a separate pass so all face velocities are visible at the next time step.
fn dispatch(
    shader: &'static str,
    initial: &[Cell],
    coefficients: &[Cell],
    result: &mut [Cell],
    steps: usize,
) -> Result<(), String> {
    use rune_gpu::*;
    let (device, queue, _) = crate::engine::shared_headless_device()?;
    if device.limits().max_storage_buffers_per_shader_stage < 4
        || device.limits().max_compute_invocations_per_workgroup < 64
    {
        return Err("insufficient compute limits".into());
    }
    rune::gpu::register_wgsl_compiler();
    let layout = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
        label: Some("physics_v2"),
        entries: &[0, 1, 2, 3].map(|binding| BindGroupLayoutEntry {
            binding,
            visibility: ShaderStages::COMPUTE,
            ty: BindingType::Buffer {
                ty: BufferBindingType::Storage {
                    read_only: binding % 2 == 0,
                },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }),
    });
    let pipeline_layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
        label: None,
        bind_group_layouts: &[Some(&layout)],
        immediate_size: 0,
    });
    let module = device.create_shader_module(ShaderModuleDescriptor {
        label: Some("physics_v2"),
        source: ShaderSource::Wgsl(shader.into()),
    });
    let pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
        label: None,
        layout: Some(&pipeline_layout),
        module: &module,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let upload = |cells: &[Cell]| {
        let buf = device.create_buffer(&BufferDescriptor {
            label: None,
            size: std::mem::size_of_val(cells) as u64,
            usage: BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        queue.write_buffer(&buf, 0, bytemuck::cast_slice(cells));
        buf
    };
    let (a, b, coeff, out) = (
        upload(initial),
        upload(initial),
        upload(coefficients),
        upload(result),
    );
    let group = |src: &Buffer, dst: &Buffer| {
        device.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &layout,
            entries: &[0, 1, 2, 3].map(|binding| BindGroupEntry {
                binding,
                resource: [src, dst, &coeff, &out][binding as usize].as_entire_binding(),
            }),
        })
    };
    let groups = [group(&a, &b), group(&b, &a)];
    let size = std::mem::size_of_val(result) as u64;
    let read = device.create_buffer(&BufferDescriptor {
        label: None,
        size,
        usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut enc = device.create_command_encoder(&Default::default());
    for i in 0..steps {
        let mut pass = enc.begin_compute_pass(&ComputePassDescriptor {
            label: None,
            timestamp_writes: None,
        });
        pass.set_pipeline(&pipeline);
        pass.set_bind_group(0, &groups[i % 2], &[]);
        pass.dispatch_workgroups((initial.len() as u32).div_ceil(64), 1, 1);
    }
    enc.copy_buffer_to_buffer(&out, 0, &read, 0, size);
    queue.submit([enc.finish()]);
    read.slice(..).map_async(MapMode::Read, |_| {});
    health::poll(&device, PollType::wait_indefinitely()).map_err(|e| format!("{e:?}"))?;
    {
        let bytes = read
            .slice(..)
            .get_mapped_range()
            .map_err(|e| e.to_string())?;
        bytemuck::cast_slice_mut(result).copy_from_slice(&bytes);
    }
    read.unmap();
    Ok(())
}
