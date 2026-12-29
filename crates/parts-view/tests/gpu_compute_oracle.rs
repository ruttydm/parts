#![forbid(unsafe_code)]

use std::collections::HashSet;
use std::sync::Arc;

use parts_geom::{Aabb, DiffTag, EdgeSegment, PartInstance, PartKind, SceneMesh, Vec3, Vertex};
use parts_view::{
    ComputeBackend, GpuPhysicsCompute, HeadlessRenderOpts, LbmGpuConfig, RenderMode,
    THERMAL_MASK_AIR, THERMAL_MASK_FIXED_TEMP, THERMAL_MASK_SOLID, ThermalGpuConfig, ViewPreset,
    ViewportState, render_mesh_png, render_mesh_rgba, run_lbm_d3q19_cpu, run_thermal_jacobi_cpu,
};

fn cell_idx(nx: u32, ny: u32, x: u32, y: u32, z: u32) -> usize {
    ((z * ny + y) * nx + x) as usize
}

#[test]
fn gpu_compute_initializes_real_wgpu_pipeline_or_clean_fallback() {
    let gpu = GpuPhysicsCompute::new();
    eprintln!(
        "GpuPhysicsCompute initialized: backend={:?}, adapter={}",
        gpu.backend(),
        gpu.adapter_name()
    );
    // On hosts with Vulkan/Lavapipe/Metal/DX12, real wgpu compute pipelines must initialize.
    // If no adapter exists at all, CpuFallback is reported cleanly without panicking.
    assert!(
        matches!(
            gpu.backend(),
            ComputeBackend::WgpuGpu | ComputeBackend::CpuFallback
        ),
        "unexpected compute backend"
    );
    assert!(!gpu.adapter_name().is_empty());

    let cpu = GpuPhysicsCompute::cpu_only();
    assert_eq!(cpu.backend(), ComputeBackend::CpuFallback);
}

#[test]
fn lbm_d3q19_poiseuille_channel_gpu_vs_cpu_parity_and_parabolic_profile() {
    let engine = GpuPhysicsCompute::new();

    // 1. True 3D square duct Poiseuille flow (nx=32, ny=12, nz=12, no-slip walls on Y/Z boundaries).
    let (nx, ny, nz) = (32u32, 12u32, 12u32);
    let n_cells = (nx * ny * nz) as usize;
    let cfg = LbmGpuConfig {
        nx,
        ny,
        nz,
        dx_mm: 1.0,
        u_inlet_lat: 0.05,
        tau: 0.8,
        steps: 640,
        solid_mask: vec![0u32; n_cells],
    };

    let gpu_res = engine
        .run_lbm_d3q19(&cfg)
        .expect("3D Poiseuille GPU LBM run succeeds");
    let cpu_res = run_lbm_d3q19_cpu(&cfg).expect("3D Poiseuille CPU LBM run succeeds");

    assert_eq!(gpu_res.backend, engine.backend());
    assert_eq!(cpu_res.backend, ComputeBackend::CpuFallback);
    assert_eq!(gpu_res.speed_mps.len(), n_cells);
    assert_eq!(gpu_res.velocity_xyz.len(), n_cells);
    assert_eq!(gpu_res.pressure_pa.len(), n_cells);

    // GPU vs CPU parity < 1e-4 across every voxel and summary metric.
    let mut max_spd_diff = 0.0f32;
    let mut max_vel_diff = 0.0f32;
    let mut max_p_diff = 0.0f32;
    let spd_norm = cpu_res.max_speed_mps.max(1e-6);
    let p_norm = cpu_res.pressure_drop_pa.abs().max(1e-6);

    for i in 0..n_cells {
        max_spd_diff = max_spd_diff.max((gpu_res.speed_mps[i] - cpu_res.speed_mps[i]).abs());
        for c in 0..3 {
            max_vel_diff =
                max_vel_diff.max((gpu_res.velocity_xyz[i][c] - cpu_res.velocity_xyz[i][c]).abs());
        }
        max_p_diff = max_p_diff.max((gpu_res.pressure_pa[i] - cpu_res.pressure_pa[i]).abs());
    }
    let rel_spd_err = max_spd_diff / spd_norm;
    let rel_vel_err = max_vel_diff / spd_norm;
    let rel_p_err = max_p_diff / p_norm;
    let rel_dp_err = (gpu_res.pressure_drop_pa - cpu_res.pressure_drop_pa).abs() / p_norm;
    eprintln!(
        "3D Poiseuille LBM [{:?}]: max_speed={:.5} m/s, dp={:.6} Pa, mass_err={:.6}, rel_vel_err={:.2e}, rel_p_err={:.2e}",
        gpu_res.backend,
        gpu_res.max_speed_mps,
        gpu_res.pressure_drop_pa,
        gpu_res.mass_conservation_err,
        rel_vel_err,
        rel_p_err
    );
    assert!(
        rel_spd_err < 1e-4 && rel_vel_err < 1e-4,
        "GPU vs CPU velocity parity failed: rel_spd_err={rel_spd_err:.3e}, rel_vel_err={rel_vel_err:.3e}"
    );
    assert!(
        rel_p_err < 1e-4 && rel_dp_err < 1e-4,
        "GPU vs CPU pressure parity failed: rel_p_err={rel_p_err:.3e}, rel_dp_err={rel_dp_err:.3e}"
    );

    // Physical checks at mid-channel plane (x = nx / 2):
    let x_mid = nx / 2;
    let z_mid = nz / 2;
    let u_center = gpu_res.velocity_xyz[cell_idx(nx, ny, x_mid, ny / 2, z_mid)][0];
    let u_wall_lo = gpu_res.velocity_xyz[cell_idx(nx, ny, x_mid, 0, z_mid)][0];
    let u_wall_hi = gpu_res.velocity_xyz[cell_idx(nx, ny, x_mid, ny - 1, z_mid)][0];

    let mut mean_mid = 0.0f32;
    for z in 0..nz {
        for y in 0..ny {
            mean_mid += gpu_res.velocity_xyz[cell_idx(nx, ny, x_mid, y, z)][0];
        }
    }
    mean_mid /= (ny * nz) as f32;

    let center_wall_ratio = u_center / u_wall_lo.max(1e-9);
    let center_mean_ratio = u_center / mean_mid.max(1e-9);
    eprintln!(
        "3D Poiseuille profile: u_center={u_center:.5}, u_wall_lo={u_wall_lo:.5}, u_wall_hi={u_wall_hi:.5}, center/wall={center_wall_ratio:.3}, center/mean={center_mean_ratio:.3}"
    );
    assert!(
        center_wall_ratio > 2.5,
        "expected parabolic laminar center-to-wall ratio > 2.5, got {center_wall_ratio:.3}"
    );
    assert!(
        (u_wall_lo - u_wall_hi).abs() / u_center.max(1e-6) < 1e-3,
        "parabolic duct profile must be symmetric across Y walls: lo={u_wall_lo}, hi={u_wall_hi}"
    );
    // Analytical 3D square duct Hagen-Poiseuille ratio u_max / u_mean ~= 2.096 (discrete 12x12 ~ 1.85..2.20).
    assert!(
        (1.75..=2.25).contains(&center_mean_ratio),
        "expected 3D square-duct Poiseuille center/mean near ~2.0, got {center_mean_ratio:.3}"
    );
    assert!(
        gpu_res.pressure_drop_pa > 0.0,
        "Poiseuille duct flow must have strictly positive pressure drop, got {}",
        gpu_res.pressure_drop_pa
    );
    assert!(
        gpu_res.mass_conservation_err < 0.02,
        "mass conservation error must stay < 2%, got {}",
        gpu_res.mass_conservation_err
    );

    // 2. Quasi-2D planar Poiseuille channel (nz = 1 -> periodic Z) matching u_max / u_mean ~= 1.5.
    let cfg_2d = LbmGpuConfig {
        nx: 32,
        ny: 13,
        nz: 1,
        dx_mm: 1.0,
        u_inlet_lat: 0.05,
        tau: 0.8,
        steps: 360,
        solid_mask: vec![0u32; 32 * 13],
    };
    let gpu_2d = engine.run_lbm_d3q19(&cfg_2d).expect("2D Poiseuille GPU ok");
    let cpu_2d = run_lbm_d3q19_cpu(&cfg_2d).expect("2D Poiseuille CPU ok");
    let max_2d_err = gpu_2d
        .speed_mps
        .iter()
        .zip(&cpu_2d.speed_mps)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f32, f32::max)
        / cpu_2d.max_speed_mps.max(1e-6);
    assert!(
        max_2d_err < 1e-4,
        "2D slice GPU/CPU parity err={max_2d_err:.3e}"
    );

    let x_m = 16u32;
    let u_c2d = gpu_2d.velocity_xyz[cell_idx(32, 13, x_m, 6, 0)][0];
    let mean_2d: f32 = (0..13)
        .map(|y| gpu_2d.velocity_xyz[cell_idx(32, 13, x_m, y, 0)][0])
        .sum::<f32>()
        / 13.0;
    let ratio_2d = u_c2d / mean_2d;
    eprintln!("2D Planar Poiseuille u_center/u_mean = {ratio_2d:.4} (theory = 1.500)");
    assert!(
        (ratio_2d - 1.50).abs() < 0.08,
        "2D planar Poiseuille center/mean should be near 1.5, got {ratio_2d:.4}"
    );
}

#[test]
fn lbm_d3q19_obstacle_wake_recirculation_and_parity() {
    let engine = GpuPhysicsCompute::new();
    let (nx, ny, nz) = (40u32, 16u32, 8u32);
    let n_cells = (nx * ny * nz) as usize;

    // Place a vertical square-cylinder bluff obstacle spanning Z at x in 10..14, y in 6..10.
    let mut mask = vec![0u32; n_cells];
    for z in 0..nz {
        for y in 6..10 {
            for x in 10..14 {
                mask[cell_idx(nx, ny, x, y, z)] = 1;
            }
        }
    }

    let cfg = LbmGpuConfig {
        nx,
        ny,
        nz,
        dx_mm: 1.0,
        u_inlet_lat: 0.08,
        tau: 0.56,
        steps: 360,
        solid_mask: mask.clone(),
    };
    let gpu_res = engine
        .run_lbm_d3q19(&cfg)
        .expect("obstacle wake GPU LBM succeeds");
    let cpu_res = run_lbm_d3q19_cpu(&cfg).expect("obstacle wake CPU LBM succeeds");

    // 1. GPU vs CPU parity < 1e-4 across every cell.
    let spd_norm = cpu_res.max_speed_mps.max(1e-6);
    let mut max_vel_err = 0.0f32;
    for i in 0..n_cells {
        for c in 0..3 {
            max_vel_err =
                max_vel_err.max((gpu_res.velocity_xyz[i][c] - cpu_res.velocity_xyz[i][c]).abs());
        }
    }
    let rel_err = max_vel_err / spd_norm;
    assert!(
        rel_err < 1e-4,
        "obstacle LBM GPU vs CPU relative error {rel_err:.3e} exceeds 1e-4"
    );

    // 2. Solid obstacle cells must remain strictly zero velocity.
    for (i, &m) in mask.iter().enumerate() {
        if m != 0 {
            assert_eq!(gpu_res.speed_mps[i], 0.0);
        }
    }

    // 3. Venturi acceleration around obstacle flanks & recirculation (ux < 0) in lee wake.
    let z_mid = nz / 2;
    let u_inlet_phys = gpu_res.velocity_xyz[cell_idx(nx, ny, 0, ny / 2, z_mid)][0];
    let u_flank = gpu_res.velocity_xyz[cell_idx(nx, ny, 12, 3, z_mid)][0];
    let mut min_wake_ux = f32::INFINITY;
    for x in 14..22 {
        for y in 6..10 {
            let ux = gpu_res.velocity_xyz[cell_idx(nx, ny, x, y, z_mid)][0];
            if ux < min_wake_ux {
                min_wake_ux = ux;
            }
        }
    }
    eprintln!(
        "Obstacle wake LBM [{:?}]: u_inlet={u_inlet_phys:.4}, u_flank={u_flank:.4}, min_wake_ux={min_wake_ux:.4}, dp={:.5} Pa, rel_err={rel_err:.2e}",
        gpu_res.backend, gpu_res.pressure_drop_pa
    );
    assert!(
        u_flank > u_inlet_phys * 1.25,
        "expected Venturi flank acceleration around obstacle: u_flank={u_flank}, u_inlet={u_inlet_phys}"
    );
    assert!(
        min_wake_ux < 0.0,
        "expected negative streamwise recirculation velocity (ux < 0) in wake behind bluff obstacle, got {min_wake_ux:.6}"
    );
    assert!(
        gpu_res.pressure_drop_pa > 0.0,
        "expected positive pressure drop across obstacle channel"
    );
}

#[test]
fn thermal_jacobi_1d_3d_analytical_slab_and_gpu_vs_cpu_parity() {
    let engine = GpuPhysicsCompute::new();
    let (nx, ny, nz) = (17u32, 4u32, 4u32);
    let n_cells = (nx * ny * nz) as usize;
    let t0 = 25.0f32;
    let t1 = 105.0f32;

    let mut conductivity = vec![50.0f32; n_cells];
    let mut heat_src = vec![0.0f32; n_cells];
    let h_conv = vec![0.0f32; n_cells]; // insulated lateral faces
    let mut solid_mask = vec![THERMAL_MASK_SOLID; n_cells];

    for z in 0..nz {
        for y in 0..ny {
            let i0 = cell_idx(nx, ny, 0, y, z);
            solid_mask[i0] = THERMAL_MASK_FIXED_TEMP;
            heat_src[i0] = t0;
            conductivity[i0] = 50.0;

            let i1 = cell_idx(nx, ny, nx - 1, y, z);
            solid_mask[i1] = THERMAL_MASK_FIXED_TEMP;
            heat_src[i1] = t1;
            conductivity[i1] = 50.0;
        }
    }

    let cfg = ThermalGpuConfig {
        nx,
        ny,
        nz,
        dx_mm: 2.0,
        ambient_c: 20.0,
        steps: 800,
        conductivity,
        heat_src,
        h_conv,
        solid_mask,
    };

    let gpu_res = engine
        .run_thermal_jacobi(&cfg)
        .expect("thermal slab GPU run succeeds");
    let cpu_res = run_thermal_jacobi_cpu(&cfg).expect("thermal slab CPU run succeeds");

    assert_eq!(gpu_res.backend, engine.backend());
    assert_eq!(cpu_res.backend, ComputeBackend::CpuFallback);
    assert_eq!(gpu_res.temp_c.len(), n_cells);

    // 1. GPU vs CPU parity < 1e-4.
    let mut max_gpu_cpu_diff = 0.0f32;
    for i in 0..n_cells {
        max_gpu_cpu_diff = max_gpu_cpu_diff.max((gpu_res.temp_c[i] - cpu_res.temp_c[i]).abs());
    }
    let rel_gpu_cpu = max_gpu_cpu_diff / (t1 - t0);
    assert!(
        rel_gpu_cpu < 1e-4 && max_gpu_cpu_diff < 1e-4,
        "Thermal slab GPU vs CPU mismatch: abs={max_gpu_cpu_diff:.3e}, rel={rel_gpu_cpu:.3e}"
    );

    // 2. Analytical linear conduction profile T(x) = T0 + (T1 - T0) * (x / L) error < 0.5%.
    let mut max_rel_analytical_err = 0.0f32;
    let span = t1 - t0;
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                let frac = x as f32 / (nx - 1) as f32;
                let exact = t0 + span * frac;
                let got = gpu_res.temp_c[cell_idx(nx, ny, x, y, z)];
                let rel = (got - exact).abs() / span;
                if rel > max_rel_analytical_err {
                    max_rel_analytical_err = rel;
                }
            }
        }
    }
    eprintln!(
        "3D Thermal Slab [{:?}]: min={:.3} C, max={:.3} C, residual={:.3e} C, max_analytical_err={:.4}%, gpu_cpu_diff={:.2e}",
        gpu_res.backend,
        gpu_res.min_temp_c,
        gpu_res.max_temp_c,
        gpu_res.residual,
        max_rel_analytical_err * 100.0,
        max_gpu_cpu_diff
    );
    assert!(
        max_rel_analytical_err < 0.005,
        "1D/3D analytical thermal slab error {:.4}% exceeds 0.5%",
        max_rel_analytical_err * 100.0
    );
    assert!(
        (gpu_res.min_temp_c - t0).abs() < 1e-3 && (gpu_res.max_temp_c - t1).abs() < 1e-3,
        "expected min/max temps ({t0}, {t1}), got ({}, {})",
        gpu_res.min_temp_c,
        gpu_res.max_temp_c
    );
    assert!(
        gpu_res.residual < 1e-2,
        "expected converged residual < 1e-2 C, got {}",
        gpu_res.residual
    );
}

#[test]
fn thermal_jacobi_pcb_soc_convection_energy_balance_and_parity() {
    let engine = GpuPhysicsCompute::new();
    // 10x10x8 voxel domain with a 6x6x4 solid composite PCB/heatsink block surrounded by air,
    // heated by a central 2x2x2 SoC volumetric heat source dissipating 2.0 W total under
    // forced-air cooling (h = 150 W/(m^2*K)).
    let (nx, ny, nz) = (10u32, 10u32, 8u32);
    let n_cells = (nx * ny * nz) as usize;
    let dx_mm = 2.0f32;
    let dx_m = dx_mm * 1e-3;
    let ambient_c = 22.0f32;
    let h_val = 150.0f32; // W/(m^2*K) forced airflow cooling
    let total_watts = 2.0f32;
    let soc_cells = 8.0f32; // 2x2x2 core
    let q_soc = total_watts / (soc_cells * dx_m * dx_m * dx_m);

    let mut conductivity = vec![0.0f32; n_cells];
    let mut heat_src = vec![0.0f32; n_cells];
    let mut h_conv = vec![0.0f32; n_cells];
    let mut solid_mask = vec![THERMAL_MASK_AIR; n_cells];

    for z in 2..6 {
        for y in 2..8 {
            for x in 2..8 {
                let i = cell_idx(nx, ny, x, y, z);
                solid_mask[i] = THERMAL_MASK_SOLID;
                h_conv[i] = h_val;
                let is_soc = (4..6).contains(&x) && (4..6).contains(&y) && (3..5).contains(&z);
                conductivity[i] = if is_soc { 15.0 } else { 5.0 };
                if is_soc {
                    heat_src[i] = q_soc;
                }
            }
        }
    }

    let cfg = ThermalGpuConfig {
        nx,
        ny,
        nz,
        dx_mm,
        ambient_c,
        steps: 1200,
        conductivity,
        heat_src,
        h_conv,
        solid_mask: solid_mask.clone(),
    };

    let gpu_res = engine
        .run_thermal_jacobi(&cfg)
        .expect("PCB SoC thermal GPU run succeeds");
    let cpu_res = run_thermal_jacobi_cpu(&cfg).expect("PCB SoC thermal CPU run succeeds");

    // 1. GPU vs CPU parity < 1e-4.
    let max_diff = gpu_res
        .temp_c
        .iter()
        .zip(&cpu_res.temp_c)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f32, f32::max);
    let rise = (gpu_res.max_temp_c - ambient_c).max(1.0);
    assert!(
        max_diff / rise < 1e-4,
        "PCB SoC GPU vs CPU mismatch: abs={max_diff:.3e}, rel={:.3e}",
        max_diff / rise
    );

    // 2. Global FVM convective energy conservation: sum(h * A_face * (T_surf - T_amb)) == P_soc.
    let mut conv_watts = 0.0f64;
    let face_area = (dx_m as f64) * (dx_m as f64);
    for z in 2..6 {
        for y in 2..8 {
            for x in 2..8 {
                let i = cell_idx(nx, ny, x, y, z);
                let mut exposed = 0u32;
                for (nx_i, ny_i, nz_i) in [
                    (x - 1, y, z),
                    (x + 1, y, z),
                    (x, y - 1, z),
                    (x, y + 1, z),
                    (x, y, z - 1),
                    (x, y, z + 1),
                ] {
                    if solid_mask[cell_idx(nx, ny, nx_i, ny_i, nz_i)] == THERMAL_MASK_AIR {
                        exposed += 1;
                    }
                }
                if exposed > 0 {
                    let dt = (gpu_res.temp_c[i] - ambient_c) as f64;
                    conv_watts += (exposed as f64) * (h_val as f64) * face_area * dt;
                }
            }
        }
    }
    let energy_err = ((conv_watts - total_watts as f64).abs() / total_watts as f64) as f32;
    eprintln!(
        "PCB SoC Thermal [{:?}]: T_min={:.2} C, T_max={:.2} C, conv_out={conv_watts:.4} W / {total_watts:.4} W (err={:.3}%), residual={:.3e}",
        gpu_res.backend,
        gpu_res.min_temp_c,
        gpu_res.max_temp_c,
        energy_err * 100.0,
        gpu_res.residual
    );
    assert!(
        gpu_res.max_temp_c > gpu_res.min_temp_c && gpu_res.min_temp_c > ambient_c,
        "heated PCB solid must exceed ambient with a spatial gradient"
    );
    assert!(
        energy_err < 0.01,
        "global FVM energy conservation error {:.3}% exceeds 1%",
        energy_err * 100.0
    );
}

fn build_five_panel_scalar_mesh() -> (SceneMesh, Arc<Vec<f32>>) {
    let mut mesh = SceneMesh {
        name: "multiphysics_colormap_panels".into(),
        bounds: Aabb::EMPTY,
        watertight: true,
        ..Default::default()
    };

    // Five side-by-side front-facing panels spanning t = 0.0, 0.25, 0.50, 0.75, 1.0.
    let panels = [
        (-52.0f32, -34.0f32, 1u32, 0.00f32),
        (-30.0f32, -12.0f32, 2u32, 0.25f32),
        (-8.0f32, 10.0f32, 3u32, 0.50f32),
        (14.0f32, 32.0f32, 4u32, 0.75f32),
        (36.0f32, 54.0f32, 5u32, 1.00f32),
    ];

    let mut scalars = Vec::with_capacity(panels.len() * 4);
    for (x0, x1, face_id, scalar_val) in panels {
        let base = mesh.vertices.len() as u32;
        let corners = [
            [x0, -8.0, 4.0],
            [x1, -8.0, 4.0],
            [x1, -8.0, 36.0],
            [x0, -8.0, 36.0],
        ];
        for pos in corners {
            mesh.bounds.include_point(Vec3::from_array(pos));
            mesh.vertices.push(Vertex {
                pos,
                normal: [0.0, -1.0, 0.0],
                color: [0.55, 0.55, 0.55],
                face_id,
                part_id: 1,
                overhang_deg: 0.0,
                diff_tag: DiffTag::Unchanged.as_f32(),
            });
            scalars.push(scalar_val);
        }
        mesh.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        for i in 0..4 {
            mesh.edges.push(EdgeSegment {
                a: corners[i],
                b: corners[(i + 1) % 4],
                part_id: 1,
                face_id,
            });
        }
    }

    mesh.parts.push(PartInstance {
        part_id: 1,
        name: "field_panels".into(),
        label: "Field Panels".into(),
        material: "PETG".into(),
        kind: PartKind::Printed,
        color: [0.55, 0.55, 0.55],
        explode_dir: Vec3::ZERO,
        mass_g: 15.0,
        volume_mm3: 7500.0,
        bounds: mesh.bounds,
        watertight: true,
        visible: true,
    });

    (mesh, Arc::new(scalars))
}

fn distinct_luma_count(rgba: &[u8]) -> usize {
    let mut lumas = HashSet::new();
    for px in rgba.as_chunks::<4>().0 {
        let y = ((px[0] as u32 * 54 + px[1] as u32 * 183 + px[2] as u32 * 19) >> 8) as u8;
        lumas.insert(y);
    }
    lumas.len()
}

fn mean_abs_rgb_diff(a: &[u8], b: &[u8]) -> f32 {
    assert_eq!(a.len(), b.len());
    let mut sum = 0u64;
    let mut count = 0u64;
    for (pa, pb) in a.as_chunks::<4>().0.iter().zip(b.as_chunks::<4>().0) {
        sum += (pa[0] as i32 - pb[0] as i32).unsigned_abs() as u64;
        sum += (pa[1] as i32 - pb[1] as i32).unsigned_abs() as u64;
        sum += (pa[2] as i32 - pb[2] as i32).unsigned_abs() as u64;
        count += 3;
    }
    sum as f32 / count.max(1) as f32
}

#[test]
fn headless_multiphysics_colormaps_thermal_flow_modal_pngs() {
    let (mesh, scalars) = build_five_panel_scalar_mesh();

    let render_mode = |mode: RenderMode, bg: [f32; 4]| {
        let opts = HeadlessRenderOpts {
            width: 440,
            height: 240,
            quad: false,
            preset: ViewPreset::Front,
            mode,
            bg_color: bg,
            ..Default::default()
        }
        .with_scalar_field(Arc::clone(&scalars));
        let (w, h, rgba) = render_mesh_rgba(&mesh, &opts).expect("rgba render ok");
        let png = render_mesh_png(&mesh, &opts).expect("png encode ok");
        assert!(png.len() > 256);
        assert_eq!(&png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(
            distinct_luma_count(&rgba) > 18,
            "{mode:?} render should not be blank"
        );
        (w, h, rgba, png)
    };

    for (theme, bg) in [
        ("dark", [0.10, 0.11, 0.13, 1.0]),
        ("light", [0.93, 0.94, 0.96, 1.0]),
    ] {
        let (w, h, thermal_rgba, _) = render_mode(RenderMode::Thermal, bg);
        let (_, _, flow_rgba, _) = render_mode(RenderMode::FlowVelocity, bg);
        let (_, _, modal_rgba, _) = render_mode(RenderMode::ModalMode, bg);

        // Verify all three modes produce clearly distinct rendered images (both overall mean
        // RGB difference and count of pixels differing strongly across the panel region).
        let d_tf = mean_abs_rgb_diff(&thermal_rgba, &flow_rgba);
        let d_tm = mean_abs_rgb_diff(&thermal_rgba, &modal_rgba);
        let d_fm = mean_abs_rgb_diff(&flow_rgba, &modal_rgba);
        let count_diff_px = |a: &[u8], b: &[u8]| -> usize {
            a.as_chunks::<4>()
                .0
                .iter()
                .zip(b.as_chunks::<4>().0)
                .filter(|(pa, pb)| {
                    (pa[0] as i32 - pb[0] as i32).abs()
                        + (pa[1] as i32 - pb[1] as i32).abs()
                        + (pa[2] as i32 - pb[2] as i32).abs()
                        > 45
                })
                .count()
        };
        let n_tf = count_diff_px(&thermal_rgba, &flow_rgba);
        let n_tm = count_diff_px(&thermal_rgba, &modal_rgba);
        let n_fm = count_diff_px(&flow_rgba, &modal_rgba);
        eprintln!(
            "Multi-physics colormap diff [{theme}]: mean_rgb=({d_tf:.2}, {d_tm:.2}, {d_fm:.2}), diff_px=({n_tf}, {n_tm}, {n_fm})"
        );
        assert!(
            d_tf > 3.5 && d_tm > 3.5 && d_fm > 3.5 && n_tf > 4000 && n_tm > 4000 && n_fm > 4000,
            "[{theme}] expected Thermal, FlowVelocity, and ModalMode images to be clearly distinct"
        );

        let y_lo = h / 4;
        let y_hi = (h * 3) / 4;

        // 1. RenderMode::Thermal (Inferno: deep indigo -> purple/crimson -> orange -> incandescent yellow).
        let mut thermal_indigo = 0usize;
        let mut thermal_warm_orange = 0usize;
        let mut thermal_yellow = 0usize;
        for y in y_lo..y_hi {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let (r, g, b) = (thermal_rgba[i], thermal_rgba[i + 1], thermal_rgba[i + 2]);
                if b > r.saturating_add(12) && b > g.saturating_add(18) && r < 95 && b < 160 {
                    thermal_indigo += 1;
                } else if r > 170
                    && g > 85
                    && g < 200
                    && r > g.saturating_add(30)
                    && g > b.saturating_add(15)
                {
                    thermal_warm_orange += 1;
                } else if r > 200 && g > 200 && r > b.saturating_add(30) && g > b.saturating_add(30)
                {
                    thermal_yellow += 1;
                }
            }
        }
        assert!(
            thermal_indigo > 250 && thermal_warm_orange > 250 && thermal_yellow > 250,
            "[{theme}] Thermal Inferno colormap missing stops: indigo={thermal_indigo}, orange={thermal_warm_orange}, yellow={thermal_yellow}"
        );

        // 2. RenderMode::FlowVelocity (Cobalt -> Cyan -> Mint -> White).
        let mut flow_cobalt = 0usize;
        let mut flow_cyan_mint = 0usize;
        let mut flow_white = 0usize;
        for y in y_lo..y_hi {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let (r, g, b) = (flow_rgba[i], flow_rgba[i + 1], flow_rgba[i + 2]);
                if b > r.saturating_add(70) && b > g.saturating_add(40) && b > 120 {
                    flow_cobalt += 1;
                } else if g > r.saturating_add(45) && b > r.saturating_add(45) && g > 140 && b > 150
                {
                    flow_cyan_mint += 1;
                } else if x > (w * 2) / 3 && r > 205 && g > 205 && b > 205 {
                    flow_white += 1;
                }
            }
        }
        assert!(
            flow_cobalt > 250 && flow_cyan_mint > 500 && flow_white > 250,
            "[{theme}] FlowVelocity colormap missing stops: cobalt={flow_cobalt}, cyan_mint={flow_cyan_mint}, white={flow_white}"
        );

        // 3. RenderMode::ModalMode (Cobalt (-) -> Neutral Silver (0) -> Coral Red (+)).
        let mut modal_cobalt = 0usize;
        let mut modal_silver = 0usize;
        let mut modal_coral = 0usize;
        for y in y_lo..y_hi {
            for x in 0..w {
                let i = ((y * w + x) * 4) as usize;
                let (r, g, b) = (modal_rgba[i], modal_rgba[i + 1], modal_rgba[i + 2]);
                if b > r.saturating_add(60) && b > g.saturating_add(25) && b > 130 {
                    modal_cobalt += 1;
                } else if x > w / 3
                    && x < (w * 2) / 3
                    && (r as i32 - g as i32).abs() < 22
                    && (g as i32 - b as i32).abs() < 22
                    && (120..=248).contains(&r)
                {
                    modal_silver += 1;
                } else if r > g.saturating_add(65) && r > b.saturating_add(55) && r > 150 {
                    modal_coral += 1;
                }
            }
        }
        assert!(
            modal_cobalt > 250 && modal_silver > 250 && modal_coral > 250,
            "[{theme}] ModalMode diverging colormap missing stops: cobalt={modal_cobalt}, silver={modal_silver}, coral={modal_coral}"
        );
    }

    // Verify ModalMode with stress_values = None gracefully defaults to neutral nodal silver (0.5).
    let mut modal_none_opts = HeadlessRenderOpts {
        width: 320,
        height: 200,
        quad: false,
        preset: ViewPreset::Front,
        mode: RenderMode::ModalMode,
        ..Default::default()
    };
    modal_none_opts.set_scalar_field(None);
    let (nw, nh, nrgba) = render_mesh_rgba(&mesh, &modal_none_opts).expect("modal None render ok");
    let mut stray_coral = 0usize;
    let mut stray_cobalt = 0usize;
    for y in (nh / 4)..((nh * 3) / 4) {
        for x in 0..nw {
            let i = ((y * nw + x) * 4) as usize;
            let (r, g, b) = (nrgba[i], nrgba[i + 1], nrgba[i + 2]);
            if r > g.saturating_add(65) && r > b.saturating_add(55) && r > 150 {
                stray_coral += 1;
            }
            if b > r.saturating_add(65) && b > g.saturating_add(30) && b > 140 {
                stray_cobalt += 1;
            }
        }
    }
    assert_eq!(
        stray_coral, 0,
        "ModalMode with None scalar field must not show positive coral red"
    );
    assert_eq!(
        stray_cobalt, 0,
        "ModalMode with None scalar field must not show negative cobalt blue"
    );

    // Verify ViewportState::set_scalar_field alias marks state dirty and advances revision.
    let mut vp = ViewportState::new(Arc::new(mesh));
    vp.dirty = false;
    let rev0 = vp.stress_rev;
    vp.set_scalar_field(Some(Arc::clone(&scalars)));
    assert!(vp.dirty);
    assert!(vp.stress_rev > rev0);
    assert!(vp.stress_values.is_some());
}
