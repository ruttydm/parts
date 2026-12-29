#![forbid(unsafe_code)]

//! Real `wgpu` / `rune_gpu` WGSL compute shader physics engine with bit-consistent pure-Rust
//! CPU fallback:
//! - **Pipeline A (`LBM_D3Q19_WGSL`)**: 3D D3Q19 BGK Lattice-Boltzmann CFD solver with halfway
//!   bounce-back solid obstacles, Hecht-Harting 3D Zou-He constant-velocity inlet (`x = 0`), and
//!   zero-gradient pressure outlet (`x = nx - 1`, `rho = 1.0`).
//! - **Pipeline B (`THERMAL_JACOBI_WGSL`)**: 3D 7-point finite-volume Jacobi steady/transient
//!   heat conduction + volumetric heat generation + convective boundary relaxation solver.

use std::sync::Mutex;

/// Standard air kinematic viscosity at 20 C, 1 atm (m^2/s).
const AIR_NU_PHYS_M2_S: f32 = 1.516e-5;
/// Standard air density at 20 C, 1 atm (kg/m^3).
const AIR_RHO_PHYS_KG_M3: f32 = 1.204;

/// Thermal mask value for air / void voxels (fixed at `ambient_c`; neighboring solid faces
/// convect heat into them with coefficient `h_conv`).
pub const THERMAL_MASK_AIR: u32 = 0;
/// Thermal mask value for active conducting solid voxels (solved via 7-point FVM Jacobi).
pub const THERMAL_MASK_SOLID: u32 = 1;
/// Thermal mask value for isothermal Dirichlet boundary voxels whose fixed temperature (C) is
/// carried in `heat_src[idx]`.
pub const THERMAL_MASK_FIXED_TEMP: u32 = 2;

/// Serializes GPU compute submissions across threads so software Vulkan drivers (Mesa Lavapipe)
/// stay deterministic under parallel test execution.
static COMPUTE_SUBMIT_LOCK: Mutex<()> = Mutex::new(());

/// WGSL 3D D3Q19 Lattice-Boltzmann BGK collide-and-stream compute kernel (`@workgroup_size(4, 4, 4)`).
///
/// Ping-pongs two `19 * nx * ny * nz` `f32` distribution buffers in Structure-of-Arrays layout
/// (`q * n_cells + cell_idx`), writing macroscopic `(ux, uy, uz, rho)` per cell.
pub const LBM_D3Q19_WGSL: &str = r#"
struct LbmParams {
    nx: u32,
    ny: u32,
    nz: u32,
    n_cells: u32,
    u_inlet_lat: f32,
    omega: f32,
    _pad0: f32,
    _pad1: f32,
}

@group(0) @binding(0) var<uniform> params: LbmParams;
@group(0) @binding(1) var<storage, read> f_in: array<f32>;
@group(0) @binding(2) var<storage, read_write> f_out: array<f32>;
@group(0) @binding(3) var<storage, read> solid_mask: array<u32>;
@group(0) @binding(4) var<storage, read_write> macro_out: array<vec4<f32>>;

const W0: f32 = 0.33333334;
const W_FACE: f32 = 0.055555556;
const W_EDGE: f32 = 0.027777778;

fn feq(w: f32, rho: f32, cu: f32, u2: f32) -> f32 {
    return w * rho * (1.0 + 3.0 * cu + 4.5 * cu * cu - 1.5 * u2);
}

fn pull_dir(
    x: u32,
    y: u32,
    z: u32,
    cell: u32,
    q: u32,
    opp_q: u32,
    dx: i32,
    dy: i32,
    dz: i32,
) -> f32 {
    let sx = i32(x) - dx;
    var sy = i32(y) - dy;
    var sz = i32(z) - dz;

    if (sx < 0 || sx >= i32(params.nx)) {
        return f_in[opp_q * params.n_cells + cell];
    }

    if (params.ny == 1u) {
        sy = 0;
    } else if (sy < 0 || sy >= i32(params.ny)) {
        return f_in[opp_q * params.n_cells + cell];
    }

    if (params.nz == 1u) {
        sz = 0;
    } else if (sz < 0 || sz >= i32(params.nz)) {
        return f_in[opp_q * params.n_cells + cell];
    }

    let src_cell = (u32(sz) * params.ny + u32(sy)) * params.nx + u32(sx);
    if (solid_mask[src_cell] != 0u) {
        return f_in[opp_q * params.n_cells + cell];
    }
    return f_in[q * params.n_cells + src_cell];
}

@compute @workgroup_size(4, 4, 4)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= params.nx || gid.y >= params.ny || gid.z >= params.nz) {
        return;
    }
    let x = gid.x;
    let y = gid.y;
    let z = gid.z;
    let n = params.n_cells;
    let cell = (z * params.ny + y) * params.nx + x;

    if (solid_mask[cell] != 0u) {
        macro_out[cell] = vec4<f32>(0.0, 0.0, 0.0, 1.0);
        f_out[0u  * n + cell] = W0;
        f_out[1u  * n + cell] = W_FACE;
        f_out[2u  * n + cell] = W_FACE;
        f_out[3u  * n + cell] = W_FACE;
        f_out[4u  * n + cell] = W_FACE;
        f_out[5u  * n + cell] = W_FACE;
        f_out[6u  * n + cell] = W_FACE;
        f_out[7u  * n + cell] = W_EDGE;
        f_out[8u  * n + cell] = W_EDGE;
        f_out[9u  * n + cell] = W_EDGE;
        f_out[10u * n + cell] = W_EDGE;
        f_out[11u * n + cell] = W_EDGE;
        f_out[12u * n + cell] = W_EDGE;
        f_out[13u * n + cell] = W_EDGE;
        f_out[14u * n + cell] = W_EDGE;
        f_out[15u * n + cell] = W_EDGE;
        f_out[16u * n + cell] = W_EDGE;
        f_out[17u * n + cell] = W_EDGE;
        f_out[18u * n + cell] = W_EDGE;
        return;
    }

    // 1. Pull-stream all 19 D3Q19 populations with halfway bounce-back on solids & Y/Z walls.
    var f0  = f_in[0u * n + cell];
    var f1  = pull_dir(x, y, z, cell,  1u,  2u,  1,  0,  0);
    var f2  = pull_dir(x, y, z, cell,  2u,  1u, -1,  0,  0);
    var f3  = pull_dir(x, y, z, cell,  3u,  4u,  0,  1,  0);
    var f4  = pull_dir(x, y, z, cell,  4u,  3u,  0, -1,  0);
    var f5  = pull_dir(x, y, z, cell,  5u,  6u,  0,  0,  1);
    var f6  = pull_dir(x, y, z, cell,  6u,  5u,  0,  0, -1);
    var f7  = pull_dir(x, y, z, cell,  7u,  8u,  1,  1,  0);
    var f8  = pull_dir(x, y, z, cell,  8u,  7u, -1, -1,  0);
    var f9  = pull_dir(x, y, z, cell,  9u, 10u,  1, -1,  0);
    var f10 = pull_dir(x, y, z, cell, 10u,  9u, -1,  1,  0);
    var f11 = pull_dir(x, y, z, cell, 11u, 12u,  1,  0,  1);
    var f12 = pull_dir(x, y, z, cell, 12u, 11u, -1,  0, -1);
    var f13 = pull_dir(x, y, z, cell, 13u, 14u,  1,  0, -1);
    var f14 = pull_dir(x, y, z, cell, 14u, 13u, -1,  0,  1);
    var f15 = pull_dir(x, y, z, cell, 15u, 16u,  0,  1,  1);
    var f16 = pull_dir(x, y, z, cell, 16u, 15u,  0, -1, -1);
    var f17 = pull_dir(x, y, z, cell, 17u, 18u,  0,  1, -1);
    var f18 = pull_dir(x, y, z, cell, 18u, 17u,  0, -1,  1);

    // 2. Hecht-Harting 3D Zou-He velocity inlet (x = 0) and pressure outlet (x = nx - 1).
    if (x == 0u) {
        let s0 = f0 + f3 + f4 + f5 + f6 + f15 + f16 + f17 + f18;
        let sm = f2 + f8 + f10 + f12 + f14;
        let u_in = params.u_inlet_lat;
        let rho_in = (s0 + 2.0 * sm) / (1.0 - u_in);
        let ny_corr = 0.5 * ((f3 + f15 + f17) - (f4 + f16 + f18));
        let nz_corr = 0.5 * ((f5 + f15 + f18) - (f6 + f16 + f17));
        let ru = rho_in * u_in;
        f1  = f2  + (1.0 / 3.0) * ru;
        f7  = f8  + (1.0 / 6.0) * ru - ny_corr;
        f9  = f10 + (1.0 / 6.0) * ru + ny_corr;
        f11 = f12 + (1.0 / 6.0) * ru - nz_corr;
        f13 = f14 + (1.0 / 6.0) * ru + nz_corr;
    } else if (x == params.nx - 1u) {
        let s0 = f0 + f3 + f4 + f5 + f6 + f15 + f16 + f17 + f18;
        let sp = f1 + f7 + f9 + f11 + f13;
        let u_out = (s0 + 2.0 * sp) - 1.0;
        let ny_corr = 0.5 * ((f3 + f15 + f17) - (f4 + f16 + f18));
        let nz_corr = 0.5 * ((f5 + f15 + f18) - (f6 + f16 + f17));
        f2  = f1  - (1.0 / 3.0) * u_out;
        f8  = f7  - (1.0 / 6.0) * u_out + ny_corr;
        f10 = f9  - (1.0 / 6.0) * u_out - ny_corr;
        f12 = f11 - (1.0 / 6.0) * u_out + nz_corr;
        f14 = f13 - (1.0 / 6.0) * u_out - nz_corr;
    }

    // 3. Macroscopic density and velocity.
    let rho = f0 + f1 + f2 + f3 + f4 + f5 + f6
            + f7 + f8 + f9 + f10 + f11 + f12
            + f13 + f14 + f15 + f16 + f17 + f18;
    let inv_rho = 1.0 / max(rho, 1e-6);
    let ux = ((f1 + f7 + f9 + f11 + f13) - (f2 + f8 + f10 + f12 + f14)) * inv_rho;
    let uy = ((f3 + f7 + f10 + f15 + f17) - (f4 + f8 + f9 + f16 + f18)) * inv_rho;
    let uz = ((f5 + f11 + f14 + f15 + f18) - (f6 + f12 + f13 + f16 + f17)) * inv_rho;
    macro_out[cell] = vec4<f32>(ux, uy, uz, rho);

    // 4. BGK relaxation collision -> write post-collision populations to f_out.
    let u2 = ux * ux + uy * uy + uz * uz;
    let om = params.omega;
    f_out[0u  * n + cell] = f0  + om * (feq(W0,     rho,  0.0,     u2) - f0);
    f_out[1u  * n + cell] = f1  + om * (feq(W_FACE, rho,  ux,      u2) - f1);
    f_out[2u  * n + cell] = f2  + om * (feq(W_FACE, rho, -ux,      u2) - f2);
    f_out[3u  * n + cell] = f3  + om * (feq(W_FACE, rho,  uy,      u2) - f3);
    f_out[4u  * n + cell] = f4  + om * (feq(W_FACE, rho, -uy,      u2) - f4);
    f_out[5u  * n + cell] = f5  + om * (feq(W_FACE, rho,  uz,      u2) - f5);
    f_out[6u  * n + cell] = f6  + om * (feq(W_FACE, rho, -uz,      u2) - f6);
    f_out[7u  * n + cell] = f7  + om * (feq(W_EDGE, rho,  ux + uy, u2) - f7);
    f_out[8u  * n + cell] = f8  + om * (feq(W_EDGE, rho, -ux - uy, u2) - f8);
    f_out[9u  * n + cell] = f9  + om * (feq(W_EDGE, rho,  ux - uy, u2) - f9);
    f_out[10u * n + cell] = f10 + om * (feq(W_EDGE, rho, -ux + uy, u2) - f10);
    f_out[11u * n + cell] = f11 + om * (feq(W_EDGE, rho,  ux + uz, u2) - f11);
    f_out[12u * n + cell] = f12 + om * (feq(W_EDGE, rho, -ux - uz, u2) - f12);
    f_out[13u * n + cell] = f13 + om * (feq(W_EDGE, rho,  ux - uz, u2) - f13);
    f_out[14u * n + cell] = f14 + om * (feq(W_EDGE, rho, -ux + uz, u2) - f14);
    f_out[15u * n + cell] = f15 + om * (feq(W_EDGE, rho,  uy + uz, u2) - f15);
    f_out[16u * n + cell] = f16 + om * (feq(W_EDGE, rho, -uy - uz, u2) - f16);
    f_out[17u * n + cell] = f17 + om * (feq(W_EDGE, rho,  uy - uz, u2) - f17);
    f_out[18u * n + cell] = f18 + om * (feq(W_EDGE, rho, -uy + uz, u2) - f18);
}
"#;

/// WGSL 3D 7-point finite-volume Jacobi heat conduction + volumetric generation + convection
/// relaxation kernel (`@workgroup_size(4, 4, 4)`).
pub const THERMAL_JACOBI_WGSL: &str = r#"
struct ThermalParams {
    nx: u32,
    ny: u32,
    nz: u32,
    _pad0: u32,
    dx_m: f32,
    ambient_c: f32,
    _pad1: f32,
    _pad2: f32,
}

@group(0) @binding(0) var<uniform> params: ThermalParams;
@group(0) @binding(1) var<storage, read> t_in: array<f32>;
@group(0) @binding(2) var<storage, read_write> t_out: array<f32>;
// cell_props[idx] = vec4(k_w_mk, q_w_m3_or_fixed_c, h_w_m2k, mask_code)
@group(0) @binding(3) var<storage, read> cell_props: array<vec4<f32>>;

fn harmonic_k(ka: f32, kb: f32) -> f32 {
    let s = ka + kb;
    if (s <= 1e-12) {
        return 0.0;
    }
    return (2.0 * ka * kb) / s;
}

@compute @workgroup_size(4, 4, 4)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= params.nx || gid.y >= params.ny || gid.z >= params.nz) {
        return;
    }
    let nx = params.nx;
    let ny = params.ny;
    let nz = params.nz;
    let idx = (gid.z * ny + gid.y) * nx + gid.x;
    let props = cell_props[idx];
    let mask = props.w;

    // Air / void voxel stays at ambient temperature.
    if (mask < 0.5) {
        t_out[idx] = params.ambient_c;
        return;
    }
    // Isothermal Dirichlet boundary voxel holds its prescribed temperature.
    if (mask >= 1.5) {
        t_out[idx] = props.y;
        return;
    }

    let k_self = max(props.x, 0.0);
    let q_self = props.y;
    let h_self = max(props.z, 0.0);
    let dx = params.dx_m;
    let g_conv = h_self * dx * dx;
    let amb = params.ambient_c;

    var sum_gt = q_self * dx * dx * dx;
    var sum_g = 0.0;

    // -X neighbor
    if (gid.x > 0u) {
        let nb = idx - 1u;
        let np = cell_props[nb];
        if (np.w >= 0.5) {
            let g = harmonic_k(k_self, max(np.x, 0.0)) * dx;
            sum_gt = sum_gt + g * t_in[nb];
            sum_g = sum_g + g;
        } else {
            sum_gt = sum_gt + g_conv * amb;
            sum_g = sum_g + g_conv;
        }
    } else {
        sum_gt = sum_gt + g_conv * amb;
        sum_g = sum_g + g_conv;
    }

    // +X neighbor
    if (gid.x + 1u < nx) {
        let nb = idx + 1u;
        let np = cell_props[nb];
        if (np.w >= 0.5) {
            let g = harmonic_k(k_self, max(np.x, 0.0)) * dx;
            sum_gt = sum_gt + g * t_in[nb];
            sum_g = sum_g + g;
        } else {
            sum_gt = sum_gt + g_conv * amb;
            sum_g = sum_g + g_conv;
        }
    } else {
        sum_gt = sum_gt + g_conv * amb;
        sum_g = sum_g + g_conv;
    }

    // -Y neighbor
    if (gid.y > 0u) {
        let nb = idx - nx;
        let np = cell_props[nb];
        if (np.w >= 0.5) {
            let g = harmonic_k(k_self, max(np.x, 0.0)) * dx;
            sum_gt = sum_gt + g * t_in[nb];
            sum_g = sum_g + g;
        } else {
            sum_gt = sum_gt + g_conv * amb;
            sum_g = sum_g + g_conv;
        }
    } else {
        sum_gt = sum_gt + g_conv * amb;
        sum_g = sum_g + g_conv;
    }

    // +Y neighbor
    if (gid.y + 1u < ny) {
        let nb = idx + nx;
        let np = cell_props[nb];
        if (np.w >= 0.5) {
            let g = harmonic_k(k_self, max(np.x, 0.0)) * dx;
            sum_gt = sum_gt + g * t_in[nb];
            sum_g = sum_g + g;
        } else {
            sum_gt = sum_gt + g_conv * amb;
            sum_g = sum_g + g_conv;
        }
    } else {
        sum_gt = sum_gt + g_conv * amb;
        sum_g = sum_g + g_conv;
    }

    // -Z neighbor
    let stride_z = nx * ny;
    if (gid.z > 0u) {
        let nb = idx - stride_z;
        let np = cell_props[nb];
        if (np.w >= 0.5) {
            let g = harmonic_k(k_self, max(np.x, 0.0)) * dx;
            sum_gt = sum_gt + g * t_in[nb];
            sum_g = sum_g + g;
        } else {
            sum_gt = sum_gt + g_conv * amb;
            sum_g = sum_g + g_conv;
        }
    } else {
        sum_gt = sum_gt + g_conv * amb;
        sum_g = sum_g + g_conv;
    }

    // +Z neighbor
    if (gid.z + 1u < nz) {
        let nb = idx + stride_z;
        let np = cell_props[nb];
        if (np.w >= 0.5) {
            let g = harmonic_k(k_self, max(np.x, 0.0)) * dx;
            sum_gt = sum_gt + g * t_in[nb];
            sum_g = sum_g + g;
        } else {
            sum_gt = sum_gt + g_conv * amb;
            sum_g = sum_g + g_conv;
        }
    } else {
        sum_gt = sum_gt + g_conv * amb;
        sum_g = sum_g + g_conv;
    }

    if (sum_g > 1e-24) {
        t_out[idx] = sum_gt / sum_g;
    } else {
        t_out[idx] = t_in[idx];
    }
}
"#;

/// Active compute execution backend reported by [`GpuPhysicsCompute`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComputeBackend {
    /// Executed on a real `wgpu` / `rune_gpu::ComputePipeline` (Vulkan, Metal, DX12, or Lavapipe).
    WgpuGpu,
    /// Executed on the bit-consistent pure-Rust CPU reference solver.
    CpuFallback,
}

/// Configuration for the 3D D3Q19 Lattice-Boltzmann CFD pipeline.
#[derive(Debug, Clone)]
pub struct LbmGpuConfig {
    pub nx: u32,
    pub ny: u32,
    pub nz: u32,
    pub dx_mm: f32,
    pub u_inlet_lat: f32,
    pub tau: f32,
    pub steps: u32,
    /// Per-cell obstacle mask in X-fastest order `(z * ny + y) * nx + x`: `0` = fluid, non-zero = solid.
    pub solid_mask: Vec<u32>,
}

/// Macroscopic CFD field result from the 3D D3Q19 Lattice-Boltzmann pipeline.
#[derive(Debug, Clone)]
pub struct LbmGpuResult {
    pub nx: u32,
    pub ny: u32,
    pub nz: u32,
    pub backend: ComputeBackend,
    pub speed_mps: Vec<f32>,
    pub velocity_xyz: Vec<[f32; 3]>,
    pub pressure_pa: Vec<f32>,
    pub pressure_drop_pa: f32,
    pub max_speed_mps: f32,
    pub mass_conservation_err: f32,
}

/// Configuration for the 3D 7-point finite-volume Jacobi thermal conduction + convection pipeline.
#[derive(Debug, Clone)]
pub struct ThermalGpuConfig {
    pub nx: u32,
    pub ny: u32,
    pub nz: u32,
    pub dx_mm: f32,
    pub ambient_c: f32,
    pub steps: u32,
    /// Per-voxel thermal conductivity `k` in W/(m*K).
    pub conductivity: Vec<f32>,
    /// Per-voxel volumetric heat source `q` in W/m^3 for `THERMAL_MASK_SOLID` voxels,
    /// or fixed temperature in C for `THERMAL_MASK_FIXED_TEMP` Dirichlet boundary voxels.
    pub heat_src: Vec<f32>,
    /// Per-voxel convective heat transfer coefficient `h` in W/(m^2*K) applied on faces exposed
    /// to air (`THERMAL_MASK_AIR`) or the domain boundary (`0.0` = insulated / adiabatic).
    pub h_conv: Vec<f32>,
    /// Per-voxel mask: [`THERMAL_MASK_AIR`] (0), [`THERMAL_MASK_SOLID`] (1), or
    /// [`THERMAL_MASK_FIXED_TEMP`] (2).
    pub solid_mask: Vec<u32>,
}

/// Temperature field result from the 3D thermal Jacobi relaxation pipeline.
#[derive(Debug, Clone)]
pub struct ThermalGpuResult {
    pub backend: ComputeBackend,
    pub temp_c: Vec<f32>,
    /// Maximum temperature (C) over active solid/fixed voxels (or all voxels if none are solid).
    pub max_temp_c: f32,
    /// Minimum temperature (C) over active solid/fixed voxels (or all voxels if none are solid).
    pub min_temp_c: f32,
    /// Maximum per-voxel steady-state Jacobi residual `max |T_next - T|` in C.
    pub residual: f32,
}

/// Packs the 32-byte LBM uniform buffer `[nx, ny, nz, n_cells, u_inlet_lat, omega, 0, 0]`.
fn pack_lbm_uniforms(
    nx: u32,
    ny: u32,
    nz: u32,
    n_cells: u32,
    u_inlet_lat: f32,
    omega: f32,
) -> [u32; 8] {
    [
        nx,
        ny,
        nz,
        n_cells,
        u_inlet_lat.to_bits(),
        omega.to_bits(),
        0,
        0,
    ]
}

/// Packs the 32-byte Thermal uniform buffer `[nx, ny, nz, 0, dx_m, ambient_c, 0, 0]`.
fn pack_thermal_uniforms(nx: u32, ny: u32, nz: u32, dx_m: f32, ambient_c: f32) -> [u32; 8] {
    [nx, ny, nz, 0, dx_m.to_bits(), ambient_c.to_bits(), 0, 0]
}

struct GpuComputeCtx {
    device: rune_gpu::Device,
    queue: rune_gpu::Queue,
    lbm_bgl: rune_gpu::BindGroupLayout,
    lbm_pipeline: rune_gpu::ComputePipeline,
    thermal_bgl: rune_gpu::BindGroupLayout,
    thermal_pipeline: rune_gpu::ComputePipeline,
}

/// Reusable `wgpu` / `rune_gpu` compute engine for 3D multi-physics (LBM CFD + 3D Thermal FVM),
/// with automatic pure-Rust CPU fallback when no GPU compute adapter is present.
pub struct GpuPhysicsCompute {
    backend: ComputeBackend,
    adapter_name: String,
    gpu: Option<GpuComputeCtx>,
}

impl Default for GpuPhysicsCompute {
    fn default() -> Self {
        Self::new()
    }
}

impl GpuPhysicsCompute {
    /// Initializes GPU compute pipelines sharing the process-wide headless `rune_gpu` device
    /// (Vulkan/Metal/DX12/Lavapipe), automatically falling back to [`ComputeBackend::CpuFallback`]
    /// if no compute adapter is available.
    pub fn new() -> Self {
        match crate::engine::shared_headless_device() {
            Ok((device, queue, name)) => Self::from_device(device, queue, name),
            Err(err) => Self {
                backend: ComputeBackend::CpuFallback,
                adapter_name: format!("cpu-fallback ({err})"),
                gpu: None,
            },
        }
    }

    /// Builds GPU compute pipelines directly on a caller-provided `rune_gpu::Device` and `Queue`
    /// (for example shared with an active [`crate::CadCompositor`] window).
    pub fn from_device(
        device: rune_gpu::Device,
        queue: rune_gpu::Queue,
        adapter_name: impl Into<String>,
    ) -> Self {
        let name = adapter_name.into();
        let limits = device.limits();
        if limits.max_storage_buffers_per_shader_stage < 4
            || limits.max_compute_invocations_per_workgroup < 64
        {
            return Self {
                backend: ComputeBackend::CpuFallback,
                adapter_name: format!("cpu-fallback (insufficient compute limits on {name})"),
                gpu: None,
            };
        }

        match build_gpu_ctx(device, queue) {
            Ok(ctx) => Self {
                backend: ComputeBackend::WgpuGpu,
                adapter_name: name,
                gpu: Some(ctx),
            },
            Err(err) => Self {
                backend: ComputeBackend::CpuFallback,
                adapter_name: format!("cpu-fallback ({err})"),
                gpu: None,
            },
        }
    }

    /// Creates a CPU-only reference instance (useful for GPU-vs-CPU parity verification).
    pub fn cpu_only() -> Self {
        Self {
            backend: ComputeBackend::CpuFallback,
            adapter_name: "cpu-reference".into(),
            gpu: None,
        }
    }

    /// Returns the active execution backend (`WgpuGpu` or `CpuFallback`).
    #[inline]
    pub fn backend(&self) -> ComputeBackend {
        self.backend
    }

    /// Returns the active GPU adapter description or CPU fallback reason.
    #[inline]
    pub fn adapter_name(&self) -> &str {
        &self.adapter_name
    }

    /// Executes 3D D3Q19 Lattice-Boltzmann CFD on the active backend (GPU compute shader if
    /// available, otherwise pure-Rust CPU fallback).
    pub fn run_lbm_d3q19(&self, cfg: &LbmGpuConfig) -> Result<LbmGpuResult, String> {
        validate_lbm_config(cfg)?;
        match &self.gpu {
            Some(ctx) => run_lbm_d3q19_gpu(ctx, cfg),
            None => run_lbm_d3q19_cpu(cfg),
        }
    }

    /// Executes 3D D3Q19 Lattice-Boltzmann CFD on the pure-Rust CPU reference implementation.
    pub fn run_lbm_d3q19_cpu(&self, cfg: &LbmGpuConfig) -> Result<LbmGpuResult, String> {
        run_lbm_d3q19_cpu(cfg)
    }

    /// Executes 3D 7-point FVM Jacobi heat conduction + convection on the active backend (GPU
    /// compute shader if available, otherwise pure-Rust CPU fallback).
    pub fn run_thermal_jacobi(&self, cfg: &ThermalGpuConfig) -> Result<ThermalGpuResult, String> {
        validate_thermal_config(cfg)?;
        match &self.gpu {
            Some(ctx) => run_thermal_jacobi_gpu(ctx, cfg),
            None => run_thermal_jacobi_cpu(cfg),
        }
    }

    /// Executes 3D 7-point FVM Jacobi heat conduction + convection on the pure-Rust CPU reference.
    pub fn run_thermal_jacobi_cpu(
        &self,
        cfg: &ThermalGpuConfig,
    ) -> Result<ThermalGpuResult, String> {
        run_thermal_jacobi_cpu(cfg)
    }
}

fn build_gpu_ctx(
    device: rune_gpu::Device,
    queue: rune_gpu::Queue,
) -> Result<GpuComputeCtx, String> {
    use rune_gpu::{
        BindGroupLayoutDescriptor, BindGroupLayoutEntry, BindingType, BufferBindingType,
        ComputePipelineDescriptor, PipelineCompilationOptions, PipelineLayoutDescriptor,
        ShaderModuleDescriptor, ShaderSource, ShaderStages,
    };

    rune::gpu::register_wgsl_compiler();

    let lbm_bgl = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
        label: Some("parts_lbm_d3q19_bgl"),
        entries: &[
            BindGroupLayoutEntry {
                binding: 0,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 1,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 2,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: false },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 3,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 4,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: false },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
        ],
    });

    let lbm_pl = device.create_pipeline_layout(&PipelineLayoutDescriptor {
        label: Some("parts_lbm_d3q19_pl"),
        bind_group_layouts: &[Some(&lbm_bgl)],
        immediate_size: 0,
    });
    let lbm_mod = device.create_shader_module(ShaderModuleDescriptor {
        label: Some("parts_lbm_d3q19_wgsl"),
        source: ShaderSource::Wgsl(LBM_D3Q19_WGSL.into()),
    });
    let lbm_pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
        label: Some("parts_lbm_d3q19_pipeline"),
        layout: Some(&lbm_pl),
        module: &lbm_mod,
        entry_point: Some("main"),
        compilation_options: PipelineCompilationOptions::default(),
        cache: None,
    });

    let thermal_bgl = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
        label: Some("parts_thermal_jacobi_bgl"),
        entries: &[
            BindGroupLayoutEntry {
                binding: 0,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 1,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 2,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: false },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            BindGroupLayoutEntry {
                binding: 3,
                visibility: ShaderStages::COMPUTE,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
        ],
    });

    let thermal_pl = device.create_pipeline_layout(&PipelineLayoutDescriptor {
        label: Some("parts_thermal_jacobi_pl"),
        bind_group_layouts: &[Some(&thermal_bgl)],
        immediate_size: 0,
    });
    let thermal_mod = device.create_shader_module(ShaderModuleDescriptor {
        label: Some("parts_thermal_jacobi_wgsl"),
        source: ShaderSource::Wgsl(THERMAL_JACOBI_WGSL.into()),
    });
    let thermal_pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
        label: Some("parts_thermal_jacobi_pipeline"),
        layout: Some(&thermal_pl),
        module: &thermal_mod,
        entry_point: Some("main"),
        compilation_options: PipelineCompilationOptions::default(),
        cache: None,
    });

    Ok(GpuComputeCtx {
        device,
        queue,
        lbm_bgl,
        lbm_pipeline,
        thermal_bgl,
        thermal_pipeline,
    })
}

fn readback_buffer_bytes(
    device: &rune_gpu::Device,
    queue: &rune_gpu::Queue,
    src: &rune_gpu::Buffer,
    size: u64,
) -> Result<Vec<u8>, String> {
    use rune_gpu::{BufferDescriptor, BufferUsages, MapMode, PollType};

    let rb = device.create_buffer(&BufferDescriptor {
        label: Some("parts_compute_readback"),
        size,
        usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut enc = device.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(src, 0, &rb, 0, size);
    queue.submit([enc.finish()]);
    rb.slice(..).map_async(MapMode::Read, |_| {});
    rune_gpu::health::poll(device, PollType::wait_indefinitely())
        .map_err(|e| format!("GPU compute readback poll failed: {e:?}"))?;
    let bytes = {
        let view = rb
            .slice(..)
            .get_mapped_range()
            .map_err(|e| format!("GPU compute readback map failed: {e}"))?;
        view.to_vec()
    };
    rb.unmap();
    Ok(bytes)
}

// ============================================================================
// Pipeline A: 3D D3Q19 Lattice-Boltzmann CFD (GPU + CPU Reference)
// ============================================================================

const W0: f32 = 1.0 / 3.0;
const W_FACE: f32 = 1.0 / 18.0;
const W_EDGE: f32 = 1.0 / 36.0;

#[inline]
fn feq_cpu(w: f32, rho: f32, cu: f32, u2: f32) -> f32 {
    w * rho * (1.0 + 3.0 * cu + 4.5 * cu * cu - 1.5 * u2)
}

fn validate_lbm_config(cfg: &LbmGpuConfig) -> Result<usize, String> {
    if cfg.nx < 3 || cfg.ny == 0 || cfg.nz == 0 {
        return Err(format!(
            "LBM grid dimensions must satisfy nx >= 3, ny >= 1, nz >= 1 (got {}x{}x{})",
            cfg.nx, cfg.ny, cfg.nz
        ));
    }
    let n_cells = (cfg.nx as usize)
        .checked_mul(cfg.ny as usize)
        .and_then(|v| v.checked_mul(cfg.nz as usize))
        .ok_or_else(|| "LBM grid size overflow".to_string())?;
    if cfg.solid_mask.len() != n_cells {
        return Err(format!(
            "LBM solid_mask length {} does not match nx*ny*nz = {n_cells}",
            cfg.solid_mask.len()
        ));
    }
    if !cfg.dx_mm.is_finite() || cfg.dx_mm <= 0.0 {
        return Err(format!(
            "LBM dx_mm must be finite and > 0 (got {})",
            cfg.dx_mm
        ));
    }
    if !cfg.tau.is_finite() || cfg.tau <= 0.5 {
        return Err(format!(
            "LBM relaxation time tau must be finite and > 0.5 (got {})",
            cfg.tau
        ));
    }
    if !cfg.u_inlet_lat.is_finite() || cfg.u_inlet_lat.abs() >= 0.3 {
        return Err(format!(
            "LBM u_inlet_lat must satisfy |u| < 0.3 for low-Mach stability (got {})",
            cfg.u_inlet_lat
        ));
    }
    Ok(n_cells)
}

fn init_lbm_populations(cfg: &LbmGpuConfig, n_cells: usize) -> (Vec<f32>, Vec<[f32; 4]>) {
    let mut f = vec![0.0f32; 19 * n_cells];
    let mut macro_init = vec![[0.0f32, 0.0, 0.0, 1.0]; n_cells];
    let u0 = cfg.u_inlet_lat;
    let u2 = u0 * u0;
    let eq_fluid = [
        feq_cpu(W0, 1.0, 0.0, u2),
        feq_cpu(W_FACE, 1.0, u0, u2),
        feq_cpu(W_FACE, 1.0, -u0, u2),
        feq_cpu(W_FACE, 1.0, 0.0, u2),
        feq_cpu(W_FACE, 1.0, 0.0, u2),
        feq_cpu(W_FACE, 1.0, 0.0, u2),
        feq_cpu(W_FACE, 1.0, 0.0, u2),
        feq_cpu(W_EDGE, 1.0, u0, u2),
        feq_cpu(W_EDGE, 1.0, -u0, u2),
        feq_cpu(W_EDGE, 1.0, u0, u2),
        feq_cpu(W_EDGE, 1.0, -u0, u2),
        feq_cpu(W_EDGE, 1.0, u0, u2),
        feq_cpu(W_EDGE, 1.0, -u0, u2),
        feq_cpu(W_EDGE, 1.0, u0, u2),
        feq_cpu(W_EDGE, 1.0, -u0, u2),
        feq_cpu(W_EDGE, 1.0, 0.0, u2),
        feq_cpu(W_EDGE, 1.0, 0.0, u2),
        feq_cpu(W_EDGE, 1.0, 0.0, u2),
        feq_cpu(W_EDGE, 1.0, 0.0, u2),
    ];
    let eq_rest = [
        W0, W_FACE, W_FACE, W_FACE, W_FACE, W_FACE, W_FACE, W_EDGE, W_EDGE, W_EDGE, W_EDGE, W_EDGE,
        W_EDGE, W_EDGE, W_EDGE, W_EDGE, W_EDGE, W_EDGE, W_EDGE,
    ];

    for (cell, &mask) in cfg.solid_mask.iter().enumerate() {
        let eq = if mask == 0 {
            macro_init[cell] = [u0, 0.0, 0.0, 1.0];
            &eq_fluid
        } else {
            &eq_rest
        };
        for (q, &val) in eq.iter().enumerate() {
            f[q * n_cells + cell] = val;
        }
    }
    (f, macro_init)
}

fn finalize_lbm_result(
    cfg: &LbmGpuConfig,
    backend: ComputeBackend,
    macro_lat: &[[f32; 4]],
) -> LbmGpuResult {
    let nx = cfg.nx as usize;
    let ny = cfg.ny as usize;
    let nz = cfg.nz as usize;
    let n_cells = nx * ny * nz;

    let dx_m = cfg.dx_mm * 1e-3;
    let nu_lat = (cfg.tau - 0.5) / 3.0;
    let c_u = AIR_NU_PHYS_M2_S / (nu_lat * dx_m);
    let p_scale = AIR_RHO_PHYS_KG_M3 * c_u * c_u / 3.0;

    let mut speed_mps = Vec::with_capacity(n_cells);
    let mut velocity_xyz = Vec::with_capacity(n_cells);
    let mut pressure_pa = Vec::with_capacity(n_cells);
    let mut max_speed_mps = 0.0f32;

    for (cell, &[ux_l, uy_l, uz_l, rho_l]) in macro_lat.iter().enumerate() {
        if cfg.solid_mask[cell] != 0 {
            speed_mps.push(0.0);
            velocity_xyz.push([0.0, 0.0, 0.0]);
            pressure_pa.push(0.0);
            continue;
        }
        let vx = ux_l * c_u;
        let vy = uy_l * c_u;
        let vz = uz_l * c_u;
        let spd = (vx * vx + vy * vy + vz * vz).sqrt();
        let p = (rho_l - 1.0) * p_scale;
        if spd > max_speed_mps {
            max_speed_mps = spd;
        }
        speed_mps.push(spd);
        velocity_xyz.push([vx, vy, vz]);
        pressure_pa.push(p);
    }

    // Inlet (x = 0) vs outlet (x = nx - 1) pressure drop and mass flux conservation.
    let mut p_in_sum = 0.0f64;
    let mut p_in_cnt = 0usize;
    let mut p_out_sum = 0.0f64;
    let mut p_out_cnt = 0usize;
    let mut mdot_in = 0.0f64;
    let mut mdot_out = 0.0f64;

    for z in 0..nz {
        for y in 0..ny {
            let c_in = (z * ny + y) * nx;
            if cfg.solid_mask[c_in] == 0 {
                p_in_sum += pressure_pa[c_in] as f64;
                p_in_cnt += 1;
                mdot_in += (macro_lat[c_in][3] as f64) * (macro_lat[c_in][0] as f64);
            }
            let c_out = (z * ny + y) * nx + (nx - 1);
            if cfg.solid_mask[c_out] == 0 {
                p_out_sum += pressure_pa[c_out] as f64;
                p_out_cnt += 1;
                mdot_out += (macro_lat[c_out][3] as f64) * (macro_lat[c_out][0] as f64);
            }
        }
    }

    let p_in_mean = if p_in_cnt > 0 {
        p_in_sum / p_in_cnt as f64
    } else {
        0.0
    };
    let p_out_mean = if p_out_cnt > 0 {
        p_out_sum / p_out_cnt as f64
    } else {
        0.0
    };
    let pressure_drop_pa = (p_in_mean - p_out_mean) as f32;
    let mass_conservation_err = if mdot_in.abs() > 1e-12 {
        ((mdot_in - mdot_out).abs() / mdot_in.abs()) as f32
    } else {
        0.0
    };

    LbmGpuResult {
        nx: cfg.nx,
        ny: cfg.ny,
        nz: cfg.nz,
        backend,
        speed_mps,
        velocity_xyz,
        pressure_pa,
        pressure_drop_pa,
        max_speed_mps,
        mass_conservation_err,
    }
}

fn run_lbm_d3q19_gpu(ctx: &GpuComputeCtx, cfg: &LbmGpuConfig) -> Result<LbmGpuResult, String> {
    use rune_gpu::{
        BindGroupDescriptor, BindGroupEntry, BufferDescriptor, BufferUsages, ComputePassDescriptor,
    };

    let n_cells = validate_lbm_config(cfg)?;
    let (f_init, macro_init) = init_lbm_populations(cfg, n_cells);

    if cfg.steps == 0 {
        return Ok(finalize_lbm_result(
            cfg,
            ComputeBackend::WgpuGpu,
            &macro_init,
        ));
    }

    let _guard = COMPUTE_SUBMIT_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());

    let f_bytes = (f_init.len() * std::mem::size_of::<f32>()) as u64;
    let mask_bytes = (cfg.solid_mask.len() * std::mem::size_of::<u32>()) as u64;
    let macro_bytes = (n_cells * std::mem::size_of::<[f32; 4]>()) as u64;

    let uniforms = pack_lbm_uniforms(
        cfg.nx,
        cfg.ny,
        cfg.nz,
        n_cells as u32,
        cfg.u_inlet_lat,
        1.0 / cfg.tau,
    );

    let u_buf = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_lbm_uniforms"),
        size: std::mem::size_of::<[u32; 8]>() as u64,
        usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let f_buf_a = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_lbm_f_a"),
        size: f_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let f_buf_b = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_lbm_f_b"),
        size: f_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mask_buf = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_lbm_solid_mask"),
        size: mask_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let macro_buf = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_lbm_macro_out"),
        size: macro_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });

    ctx.queue
        .write_buffer(&u_buf, 0, bytemuck::cast_slice(&uniforms));
    ctx.queue
        .write_buffer(&f_buf_a, 0, bytemuck::cast_slice(&f_init));
    ctx.queue
        .write_buffer(&mask_buf, 0, bytemuck::cast_slice(&cfg.solid_mask));

    let bg_ab = ctx.device.create_bind_group(&BindGroupDescriptor {
        label: Some("parts_lbm_bg_ab"),
        layout: &ctx.lbm_bgl,
        entries: &[
            BindGroupEntry {
                binding: 0,
                resource: u_buf.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 1,
                resource: f_buf_a.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 2,
                resource: f_buf_b.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 3,
                resource: mask_buf.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 4,
                resource: macro_buf.as_entire_binding(),
            },
        ],
    });
    let bg_ba = ctx.device.create_bind_group(&BindGroupDescriptor {
        label: Some("parts_lbm_bg_ba"),
        layout: &ctx.lbm_bgl,
        entries: &[
            BindGroupEntry {
                binding: 0,
                resource: u_buf.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 1,
                resource: f_buf_b.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 2,
                resource: f_buf_a.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 3,
                resource: mask_buf.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 4,
                resource: macro_buf.as_entire_binding(),
            },
        ],
    });

    let wg_x = cfg.nx.div_ceil(4);
    let wg_y = cfg.ny.div_ceil(4);
    let wg_z = cfg.nz.div_ceil(4);

    // Batch dispatches in chunks so command buffers stay bounded for large step counts.
    const CHUNK_STEPS: u32 = 64;
    let mut step = 0u32;
    while step < cfg.steps {
        let end = (step + CHUNK_STEPS).min(cfg.steps);
        let mut enc = ctx.device.create_command_encoder(&Default::default());
        for s in step..end {
            let mut pass = enc.begin_compute_pass(&ComputePassDescriptor {
                label: Some("parts_lbm_d3q19_step"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&ctx.lbm_pipeline);
            let bg = if s % 2 == 0 { &bg_ab } else { &bg_ba };
            pass.set_bind_group(0, bg, &[]);
            pass.dispatch_workgroups(wg_x, wg_y, wg_z);
        }
        ctx.queue.submit([enc.finish()]);
        step = end;
    }

    let raw = readback_buffer_bytes(&ctx.device, &ctx.queue, &macro_buf, macro_bytes)?;
    let macro_lat: Vec<[f32; 4]> = bytemuck::cast_slice(&raw).to_vec();
    Ok(finalize_lbm_result(
        cfg,
        ComputeBackend::WgpuGpu,
        &macro_lat,
    ))
}

/// Pure-Rust CPU reference implementation of the 3D D3Q19 Lattice-Boltzmann BGK solver,
/// matching [`LBM_D3Q19_WGSL`] operation-for-operation in `f32`.
pub fn run_lbm_d3q19_cpu(cfg: &LbmGpuConfig) -> Result<LbmGpuResult, String> {
    let n_cells = validate_lbm_config(cfg)?;
    let (mut f_in, mut macro_lat) = init_lbm_populations(cfg, n_cells);
    let mut f_out = vec![0.0f32; 19 * n_cells];

    let nx = cfg.nx as i32;
    let ny = cfg.ny as i32;
    let nz = cfg.nz as i32;
    let nx_u = cfg.nx as usize;
    let ny_u = cfg.ny as usize;
    let nz_u = cfg.nz as usize;
    let omega = 1.0 / cfg.tau;
    let u_in = cfg.u_inlet_lat;

    let pull = |f_src: &[f32],
                x: i32,
                y: i32,
                z: i32,
                cell: usize,
                q: usize,
                opp_q: usize,
                dx: i32,
                dy: i32,
                dz: i32|
     -> f32 {
        let sx = x - dx;
        let mut sy = y - dy;
        let mut sz = z - dz;

        if sx < 0 || sx >= nx {
            return f_src[opp_q * n_cells + cell];
        }
        if ny == 1 {
            sy = 0;
        } else if sy < 0 || sy >= ny {
            return f_src[opp_q * n_cells + cell];
        }
        if nz == 1 {
            sz = 0;
        } else if sz < 0 || sz >= nz {
            return f_src[opp_q * n_cells + cell];
        }

        let src_cell = ((sz as usize) * ny_u + (sy as usize)) * nx_u + (sx as usize);
        if cfg.solid_mask[src_cell] != 0 {
            return f_src[opp_q * n_cells + cell];
        }
        f_src[q * n_cells + src_cell]
    };

    for _step in 0..cfg.steps {
        for z in 0..nz_u {
            for y in 0..ny_u {
                for x in 0..nx_u {
                    let cell = (z * ny_u + y) * nx_u + x;
                    if cfg.solid_mask[cell] != 0 {
                        macro_lat[cell] = [0.0, 0.0, 0.0, 1.0];
                        f_out[cell] = W0;
                        for q in 1..=6 {
                            f_out[q * n_cells + cell] = W_FACE;
                        }
                        for q in 7..19 {
                            f_out[q * n_cells + cell] = W_EDGE;
                        }
                        continue;
                    }

                    let (xi, yi, zi) = (x as i32, y as i32, z as i32);
                    let f0 = f_in[cell];
                    let mut f1 = pull(&f_in, xi, yi, zi, cell, 1, 2, 1, 0, 0);
                    let mut f2 = pull(&f_in, xi, yi, zi, cell, 2, 1, -1, 0, 0);
                    let f3 = pull(&f_in, xi, yi, zi, cell, 3, 4, 0, 1, 0);
                    let f4 = pull(&f_in, xi, yi, zi, cell, 4, 3, 0, -1, 0);
                    let f5 = pull(&f_in, xi, yi, zi, cell, 5, 6, 0, 0, 1);
                    let f6 = pull(&f_in, xi, yi, zi, cell, 6, 5, 0, 0, -1);
                    let mut f7 = pull(&f_in, xi, yi, zi, cell, 7, 8, 1, 1, 0);
                    let mut f8 = pull(&f_in, xi, yi, zi, cell, 8, 7, -1, -1, 0);
                    let mut f9 = pull(&f_in, xi, yi, zi, cell, 9, 10, 1, -1, 0);
                    let mut f10 = pull(&f_in, xi, yi, zi, cell, 10, 9, -1, 1, 0);
                    let mut f11 = pull(&f_in, xi, yi, zi, cell, 11, 12, 1, 0, 1);
                    let mut f12 = pull(&f_in, xi, yi, zi, cell, 12, 11, -1, 0, -1);
                    let mut f13 = pull(&f_in, xi, yi, zi, cell, 13, 14, 1, 0, -1);
                    let mut f14 = pull(&f_in, xi, yi, zi, cell, 14, 13, -1, 0, 1);
                    let f15 = pull(&f_in, xi, yi, zi, cell, 15, 16, 0, 1, 1);
                    let f16 = pull(&f_in, xi, yi, zi, cell, 16, 15, 0, -1, -1);
                    let f17 = pull(&f_in, xi, yi, zi, cell, 17, 18, 0, 1, -1);
                    let f18 = pull(&f_in, xi, yi, zi, cell, 18, 17, 0, -1, 1);

                    if x == 0 {
                        let s0 = f0 + f3 + f4 + f5 + f6 + f15 + f16 + f17 + f18;
                        let sm = f2 + f8 + f10 + f12 + f14;
                        let rho_in = (s0 + 2.0 * sm) / (1.0 - u_in);
                        let ny_corr = 0.5 * ((f3 + f15 + f17) - (f4 + f16 + f18));
                        let nz_corr = 0.5 * ((f5 + f15 + f18) - (f6 + f16 + f17));
                        let ru = rho_in * u_in;
                        f1 = f2 + (1.0 / 3.0) * ru;
                        f7 = f8 + (1.0 / 6.0) * ru - ny_corr;
                        f9 = f10 + (1.0 / 6.0) * ru + ny_corr;
                        f11 = f12 + (1.0 / 6.0) * ru - nz_corr;
                        f13 = f14 + (1.0 / 6.0) * ru + nz_corr;
                    } else if x == nx_u - 1 {
                        let s0 = f0 + f3 + f4 + f5 + f6 + f15 + f16 + f17 + f18;
                        let sp = f1 + f7 + f9 + f11 + f13;
                        let u_out = (s0 + 2.0 * sp) - 1.0;
                        let ny_corr = 0.5 * ((f3 + f15 + f17) - (f4 + f16 + f18));
                        let nz_corr = 0.5 * ((f5 + f15 + f18) - (f6 + f16 + f17));
                        f2 = f1 - (1.0 / 3.0) * u_out;
                        f8 = f7 - (1.0 / 6.0) * u_out + ny_corr;
                        f10 = f9 - (1.0 / 6.0) * u_out - ny_corr;
                        f12 = f11 - (1.0 / 6.0) * u_out + nz_corr;
                        f14 = f13 - (1.0 / 6.0) * u_out - nz_corr;
                    }

                    let rho = f0
                        + f1
                        + f2
                        + f3
                        + f4
                        + f5
                        + f6
                        + f7
                        + f8
                        + f9
                        + f10
                        + f11
                        + f12
                        + f13
                        + f14
                        + f15
                        + f16
                        + f17
                        + f18;
                    let inv_rho = 1.0 / rho.max(1e-6);
                    let ux = ((f1 + f7 + f9 + f11 + f13) - (f2 + f8 + f10 + f12 + f14)) * inv_rho;
                    let uy = ((f3 + f7 + f10 + f15 + f17) - (f4 + f8 + f9 + f16 + f18)) * inv_rho;
                    let uz =
                        ((f5 + f11 + f14 + f15 + f18) - (f6 + f12 + f13 + f16 + f17)) * inv_rho;
                    macro_lat[cell] = [ux, uy, uz, rho];

                    let u2 = ux * ux + uy * uy + uz * uz;
                    f_out[cell] = f0 + omega * (feq_cpu(W0, rho, 0.0, u2) - f0);
                    f_out[n_cells + cell] = f1 + omega * (feq_cpu(W_FACE, rho, ux, u2) - f1);
                    f_out[2 * n_cells + cell] = f2 + omega * (feq_cpu(W_FACE, rho, -ux, u2) - f2);
                    f_out[3 * n_cells + cell] = f3 + omega * (feq_cpu(W_FACE, rho, uy, u2) - f3);
                    f_out[4 * n_cells + cell] = f4 + omega * (feq_cpu(W_FACE, rho, -uy, u2) - f4);
                    f_out[5 * n_cells + cell] = f5 + omega * (feq_cpu(W_FACE, rho, uz, u2) - f5);
                    f_out[6 * n_cells + cell] = f6 + omega * (feq_cpu(W_FACE, rho, -uz, u2) - f6);
                    f_out[7 * n_cells + cell] =
                        f7 + omega * (feq_cpu(W_EDGE, rho, ux + uy, u2) - f7);
                    f_out[8 * n_cells + cell] =
                        f8 + omega * (feq_cpu(W_EDGE, rho, -ux - uy, u2) - f8);
                    f_out[9 * n_cells + cell] =
                        f9 + omega * (feq_cpu(W_EDGE, rho, ux - uy, u2) - f9);
                    f_out[10 * n_cells + cell] =
                        f10 + omega * (feq_cpu(W_EDGE, rho, -ux + uy, u2) - f10);
                    f_out[11 * n_cells + cell] =
                        f11 + omega * (feq_cpu(W_EDGE, rho, ux + uz, u2) - f11);
                    f_out[12 * n_cells + cell] =
                        f12 + omega * (feq_cpu(W_EDGE, rho, -ux - uz, u2) - f12);
                    f_out[13 * n_cells + cell] =
                        f13 + omega * (feq_cpu(W_EDGE, rho, ux - uz, u2) - f13);
                    f_out[14 * n_cells + cell] =
                        f14 + omega * (feq_cpu(W_EDGE, rho, -ux + uz, u2) - f14);
                    f_out[15 * n_cells + cell] =
                        f15 + omega * (feq_cpu(W_EDGE, rho, uy + uz, u2) - f15);
                    f_out[16 * n_cells + cell] =
                        f16 + omega * (feq_cpu(W_EDGE, rho, -uy - uz, u2) - f16);
                    f_out[17 * n_cells + cell] =
                        f17 + omega * (feq_cpu(W_EDGE, rho, uy - uz, u2) - f17);
                    f_out[18 * n_cells + cell] =
                        f18 + omega * (feq_cpu(W_EDGE, rho, -uy + uz, u2) - f18);
                }
            }
        }
        std::mem::swap(&mut f_in, &mut f_out);
    }

    Ok(finalize_lbm_result(
        cfg,
        ComputeBackend::CpuFallback,
        &macro_lat,
    ))
}

// ============================================================================
// Pipeline B: 3D 7-Point FVM Jacobi Thermal Conduction + Convection
// ============================================================================

#[inline]
fn harmonic_k_cpu(ka: f32, kb: f32) -> f32 {
    let s = ka + kb;
    if s <= 1e-12 { 0.0 } else { (2.0 * ka * kb) / s }
}

fn validate_thermal_config(cfg: &ThermalGpuConfig) -> Result<usize, String> {
    if cfg.nx == 0 || cfg.ny == 0 || cfg.nz == 0 {
        return Err(format!(
            "Thermal grid dimensions must be non-zero (got {}x{}x{})",
            cfg.nx, cfg.ny, cfg.nz
        ));
    }
    let n_cells = (cfg.nx as usize)
        .checked_mul(cfg.ny as usize)
        .and_then(|v| v.checked_mul(cfg.nz as usize))
        .ok_or_else(|| "Thermal grid size overflow".to_string())?;
    for (name, len) in [
        ("conductivity", cfg.conductivity.len()),
        ("heat_src", cfg.heat_src.len()),
        ("h_conv", cfg.h_conv.len()),
        ("solid_mask", cfg.solid_mask.len()),
    ] {
        if len != n_cells {
            return Err(format!(
                "Thermal {name} length {len} does not match nx*ny*nz = {n_cells}"
            ));
        }
    }
    if !cfg.dx_mm.is_finite() || cfg.dx_mm <= 0.0 {
        return Err(format!(
            "Thermal dx_mm must be finite and > 0 (got {})",
            cfg.dx_mm
        ));
    }
    if !cfg.ambient_c.is_finite() {
        return Err(format!(
            "Thermal ambient_c must be finite (got {})",
            cfg.ambient_c
        ));
    }
    Ok(n_cells)
}

fn pack_thermal_initial(cfg: &ThermalGpuConfig, n_cells: usize) -> (Vec<f32>, Vec<[f32; 4]>) {
    let mut t_init = Vec::with_capacity(n_cells);
    let mut props = Vec::with_capacity(n_cells);
    for i in 0..n_cells {
        let mask = cfg.solid_mask[i];
        let mask_f = match mask {
            0 => 0.0f32,
            1 => 1.0f32,
            _ => 2.0f32,
        };
        let t0 = if mask >= THERMAL_MASK_FIXED_TEMP {
            cfg.heat_src[i]
        } else {
            cfg.ambient_c
        };
        t_init.push(t0);
        props.push([cfg.conductivity[i], cfg.heat_src[i], cfg.h_conv[i], mask_f]);
    }
    (t_init, props)
}

fn thermal_jacobi_step_cpu(
    dims: [usize; 3],
    dx_m: f32,
    ambient_c: f32,
    props: &[[f32; 4]],
    t_in: &[f32],
    t_out: &mut [f32],
) {
    let [nx, ny, nz] = dims;
    let stride_z = nx * ny;
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                let idx = z * stride_z + y * nx + x;
                let p = props[idx];
                if p[3] < 0.5 {
                    t_out[idx] = ambient_c;
                    continue;
                }
                if p[3] >= 1.5 {
                    t_out[idx] = p[1];
                    continue;
                }

                let k_self = p[0].max(0.0);
                let q_self = p[1];
                let h_self = p[2].max(0.0);
                let g_conv = h_self * dx_m * dx_m;

                let mut sum_gt = q_self * dx_m * dx_m * dx_m;
                let mut sum_g = 0.0f32;

                let mut accum_neighbor = |nb_opt: Option<usize>| {
                    if let Some(nb) = nb_opt {
                        let np = props[nb];
                        if np[3] >= 0.5 {
                            let g = harmonic_k_cpu(k_self, np[0].max(0.0)) * dx_m;
                            sum_gt += g * t_in[nb];
                            sum_g += g;
                            return;
                        }
                    }
                    sum_gt += g_conv * ambient_c;
                    sum_g += g_conv;
                };

                accum_neighbor(if x > 0 { Some(idx - 1) } else { None });
                accum_neighbor(if x + 1 < nx { Some(idx + 1) } else { None });
                accum_neighbor(if y > 0 { Some(idx - nx) } else { None });
                accum_neighbor(if y + 1 < ny { Some(idx + nx) } else { None });
                accum_neighbor(if z > 0 { Some(idx - stride_z) } else { None });
                accum_neighbor(if z + 1 < nz {
                    Some(idx + stride_z)
                } else {
                    None
                });

                if sum_g > 1e-24 {
                    t_out[idx] = sum_gt / sum_g;
                } else {
                    t_out[idx] = t_in[idx];
                }
            }
        }
    }
}

fn finalize_thermal_result(
    cfg: &ThermalGpuConfig,
    backend: ComputeBackend,
    props: &[[f32; 4]],
    temp_c: Vec<f32>,
) -> ThermalGpuResult {
    let nx = cfg.nx as usize;
    let ny = cfg.ny as usize;
    let nz = cfg.nz as usize;
    let dx_m = cfg.dx_mm * 1e-3;

    // One diagnostic Jacobi pass on the returned field computes the exact steady-state residual.
    let mut t_next = vec![0.0f32; temp_c.len()];
    thermal_jacobi_step_cpu(
        [nx, ny, nz],
        dx_m,
        cfg.ambient_c,
        props,
        &temp_c,
        &mut t_next,
    );

    let mut max_solid = f32::NEG_INFINITY;
    let mut min_solid = f32::INFINITY;
    let mut max_all = f32::NEG_INFINITY;
    let mut min_all = f32::INFINITY;
    let mut residual = 0.0f32;

    for (i, &t) in temp_c.iter().enumerate() {
        if t > max_all {
            max_all = t;
        }
        if t < min_all {
            min_all = t;
        }
        if cfg.solid_mask[i] != THERMAL_MASK_AIR {
            if t > max_solid {
                max_solid = t;
            }
            if t < min_solid {
                min_solid = t;
            }
            let r = (t_next[i] - t).abs();
            if r > residual {
                residual = r;
            }
        }
    }

    let (min_temp_c, max_temp_c) = if max_solid.is_finite() && min_solid.is_finite() {
        (min_solid, max_solid)
    } else {
        (min_all, max_all)
    };

    ThermalGpuResult {
        backend,
        temp_c,
        max_temp_c,
        min_temp_c,
        residual,
    }
}

fn run_thermal_jacobi_gpu(
    ctx: &GpuComputeCtx,
    cfg: &ThermalGpuConfig,
) -> Result<ThermalGpuResult, String> {
    use rune_gpu::{
        BindGroupDescriptor, BindGroupEntry, BufferDescriptor, BufferUsages, ComputePassDescriptor,
    };

    let n_cells = validate_thermal_config(cfg)?;
    let (t_init, props) = pack_thermal_initial(cfg, n_cells);

    if cfg.steps == 0 {
        return Ok(finalize_thermal_result(
            cfg,
            ComputeBackend::WgpuGpu,
            &props,
            t_init,
        ));
    }

    let _guard = COMPUTE_SUBMIT_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());

    let t_bytes = (n_cells * std::mem::size_of::<f32>()) as u64;
    let props_bytes = (n_cells * std::mem::size_of::<[f32; 4]>()) as u64;

    let uniforms = pack_thermal_uniforms(cfg.nx, cfg.ny, cfg.nz, cfg.dx_mm * 1e-3, cfg.ambient_c);

    let u_buf = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_thermal_uniforms"),
        size: std::mem::size_of::<[u32; 8]>() as u64,
        usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let t_buf_a = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_thermal_t_a"),
        size: t_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    let t_buf_b = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_thermal_t_b"),
        size: t_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    let props_buf = ctx.device.create_buffer(&BufferDescriptor {
        label: Some("parts_thermal_props"),
        size: props_bytes,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    ctx.queue
        .write_buffer(&u_buf, 0, bytemuck::cast_slice(&uniforms));
    ctx.queue
        .write_buffer(&t_buf_a, 0, bytemuck::cast_slice(&t_init));
    ctx.queue
        .write_buffer(&props_buf, 0, bytemuck::cast_slice(&props));

    let bg_ab = ctx.device.create_bind_group(&BindGroupDescriptor {
        label: Some("parts_thermal_bg_ab"),
        layout: &ctx.thermal_bgl,
        entries: &[
            BindGroupEntry {
                binding: 0,
                resource: u_buf.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 1,
                resource: t_buf_a.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 2,
                resource: t_buf_b.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 3,
                resource: props_buf.as_entire_binding(),
            },
        ],
    });
    let bg_ba = ctx.device.create_bind_group(&BindGroupDescriptor {
        label: Some("parts_thermal_bg_ba"),
        layout: &ctx.thermal_bgl,
        entries: &[
            BindGroupEntry {
                binding: 0,
                resource: u_buf.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 1,
                resource: t_buf_b.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 2,
                resource: t_buf_a.as_entire_binding(),
            },
            BindGroupEntry {
                binding: 3,
                resource: props_buf.as_entire_binding(),
            },
        ],
    });

    let wg_x = cfg.nx.div_ceil(4);
    let wg_y = cfg.ny.div_ceil(4);
    let wg_z = cfg.nz.div_ceil(4);

    const CHUNK_STEPS: u32 = 128;
    let mut step = 0u32;
    while step < cfg.steps {
        let end = (step + CHUNK_STEPS).min(cfg.steps);
        let mut enc = ctx.device.create_command_encoder(&Default::default());
        for s in step..end {
            let mut pass = enc.begin_compute_pass(&ComputePassDescriptor {
                label: Some("parts_thermal_jacobi_step"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&ctx.thermal_pipeline);
            let bg = if s % 2 == 0 { &bg_ab } else { &bg_ba };
            pass.set_bind_group(0, bg, &[]);
            pass.dispatch_workgroups(wg_x, wg_y, wg_z);
        }
        ctx.queue.submit([enc.finish()]);
        step = end;
    }

    // After `steps` iterations (0-indexed: even writes t_buf_b, odd writes t_buf_a):
    // odd total `steps` -> final output is in t_buf_b; even total `steps` -> t_buf_a.
    let final_buf = if cfg.steps % 2 == 1 {
        &t_buf_b
    } else {
        &t_buf_a
    };
    let raw = readback_buffer_bytes(&ctx.device, &ctx.queue, final_buf, t_bytes)?;
    let temp_c: Vec<f32> = bytemuck::cast_slice(&raw).to_vec();
    Ok(finalize_thermal_result(
        cfg,
        ComputeBackend::WgpuGpu,
        &props,
        temp_c,
    ))
}

/// Pure-Rust CPU reference implementation of the 3D 7-point finite-volume Jacobi thermal
/// conduction + convection solver, matching [`THERMAL_JACOBI_WGSL`] operation-for-operation.
pub fn run_thermal_jacobi_cpu(cfg: &ThermalGpuConfig) -> Result<ThermalGpuResult, String> {
    let n_cells = validate_thermal_config(cfg)?;
    let (mut t_in, props) = pack_thermal_initial(cfg, n_cells);
    let mut t_out = vec![0.0f32; n_cells];

    let nx = cfg.nx as usize;
    let ny = cfg.ny as usize;
    let nz = cfg.nz as usize;
    let dx_m = cfg.dx_mm * 1e-3;

    for _step in 0..cfg.steps {
        thermal_jacobi_step_cpu([nx, ny, nz], dx_m, cfg.ambient_c, &props, &t_in, &mut t_out);
        std::mem::swap(&mut t_in, &mut t_out);
    }

    Ok(finalize_thermal_result(
        cfg,
        ComputeBackend::CpuFallback,
        &props,
        t_in,
    ))
}
