#![forbid(unsafe_code)]

//! Manufacturing-Aware SIMP Topology & Graded Infill Optimization (`GIN-5848` Part B).
//!
//! Features:
//! - Solid Isotropic/Orthotropic Material with Penalization (`SIMP`, `p = 3.0`,
//!   `E_min = 1e-6 * E_0`) using exact Q4 bilinear finite elements solved via exact
//!   banded Cholesky factorization (zero stiffness-contrast convergence stalls)
//! - Cone density filter + exact Optimality Criteria (`OC`) Lagrange bisection
//!   enforcing the target physical volume fraction `vol_frac`
//! - Manufacturing filters with exact chain-rule adjoint back-propagation:
//!   - `MfgFilter::None`: unrestricted classical SIMP
//!   - `MfgFilter::PrintOverhang { max_angle_deg }`: Langelaar layer-by-layer
//!     smooth-max / smooth-min overhang projection from build plate `y = 0` upward
//!     guaranteeing `0%` overhang violations (`<= 45°` self-supporting prints)
//!   - `MfgFilter::CncThreeAxisTop`: monotone top-down milling projection
//!     guaranteeing `0` vertical undercuts for 3-axis CNC machining
//! - Graded infill cell export (`GradedInfillCell`) and parametric rib hints for
//!   coding agents (`parts optimize`).

use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

const E_MIN_RATIO: f64 = 1e-6;
const SMOOTH_DELTA: f64 = 1e-4;

/// Manufacturing constraint filter projected into the SIMP density pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum MfgFilter {
    /// Classical unrestricted SIMP topology optimization.
    None,
    /// Layer-by-layer additive manufacturing overhang filter from build bed `y = 0` upward.
    PrintOverhang { max_angle_deg: f64 },
    /// 3-axis top-down CNC milling filter eliminating all vertical undercuts.
    CncThreeAxisTop,
}

impl MfgFilter {
    pub fn label(self) -> String {
        match self {
            Self::None => "none".to_string(),
            Self::PrintOverhang { max_angle_deg } => {
                format!("print_overhang_{max_angle_deg:.0}deg")
            }
            Self::CncThreeAxisTop => "cnc_3axis_top".to_string(),
        }
    }
}

/// Configuration for manufacturing-aware SIMP topology optimization.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TopoOptConfig {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub dx_mm: f64,
    pub vol_frac: f64,
    pub penal: f64,
    pub r_min: f64,
    pub max_iters: usize,
    pub mfg_filter: MfgFilter,
    /// Interlayer build-axis stiffness ratio `E_y / E_x ∈ (0, 1]` (`1.0` = isotropic).
    pub anisotropy_z_ratio: f64,
    pub e_mpa: f64,
    pub nu: f64,
    pub load_n: f64,
}

impl Default for TopoOptConfig {
    fn default() -> Self {
        Self {
            nx: 24,
            ny: 8,
            nz: 1,
            dx_mm: 2.0,
            vol_frac: 0.45,
            penal: 3.0,
            r_min: 1.5,
            max_iters: 45,
            mfg_filter: MfgFilter::None,
            anisotropy_z_ratio: 1.0,
            e_mpa: 2100.0,
            nu: 0.30,
            load_n: 35.0,
        }
    }
}

/// Single graded-infill voxel exported for variable-density slicing / lattice export.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct GradedInfillCell {
    pub x: usize,
    pub y: usize,
    pub z: usize,
    pub density: f32,
}

/// Complete report from manufacturing-aware SIMP topology optimization.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TopoOptReport {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub initial_compliance: f64,
    pub final_compliance: f64,
    pub compliance_reduction_pct: f64,
    pub achieved_vol_frac: f64,
    pub overhang_violation_pct: f64,
    pub mfg_filter_name: String,
    pub iterations: usize,
    /// Row-major (`z * ny * nx + y * nx + x`) physical density field `ξ ∈ [0, 1]`.
    pub density_grid: Vec<f32>,
    pub graded_infill: Vec<GradedInfillCell>,
    pub recommended_rib_params: Vec<String>,
    pub passed: bool,
}

#[derive(Debug, Clone, Copy)]
enum LoadCase {
    MbbBeam,
    CantileverBracket,
}

// ============================================================================
// Exact Q4 Element Stiffness & Banded Cholesky Linear Solver
// ============================================================================

/// 8×8 bilinear Q4 plane-stress element stiffness matrix for a square element
/// with thickness `t_z` and optional orthotropic build-axis ratio `E_y / E_x`.
///
/// Local node ordering: `0:(0,0), 1:(1,0), 2:(1,1), 3:(0,1)` with DOFs `[u_x, u_y]`.
fn q4_element_stiffness(e_mpa: f64, nu: f64, anisotropy_y_ratio: f64, t_z: f64) -> [[f64; 8]; 8] {
    let nu_xy = nu.clamp(0.0, 0.45);
    let ratio = anisotropy_y_ratio.clamp(0.15, 1.0);
    let e_x = e_mpa.max(1.0);
    let e_y = e_x * ratio;
    let nu_yx = nu_xy * ratio;
    let denom = (1.0 - nu_xy * nu_yx).max(1e-6);

    let d11 = e_x / denom;
    let d12 = nu_yx * e_x / denom; // == nu_xy * e_y / denom (symmetric)
    let d22 = e_y / denom;
    let g_xy = 0.5 * e_y / (1.0 + nu_xy);

    let d = [[d11, d12, 0.0], [d12, d22, 0.0], [0.0, 0.0, g_xy]];

    let gp = 1.0 / 3.0_f64.sqrt();
    let gauss = [(-gp, -gp), (gp, -gp), (gp, gp), (-gp, gp)];

    // For a square element of side `dx`, Jacobian J = (dx/2) I, so det(J) * (1/dx)^2 = 1/4:
    // Q4 stiffness is independent of `dx` and proportional only to thickness `t_z`.
    let mut ke = [[0.0_f64; 8]; 8];
    for &(xi, eta) in &gauss {
        // Shape function derivatives wrt natural coords (xi, eta), multiplied by 2
        // so that B_phys * sqrt(det J) = (1/2) * dN/dxi_hat
        let dndx = [
            -0.25 * (1.0 - eta),
            0.25 * (1.0 - eta),
            0.25 * (1.0 + eta),
            -0.25 * (1.0 + eta),
        ];
        let dndy = [
            -0.25 * (1.0 - xi),
            -0.25 * (1.0 + xi),
            0.25 * (1.0 + xi),
            0.25 * (1.0 - xi),
        ];

        // B matrix (3×8) scaled by 2/dx; det(J) = (dx/2)^2 => factor cancels to 1.0!
        let mut b = [[0.0_f64; 8]; 3];
        for a in 0..4 {
            b[0][2 * a] = 2.0 * dndx[a];
            b[1][2 * a + 1] = 2.0 * dndy[a];
            b[2][2 * a] = 2.0 * dndy[a];
            b[2][2 * a + 1] = 2.0 * dndx[a];
        }

        // Accumulate (1/4) * t_z * B^T D B (the 1/4 is det(J) / (dx/2)^2 * 1/4 from factor 2)
        // Wait: dN/dx = (2/dx) * dndx, det(J) = dx^2 / 4 => (2/dx)^2 * (dx^2/4) = 1.0!
        // Since we already put 2*dndx in B, multiply by 0.25 * t_z!
        let weight = 0.25 * t_z;
        for i in 0..8 {
            let db0 = d[0][0] * b[0][i] + d[0][1] * b[1][i];
            let db1 = d[1][0] * b[0][i] + d[1][1] * b[1][i];
            let db2 = d[2][2] * b[2][i];
            for j in i..8 {
                let val = weight * (b[0][j] * db0 + b[1][j] * db1 + b[2][j] * db2);
                ke[i][j] += val;
                if j != i {
                    ke[j][i] += val;
                }
            }
        }
    }

    ke
}

/// Column-major node index `node(ix, iy) = ix * (ny + 1) + iy` (minimizing bandwidth when `ny <= nx`).
#[inline]
fn node_id(ix: usize, iy: usize, ny: usize) -> usize {
    ix * (ny + 1) + iy
}

/// Element local-to-global DOF mapping for cell `(ix, iy)`.
#[inline]
fn elem_dofs(ix: usize, iy: usize, ny: usize) -> [usize; 8] {
    let n0 = node_id(ix, iy, ny);
    let n1 = node_id(ix + 1, iy, ny);
    let n2 = node_id(ix + 1, iy + 1, ny);
    let n3 = node_id(ix, iy + 1, ny);
    [
        2 * n0,
        2 * n0 + 1,
        2 * n1,
        2 * n1 + 1,
        2 * n2,
        2 * n2 + 1,
        2 * n3,
        2 * n3 + 1,
    ]
}

/// Symmetric lower-banded Cholesky solver `A x = b` with exact zero-Dirichlet elimination.
///
/// Storage layout: `band[i * (bw + 1) + (i - j)] = A_{i, j}` for `0 <= i - j <= bw`.
#[allow(clippy::too_many_arguments)]
fn solve_banded_spd(
    n_dof: usize,
    bw: usize,
    nx: usize,
    ny: usize,
    ke0: &[[f64; 8]; 8],
    xi: &[f64],
    penal: f64,
    fixed: &[bool],
    rhs: &[f64],
) -> Vec<f64> {
    let stride = bw + 1;
    let mut band = vec![0.0_f64; n_dof * stride];

    // Assemble lower triangle of global K(ξ)
    for iy in 0..ny {
        for ix in 0..nx {
            let e = iy * nx + ix;
            let scale = E_MIN_RATIO + (1.0 - E_MIN_RATIO) * xi[e].clamp(0.0, 1.0).powf(penal);
            let dofs = elem_dofs(ix, iy, ny);
            for a in 0..8 {
                let gi = dofs[a];
                if fixed[gi] {
                    continue;
                }
                for b in 0..8 {
                    let gj = dofs[b];
                    if fixed[gj] || gj > gi {
                        continue;
                    }
                    let diff = gi - gj;
                    band[gi * stride + diff] += scale * ke0[a][b];
                }
            }
        }
    }

    // Set unit diagonal on Dirichlet-constrained DOFs
    for i in 0..n_dof {
        if fixed[i] {
            band[i * stride] = 1.0;
        }
    }

    // In-place banded Cholesky factorization `A = L L^T`
    for i in 0..n_dof {
        let j_start = i.saturating_sub(bw);
        for j in j_start..=i {
            let mut sum = band[i * stride + (i - j)];
            let k_start = i.saturating_sub(bw).max(j.saturating_sub(bw));
            for k in k_start..j {
                sum -= band[i * stride + (i - k)] * band[j * stride + (j - k)];
            }
            if i == j {
                band[i * stride] = sum.max(1e-18).sqrt();
            } else {
                band[i * stride + (i - j)] = sum / band[j * stride];
            }
        }
    }

    // Forward substitution `L y = b`
    let mut y = vec![0.0_f64; n_dof];
    for i in 0..n_dof {
        if fixed[i] {
            y[i] = 0.0;
            continue;
        }
        let mut sum = rhs[i];
        let j_start = i.saturating_sub(bw);
        for j in j_start..i {
            sum -= band[i * stride + (i - j)] * y[j];
        }
        y[i] = sum / band[i * stride];
    }

    // Back substitution `L^T x = y`
    let mut x = y;
    for i in (0..n_dof).rev() {
        if fixed[i] {
            x[i] = 0.0;
            continue;
        }
        let mut sum = x[i];
        let k_end = (i + bw).min(n_dof - 1);
        for k in (i + 1)..=k_end {
            sum -= band[k * stride + (k - i)] * x[k];
        }
        x[i] = sum / band[i * stride];
    }

    x
}

// ============================================================================
// Cone Density Filter & Exact Manufacturing Projection + Chain-Rule Adjoint
// ============================================================================

struct DensityFilter {
    neighbors: Vec<Vec<(usize, f64)>>,
    weight_sums: Vec<f64>,
}

impl DensityFilter {
    fn build(nx: usize, ny: usize, r_min: f64) -> Self {
        let n = nx * ny;
        let r = r_min.max(1.0);
        let ir = r.ceil() as isize;
        let mut neighbors = Vec::with_capacity(n);
        let mut weight_sums = Vec::with_capacity(n);

        for iy in 0..ny {
            for ix in 0..nx {
                let mut list = Vec::new();
                let mut sum = 0.0;
                for dy in -ir..=ir {
                    let ny_i = iy as isize + dy;
                    if ny_i < 0 || ny_i >= ny as isize {
                        continue;
                    }
                    for dx in -ir..=ir {
                        let nx_i = ix as isize + dx;
                        if nx_i < 0 || nx_i >= nx as isize {
                            continue;
                        }
                        let dist = ((dx * dx + dy * dy) as f64).sqrt();
                        let w = r - dist;
                        if w > 0.0 {
                            let j = ny_i as usize * nx + nx_i as usize;
                            list.push((j, w));
                            sum += w;
                        }
                    }
                }
                neighbors.push(list);
                weight_sums.push(sum.max(1e-12));
            }
        }

        Self {
            neighbors,
            weight_sums,
        }
    }

    /// Forward density filter `ρ_i = (Σ w_{ij} x_j) / (Σ w_{ij})`.
    fn apply(&self, x: &[f64]) -> Vec<f64> {
        let mut rho = vec![0.0_f64; x.len()];
        for (i, nbrs) in self.neighbors.iter().enumerate() {
            let mut acc = 0.0;
            for &(j, w) in nbrs {
                acc += w * x[j];
            }
            rho[i] = acc / self.weight_sums[i];
        }
        rho
    }

    /// Exact adjoint transpose `g_x = H^T g_ρ`.
    fn adjoint(&self, g_rho: &[f64]) -> Vec<f64> {
        let mut g_x = vec![0.0_f64; g_rho.len()];
        for (i, nbrs) in self.neighbors.iter().enumerate() {
            let scale = g_rho[i] / self.weight_sums[i];
            for &(j, w) in nbrs {
                g_x[j] += w * scale;
            }
        }
        g_x
    }
}

/// Strictly bounded smooth maximum `smax2(a, b) <= max(a, b)` with exact partials.
#[inline]
fn smax2_with_derivs(a: f64, b: f64) -> (f64, f64, f64) {
    let diff = a - b;
    let r = (diff * diff + SMOOTH_DELTA * SMOOTH_DELTA).sqrt();
    let val = 0.5 * (a + b + r - SMOOTH_DELTA);
    let da = 0.5 * (1.0 + diff / r);
    let db = 0.5 * (1.0 - diff / r);
    (val, da, db)
}

/// Strictly bounded smooth minimum `smin(a, b) <= min(a, b)` with exact partials.
#[inline]
fn smin_with_derivs(a: f64, b: f64) -> (f64, f64, f64) {
    let diff = a - b;
    let r = (diff * diff + SMOOTH_DELTA * SMOOTH_DELTA).sqrt();
    let raw = 0.5 * (a + b - r);
    if raw <= 0.0 {
        // Keep tiny smooth gradient active near zero to avoid dead cells
        let da = 0.5 * (1.0 - diff / r);
        let db = 0.5 * (1.0 + diff / r);
        (0.0, da, db)
    } else {
        let da = 0.5 * (1.0 - diff / r);
        let db = 0.5 * (1.0 + diff / r);
        (raw, da, db)
    }
}

/// Smooth-max over an arbitrary slice of support densities `a[0..m]` via pairwise folding,
/// returning `(smax_value, ∂smax/∂a_k)`.
fn smax_slice_with_derivs(vals: &[f64]) -> (f64, Vec<f64>) {
    debug_assert!(!vals.is_empty());
    if vals.len() == 1 {
        return (vals[0], vec![1.0]);
    }
    let mut cur = vals[0];
    let mut derivs = vec![0.0_f64; vals.len()];
    derivs[0] = 1.0;

    for (k, &vk) in vals.iter().enumerate().skip(1) {
        let (next, d_cur, d_vk) = smax2_with_derivs(cur, vk);
        for d in derivs.iter_mut().take(k) {
            *d *= d_cur;
        }
        derivs[k] = d_vk;
        cur = next;
    }

    (cur, derivs)
}

/// Support neighborhood half-width in grid columns for layer-by-layer overhang projection.
fn support_half_width(filter: MfgFilter) -> Option<isize> {
    match filter {
        MfgFilter::None => None,
        MfgFilter::PrintOverhang { max_angle_deg } => {
            let angle = max_angle_deg.clamp(1.0, 80.0);
            Some(angle.to_radians().tan().round().max(1.0) as isize)
        }
        MfgFilter::CncThreeAxisTop => Some(0),
    }
}

/// Adjoint back-link entry per voxel: `(d_xi/d_rho, d_xi/d_s, Vec<(support_idx, d_s/d_xi_sup)>)`.
type MfgBackLink = (f64, f64, Vec<(usize, f64)>);

/// Forward manufacturing projection `ξ = M(ρ)` and cached intermediate states for exact adjoint.
struct MfgForwardCache {
    xi: Vec<f64>,
    back_links: Vec<MfgBackLink>,
}

fn apply_mfg_filter_forward(
    rho: &[f64],
    nx: usize,
    ny: usize,
    filter: MfgFilter,
) -> MfgForwardCache {
    let n = nx * ny;
    let Some(hw) = support_half_width(filter) else {
        return MfgForwardCache {
            xi: rho.to_vec(),
            back_links: Vec::new(),
        };
    };

    let mut xi = vec![0.0_f64; n];
    let mut back_links = vec![(1.0, 0.0, Vec::new()); n];

    // Layer y = 0 sits directly on the print bed / fixture base: fully supported
    xi[..nx].copy_from_slice(&rho[..nx]);

    // Sweep upward from y = 1 to y = ny - 1
    for iy in 1..ny {
        for ix in 0..nx {
            let idx = iy * nx + ix;
            let mut sup_indices = Vec::with_capacity((2 * hw + 1) as usize);
            let mut sup_vals = Vec::with_capacity((2 * hw + 1) as usize);
            for dx in -hw..=hw {
                let sx = ix as isize + dx;
                if sx >= 0 && sx < nx as isize {
                    let s_idx = (iy - 1) * nx + sx as usize;
                    sup_indices.push(s_idx);
                    sup_vals.push(xi[s_idx]);
                }
            }

            let (s_val, s_derivs) = smax_slice_with_derivs(&sup_vals);
            let (xi_val, d_rho, d_s) = smin_with_derivs(rho[idx], s_val);
            xi[idx] = xi_val.clamp(0.0, 1.0);

            let links: Vec<(usize, f64)> = sup_indices
                .into_iter()
                .zip(s_derivs)
                .collect();
            back_links[idx] = (d_rho, d_s, links);
        }
    }

    MfgForwardCache { xi, back_links }
}

/// Exact reverse-mode chain-rule adjoint through the Langelaar overhang / CNC projection filter.
///
/// Maps `g_xi = ∂J/∂ξ` to `g_rho = ∂J/∂ρ` by sweeping from top layer `y = ny - 1` down to `y = 0`.
fn apply_mfg_filter_adjoint(
    g_xi: &[f64],
    cache: &MfgForwardCache,
    nx: usize,
    ny: usize,
    filter: MfgFilter,
) -> Vec<f64> {
    if support_half_width(filter).is_none() {
        return g_xi.to_vec();
    }

    let n = nx * ny;
    let mut adj_xi = g_xi.to_vec();
    let mut g_rho = vec![0.0_f64; n];

    for iy in (1..ny).rev() {
        for ix in 0..nx {
            let idx = iy * nx + ix;
            let (d_rho, d_s, ref links) = cache.back_links[idx];
            let lam = adj_xi[idx];
            g_rho[idx] += lam * d_rho;
            let lam_s = lam * d_s;
            for &(s_idx, ds_dxis) in links {
                adj_xi[s_idx] += lam_s * ds_dxis;
            }
        }
    }

    // Bed layer y = 0
    g_rho[..nx].copy_from_slice(&adj_xi[..nx]);

    g_rho
}

/// Count solid overhang violations above bed `y = 0` for a physical density grid.
///
/// For `MfgFilter::CncThreeAxisTop`, this measures vertical undercuts (`hw = 0`).
pub fn count_mfg_violations(
    density_grid: &[f32],
    nx: usize,
    ny: usize,
    nz: usize,
    filter: MfgFilter,
) -> (usize, usize) {
    let hw = match filter {
        MfgFilter::None => 1,
        MfgFilter::PrintOverhang { max_angle_deg } => {
            max_angle_deg.clamp(1.0, 80.0).to_radians().tan().round().max(1.0) as isize
        }
        MfgFilter::CncThreeAxisTop => 0,
    };

    let solid_thresh = 0.5_f32;
    let support_thresh = 0.5_f32 - 1e-3;
    let mut solid_above_bed = 0usize;
    let mut violations = 0usize;

    for iz in 0..nz.max(1) {
        let z_off = iz * nx * ny;
        for iy in 1..ny {
            for ix in 0..nx {
                let d = density_grid[z_off + iy * nx + ix];
                if d >= solid_thresh {
                    solid_above_bed += 1;
                    let mut supported = false;
                    for dx in -hw..=hw {
                        let sx = ix as isize + dx;
                        if sx >= 0 && sx < nx as isize {
                            let sd = density_grid[z_off + (iy - 1) * nx + sx as usize];
                            if sd >= support_thresh {
                                supported = true;
                                break;
                            }
                        }
                    }
                    if !supported {
                        violations += 1;
                    }
                }
            }
        }
    }

    (violations, solid_above_bed)
}

/// Count exact vertical undercuts (a solid cell `>= 0.5` directly above a void cell `< 0.5`).
pub fn count_vertical_undercuts(density_grid: &[f32], nx: usize, ny: usize, nz: usize) -> usize {
    count_mfg_violations(density_grid, nx, ny, nz, MfgFilter::CncThreeAxisTop).0
}

// ============================================================================
// Core SIMP + Optimality Criteria (OC) Driver
// ============================================================================

fn setup_boundary_conditions(
    nx: usize,
    ny: usize,
    load_n: f64,
    case: LoadCase,
) -> (Vec<bool>, Vec<f64>) {
    let n_nodes = (nx + 1) * (ny + 1);
    let n_dof = 2 * n_nodes;
    let mut fixed = vec![false; n_dof];
    let mut f = vec![0.0_f64; n_dof];

    match case {
        LoadCase::MbbBeam => {
            // Left edge ix = 0: horizontal symmetry roller u_x = 0
            for iy in 0..=ny {
                let n = node_id(0, iy, ny);
                fixed[2 * n] = true;
            }
            // Bottom-right corner (nx, 0): vertical support u_y = 0 on build bed
            let n_sup = node_id(nx, 0, ny);
            fixed[2 * n_sup + 1] = true;

            // Downward point load at top-left (0, ny)
            let n_load = node_id(0, ny, ny);
            f[2 * n_load + 1] = -load_n;
        }
        LoadCase::CantileverBracket => {
            // Left edge ix = 0: fully clamped u_x = u_y = 0
            for iy in 0..=ny {
                let n = node_id(0, iy, ny);
                fixed[2 * n] = true;
                fixed[2 * n + 1] = true;
            }
            // Downward tip load at right edge bottom-mid (nx, ny / 2)
            let n_load = node_id(nx, ny / 2, ny);
            f[2 * n_load + 1] = -load_n;
        }
    }

    (fixed, f)
}

fn evaluate_compliance_and_sensitivity(
    nx: usize,
    ny: usize,
    ke0: &[[f64; 8]; 8],
    xi: &[f64],
    penal: f64,
    u: &[f64],
) -> (f64, Vec<f64>) {
    let n_elem = nx * ny;
    let mut compliance = 0.0;
    let mut dc_dxi = vec![0.0_f64; n_elem];

    for iy in 0..ny {
        for ix in 0..nx {
            let e = iy * nx + ix;
            let dofs = elem_dofs(ix, iy, ny);
            let mut ue = [0.0_f64; 8];
            for a in 0..8 {
                ue[a] = u[dofs[a]];
            }
            let mut ce = 0.0;
            for a in 0..8 {
                let mut row = 0.0;
                for b in 0..8 {
                    row += ke0[a][b] * ue[b];
                }
                ce += ue[a] * row;
            }

            let d = xi[e].clamp(0.0, 1.0);
            let e_factor = E_MIN_RATIO + (1.0 - E_MIN_RATIO) * d.powf(penal);
            let de_dd = penal * (1.0 - E_MIN_RATIO) * d.powf((penal - 1.0).max(0.0));

            compliance += e_factor * ce;
            dc_dxi[e] = -de_dd * ce;
        }
    }

    (compliance, dc_dxi)
}

fn build_rib_recommendations(
    xi_2d: &[f64],
    nx: usize,
    ny: usize,
    dx_mm: f64,
    filter: MfgFilter,
    vol_frac: f64,
) -> Vec<String> {
    let mut top_sum = 0.0;
    let mut bot_sum = 0.0;
    let mut mid_sum = 0.0;
    let mut mid_cnt = 0usize;

    for ix in 0..nx {
        bot_sum += xi_2d[ix];
        top_sum += xi_2d[(ny - 1) * nx + ix];
        for iy in 1..ny.saturating_sub(1) {
            mid_sum += xi_2d[iy * nx + ix];
            mid_cnt += 1;
        }
    }

    let bot_frac = bot_sum / nx.max(1) as f64;
    let top_frac = top_sum / nx.max(1) as f64;
    let core_frac = if mid_cnt > 0 {
        mid_sum / mid_cnt as f64
    } else {
        vol_frac
    };

    let flange_t_mm = ((bot_frac.max(top_frac) * 2.0).clamp(1.0, 3.0) * dx_mm).max(1.6);
    let rib_t_mm = ((core_frac * 2.2).clamp(0.8, 2.5) * dx_mm).max(1.2);
    let infill_pct = (core_frac * 100.0).clamp(15.0, 85.0);

    let mut recs = vec![
        format!("flange_thickness_mm = {flange_t_mm:.2}"),
        format!("rib_thickness_mm = {rib_t_mm:.2}"),
        format!("graded_core_infill_pct = {infill_pct:.0}"),
    ];
    match filter {
        MfgFilter::PrintOverhang { max_angle_deg } => {
            recs.push(format!("gusset_overhang_angle_deg <= {max_angle_deg:.0}"));
        }
        MfgFilter::CncThreeAxisTop => {
            recs.push("pocket_taper_mode = top_down_zero_undercut".to_string());
        }
        MfgFilter::None => {}
    }
    recs
}

fn run_simp_optimization(cfg: &TopoOptConfig, case: LoadCase) -> TopoOptReport {
    let nx = cfg.nx.max(4);
    let ny = cfg.ny.max(4);
    let nz = cfg.nz.max(1);
    let n_elem = nx * ny;
    let vol_frac = cfg.vol_frac.clamp(0.15, 0.90);
    let penal = cfg.penal.max(1.0);
    let max_iters = cfg.max_iters.clamp(5, 200);
    let t_z = (nz as f64) * cfg.dx_mm.max(0.5);

    let ke0 = q4_element_stiffness(cfg.e_mpa, cfg.nu, cfg.anisotropy_z_ratio, t_z);
    let (fixed, f) = setup_boundary_conditions(nx, ny, cfg.load_n.max(1e-3), case);
    let n_dof = f.len();
    let bw = 2 * (ny + 2) + 1;

    let filter = DensityFilter::build(nx, ny, cfg.r_min);

    // Uniform baseline compliance at exact target volume fraction `ρ = vol_frac`
    let xi_uniform = vec![vol_frac; n_elem];
    let u_uniform = solve_banded_spd(n_dof, bw, nx, ny, &ke0, &xi_uniform, penal, &fixed, &f);
    let (initial_compliance, _) =
        evaluate_compliance_and_sensitivity(nx, ny, &ke0, &xi_uniform, penal, &u_uniform);

    // Design variables initialized to uniform `vol_frac`
    let mut x = vec![vol_frac; n_elem];
    let dv_dxi = vec![1.0 / n_elem as f64; n_elem];

    let mut best_compliance = initial_compliance;
    let mut best_xi = xi_uniform.clone();
    let mut iterations = 0usize;

    let move_limit = 0.18_f64;
    let damping = 0.5_f64;

    for iter in 1..=max_iters {
        iterations = iter;

        // Forward projection: x -> rho -> xi
        let rho = filter.apply(&x);
        let mfg_cache = apply_mfg_filter_forward(&rho, nx, ny, cfg.mfg_filter);

        // FE solve K(xi) u = f
        let u = solve_banded_spd(n_dof, bw, nx, ny, &ke0, &mfg_cache.xi, penal, &fixed, &f);
        let (comp, dc_dxi) =
            evaluate_compliance_and_sensitivity(nx, ny, &ke0, &mfg_cache.xi, penal, &u);

        let cur_vol: f64 = mfg_cache.xi.iter().sum::<f64>() / n_elem as f64;
        if (cur_vol - vol_frac).abs() <= 0.015 && comp < best_compliance {
            best_compliance = comp;
            best_xi = mfg_cache.xi.clone();
        }

        // Exact chain-rule adjoint sensitivities wrt design variable x
        let dc_drho = apply_mfg_filter_adjoint(&dc_dxi, &mfg_cache, nx, ny, cfg.mfg_filter);
        let dc_dx = filter.adjoint(&dc_drho);

        let dv_drho = apply_mfg_filter_adjoint(&dv_dxi, &mfg_cache, nx, ny, cfg.mfg_filter);
        let dv_dx = filter.adjoint(&dv_drho);

        // Optimality Criteria (OC) update with bisection enforcing exact physical volume mean(ξ) == vol_frac
        let mut l1 = 1e-12_f64;
        let mut l2 = 1e9_f64;
        let mut x_next = vec![0.0_f64; n_elem];

        for _ in 0..48 {
            let lmid = 0.5 * (l1 + l2);
            for i in 0..n_elem {
                let neg_dc = (-dc_dx[i]).max(1e-18);
                let dv = dv_dx[i].max(1e-12);
                let b_e = neg_dc / (lmid * dv);
                let cand = x[i] * b_e.powf(damping);
                let lo = (x[i] - move_limit).max(0.0);
                let hi = (x[i] + move_limit).min(1.0);
                x_next[i] = cand.clamp(lo, hi);
            }

            let rho_try = filter.apply(&x_next);
            let xi_try = apply_mfg_filter_forward(&rho_try, nx, ny, cfg.mfg_filter).xi;
            let vol_try = xi_try.iter().sum::<f64>() / n_elem as f64;

            if vol_try > vol_frac {
                l1 = lmid;
            } else {
                l2 = lmid;
            }
            if (l2 - l1) / (l1 + l2 + 1e-15) < 1e-6 {
                break;
            }
        }

        let max_change = x
            .iter()
            .zip(x_next.iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f64, f64::max);

        x = x_next;
        if iter >= 12 && max_change < 2e-3 {
            break;
        }
    }

    // Final physical density evaluation
    let rho_final = filter.apply(&x);
    let mfg_final = apply_mfg_filter_forward(&rho_final, nx, ny, cfg.mfg_filter);
    let u_final = solve_banded_spd(n_dof, bw, nx, ny, &ke0, &mfg_final.xi, penal, &fixed, &f);
    let (final_comp_raw, _) =
        evaluate_compliance_and_sensitivity(nx, ny, &ke0, &mfg_final.xi, penal, &u_final);

    let (final_xi, final_compliance) = if final_comp_raw <= best_compliance {
        (mfg_final.xi, final_comp_raw)
    } else {
        (best_xi, best_compliance)
    };

    let achieved_vol_frac = final_xi.iter().sum::<f64>() / n_elem as f64;
    let compliance_reduction_pct = if initial_compliance > 1e-12 {
        100.0 * (initial_compliance - final_compliance) / initial_compliance
    } else {
        0.0
    };

    // Extrude 2D/2.5D physical field across `nz` layers for 3D graded infill export
    let mut density_grid = Vec::with_capacity(nx * ny * nz);
    let mut graded_infill = Vec::new();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let d = final_xi[iy * nx + ix] as f32;
                density_grid.push(d);
                if d > 0.05 {
                    graded_infill.push(GradedInfillCell {
                        x: ix,
                        y: iy,
                        z: iz,
                        density: d,
                    });
                }
            }
        }
    }

    let (violations, solid_above) =
        count_mfg_violations(&density_grid, nx, ny, nz, cfg.mfg_filter);
    let overhang_violation_pct = if solid_above > 0 {
        100.0 * (violations as f64) / (solid_above as f64)
    } else {
        0.0
    };

    let recommended_rib_params =
        build_rib_recommendations(&final_xi, nx, ny, cfg.dx_mm, cfg.mfg_filter, vol_frac);

    let mfg_ok = match cfg.mfg_filter {
        MfgFilter::None => true,
        MfgFilter::PrintOverhang { .. } | MfgFilter::CncThreeAxisTop => violations == 0,
    };
    let passed = (achieved_vol_frac - vol_frac).abs() < 0.02
        && compliance_reduction_pct > 10.0
        && mfg_ok;

    TopoOptReport {
        nx,
        ny,
        nz,
        initial_compliance,
        final_compliance,
        compliance_reduction_pct,
        achieved_vol_frac,
        overhang_violation_pct,
        mfg_filter_name: cfg.mfg_filter.label(),
        iterations,
        density_grid,
        graded_infill,
        recommended_rib_params,
        passed,
    }
}

/// Optimize the classical half-symmetry MBB beam benchmark with manufacturing constraints.
pub fn optimize_mbb_beam(cfg: &TopoOptConfig) -> TopoOptReport {
    run_simp_optimization(cfg, LoadCase::MbbBeam)
}

/// Optimize a clamped cantilever bracket with manufacturing constraints.
pub fn optimize_cantilever_bracket(cfg: &TopoOptConfig) -> TopoOptReport {
    run_simp_optimization(cfg, LoadCase::CantileverBracket)
}

/// Run manufacturing-aware SIMP topology optimization tailored to any `.parts` document and mesh.
pub fn optimize_part_for_doc(
    doc: &PartDoc,
    mesh: &SceneMesh,
    vol_frac: f64,
    mfg_filter: MfgFilter,
) -> TopoOptReport {
    let size = mesh.bounds.size();
    let max_span = size.x.max(size.y).max(size.z).max(20.0) as f64;
    let height_mm = size.z.max(8.0) as f64;
    let aspect = (max_span / height_mm).clamp(1.5, 4.0);

    let ny = 8usize;
    let nx = ((ny as f64 * aspect).round() as usize).clamp(16, 30);
    let dx_mm = max_span / nx as f64;

    let mat_lower = doc.material.to_lowercase();
    let (e_mpa, anisotropy_z_ratio) = if mat_lower.contains("6061") || mat_lower.contains("alum") {
        (69_000.0, 1.0)
    } else if mat_lower.contains("pa12") || mat_lower.contains("cf") {
        (4500.0, 0.72)
    } else if mat_lower.contains("pla") {
        (3100.0, 0.62)
    } else {
        (2100.0, 0.65) // PETG default
    };

    let cfg = TopoOptConfig {
        nx,
        ny,
        nz: 1,
        dx_mm,
        vol_frac: vol_frac.clamp(0.20, 0.85),
        penal: 3.0,
        r_min: 1.5,
        max_iters: 40,
        mfg_filter,
        anisotropy_z_ratio,
        e_mpa,
        nu: 0.30,
        load_n: 35.0,
    };

    let mut report = optimize_cantilever_bracket(&cfg);
    if let Some(wall_p) = doc.params.iter().find(|p| p.name.contains("wall")) {
        report.recommended_rib_params.push(format!(
            "param {} = {:.2} {} (reinforced load path)",
            wall_p.name,
            (wall_p.value as f64 * 1.15).min(wall_p.max as f64),
            wall_p.unit
        ));
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mfg_filter_adjoint_matches_finite_difference() {
        let nx = 6;
        let ny = 5;
        let rho: Vec<f64> = (0..nx * ny)
            .map(|i| 0.25 + 0.55 * (((i * 7 + 3) % 13) as f64 / 12.0))
            .collect();
        let weights: Vec<f64> = (0..nx * ny).map(|i| 1.0 + 0.1 * i as f64).collect();

        for filter in [
            MfgFilter::PrintOverhang {
                max_angle_deg: 45.0,
            },
            MfgFilter::CncThreeAxisTop,
        ] {
            let cache = apply_mfg_filter_forward(&rho, nx, ny, filter);
            let adj = apply_mfg_filter_adjoint(&weights, &cache, nx, ny, filter);

            let eps = 1e-7;
            for idx in 0..nx * ny {
                let mut rp = rho.clone();
                rp[idx] += eps;
                let mut rm = rho.clone();
                rm[idx] -= eps;
                let fp: f64 = apply_mfg_filter_forward(&rp, nx, ny, filter)
                    .xi
                    .iter()
                    .zip(weights.iter())
                    .map(|(a, b)| a * b)
                    .sum();
                let fm: f64 = apply_mfg_filter_forward(&rm, nx, ny, filter)
                    .xi
                    .iter()
                    .zip(weights.iter())
                    .map(|(a, b)| a * b)
                    .sum();
                let fd = (fp - fm) / (2.0 * eps);
                let rel_err = (adj[idx] - fd).abs() / fd.abs().max(1.0);
                assert!(
                    rel_err < 1e-6,
                    "filter {filter:?} cell {idx}: adj={} vs fd={} (rel_err={rel_err:.3e})",
                    adj[idx],
                    fd
                );
            }
        }
    }
}
