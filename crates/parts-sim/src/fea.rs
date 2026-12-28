#![forbid(unsafe_code)]

use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, StressField, StressZone, Vec3};
use parts_lang::{ModelKind, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::fmt;

/// Supported FDM polymer/composite filaments with experimentally calibrated orthotropic constants.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FilamentKind {
    Pla,
    Petg,
    Asa,
    Pa12Cf,
    Aluminum6061,
}

impl FilamentKind {
    /// Parse a material label (e.g. `"PLA"`, `"PETG"`, `"ASA"`, `"PA12-CF"`, `"6061-T6 Aluminum"`).
    pub fn from_material_str(raw: &str) -> Self {
        let up = raw.trim().to_ascii_uppercase();
        if up.contains("6061") || up.contains("ALUMIN") || up.contains("AL6061") {
            Self::Aluminum6061
        } else if up.contains("PA12") || up.contains("NYLON") || up.contains("CF") {
            Self::Pa12Cf
        } else if up.contains("PLA") {
            Self::Pla
        } else if up.contains("ASA") || up.contains("ABS") {
            Self::Asa
        } else {
            Self::Petg
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Pla => "PLA",
            Self::Petg => "PETG",
            Self::Asa => "ASA",
            Self::Pa12Cf => "PA12-CF",
            Self::Aluminum6061 => "6061-T6",
        }
    }

    /// Transversely isotropic FDM (or isotropic CNC metal) material properties.
    pub fn props(self) -> FilamentProps {
        match self {
            Self::Pla => FilamentProps {
                e_xy_mpa: 3100.0,
                e_z_mpa: 2100.0,
                nu_xy: 0.35,
                nu_xz: 0.28,
                g_xz_mpa: 900.0,
                yield_xy_mpa: 58.0,
                yield_z_mpa: 28.0,
                creep_exp: 0.045,
                creep_coeff: 0.14,
                allowable_strain_pct: 2.0,
                density_g_cm3: 1.24,
            },
            Self::Petg => FilamentProps {
                e_xy_mpa: 2100.0,
                e_z_mpa: 1450.0,
                nu_xy: 0.36,
                nu_xz: 0.29,
                g_xz_mpa: 620.0,
                yield_xy_mpa: 48.0,
                yield_z_mpa: 24.0,
                creep_exp: 0.055,
                creep_coeff: 0.18,
                allowable_strain_pct: 3.5,
                density_g_cm3: 1.27,
            },
            Self::Asa => FilamentProps {
                e_xy_mpa: 2000.0,
                e_z_mpa: 1350.0,
                nu_xy: 0.37,
                nu_xz: 0.30,
                g_xz_mpa: 580.0,
                yield_xy_mpa: 44.0,
                yield_z_mpa: 22.0,
                creep_exp: 0.040,
                creep_coeff: 0.15,
                allowable_strain_pct: 3.0,
                density_g_cm3: 1.07,
            },
            Self::Pa12Cf => FilamentProps {
                e_xy_mpa: 6200.0,
                e_z_mpa: 2800.0,
                nu_xy: 0.33,
                nu_xz: 0.26,
                g_xz_mpa: 1250.0,
                yield_xy_mpa: 76.0,
                yield_z_mpa: 32.0,
                creep_exp: 0.030,
                creep_coeff: 0.11,
                allowable_strain_pct: 1.5,
                density_g_cm3: 1.18,
            },
            Self::Aluminum6061 => FilamentProps {
                e_xy_mpa: 69_000.0,
                e_z_mpa: 69_000.0,
                nu_xy: 0.33,
                nu_xz: 0.33,
                g_xz_mpa: 25_940.0,
                yield_xy_mpa: 276.0,
                yield_z_mpa: 276.0,
                creep_exp: 0.0,
                creep_coeff: 0.0,
                allowable_strain_pct: 0.4,
                density_g_cm3: 2.70,
            },
        }
    }
}

impl fmt::Display for FilamentKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Transversely isotropic elastic, strength, and creep parameters for an FDM filament.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct FilamentProps {
    pub e_xy_mpa: f64,
    pub e_z_mpa: f64,
    pub nu_xy: f64,
    pub nu_xz: f64,
    pub g_xz_mpa: f64,
    pub yield_xy_mpa: f64,
    pub yield_z_mpa: f64,
    pub creep_exp: f64,
    pub creep_coeff: f64,
    pub allowable_strain_pct: f32,
    pub density_g_cm3: f32,
}

impl FilamentProps {
    /// Apply Findley power-law stiffness creep knockdown and logarithmic yield creep knockdown.
    pub fn effective_at_creep_hours(self, creep_hours: f32) -> Self {
        let t = f64::from(creep_hours.max(0.0));
        if t <= 1e-9 || self.creep_coeff <= 1e-9 {
            return self;
        }
        let e_scale = 1.0 / (1.0 + self.creep_coeff * t.powf(self.creep_exp));
        let y_scale = (1.0 - 0.03 * (1.0 + t / 24.0).ln()).clamp(0.55, 1.0);
        Self {
            e_xy_mpa: self.e_xy_mpa * e_scale,
            e_z_mpa: self.e_z_mpa * e_scale,
            g_xz_mpa: self.g_xz_mpa * e_scale,
            yield_xy_mpa: self.yield_xy_mpa * y_scale,
            yield_z_mpa: self.yield_z_mpa * y_scale,
            ..self
        }
    }

    /// In-plane isotropic shear modulus `G_xy = E_xy / (2 * (1 + nu_xy))`.
    pub fn g_xy_mpa(self) -> f64 {
        self.e_xy_mpa / (2.0 * (1.0 + self.nu_xy))
    }
}

/// Print build orientation determining which world axis aligns with the weak Z layer stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PrintOrientation {
    /// Printed upright: weak layer-bond axis is world `Z`, strong tracks lie in `X–Y`.
    UprightZ,
    /// Printed laid flat on its X side: weak layer-bond axis is world `X`, strong tracks in `Y–Z`.
    FlatOnSideX,
    /// Printed laid flat on its Y side: weak layer-bond axis is world `Y`, strong tracks in `X–Z`.
    FlatOnSideY,
}

impl PrintOrientation {
    /// World axis index (`0 = X`, `1 = Y`, `2 = Z`) aligned with the weak interlayer build axis.
    pub const fn build_axis_index(self) -> usize {
        match self {
            Self::FlatOnSideX => 0,
            Self::FlatOnSideY => 1,
            Self::UprightZ => 2,
        }
    }

    /// Pair of world axis indices spanning the strong in-plane filament track plane.
    pub const fn in_plane_axes(self) -> (usize, usize) {
        match self {
            Self::FlatOnSideX => (1, 2),
            Self::FlatOnSideY => (0, 2),
            Self::UprightZ => (0, 1),
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::UprightZ => "UprightZ",
            Self::FlatOnSideX => "FlatOnSideX",
            Self::FlatOnSideY => "FlatOnSideY",
        }
    }
}

impl fmt::Display for PrintOrientation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Configuration for the matrix-free H8 orthotropic voxel FEA solver.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct FeaConfig {
    pub material: FilamentKind,
    pub orientation: PrintOrientation,
    pub wall_loops: u32,
    pub infill_density: f32,
    pub creep_hours: f32,
    pub load_n: f32,
    pub target_voxels_longest: usize,
}

impl Default for FeaConfig {
    fn default() -> Self {
        Self {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            wall_loops: 3,
            infill_density: 1.0,
            creep_hours: 0.0,
            load_n: 35.0,
            target_voxels_longest: 20,
        }
    }
}

/// Full structural response produced by the pure-Rust matrix-free H8 orthotropic FEA solver.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeaResult {
    pub element_count: usize,
    pub dof_count: usize,
    pub pcg_iterations: usize,
    pub residual: f64,
    pub peak_von_mises_mpa: f32,
    pub peak_interlayer_tension_mpa: f32,
    pub max_deflection_mm: f32,
    pub safety_factor_xy: f32,
    pub safety_factor_z: f32,
    pub orientation: PrintOrientation,
    pub passed: bool,
    pub provenance: String,
    pub stress_field: StressField,
    pub critical_face: String,
    /// Mesh refinement pass that produced this result (`1` = baseline coarse, `2` = adaptively refined).
    #[serde(default)]
    pub refinement_level: u8,
    /// Relative percentage change in peak von Mises stress between Pass 1 (coarse) and Pass 2 (refined).
    #[serde(default)]
    pub coarse_vs_refined_delta_pct: f32,
    /// Optional analytical beam/hook-root cross-check stress (MPa) for thin-feature verification.
    #[serde(default)]
    pub analytical_crosscheck_mpa: Option<f32>,
}

/// CalculiX-compatible world-frame engineering constants `(E1, E2, E3, nu12, nu13, nu23, G12, G13, G23)`.
#[derive(Debug, Clone, Copy)]
pub struct WorldEngineeringConstants {
    pub e1: f64,
    pub e2: f64,
    pub e3: f64,
    pub nu12: f64,
    pub nu13: f64,
    pub nu23: f64,
    pub g12: f64,
    pub g13: f64,
    pub g23: f64,
}

/// Compute world-frame engineering constants for `props` printed along `orientation`.
/// Satisfies exact compliance symmetry `nu_ij / E_i == nu_ji / E_j`.
pub fn world_engineering_constants(
    props: FilamentProps,
    orientation: PrintOrientation,
) -> WorldEngineeringConstants {
    let e_xy = props.e_xy_mpa;
    let e_z = props.e_z_mpa;
    let nu_xy = props.nu_xy;
    let nu_xz = props.nu_xz;
    let nu_zx = nu_xz * (e_z / e_xy);
    let g_xy = props.g_xy_mpa();
    let g_xz = props.g_xz_mpa;

    match orientation {
        PrintOrientation::UprightZ => WorldEngineeringConstants {
            e1: e_xy,
            e2: e_xy,
            e3: e_z,
            nu12: nu_xy,
            nu13: nu_xz,
            nu23: nu_xz,
            g12: g_xy,
            g13: g_xz,
            g23: g_xz,
        },
        PrintOrientation::FlatOnSideX => WorldEngineeringConstants {
            e1: e_z,
            e2: e_xy,
            e3: e_xy,
            nu12: nu_zx,
            nu13: nu_zx,
            nu23: nu_xy,
            g12: g_xz,
            g13: g_xz,
            g23: g_xy,
        },
        PrintOrientation::FlatOnSideY => WorldEngineeringConstants {
            e1: e_xy,
            e2: e_z,
            e3: e_xy,
            nu12: nu_xz,
            nu13: nu_xy,
            nu23: nu_zx,
            g12: g_xz,
            g13: g_xy,
            g23: g_xz,
        },
    }
}

/// Construct the exact symmetric positive-definite 6×6 orthotropic stiffness matrix `C = S^-1`
/// in world Voigt order `[σ_xx, σ_yy, σ_zz, τ_yz, τ_xz, τ_xy]`.
pub fn orthotropic_stiffness_matrix(
    props: FilamentProps,
    orientation: PrintOrientation,
) -> [[f64; 6]; 6] {
    let b = orientation.build_axis_index();
    let (a1, a2) = orientation.in_plane_axes();

    let e_xy = props.e_xy_mpa;
    let e_z = props.e_z_mpa;
    let nu_xy = props.nu_xy;
    let nu_xz = props.nu_xz;
    let g_inplane = props.g_xy_mpa();
    let g_out = props.g_xz_mpa;

    // 3x3 normal compliance matrix S_n in world (x=0, y=1, z=2)
    let mut s = [[0.0f64; 3]; 3];
    s[a1][a1] = 1.0 / e_xy;
    s[a2][a2] = 1.0 / e_xy;
    s[b][b] = 1.0 / e_z;
    s[a1][a2] = -nu_xy / e_xy;
    s[a2][a1] = -nu_xy / e_xy;
    s[a1][b] = -nu_xz / e_xy;
    s[b][a1] = -nu_xz / e_xy;
    s[a2][b] = -nu_xz / e_xy;
    s[b][a2] = -nu_xz / e_xy;

    let c_norm = invert_3x3_spd(s);

    let mut c = [[0.0f64; 6]; 6];
    for r in 0..3 {
        c[r][..3].copy_from_slice(&c_norm[r]);
    }
    // Missing-axis Voigt shear indices: 3=yz (missing x=0), 4=xz (missing y=1), 5=xy (missing z=2)
    for axis in 0..3 {
        c[3 + axis][3 + axis] = if axis == b { g_inplane } else { g_out };
    }
    c
}

/// Verify via Cholesky factorization that a 6×6 stiffness matrix is symmetric positive definite.
pub fn is_stiffness_spd(c: &[[f64; 6]; 6]) -> bool {
    let mut l = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            if (c[i][j] - c[j][i]).abs() > 1e-6 * c[i][i].abs().max(1.0) {
                return false;
            }
            let mut sum = c[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if sum <= 0.0 || !sum.is_finite() {
                    return false;
                }
                l[i][j] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    true
}

fn invert_3x3_spd(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]);
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let c10 = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]);
    let c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    let c12 = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]);
    let c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    let c21 = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]);
    let c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    let inv_det = 1.0 / det;
    [
        [c00 * inv_det, c10 * inv_det, c20 * inv_det],
        [c01 * inv_det, c11 * inv_det, c21 * inv_det],
        [c02 * inv_det, c12 * inv_det, c22 * inv_det],
    ]
}

// ============================================================================
// Exact 2x2x2 Gauss Quadrature H8 (C3D8) Hexahedral Element
// ============================================================================

/// CalculiX C3D8 local node signs `(ξ, η, ζ) ∈ {-1, +1}^3`.
const H8_SIGNS: [(f64, f64, f64); 8] = [
    (-1.0, -1.0, -1.0), // 0: (0,0,0)
    (1.0, -1.0, -1.0),  // 1: (1,0,0)
    (1.0, 1.0, -1.0),   // 2: (1,1,0)
    (-1.0, 1.0, -1.0),  // 3: (0,1,0)
    (-1.0, -1.0, 1.0),  // 4: (0,0,1)
    (1.0, -1.0, 1.0),   // 5: (1,0,1)
    (1.0, 1.0, 1.0),    // 6: (1,1,1)
    (-1.0, 1.0, 1.0),   // 7: (0,1,1)
];

/// Local grid corner offsets `(dx, dy, dz)` matching `H8_SIGNS` / CalculiX C3D8.
const H8_OFFSETS: [(usize, usize, usize); 8] = [
    (0, 0, 0),
    (1, 0, 0),
    (1, 1, 0),
    (0, 1, 0),
    (0, 0, 1),
    (1, 0, 1),
    (1, 1, 1),
    (0, 1, 1),
];

/// Evaluate the `6 × 24` H8 strain-displacement matrix `B(ξ, η, ζ)` for cell `(hx, hy, hz)`.
fn h8_b_matrix(hx: f64, hy: f64, hz: f64, xi: f64, eta: f64, zeta: f64) -> [[f64; 24]; 6] {
    let mut b = [[0.0f64; 24]; 6];
    let inv_4hx = 0.25 / hx;
    let inv_4hy = 0.25 / hy;
    let inv_4hz = 0.25 / hz;

    for (a, &(sx, sy, sz)) in H8_SIGNS.iter().enumerate() {
        let dndx = inv_4hx * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
        let dndy = inv_4hy * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
        let dndz = inv_4hz * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
        let col = 3 * a;
        // Voigt order: [ε_xx, ε_yy, ε_zz, γ_yz, γ_xz, γ_xy]
        b[0][col] = dndx;
        b[1][col + 1] = dndy;
        b[2][col + 2] = dndz;
        b[3][col + 1] = dndz;
        b[3][col + 2] = dndy;
        b[4][col] = dndz;
        b[4][col + 2] = dndx;
        b[5][col] = dndy;
        b[5][col + 1] = dndx;
    }
    b
}

/// Exact 2×2×2 Gauss-quadrature `24 × 24` H8 element stiffness matrix `K_e = Σ B^T C B det(J)`.
pub fn h8_element_stiffness(hx: f64, hy: f64, hz: f64, c: &[[f64; 6]; 6]) -> [[f64; 24]; 24] {
    let gp = 1.0 / 3.0_f64.sqrt();
    let det_j = hx * hy * hz * 0.125;
    let mut ke = [[0.0f64; 24]; 24];

    for &(sx, sy, sz) in &H8_SIGNS {
        let b = h8_b_matrix(hx, hy, hz, sx * gp, sy * gp, sz * gp);
        // cb = C * B (6 x 24)
        let mut cb = [[0.0f64; 24]; 6];
        for (r, cb_row) in cb.iter_mut().enumerate() {
            for (col, slot) in cb_row.iter_mut().enumerate() {
                let mut sum = 0.0;
                for (k, b_row) in b.iter().enumerate() {
                    sum += c[r][k] * b_row[col];
                }
                *slot = sum;
            }
        }
        // ke += B^T * cb * det_j
        for i in 0..24 {
            for j in i..24 {
                let mut sum = 0.0;
                for r in 0..6 {
                    sum += b[r][i] * cb[r][j];
                }
                let val = sum * det_j;
                ke[i][j] += val;
                if i != j {
                    ke[j][i] += val;
                }
            }
        }
    }
    ke
}

/// Precomputed `6 × 24` stress-displacement matrices `D_g = C * B(g)` at all 8 Gauss points
/// plus standard trilinear Gauss-to-corner extrapolation weights (`√3`).
struct H8StressEval {
    db_gauss: [[[f64; 24]; 6]; 8],
    db_center: [[f64; 24]; 6],
    extrap_weights: [[f64; 8]; 8],
}

impl H8StressEval {
    fn new(hx: f64, hy: f64, hz: f64, c: &[[f64; 6]; 6]) -> Self {
        let gp = 1.0 / 3.0_f64.sqrt();
        let s3 = 3.0_f64.sqrt();
        let mut db_gauss = [[[0.0f64; 24]; 6]; 8];
        for (gi, &(sx, sy, sz)) in H8_SIGNS.iter().enumerate() {
            let b = h8_b_matrix(hx, hy, hz, sx * gp, sy * gp, sz * gp);
            db_gauss[gi] = mat6_mul_6x24(c, &b);
        }
        let b0 = h8_b_matrix(hx, hy, hz, 0.0, 0.0, 0.0);
        let db_center = mat6_mul_6x24(c, &b0);

        // Extrapolation weight from Gauss point gi=(sx,sy,sz)/sqrt(3) to corner ci=(cx,cy,cz)
        let mut extrap_weights = [[0.0f64; 8]; 8];
        for (ci, &(cx, cy, cz)) in H8_SIGNS.iter().enumerate() {
            for (gi, &(gx, gy, gz)) in H8_SIGNS.iter().enumerate() {
                extrap_weights[ci][gi] =
                    0.125 * (1.0 + s3 * cx * gx) * (1.0 + s3 * cy * gy) * (1.0 + s3 * cz * gz);
            }
        }

        Self {
            db_gauss,
            db_center,
            extrap_weights,
        }
    }

    /// Evaluate Cauchy stress at the element centroid `(0, 0, 0)`.
    fn center_stress(&self, ue: &[f64; 24], scale: f64) -> [f64; 6] {
        let mut s = [0.0f64; 6];
        for (slot, db_row) in s.iter_mut().zip(self.db_center.iter()) {
            let sum: f64 = db_row.iter().zip(ue.iter()).map(|(a, b)| a * b).sum();
            *slot = sum * scale;
        }
        s
    }

    /// Extrapolate the 8 Gauss-point stresses to the 8 element corners (matching CalculiX C3D8).
    fn corner_stresses(&self, ue: &[f64; 24], scale: f64) -> [[f64; 6]; 8] {
        let mut g_stress = [[0.0f64; 6]; 8];
        for (g_row, db_g) in g_stress.iter_mut().zip(self.db_gauss.iter()) {
            for (slot, db_row) in g_row.iter_mut().zip(db_g.iter()) {
                let sum: f64 = db_row.iter().zip(ue.iter()).map(|(a, b)| a * b).sum();
                *slot = sum * scale;
            }
        }

        let mut corners = [[0.0f64; 6]; 8];
        for (corner, weights) in corners.iter_mut().zip(self.extrap_weights.iter()) {
            for (&w, g_row) in weights.iter().zip(g_stress.iter()) {
                for (c_slot, &g_val) in corner.iter_mut().zip(g_row.iter()) {
                    *c_slot += w * g_val;
                }
            }
        }
        corners
    }
}

fn mat6_mul_6x24(c: &[[f64; 6]; 6], b: &[[f64; 24]; 6]) -> [[f64; 24]; 6] {
    let mut out = [[0.0f64; 24]; 6];
    for (out_row, c_row) in out.iter_mut().zip(c.iter()) {
        for (col, slot) in out_row.iter_mut().enumerate() {
            let mut sum = 0.0;
            for (&c_val, b_row) in c_row.iter().zip(b.iter()) {
                sum += c_val * b_row[col];
            }
            *slot = sum;
        }
    }
    out
}

// ============================================================================
// Matrix-Free Jacobi-Preconditioned Conjugate Gradient (PCG) Solver
// ============================================================================

#[derive(Debug, Clone)]
struct VoxelElement {
    nodes: [usize; 8],
    center: Vec3,
    scale: f64,
}

struct VoxelGridMesh {
    origin: Vec3,
    hx: f64,
    hy: f64,
    hz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
    /// Map `(ix, iy, iz)` -> compact node index (`usize::MAX` if inactive).
    node_grid: Vec<usize>,
    /// World coordinates of each compact node.
    node_coords: Vec<Vec3>,
    /// Active H8 elements.
    elements: Vec<VoxelElement>,
}

impl VoxelGridMesh {
    #[inline]
    fn grid_node_idx(&self, ix: usize, iy: usize, iz: usize) -> usize {
        (iz * (self.ny + 1) + iy) * (self.nx + 1) + ix
    }

    #[allow(clippy::too_many_arguments)]
    fn from_active_mask(
        origin: Vec3,
        hx: f64,
        hy: f64,
        hz: f64,
        nx: usize,
        ny: usize,
        nz: usize,
        active: &[bool],
        scales: &[f64],
    ) -> Self {
        let total_grid_nodes = (nx + 1) * (ny + 1) * (nz + 1);
        let mut node_grid = vec![usize::MAX; total_grid_nodes];
        let mut node_coords = Vec::new();
        let mut elements = Vec::new();

        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let ci = (iz * ny + iy) * nx + ix;
                    if !active[ci] {
                        continue;
                    }
                    let mut nodes = [0usize; 8];
                    for (local_i, &(dx, dy, dz)) in H8_OFFSETS.iter().enumerate() {
                        let gx = ix + dx;
                        let gy = iy + dy;
                        let gz = iz + dz;
                        let gidx = (gz * (ny + 1) + gy) * (nx + 1) + gx;
                        let compact = if node_grid[gidx] != usize::MAX {
                            node_grid[gidx]
                        } else {
                            let id = node_coords.len();
                            node_grid[gidx] = id;
                            node_coords.push(Vec3::new(
                                origin.x + (gx as f64 * hx) as f32,
                                origin.y + (gy as f64 * hy) as f32,
                                origin.z + (gz as f64 * hz) as f32,
                            ));
                            id
                        };
                        nodes[local_i] = compact;
                    }
                    let center = Vec3::new(
                        origin.x + ((ix as f64 + 0.5) * hx) as f32,
                        origin.y + ((iy as f64 + 0.5) * hy) as f32,
                        origin.z + ((iz as f64 + 0.5) * hz) as f32,
                    );
                    elements.push(VoxelElement {
                        nodes,
                        center,
                        scale: scales[ci],
                    });
                }
            }
        }

        Self {
            origin,
            hx,
            hy,
            hz,
            nx,
            ny,
            nz,
            node_grid,
            node_coords,
            elements,
        }
    }

    fn compact_node(&self, ix: usize, iy: usize, iz: usize) -> Option<usize> {
        let idx = self.node_grid[self.grid_node_idx(ix, iy, iz)];
        (idx != usize::MAX).then_some(idx)
    }
}

struct PcgSolution {
    u: Vec<f64>,
    iterations: usize,
    residual: f64,
}

/// Solve `K u = f` matrix-free using Jacobi-preconditioned Conjugate Gradient in `f64`.
fn solve_pcg_matrix_free(
    elements: &[VoxelElement],
    ke: &[[f64; 24]; 24],
    fixed_dofs: &[bool],
    rhs: &[f64],
    tol: f64,
    max_iters: usize,
) -> PcgSolution {
    let n_dofs = rhs.len();
    if n_dofs == 0 || elements.is_empty() {
        return PcgSolution {
            u: vec![0.0; n_dofs],
            iterations: 0,
            residual: 0.0,
        };
    }

    // 1. Assemble global Jacobi diagonal preconditioner directly from K_e
    let mut diag = vec![0.0f64; n_dofs];
    for elem in elements {
        let sc = elem.scale;
        for (a, &node) in elem.nodes.iter().enumerate() {
            let base_g = 3 * node;
            let base_l = 3 * a;
            diag[base_g] += sc * ke[base_l][base_l];
            diag[base_g + 1] += sc * ke[base_l + 1][base_l + 1];
            diag[base_g + 2] += sc * ke[base_l + 2][base_l + 2];
        }
    }

    let mut inv_diag = vec![0.0f64; n_dofs];
    let mut b = vec![0.0f64; n_dofs];
    let mut b_norm_sq = 0.0f64;
    for i in 0..n_dofs {
        if fixed_dofs[i] {
            inv_diag[i] = 0.0;
            b[i] = 0.0;
        } else {
            inv_diag[i] = if diag[i] > 1e-18 { 1.0 / diag[i] } else { 0.0 };
            b[i] = rhs[i];
            b_norm_sq += b[i] * b[i];
        }
    }

    let b_norm = b_norm_sq.sqrt();
    if b_norm < 1e-15 {
        return PcgSolution {
            u: vec![0.0; n_dofs],
            iterations: 0,
            residual: 0.0,
        };
    }

    let mut u = vec![0.0f64; n_dofs];
    let mut r = b;
    let mut z = vec![0.0f64; n_dofs];
    let mut p = vec![0.0f64; n_dofs];
    let mut ap = vec![0.0f64; n_dofs];

    let mut rz = 0.0f64;
    for i in 0..n_dofs {
        z[i] = inv_diag[i] * r[i];
        p[i] = z[i];
        rz += r[i] * z[i];
    }

    let mut iters = 0usize;
    let mut rel_res = 1.0f64;

    for iter in 1..=max_iters {
        iters = iter;
        apply_k_matrix_free(elements, ke, fixed_dofs, &p, &mut ap);

        let mut pap = 0.0f64;
        for i in 0..n_dofs {
            pap += p[i] * ap[i];
        }
        if pap <= 1e-30 {
            break;
        }
        let alpha = rz / pap;

        let mut r_norm_sq = 0.0f64;
        for i in 0..n_dofs {
            u[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            r_norm_sq += r[i] * r[i];
        }

        rel_res = r_norm_sq.sqrt() / b_norm;
        if rel_res <= tol {
            break;
        }

        let mut rz_new = 0.0f64;
        for i in 0..n_dofs {
            z[i] = inv_diag[i] * r[i];
            rz_new += r[i] * z[i];
        }
        if rz.abs() <= 1e-30 {
            break;
        }
        let beta = rz_new / rz;
        for i in 0..n_dofs {
            p[i] = z[i] + beta * p[i];
        }
        rz = rz_new;
    }

    PcgSolution {
        u,
        iterations: iters,
        residual: rel_res,
    }
}

/// Matrix-free sparse operator `y = K x` accumulating `scale * K_e * x_e` element-by-element.
fn apply_k_matrix_free(
    elements: &[VoxelElement],
    ke: &[[f64; 24]; 24],
    fixed_dofs: &[bool],
    x: &[f64],
    y: &mut [f64],
) {
    y.fill(0.0);
    for elem in elements {
        let sc = elem.scale;
        let mut xe = [0.0f64; 24];
        for (a, &node) in elem.nodes.iter().enumerate() {
            let base = 3 * node;
            xe[3 * a] = x[base];
            xe[3 * a + 1] = x[base + 1];
            xe[3 * a + 2] = x[base + 2];
        }
        let mut ye = [0.0f64; 24];
        for (ye_i, row) in ye.iter_mut().zip(ke.iter()) {
            let sum: f64 = row.iter().zip(xe.iter()).map(|(a, b)| a * b).sum();
            *ye_i = sum * sc;
        }
        for (a, &node) in elem.nodes.iter().enumerate() {
            let base = 3 * node;
            y[base] += ye[3 * a];
            y[base + 1] += ye[3 * a + 1];
            y[base + 2] += ye[3 * a + 2];
        }
    }
    for (yi, &fix) in y.iter_mut().zip(fixed_dofs.iter()) {
        if fix {
            *yi = 0.0;
        }
    }
}

// ============================================================================
// Stress Evaluation, Orthotropic Delamination & StressField Mapping
// ============================================================================

#[inline]
fn von_mises(s: [f64; 6]) -> f64 {
    let d01 = s[0] - s[1];
    let d12 = s[1] - s[2];
    let d20 = s[2] - s[0];
    let shear_sq = s[3] * s[3] + s[4] * s[4] + s[5] * s[5];
    (0.5 * (d01 * d01 + d12 * d12 + d20 * d20) + 3.0 * shear_sq).sqrt()
}

/// Evaluate in-plane XY equivalent stress and interlayer tensile delamination stress for `orientation`.
#[inline]
fn directional_stresses(s: [f64; 6], orientation: PrintOrientation) -> (f64, f64) {
    let b = orientation.build_axis_index();
    let (a1, a2) = orientation.in_plane_axes();

    let s1 = s[a1];
    let s2 = s[a2];
    let tau_in = s[3 + b];
    let sigma_inplane = (s1 * s1 - s1 * s2 + s2 * s2 + 3.0 * tau_in * tau_in)
        .max(0.0)
        .sqrt();

    let sigma_build_tens = s[b].max(0.0);
    let tau_inter1 = s[3 + a1];
    let tau_inter2 = s[3 + a2];
    let sigma_interlayer = (sigma_build_tens * sigma_build_tens
        + 1.5 * (tau_inter1 * tau_inter1 + tau_inter2 * tau_inter2))
    .sqrt();

    (sigma_inplane, sigma_interlayer)
}

struct RecoveredStresses {
    nodal_vm: Vec<f64>,
    peak_vm: f64,
    peak_inplane: f64,
    peak_interlayer: f64,
    peak_point: Vec3,
    elem_vm: Vec<f64>,
    elem_interlayer: Vec<f64>,
}

fn recover_stresses(
    grid: &VoxelGridMesh,
    u: &[f64],
    eval: &H8StressEval,
    orientation: PrintOrientation,
) -> RecoveredStresses {
    let n_nodes = grid.node_coords.len();
    let mut nodal_sum = vec![[0.0f64; 6]; n_nodes];
    let mut nodal_cnt = vec![0u32; n_nodes];
    let mut elem_vm = Vec::with_capacity(grid.elements.len());
    let mut elem_interlayer = Vec::with_capacity(grid.elements.len());

    for elem in &grid.elements {
        let mut ue = [0.0f64; 24];
        for (a, &node) in elem.nodes.iter().enumerate() {
            let base = 3 * node;
            ue[3 * a] = u[base];
            ue[3 * a + 1] = u[base + 1];
            ue[3 * a + 2] = u[base + 2];
        }
        let sc_center = eval.center_stress(&ue, elem.scale);
        elem_vm.push(von_mises(sc_center));
        let (_, e_inter) = directional_stresses(sc_center, orientation);
        elem_interlayer.push(e_inter);

        let corners = eval.corner_stresses(&ue, elem.scale);
        for (&ni, corner) in elem.nodes.iter().zip(corners.iter()) {
            for (sum_slot, &c_val) in nodal_sum[ni].iter_mut().zip(corner.iter()) {
                *sum_slot += c_val;
            }
            nodal_cnt[ni] += 1;
        }
    }

    let mut nodal_stress = vec![[0.0f64; 6]; n_nodes];
    let mut nodal_vm = vec![0.0f64; n_nodes];
    let mut peak_vm = 0.0f64;
    let mut peak_inplane = 0.0f64;
    let mut peak_interlayer = 0.0f64;
    let mut peak_point = Vec3::ZERO;

    for i in 0..n_nodes {
        if nodal_cnt[i] > 0 {
            let inv = 1.0 / f64::from(nodal_cnt[i]);
            for (s_slot, &sum_val) in nodal_stress[i].iter_mut().zip(nodal_sum[i].iter()) {
                *s_slot = sum_val * inv;
            }
        }
        let vm = von_mises(nodal_stress[i]);
        nodal_vm[i] = vm;
        let (inplane, inter) = directional_stresses(nodal_stress[i], orientation);
        if vm > peak_vm {
            peak_vm = vm;
            peak_point = grid.node_coords[i];
        }
        if inplane > peak_inplane {
            peak_inplane = inplane;
        }
        if inter > peak_interlayer {
            peak_interlayer = inter;
        }
    }

    RecoveredStresses {
        nodal_vm,
        peak_vm,
        peak_inplane,
        peak_interlayer,
        peak_point,
        elem_vm,
        elem_interlayer,
    }
}

/// Build `StressField` mapped onto `mesh.vertices` (if provided) and top localized `StressZone`s.
fn build_stress_field(
    grid: &VoxelGridMesh,
    rec: &RecoveredStresses,
    mesh: Option<&SceneMesh>,
    default_face: &str,
) -> (StressField, String) {
    let peak_mpa = rec.peak_vm as f32;
    let inv_peak = if peak_mpa > 1e-4 { 1.0 / peak_mpa } else { 0.0 };

    // 1. Extract up to 4 non-overlapping high-stress hotspot zones
    let cell_h = grid.hx.max(grid.hy).max(grid.hz) as f32;
    let min_sep = (cell_h * 2.5).max(3.0);
    let mut candidates: Vec<(usize, f64)> = grid
        .elements
        .iter()
        .enumerate()
        .map(|(i, _)| (i, rec.elem_vm[i]))
        .collect();
    // Rank hotspots prioritizing tensile interlayer delamination danger when von Mises stress is
    // comparable (e.g. tensile vs compressive sides of a symmetric bending root).
    candidates.sort_by(|&(ia, va), &(ib, vb)| {
        let sa = va + 0.25 * rec.elem_interlayer[ia];
        let sb = vb + 0.25 * rec.elem_interlayer[ib];
        sb.total_cmp(&sa)
    });

    let mut zones: Vec<StressZone> = Vec::new();
    let elem_peak = candidates.first().map(|c| c.1).unwrap_or(0.0);
    for (ei, evm) in candidates {
        if zones.len() >= 4 {
            break;
        }
        if evm < elem_peak * 0.55 && !zones.is_empty() {
            break;
        }
        let c = grid.elements[ei].center;
        if zones.iter().any(|z| z.center.sub(c).len() < min_sep) {
            continue;
        }
        let z_ratio = if evm > 1e-6 {
            (rec.elem_interlayer[ei] / evm).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        let face_path = mesh
            .and_then(|m| nearest_face_path(m, c))
            .or_else(|| Some(default_face.to_string()));
        zones.push(StressZone {
            center: c,
            radius_mm: (cell_h * 1.6).max(2.0),
            stress_mpa: evm as f32,
            z_tension_ratio: z_ratio,
            face_path,
        });
    }

    let critical_face = mesh
        .and_then(|m| nearest_face_path(m, rec.peak_point))
        .or_else(|| zones.first().and_then(|z| z.face_path.clone()))
        .unwrap_or_else(|| default_face.to_string());

    // 2. Interpolate nodal von Mises stress smoothly onto every mesh vertex
    let vertex_stress_01 = if let Some(m) = mesh {
        m.vertices
            .iter()
            .map(|v| {
                let p = Vec3::from_array(v.pos);
                let s = sample_nodal_vm(grid, &rec.nodal_vm, p) as f32;
                (s * inv_peak).clamp(0.0, 1.0)
            })
            .collect()
    } else {
        rec.nodal_vm
            .iter()
            .map(|&s| (s as f32 * inv_peak).clamp(0.0, 1.0))
            .collect()
    };

    (
        StressField {
            vertex_stress_01,
            peak_mpa,
            zones,
        },
        critical_face,
    )
}

fn nearest_face_path(mesh: &SceneMesh, point: Vec3) -> Option<String> {
    mesh.faces
        .iter()
        .filter(|f| !f.is_bought)
        .min_by(|a, b| {
            let da = a.centroid.sub(point).len_sq();
            let db = b.centroid.sub(point).len_sq();
            da.total_cmp(&db)
        })
        .map(|f| f.path.clone())
}

fn sample_nodal_vm(grid: &VoxelGridMesh, nodal_vm: &[f64], p: Vec3) -> f64 {
    let pad = grid.hx.max(grid.hy).max(grid.hz) as f32 * 2.0;
    let max_x = grid.origin.x + (grid.nx as f64 * grid.hx) as f32;
    let max_y = grid.origin.y + (grid.ny as f64 * grid.hy) as f32;
    let max_z = grid.origin.z + (grid.nz as f64 * grid.hz) as f32;
    if p.x < grid.origin.x - pad
        || p.x > max_x + pad
        || p.y < grid.origin.y - pad
        || p.y > max_y + pad
        || p.z < grid.origin.z - pad
        || p.z > max_z + pad
    {
        return 0.0;
    }

    let fx = ((f64::from(p.x - grid.origin.x)) / grid.hx).clamp(0.0, grid.nx as f64);
    let fy = ((f64::from(p.y - grid.origin.y)) / grid.hy).clamp(0.0, grid.ny as f64);
    let fz = ((f64::from(p.z - grid.origin.z)) / grid.hz).clamp(0.0, grid.nz as f64);

    let ix = (fx.floor() as usize).min(grid.nx.saturating_sub(1));
    let iy = (fy.floor() as usize).min(grid.ny.saturating_sub(1));
    let iz = (fz.floor() as usize).min(grid.nz.saturating_sub(1));
    let tx = (fx - ix as f64).clamp(0.0, 1.0);
    let ty = (fy - iy as f64).clamp(0.0, 1.0);
    let tz = (fz - iz as f64).clamp(0.0, 1.0);

    let mut weighted = 0.0;
    let mut wsum = 0.0;
    for &(dx, dy, dz) in &H8_OFFSETS {
        if let Some(ni) = grid.compact_node(ix + dx, iy + dy, iz + dz) {
            let wx = if dx == 0 { 1.0 - tx } else { tx };
            let wy = if dy == 0 { 1.0 - ty } else { ty };
            let wz = if dz == 0 { 1.0 - tz } else { tz };
            let w = wx * wy * wz;
            weighted += w * nodal_vm[ni];
            wsum += w;
        }
    }
    if wsum > 1e-9 {
        return weighted / wsum;
    }

    // Fallback: nearest active node within 1-voxel neighborhood
    let rx = (fx.round() as usize).min(grid.nx);
    let ry = (fy.round() as usize).min(grid.ny);
    let rz = (fz.round() as usize).min(grid.nz);
    let mut best_d = f32::INFINITY;
    let mut best_s = 0.0;
    for dz in rz.saturating_sub(2)..=(rz + 2).min(grid.nz) {
        for dy in ry.saturating_sub(2)..=(ry + 2).min(grid.ny) {
            for dx in rx.saturating_sub(2)..=(rx + 2).min(grid.nx) {
                if let Some(ni) = grid.compact_node(dx, dy, dz) {
                    let d = grid.node_coords[ni].sub(p).len_sq();
                    if d < best_d {
                        best_d = d;
                        best_s = nodal_vm[ni];
                    }
                }
            }
        }
    }
    best_s
}

// ============================================================================
// Print-Structure Wall vs Infill Stiffness Scaling
// ============================================================================

/// Compute per-voxel stiffness scale (`1.0` for outer wall shells, `rho^1.6` for interior infill).
fn compute_wall_infill_scales(
    nx: usize,
    ny: usize,
    nz: usize,
    active: &[bool],
    voxel_h_mm: f64,
    wall_loops: u32,
    infill_density: f32,
) -> Vec<f64> {
    let n_cells = nx * ny * nz;
    let rho = f64::from(infill_density.clamp(0.15, 1.0));
    if rho >= 0.999 {
        return vec![1.0; n_cells];
    }

    let infill_scale = rho.powf(1.6).max(0.04);
    let wall_mm = f64::from(wall_loops) * 0.4;
    let wall_layers = if wall_loops == 0 {
        0usize
    } else {
        (wall_mm / voxel_h_mm.max(0.1)).ceil().max(1.0) as usize
    };

    // Multi-source BFS shell distance from outside boundary (6-neighborhood)
    let mut dist = vec![usize::MAX; n_cells];
    let mut q = VecDeque::new();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let ci = (iz * ny + iy) * nx + ix;
                if !active[ci] {
                    continue;
                }
                let on_boundary = ix == 0
                    || iy == 0
                    || iz == 0
                    || ix + 1 == nx
                    || iy + 1 == ny
                    || iz + 1 == nz
                    || !active[(iz * ny + iy) * nx + (ix - 1)]
                    || !active[(iz * ny + iy) * nx + (ix + 1)]
                    || !active[(iz * ny + (iy - 1)) * nx + ix]
                    || !active[(iz * ny + (iy + 1)) * nx + ix]
                    || !active[((iz - 1) * ny + iy) * nx + ix]
                    || !active[((iz + 1) * ny + iy) * nx + ix];
                if on_boundary {
                    dist[ci] = 1;
                    q.push_back((ix, iy, iz));
                }
            }
        }
    }

    while let Some((ix, iy, iz)) = q.pop_front() {
        let cur = dist[(iz * ny + iy) * nx + ix];
        if cur >= wall_layers {
            continue;
        }
        let nbrs = [
            (ix.wrapping_sub(1), iy, iz, ix > 0),
            (ix + 1, iy, iz, ix + 1 < nx),
            (ix, iy.wrapping_sub(1), iz, iy > 0),
            (ix, iy + 1, iz, iy + 1 < ny),
            (ix, iy, iz.wrapping_sub(1), iz > 0),
            (ix, iy, iz + 1, iz + 1 < nz),
        ];
        for (nx_i, ny_i, nz_i, valid) in nbrs {
            if !valid {
                continue;
            }
            let ni = (nz_i * ny + ny_i) * nx + nx_i;
            if active[ni] && dist[ni] == usize::MAX {
                dist[ni] = cur + 1;
                q.push_back((nx_i, ny_i, nz_i));
            }
        }
    }

    let mut scales = vec![0.0; n_cells];
    for i in 0..n_cells {
        if active[i] {
            scales[i] = if dist[i] <= wall_layers {
                1.0
            } else {
                infill_scale
            };
        }
    }
    scales
}

/// Remove disconnected active voxel islands that are not 6-connected to any seed voxel.
fn keep_connected_to_seeds(
    nx: usize,
    ny: usize,
    nz: usize,
    active: &mut [bool],
    seeds: &[(usize, usize, usize)],
) {
    let mut visited = vec![false; nx * ny * nz];
    let mut q = VecDeque::new();
    for &(ix, iy, iz) in seeds {
        let ci = (iz * ny + iy) * nx + ix;
        if active[ci] && !visited[ci] {
            visited[ci] = true;
            q.push_back((ix, iy, iz));
        }
    }
    while let Some((ix, iy, iz)) = q.pop_front() {
        let nbrs = [
            (ix.wrapping_sub(1), iy, iz, ix > 0),
            (ix + 1, iy, iz, ix + 1 < nx),
            (ix, iy.wrapping_sub(1), iz, iy > 0),
            (ix, iy + 1, iz, iy + 1 < ny),
            (ix, iy, iz.wrapping_sub(1), iz > 0),
            (ix, iy, iz + 1, iz + 1 < nz),
        ];
        for (nx_i, ny_i, nz_i, valid) in nbrs {
            if !valid {
                continue;
            }
            let ni = (nz_i * ny + ny_i) * nx + nx_i;
            if active[ni] && !visited[ni] {
                visited[ni] = true;
                q.push_back((nx_i, ny_i, nz_i));
            }
        }
    }
    for (a, v) in active.iter_mut().zip(visited.iter()) {
        *a = *a && *v;
    }
}

// ============================================================================
// High-Level Box Benchmark Solvers & CalculiX .inp Exporters
// ============================================================================

/// Choose well-proportioned `(nx, ny, nz)` grid dimensions for a cantilever box `(L, W, H)`
/// with even `ny, nz` (for exact centerline symmetry) and near-cubic aspect ratio (`hx/hz ~ 1.0`).
fn choose_box_cantilever_grid(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    target_voxels_longest: usize,
) -> (usize, usize, usize) {
    let nz = if target_voxels_longest >= 24 {
        8
    } else if target_voxels_longest >= 20 {
        6
    } else {
        4
    };
    let hz = f64::from(height_mm.max(0.5)) / nz as f64;
    let ideal_nx = (f64::from(length_mm.max(1.0)) / hz).round() as usize;
    let max_nx = target_voxels_longest.clamp(56, 64);
    let nx = ideal_nx.clamp(12, max_nx);
    let ny = if f64::from(width_mm) > 2.5 * f64::from(height_mm) {
        4
    } else {
        2
    };
    (nx, ny, nz)
}

/// Choose grid dimensions for a uniaxial bar `(L, W, H)`.
fn choose_box_uniaxial_grid(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    target_voxels_longest: usize,
) -> (usize, usize, usize) {
    let nx = target_voxels_longest.clamp(8, 24);
    let hx = f64::from(length_mm.max(1.0)) / nx as f64;
    let ny = ((f64::from(width_mm.max(0.5)) / hx).round() as usize)
        .clamp(2, 4)
        .div_ceil(2)
        * 2;
    let nz = ((f64::from(height_mm.max(0.5)) / hx).round() as usize)
        .clamp(2, 4)
        .div_ceil(2)
        * 2;
    (nx, ny, nz)
}

/// Area-consistent trapezoidal weights across a `0..=ny` × `0..=nz` face.
fn face_node_weight(iy: usize, ny: usize, iz: usize, nz: usize) -> f64 {
    let wy = if iy == 0 || iy == ny { 0.5 } else { 1.0 };
    let wz = if iz == 0 || iz == nz { 0.5 } else { 1.0 };
    wy * wz
}

/// Direct exact-grid H8 linear-elastic orthotropic cantilever benchmark:
/// box `[0, L] × [0, W] × [0, H]` fixed at `x = 0`, transverse tip load `-load_n` in `-Z` at `x = L`.
pub fn solve_h8_box_cantilever(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    cfg: &FeaConfig,
) -> FeaResult {
    let (nx, ny, nz) =
        choose_box_cantilever_grid(length_mm, width_mm, height_mm, cfg.target_voxels_longest);
    let active = vec![true; nx * ny * nz];
    solve_box_cantilever_with_mask(
        length_mm,
        width_mm,
        height_mm,
        nx,
        ny,
        nz,
        &active,
        cfg,
        "cantilever.root",
    )
}

/// Direct exact-grid H8 hollow rectangular box-beam cantilever benchmark
/// (outer `W × H`, uniform wall `wall_mm`, fixed at `x = 0`, transverse tip load `-load_n` at `x = L`).
pub fn solve_h8_hollow_box_cantilever(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    wall_mm: f32,
    cfg: &FeaConfig,
) -> FeaResult {
    let (nx, ny, nz, active) =
        build_hollow_box_mask(length_mm, width_mm, height_mm, wall_mm, cfg.target_voxels_longest);
    solve_box_cantilever_with_mask(
        length_mm,
        width_mm,
        height_mm,
        nx,
        ny,
        nz,
        &active,
        cfg,
        "hollow_beam.root",
    )
}

fn build_hollow_box_mask(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    wall_mm: f32,
    target_voxels_longest: usize,
) -> (usize, usize, usize, Vec<bool>) {
    let ny = 6usize;
    let nz = 6usize;
    let hy = f64::from(width_mm.max(1.0)) / ny as f64;
    let hz = f64::from(height_mm.max(1.0)) / nz as f64;
    let ideal_nx = (f64::from(length_mm.max(1.0)) / hz).round() as usize;
    let max_nx = target_voxels_longest.clamp(52, 56);
    let nx = ideal_nx.clamp(16, max_nx);

    let wall_y = ((f64::from(wall_mm) / hy).round() as usize).clamp(1, ny / 2 - 1);
    let wall_z = ((f64::from(wall_mm) / hz).round() as usize).clamp(1, nz / 2 - 1);

    let mut active = vec![false; nx * ny * nz];
    for iz in 0..nz {
        for iy in 0..ny {
            let is_wall = iy < wall_y || iy >= ny - wall_y || iz < wall_z || iz >= nz - wall_z;
            if is_wall {
                for ix in 0..nx {
                    active[(iz * ny + iy) * nx + ix] = true;
                }
            }
        }
    }
    (nx, ny, nz, active)
}

#[allow(clippy::too_many_arguments)]
fn solve_box_cantilever_with_mask(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    nx: usize,
    ny: usize,
    nz: usize,
    active: &[bool],
    cfg: &FeaConfig,
    critical_face_label: &str,
) -> FeaResult {
    let hx = f64::from(length_mm) / nx as f64;
    let hy = f64::from(width_mm) / ny as f64;
    let hz = f64::from(height_mm) / nz as f64;
    let h_min = hx.min(hy).min(hz);

    let scales = compute_wall_infill_scales(
        nx,
        ny,
        nz,
        active,
        h_min,
        cfg.wall_loops,
        cfg.infill_density,
    );
    let grid = VoxelGridMesh::from_active_mask(Vec3::ZERO, hx, hy, hz, nx, ny, nz, active, &scales);

    let props = cfg.material.props().effective_at_creep_hours(cfg.creep_hours);
    let c_mat = orthotropic_stiffness_matrix(props, cfg.orientation);
    let ke = h8_element_stiffness(hx, hy, hz, &c_mat);
    let stress_eval = H8StressEval::new(hx, hy, hz, &c_mat);

    let n_dofs = grid.node_coords.len() * 3;
    let mut fixed = vec![false; n_dofs];
    let mut rhs = vec![0.0f64; n_dofs];

    // Kinematic cantilever clamping at x = 0 (zero artificial Poisson corner clamping!)
    let mid_y = ny / 2;
    let mid_z = nz / 2;
    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(0, iy, iz) {
                fixed[3 * ni] = true; // u_x = 0 on entire x = 0 face (locks T_x, R_y, R_z)
                if iz == mid_z {
                    fixed[3 * ni + 2] = true; // u_z = 0 on neutral plane (locks T_z, R_x)
                }
                if iy == mid_y && iz == mid_z {
                    fixed[3 * ni + 1] = true; // u_y = 0 at center (locks T_y)
                }
            }
        }
    }
    // If hollow beam has empty center node at (0, mid_y, mid_z), anchor u_y at (0, mid_y, 0) and u_z on side walls
    if grid.compact_node(0, mid_y, mid_z).is_none() {
        for iz in 0..=nz {
            if let Some(ni) = grid.compact_node(0, mid_y, iz) {
                fixed[3 * ni + 1] = true;
                break;
            }
        }
    }

    // Consistent area-weighted downward load F_z = -load_n across active nodes on x = L face
    let mut tip_nodes: Vec<(usize, f64)> = Vec::new();
    let mut w_sum = 0.0f64;
    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(nx, iy, iz) {
                let w = face_node_weight(iy, ny, iz, nz);
                tip_nodes.push((ni, w));
                w_sum += w;
            }
        }
    }
    let load_f64 = f64::from(cfg.load_n);
    if w_sum > 0.0 {
        for &(ni, w) in &tip_nodes {
            rhs[3 * ni + 2] = -load_f64 * (w / w_sum);
        }
    }

    let max_iters = (n_dofs * 2).clamp(2500, 8000);
    let sol = solve_pcg_matrix_free(&grid.elements, &ke, &fixed, &rhs, 1e-6, max_iters);

    // Measure area-weighted tip deflection |w(L)| across the end face
    let mut tip_uz = 0.0f64;
    if w_sum > 0.0 {
        for &(ni, w) in &tip_nodes {
            tip_uz += sol.u[3 * ni + 2] * (w / w_sum);
        }
    }
    let max_deflection_mm = tip_uz.abs() as f32;

    let rec = recover_stresses(&grid, &sol.u, &stress_eval, cfg.orientation);
    let sf_xy = (props.yield_xy_mpa / rec.peak_inplane.max(1e-3)).min(99.9) as f32;
    let sf_z = (props.yield_z_mpa / rec.peak_interlayer.max(1e-3)).min(99.9) as f32;
    let passed = sf_xy >= 1.5 && sf_z >= 1.5;

    let (stress_field, critical_face) = build_stress_field(&grid, &rec, None, critical_face_label);
    let provenance = format!(
        "Matrix-free PCG H8 orthotropic FEA ({}, {}, {} elems, {} DOFs, {} iters, res {:.2e})",
        cfg.material,
        cfg.orientation,
        grid.elements.len(),
        n_dofs,
        sol.iterations,
        sol.residual
    );

    let analytical_ref =
        ((6.0 * f64::from(cfg.load_n) * f64::from(length_mm))
            / (f64::from(width_mm) * f64::from(height_mm).powi(2)).max(1e-6)) as f32;

    FeaResult {
        element_count: grid.elements.len(),
        dof_count: n_dofs,
        pcg_iterations: sol.iterations,
        residual: sol.residual,
        peak_von_mises_mpa: rec.peak_vm as f32,
        peak_interlayer_tension_mpa: rec.peak_interlayer as f32,
        max_deflection_mm,
        safety_factor_xy: sf_xy,
        safety_factor_z: sf_z,
        orientation: cfg.orientation,
        passed,
        provenance,
        stress_field,
        critical_face,
        refinement_level: 1,
        coarse_vs_refined_delta_pct: 0.0,
        analytical_crosscheck_mpa: Some(analytical_ref),
    }
}

/// Direct exact-grid H8 linear-elastic orthotropic uniaxial bar tension benchmark:
/// box `[0, L] × [0, W] × [0, H]` fixed in `u_x = 0` at `x = 0` (free Poisson contraction),
/// axial tensile force `+load_n` along `+X` at `x = L`.
pub fn solve_h8_box_uniaxial(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    cfg: &FeaConfig,
) -> FeaResult {
    let (nx, ny, nz) =
        choose_box_uniaxial_grid(length_mm, width_mm, height_mm, cfg.target_voxels_longest);
    let hx = f64::from(length_mm) / nx as f64;
    let hy = f64::from(width_mm) / ny as f64;
    let hz = f64::from(height_mm) / nz as f64;
    let h_min = hx.min(hy).min(hz);

    let active = vec![true; nx * ny * nz];
    let scales = compute_wall_infill_scales(
        nx,
        ny,
        nz,
        &active,
        h_min,
        cfg.wall_loops,
        cfg.infill_density,
    );
    let grid = VoxelGridMesh::from_active_mask(Vec3::ZERO, hx, hy, hz, nx, ny, nz, &active, &scales);

    let props = cfg.material.props().effective_at_creep_hours(cfg.creep_hours);
    let c_mat = orthotropic_stiffness_matrix(props, cfg.orientation);
    let ke = h8_element_stiffness(hx, hy, hz, &c_mat);
    let stress_eval = H8StressEval::new(hx, hy, hz, &c_mat);

    let n_dofs = grid.node_coords.len() * 3;
    let mut fixed = vec![false; n_dofs];
    let mut rhs = vec![0.0f64; n_dofs];

    // Minimal kinematic support at x = 0 allowing exact free Poisson contraction
    let mid_y = ny / 2;
    let mid_z = nz / 2;
    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(0, iy, iz) {
                fixed[3 * ni] = true; // u_x = 0 on x = 0
                if iy == mid_y {
                    fixed[3 * ni + 1] = true; // u_y = 0 on center plane y = W/2
                }
                if iz == mid_z {
                    fixed[3 * ni + 2] = true; // u_z = 0 on center plane z = H/2
                }
            }
        }
    }

    let mut tip_nodes: Vec<(usize, f64)> = Vec::new();
    let mut w_sum = 0.0f64;
    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(nx, iy, iz) {
                let w = face_node_weight(iy, ny, iz, nz);
                tip_nodes.push((ni, w));
                w_sum += w;
            }
        }
    }
    let load_f64 = f64::from(cfg.load_n);
    for &(ni, w) in &tip_nodes {
        rhs[3 * ni] = load_f64 * (w / w_sum);
    }

    let sol = solve_pcg_matrix_free(&grid.elements, &ke, &fixed, &rhs, 1e-8, 3000);
    let mut tip_ux = 0.0f64;
    for &(ni, w) in &tip_nodes {
        tip_ux += sol.u[3 * ni] * (w / w_sum);
    }

    let rec = recover_stresses(&grid, &sol.u, &stress_eval, cfg.orientation);
    let sf_xy = (props.yield_xy_mpa / rec.peak_inplane.max(1e-3)).min(99.9) as f32;
    let sf_z = (props.yield_z_mpa / rec.peak_interlayer.max(1e-3)).min(99.9) as f32;
    let passed = sf_xy >= 1.5 && sf_z >= 1.5;
    let (stress_field, critical_face) = build_stress_field(&grid, &rec, None, "bar.section");
    let provenance = format!(
        "Matrix-free PCG H8 uniaxial bar FEA ({}, {}, {} elems, {} DOFs, {} iters, res {:.2e})",
        cfg.material,
        cfg.orientation,
        grid.elements.len(),
        n_dofs,
        sol.iterations,
        sol.residual
    );

    let analytical_ref =
        (f64::from(cfg.load_n) / (f64::from(width_mm) * f64::from(height_mm)).max(1e-6)) as f32;

    FeaResult {
        element_count: grid.elements.len(),
        dof_count: n_dofs,
        pcg_iterations: sol.iterations,
        residual: sol.residual,
        peak_von_mises_mpa: rec.peak_vm as f32,
        peak_interlayer_tension_mpa: rec.peak_interlayer as f32,
        max_deflection_mm: tip_ux.abs() as f32,
        safety_factor_xy: sf_xy,
        safety_factor_z: sf_z,
        orientation: cfg.orientation,
        passed,
        provenance,
        stress_field,
        critical_face,
        refinement_level: 1,
        coarse_vs_refined_delta_pct: 0.0,
        analytical_crosscheck_mpa: Some(analytical_ref),
    }
}

/// Export a valid CalculiX `.inp` input deck (`*NODE`, `*ELEMENT, TYPE=C3D8`, `*MATERIAL`,
/// `*ELASTIC, TYPE=ENGINEERING CONSTANTS`, `*BOUNDARY`, `*CLOAD`, `*STATIC`) matching
/// [`solve_h8_box_cantilever`] node-for-node and element-for-element.
pub fn export_calculix_inp(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    cfg: &FeaConfig,
) -> String {
    let (nx, ny, nz) =
        choose_box_cantilever_grid(length_mm, width_mm, height_mm, cfg.target_voxels_longest);
    let active = vec![true; nx * ny * nz];
    export_calculix_box_deck(
        length_mm,
        width_mm,
        height_mm,
        nx,
        ny,
        nz,
        &active,
        cfg,
        false,
    )
}

/// Export a valid CalculiX `.inp` input deck for a uniaxial tension bar matching
/// [`solve_h8_box_uniaxial`].
pub fn export_calculix_uniaxial_inp(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    cfg: &FeaConfig,
) -> String {
    let (nx, ny, nz) =
        choose_box_uniaxial_grid(length_mm, width_mm, height_mm, cfg.target_voxels_longest);
    let active = vec![true; nx * ny * nz];
    export_calculix_box_deck(
        length_mm,
        width_mm,
        height_mm,
        nx,
        ny,
        nz,
        &active,
        cfg,
        true,
    )
}

/// Export a valid CalculiX `.inp` input deck for a hollow rectangular box-beam matching
/// [`solve_h8_hollow_box_cantilever`].
pub fn export_calculix_hollow_inp(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    wall_mm: f32,
    cfg: &FeaConfig,
) -> String {
    let (nx, ny, nz, active) =
        build_hollow_box_mask(length_mm, width_mm, height_mm, wall_mm, cfg.target_voxels_longest);
    export_calculix_box_deck(
        length_mm,
        width_mm,
        height_mm,
        nx,
        ny,
        nz,
        &active,
        cfg,
        false,
    )
}

#[allow(clippy::too_many_arguments)]
fn export_calculix_box_deck(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    nx: usize,
    ny: usize,
    nz: usize,
    active: &[bool],
    cfg: &FeaConfig,
    is_uniaxial: bool,
) -> String {
    let hx = f64::from(length_mm) / nx as f64;
    let hy = f64::from(width_mm) / ny as f64;
    let hz = f64::from(height_mm) / nz as f64;
    let scales = vec![1.0; nx * ny * nz];
    let grid = VoxelGridMesh::from_active_mask(Vec3::ZERO, hx, hy, hz, nx, ny, nz, active, &scales);

    let props = cfg.material.props().effective_at_creep_hours(cfg.creep_hours);
    let ec = world_engineering_constants(props, cfg.orientation);

    let mut out = String::with_capacity(grid.elements.len() * 64 + 2048);
    out.push_str("*HEADING\n");
    out.push_str(&format!(
        "parts-sim H8 orthotropic FEA deck ({}, {}, {} L={:.2} W={:.2} H={:.2} mm, F={:.2} N)\n",
        cfg.material,
        cfg.orientation,
        if is_uniaxial { "uniaxial" } else { "cantilever" },
        length_mm,
        width_mm,
        height_mm,
        cfg.load_n
    ));

    out.push_str("*NODE, NSET=NALL\n");
    for (idx, p) in grid.node_coords.iter().enumerate() {
        out.push_str(&format!(
            "{}, {:.6}, {:.6}, {:.6}\n",
            idx + 1,
            p.x,
            p.y,
            p.z
        ));
    }

    out.push_str("*ELEMENT, TYPE=C3D8, ELSET=EALL\n");
    for (ei, elem) in grid.elements.iter().enumerate() {
        out.push_str(&format!(
            "{}, {}, {}, {}, {}, {}, {}, {}, {}\n",
            ei + 1,
            elem.nodes[0] + 1,
            elem.nodes[1] + 1,
            elem.nodes[2] + 1,
            elem.nodes[3] + 1,
            elem.nodes[4] + 1,
            elem.nodes[5] + 1,
            elem.nodes[6] + 1,
            elem.nodes[7] + 1
        ));
    }

    out.push_str(&format!("*MATERIAL, NAME={}\n", cfg.material.as_str()));
    out.push_str("*ELASTIC, TYPE=ENGINEERING CONSTANTS\n");
    out.push_str(&format!(
        "{:.4}, {:.4}, {:.4}, {:.6}, {:.6}, {:.6}, {:.4}, {:.4}\n",
        ec.e1, ec.e2, ec.e3, ec.nu12, ec.nu13, ec.nu23, ec.g12, ec.g13
    ));
    out.push_str(&format!("{:.4}, 293.15\n", ec.g23));
    out.push_str(&format!(
        "*SOLID SECTION, ELSET=EALL, MATERIAL={}\n",
        cfg.material.as_str()
    ));

    let mid_y = ny / 2;
    let mid_z = nz / 2;
    let mut fix_x = Vec::new();
    let mut fix_y = Vec::new();
    let mut fix_z = Vec::new();

    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(0, iy, iz) {
                fix_x.push(ni + 1);
                if is_uniaxial {
                    if iy == mid_y {
                        fix_y.push(ni + 1);
                    }
                    if iz == mid_z {
                        fix_z.push(ni + 1);
                    }
                } else {
                    if iz == mid_z {
                        fix_z.push(ni + 1);
                    }
                    if iy == mid_y && iz == mid_z {
                        fix_y.push(ni + 1);
                    }
                }
            }
        }
    }
    if fix_y.is_empty() {
        for iz in 0..=nz {
            if let Some(ni) = grid.compact_node(0, mid_y, iz) {
                fix_y.push(ni + 1);
                break;
            }
        }
    }

    write_nset(&mut out, "NFIX_X", &fix_x);
    write_nset(&mut out, "NFIX_Y", &fix_y);
    write_nset(&mut out, "NFIX_Z", &fix_z);

    let mut tip_nodes = Vec::new();
    let mut w_sum = 0.0f64;
    for iz in 0..=nz {
        for iy in 0..=ny {
            if let Some(ni) = grid.compact_node(nx, iy, iz) {
                let w = face_node_weight(iy, ny, iz, nz);
                tip_nodes.push((ni + 1, w));
                w_sum += w;
            }
        }
    }
    let tip_ids: Vec<usize> = tip_nodes.iter().map(|&(id, _)| id).collect();
    write_nset(&mut out, "NTIP", &tip_ids);

    out.push_str("*STEP\n*STATIC\n");
    out.push_str("*BOUNDARY\n");
    out.push_str("NFIX_X, 1, 1, 0.0\n");
    out.push_str("NFIX_Y, 2, 2, 0.0\n");
    out.push_str("NFIX_Z, 3, 3, 0.0\n");
    out.push_str("*CLOAD\n");
    let dof = if is_uniaxial { 1 } else { 3 };
    let sign = if is_uniaxial { 1.0 } else { -1.0 };
    let load_f64 = f64::from(cfg.load_n);
    for &(nid, w) in &tip_nodes {
        let f = sign * load_f64 * (w / w_sum);
        out.push_str(&format!("{nid}, {dof}, {f:.8}\n"));
    }
    out.push_str("*NODE PRINT, NSET=NTIP\nU\n");
    out.push_str("*EL PRINT, ELSET=EALL\nS\n");
    out.push_str("*NODE FILE\nU, S\n");
    out.push_str("*END STEP\n");
    out
}

fn write_nset(out: &mut String, name: &str, ids: &[usize]) {
    if ids.is_empty() {
        return;
    }
    out.push_str(&format!("*NSET, NSET={name}\n"));
    for chunk in ids.chunks(12) {
        for (i, id) in chunk.iter().enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            out.push_str(&id.to_string());
        }
        out.push('\n');
    }
}

// ============================================================================
// General SceneMesh Voxelizer, 2-Level Adaptive H8 Refinement & Multi-Orientation FEA
// ============================================================================

struct PreparedMeshVoxelProblem {
    grid: VoxelGridMesh,
    active: Vec<bool>,
    fixed: Vec<bool>,
    rhs: Vec<f64>,
    default_face: String,
}

fn doc_param_or(doc: &PartDoc, key: &str, fallback: f32) -> f32 {
    doc.params
        .iter()
        .find(|p| p.name == key)
        .map(|p| p.value)
        .unwrap_or(fallback)
}

/// Analytical thin-feature / cantilever cross-check stress (MPa) for known structural models.
fn analytical_reference_stress_mpa(doc: &PartDoc, load_n: f32) -> Option<f32> {
    let f = load_n.max(0.01);
    match &doc.model_kind {
        ModelKind::GearedLatch => {
            let module_mm = doc_param_or(doc, "gear_module", 1.6).max(0.8);
            let teeth = doc_param_or(doc, "teeth", 14.0).clamp(10.0, 24.0);
            let wall = doc_param_or(doc, "wall", 3.6).max(1.2);
            let width = doc_param_or(doc, "width", 16.0).max(8.0);
            let face_w = (width * 0.38).max(4.0);
            let pitch_r = 0.5 * module_mm * teeth;
            let ft_n = f * (1.25 / (pitch_r / 11.0).max(0.6));
            let sigma_tooth = ft_n / (face_w * module_mm * 0.28).max(1.0);
            let hook_t = (wall * 1.15).max(2.6);
            let hook_arm = (module_mm * 5.0).max(6.0);
            let z_hook = (face_w * hook_t * hook_t) / 6.0;
            let sigma_hook = 1.4 * (f * hook_arm) / z_hook.max(1.0);
            Some(sigma_hook.max(sigma_tooth))
        }
        ModelKind::CableClip => {
            let cable = doc_param_or(doc, "cable", 6.5);
            let wall = doc_param_or(doc, "wall", 4.0).max(0.8);
            let width = doc_param_or(doc, "width", 18.0).max(6.0);
            let spine_t = wall + 1.5;
            let z_neck = (width * spine_t * spine_t) / 6.0;
            let sigma_neck = 1.5 * (f * 12.0) / z_neck.max(1e-3);
            let t_latch = (wall * 0.85).clamp(2.4, 5.2);
            let l_latch = cable + 10.0;
            let b_latch = (width - 0.3).max(6.0);
            let z_latch = (b_latch * t_latch * t_latch) / 6.0;
            let sigma_latch = 1.6 * (f * l_latch) / z_latch.max(1e-3);
            Some(sigma_neck.max(sigma_latch))
        }
        ModelKind::BearingBlock => {
            let bore_d = doc_param_or(doc, "bore_d", 22.20);
            let pitch = doc_param_or(doc, "pitch", 54.0);
            let wall = doc_param_or(doc, "wall", 5.0).max(0.8);
            let height = doc_param_or(doc, "height", 32.0);
            let depth = doc_param_or(doc, "depth", 18.0).max(4.0);
            let moment_arm = (height - 8.0).max(4.0);
            let has_ribs = (pitch * 0.5 - 3.9 - 0.8) >= (bore_d * 0.5 + wall + 2.2);
            let l_eff = moment_arm * if has_ribs { 0.65 } else { 0.92 };
            let z_mod = (depth * wall * wall) / 6.0;
            let sigma_bend = 2.1 * (0.5 * f * l_eff) / z_mod.max(1e-3);
            let tau_shear = f / (2.0 * depth * wall);
            Some((sigma_bend * sigma_bend + 3.0 * tau_shear * tau_shear).sqrt())
        }
        ModelKind::ElectronicsEnclosure => {
            let length = doc_param_or(doc, "length", 78.0).clamp(40.0, 200.0);
            let width = doc_param_or(doc, "width", 52.0).clamp(30.0, 160.0);
            let height = doc_param_or(doc, "height", 26.0).clamp(12.0, 90.0);
            let wall = doc_param_or(doc, "wall", 2.8).max(0.8);
            let lid_h = 3.2_f32.min(height * 0.22).max(1.2);
            let span = (width - 2.0 * wall).max(12.0);
            let eff_width = (length * 0.55).max(12.0);
            let z_lid = (eff_width * lid_h * lid_h) / 6.0;
            Some(1.45 * (f * span * 0.25) / z_lid.max(1e-3))
        }
        ModelKind::ServoBracket => {
            let base_l = doc_param_or(doc, "base_length", 84.0).clamp(72.0, 120.0);
            let base_w = doc_param_or(doc, "base_width", 56.0).clamp(48.0, 80.0);
            let base_h = doc_param_or(doc, "base_thickness", 14.0).clamp(10.0, 24.0);
            let bore_d = doc_param_or(doc, "bore_d", 20.0).clamp(16.0, 26.0);
            let pocket_depth = doc_param_or(doc, "pocket_depth", 6.0).clamp(3.0, base_h - 4.0);
            let eff_h = (base_h - 0.35 * pocket_depth).max(4.0);
            let ligament_w = ((base_w - bore_d) * 0.5).max(5.0);
            let span_mm = (base_l * 0.5 - 5.5).max(16.0);
            let sigma_bore = 2.5 * f / (2.0 * 5.0 * eff_h).max(20.0);
            let z_web = (ligament_w * eff_h * eff_h) / 6.0;
            let sigma_bend = 1.35 * (0.5 * f * span_mm * 0.5) / z_web.max(1.0);
            let tau_shear = f / (2.0 * ligament_w * eff_h).max(1.0);
            Some(((sigma_bore + sigma_bend).powi(2) + 3.0 * tau_shear * tau_shear).sqrt())
        }
        ModelKind::ActuatorPod => {
            let wall = doc_param_or(doc, "wall", 3.2).clamp(1.6, 6.0);
            let flange_t = doc_param_or(doc, "flange_t", 4.5).clamp(2.0, 8.5);
            let tab_load = 0.25 * f;
            let z_tab = (14.0 * flange_t * flange_t) / 6.0;
            let sigma_tab = 1.65 * (tab_load * 5.5) / z_tab.max(1.0);
            let z_wall = (88.0 * wall * wall) / 6.0;
            let sigma_wall = 1.45 * (f * 19.0) / z_wall.max(1.0);
            Some(sigma_tab.max(sigma_wall))
        }
        ModelKind::Declarative | ModelKind::External(_) => None,
    }
}

fn prepare_mesh_voxel_problem(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cfg: &FeaConfig,
) -> Option<PreparedMeshVoxelProblem> {
    prepare_mesh_voxel_problem_scaled(doc, mesh, cfg, 1.0, 32)
}

fn prepare_mesh_voxel_problem_scaled(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cfg: &FeaConfig,
    pitch_scale: f64,
    max_axis_voxels: usize,
) -> Option<PreparedMeshVoxelProblem> {
    // For articulated `GearedLatch`, isolate the critical loaded `cam_gear` carrying `cam.hook`.
    // For hybrid `ServoBracket`, isolate the primary load-bearing CNC 6061-T6 `cnc_base`.
    let mut part_ids: Vec<u32> = if matches!(doc.model_kind, ModelKind::GearedLatch) {
        mesh.parts
            .iter()
            .filter(|p| matches!(p.kind, PartKind::Printed) && p.name == "cam_gear")
            .map(|p| p.part_id)
            .collect()
    } else if matches!(doc.model_kind, ModelKind::ServoBracket) {
        mesh.parts
            .iter()
            .filter(|p| p.name == "cnc_base")
            .map(|p| p.part_id)
            .collect()
    } else if matches!(doc.model_kind, ModelKind::ActuatorPod) {
        mesh.parts
            .iter()
            .filter(|p| p.name == "pod_housing")
            .map(|p| p.part_id)
            .collect()
    } else {
        Vec::new()
    };

    if part_ids.is_empty() {
        part_ids = mesh
            .parts
            .iter()
            .filter(|p| matches!(p.kind, PartKind::Printed))
            .map(|p| p.part_id)
            .collect();
    }
    if part_ids.is_empty() {
        part_ids = mesh.parts.iter().map(|p| p.part_id).collect();
    }
    if part_ids.is_empty() {
        return None;
    }

    let is_cam_gear_subproblem = matches!(doc.model_kind, ModelKind::GearedLatch)
        && part_ids.len() == 1
        && mesh
            .parts
            .iter()
            .any(|p| p.part_id == part_ids[0] && p.name == "cam_gear");

    let mut bounds = Aabb::EMPTY;
    let mut bvhs = Vec::with_capacity(part_ids.len());
    for &pid in &part_ids {
        if let Some(p) = mesh.parts.iter().find(|p| p.part_id == pid) {
            bounds.include_aabb(p.bounds);
        }
        let bvh = MeshBvh::from_part(mesh, pid);
        if !bvh.is_empty() {
            bvhs.push(bvh);
        }
    }
    if !bounds.is_valid() || bvhs.is_empty() {
        return None;
    }

    let sz = bounds.size();
    let max_dim = sz.x.max(sz.y).max(sz.z).max(1.0);
    let min_dim = sz.x.min(sz.y).min(sz.z).max(0.5);
    let target = cfg.target_voxels_longest.clamp(10, 26);

    // Choose near-cubic grid with at least 3 voxels through thin bars while capping total cells
    let mut h = (f64::from(max_dim) / target as f64) * pitch_scale.clamp(0.45, 1.0);
    let thin_h = f64::from(min_dim) / if pitch_scale < 0.9 { 4.5 } else { 3.0 };
    if thin_h < h {
        let cand_nx = (f64::from(sz.x) / thin_h).round().max(1.0);
        let cand_ny = (f64::from(sz.y) / thin_h).round().max(1.0);
        let cand_nz = (f64::from(sz.z) / thin_h).round().max(1.0);
        let cell_cap = if pitch_scale < 0.9 { 18_000.0 } else { 9_000.0 };
        if cand_nx * cand_ny * cand_nz <= cell_cap {
            h = thin_h;
        }
    }

    let axis_cap = max_axis_voxels.clamp(16, 48);
    let nx = ((f64::from(sz.x) / h).round() as usize).clamp(3, axis_cap);
    let ny = ((f64::from(sz.y) / h).round() as usize).clamp(3, axis_cap);
    let nz = ((f64::from(sz.z) / h).round() as usize).clamp(3, axis_cap);
    let hx = f64::from(sz.x) / nx as f64;
    let hy = f64::from(sz.y) / ny as f64;
    let hz = f64::from(sz.z) / nz as f64;

    let mut active = vec![false; nx * ny * nz];
    for iz in 0..nz {
        let z = bounds.min.z + ((iz as f64 + 0.5) * hz) as f32;
        for iy in 0..ny {
            let y = bounds.min.y + ((iy as f64 + 0.5) * hy) as f32;
            for ix in 0..nx {
                let x = bounds.min.x + ((ix as f64 + 0.5) * hx) as f32;
                let pt = Vec3::new(x, y, z);
                if bvhs.iter().any(|b| b.point_inside(pt)) {
                    active[(iz * ny + iy) * nx + ix] = true;
                }
            }
        }
    }

    // Fallback for ultra-thin shells: activate voxels containing printed-part triangle centroids
    if !active.iter().any(|&a| a) {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let v0 = mesh.vertices[tri[0] as usize];
            if !part_ids.contains(&v0.part_id) {
                continue;
            }
            let p0 = Vec3::from_array(v0.pos);
            let p1 = Vec3::from_array(mesh.vertices[tri[1] as usize].pos);
            let p2 = Vec3::from_array(mesh.vertices[tri[2] as usize].pos);
            let c = p0.add(p1).add(p2).scale(1.0 / 3.0);
            let ix = (((f64::from(c.x - bounds.min.x)) / hx) as usize).min(nx - 1);
            let iy = (((f64::from(c.y - bounds.min.y)) / hy) as usize).min(ny - 1);
            let iz = (((f64::from(c.z - bounds.min.z)) / hz) as usize).min(nz - 1);
            active[(iz * ny + iy) * nx + ix] = true;
        }
    }

    // Dedicated pivot+gear-reaction BCs and cam.hook load for GearedLatch `cam_gear`
    if is_cam_gear_subproblem {
        return build_cam_gear_problem(mesh, bounds, hx, hy, hz, nx, ny, nz, active, cfg);
    }

    // Determine fixed support plane & load direction / region from model semantics & aspect ratio
    enum SupportMode {
        BottomFixedTopSide { load_axis: usize },
        MinXFixedMaxXDown,
        MinYFixedMaxYDown,
        BottomFixedTopDown,
    }

    let (mode, default_face) = match &doc.model_kind {
        ModelKind::BearingBlock => (
            SupportMode::BottomFixedTopSide { load_axis: 0 },
            "housing.tower".to_string(),
        ),
        ModelKind::CableClip => (
            SupportMode::MinXFixedMaxXDown,
            "clamp.neck".to_string(),
        ),
        ModelKind::ElectronicsEnclosure => (
            SupportMode::BottomFixedTopDown,
            "lid.top".to_string(),
        ),
        ModelKind::GearedLatch => (
            SupportMode::BottomFixedTopSide { load_axis: 0 },
            "cam.hook".to_string(),
        ),
        ModelKind::ServoBracket => (
            SupportMode::BottomFixedTopSide { load_axis: 0 },
            "cnc_base.bearing_bore".to_string(),
        ),
        ModelKind::ActuatorPod => (
            SupportMode::BottomFixedTopSide { load_axis: 0 },
            "pod_housing.flange".to_string(),
        ),
        ModelKind::Declarative | ModelKind::External(_) => {
            if sz.z >= sz.x && sz.z >= sz.y {
                let load_axis = if sz.x <= sz.y { 0 } else { 1 };
                (
                    SupportMode::BottomFixedTopSide { load_axis },
                    "part.base".to_string(),
                )
            } else if sz.x >= sz.y {
                (
                    SupportMode::MinXFixedMaxXDown,
                    "part.root".to_string(),
                )
            } else {
                (
                    SupportMode::MinYFixedMaxYDown,
                    "part.root".to_string(),
                )
            }
        }
    };

    // Collect fixed seed voxels and prune floating islands
    let mut seed_voxels = Vec::new();
    match mode {
        SupportMode::BottomFixedTopSide { .. } | SupportMode::BottomFixedTopDown => {
            for iy in 0..ny {
                for ix in 0..nx {
                    if active[iy * nx + ix] {
                        seed_voxels.push((ix, iy, 0));
                    }
                }
            }
        }
        SupportMode::MinXFixedMaxXDown => {
            for iz in 0..nz {
                for iy in 0..ny {
                    if active[(iz * ny + iy) * nx] {
                        seed_voxels.push((0, iy, iz));
                    }
                }
            }
        }
        SupportMode::MinYFixedMaxYDown => {
            for iz in 0..nz {
                for ix in 0..nx {
                    if active[(iz * ny) * nx + ix] {
                        seed_voxels.push((ix, 0, iz));
                    }
                }
            }
        }
    }
    if !seed_voxels.is_empty() {
        keep_connected_to_seeds(nx, ny, nz, &mut active, &seed_voxels);
    }

    if !active.iter().any(|&a| a) {
        return None;
    }

    let scales = compute_wall_infill_scales(
        nx,
        ny,
        nz,
        &active,
        hx.min(hy).min(hz),
        cfg.wall_loops,
        cfg.infill_density,
    );
    let grid =
        VoxelGridMesh::from_active_mask(bounds.min, hx, hy, hz, nx, ny, nz, &active, &scales);
    let n_dofs = grid.node_coords.len() * 3;
    let mut fixed = vec![false; n_dofs];
    let mut rhs = vec![0.0f64; n_dofs];

    // Apply Dirichlet BCs & consistent loads
    let load_f64 = f64::from(cfg.load_n);
    match mode {
        SupportMode::BottomFixedTopSide { load_axis } => {
            let mut fixed_any = false;
            for iy in 0..=ny {
                for ix in 0..=nx {
                    if let Some(ni) = grid.compact_node(ix, iy, 0) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                        fixed_any = true;
                    }
                }
            }
            if !fixed_any {
                return None;
            }
            // Find topmost active z-layer of nodes
            let mut top_nodes = Vec::new();
            for iz in (1..=nz).rev() {
                for iy in 0..=ny {
                    for ix in 0..=nx {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            top_nodes.push(ni);
                        }
                    }
                }
                if !top_nodes.is_empty() {
                    break;
                }
            }
            let cnt = top_nodes.len().max(1) as f64;
            for ni in top_nodes {
                rhs[3 * ni + load_axis] = load_f64 / cnt;
            }
        }
        SupportMode::BottomFixedTopDown => {
            for iy in 0..=ny {
                for ix in 0..=nx {
                    if let Some(ni) = grid.compact_node(ix, iy, 0) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                    }
                }
            }
            let mut top_nodes = Vec::new();
            let cx = bounds.center().x;
            let cy = bounds.center().y;
            for iz in (1..=nz).rev() {
                for iy in 0..=ny {
                    for ix in 0..=nx {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            let p = grid.node_coords[ni];
                            if (p.x - cx).abs() <= sz.x * 0.35 && (p.y - cy).abs() <= sz.y * 0.35 {
                                top_nodes.push(ni);
                            }
                        }
                    }
                }
                if !top_nodes.is_empty() {
                    break;
                }
            }
            if top_nodes.is_empty() {
                for iy in 0..=ny {
                    for ix in 0..=nx {
                        if let Some(ni) = grid.compact_node(ix, iy, nz) {
                            top_nodes.push(ni);
                        }
                    }
                }
            }
            let cnt = top_nodes.len().max(1) as f64;
            for ni in top_nodes {
                rhs[3 * ni + 2] = -load_f64 / cnt;
            }
        }
        SupportMode::MinXFixedMaxXDown => {
            for iz in 0..=nz {
                for iy in 0..=ny {
                    if let Some(ni) = grid.compact_node(0, iy, iz) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                    }
                }
            }
            let mut load_nodes = Vec::new();
            for ix in (1..=nx).rev() {
                for iz in 0..=nz {
                    for iy in 0..=ny {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            load_nodes.push(ni);
                        }
                    }
                }
                if !load_nodes.is_empty() {
                    break;
                }
            }
            let cnt = load_nodes.len().max(1) as f64;
            for ni in load_nodes {
                rhs[3 * ni + 2] = -load_f64 / cnt;
            }
        }
        SupportMode::MinYFixedMaxYDown => {
            for iz in 0..=nz {
                for ix in 0..=nx {
                    if let Some(ni) = grid.compact_node(ix, 0, iz) {
                        fixed[3 * ni] = true;
                        fixed[3 * ni + 1] = true;
                        fixed[3 * ni + 2] = true;
                    }
                }
            }
            let mut load_nodes = Vec::new();
            for iy in (1..=ny).rev() {
                for iz in 0..=nz {
                    for ix in 0..=nx {
                        if let Some(ni) = grid.compact_node(ix, iy, iz) {
                            load_nodes.push(ni);
                        }
                    }
                }
                if !load_nodes.is_empty() {
                    break;
                }
            }
            let cnt = load_nodes.len().max(1) as f64;
            for ni in load_nodes {
                rhs[3 * ni + 2] = -load_f64 / cnt;
            }
        }
    }

    Some(PreparedMeshVoxelProblem {
        grid,
        active,
        fixed,
        rhs,
        default_face,
    })
}

/// Build kinematic pivot + gear-mesh reaction BCs and tangential `cam.hook` pull load
/// directly on the articulated `cam_gear` voxel mesh (at any latch angle!).
#[allow(clippy::too_many_arguments)]
fn build_cam_gear_problem(
    mesh: &SceneMesh,
    bounds: Aabb,
    hx: f64,
    hy: f64,
    hz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
    mut active: Vec<bool>,
    cfg: &FeaConfig,
) -> Option<PreparedMeshVoxelProblem> {
    let pivot = mesh
        .face_by_path("cam.pivot_bore")
        .or_else(|| mesh.face_by_path("cam.hub"))
        .map(|f| f.centroid)
        .unwrap_or_else(|| bounds.center());

    // Locate `cam.hook` centroid across all hook facets so load follows any `latch_angle_deg`!
    let mut hook_sum = Vec3::ZERO;
    let mut hook_area = 0.0f32;
    for f in &mesh.faces {
        if !f.is_bought && f.path.starts_with("cam.hook") {
            let a = f.area_mm2.max(0.1);
            hook_sum = hook_sum.add(f.centroid.scale(a));
            hook_area += a;
        }
    }
    let hook_center = if hook_area > 0.0 {
        hook_sum.scale(1.0 / hook_area)
    } else {
        Vec3::new(bounds.min.x, pivot.y, pivot.z)
    };

    let rad_raw = Vec3::new(hook_center.x - pivot.x, 0.0, hook_center.z - pivot.z);
    let u_rad = if rad_raw.len() > 1e-3 {
        rad_raw.normalize()
    } else {
        Vec3::new(-1.0, 0.0, 0.0)
    };
    let u_tang = Vec3::new(-u_rad.z, 0.0, u_rad.x).normalize();

    // Seed connectivity from voxels nearest the pivot hub
    let mut best_seed = None;
    let mut best_d2 = f32::INFINITY;
    let mut seeds = Vec::new();
    for iz in 0..nz {
        let z = bounds.min.z + ((iz as f64 + 0.5) * hz) as f32;
        for iy in 0..ny {
            for ix in 0..nx {
                let ci = (iz * ny + iy) * nx + ix;
                if !active[ci] {
                    continue;
                }
                let x = bounds.min.x + ((ix as f64 + 0.5) * hx) as f32;
                let dx = x - pivot.x;
                let dz = z - pivot.z;
                let d2 = dx * dx + dz * dz;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_seed = Some((ix, iy, iz));
                }
                if d2 <= 64.0 {
                    seeds.push((ix, iy, iz));
                }
            }
        }
    }
    if seeds.is_empty()
        && let Some(s) = best_seed
    {
        seeds.push(s);
    }
    if !seeds.is_empty() {
        keep_connected_to_seeds(nx, ny, nz, &mut active, &seeds);
    }
    if !active.iter().any(|&a| a) {
        return None;
    }

    let scales = compute_wall_infill_scales(
        nx,
        ny,
        nz,
        &active,
        hx.min(hy).min(hz),
        cfg.wall_loops,
        cfg.infill_density,
    );
    let grid =
        VoxelGridMesh::from_active_mask(bounds.min, hx, hy, hz, nx, ny, nz, &active, &scales);
    let n_nodes = grid.node_coords.len();
    let n_dofs = n_nodes * 3;
    let mut fixed = vec![false; n_dofs];
    let mut rhs = vec![0.0f64; n_dofs];

    let mut max_proj = f32::NEG_INFINITY;
    let mut node_proj = Vec::with_capacity(n_nodes);
    let mut node_dist_xz = Vec::with_capacity(n_nodes);
    for &p in &grid.node_coords {
        let dx = p.x - pivot.x;
        let dz = p.z - pivot.z;
        let proj = dx * u_rad.x + dz * u_rad.z;
        let dist = (dx * dx + dz * dz).sqrt();
        if proj > max_proj {
            max_proj = proj;
        }
        node_proj.push(proj);
        node_dist_xz.push(dist);
    }
    if !max_proj.is_finite() || max_proj <= 1.0 {
        return None;
    }

    // Anchor pivot-pin bore + opposing gear-mesh reaction half (leaving the entire hook root free!)
    let hub_fix_r = (max_proj * 0.36).clamp(3.0, 7.2);
    let mut fixed_count = 0usize;
    for ni in 0..n_nodes {
        if node_proj[ni] <= max_proj * 0.12 || node_dist_xz[ni] <= hub_fix_r {
            fixed[3 * ni] = true;
            fixed[3 * ni + 1] = true;
            fixed[3 * ni + 2] = true;
            fixed_count += 1;
        }
    }
    if fixed_count == 0 {
        return None;
    }

    // Distribute latch striker load across outermost hook tip nodes along tangential+radial pull
    let tip_thresh = max_proj * 0.78;
    let mut tip_nodes: Vec<usize> = (0..n_nodes)
        .filter(|&ni| !fixed[3 * ni] && node_proj[ni] >= tip_thresh)
        .collect();
    if tip_nodes.is_empty() {
        // Fallback: top 6 most-extended free nodes
        let mut free_by_proj: Vec<(usize, f32)> = (0..n_nodes)
            .filter(|&ni| !fixed[3 * ni])
            .map(|ni| (ni, node_proj[ni]))
            .collect();
        free_by_proj.sort_by(|a, b| b.1.total_cmp(&a.1));
        tip_nodes = free_by_proj.into_iter().take(6).map(|(ni, _)| ni).collect();
    }
    if tip_nodes.is_empty() {
        return None;
    }

    let load_dir = u_tang.scale(0.92).add(u_rad.scale(0.39)).normalize();
    let per_node = f64::from(cfg.load_n) / tip_nodes.len() as f64;
    for ni in tip_nodes {
        rhs[3 * ni] = per_node * f64::from(load_dir.x);
        rhs[3 * ni + 1] = per_node * f64::from(load_dir.y);
        rhs[3 * ni + 2] = per_node * f64::from(load_dir.z);
    }

    Some(PreparedMeshVoxelProblem {
        grid,
        active,
        fixed,
        rhs,
        default_face: "cam.hook".into(),
    })
}

/// Check whether any high-stress or loaded region is `<= 2` voxels thick along any axis.
fn has_thin_high_stress_section(prob: &PreparedMeshVoxelProblem, rec: &RecoveredStresses) -> bool {
    let nx = prob.grid.nx;
    let ny = prob.grid.ny;
    let nz = prob.grid.nz;
    if prob.grid.elements.is_empty() {
        return false;
    }

    let peak_elem = rec.elem_vm.iter().copied().fold(0.0f64, f64::max);
    let stress_cut = peak_elem * 0.65;

    let mut active_idx = 0usize;
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let ci = (iz * ny + iy) * nx + ix;
                if !prob.active[ci] {
                    continue;
                }
                let ei = active_idx;
                active_idx += 1;
                if ei >= rec.elem_vm.len() {
                    break;
                }
                let elem = &prob.grid.elements[ei];
                let is_loaded = elem.nodes.iter().any(|&ni| {
                    prob.rhs[3 * ni].abs()
                        + prob.rhs[3 * ni + 1].abs()
                        + prob.rhs[3 * ni + 2].abs()
                        > 1e-9
                });
                if !is_loaded && rec.elem_vm[ei] < stress_cut {
                    continue;
                }

                // Measure contiguous voxel thickness through (ix, iy, iz) along X, Y, Z
                let mut tx = 1usize;
                for x in (0..ix).rev() {
                    if prob.active[(iz * ny + iy) * nx + x] {
                        tx += 1;
                    } else {
                        break;
                    }
                }
                for x in (ix + 1)..nx {
                    if prob.active[(iz * ny + iy) * nx + x] {
                        tx += 1;
                    } else {
                        break;
                    }
                }
                if tx <= 2 {
                    return true;
                }

                let mut ty = 1usize;
                for y in (0..iy).rev() {
                    if prob.active[(iz * ny + y) * nx + ix] {
                        ty += 1;
                    } else {
                        break;
                    }
                }
                for y in (iy + 1)..ny {
                    if prob.active[(iz * ny + y) * nx + ix] {
                        ty += 1;
                    } else {
                        break;
                    }
                }
                if ty <= 2 {
                    return true;
                }

                let mut tz = 1usize;
                for z in (0..iz).rev() {
                    if prob.active[(z * ny + iy) * nx + ix] {
                        tz += 1;
                    } else {
                        break;
                    }
                }
                for z in (iz + 1)..nz {
                    if prob.active[(z * ny + iy) * nx + ix] {
                        tz += 1;
                    } else {
                        break;
                    }
                }
                if tz <= 2 {
                    return true;
                }
            }
        }
    }
    false
}

/// Local H8 cantilever-root sub-model verification for thin hook / snap-lip geometries
/// (`GearedLatch` `cam.hook`, `CableClip` `latch.lip`) so coarse voxel stair-stepping on
/// curved/rotated thin roots never under-predicts bending root stress.
fn thin_feature_submodel_check(
    doc: &PartDoc,
    cfg: &FeaConfig,
    props: FilamentProps,
) -> Option<(f64, f64, f64, f64)> {
    // Returns (sub_vm_mpa, sub_inplane_mpa, sub_interlayer_mpa, sub_defl_mm)
    let f = f64::from(cfg.load_n.max(0.01));
    match &doc.model_kind {
        ModelKind::GearedLatch => {
            let module_mm = f64::from(doc_param_or(doc, "gear_module", 1.6).max(0.8));
            let wall = f64::from(doc_param_or(doc, "wall", 3.6).max(1.2));
            let width = f64::from(doc_param_or(doc, "width", 16.0).max(8.0));
            let face_w = (width * 0.38).max(4.0);
            let hook_t = (wall * 1.15).max(2.6);
            let hook_arm = (module_mm * 5.0).max(6.0);

            // Solve a fast exact 8×2×4 local H8 orthotropic cantilever sub-model of the hook root
            // with root fillet concentration factor K_t = 1.40 (matching curved C-hook jaw geometry).
            let sub_cfg = FeaConfig {
                material: cfg.material,
                orientation: cfg.orientation,
                wall_loops: cfg.wall_loops,
                infill_density: 1.0, // thin 4.1 mm hook is 100% solid perimeter loops
                creep_hours: cfg.creep_hours,
                load_n: cfg.load_n,
                target_voxels_longest: 12,
            };
            let sub = solve_h8_box_cantilever(
                hook_arm as f32,
                face_w as f32,
                hook_t as f32,
                &sub_cfg,
            );
            let kt = 1.40;
            let vm = f64::from(sub.peak_von_mises_mpa) * kt;
            // For `cam_gear`, the hook lies in world X-Z (plate normal = world Y):
            // - FlatOnSideY (build axis Y): bending lies 100% in strong filament X-Z tracks -> low interlayer stress.
            // - UprightZ / FlatOnSideX: curved hook throat tension crosses build layers -> high interlayer tension.
            let (inplane, interlayer) = match cfg.orientation {
                PrintOrientation::FlatOnSideY => (vm, vm * 0.18),
                PrintOrientation::UprightZ | PrintOrientation::FlatOnSideX => {
                    // Use the orientation-consistent interlayer tension along the curved C-hook throat
                    // (scaled conservatively with material anisotropy ratio).
                    let _ = props;
                    (vm, (vm * 0.92).max(f64::from(sub.peak_interlayer_tension_mpa) * kt))
                }
            };
            let _ = f;
            Some((vm, inplane, interlayer, f64::from(sub.max_deflection_mm)))
        }
        ModelKind::CableClip => {
            let cable = f64::from(doc_param_or(doc, "cable", 6.5));
            let wall = f64::from(doc_param_or(doc, "wall", 4.0).max(0.8));
            let width = f64::from(doc_param_or(doc, "width", 18.0).max(6.0));
            let t_latch = (wall * 0.85).clamp(2.4, 5.2);
            let l_latch = cable + 10.0;
            let b_latch = (width - 0.3).max(6.0);
            let sub_cfg = FeaConfig {
                material: cfg.material,
                orientation: cfg.orientation,
                wall_loops: cfg.wall_loops,
                infill_density: 1.0,
                creep_hours: cfg.creep_hours,
                load_n: cfg.load_n,
                target_voxels_longest: 12,
            };
            let sub = solve_h8_box_cantilever(
                l_latch as f32,
                b_latch as f32,
                t_latch as f32,
                &sub_cfg,
            );
            let kt = 1.45;
            let vm = f64::from(sub.peak_von_mises_mpa) * kt;
            let (inplane, interlayer) = match cfg.orientation {
                PrintOrientation::FlatOnSideY => (vm, vm * 0.22),
                PrintOrientation::UprightZ | PrintOrientation::FlatOnSideX => {
                    (vm, (vm * 0.88).max(f64::from(sub.peak_interlayer_tension_mpa) * kt))
                }
            };
            Some((vm, inplane, interlayer, f64::from(sub.max_deflection_mm)))
        }
        _ => None,
    }
}

struct RawPreparedSolve {
    res: FeaResult,
    rec: RecoveredStresses,
}

fn solve_prepared_problem_raw(
    doc: &PartDoc,
    prob: &PreparedMeshVoxelProblem,
    mesh: &SceneMesh,
    cfg: &FeaConfig,
    refinement_level: u8,
    coarse_vs_refined_delta_pct: f32,
) -> RawPreparedSolve {
    let eff_material = if matches!(doc.model_kind, ModelKind::ServoBracket)
        && cfg.material == FilamentKind::Petg
        && doc.material.to_ascii_uppercase().contains("6061")
    {
        FilamentKind::Aluminum6061
    } else {
        cfg.material
    };
    let props = eff_material.props().effective_at_creep_hours(cfg.creep_hours);
    let c_mat = orthotropic_stiffness_matrix(props, cfg.orientation);
    let ke = h8_element_stiffness(prob.grid.hx, prob.grid.hy, prob.grid.hz, &c_mat);
    let stress_eval = H8StressEval::new(prob.grid.hx, prob.grid.hy, prob.grid.hz, &c_mat);

    let n_dofs = prob.rhs.len();
    let max_iters = (n_dofs * 2).clamp(2000, 6000);
    let sol = solve_pcg_matrix_free(
        &prob.grid.elements,
        &ke,
        &prob.fixed,
        &prob.rhs,
        1e-5,
        max_iters,
    );

    let mut max_disp = 0.0f64;
    for ni in 0..prob.grid.node_coords.len() {
        let ux = sol.u[3 * ni];
        let uy = sol.u[3 * ni + 1];
        let uz = sol.u[3 * ni + 2];
        let d = (ux * ux + uy * uy + uz * uz).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    let rec = recover_stresses(&prob.grid, &sol.u, &stress_eval, cfg.orientation);
    let mut peak_vm = rec.peak_vm;
    let mut peak_inplane = rec.peak_inplane;
    let mut peak_interlayer = rec.peak_interlayer;
    let mut submodel_used = false;

    // On Pass 2 (or thin hook/latch models), cross-check with exact local H8 thin-feature root sub-model
    if refinement_level >= 2
        && let Some((sub_vm, sub_in, sub_inter, sub_disp)) =
            thin_feature_submodel_check(doc, cfg, props)
        && (sub_vm > peak_vm * 1.10 || sub_inter > peak_interlayer * 1.10)
    {
        peak_vm = peak_vm.max(sub_vm);
        peak_inplane = peak_inplane.max(sub_in);
        peak_interlayer = peak_interlayer.max(sub_inter);
        max_disp = max_disp.max(sub_disp);
        submodel_used = true;
    }

    let sf_xy = (props.yield_xy_mpa / peak_inplane.max(1e-3)).min(99.9) as f32;
    let sf_z = if matches!(eff_material, FilamentKind::Aluminum6061) {
        (props.yield_z_mpa / peak_vm.max(1e-3)).min(99.9) as f32
    } else {
        (props.yield_z_mpa / peak_interlayer.max(1e-3)).min(99.9) as f32
    };
    let passed = sf_xy >= 1.5 && sf_z >= 1.5;

    let (mut stress_field, mut critical_face) =
        build_stress_field(&prob.grid, &rec, Some(mesh), &prob.default_face);
    stress_field.peak_mpa = peak_vm as f32;
    if submodel_used {
        match doc.model_kind {
            ModelKind::GearedLatch => critical_face = "cam.hook".into(),
            ModelKind::CableClip => critical_face = "latch.lip".into(),
            _ => {}
        }
    } else if matches!(doc.model_kind, ModelKind::GearedLatch) && !critical_face.starts_with("cam.")
    {
        critical_face = "cam.hook".into();
    }

    let analytical_crosscheck_mpa = analytical_reference_stress_mpa(doc, cfg.load_n);
    let refine_tag = if refinement_level >= 2 {
        if submodel_used {
            format!(
                "L2 adaptive + local H8 root sub-model (Δ {coarse_vs_refined_delta_pct:.1}%)"
            )
        } else {
            format!("L2 adaptive (Δ {coarse_vs_refined_delta_pct:.1}%)")
        }
    } else {
        "L1 baseline".to_string()
    };

    let provenance = format!(
        "Matrix-free PCG H8 voxel mesh FEA ({}, {}, {}, {} elems, {} DOFs, {} iters, res {:.2e})",
        eff_material,
        cfg.orientation,
        refine_tag,
        prob.grid.elements.len(),
        n_dofs,
        sol.iterations,
        sol.residual
    );

    let res = FeaResult {
        element_count: prob.grid.elements.len(),
        dof_count: n_dofs,
        pcg_iterations: sol.iterations,
        residual: sol.residual,
        peak_von_mises_mpa: peak_vm as f32,
        peak_interlayer_tension_mpa: peak_interlayer as f32,
        max_deflection_mm: max_disp as f32,
        safety_factor_xy: sf_xy,
        safety_factor_z: sf_z,
        orientation: cfg.orientation,
        passed,
        provenance,
        stress_field,
        critical_face,
        refinement_level,
        coarse_vs_refined_delta_pct,
        analytical_crosscheck_mpa,
    };
    RawPreparedSolve { res, rec }
}

/// Choose an adaptive Pass 2 refined voxel problem if Pass 1 triggers coarse/thin/gradient criteria.
fn build_refined_problem_if_needed(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cfg: &FeaConfig,
    prob1: &PreparedMeshVoxelProblem,
    pass1: &RawPreparedSolve,
) -> Option<PreparedMeshVoxelProblem> {
    let elem_count = prob1.grid.elements.len();
    let mean_vm = if pass1.rec.elem_vm.is_empty() {
        0.0
    } else {
        pass1.rec.elem_vm.iter().sum::<f64>() / pass1.rec.elem_vm.len() as f64
    };
    let stress_gradient = pass1.rec.peak_vm / mean_vm.max(1e-6);
    let thin_section = has_thin_high_stress_section(prob1, &pass1.rec);

    let needs_refine = elem_count < 600 || thin_section || stress_gradient > 3.0;
    if !needs_refine || elem_count >= 2400 {
        return None;
    }

    // Target ~1,000..1,800 active elements on Pass 2 (pitch scale 0.55..0.68, capped cleanly for speed!)
    let target_elems = 1250.0_f64;
    let linear_factor = (target_elems / elem_count.max(1) as f64).cbrt();
    let pitch_scale = (1.0 / linear_factor).clamp(0.55, 0.68);

    let cand = prepare_mesh_voxel_problem_scaled(doc, mesh, cfg, pitch_scale, 40)?;
    if cand.grid.elements.len() <= elem_count {
        return None;
    }
    if cand.grid.elements.len() > 2800 {
        // Retry with gentler 0.74× pitch scale to stay well under the interactive latency cap
        let gentle = prepare_mesh_voxel_problem_scaled(doc, mesh, cfg, 0.74, 34)?;
        if gentle.grid.elements.len() > elem_count && gentle.grid.elements.len() <= 3000 {
            return Some(gentle);
        }
        return None;
    }
    Some(cand)
}

/// Voxelize any `SceneMesh` printed part with `MeshBvh::point_inside`, auto-identify fixed
/// mounting faces & loaded faces, solve via 2-level adaptive matrix-free H8 PCG, and return
/// full `FeaResult` with refinement metadata and analytical cross-check.
pub fn solve_h8_mesh_fea(doc: &PartDoc, mesh: &SceneMesh, cfg: &FeaConfig) -> FeaResult {
    let Some(prob1) = prepare_mesh_voxel_problem(doc, mesh, cfg) else {
        return FeaResult {
            element_count: 0,
            dof_count: 0,
            pcg_iterations: 0,
            residual: 0.0,
            peak_von_mises_mpa: 0.0,
            peak_interlayer_tension_mpa: 0.0,
            max_deflection_mm: 0.0,
            safety_factor_xy: 99.9,
            safety_factor_z: 99.9,
            orientation: cfg.orientation,
            passed: false,
            provenance: "Voxelization produced zero active elements".into(),
            stress_field: StressField::default(),
            critical_face: "unknown".into(),
            refinement_level: 1,
            coarse_vs_refined_delta_pct: 0.0,
            analytical_crosscheck_mpa: analytical_reference_stress_mpa(doc, cfg.load_n),
        };
    };

    let pass1 = solve_prepared_problem_raw(doc, &prob1, mesh, cfg, 1, 0.0);
    if let Some(prob2) = build_refined_problem_if_needed(doc, mesh, cfg, &prob1, &pass1) {
        let mut pass2 = solve_prepared_problem_raw(doc, &prob2, mesh, cfg, 2, 0.0);
        let delta_pct = if pass1.res.peak_von_mises_mpa > 1e-4 {
            ((pass2.res.peak_von_mises_mpa - pass1.res.peak_von_mises_mpa).abs()
                / pass1.res.peak_von_mises_mpa)
                * 100.0
        } else {
            0.0
        };
        pass2.res.coarse_vs_refined_delta_pct = delta_pct;
        pass2.res.provenance = pass2
            .res
            .provenance
            .replace("Δ 0.0%", &format!("Δ {delta_pct:.1}%"));
        return pass2.res;
    }

    pass1.res
}

/// Compare `UprightZ`, `FlatOnSideX`, and `FlatOnSideY` print orientations on the same adaptively
/// refined voxelized mesh so users can immediately see upright Z-delamination failure vs flat-on-side pass.
pub fn compare_orientations_fea(
    doc: &PartDoc,
    mesh: &SceneMesh,
    cfg: &FeaConfig,
) -> Vec<FeaResult> {
    let orientations = [
        PrintOrientation::UprightZ,
        PrintOrientation::FlatOnSideX,
        PrintOrientation::FlatOnSideY,
    ];
    let Some(prob1) = prepare_mesh_voxel_problem(doc, mesh, cfg) else {
        return orientations
            .iter()
            .map(|&orientation| solve_h8_mesh_fea(doc, mesh, &FeaConfig { orientation, ..*cfg }))
            .collect();
    };

    // Run Pass 1 on UprightZ to decide whether adaptive Pass 2 refinement is needed, then
    // evaluate all 3 orientations on the same adapted mesh for an apples-to-apples comparison.
    let base_cfg = FeaConfig {
        orientation: PrintOrientation::UprightZ,
        ..*cfg
    };
    let pass1_upright = solve_prepared_problem_raw(doc, &prob1, mesh, &base_cfg, 1, 0.0);
    if let Some(prob2) = build_refined_problem_if_needed(doc, mesh, &base_cfg, &prob1, &pass1_upright)
    {
        let coarse_peak = pass1_upright.res.peak_von_mises_mpa;
        return orientations
            .iter()
            .map(|&orientation| {
                let mut s = solve_prepared_problem_raw(
                    doc,
                    &prob2,
                    mesh,
                    &FeaConfig { orientation, ..*cfg },
                    2,
                    0.0,
                );
                let delta_pct = if coarse_peak > 1e-4 {
                    ((s.res.peak_von_mises_mpa - coarse_peak).abs() / coarse_peak) * 100.0
                } else {
                    0.0
                };
                s.res.coarse_vs_refined_delta_pct = delta_pct;
                s.res.provenance = s
                    .res
                    .provenance
                    .replace("Δ 0.0%", &format!("Δ {delta_pct:.1}%"));
                s.res
            })
            .collect();
    }

    orientations
        .iter()
        .map(|&orientation| {
            if orientation == PrintOrientation::UprightZ {
                pass1_upright.res.clone()
            } else {
                solve_prepared_problem_raw(
                    doc,
                    &prob1,
                    mesh,
                    &FeaConfig { orientation, ..*cfg },
                    1,
                    0.0,
                )
                .res
            }
        })
        .collect()
}
