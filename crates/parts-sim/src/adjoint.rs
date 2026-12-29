#![forbid(unsafe_code)]

//! Matrix-free discrete adjoint physics gradients (`GIN-5848` Part A).
//!
//! Solves `K(p) u = f(p)` and the corresponding discrete adjoint system
//! `K(p)^T λ = ∂J/∂u` via matrix-free Jacobi-preconditioned Conjugate Gradient
//! (PCG), producing exact analytical sensitivities:
//!
//! `dJ/dp = ∂J/∂p - λ^T ( (∂K/∂p) u - ∂f/∂p )`
//!
//! Supports:
//! - Exact Hermite multi-element beam adjoint gradients for compliance, tip
//!   deflection, root bending stress, safety factor, and mass
//! - General SPD matrix-free discrete adjoint operators
//! - Model-level parametric sensitivity sweeps (`compute_model_gradients`) across
//!   every bounded `param` in any `.parts` document to rank the highest
//!   `dSF / dMass` Pareto lever for coding agents (`parts try --gradients --json`).

use crate::{FeaConfig, FilamentKind, SimInputs, simulate, solve_h8_mesh_fea};
use parts_geom::{PartKind, SceneMesh};
use parts_lang::{DagCache, ModelKind, PartDoc, build_scene_for_doc, build_scene_incremental};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Number of Euler–Bernoulli Hermite beam elements used in `solve_cantilever_adjoint`.
const CANTILEVER_BEAM_ELEMENTS: usize = 8;

/// Cantilever beam design specification for exact discrete adjoint sensitivity analysis.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CantileverAdjointSpec {
    pub length_mm: f64,
    pub width_mm: f64,
    pub height_mm: f64,
    pub load_n: f64,
    pub e_mpa: f64,
    pub yield_mpa: f64,
    pub density_g_cm3: f64,
}

impl Default for CantileverAdjointSpec {
    fn default() -> Self {
        Self {
            length_mm: 60.0,
            width_mm: 16.0,
            height_mm: 8.0,
            load_n: 35.0,
            e_mpa: 2100.0,
            yield_mpa: 26.0,
            density_g_cm3: 1.27,
        }
    }
}

/// Exact structural state and discrete adjoint derivatives for a rectangular cantilever beam.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CantileverAdjointResult {
    /// Structural compliance `c = f^T u` in `N·mm == mJ`.
    pub compliance_mj: f64,
    /// Transverse tip deflection at the free end (mm).
    pub tip_deflection_mm: f64,
    /// Maximum outer-fiber bending stress at the clamped root (MPa).
    pub root_stress_mpa: f64,
    /// Structural safety factor `yield_mpa / root_stress_mpa`.
    pub safety_factor: f64,
    /// Total beam mass (g).
    pub mass_g: f64,
    /// Exact adjoint derivative `∂c/∂h` (mJ/mm).
    pub d_compliance_dh: f64,
    /// Exact adjoint derivative `∂c/∂b` (mJ/mm).
    pub d_compliance_db: f64,
    /// Exact adjoint derivative `∂u_tip/∂h` (mm/mm).
    pub d_deflection_dh: f64,
    /// Exact adjoint derivative `∂u_tip/∂b` (mm/mm).
    pub d_deflection_db: f64,
    /// Exact adjoint derivative `∂SF/∂h` (1/mm).
    pub d_sf_dh: f64,
    /// Exact adjoint derivative `∂SF/∂b` (1/mm).
    pub d_sf_db: f64,
    /// Exact derivative `∂m/∂h` (g/mm).
    pub d_mass_dh: f64,
    /// Exact derivative `∂m/∂b` (g/mm).
    pub d_mass_db: f64,
}

/// Single-parameter sensitivity entry for coding-agent inverse design (`--gradients --json`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamGradient {
    pub param_name: String,
    pub current_value: f64,
    pub unit: String,
    pub d_sf_dp: f64,
    pub d_mass_dp: f64,
    pub d_compliance_dp: f64,
    /// Safety factor gained per gram of mass spent when moving along `suggested_delta`.
    pub sf_per_gram: f64,
    /// Recommended bounded parameter change (+ or - step) to improve safety factor.
    pub suggested_delta: f64,
}

/// Model-level parametric sensitivity report ranked by highest `dSF / dMass` Pareto efficiency.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModelGradientReport {
    pub model_name: String,
    pub load_n: f32,
    pub baseline_sf: f64,
    pub baseline_mass_g: f64,
    pub baseline_compliance_mj: f64,
    pub gradients: Vec<ParamGradient>,
    pub best_pareto_param: Option<String>,
    pub summary: String,
}

// ============================================================================
// Matrix-Free Jacobi-PCG & General Discrete Adjoint Primitives
// ============================================================================

#[inline]
fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

/// Matrix-free Jacobi-preconditioned Conjugate Gradient solver for SPD systems `A x = b`.
///
/// `apply_a(v, out)` writes `A * v` into `out`; `diag` supplies the positive diagonal of `A`.
pub fn solve_jacobi_pcg<F>(
    n: usize,
    diag: &[f64],
    rhs: &[f64],
    mut apply_a: F,
    tol: f64,
    max_iters: usize,
) -> (Vec<f64>, f64, usize)
where
    F: FnMut(&[f64], &mut [f64]),
{
    let mut x = vec![0.0; n];
    if n == 0 {
        return (x, 0.0, 0);
    }

    let b_norm = dot(rhs, rhs).sqrt();
    if b_norm <= 1e-30 {
        return (x, 0.0, 0);
    }

    let inv_diag: Vec<f64> = diag
        .iter()
        .map(|&d| if d.abs() > 1e-30 { 1.0 / d } else { 1.0 })
        .collect();

    let mut r = rhs.to_vec();
    let mut z: Vec<f64> = r
        .iter()
        .zip(inv_diag.iter())
        .map(|(&ri, &di)| ri * di)
        .collect();
    let mut p = z.clone();
    let mut ap = vec![0.0; n];
    let mut rz_old = dot(&r, &z);

    let mut iters = 0;
    let mut rel_res = 1.0;

    for iter in 1..=max_iters {
        iters = iter;
        apply_a(&p, &mut ap);
        let p_ap = dot(&p, &ap);
        if p_ap <= 1e-30 {
            break;
        }
        let alpha = rz_old / p_ap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }

        rel_res = dot(&r, &r).sqrt() / b_norm;
        if rel_res <= tol {
            break;
        }

        for i in 0..n {
            z[i] = r[i] * inv_diag[i];
        }
        let rz_new = dot(&r, &z);
        if rz_old.abs() <= 1e-30 {
            break;
        }
        let beta = rz_new / rz_old;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
        rz_old = rz_new;
    }

    (x, rel_res, iters)
}

/// Exact discrete adjoint derivative for compliance `c(p) = f(p)^T u(p)` on symmetric `K(p)`:
///
/// Since `K λ = f` implies `λ = u`:
/// `dc/dp = -u^T (∂K/∂p u) + 2 u^T (∂f/∂p)`.
pub fn adjoint_compliance_gradient(u: &[f64], dk_dp_u: &[f64], df_dp: &[f64]) -> f64 {
    -dot(u, dk_dp_u) + 2.0 * dot(u, df_dp)
}

/// Exact discrete adjoint derivative for an arbitrary scalar objective `J(u, p)`:
///
/// Given adjoint vector `λ` satisfying `K^T λ = ∂J/∂u`,
/// `dJ/dp = ∂J/∂p - λ^T ( (∂K/∂p) u - ∂f/∂p )`.
pub fn adjoint_functional_gradient(
    dj_dp_explicit: f64,
    lambda: &[f64],
    dk_dp_u: &[f64],
    df_dp: &[f64],
) -> f64 {
    let mut inner = 0.0;
    for i in 0..lambda.len() {
        inner += lambda[i] * (dk_dp_u[i] - df_dp[i]);
    }
    dj_dp_explicit - inner
}

// ============================================================================
// Multi-Element Hermite Beam Matrix-Free Assembly & Exact Adjoint Solver
// ============================================================================

/// 4×4 Euler–Bernoulli Hermite beam element stiffness matrix for element length `le`
/// and flexural rigidity `ei = E * I` (units: `N/mm`, `N`, `N·mm`).
#[inline]
fn hermite_ke(ei: f64, le: f64) -> [[f64; 4]; 4] {
    let c = ei / (le * le * le);
    let l = le;
    let l2 = le * le;
    [
        [12.0 * c, 6.0 * l * c, -12.0 * c, 6.0 * l * c],
        [6.0 * l * c, 4.0 * l2 * c, -6.0 * l * c, 2.0 * l2 * c],
        [-12.0 * c, -6.0 * l * c, 12.0 * c, -6.0 * l * c],
        [6.0 * l * c, 2.0 * l2 * c, -6.0 * l * c, 4.0 * l2 * c],
    ]
}

/// Matrix-free application `y = K_beam(ei_per_elem) * x` on clamped-free beam DOFs.
///
/// Node 0 is clamped (`w_0 = 0, θ_0 = 0`). Free DOFs are ordered `[w_1, θ_1, ..., w_N, θ_N]`.
fn apply_hermite_beam_operator(ei_per_elem: &[f64], le: f64, x: &[f64], out: &mut [f64]) {
    out.fill(0.0);
    for (e, &ei) in ei_per_elem.iter().enumerate() {
        let ke = hermite_ke(ei, le);
        let mut ue = [0.0; 4];
        if e > 0 {
            let idx0 = 2 * (e - 1);
            ue[0] = x[idx0];
            ue[1] = x[idx0 + 1];
        }
        let idx1 = 2 * e;
        ue[2] = x[idx1];
        ue[3] = x[idx1 + 1];

        let mut fe = [0.0; 4];
        for r in 0..4 {
            fe[r] = ke[r][0] * ue[0] + ke[r][1] * ue[1] + ke[r][2] * ue[2] + ke[r][3] * ue[3];
        }

        if e > 0 {
            let idx0 = 2 * (e - 1);
            out[idx0] += fe[0];
            out[idx0 + 1] += fe[1];
        }
        out[idx1] += fe[2];
        out[idx1 + 1] += fe[3];
    }
}

/// Exact diagonal of the assembled clamped-free Hermite beam stiffness matrix (for Jacobi-PCG).
fn hermite_beam_diagonal(ei_per_elem: &[f64], le: f64) -> Vec<f64> {
    let n_free = 2 * ei_per_elem.len();
    let mut diag = vec![0.0; n_free];
    for (e, &ei) in ei_per_elem.iter().enumerate() {
        let ke = hermite_ke(ei, le);
        if e > 0 {
            let idx0 = 2 * (e - 1);
            diag[idx0] += ke[0][0];
            diag[idx0 + 1] += ke[1][1];
        }
        let idx1 = 2 * e;
        diag[idx1] += ke[2][2];
        diag[idx1 + 1] += ke[3][3];
    }
    diag
}

/// Solve the clamped-free cantilever beam using multi-element Hermite FE assembly
/// and compute exact discrete adjoint gradients with respect to section height `h` and width `b`.
pub fn solve_cantilever_adjoint(spec: &CantileverAdjointSpec) -> CantileverAdjointResult {
    let l = spec.length_mm.max(1e-3);
    let b = spec.width_mm.max(1e-3);
    let h = spec.height_mm.max(1e-3);
    let load_n = spec.load_n;
    let e_mpa = spec.e_mpa.max(1.0);
    let yield_mpa = spec.yield_mpa.max(1e-3);
    let rho_g_mm3 = spec.density_g_cm3.max(1e-6) * 1e-3;

    let n_elem = CANTILEVER_BEAM_ELEMENTS;
    let n_free = 2 * n_elem;
    let le = l / n_elem as f64;

    // Exact section inertia I = b h^3 / 12 and analytical derivatives ∂I/∂b, ∂I/∂h
    let i_sec = b * h * h * h / 12.0;
    let di_db = h * h * h / 12.0;
    let di_dh = b * h * h / 4.0;

    let ei_elem = vec![e_mpa * i_sec; n_elem];
    let dei_db_elem = vec![e_mpa * di_db; n_elem];
    let dei_dh_elem = vec![e_mpa * di_dh; n_elem];

    let diag = hermite_beam_diagonal(&ei_elem, le);

    // Tip transverse force vector f (free end transverse DOF is n_free - 2)
    let tip_dof = n_free - 2;
    let mut f = vec![0.0; n_free];
    f[tip_dof] = load_n;
    let df_zero = vec![0.0; n_free];

    // 1. Forward state solve: K u = f via matrix-free Jacobi-PCG
    let (u, _res_u, _it_u) = solve_jacobi_pcg(
        n_free,
        &diag,
        &f,
        |v, out| apply_hermite_beam_operator(&ei_elem, le, v, out),
        1e-13,
        4000,
    );

    // 2. Matrix-free element stiffness derivatives applied to state u: (∂K/∂b) u and (∂K/∂h) u
    let mut dk_db_u = vec![0.0; n_free];
    let mut dk_dh_u = vec![0.0; n_free];
    apply_hermite_beam_operator(&dei_db_elem, le, &u, &mut dk_db_u);
    apply_hermite_beam_operator(&dei_dh_elem, le, &u, &mut dk_dh_u);

    // 3. Compliance J_c = f^T u (N·mm == mJ); self-adjoint λ_c = u
    let compliance_mj = dot(&f, &u);
    let d_compliance_db = adjoint_compliance_gradient(&u, &dk_db_u, &df_zero);
    let d_compliance_dh = adjoint_compliance_gradient(&u, &dk_dh_u, &df_zero);

    // 4. Tip deflection J_u = e_tip^T u; solve K λ_tip = e_tip
    let mut e_tip = vec![0.0; n_free];
    e_tip[tip_dof] = 1.0;
    let (lambda_tip, _res_t, _it_t) = solve_jacobi_pcg(
        n_free,
        &diag,
        &e_tip,
        |v, out| apply_hermite_beam_operator(&ei_elem, le, v, out),
        1e-13,
        4000,
    );
    let tip_deflection_mm = u[tip_dof];
    let d_deflection_db = adjoint_functional_gradient(0.0, &lambda_tip, &dk_db_u, &df_zero);
    let d_deflection_dh = adjoint_functional_gradient(0.0, &lambda_tip, &dk_dh_u, &df_zero);

    // 5. Root outer-fiber bending stress σ_root = E * (h / 2) * κ(0) = d(h)^T u
    //    For Hermite element 0 with clamped root (w_0 = θ_0 = 0):
    //    κ(0) = (6 / le^2) * w_1 - (2 / le) * θ_1
    let sign_load = if load_n >= 0.0 { 1.0 } else { -1.0 };
    let kappa_0 = sign_load * ((6.0 / (le * le)) * u[0] - (2.0 / le) * u[1]);
    let root_stress_mpa = (e_mpa * (0.5 * h) * kappa_0).abs().max(1e-12);

    let mut d_sigma_du = vec![0.0; n_free];
    d_sigma_du[0] = sign_load * e_mpa * (0.5 * h) * (6.0 / (le * le));
    d_sigma_du[1] = sign_load * e_mpa * (0.5 * h) * (-2.0 / le);

    let (lambda_sigma, _res_s, _it_s) = solve_jacobi_pcg(
        n_free,
        &diag,
        &d_sigma_du,
        |v, out| apply_hermite_beam_operator(&ei_elem, le, v, out),
        1e-13,
        4000,
    );

    // Explicit partials: ∂σ/∂b = 0, ∂σ/∂h = E * 0.5 * κ(0) = σ / h
    let d_sigma_db = adjoint_functional_gradient(0.0, &lambda_sigma, &dk_db_u, &df_zero);
    let d_sigma_dh =
        adjoint_functional_gradient(0.5 * e_mpa * kappa_0, &lambda_sigma, &dk_dh_u, &df_zero);

    // 6. Safety factor SF = yield / σ_root -> dSF/dp = -(SF / σ_root) * dσ/dp
    let safety_factor = yield_mpa / root_stress_mpa;
    let d_sf_db = -(safety_factor / root_stress_mpa) * d_sigma_db;
    let d_sf_dh = -(safety_factor / root_stress_mpa) * d_sigma_dh;

    // 7. Exact mass m = L * b * h * rho_g_mm3 and derivatives
    let mass_g = l * b * h * rho_g_mm3;
    let d_mass_db = l * h * rho_g_mm3;
    let d_mass_dh = l * b * rho_g_mm3;

    CantileverAdjointResult {
        compliance_mj,
        tip_deflection_mm,
        root_stress_mpa,
        safety_factor,
        mass_g,
        d_compliance_dh,
        d_compliance_db,
        d_deflection_dh,
        d_deflection_db,
        d_sf_dh,
        d_sf_db,
        d_mass_dh,
        d_mass_db,
    }
}

/// Multi-segment variable-height cantilever adjoint gradient `∂c/∂h_e` for every element `e`.
///
/// Demonstrates general vector-parameter matrix-free adjoint gradients (`K u = f`, `dc/dh_e = -u_e^T (∂k_e/∂h_e) u_e`).
pub fn solve_variable_beam_compliance_gradients(
    length_mm: f64,
    width_mm: f64,
    element_heights_mm: &[f64],
    load_n: f64,
    e_mpa: f64,
) -> (f64, Vec<f64>) {
    let n_elem = element_heights_mm.len().max(1);
    let n_free = 2 * n_elem;
    let le = length_mm.max(1e-3) / n_elem as f64;
    let b = width_mm.max(1e-3);
    let e_mod = e_mpa.max(1.0);

    let ei_elem: Vec<f64> = element_heights_mm
        .iter()
        .map(|&hi| {
            let h = hi.max(1e-3);
            e_mod * b * h * h * h / 12.0
        })
        .collect();
    let diag = hermite_beam_diagonal(&ei_elem, le);
    let mut f = vec![0.0; n_free];
    f[n_free - 2] = load_n;

    let (u, _, _) = solve_jacobi_pcg(
        n_free,
        &diag,
        &f,
        |v, out| apply_hermite_beam_operator(&ei_elem, le, v, out),
        1e-13,
        6000,
    );

    let compliance_mj = dot(&f, &u);
    let mut grads = Vec::with_capacity(n_elem);
    for (e, &hi) in element_heights_mm.iter().enumerate() {
        let h = hi.max(1e-3);
        let dei_dh = e_mod * b * h * h / 4.0;
        let dke = hermite_ke(dei_dh, le);
        let mut ue = [0.0; 4];
        if e > 0 {
            let idx0 = 2 * (e - 1);
            ue[0] = u[idx0];
            ue[1] = u[idx0 + 1];
        }
        let idx1 = 2 * e;
        ue[2] = u[idx1];
        ue[3] = u[idx1 + 1];

        let mut quad = 0.0;
        for r in 0..4 {
            let mut row_dot = 0.0;
            for c in 0..4 {
                row_dot += dke[r][c] * ue[c];
            }
            quad += ue[r] * row_dot;
        }
        grads.push(-quad);
    }

    (compliance_mj, grads)
}

// ============================================================================
// Model-Level Parametric Gradients (`parts try --gradients --json`)
// ============================================================================

/// Estimate printed/structural mass of a `SceneMesh` in grams (falling back to total mass).
fn structural_mass_g(mesh: &SceneMesh) -> f64 {
    let printed: f64 = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.mass_g as f64)
        .sum();
    if printed > 1e-4 {
        printed
    } else {
        (mesh.total_mass_g as f64).max(1e-3)
    }
}

/// Evaluate structural safety factor, compliance (mJ), and mass (g) at an explicit parameter vector.
fn evaluate_model_state(
    doc: &PartDoc,
    base_mesh: &SceneMesh,
    params: &BTreeMap<String, f32>,
    load_n: f32,
) -> (f64, f64, f64) {
    let inputs = SimInputs {
        load_n: load_n.max(0.1),
        latch_angle_deg: 0.0,
        snap_force_n: load_n.max(0.1),
    };

    let rebuilt = build_scene_for_doc(doc, params, 0.0).ok();
    let eval_mesh = match (&doc.model_kind, &rebuilt) {
        (ModelKind::Declarative, Some(m)) => m,
        _ => base_mesh,
    };

    let sim = simulate(doc, eval_mesh, params, &inputs);
    let min_sf = (sim.safety_factor_xy.min(sim.safety_factor_z) as f64).max(0.0);
    let compliance_mj = (inputs.load_n as f64) * (sim.deflection_mm as f64);
    let mass_g = rebuilt
        .as_ref()
        .map(structural_mass_g)
        .unwrap_or_else(|| structural_mass_g(base_mesh));

    (min_sf, compliance_mj, mass_g)
}

/// Compute exact parametric sensitivities across every bounded `param` of any `.parts` document
/// and rank parameters by highest `dSF / dMass` Pareto efficiency for coding agents.
pub fn compute_model_gradients(
    doc: &PartDoc,
    mesh: &SceneMesh,
    load_n: f32,
) -> ModelGradientReport {
    if matches!(doc.model_kind, ModelKind::Declarative) {
        return compute_declarative_model_gradients(doc, mesh, load_n);
    }

    let load = load_n.max(0.1);
    let base_params = doc.current_params();
    let (baseline_sf, baseline_compliance_mj, baseline_mass_g) =
        evaluate_model_state(doc, mesh, &base_params, load);

    let mut gradients = Vec::with_capacity(doc.params.len());

    for p in &doc.params {
        let cur = base_params.get(&p.name).copied().unwrap_or(p.value) as f64;
        let lo = p.min as f64;
        let hi = p.max as f64;
        let span = (hi - lo).max(1e-4);
        let step = (p.step as f64).abs().max(span * 0.01);

        // Choose a smooth perturbation step inside parameter bounds
        let eps = (step * 0.25).clamp(1e-3, span * 0.10);
        let p_plus = (cur + eps).min(hi);
        let p_minus = (cur - eps).max(lo);
        let denom = p_plus - p_minus;

        let (d_sf_dp, d_mass_dp, d_compliance_dp) = if denom > 1e-7 {
            let mut params_plus = base_params.clone();
            params_plus.insert(p.name.clone(), p_plus as f32);
            let (sf_p, comp_p, mass_p) = evaluate_model_state(doc, mesh, &params_plus, load);

            let mut params_minus = base_params.clone();
            params_minus.insert(p.name.clone(), p_minus as f32);
            let (sf_m, comp_m, mass_m) = evaluate_model_state(doc, mesh, &params_minus, load);

            (
                (sf_p - sf_m) / denom,
                (mass_p - mass_m) / denom,
                (comp_p - comp_m) / denom,
            )
        } else {
            (0.0, 0.0, 0.0)
        };

        // Determine SF-improving direction and Pareto efficiency (SF gained per gram spent)
        let (sf_per_gram, suggested_delta) =
            compute_pareto_lever(cur, lo, hi, step, d_sf_dp, d_mass_dp);

        gradients.push(ParamGradient {
            param_name: p.name.clone(),
            current_value: cur,
            unit: p.unit.clone(),
            d_sf_dp,
            d_mass_dp,
            d_compliance_dp,
            sf_per_gram,
            suggested_delta,
        });
    }

    finalize_gradient_report(
        doc,
        load,
        baseline_sf,
        baseline_mass_g,
        baseline_compliance_mj,
        gradients,
    )
}

/// Real-DAG parametric gradient sweep for arbitrary declarative `.parts` models:
/// perturbs every bounded `param` (`p + dp` via `p.step`), rebuilds geometry incrementally through
/// `parts_lang::build_scene_incremental` (with `DagCache`), evaluates exact finite-difference
/// `d_sf_dp`, `d_mass_dp`, `d_compliance_dp` via `simulate` + fast H8 FEA fallback for internal
/// features, skips non-geometric params gracefully, and ranks the top Pareto lever.
fn compute_declarative_model_gradients(
    doc: &PartDoc,
    mesh: &SceneMesh,
    load_n: f32,
) -> ModelGradientReport {
    let load = load_n.max(0.1);
    let base_params = doc.current_params();
    let inputs = SimInputs {
        load_n: load,
        latch_angle_deg: 0.0,
        snap_force_n: load,
    };

    let mut dag_cache = DagCache::new();
    let base_rebuilt = build_scene_incremental(doc, &base_params, 0.0, &mut dag_cache)
        .map(|(m, _)| m)
        .or_else(|_| build_scene_for_doc(doc, &base_params, 0.0))
        .ok();
    let base_mesh = base_rebuilt.as_ref().unwrap_or(mesh);
    let base_sim = simulate(doc, base_mesh, &base_params, &inputs);
    let baseline_sf = (base_sim.safety_factor_xy.min(base_sim.safety_factor_z) as f64).max(0.0);
    let baseline_compliance_mj = (load as f64) * (base_sim.deflection_mm as f64);
    let baseline_mass_g = structural_mass_g(base_mesh);

    let large_assembly = base_mesh.parts.len() > 8;
    let fea_cfg = FeaConfig {
        material: FilamentKind::from_material_str(&doc.material),
        load_n: load,
        target_voxels_longest: if large_assembly { 8 } else { 12 },
        ..FeaConfig::default()
    };
    let mut base_fea_cache: Option<(f64, f64)> = None;

    struct PendingGrad {
        param_name: String,
        unit: String,
        cur: f64,
        lo: f64,
        hi: f64,
        step: f64,
        denom: f64,
        d_mass_dp: f64,
        d_sf_dp: f64,
        d_compliance_dp: f64,
        pert_mesh: Option<SceneMesh>,
    }

    let mut pending = Vec::with_capacity(doc.params.len());

    for p in &doc.params {
        let lo = p.min as f64;
        let hi = p.max as f64;
        if hi <= lo + 1e-7 {
            continue;
        }
        let cur = base_params.get(&p.name).copied().unwrap_or(p.value) as f64;
        let span = hi - lo;
        let step = (p.step as f64).abs().max(span * 0.02);

        // Perturb forward by `p.step` inside `[lo, hi]`, or backward when sitting at the upper bound.
        let p_next = if (hi - cur) >= step * 0.25 {
            (cur + step).min(hi)
        } else {
            (cur - step).max(lo)
        };
        let denom = p_next - cur;
        if denom.abs() <= 1e-7 {
            continue;
        }

        let mut pert_params = base_params.clone();
        pert_params.insert(p.name.clone(), p_next as f32);
        let Ok(pert_mesh) = build_scene_incremental(doc, &pert_params, 0.0, &mut dag_cache)
            .map(|(m, _)| m)
            .or_else(|_| build_scene_for_doc(doc, &pert_params, 0.0))
        else {
            continue;
        };

        let pert_sim = simulate(doc, &pert_mesh, &pert_params, &inputs);
        let pert_sf = (pert_sim.safety_factor_xy.min(pert_sim.safety_factor_z) as f64).max(0.0);
        let pert_comp = (load as f64) * (pert_sim.deflection_mm as f64);
        let pert_mass = structural_mass_g(&pert_mesh);

        let d_mass_dp = (pert_mass - baseline_mass_g) / denom;
        let d_sf_dp = (pert_sf - baseline_sf) / denom;
        let d_compliance_dp = (pert_comp - baseline_compliance_mj) / denom;

        // Skip non-geometric params cleanly when neither mass nor structural SF changes
        if d_mass_dp.abs() <= 1e-7 && d_sf_dp.abs() <= 1e-7 {
            continue;
        }

        let needs_fea = d_sf_dp.abs() <= 1e-7 && d_mass_dp.abs() > 1e-6;
        pending.push(PendingGrad {
            param_name: p.name.clone(),
            unit: p.unit.clone(),
            cur,
            lo,
            hi,
            step,
            denom,
            d_mass_dp,
            d_sf_dp,
            d_compliance_dp,
            pert_mesh: needs_fea.then_some(pert_mesh),
        });
    }

    // For large multi-part assemblies, evaluate 3D H8 voxel FEA fallback on the top 4 parameters
    // by mass sensitivity so Studio `Try It` and `parts review` stay interactive without losing
    // the dominant structural levers.
    let mut fea_indices: Vec<usize> = pending
        .iter()
        .enumerate()
        .filter(|(_, g)| g.pert_mesh.is_some())
        .map(|(idx, _)| idx)
        .collect();
    if large_assembly && fea_indices.len() > 4 {
        fea_indices.sort_by(|&a, &b| {
            let ma = (pending[a].d_mass_dp * pending[a].step).abs();
            let mb = (pending[b].d_mass_dp * pending[b].step).abs();
            mb.total_cmp(&ma)
        });
        fea_indices.truncate(4);
    }

    for idx in fea_indices {
        let Some(pert_mesh) = pending[idx].pert_mesh.take() else {
            continue;
        };
        let (base_fea_sf, base_fea_comp) = *base_fea_cache.get_or_insert_with(|| {
            let r = solve_h8_mesh_fea(doc, base_mesh, &fea_cfg);
            (
                (r.safety_factor_xy.min(r.safety_factor_z) as f64).max(0.0),
                (load as f64) * (r.max_deflection_mm as f64),
            )
        });
        let pert_fea = solve_h8_mesh_fea(doc, &pert_mesh, &fea_cfg);
        let pert_fea_sf = (pert_fea.safety_factor_xy.min(pert_fea.safety_factor_z) as f64).max(0.0);
        let pert_fea_comp = (load as f64) * (pert_fea.max_deflection_mm as f64);
        pending[idx].d_sf_dp = (pert_fea_sf - base_fea_sf) / pending[idx].denom;
        pending[idx].d_compliance_dp = (pert_fea_comp - base_fea_comp) / pending[idx].denom;
    }

    let mut gradients = Vec::with_capacity(pending.len());
    for g in pending {
        let (sf_per_gram, suggested_delta) =
            compute_pareto_lever(g.cur, g.lo, g.hi, g.step, g.d_sf_dp, g.d_mass_dp);

        gradients.push(ParamGradient {
            param_name: g.param_name,
            current_value: g.cur,
            unit: g.unit,
            d_sf_dp: g.d_sf_dp,
            d_mass_dp: g.d_mass_dp,
            d_compliance_dp: g.d_compliance_dp,
            sf_per_gram,
            suggested_delta,
        });
    }

    finalize_gradient_report(
        doc,
        load,
        baseline_sf,
        baseline_mass_g,
        baseline_compliance_mj,
        gradients,
    )
}

fn compute_pareto_lever(
    cur: f64,
    lo: f64,
    hi: f64,
    step: f64,
    d_sf_dp: f64,
    d_mass_dp: f64,
) -> (f64, f64) {
    if d_sf_dp.abs() <= 1e-7 {
        return (0.0, 0.0);
    }
    let dir = if d_sf_dp > 0.0 { 1.0 } else { -1.0 };
    let sf_gain_rate = dir * d_sf_dp; // strictly > 0
    let mass_cost_rate = dir * d_mass_dp;

    let target = (cur + dir * step).clamp(lo, hi);
    let delta = target - cur;

    let pareto = if delta.abs() <= 1e-9 {
        0.0
    } else if mass_cost_rate > 1e-4 {
        sf_gain_rate / mass_cost_rate
    } else {
        // Moving in the SF-improving direction is mass-neutral or saves mass (Pareto-dominant)
        (sf_gain_rate / 0.05).min(999.0)
    };
    (pareto, delta)
}

fn finalize_gradient_report(
    doc: &PartDoc,
    load: f32,
    baseline_sf: f64,
    baseline_mass_g: f64,
    baseline_compliance_mj: f64,
    mut gradients: Vec<ParamGradient>,
) -> ModelGradientReport {
    // Rank highest SF-per-gram Pareto lever first (tie-break by |d_sf_dp| descending, then name)
    gradients.sort_by(|a, b| {
        b.sf_per_gram
            .total_cmp(&a.sf_per_gram)
            .then_with(|| b.d_sf_dp.abs().total_cmp(&a.d_sf_dp.abs()))
            .then_with(|| a.param_name.cmp(&b.param_name))
    });

    let best_pareto_param = gradients
        .first()
        .filter(|g| g.sf_per_gram > 1e-6)
        .map(|g| g.param_name.clone());

    let summary = if let Some(top) = gradients.first().filter(|g| g.sf_per_gram > 1e-6) {
        format!(
            "Adjoint Pareto sensitivity for {} at {:.0} N (baseline SF {:.2}, mass {:.1} g): best lever '{}' ({:+.3} SF/{}, {:+.2} g/{}, {:.3} SF/g, suggest {:+.2} {}).",
            doc.title,
            load,
            baseline_sf,
            baseline_mass_g,
            top.param_name,
            top.d_sf_dp,
            top.unit,
            top.d_mass_dp,
            top.unit,
            top.sf_per_gram,
            top.suggested_delta,
            top.unit,
        )
    } else {
        format!(
            "Adjoint Pareto sensitivity for {} at {:.0} N (baseline SF {:.2}, mass {:.1} g): no bounded parameter improves SF.",
            doc.title, load, baseline_sf, baseline_mass_g
        )
    };

    ModelGradientReport {
        model_name: doc.title.clone(),
        load_n: load,
        baseline_sf,
        baseline_mass_g,
        baseline_compliance_mj,
        gradients,
        best_pareto_param,
        summary,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cantilever_adjoint_matches_central_finite_differences() {
        let spec = CantileverAdjointSpec::default();
        let res = solve_cantilever_adjoint(&spec);
        let eps = 1e-4;

        let mut sp_h = spec;
        sp_h.height_mm += eps;
        let mut sm_h = spec;
        sm_h.height_mm -= eps;
        let rp_h = solve_cantilever_adjoint(&sp_h);
        let rm_h = solve_cantilever_adjoint(&sm_h);

        let fd_c_h = (rp_h.compliance_mj - rm_h.compliance_mj) / (2.0 * eps);
        let fd_u_h = (rp_h.tip_deflection_mm - rm_h.tip_deflection_mm) / (2.0 * eps);
        let fd_sf_h = (rp_h.safety_factor - rm_h.safety_factor) / (2.0 * eps);
        let fd_m_h = (rp_h.mass_g - rm_h.mass_g) / (2.0 * eps);

        assert!(((res.d_compliance_dh - fd_c_h) / fd_c_h).abs() < 1e-6);
        assert!(((res.d_deflection_dh - fd_u_h) / fd_u_h).abs() < 1e-6);
        assert!(((res.d_sf_dh - fd_sf_h) / fd_sf_h).abs() < 1e-6);
        assert!(((res.d_mass_dh - fd_m_h) / fd_m_h).abs() < 1e-6);
    }

    #[test]
    fn declarative_model_gradients_use_real_dag_and_skip_non_geometric_params() {
        let src = r#"parts 1
name = "Parametric Cantilever Bracket"
material = "PETG"
param wall    = 3.0 mm in 2.0..6.0   step 0.5 "Shell wall"
param span    = 56.0 mm in 40.0..80.0 step 2.0 "Arm span"
param width   = 22.0 mm in 14.0..36.0 step 2.0 "Arm width"
param fan_cfm = 6.5 cfm in 2.0..12.0 step 0.5 "Cooling airflow (non-geometric)"

part arm {
    box(span, width, 16 mm) |> shell(wall, wall)
}
"#;
        let doc = parts_lang::parse_parts(src, None).expect("parse declarative model");
        assert_eq!(doc.model_kind, ModelKind::Declarative);
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build declarative");

        let report = compute_model_gradients(&doc, &mesh, 35.0);
        assert!(
            report.best_pareto_param.is_some(),
            "expected a winning Pareto lever: {:?}",
            report
        );
        assert!(
            report
                .gradients
                .iter()
                .any(|g| g.param_name == "wall" && g.d_sf_dp > 0.0 && g.d_mass_dp > 0.0),
            "expected positive wall sensitivity: {:?}",
            report.gradients
        );
        assert!(
            report
                .gradients
                .iter()
                .any(|g| g.param_name == "span" && g.d_sf_dp < 0.0),
            "increasing cantilever span should reduce SF: {:?}",
            report.gradients
        );
        assert!(
            !report.gradients.iter().any(|g| g.param_name == "fan_cfm"),
            "non-geometric param `fan_cfm` must be skipped gracefully: {:?}",
            report.gradients
        );
    }
}
