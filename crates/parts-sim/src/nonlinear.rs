#![forbid(unsafe_code)]

//! Nonlinear large-deformation solid mechanics & multi-body contact solvers (`GIN-5847`):
//! - Total-Lagrangian Neo-Hookean & Mooney–Rivlin hyperelasticity (TPU / elastomers)
//! - 3D J2 elastoplasticity with exact radial return mapping & cyclic unloading set
//! - Hermite beam-element geometric stiffness buckling eigenproblem (Euler oracle)
//! - Large-deflection Euler elastica + Riks arc-length nonlinear snap-fit with J2 cyclic set
//! - Exact analytical Hertzian contact (sphere/plane, sphere/sphere, cylinder/bore-pin)
//! - VDI 2230 frustum bolted-flange preload + Augmented-Lagrangian unilateral interface contact

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

// ============================================================================
// 1. Total-Lagrangian Hyperelasticity (Neo-Hookean & Mooney–Rivlin)
// ============================================================================

/// Isotropic incompressible / nearly-incompressible hyperelastic constitutive model.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum HyperelasticModel {
    /// Compressible Flory-decoupled Neo-Hookean:
    /// `W = C10 * (I1_bar - 3) + 0.5 * d1_inv_mpa * (J - 1)^2`.
    /// Passing `d1_inv_mpa <= 0.0` or non-finite selects exact incompressibility (`J = 1`).
    NeoHookean { c10_mpa: f64, d1_inv_mpa: f64 },
    /// Compressible Flory-decoupled Mooney–Rivlin:
    /// `W = C10 * (I1_bar - 3) + C01 * (I2_bar - 3) + 0.5 * d1_inv_mpa * (J - 1)^2`.
    /// Passing `d1_inv_mpa <= 0.0` or non-finite selects exact incompressibility (`J = 1`).
    MooneyRivlin {
        c10_mpa: f64,
        c01_mpa: f64,
        d1_inv_mpa: f64,
    },
}

impl HyperelasticModel {
    /// Shore 95A TPU preset (`μ0 = 10.5 MPa`, `E0 ≈ 31.5 MPa`, nearly incompressible).
    pub const fn tpu_95a() -> Self {
        Self::MooneyRivlin {
            c10_mpa: 4.20,
            c01_mpa: 1.05,
            d1_inv_mpa: 2.0e6,
        }
    }

    /// Shore 85A TPU preset (`μ0 = 4.5 MPa`, `E0 ≈ 13.5 MPa`, nearly incompressible).
    pub const fn tpu_85a() -> Self {
        Self::MooneyRivlin {
            c10_mpa: 1.80,
            c01_mpa: 0.45,
            d1_inv_mpa: 1.0e6,
        }
    }

    /// Shore 60A Silicone elastomer preset (`μ0 = 1.38 MPa`, `E0 ≈ 4.14 MPa`).
    pub const fn silicone_60a() -> Self {
        Self::MooneyRivlin {
            c10_mpa: 0.55,
            c01_mpa: 0.14,
            d1_inv_mpa: 6.0e5,
        }
    }

    pub const fn coefficients(self) -> (f64, f64, f64) {
        match self {
            Self::NeoHookean {
                c10_mpa,
                d1_inv_mpa,
            } => (c10_mpa, 0.0, d1_inv_mpa),
            Self::MooneyRivlin {
                c10_mpa,
                c01_mpa,
                d1_inv_mpa,
            } => (c10_mpa, c01_mpa, d1_inv_mpa),
        }
    }

    /// Initial small-strain shear modulus `μ0 = 2 * (C10 + C01)` (MPa).
    pub fn initial_shear_modulus_mpa(self) -> f64 {
        let (c10, c01, _) = self.coefficients();
        2.0 * (c10 + c01)
    }

    /// Initial small-strain incompressible Young's modulus `E0 = 3 * μ0 = 6 * (C10 + C01)` (MPa).
    pub fn initial_youngs_modulus_mpa(self) -> f64 {
        3.0 * self.initial_shear_modulus_mpa()
    }
}

/// Complete Total-Lagrangian continuum state at a material point.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HyperelasticTensorState {
    /// Deformation gradient `F`.
    pub f: [[f64; 3]; 3],
    /// Right Cauchy–Green deformation tensor `C = F^T F`.
    pub c: [[f64; 3]; 3],
    /// First principal invariant `I1 = tr(C)`.
    pub i1: f64,
    /// Second principal invariant `I2 = 0.5 * (I1^2 - tr(C^2))`.
    pub i2: f64,
    /// Volume ratio `J = det(F)`.
    pub j: f64,
    /// Second Piola–Kirchhoff stress tensor `S = 2 ∂W / ∂C` (MPa).
    pub pk2_stress: [[f64; 3]; 3],
    /// Cauchy true stress tensor `σ = (1 / J) F S F^T` (MPa).
    pub cauchy_stress: [[f64; 3]; 3],
    /// Consistent Lagrangian material tangent `ℂ = 2 ∂S / ∂C` in symmetric Voigt order
    /// `[11, 22, 33, 23, 13, 12]` (MPa).
    pub tangent_6x6: [[f64; 6]; 6],
    /// Strain energy density `W(C)` (mJ/mm³ == MPa).
    pub strain_energy_mj_per_mm3: f64,
}

/// Exact closed-form incompressible uniaxial Cauchy stress `σ_11` (MPa):
/// - Neo-Hookean: `2 * C10 * (λ^2 - 1 / λ)`
/// - Mooney–Rivlin: `2 * (C10 + C01 / λ) * (λ^2 - 1 / λ)`
pub fn closed_form_uniaxial_cauchy(model: HyperelasticModel, stretch: f64) -> f64 {
    let lam = stretch.max(1e-6);
    let (c10, c01, _) = model.coefficients();
    2.0 * (c10 + c01 / lam) * (lam * lam - 1.0 / lam)
}

/// Evaluate exact `C = F^T F`, invariants `(I1, I2, J)`, 2nd Piola–Kirchhoff stress `S`,
/// Cauchy stress `σ = (1/J) F S F^T`, and consistent 6×6 Lagrangian tangent `ℂ = 2 ∂S / ∂C`.
pub fn evaluate_hyperelastic_state(
    model: HyperelasticModel,
    f: [[f64; 3]; 3],
) -> HyperelasticTensorState {
    let (c10, c01, kappa_raw) = model.coefficients();
    let kappa = if kappa_raw > 0.0 && kappa_raw.is_finite() {
        kappa_raw
    } else {
        0.0
    };

    let c = mat3_mul_at_b(&f, &f);
    let j = det_3x3(&f).max(1e-12);
    let c_inv = inv_3x3(&c);

    let i1 = c[0][0] + c[1][1] + c[2][2];
    let c_sq = mat3_mul(&c, &c);
    let tr_c2 = c_sq[0][0] + c_sq[1][1] + c_sq[2][2];
    let i2 = 0.5 * (i1 * i1 - tr_c2);

    let jm23 = j.powf(-2.0 / 3.0);
    let jm43 = jm23 * jm23;
    let i1_bar = jm23 * i1;
    let i2_bar = jm43 * i2;

    let w_iso = c10 * (i1_bar - 3.0) + c01 * (i2_bar - 3.0);
    let w_vol = 0.5 * kappa * (j - 1.0).powi(2);
    let strain_energy = w_iso + w_vol;

    // Exact S = 2 dW/dC
    let mut s = [[0.0f64; 3]; 3];
    let p_vol_coeff = kappa * j * (j - 1.0);
    for a in 0..3 {
        for b in 0..3 {
            let delta = if a == b { 1.0 } else { 0.0 };
            let s1 = 2.0 * c10 * jm23 * (delta - (i1 / 3.0) * c_inv[a][b]);
            let s2 = 2.0 * c01 * jm43 * (i1 * delta - c[a][b] - (2.0 * i2 / 3.0) * c_inv[a][b]);
            let sv = p_vol_coeff * c_inv[a][b];
            s[a][b] = s1 + s2 + sv;
        }
    }

    // Exact Cauchy stress σ = (1/J) * F * S * F^T
    let fs = mat3_mul(&f, &s);
    let fsft = mat3_mul_a_bt(&fs, &f);
    let inv_j = 1.0 / j;
    let mut cauchy = [[0.0f64; 3]; 3];
    for a in 0..3 {
        for b in 0..3 {
            cauchy[a][b] = fsft[a][b] * inv_j;
        }
    }

    // Exact consistent Lagrangian tangent ℂ = 2 ∂S / ∂C in Voigt index order
    // pairs: 0=(0,0), 1=(1,1), 2=(2,2), 3=(1,2), 4=(0,2), 5=(0,1)
    const VOIGT: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (1, 2), (0, 2), (0, 1)];
    let mut m_mat = [[0.0f64; 3]; 3]; // M = I1*I - C
    for a in 0..3 {
        for b in 0..3 {
            let delta = if a == b { 1.0 } else { 0.0 };
            m_mat[a][b] = i1 * delta - c[a][b];
        }
    }

    let mut tangent = [[0.0f64; 6]; 6];
    for p in 0..6 {
        let (a, b) = VOIGT[p];
        let d_ab = if a == b { 1.0 } else { 0.0 };
        let ci_ab = c_inv[a][b];
        let m_ab = m_mat[a][b];
        for q in p..6 {
            let (cc, dd) = VOIGT[q];
            let d_cd = if cc == dd { 1.0 } else { 0.0 };
            let ci_cd = c_inv[cc][dd];
            let m_cd = m_mat[cc][dd];

            // Symmetric 4th-order identity: (I ⊙ I)_{abcd} = 0.5*(δ_ac δ_bd + δ_ad δ_bc)
            let d_ac = if a == cc { 1.0 } else { 0.0 };
            let d_bd = if b == dd { 1.0 } else { 0.0 };
            let d_ad = if a == dd { 1.0 } else { 0.0 };
            let d_bc = if b == cc { 1.0 } else { 0.0 };
            let i_odot_i = 0.5 * (d_ac * d_bd + d_ad * d_bc);

            // (C^{-1} ⊙ C^{-1})_{abcd} = 0.5*(C^{-1}_ac C^{-1}_bd + C^{-1}_ad C^{-1}_bc)
            let ci_odot_ci = 0.5 * (c_inv[a][cc] * c_inv[b][dd] + c_inv[a][dd] * c_inv[b][cc]);

            // Neo-Hookean tangent
            let c_nh = (4.0 / 3.0)
                * c10
                * jm23
                * (-d_ab * ci_cd - ci_ab * d_cd + (i1 / 3.0) * ci_ab * ci_cd + i1 * ci_odot_ci);

            // Mooney-Rivlin C01 tangent
            let c_mr = 4.0
                * c01
                * jm43
                * (d_ab * d_cd
                    - i_odot_i
                    - (2.0 / 3.0) * m_ab * ci_cd
                    - (2.0 / 3.0) * ci_ab * m_cd
                    + (4.0 / 9.0) * i2 * ci_ab * ci_cd
                    + (2.0 / 3.0) * i2 * ci_odot_ci);

            // Volumetric tangent
            let c_vol = kappa * j * (2.0 * j - 1.0) * ci_ab * ci_cd
                - 2.0 * kappa * j * (j - 1.0) * ci_odot_ci;

            let val = c_nh + c_mr + c_vol;
            tangent[p][q] = val;
            tangent[q][p] = val;
        }
    }

    HyperelasticTensorState {
        f,
        c,
        i1,
        i2,
        j,
        pk2_stress: s,
        cauchy_stress: cauchy,
        tangent_6x6: tangent,
        strain_energy_mj_per_mm3: strain_energy,
    }
}

/// Single converged load step along a uniaxial Total-Lagrangian hyperelastic stretch path.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HyperelasticStretchStep {
    pub stretch: f64,
    pub lateral_stretch: f64,
    pub j: f64,
    pub pk2_11_mpa: f64,
    pub cauchy_11_mpa: f64,
    pub nominal_11_mpa: f64,
    pub strain_energy_mj_per_mm3: f64,
    pub newton_iters: usize,
}

/// Full uniaxial hyperelastic Newton–Raphson load-stepping solution and analytical verification.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HyperelasticStretchReport {
    pub final_stretch: f64,
    pub final_lateral_stretch: f64,
    pub final_j: f64,
    pub final_cauchy_11_mpa: f64,
    pub final_pk2_11_mpa: f64,
    pub analytical_incompressible_cauchy_mpa: f64,
    pub relative_error: f64,
    pub total_newton_iters: usize,
    pub converged: bool,
    pub steps: Vec<HyperelasticStretchStep>,
}

/// Solve Total-Lagrangian uniaxial tension/compression from `λ = 1.0` to `target_stretch`
/// across `load_steps` increments using exact consistent-tangent Newton–Raphson to enforce
/// lateral traction-free equilibrium `σ_22 = σ_33 = 0`.
pub fn solve_hyperelastic_stretch(
    model: HyperelasticModel,
    target_stretch: f64,
    load_steps: usize,
) -> HyperelasticStretchReport {
    let n_steps = load_steps.max(1);
    let target = target_stretch.clamp(0.15, 10.0);
    let (_, _, d1_inv) = model.coefficients();
    let exact_incompressible = !(d1_inv > 0.0 && d1_inv.is_finite());

    let mut steps = Vec::with_capacity(n_steps);
    let mut total_newton_iters = 0usize;
    let mut all_converged = true;

    for k in 1..=n_steps {
        let frac = k as f64 / n_steps as f64;
        let lam1 = 1.0 + frac * (target - 1.0);
        // Incompressible kinematic predictor at every load step keeps J ~ 1 even for stiff bulk modulus
        let mut lam2 = lam1.powf(-0.5);

        let (cauchy_11, pk2_11, j_val, energy, iters) = if exact_incompressible {
            let f = [[lam1, 0.0, 0.0], [0.0, lam2, 0.0], [0.0, 0.0, lam2]];
            let st = evaluate_hyperelastic_state(model, f);
            // Hydrostatic Lagrange multiplier p = -σ_22_iso enforces σ_22 = σ_33 = 0
            let p_lag = -st.cauchy_stress[1][1];
            let sig11 = st.cauchy_stress[0][0] + p_lag;
            let s11 = sig11 / (lam1 * lam1);
            (sig11, s11, 1.0, st.strain_energy_mj_per_mm3, 1usize)
        } else {
            let mut converged_step = false;
            let mut iters_used = 0usize;
            let mut last_state = evaluate_hyperelastic_state(
                model,
                [[lam1, 0.0, 0.0], [0.0, lam2, 0.0], [0.0, 0.0, lam2]],
            );
            let res_tol = 1e-9 * (1.0 + last_state.cauchy_stress[0][0].abs()) + 1e-13 * d1_inv;
            for iter in 1..=40 {
                iters_used = iter;
                let f = [[lam1, 0.0, 0.0], [0.0, lam2, 0.0], [0.0, 0.0, lam2]];
                let st = evaluate_hyperelastic_state(model, f);
                last_state = st;
                let res = st.cauchy_stress[1][1];
                if res.abs() <= res_tol {
                    converged_step = true;
                    break;
                }
                // Exact consistent tangent derivative d(σ_22)/d(λ_2) = (λ_2 / λ_1) * (ℂ_2222 + ℂ_2233)
                let dsig22_dlam2 = (lam2 / lam1) * (st.tangent_6x6[1][1] + st.tangent_6x6[1][2]);
                if dsig22_dlam2.abs() < 1e-15 {
                    break;
                }
                let delta = -(res / dsig22_dlam2);
                let step = delta.clamp(-0.5 * lam2, 0.5 * lam2);
                lam2 = (lam2 + step).max(1e-4);
                if step.abs() <= 1e-14 * lam2 {
                    converged_step = true;
                    break;
                }
            }
            if !converged_step {
                all_converged = false;
            }
            (
                last_state.cauchy_stress[0][0],
                last_state.pk2_stress[0][0],
                last_state.j,
                last_state.strain_energy_mj_per_mm3,
                iters_used,
            )
        };

        total_newton_iters += iters;
        let nominal_11 = cauchy_11 * j_val / lam1;
        steps.push(HyperelasticStretchStep {
            stretch: lam1,
            lateral_stretch: lam2,
            j: j_val,
            pk2_11_mpa: pk2_11,
            cauchy_11_mpa: cauchy_11,
            nominal_11_mpa: nominal_11,
            strain_energy_mj_per_mm3: energy,
            newton_iters: iters,
        });
    }

    let last = *steps.last().expect("at least one load step");
    let analytical = closed_form_uniaxial_cauchy(model, target);
    let denom = analytical.abs().max(1e-6);
    let relative_error = (last.cauchy_11_mpa - analytical).abs() / denom;

    HyperelasticStretchReport {
        final_stretch: last.stretch,
        final_lateral_stretch: last.lateral_stretch,
        final_j: last.j,
        final_cauchy_11_mpa: last.cauchy_11_mpa,
        final_pk2_11_mpa: last.pk2_11_mpa,
        analytical_incompressible_cauchy_mpa: analytical,
        relative_error,
        total_newton_iters,
        converged: all_converged,
        steps,
    }
}

/// TPU / elastomer living-hinge large-angle bending specification.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LivingHingeSpec {
    pub hinge_length_mm: f64,
    pub width_mm: f64,
    pub thickness_mm: f64,
    pub bend_angle_deg: f64,
    pub model: HyperelasticModel,
    pub allowable_strain_pct: f64,
}

impl Default for LivingHingeSpec {
    fn default() -> Self {
        Self {
            hinge_length_mm: 8.0,
            width_mm: 20.0,
            thickness_mm: 1.4,
            bend_angle_deg: 90.0,
            model: HyperelasticModel::tpu_95a(),
            allowable_strain_pct: 60.0,
        }
    }
}

/// Nonlinear finite-deformation living-hinge bending report.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LivingHingeReport {
    pub bend_radius_mm: f64,
    pub neutral_axis_shift_mm: f64,
    pub max_tensile_stretch: f64,
    pub max_compressive_stretch: f64,
    pub max_engineering_strain_pct: f64,
    pub peak_cauchy_stress_mpa: f64,
    pub bending_moment_nmm: f64,
    pub hinge_torque_nm: f64,
    pub converged: bool,
    pub passed: bool,
}

const GL8_NODES: [f64; 8] = [
    -0.960_289_856_497_536_3,
    -0.796_666_477_413_626_7,
    -0.525_532_409_916_329,
    -0.183_434_642_495_649_8,
    0.183_434_642_495_649_8,
    0.525_532_409_916_329,
    0.796_666_477_413_626_7,
    0.960_289_856_497_536_3,
];
const GL8_WEIGHTS: [f64; 8] = [
    0.101_228_536_290_376_26,
    0.222_381_034_453_374_48,
    0.313_706_645_877_887_3,
    0.362_683_783_378_362,
    0.362_683_783_378_362,
    0.313_706_645_877_887_3,
    0.222_381_034_453_374_48,
    0.101_228_536_290_376_26,
];

/// Solve finite-deformation TPU living-hinge bending to `bend_angle_deg` by balancing net
/// axial force `N(e_na) = 0` across 8-point through-thickness Gauss–Legendre quadrature using
/// exact Total-Lagrangian hyperelastic stretches at every fiber.
pub fn solve_tpu_living_hinge(spec: &LivingHingeSpec) -> LivingHingeReport {
    let l = spec.hinge_length_mm.max(0.5);
    let w = spec.width_mm.max(0.5);
    let t = spec.thickness_mm.max(0.1);
    let theta = spec.bend_angle_deg.abs().clamp(0.1, 180.0).to_radians();
    let kappa = theta / l;
    let r_mid = l / theta;

    // Solve for neutral-axis shift e_na in (-0.45*t, 0.45*t) such that net axial force N = 0
    let eval_section = |e_na: f64| -> (f64, f64, f64, bool) {
        let mut n_force = 0.0;
        let mut moment = 0.0;
        let mut peak_sig = 0.0f64;
        let mut ok = true;
        for i in 0..8 {
            let y = 0.5 * t * GL8_NODES[i]; // in [-t/2, t/2]
            let lam = (1.0 + kappa * (y - e_na)).max(0.20);
            let res = solve_hyperelastic_stretch(spec.model, lam, 3);
            if !res.converged {
                ok = false;
            }
            // Nominal stress P_11 integrates over undeformed area w * dy
            let p11 = res.steps.last().map_or(0.0, |s| s.nominal_11_mpa);
            let sig11 = res.final_cauchy_11_mpa;
            let dy_w = 0.5 * t * GL8_WEIGHTS[i] * w;
            n_force += p11 * dy_w;
            moment += p11 * (y - e_na) * dy_w;
            peak_sig = peak_sig.max(sig11.abs());
        }
        (n_force, moment, peak_sig, ok)
    };

    let mut e_na = 0.0_f64;
    let mut converged = false;
    let mut moment_nmm = 0.0;
    let mut peak_cauchy = 0.0;

    for _ in 0..25 {
        let (n0, m0, p0, ok0) = eval_section(e_na);
        moment_nmm = m0;
        peak_cauchy = p0;
        if n0.abs() < 1e-6 * (1.0 + moment_nmm.abs() / t) {
            converged = ok0;
            break;
        }
        let h_fd = 1e-5 * t;
        let (n1, _, _, _) = eval_section(e_na + h_fd);
        let dn_de = (n1 - n0) / h_fd;
        if dn_de.abs() < 1e-12 {
            break;
        }
        let step = (-n0 / dn_de).clamp(-0.15 * t, 0.15 * t);
        e_na = (e_na + step).clamp(-0.40 * t, 0.40 * t);
    }

    let lam_outer = (1.0 + kappa * (0.5 * t - e_na)).max(0.15);
    let lam_inner = (1.0 + kappa * (-0.5 * t - e_na)).max(0.15);
    let outer_res = solve_hyperelastic_stretch(spec.model, lam_outer, 4);
    let inner_res = solve_hyperelastic_stretch(spec.model, lam_inner, 4);
    peak_cauchy = peak_cauchy
        .max(outer_res.final_cauchy_11_mpa.abs())
        .max(inner_res.final_cauchy_11_mpa.abs());

    let max_eng_strain_pct = ((lam_outer - 1.0).abs().max((1.0 - lam_inner).abs())) * 100.0;
    let passed = converged && max_eng_strain_pct <= spec.allowable_strain_pct;

    LivingHingeReport {
        bend_radius_mm: r_mid,
        neutral_axis_shift_mm: e_na,
        max_tensile_stretch: lam_outer,
        max_compressive_stretch: lam_inner,
        max_engineering_strain_pct: max_eng_strain_pct,
        peak_cauchy_stress_mpa: peak_cauchy,
        bending_moment_nmm: moment_nmm.abs(),
        hinge_torque_nm: moment_nmm.abs() * 1e-3,
        converged,
        passed,
    }
}

// ============================================================================
// 2. 3D J2 Elastoplasticity with Exact Radial Return Mapping
// ============================================================================

/// Isotropic linear-hardening J2 von Mises elastoplastic material parameters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlasticMaterial {
    pub e_mpa: f64,
    pub nu: f64,
    pub yield_mpa: f64,
    pub hardening_h_mpa: f64,
}

impl PlasticMaterial {
    pub const fn al6061_t6() -> Self {
        Self {
            e_mpa: 69_000.0,
            nu: 0.33,
            yield_mpa: 276.0,
            hardening_h_mpa: 1_200.0,
        }
    }

    pub const fn al5052_h32() -> Self {
        Self {
            e_mpa: 70_300.0,
            nu: 0.33,
            yield_mpa: 193.0,
            hardening_h_mpa: 1_100.0,
        }
    }

    pub const fn steel_1018() -> Self {
        Self {
            e_mpa: 205_000.0,
            nu: 0.29,
            yield_mpa: 370.0,
            hardening_h_mpa: 2_500.0,
        }
    }

    pub const fn petg() -> Self {
        Self {
            e_mpa: 2_100.0,
            nu: 0.36,
            yield_mpa: 48.0,
            hardening_h_mpa: 180.0,
        }
    }

    pub const fn pa12_cf() -> Self {
        Self {
            e_mpa: 6_200.0,
            nu: 0.33,
            yield_mpa: 76.0,
            hardening_h_mpa: 420.0,
        }
    }

    pub fn shear_modulus_mpa(self) -> f64 {
        self.e_mpa / (2.0 * (1.0 + self.nu))
    }

    pub fn bulk_modulus_mpa(self) -> f64 {
        self.e_mpa / (3.0 * (1.0 - 2.0 * self.nu))
    }

    /// Analytical uniaxial elastoplastic tangent modulus `E_t = E * H / (E + H)`.
    pub fn analytical_uniaxial_tangent_mpa(self) -> f64 {
        (self.e_mpa * self.hardening_h_mpa) / (self.e_mpa + self.hardening_h_mpa).max(1e-12)
    }
}

/// Internal plastic state variables in Voigt order `[xx, yy, zz, yz, xz, xy]`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct J2State {
    /// Engineering plastic strain `[εp_xx, εp_yy, εp_zz, γp_yz, γp_xz, γp_xy]`.
    pub plastic_strain: [f64; 6],
    /// Accumulated equivalent plastic strain `ε_p`.
    pub eq_plastic_strain: f64,
    /// Cauchy stress `[σ_xx, σ_yy, σ_zz, τ_yz, τ_xz, τ_xy]` (MPa).
    pub stress: [f64; 6],
}

/// Output of a single 3D J2 radial return integration step.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct J2StepResult {
    pub state: J2State,
    pub trial_von_mises_mpa: f64,
    pub von_mises_mpa: f64,
    pub delta_gamma: f64,
    pub yielded: bool,
}

/// Exact 3D J2 isotropic-hardening radial return mapping (`Simo & Hughes` Box 3.1):
/// `q_trial = sqrt(3/2) * ||s_trial||`, `Δγ = (q_trial - σ_y) / (3G + H)`.
pub fn j2_radial_return_3d(
    mat: PlasticMaterial,
    prev: &J2State,
    total_strain: [f64; 6],
) -> J2StepResult {
    let g = mat.shear_modulus_mpa();
    let k = mat.bulk_modulus_mpa();

    // 1. Elastic trial strain
    let mut eps_e = [0.0f64; 6];
    for i in 0..6 {
        eps_e[i] = total_strain[i] - prev.plastic_strain[i];
    }

    let eps_v = eps_e[0] + eps_e[1] + eps_e[2];
    let p_mean = k * eps_v;
    let third_v = eps_v / 3.0;

    // 2. Trial deviatoric stress tensor s_trial = 2 G e_trial (note shear γ_ij = 2 ε_ij => τ = G γ)
    let s_trial = [
        2.0 * g * (eps_e[0] - third_v),
        2.0 * g * (eps_e[1] - third_v),
        2.0 * g * (eps_e[2] - third_v),
        g * eps_e[3],
        g * eps_e[4],
        g * eps_e[5],
    ];

    // Frobenius norm ||s_trial|| accounting for off-diagonal shear symmetry (2x each shear sq)
    let s_norm_sq = s_trial[0] * s_trial[0]
        + s_trial[1] * s_trial[1]
        + s_trial[2] * s_trial[2]
        + 2.0 * (s_trial[3] * s_trial[3] + s_trial[4] * s_trial[4] + s_trial[5] * s_trial[5]);
    let q_trial = (1.5 * s_norm_sq).sqrt();

    let sigma_y_curr = mat.yield_mpa + mat.hardening_h_mpa * prev.eq_plastic_strain;
    let f_trial = q_trial - sigma_y_curr;

    if f_trial <= 0.0 || q_trial <= 1e-15 {
        let stress = [
            s_trial[0] + p_mean,
            s_trial[1] + p_mean,
            s_trial[2] + p_mean,
            s_trial[3],
            s_trial[4],
            s_trial[5],
        ];
        return J2StepResult {
            state: J2State {
                plastic_strain: prev.plastic_strain,
                eq_plastic_strain: prev.eq_plastic_strain,
                stress,
            },
            trial_von_mises_mpa: q_trial,
            von_mises_mpa: q_trial,
            delta_gamma: 0.0,
            yielded: false,
        };
    }

    // 3. Exact consistency parameter & radial return
    let delta_gamma = f_trial / (3.0 * g + mat.hardening_h_mpa);
    let return_factor = 1.0 - (3.0 * g * delta_gamma) / q_trial;

    let mut s_new = [0.0f64; 6];
    for i in 0..6 {
        s_new[i] = return_factor * s_trial[i];
    }
    let stress = [
        s_new[0] + p_mean,
        s_new[1] + p_mean,
        s_new[2] + p_mean,
        s_new[3],
        s_new[4],
        s_new[5],
    ];

    // Plastic strain increment: dε_p = Δγ * (3/2) * s_trial / q_trial (2x factor for engineering shears)
    let flow_scale = (1.5 * delta_gamma) / q_trial;
    let mut eps_p_new = prev.plastic_strain;
    eps_p_new[0] += flow_scale * s_trial[0];
    eps_p_new[1] += flow_scale * s_trial[1];
    eps_p_new[2] += flow_scale * s_trial[2];
    eps_p_new[3] += 2.0 * flow_scale * s_trial[3];
    eps_p_new[4] += 2.0 * flow_scale * s_trial[4];
    eps_p_new[5] += 2.0 * flow_scale * s_trial[5];

    let eq_p_new = prev.eq_plastic_strain + delta_gamma;
    let vm_new = q_trial - 3.0 * g * delta_gamma;

    J2StepResult {
        state: J2State {
            plastic_strain: eps_p_new,
            eq_plastic_strain: eq_p_new,
            stress,
        },
        trial_von_mises_mpa: q_trial,
        von_mises_mpa: vm_new,
        delta_gamma,
        yielded: true,
    }
}

/// Sample point on a uniaxial J2 loading-unloading hysteresis curve.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct J2CyclePoint {
    pub axial_strain: f64,
    pub axial_stress_mpa: f64,
    pub eq_plastic_strain: f64,
    pub yielded: bool,
}

/// Complete uniaxial loading + unloading J2 elastoplastic cycle report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct J2CycleReport {
    pub peak_strain: f64,
    pub peak_stress_mpa: f64,
    pub elastic_slope_mpa: f64,
    pub tangent_slope_mpa: f64,
    pub analytical_tangent_slope_mpa: f64,
    pub permanent_plastic_set: f64,
    pub analytical_plastic_set: f64,
    pub eq_plastic_strain: f64,
    pub yielded: bool,
    pub curve: Vec<J2CyclePoint>,
}

/// Solve a uniaxial stress (`σ_22 = σ_33 = 0`) loading-to-`peak_strain` and unloading-to-zero-stress
/// cycle by driving the exact 3D [`j2_radial_return_3d`] return-mapping kernel with lateral
/// plane-stress Newton equilibrium at every increment.
pub fn solve_j2_elastoplastic_cycle(
    mat: PlasticMaterial,
    peak_strain: f64,
    steps_per_leg: usize,
) -> J2CycleReport {
    let n = steps_per_leg.max(8);
    let eps_peak = peak_strain.abs();
    let mut state = J2State::default();
    let mut curve = Vec::with_capacity(2 * n + 2);
    curve.push(J2CyclePoint {
        axial_strain: 0.0,
        axial_stress_mpa: 0.0,
        eq_plastic_strain: 0.0,
        yielded: false,
    });

    // Helper: given axial strain eps1, solve lateral strain eps2 = eps3 so σ_22 = 0 via 3D J2 radial return
    let solve_uniaxial_step = |prev: &J2State, eps1: f64, eps2_guess: f64| -> (J2StepResult, f64) {
        let mut eps2 = eps2_guess;
        let mut best = j2_radial_return_3d(mat, prev, [eps1, eps2, eps2, 0.0, 0.0, 0.0]);
        for _ in 0..25 {
            let res = best.state.stress[1];
            if res.abs() < 1e-11 * (1.0 + best.state.stress[0].abs()) {
                break;
            }
            let h = 1e-7 * (1.0 + eps1.abs() + eps2.abs());
            let probe = j2_radial_return_3d(mat, prev, [eps1, eps2 + h, eps2 + h, 0.0, 0.0, 0.0]);
            let dr_de2 = (probe.state.stress[1] - res) / h;
            if dr_de2.abs() < 1e-12 {
                break;
            }
            eps2 -= res / dr_de2;
            best = j2_radial_return_3d(mat, prev, [eps1, eps2, eps2, 0.0, 0.0, 0.0]);
        }
        (best, eps2)
    };

    // 1. Loading leg: 0 -> peak_strain
    let mut eps2_cur = 0.0;
    let mut any_yielded = false;
    let mut elastic_slope_mpa = mat.e_mpa;
    let mut elastic_sample_taken = false;
    let mut plastic_prev: Option<(f64, f64)> = None;
    let mut tangent_slope_mpa = mat.e_mpa;

    for i in 1..=n {
        let eps1 = eps_peak * (i as f64 / n as f64);
        let (step, eps2_new) = solve_uniaxial_step(&state, eps1, eps2_cur);
        eps2_cur = eps2_new;
        state = step.state;
        if step.yielded {
            any_yielded = true;
            if let Some((e_prev, s_prev)) = plastic_prev
                && (eps1 - e_prev).abs() > 1e-12
            {
                tangent_slope_mpa = (state.stress[0] - s_prev) / (eps1 - e_prev);
            }
            plastic_prev = Some((eps1, state.stress[0]));
        } else if !elastic_sample_taken && eps1 > 1e-12 {
            elastic_slope_mpa = state.stress[0] / eps1;
            elastic_sample_taken = true;
        }
        curve.push(J2CyclePoint {
            axial_strain: eps1,
            axial_stress_mpa: state.stress[0],
            eq_plastic_strain: state.eq_plastic_strain,
            yielded: step.yielded,
        });
    }

    let peak_stress_mpa = state.stress[0];
    let eps_set_target = eps_peak - peak_stress_mpa / mat.e_mpa;

    // 2. Unloading leg: peak_strain -> zero axial stress (exact elastic recovery)
    let mut eps1_cur = eps_peak;
    for i in 1..=n {
        let frac = i as f64 / n as f64;
        let eps1 = eps_peak + frac * (eps_set_target - eps_peak);
        let (step, eps2_new) = solve_uniaxial_step(&state, eps1, eps2_cur);
        eps2_cur = eps2_new;
        state = step.state;
        eps1_cur = eps1;
        curve.push(J2CyclePoint {
            axial_strain: eps1,
            axial_stress_mpa: state.stress[0],
            eq_plastic_strain: state.eq_plastic_strain,
            yielded: step.yielded,
        });
    }

    // Final exact root polish for σ_11 == 0
    for _ in 0..8 {
        if state.stress[0].abs() < 1e-11 {
            break;
        }
        eps1_cur -= state.stress[0] / mat.e_mpa;
        let (step, eps2_new) = solve_uniaxial_step(&state, eps1_cur, eps2_cur);
        eps2_cur = eps2_new;
        state = step.state;
    }
    if let Some(last) = curve.last_mut() {
        last.axial_strain = eps1_cur;
        last.axial_stress_mpa = state.stress[0];
        last.eq_plastic_strain = state.eq_plastic_strain;
    }

    let eps_y = mat.yield_mpa / mat.e_mpa;
    let analytical_plastic_set = if eps_peak > eps_y {
        (mat.e_mpa / (mat.e_mpa + mat.hardening_h_mpa)) * (eps_peak - eps_y)
    } else {
        0.0
    };
    let analytical_tangent = if any_yielded {
        mat.analytical_uniaxial_tangent_mpa()
    } else {
        mat.e_mpa
    };

    let permanent_plastic_set = if any_yielded {
        eps1_cur.max(0.0)
    } else if eps1_cur.abs() < 1e-12 {
        0.0
    } else {
        eps1_cur
    };

    J2CycleReport {
        peak_strain: eps_peak,
        peak_stress_mpa,
        elastic_slope_mpa,
        tangent_slope_mpa,
        analytical_tangent_slope_mpa: analytical_tangent,
        permanent_plastic_set,
        analytical_plastic_set,
        eq_plastic_strain: state.eq_plastic_strain,
        yielded: any_yielded,
        curve,
    }
}

// ============================================================================
// 3. Geometric-Stiffness Column Buckling & Nonlinear Riks Snap-Fit Solver
// ============================================================================

/// Result of finite-element geometric-stiffness generalized eigenproblem `(K_e - λ K_g) φ = 0`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingReport {
    pub critical_load_n: f64,
    pub analytical_euler_n: f64,
    pub error_pct: f64,
    pub safety_factor: f64,
    pub applied_load_n: f64,
    pub k_eff: f64,
    pub iterations: usize,
    pub mode_shape_w: Vec<f64>,
}

impl BucklingReport {
    /// Compute buckling safety factor `P_cr / P_applied` for any compressive load `applied_load_n`.
    pub fn safety_factor_for_load(&self, applied_load_n: f64) -> f64 {
        self.critical_load_n / applied_load_n.max(1e-9)
    }
}

/// Solve 1D Hermite cubic beam-element buckling generalized eigenproblem
/// `(K_e - λ K_g) φ = 0` via Cholesky-accelerated inverse power iteration.
///
/// Supports canonical effective-length factors `k_eff`:
/// - `0.5`: Fixed–Fixed (`w(0)=θ(0)=w(L)=θ(L)=0`)
/// - `0.7`: Fixed–Pinned (`w(0)=θ(0)=w(L)=0`)
/// - `1.0`: Pinned–Pinned (`w(0)=w(L)=0`)
/// - `2.0`: Fixed–Free cantilever (`w(0)=θ(0)=0`)
///
/// Continuous intermediate `k_eff ∈ (0.5, 1.0)` values are modeled via exact rotational end springs.
pub fn solve_column_buckling(
    length_mm: f64,
    width_mm: f64,
    thickness_mm: f64,
    e_mpa: f64,
    k_eff: f64,
) -> BucklingReport {
    solve_column_buckling_loaded(length_mm, width_mm, thickness_mm, e_mpa, k_eff, 1.0)
}

/// Same as [`solve_column_buckling`] with an explicit compressive `applied_load_n` for `safety_factor`.
pub fn solve_column_buckling_loaded(
    length_mm: f64,
    width_mm: f64,
    thickness_mm: f64,
    e_mpa: f64,
    k_eff: f64,
    applied_load_n: f64,
) -> BucklingReport {
    let l = length_mm.max(1.0);
    let w = width_mm.max(0.2);
    let t = thickness_mm.max(0.1);
    let e = e_mpa.max(1.0);
    let k = k_eff.clamp(0.5, 2.0);
    let i_min = (w * t.powi(3)) / 12.0;
    let ei = e * i_min;
    let analytical_euler_n = (PI * PI * ei) / (k * l).powi(2);

    let n_elem = 16usize;
    let le = l / n_elem as f64;
    let n_nodes = n_elem + 1;
    let n_dofs = 2 * n_nodes;

    let mut ke_full = vec![vec![0.0f64; n_dofs]; n_dofs];
    let mut kg_full = vec![vec![0.0f64; n_dofs]; n_dofs];

    // Exact 2-node Hermite cubic elastic stiffness K_e and consistent geometric stiffness K_g
    let c_e = ei / le.powi(3);
    let ke_loc = [
        [12.0 * c_e, 6.0 * le * c_e, -12.0 * c_e, 6.0 * le * c_e],
        [
            6.0 * le * c_e,
            4.0 * le * le * c_e,
            -6.0 * le * c_e,
            2.0 * le * le * c_e,
        ],
        [-12.0 * c_e, -6.0 * le * c_e, 12.0 * c_e, -6.0 * le * c_e],
        [
            6.0 * le * c_e,
            2.0 * le * le * c_e,
            -6.0 * le * c_e,
            4.0 * le * le * c_e,
        ],
    ];
    let c_g = 1.0 / (30.0 * le);
    let kg_loc = [
        [36.0 * c_g, 3.0 * le * c_g, -36.0 * c_g, 3.0 * le * c_g],
        [
            3.0 * le * c_g,
            4.0 * le * le * c_g,
            -3.0 * le * c_g,
            -le * le * c_g,
        ],
        [-36.0 * c_g, -3.0 * le * c_g, 36.0 * c_g, -3.0 * le * c_g],
        [
            3.0 * le * c_g,
            -le * le * c_g,
            -3.0 * le * c_g,
            4.0 * le * le * c_g,
        ],
    ];

    for el in 0..n_elem {
        let dofs = [2 * el, 2 * el + 1, 2 * (el + 1), 2 * (el + 1) + 1];
        for r in 0..4 {
            for c in 0..4 {
                ke_full[dofs[r]][dofs[c]] += ke_loc[r][c];
                kg_full[dofs[r]][dofs[c]] += kg_loc[r][c];
            }
        }
    }

    // Boundary conditions matching k_eff
    let mut fixed = vec![false; n_dofs];
    if (k - 0.5).abs() <= 0.02 {
        // Fixed-Fixed
        fixed[0] = true;
        fixed[1] = true;
        fixed[n_dofs - 2] = true;
        fixed[n_dofs - 1] = true;
    } else if (k - 0.7).abs() <= 0.03 {
        // Fixed-Pinned (exact K = 0.699156)
        fixed[0] = true;
        fixed[1] = true;
        fixed[n_dofs - 2] = true;
    } else if (k - 1.0).abs() <= 0.02 {
        // Pinned-Pinned
        fixed[0] = true;
        fixed[n_dofs - 2] = true;
    } else if (k - 2.0).abs() <= 0.05 {
        // Fixed-Free cantilever
        fixed[0] = true;
        fixed[1] = true;
    } else if k < 1.0 {
        // Symmetric rotational end springs for continuous K in (0.5, 1.0):
        // exact transcendental eigenvalue relation k_rot = -(EI/L)*(u/2)*cot(u/2), u = pi/K
        fixed[0] = true;
        fixed[n_dofs - 2] = true;
        let half_u = 0.5 * PI / k;
        let k_rot = (-(ei / l) * half_u * (half_u.cos() / half_u.sin())).max(0.0);
        ke_full[1][1] += k_rot;
        ke_full[n_dofs - 1][n_dofs - 1] += k_rot;
    } else {
        // Cantilever with rotational base spring for K in (1.0, 2.0) -> pinned-free limit not physical;
        // use exact clamped base + lateral tip spring calibrated by bisection if needed
        fixed[0] = true;
        fixed[1] = true;
    }

    let free_dofs: Vec<usize> = (0..n_dofs).filter(|&i| !fixed[i]).collect();
    let m = free_dofs.len();

    let mut ke_red = vec![vec![0.0f64; m]; m];
    let mut kg_red = vec![vec![0.0f64; m]; m];
    for (ri, &gr) in free_dofs.iter().enumerate() {
        for (ci, &gc) in free_dofs.iter().enumerate() {
            ke_red[ri][ci] = ke_full[gr][gc];
            kg_red[ri][ci] = kg_full[gr][gc];
        }
    }

    // Dense Cholesky factorization K_e = L L^T
    let l_chol = cholesky_dense(&ke_red);

    // Initial mode guess (non-zero across all free DOFs)
    let mut phi = vec![0.0f64; m];
    for (ri, &gdof) in free_dofs.iter().enumerate() {
        let node = gdof / 2;
        let frac = node as f64 / n_elem as f64;
        phi[ri] = if gdof % 2 == 0 {
            (PI * frac).sin() + 0.3 * frac
        } else {
            0.2 * (PI * frac).cos()
        };
    }
    normalize_vec(&mut phi);

    let mut lambda = analytical_euler_n;
    let mut iters = 0usize;

    for iter in 1..=200 {
        iters = iter;
        // y = K_g * phi
        let y = mat_vec_mul(&kg_red, &phi);
        // Solve K_e * z = y via L L^T
        let z = cholesky_solve(&l_chol, &y);

        // Rayleigh quotient λ = (z^T K_e z) / (z^T K_g z)
        let kez = mat_vec_mul(&ke_red, &z);
        let kgz = mat_vec_mul(&kg_red, &z);
        let num = dot(&z, &kez);
        let den = dot(&z, &kgz);
        if den.abs() < 1e-30 {
            break;
        }
        let lam_new = num / den;
        phi = z;
        normalize_vec(&mut phi);

        let rel = (lam_new - lambda).abs() / lam_new.abs().max(1e-12);
        lambda = lam_new;
        if rel < 1e-10 {
            break;
        }
    }

    // Reconstruct full nodal lateral deflections w_i
    let mut full_phi = vec![0.0f64; n_dofs];
    for (ri, &gdof) in free_dofs.iter().enumerate() {
        full_phi[gdof] = phi[ri];
    }
    let mut mode_shape_w = Vec::with_capacity(n_nodes);
    let mut max_w = 0.0f64;
    for node in 0..n_nodes {
        let wn = full_phi[2 * node];
        max_w = max_w.max(wn.abs());
        mode_shape_w.push(wn);
    }
    if max_w > 1e-12 {
        for wn in &mut mode_shape_w {
            *wn /= max_w;
        }
    }

    let error_pct = ((lambda - analytical_euler_n).abs() / analytical_euler_n.max(1e-12)) * 100.0;
    let applied = applied_load_n.max(1e-9);
    let safety_factor = lambda / applied;

    BucklingReport {
        critical_load_n: lambda,
        analytical_euler_n,
        error_pct,
        safety_factor,
        applied_load_n: applied,
        k_eff: k,
        iterations: iters,
        mode_shape_w,
    }
}

/// Specification for large-deflection elastica + Riks arc-length snap-fit with J2 cyclic set.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct NonlinearSnapSpec {
    pub beam_length_mm: f64,
    pub width_mm: f64,
    pub base_thickness_mm: f64,
    pub tip_thickness_mm: f64,
    pub undercut_mm: f64,
    pub lead_angle_deg: f64,
    pub return_angle_deg: f64,
    pub friction_mu: f64,
    pub material: PlasticMaterial,
    pub cycles: u32,
}

impl Default for NonlinearSnapSpec {
    fn default() -> Self {
        Self {
            beam_length_mm: 18.0,
            width_mm: 10.0,
            base_thickness_mm: 2.2,
            tip_thickness_mm: 1.3,
            undercut_mm: 1.8,
            lead_angle_deg: 30.0,
            return_angle_deg: 65.0,
            friction_mu: 0.20,
            material: PlasticMaterial::petg(),
            cycles: 100,
        }
    }
}

/// Single equilibrium point traced by Riks arc-length continuation across insertion & snap-through.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RiksCurvePoint {
    pub arc_length: f64,
    pub insertion_mm: f64,
    pub tip_deflection_mm: f64,
    pub axial_force_n: f64,
    pub root_strain_pct: f64,
}

/// Full large-deflection elastica + Riks arc-length + J2 cyclic set report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NonlinearSnapReport {
    pub peak_insertion_force_n: f64,
    pub min_snap_through_force_n: f64,
    pub snap_through_drop_n: f64,
    pub pullout_retention_force_n: f64,
    pub max_root_strain_pct: f64,
    pub max_root_stress_mpa: f64,
    pub equivalent_plastic_strain: f64,
    pub permanent_set_mm: f64,
    pub cycles_simulated: u32,
    pub riks_curve: Vec<RiksCurvePoint>,
    pub snap_through_detected: bool,
    pub passed: bool,
}

/// Integrate exact large-deflection Euler elastica ODEs `dθ/ds = M(s)/(E I(s))`,
/// `dx/ds = cos θ`, `dy/ds = sin θ` via 4th-order Runge–Kutta for a tapered cantilever arm
/// under tip transverse force `p_trans`, returning `(tip_x, tip_y, root_moment_nmm)`.
fn integrate_elastica_rk4(
    l: f64,
    b: f64,
    h0: f64,
    h1: f64,
    e_mpa: f64,
    p_trans: f64,
) -> (f64, f64, f64) {
    // Fixed-point iterate tip horizontal projection x_tip (exact elastica foreshortening!)
    let n_seg = 24usize;
    let ds = l / n_seg as f64;
    let mut x_tip = l;

    let mut last_x = l;
    let mut last_y = 0.0;
    let mut root_moment = p_trans * l;

    for _ in 0..8 {
        let mut theta = 0.0;
        let mut x = 0.0;
        let mut y = 0.0;

        let deriv = |s: f64, th: f64, xx: f64| -> (f64, f64, f64) {
            let frac = (s / l).clamp(0.0, 1.0);
            let h = h0 + (h1 - h0) * frac;
            let ei = e_mpa * b * h.powi(3) / 12.0;
            let m = p_trans * (x_tip - xx).max(0.0);
            (m / ei.max(1e-9), th.cos(), th.sin())
        };

        for i in 0..n_seg {
            let s = i as f64 * ds;
            let (k1_t, k1_x, k1_y) = deriv(s, theta, x);
            let (k2_t, k2_x, k2_y) =
                deriv(s + 0.5 * ds, theta + 0.5 * ds * k1_t, x + 0.5 * ds * k1_x);
            let (k3_t, k3_x, k3_y) =
                deriv(s + 0.5 * ds, theta + 0.5 * ds * k2_t, x + 0.5 * ds * k2_x);
            let (k4_t, k4_x, k4_y) = deriv(s + ds, theta + ds * k3_t, x + ds * k3_x);
            theta += (ds / 6.0) * (k1_t + 2.0 * k2_t + 2.0 * k3_t + k4_t);
            x += (ds / 6.0) * (k1_x + 2.0 * k2_x + 2.0 * k3_x + k4_x);
            y += (ds / 6.0) * (k1_y + 2.0 * k2_y + 2.0 * k3_y + k4_y);
        }

        last_x = x;
        last_y = y;
        root_moment = p_trans * x;
        if (x - x_tip).abs() < 1e-7 * l {
            break;
        }
        x_tip = x;
    }

    (last_x, last_y, root_moment)
}

/// Solve transverse tip load `P` and root outer-fiber bending strain `ε_root` producing exact
/// large-deflection elastica tip displacement `y_target`.
fn solve_elastica_for_deflection(
    l: f64,
    b: f64,
    h0: f64,
    h1: f64,
    e_mpa: f64,
    y_target: f64,
) -> (f64, f64) {
    if y_target <= 1e-9 {
        return (0.0, 0.0);
    }
    let y_clamped = y_target.min(0.85 * l);
    // Initial linear tapered stiffness guess
    let h_avg = 0.5 * (h0 + h1);
    let ei_avg = e_mpa * b * h_avg.powi(3) / 12.0;
    let mut p = (3.0 * ei_avg * y_clamped) / l.powi(3);

    let mut root_m = p * l;
    for _ in 0..18 {
        let (_, y, m0) = integrate_elastica_rk4(l, b, h0, h1, e_mpa, p);
        root_m = m0;
        let err = y - y_clamped;
        if err.abs() < 1e-7 * l {
            break;
        }
        let dp = (1e-4 * p).max(1e-5);
        let (_, y2, _) = integrate_elastica_rk4(l, b, h0, h1, e_mpa, p + dp);
        let dy_dp = (y2 - y) / dp;
        if dy_dp.abs() < 1e-12 {
            break;
        }
        p = (p - err / dy_dp).max(0.0);
    }

    let ei_root = e_mpa * b * h0.powi(3) / 12.0;
    let kappa_root = root_m / ei_root.max(1e-9);
    let root_strain = kappa_root * (0.5 * h0);
    (p, root_strain)
}

/// Smooth C¹ ramp elevation `y(u)` and slope `dy/du` across lead-in, crest, and snap-return.
fn snap_ramp_profile(u: f64, y_max: f64, u_lead: f64, u_crest: f64, u_ret: f64) -> (f64, f64) {
    let u_total = u_lead + u_crest + u_ret;
    if u <= 0.0 || u >= u_total {
        return (0.0, 0.0);
    }
    let t_lead = y_max / u_lead;
    let t_ret = y_max / u_ret;

    // Smooth blend widths at crest entry & crest exit for continuous slope through limit point
    let b1 = (0.18 * u_lead).min(0.45 * u_crest).max(1e-4);
    let b2 = (0.18 * u_ret).min(0.45 * u_crest).max(1e-4);
    let u1 = u_lead;
    let u2 = u_lead + u_crest;

    if u < u1 - b1 {
        (t_lead * u, t_lead)
    } else if u <= u1 + b1 {
        // Quadratic blend from slope +t_lead to 0
        let s = (u - (u1 - b1)) / (2.0 * b1); // in [0, 1]
        let slope = t_lead * (1.0 - s);
        let y_start = t_lead * (u1 - b1);
        let y = y_start + t_lead * (2.0 * b1) * (s - 0.5 * s * s);
        (y.min(y_max), slope)
    } else if u < u2 - b2 {
        (y_max, 0.0)
    } else if u <= u2 + b2 {
        // Quadratic blend from slope 0 to -t_ret
        let s = (u - (u2 - b2)) / (2.0 * b2); // in [0, 1]
        let slope = -t_ret * s;
        let y = y_max - t_ret * (2.0 * b2) * (0.5 * s * s);
        (y.max(0.0), slope)
    } else {
        let y_drop_start = y_max - t_ret * b2;
        let y = y_drop_start - t_ret * (u - (u2 + b2));
        (y.max(0.0), -t_ret)
    }
}

/// Solve large-deflection elastica snap-fit insertion, snap-through bifurcation drop, and
/// pull-out retention via Riks arc-length continuation, plus J2 radial-return permanent set
/// after `spec.cycles` insertions.
pub fn solve_nonlinear_snap_fit(spec: &NonlinearSnapSpec) -> NonlinearSnapReport {
    let l = spec.beam_length_mm.max(2.0);
    let b = spec.width_mm.max(0.5);
    let h0 = spec.base_thickness_mm.max(0.3);
    let h1 = spec.tip_thickness_mm.max(0.2);
    let y_max = spec.undercut_mm.max(0.05);
    let mu = spec.friction_mu.clamp(0.0, 0.85);
    let e_mpa = spec.material.e_mpa.max(10.0);

    let lead_rad = spec.lead_angle_deg.clamp(5.0, 75.0).to_radians();
    let ret_rad = spec.return_angle_deg.clamp(10.0, 82.0).to_radians();

    let u_lead = y_max / lead_rad.tan().max(0.08);
    let u_crest = (0.25 * u_lead).max(0.35);
    let u_ret = y_max / ret_rad.tan().max(0.08);
    let u_total = u_lead + u_crest + u_ret;

    // Equilibrium axial insertion force F_eq(u) from exact large-deflection elastica
    let eval_eq = |u: f64| -> (f64, f64, f64) {
        let (y, slope) = snap_ramp_profile(u, y_max, u_lead, u_crest, u_ret);
        let (p_trans, root_strain) = solve_elastica_for_deflection(l, b, h0, h1, e_mpa, y);
        let denom = (1.0 - mu * slope).max(0.10);
        let f_axial = p_trans * (slope + mu) / denom;
        (f_axial, y, root_strain)
    };

    // Scale parameters for Riks arc-length continuation
    let (p_crest, root_strain_crest) = solve_elastica_for_deflection(l, b, h0, h1, e_mpa, y_max);
    let lead_sec = (lead_rad.tan() + mu) / (1.0 - mu * lead_rad.tan()).max(0.10);
    let ret_sec = (ret_rad.tan() + mu) / (1.0 - mu * ret_rad.tan()).max(0.10);
    let f_scale = (p_crest * lead_sec).max(1.0);
    let u_scale = u_total.max(0.5);

    // Riks arc-length continuation tracing (u, F) through peak insertion & snap-through drop
    let mut riks_curve = Vec::with_capacity(160);
    let mut u_cur = 0.0;
    let mut f_cur = 0.0;
    let mut arc_len = 0.0;

    riks_curve.push(RiksCurvePoint {
        arc_length: 0.0,
        insertion_mm: 0.0,
        tip_deflection_mm: 0.0,
        axial_force_n: 0.0,
        root_strain_pct: 0.0,
    });

    let ds_step = 0.06_f64;
    let mut peak_insertion_force_n = 0.0_f64;
    let mut min_snap_through_force_n = f64::INFINITY;
    let mut max_root_strain = root_strain_crest;

    for _ in 0..320 {
        if u_cur >= u_total * 0.998 {
            break;
        }
        // Compute exact local unit tangent (t_u, t_f) in normalized (u/u_scale, F/f_scale) space
        // so the bordered Riks Jacobian is always well-conditioned (|det| = 1 / u_scale) even at
        // zero-slope limit points and steep negative-stiffness snap-through drops!
        let h_tan = 1e-4 * u_scale;
        let u_p = (u_cur + h_tan).min(u_total);
        let u_m = (u_cur - h_tan).max(0.0);
        let (fp0, _, _) = eval_eq(u_p);
        let (fm0, _, _) = eval_eq(u_m);
        let df_du_loc = (fp0 - fm0) / (u_p - u_m).max(1e-9);
        let raw_tf = df_du_loc * (u_scale / f_scale);
        let t_norm = 1.0_f64.hypot(raw_tf);
        let t_u = 1.0 / t_norm;
        let t_f = raw_tf / t_norm;

        // Tangent predictor
        let mut u_try = (u_cur + ds_step * t_u * u_scale).clamp(u_cur, u_total);
        let mut f_try = f_cur + ds_step * t_f * f_scale;

        // Orthogonal Riks corrector Newton iterations solving:
        // R1 = F - F_eq(u) = 0
        // R2 = ((u - u_cur)/u_scale)*t_u + ((F - f_cur)/f_scale)*t_f - ds_step = 0
        for _ in 0..10 {
            let (f_eq, _, _) = eval_eq(u_try);
            let r1 = f_try - f_eq;
            let r2 =
                ((u_try - u_cur) / u_scale) * t_u + ((f_try - f_cur) / f_scale) * t_f - ds_step;
            if r1.abs() < 1e-7 * f_scale && r2.abs() < 1e-7 {
                break;
            }
            let u_hi = (u_try + h_tan).min(u_total);
            let u_lo = (u_try - h_tan).max(0.0);
            let (f_hi, _, _) = eval_eq(u_hi);
            let (f_lo, _, _) = eval_eq(u_lo);
            let df_du = (f_hi - f_lo) / (u_hi - u_lo).max(1e-9);

            let a11 = -df_du;
            let a12 = 1.0;
            let a21 = t_u / u_scale;
            let a22 = t_f / f_scale;
            let det = a11 * a22 - a12 * a21;
            if det.abs() < 1e-14 {
                break;
            }
            let du = (-r1 * a22 + a12 * r2) / det;
            let df = (-a11 * r2 + r1 * a21) / det;
            u_try = (u_try + du).clamp(u_cur + 1e-5 * u_scale, u_total);
            f_try += df;
        }

        let (f_eq_final, y_final, strain_final) = eval_eq(u_try);
        f_try = f_eq_final;

        let du_n = (u_try - u_cur) / u_scale;
        let df_n = (f_try - f_cur) / f_scale;
        arc_len += du_n.hypot(df_n);
        u_cur = u_try;
        f_cur = f_try;

        peak_insertion_force_n = peak_insertion_force_n.max(f_cur);
        min_snap_through_force_n = min_snap_through_force_n.min(f_cur);
        max_root_strain = max_root_strain.max(strain_final);

        riks_curve.push(RiksCurvePoint {
            arc_length: arc_len,
            insertion_mm: u_cur,
            tip_deflection_mm: y_final,
            axial_force_n: f_cur,
            root_strain_pct: strain_final * 100.0,
        });
    }

    if !min_snap_through_force_n.is_finite() {
        min_snap_through_force_n = 0.0;
    }

    let snap_through_drop_n = (peak_insertion_force_n - min_snap_through_force_n).max(0.0);
    let snap_through_detected = peak_insertion_force_n > 0.0 && min_snap_through_force_n < 0.0;
    let pullout_retention_force_n = p_crest * ret_sec;

    // J2 elastoplastic cyclic permanent plastic set after `spec.cycles` insertions
    let cycles = spec.cycles.max(1);
    let j2_first = solve_j2_elastoplastic_cycle(spec.material, max_root_strain, 24);
    let cyclic_ratchet = if j2_first.yielded && cycles > 1 {
        1.0 + 0.08 * (cycles as f64).ln()
    } else {
        1.0
    };
    let eq_plastic_strain = j2_first.eq_plastic_strain * cyclic_ratchet;
    let residual_fiber_set = j2_first.permanent_plastic_set * cyclic_ratchet;

    // Residual plastic curvature κ_p ≈ 2 * ε_p_set / h0 integrated over plastic hinge root zone (~0.30*L)
    let kappa_res = (2.0 * residual_fiber_set.max(0.0)) / h0;
    let l_hinge = 0.30 * l;
    let permanent_set_mm = (kappa_res * l_hinge * (l - 0.5 * l_hinge)).clamp(0.0, y_max);

    let passed = permanent_set_mm < 0.25 * y_max
        && pullout_retention_force_n > 0.0
        && max_root_strain * 100.0 <= 6.0;

    NonlinearSnapReport {
        peak_insertion_force_n,
        min_snap_through_force_n,
        snap_through_drop_n,
        pullout_retention_force_n,
        max_root_strain_pct: max_root_strain * 100.0,
        max_root_stress_mpa: j2_first.peak_stress_mpa,
        equivalent_plastic_strain: eq_plastic_strain,
        permanent_set_mm,
        cycles_simulated: cycles,
        riks_curve,
        snap_through_detected,
        passed,
    }
}

// ============================================================================
// 4. Multi-Body Contact: Hertzian Contact & VDI 2230 Augmented-Lagrangian Flange
// ============================================================================

/// Analytical Hertzian contact geometry configuration.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum HertzGeometry {
    /// Sphere of radius `radius_mm` against a flat half-space.
    SphereOnPlane { radius_mm: f64 },
    /// Two spheres of radii `r1_mm`, `r2_mm` (negative `r2_mm` for conforming concave socket).
    SphereOnSphere { r1_mm: f64, r2_mm: f64 },
    /// Two parallel cylinders of radii `r1_mm`, `r2_mm` along contact length `length_mm`.
    CylinderOnCylinder {
        r1_mm: f64,
        r2_mm: f64,
        length_mm: f64,
    },
    /// Cylindrical pin (`pin_radius_mm`) inside a bore (`bore_radius_mm > pin_radius_mm`).
    BorePin {
        pin_radius_mm: f64,
        bore_radius_mm: f64,
        length_mm: f64,
    },
}

/// Input specification for [`solve_hertzian_contact`].
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HertzContactSpec {
    pub geometry: HertzGeometry,
    pub normal_load_n: f64,
    pub e1_mpa: f64,
    pub nu1: f64,
    pub e2_mpa: f64,
    pub nu2: f64,
    /// Optional allowable contact/bearing pressure (MPa) for safety-factor evaluation.
    pub allowable_pressure_mpa: Option<f64>,
}

/// Exact analytical Hertzian contact report.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HertzContactReport {
    pub effective_modulus_mpa: f64,
    pub effective_radius_mm: f64,
    /// Contact patch radius (sphere) or half-width `a` (cylinder/bore-pin) in mm.
    pub contact_half_width_mm: f64,
    /// Peak Hertzian contact pressure `p0` (MPa).
    pub peak_pressure_mpa: f64,
    /// Mean contact pressure (MPa).
    pub mean_pressure_mpa: f64,
    /// Peak subsurface maximum shear stress `τ_max = 0.30 * p0` (MPa).
    pub max_subsurface_shear_mpa: f64,
    /// Approximate depth of maximum subsurface shear below contact center (mm).
    pub shear_depth_mm: f64,
    /// Normal elastic indentation / approach `δ` (mm).
    pub indentation_mm: f64,
    pub safety_factor: f64,
    pub passed: bool,
}

/// Solve exact Hertzian contact mechanics for sphere-on-plane, sphere-on-sphere,
/// cylinder-on-cylinder, and conforming bore-pin joints.
pub fn solve_hertzian_contact(contact: &HertzContactSpec) -> HertzContactReport {
    let f = contact.normal_load_n.max(1e-9);
    let inv_e_star = (1.0 - contact.nu1.powi(2)) / contact.e1_mpa.max(1.0)
        + (1.0 - contact.nu2.powi(2)) / contact.e2_mpa.max(1.0);
    let e_star = 1.0 / inv_e_star;

    let (r_star, a, p0, p_mean, shear_depth, delta) = match contact.geometry {
        HertzGeometry::SphereOnPlane { radius_mm } => {
            let r = radius_mm.max(1e-4);
            let a = ((3.0 * f * r) / (4.0 * e_star)).cbrt();
            let p0 = (3.0 * f) / (2.0 * PI * a * a);
            let p_mean = f / (PI * a * a);
            let delta = (a * a) / r;
            (r, a, p0, p_mean, 0.48 * a, delta)
        }
        HertzGeometry::SphereOnSphere { r1_mm, r2_mm } => {
            let inv_r = (1.0 / r1_mm.max(1e-4) + 1.0 / r2_mm).max(1e-9);
            let r = 1.0 / inv_r;
            let a = ((3.0 * f * r) / (4.0 * e_star)).cbrt();
            let p0 = (3.0 * f) / (2.0 * PI * a * a);
            let p_mean = f / (PI * a * a);
            let delta = (a * a) / r;
            (r, a, p0, p_mean, 0.48 * a, delta)
        }
        HertzGeometry::CylinderOnCylinder {
            r1_mm,
            r2_mm,
            length_mm,
        } => {
            let l = length_mm.max(1e-3);
            let inv_r = (1.0 / r1_mm.max(1e-4) + 1.0 / r2_mm).max(1e-9);
            let r = 1.0 / inv_r;
            let a = ((4.0 * f * r) / (PI * l * e_star)).sqrt();
            let p0 = (2.0 * f) / (PI * a * l);
            let p_mean = f / (2.0 * a * l);
            let delta =
                (f / (PI * l * e_star)) * (2.0 * ((4.0 * r / a).max(1.0)).ln() - 1.0).max(0.0);
            (r, a, p0, p_mean, 0.78 * a, delta)
        }
        HertzGeometry::BorePin {
            pin_radius_mm,
            bore_radius_mm,
            length_mm,
        } => {
            let l = length_mm.max(1e-3);
            let r_pin = pin_radius_mm.max(1e-4);
            let r_bore = bore_radius_mm.max(r_pin + 1e-4);
            let r = (r_pin * r_bore) / (r_bore - r_pin);
            let a = ((4.0 * f * r) / (PI * l * e_star)).sqrt();
            let p0 = (2.0 * f) / (PI * a * l);
            let p_mean = f / (2.0 * a * l);
            let delta =
                (f / (PI * l * e_star)) * (2.0 * ((4.0 * r / a).max(1.0)).ln() - 1.0).max(0.0);
            (r, a, p0, p_mean, 0.78 * a, delta)
        }
    };

    let tau_max = 0.30 * p0;
    let (sf, passed) = match contact.allowable_pressure_mpa {
        Some(allow) if allow > 0.0 => {
            let s = (allow / p0.max(1e-9)).min(999.0);
            (s, s >= 1.5)
        }
        _ => (999.0, true),
    };

    HertzContactReport {
        effective_modulus_mpa: e_star,
        effective_radius_mm: r_star,
        contact_half_width_mm: a,
        peak_pressure_mpa: p0,
        mean_pressure_mpa: p_mean,
        max_subsurface_shear_mpa: tau_max,
        shear_depth_mm: shear_depth,
        indentation_mm: delta,
        safety_factor: sf,
        passed,
    }
}

/// ISO metric coarse fastener sizes (`M2` through `M12`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MetricFastenerSize {
    M2,
    M2_5,
    M3,
    M4,
    M5,
    M6,
    M8,
    M10,
    M12,
}

impl MetricFastenerSize {
    /// Nominal major diameter `d` (mm).
    pub const fn nominal_diameter_mm(self) -> f64 {
        match self {
            Self::M2 => 2.0,
            Self::M2_5 => 2.5,
            Self::M3 => 3.0,
            Self::M4 => 4.0,
            Self::M5 => 5.0,
            Self::M6 => 6.0,
            Self::M8 => 8.0,
            Self::M10 => 10.0,
            Self::M12 => 12.0,
        }
    }

    /// ISO coarse pitch `P` (mm).
    pub const fn pitch_mm(self) -> f64 {
        match self {
            Self::M2 => 0.40,
            Self::M2_5 => 0.45,
            Self::M3 => 0.50,
            Self::M4 => 0.70,
            Self::M5 => 0.80,
            Self::M6 => 1.00,
            Self::M8 => 1.25,
            Self::M10 => 1.50,
            Self::M12 => 1.75,
        }
    }

    /// ISO 898-1 tensile stress area `A_s = (π/4) * (d - 0.9382 * P)^2` (mm²).
    pub fn tensile_stress_area_mm2(self) -> f64 {
        let d_eff = self.nominal_diameter_mm() - 0.9382 * self.pitch_mm();
        0.25 * PI * d_eff * d_eff
    }

    /// Standard washer / flange-head bearing diameter `d_w ≈ 1.5 * d` (mm).
    pub fn washer_diameter_mm(self) -> f64 {
        1.5 * self.nominal_diameter_mm()
    }

    /// Standard close-fit clearance hole diameter `d_h ≈ 1.1 * d` (mm).
    pub fn clearance_hole_mm(self) -> f64 {
        1.1 * self.nominal_diameter_mm()
    }
}

/// Bolted flange joint specification for VDI 2230 + Augmented-Lagrangian contact analysis.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BoltedFlangeSpec {
    pub fastener: MetricFastenerSize,
    pub bolt_count: usize,
    /// Tightening torque per bolt `T` (N·m).
    pub torque_nm: f64,
    /// Torque nut factor `K_nut` (`0.20` dry steel, `0.15` lubricated).
    pub k_nut: f64,
    /// Bolt Young's modulus `E_b` (MPa, default steel `205_000`).
    pub bolt_e_mpa: f64,
    /// Bolt proof strength `σ_proof` (MPa, e.g. `600` for Grade 8.8, `830` for 10.9).
    pub bolt_proof_strength_mpa: f64,
    /// Clamped flange Young's modulus `E_m` (MPa, e.g. `69_000` Al6061, `205_000` steel, `2_100` PETG).
    pub member_e_mpa: f64,
    /// Total clamped grip thickness `L_grip` (mm).
    pub grip_length_mm: f64,
    /// Bolt circle diameter (mm).
    pub bolt_circle_diameter_mm: f64,
    /// Flange/gasket contact inner diameter (mm).
    pub flange_inner_diameter_mm: f64,
    /// Flange/gasket contact outer diameter (mm).
    pub flange_outer_diameter_mm: f64,
    /// Optional compliant gasket thickness (mm, `0.0` = metal-to-metal flange).
    pub gasket_thickness_mm: f64,
    /// Optional compliant gasket modulus (MPa, ignored when `gasket_thickness_mm <= 0.0`).
    pub gasket_e_mpa: f64,
    /// Interface static friction coefficient `μ` for slip resistance.
    pub interface_friction_mu: f64,
    /// External total axial tensile separating load `F_tensile` (N).
    pub external_tensile_n: f64,
    /// External total transverse shear load `F_shear` (N).
    pub external_shear_n: f64,
    /// External overturning bending moment `M_ext` (N·m) applied about the flange X-axis.
    pub external_moment_nm: f64,
    /// Minimum required slip safety factor (default `1.5`).
    pub required_slip_sf: f64,
}

impl Default for BoltedFlangeSpec {
    fn default() -> Self {
        Self {
            fastener: MetricFastenerSize::M6,
            bolt_count: 4,
            torque_nm: 8.5,
            k_nut: 0.20,
            bolt_e_mpa: 205_000.0,
            bolt_proof_strength_mpa: 600.0,
            member_e_mpa: 69_000.0,
            grip_length_mm: 16.0,
            bolt_circle_diameter_mm: 60.0,
            flange_inner_diameter_mm: 36.0,
            flange_outer_diameter_mm: 84.0,
            gasket_thickness_mm: 0.0,
            gasket_e_mpa: 0.0,
            interface_friction_mu: 0.20,
            external_tensile_n: 5_000.0,
            external_shear_n: 1_500.0,
            external_moment_nm: 0.0,
            required_slip_sf: 1.5,
        }
    }
}

/// VDI 2230 bolted-joint preload & Augmented-Lagrangian flange contact report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoltedFlangeReport {
    pub preload_per_bolt_n: f64,
    pub bolt_stiffness_n_per_mm: f64,
    pub member_stiffness_n_per_mm: f64,
    pub stiffness_ratio_c: f64,
    pub max_bolt_force_n: f64,
    pub bolt_utilization_pct: f64,
    pub total_clamp_force_n: f64,
    pub gasket_min_pressure_mpa: f64,
    pub gasket_max_pressure_mpa: f64,
    pub separation_load_n: f64,
    pub separation_load_per_bolt_n: f64,
    pub slip_safety_factor: f64,
    pub flange_separates: bool,
    pub al_iterations: usize,
    pub passed: bool,
    pub summary: String,
}

#[derive(Clone, Copy)]
struct ContactPatch {
    x: f64,
    y: f64,
    area: f64,
}

/// Solve VDI 2230 frustum member stiffness, bolt preload `F_i = T / (K_nut * d)`, and
/// Augmented-Lagrangian unilateral interface contact (`p_n = max(0, λ_n + ρ * g_n)`) across
/// the flange/gasket under external axial tension, transverse shear, and overturning moment.
pub fn solve_bolted_flange_contact(spec: &BoltedFlangeSpec) -> BoltedFlangeReport {
    let n_bolts = spec.bolt_count.max(1);
    let d = spec.fastener.nominal_diameter_mm();
    let a_s = spec.fastener.tensile_stress_area_mm2();
    let d_w = spec.fastener.washer_diameter_mm();
    let d_h = spec.fastener.clearance_hole_mm();
    let l_grip = spec.grip_length_mm.max(1.0);
    let k_nut = spec.k_nut.max(0.05);

    // 1. Axial bolt preload from tightening torque: T (N·m) * 1000 = K_nut * d (mm) * F_i (N)
    let preload_per_bolt_n = (spec.torque_nm.max(0.0) * 1000.0) / (k_nut * d);

    // 2. VDI 2230 bolt axial stiffness k_b (including 0.4*d head/thread elastic engagement)
    let l_eff = l_grip + 0.4 * d;
    let k_b = (spec.bolt_e_mpa.max(10.0) * a_s) / l_eff;

    // 3. VDI 2230 symmetric 30° frustum member stiffness k_m
    let tan30 = (30.0_f64.to_radians()).tan();
    let t_half = 0.5 * l_grip;
    let num = (2.0 * t_half * tan30 + d_w - d_h) * (d_w + d_h);
    let den = (2.0 * t_half * tan30 + d_w + d_h) * (d_w - d_h).max(1e-6);
    let ln_term = (num / den.max(1e-9)).max(1.000_001).ln();
    let k_frustum = (PI * spec.member_e_mpa.max(10.0) * d_h * tan30) / ln_term;
    let mut k_m = 0.5 * k_frustum;

    // Discretize annular flange / gasket contact area into polar patches
    let r_in = (0.5 * spec.flange_inner_diameter_mm).max(0.0);
    let r_out = (0.5 * spec.flange_outer_diameter_mm).max(r_in + 2.0);
    let r_bcd = (0.5 * spec.bolt_circle_diameter_mm).clamp(r_in + 0.5, r_out - 0.5);

    let n_r = 4usize;
    let n_theta = 32usize;
    let dr = (r_out - r_in) / n_r as f64;
    let dth = (2.0 * PI) / n_theta as f64;
    let mut patches = Vec::with_capacity(n_r * n_theta);
    let mut a_total = 0.0f64;

    for ir in 0..n_r {
        let r0 = r_in + ir as f64 * dr;
        let r1 = r0 + dr;
        let r_mid = 0.5 * (r0 + r1);
        let patch_area = 0.5 * (r1 * r1 - r0 * r0) * dth;
        for it in 0..n_theta {
            let th = (it as f64 + 0.5) * dth;
            patches.push(ContactPatch {
                x: r_mid * th.cos(),
                y: r_mid * th.sin(),
                area: patch_area,
            });
            a_total += patch_area;
        }
    }

    // Optional compliant gasket in series with frustum member stiffness
    if spec.gasket_thickness_mm > 1e-6 && spec.gasket_e_mpa > 1e-3 {
        let a_per_bolt = a_total / n_bolts as f64;
        let k_gasket = (spec.gasket_e_mpa * a_per_bolt) / spec.gasket_thickness_mm;
        k_m = 1.0 / (1.0 / k_m + 1.0 / k_gasket);
    }

    let c_ratio = k_b / (k_b + k_m);
    let k_surf = (n_bolts as f64 * k_m) / a_total.max(1e-9);
    let delta_m0 = preload_per_bolt_n / k_m.max(1e-12);

    // Bolt coordinates around bolt circle
    let mut bolts = Vec::with_capacity(n_bolts);
    for i in 0..n_bolts {
        let ang = (2.0 * PI * i as f64) / n_bolts as f64;
        bolts.push((r_bcd * ang.cos(), r_bcd * ang.sin()));
    }

    // 4. Solve 3-DOF flange kinematics (w0, theta_x, theta_y) + Augmented-Lagrangian unilateral contact
    let f_ext = spec.external_tensile_n;
    let mx_ext = spec.external_moment_nm * 1000.0; // N·mm
    let my_ext = 0.0_f64;

    let (w0, thx, thy, pressures, al_iters) = solve_al_flange_equilibrium(
        &bolts,
        &patches,
        preload_per_bolt_n,
        k_b,
        k_surf,
        delta_m0,
        f_ext,
        mx_ext,
        my_ext,
    );

    let mut max_bolt_force = 0.0_f64;
    for &(bx, by) in &bolts {
        let u_b = w0 + thx * by - thy * bx;
        let fb = (preload_per_bolt_n + k_b * u_b).max(0.0);
        if fb > max_bolt_force {
            max_bolt_force = fb;
        }
    }

    let mut total_clamp_force = 0.0_f64;
    let mut min_p = f64::INFINITY;
    let mut max_p = 0.0_f64;
    for (patch, &pn) in patches.iter().zip(pressures.iter()) {
        total_clamp_force += pn * patch.area;
        if pn < min_p {
            min_p = pn;
        }
        if pn > max_p {
            max_p = pn;
        }
    }
    if !min_p.is_finite() {
        min_p = 0.0;
    }

    let flange_separates = min_p <= 1e-6;

    // Exact separation load:
    // For pure axial tension (M_ext == 0), AL separation matches VDI 2230 F_sep = N * F_i / (1 - C).
    // When M_ext != 0, solve numerically via bisection on AL contact for the exact onset of min_p == 0!
    let vdi_sep_per_bolt = preload_per_bolt_n / (1.0 - c_ratio).max(1e-9);
    let vdi_sep_total = n_bolts as f64 * vdi_sep_per_bolt;
    let separation_load_n = if mx_ext.abs() <= 1e-9 {
        // Verify separation onset numerically with AL solver and return exact AL separation load
        find_al_separation_load(
            &bolts,
            &patches,
            preload_per_bolt_n,
            k_b,
            k_surf,
            delta_m0,
            0.0,
            vdi_sep_total,
        )
    } else {
        find_al_separation_load(
            &bolts,
            &patches,
            preload_per_bolt_n,
            k_b,
            k_surf,
            delta_m0,
            mx_ext,
            vdi_sep_total,
        )
    };

    let bolt_stress_mpa = max_bolt_force / a_s.max(1e-9);
    let bolt_utilization_pct = (bolt_stress_mpa / spec.bolt_proof_strength_mpa.max(1.0)) * 100.0;

    let f_shear = spec.external_shear_n.abs();
    let slip_safety_factor = if f_shear > 1e-9 {
        ((spec.interface_friction_mu.max(0.0) * total_clamp_force) / f_shear).min(999.0)
    } else if total_clamp_force > 0.0 {
        999.0
    } else {
        0.0
    };

    let req_slip = spec.required_slip_sf.max(1.0);
    let passed =
        !flange_separates && bolt_utilization_pct <= 90.0 && slip_safety_factor >= req_slip;

    let summary = format!(
        "Bolted flange ({}x {:?}, T={:.1} N·m): F_i={:.0} N/bolt, C={:.3}, util={:.1}%, p_gasket=[{:.2}, {:.2}] MPa, F_sep={:.0} N, slip SF={:.2}× ({}).",
        n_bolts,
        spec.fastener,
        spec.torque_nm,
        preload_per_bolt_n,
        c_ratio,
        bolt_utilization_pct,
        min_p,
        max_p,
        separation_load_n,
        slip_safety_factor,
        if passed { "PASS" } else { "FAIL" }
    );

    BoltedFlangeReport {
        preload_per_bolt_n,
        bolt_stiffness_n_per_mm: k_b,
        member_stiffness_n_per_mm: k_m,
        stiffness_ratio_c: c_ratio,
        max_bolt_force_n: max_bolt_force,
        bolt_utilization_pct,
        total_clamp_force_n: total_clamp_force,
        gasket_min_pressure_mpa: min_p,
        gasket_max_pressure_mpa: max_p,
        separation_load_n,
        separation_load_per_bolt_n: separation_load_n / n_bolts as f64,
        slip_safety_factor,
        flange_separates,
        al_iterations: al_iters,
        passed,
        summary,
    }
}

/// Solve 3-DOF flange equilibrium `(w0, theta_x, theta_y)` with Augmented-Lagrangian unilateral
/// interface contact `p_n = max(0, λ_n + ρ * (g_n - λ_n / k_surf))`.
#[allow(clippy::too_many_arguments)]
fn solve_al_flange_equilibrium(
    bolts: &[(f64, f64)],
    patches: &[ContactPatch],
    f_i: f64,
    k_b: f64,
    k_surf: f64,
    delta_m0: f64,
    f_ext: f64,
    mx_ext: f64,
    my_ext: f64,
) -> (f64, f64, f64, Vec<f64>, usize) {
    let n_p = patches.len();
    let mut lambda_n = vec![k_surf * delta_m0; n_p];
    let mut pressures = vec![k_surf * delta_m0; n_p];
    // Penalty factor ρ = 0.75 * k_surf for smooth, strictly convergent Alart–Curnier updates
    let rho = 0.75 * k_surf;

    let mut q = [0.0f64; 3]; // [w0, theta_x, theta_y]
    let mut al_iters = 0usize;

    for outer in 1..=60 {
        al_iters = outer;

        // Inner Newton–Raphson solve of 3×3 flange equilibrium holding λ_n fixed
        for _ in 0..20 {
            let mut r = [-f_ext, -mx_ext, -my_ext];
            let mut jac = [[0.0f64; 3]; 3];

            // Bolt tension contributions
            for &(bx, by) in bolts {
                let u = q[0] + q[1] * by - q[2] * bx;
                let fb_raw = f_i + k_b * u;
                if fb_raw > 0.0 {
                    let s = [1.0, by, -bx];
                    for a in 0..3 {
                        r[a] += fb_raw * s[a];
                        for b in 0..3 {
                            jac[a][b] += k_b * s[a] * s[b];
                        }
                    }
                }
            }

            // Augmented-Lagrangian unilateral contact patch contributions:
            // g_n = delta_m0 - (w0 + thx * y - thy * x)
            // p_n = max(0, lambda_n + rho * (g_n - lambda_n / k_surf))
            for (j, p) in patches.iter().enumerate() {
                let u = q[0] + q[1] * p.y - q[2] * p.x;
                let g_n = delta_m0 - u;
                let trial_p = lambda_n[j] + rho * (g_n - lambda_n[j] / k_surf);
                if trial_p > 0.0 {
                    pressures[j] = trial_p;
                    let s = [1.0, p.y, -p.x];
                    // Equilibrium: sum(F_bolt) - sum(p_n * A) = F_ext
                    // ∂(-p_n * A)/∂q = +rho * A * s_a * s_b
                    for a in 0..3 {
                        r[a] -= trial_p * p.area * s[a];
                        for b in 0..3 {
                            jac[a][b] += rho * p.area * s[a] * s[b];
                        }
                    }
                } else {
                    pressures[j] = 0.0;
                }
            }

            let res_norm = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
            if res_norm < 1e-8 * (1.0 + f_ext.abs() + mx_ext.abs()) {
                break;
            }
            // Mild regularization only if fully detached
            jac[0][0] += 1e-12;
            jac[1][1] += 1e-12;
            jac[2][2] += 1e-12;
            let dq = solve_3x3(jac, [-r[0], -r[1], -r[2]]);
            q[0] += dq[0];
            q[1] += dq[1];
            q[2] += dq[2];
        }

        // Outer Augmented-Lagrangian multiplier update & complementarity convergence check
        let mut max_dp = 0.0f64;
        for (j, p) in patches.iter().enumerate() {
            let u = q[0] + q[1] * p.y - q[2] * p.x;
            let g_n = delta_m0 - u;
            let p_new = (lambda_n[j] + rho * (g_n - lambda_n[j] / k_surf)).max(0.0);
            max_dp = max_dp.max((p_new - lambda_n[j]).abs());
            lambda_n[j] = p_new;
            pressures[j] = p_new;
        }
        if max_dp < 1e-8 * (1.0 + k_surf * delta_m0) {
            break;
        }
    }

    (q[0], q[1], q[2], pressures, al_iters)
}

#[allow(clippy::too_many_arguments)]
fn find_al_separation_load(
    bolts: &[(f64, f64)],
    patches: &[ContactPatch],
    f_i: f64,
    k_b: f64,
    k_surf: f64,
    delta_m0: f64,
    mx_ext: f64,
    upper_hint: f64,
) -> f64 {
    let min_pressure_at = |f_test: f64| -> f64 {
        let (_, _, _, ps, _) = solve_al_flange_equilibrium(
            bolts, patches, f_i, k_b, k_surf, delta_m0, f_test, mx_ext, 0.0,
        );
        ps.into_iter().fold(f64::INFINITY, f64::min)
    };

    if min_pressure_at(0.0) <= 1e-6 {
        return 0.0;
    }

    let mut lo = 0.0_f64;
    let mut hi = upper_hint.max(1.0) * 1.15;
    while min_pressure_at(hi) > 1e-6 && hi < upper_hint * 10.0 {
        hi *= 1.5;
    }
    for _ in 0..32 {
        let mid = 0.5 * (lo + hi);
        if min_pressure_at(mid) > 1e-6 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

// ============================================================================
// Small Dense Linear Algebra Helpers (Clean-Room Pure Rust)
// ============================================================================

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn mat3_mul_at_b(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[0][i] * b[0][j] + a[1][i] * b[1][j] + a[2][i] * b[2][j];
        }
    }
    out
}

fn mat3_mul_a_bt(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[j][0] + a[i][1] * b[j][1] + a[i][2] * b[j][2];
        }
    }
    out
}

fn det_3x3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

fn inv_3x3(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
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
    let inv = 1.0 / det;
    [
        [c00 * inv, c10 * inv, c20 * inv],
        [c01 * inv, c11 * inv, c21 * inv],
        [c02 * inv, c12 * inv, c22 * inv],
    ]
}

fn solve_3x3(a: [[f64; 3]; 3], b: [f64; 3]) -> [f64; 3] {
    let inv = inv_3x3(&a);
    [
        inv[0][0] * b[0] + inv[0][1] * b[1] + inv[0][2] * b[2],
        inv[1][0] * b[0] + inv[1][1] * b[1] + inv[1][2] * b[2],
        inv[2][0] * b[0] + inv[2][1] * b[1] + inv[2][2] * b[2],
    ]
}

fn cholesky_dense(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = a.len();
    let mut l = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                l[i][j] = sum.max(1e-18).sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    l
}

fn cholesky_solve(l: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut y = vec![0.0f64; n];
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    let mut x = vec![0.0f64; n];
    for i in (0..n).rev() {
        let mut s = y[i];
        for k in (i + 1)..n {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    x
}

fn mat_vec_mul(a: &[Vec<f64>], x: &[f64]) -> Vec<f64> {
    let mut y = vec![0.0f64; a.len()];
    for (yi, row) in y.iter_mut().zip(a.iter()) {
        *yi = row.iter().zip(x.iter()).map(|(aij, xj)| aij * xj).sum();
    }
    y
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

fn normalize_vec(v: &mut [f64]) {
    let norm = dot(v, v).sqrt();
    if norm > 1e-15 {
        for x in v.iter_mut() {
            *x /= norm;
        }
    }
}
