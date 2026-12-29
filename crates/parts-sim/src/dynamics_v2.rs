#![forbid(unsafe_code)]

//! Analytic B-Rep Contact Dynamics, Actuators/Drivetrains, Lanczos Modal Vibration,
//! Harmonic PSD, Helmholtz Acoustics & Explicit 14-Orientation Drop-Test Impact (`GIN-5850`).
//!
//! Solvers:
//! 1. Analytic B-rep contact dynamics: bore/shaft rattle, ISO 53 involute gear mesh
//!    (contact ratio, exact backlash, Lewis bending, Hertz flank contact, efficiency),
//!    and Shigley trapezoidal/ACME leadscrew torque & exact self-locking.
//! 2. Actuators & multi-stage drivetrains (`Nema17`, `Bldc2207`, `RcServo20kg`).
//! 3. Hermite beam consistent-mass Lanczos generalized eigenproblem solver (`f1..f10`)
//!    with Cholesky shift-invert + implicit Wilkinson-shifted QR + Klipper Input Shaper
//!    recommendation & `RenderMode::ModalMode` field mapping.
//! 4. Miles' equation harmonic PSD random vibration fatigue & Helmholtz cavity acoustics.
//! 5. Explicit symplectic Velocity-Verlet (`dt = 1e-6 s`) 14-orientation drop-test
//!    impact simulator (6 faces + 8 corners) with boss shear failure check & elastic
//!    rebound energy conservation oracle.

use parts_geom::{PartKind, SceneMesh, StressField, StressZone, Vec3, measure_part_min_wall};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

const GRAVITY_MPS2: f64 = 9.806_65;

/// Exact analytical Euler–Bernoulli clamped-free cantilever eigenvalues `β_n L` (modes 1..10).
pub const CANTILEVER_BETA_L: [f64; 10] = [
    1.875_104_068_711_961,
    4.694_091_132_974_174,
    7.854_757_438_237_613,
    10.995_540_734_875_467,
    14.137_168_391_046_47,
    17.278_759_532_088_237,
    20.420_352_251_041_25,
    23.561_944_901_806_444,
    26.703_537_555_518_3,
    29.845_130_209_102_82,
];

// ============================================================================
// 1. Analytic B-Rep Contact Dynamics (Bore Rattle, Involute Gear, Leadscrew)
// ============================================================================

/// Kinematic play and impact rattle analysis for a cylindrical shaft inside a bore.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoreRattleReport {
    pub radial_clearance_mm: f64,
    pub diametral_clearance_mm: f64,
    pub angular_tilt_play_deg: f64,
    pub impact_velocity_mps: f64,
    pub impact_impulse_ns: f64,
    pub impact_energy_mj: f64,
    pub is_interference: bool,
    pub rattle_detected: bool,
    pub summary: String,
}

/// Analyze cylindrical bore/shaft radial clearance, angular play, and vibration impact rattle.
pub fn analyze_bore_rattle(
    bore_d_mm: f64,
    shaft_d_mm: f64,
    shaft_mass_g: f64,
    accel_g: f64,
) -> BoreRattleReport {
    analyze_bore_rattle_with_length(
        bore_d_mm,
        shaft_d_mm,
        bore_d_mm.max(4.0),
        shaft_mass_g,
        accel_g,
    )
}

/// Bore/shaft rattle analysis with explicit axial engagement length `engagement_len_mm`.
pub fn analyze_bore_rattle_with_length(
    bore_d_mm: f64,
    shaft_d_mm: f64,
    engagement_len_mm: f64,
    shaft_mass_g: f64,
    accel_g: f64,
) -> BoreRattleReport {
    let diff = bore_d_mm - shaft_d_mm;
    let is_interference = diff < 0.0;
    let diametral_clearance_mm = diff.max(0.0);
    let radial_clearance_mm = 0.5 * diametral_clearance_mm;
    let l_eng = engagement_len_mm.max(1.0);
    let angular_tilt_play_deg = (diametral_clearance_mm / l_eng).atan().to_degrees();

    let a_mps2 = accel_g.abs() * GRAVITY_MPS2;
    let gap_m = diametral_clearance_mm * 1e-3;
    let mass_kg = shaft_mass_g.max(0.0) * 1e-3;
    let impact_velocity_mps = (2.0 * a_mps2 * gap_m).sqrt();
    let e_rest = 0.5;
    let impact_impulse_ns = mass_kg * (1.0 + e_rest) * impact_velocity_mps;
    let impact_energy_mj = 0.5 * mass_kg * impact_velocity_mps * impact_velocity_mps * 1e3;
    let rattle_detected = diametral_clearance_mm > 0.05 && accel_g.abs() > 0.1;

    let summary = if is_interference {
        format!(
            "Press/interference fit ({:.3} mm interference; zero rattle play).",
            -diff
        )
    } else {
        format!(
            "Bore Ø{bore_d_mm:.2} / shaft Ø{shaft_d_mm:.2}: radial clearance {radial_clearance_mm:.3} mm, tilt {angular_tilt_play_deg:.2}°, rattle impact {impact_velocity_mps:.3} m/s ({impact_impulse_ns:.4} N·s)."
        )
    };

    BoreRattleReport {
        radial_clearance_mm,
        diametral_clearance_mm,
        angular_tilt_play_deg,
        impact_velocity_mps,
        impact_impulse_ns,
        impact_energy_mj,
        is_interference,
        rattle_detected,
        summary,
    }
}

/// Complete ISO 53 involute spur gear mesh contact, backlash, Lewis bending & Hertz flank report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GearMeshReport {
    pub pitch_d1_mm: f64,
    pub pitch_d2_mm: f64,
    pub base_d1_mm: f64,
    pub base_d2_mm: f64,
    pub nominal_center_dist_mm: f64,
    pub operating_pressure_angle_deg: f64,
    pub contact_ratio: f64,
    pub backlash_mm: f64,
    pub tangential_load_n: f64,
    pub lewis_bending_stress_mpa: f64,
    pub hertz_contact_stress_mpa: f64,
    pub mesh_efficiency_pct: f64,
    pub continuous_mesh: bool,
    pub summary: String,
}

/// Analyze an ISO 53 full-depth involute spur gear pair (`z1` driving `z2`).
#[allow(clippy::too_many_arguments)]
pub fn analyze_involute_gear_mesh(
    module_mm: f64,
    z1: u32,
    z2: u32,
    face_width_mm: f64,
    pressure_angle_deg: f64,
    center_dist_error_mm: f64,
    torque_nm: f64,
    e_mpa: f64,
    nu: f64,
) -> GearMeshReport {
    let m = module_mm.max(0.2);
    let n1 = z1.max(8) as f64;
    let n2 = z2.max(8) as f64;
    let b = face_width_mm.max(0.5);
    let alpha = pressure_angle_deg.clamp(14.5, 28.0).to_radians();
    let cos_a = alpha.cos();

    let pitch_d1_mm = m * n1;
    let pitch_d2_mm = m * n2;
    let r1 = 0.5 * pitch_d1_mm;
    let r2 = 0.5 * pitch_d2_mm;
    let base_d1_mm = pitch_d1_mm * cos_a;
    let base_d2_mm = pitch_d2_mm * cos_a;
    let rb1 = 0.5 * base_d1_mm;
    let rb2 = 0.5 * base_d2_mm;

    let nominal_center_dist_mm = 0.5 * m * (n1 + n2);
    let c_actual = (nominal_center_dist_mm + center_dist_error_mm).max(rb1 + rb2 + 0.05 * m);
    let cos_aw = ((nominal_center_dist_mm / c_actual) * cos_a).clamp(0.1, 0.9999);
    let alpha_w = cos_aw.acos();
    let operating_pressure_angle_deg = alpha_w.to_degrees();

    let ra1 = r1 + m;
    let ra2 = r2 + m;
    let path_of_contact = ((ra1 * ra1 - rb1 * rb1).max(0.0).sqrt()
        + (ra2 * ra2 - rb2 * rb2).max(0.0).sqrt()
        - c_actual * alpha_w.sin())
    .max(0.0);
    let base_pitch = PI * m * cos_a;
    let contact_ratio = path_of_contact / base_pitch;

    // Exact linearized circumferential backlash `j_t = 2 ΔC tan(α)`
    let backlash_mm = 2.0 * center_dist_error_mm.max(0.0) * alpha.tan();

    // Transmitted tangential force at pinion pitch radius (N)
    let tangential_load_n = (torque_nm.abs() * 1000.0) / r1;

    // Lewis bending form factor Y(z) for 20° full-depth involute teeth
    let y1 = (0.484 - 2.87 / n1).max(0.18);
    let y2 = (0.484 - 2.87 / n2).max(0.18);
    let y_crit = y1.min(y2);
    let lewis_bending_stress_mpa = tangential_load_n / (b * m * y_crit);

    // Hertzian line-contact tooth flank stress at pitch point (MPa)
    let rho1 = (r1 * alpha_w.sin()).max(1e-3);
    let rho2 = (r2 * alpha_w.sin()).max(1e-3);
    let rho_eq = (rho1 * rho2) / (rho1 + rho2);
    let fn_n = tangential_load_n / cos_aw;
    let e_star = e_mpa.max(10.0) / (2.0 * (1.0 - nu.clamp(0.0, 0.48).powi(2)));
    let hertz_contact_stress_mpa = ((fn_n / (PI * b * rho_eq)) * e_star).sqrt();

    // Sliding spur-gear mesh efficiency (Merritt approximation; steel μ≈0.06, polymer μ≈0.10)
    let mu_tooth = if e_mpa > 20_000.0 { 0.06 } else { 0.10 };
    let loss_frac = mu_tooth * PI * (1.0 / n1 + 1.0 / n2) * 0.5 * contact_ratio.max(1.0);
    let mesh_efficiency_pct = ((1.0 - loss_frac) * 100.0).clamp(50.0, 99.9);
    let continuous_mesh = contact_ratio >= 1.2;

    let summary = format!(
        "Involute mesh m={m:.2} {z1}T:{z2}T (b={b:.1} mm): ε_α={contact_ratio:.2}, backlash={backlash_mm:.3} mm, σ_b={lewis_bending_stress_mpa:.1} MPa, σ_H={hertz_contact_stress_mpa:.1} MPa, η={mesh_efficiency_pct:.1}%."
    );

    GearMeshReport {
        pitch_d1_mm,
        pitch_d2_mm,
        base_d1_mm,
        base_d2_mm,
        nominal_center_dist_mm,
        operating_pressure_angle_deg,
        contact_ratio,
        backlash_mm,
        tangential_load_n,
        lewis_bending_stress_mpa,
        hertz_contact_stress_mpa,
        mesh_efficiency_pct,
        continuous_mesh,
        summary,
    }
}

/// Shigley power-screw / leadscrew torque, efficiency, and exact self-locking report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LeadscrewReport {
    pub lead_angle_deg: f64,
    pub raising_torque_nmm: f64,
    pub lowering_torque_nmm: f64,
    pub efficiency_pct: f64,
    pub is_self_locking: bool,
    pub summary: String,
}

/// Analyze a trapezoidal/ACME/square leadscrew for raising/lowering torque, efficiency,
/// and exact self-locking (`μ > tan(λ) * cos(α / 2)`).
pub fn analyze_leadscrew(
    pitch_d_mm: f64,
    lead_mm: f64,
    friction_mu: f64,
    axial_load_n: f64,
    thread_angle_deg: f64,
) -> LeadscrewReport {
    let dm = pitch_d_mm.max(1.0);
    let lead = lead_mm.max(0.1);
    let mu = friction_mu.max(0.0);
    let f = axial_load_n.abs();
    let half_alpha = (0.5 * thread_angle_deg.clamp(0.0, 70.0)).to_radians();
    let cos_half = half_alpha.cos().max(0.2);

    let tan_lam = lead / (PI * dm);
    let lead_angle_deg = tan_lam.atan().to_degrees();
    let mu_sec = mu / cos_half;

    let denom_raise = (1.0 - mu_sec * tan_lam).max(1e-6);
    let raising_torque_nmm = 0.5 * f * dm * (tan_lam + mu_sec) / denom_raise;
    let lowering_torque_nmm = 0.5 * f * dm * (mu_sec - tan_lam) / (1.0 + mu_sec * tan_lam);

    let is_self_locking = mu > tan_lam * cos_half;
    let efficiency_pct = if raising_torque_nmm > 1e-12 {
        let t_ideal = 0.5 * f * dm * tan_lam;
        (100.0 * t_ideal / raising_torque_nmm).clamp(0.0, 100.0)
    } else if mu <= 1e-12 {
        100.0
    } else {
        0.0
    };

    let summary = format!(
        "Leadscrew d_m={dm:.1} mm, lead={lead:.1} mm (λ={lead_angle_deg:.2}°, μ={mu:.2}): T_raise={raising_torque_nmm:.1} N·mm, T_lower={lowering_torque_nmm:.1} N·mm, η={efficiency_pct:.1}%, {}.",
        if is_self_locking {
            "SELF-LOCKING"
        } else {
            "BACK-DRIVABLE"
        }
    );

    LeadscrewReport {
        lead_angle_deg,
        raising_torque_nmm,
        lowering_torque_nmm,
        efficiency_pct,
        is_self_locking,
        summary,
    }
}

// ============================================================================
// 2. Actuators, Springs & Multi-Stage Drivetrains
// ============================================================================

/// Standard mechatronic actuator presets with torque-speed envelopes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ActuatorKind {
    /// NEMA 17 bipolar stepper (`0.45 N·m` holding torque, `600 rpm` pull-out ceiling).
    Nema17,
    /// Brushless outrunner 2207 (`0.35 N·m` peak, `15000 rpm`).
    Bldc2207,
    /// 20 kg·cm hobby RC servo (`1.96 N·m` stall torque, `60 rpm` no-load speed).
    RcServo20kg,
    Custom {
        name: String,
        stall_torque_nm: f64,
        max_rpm: f64,
    },
}

impl ActuatorKind {
    pub fn name(&self) -> &str {
        match self {
            Self::Nema17 => "NEMA 17 Stepper",
            Self::Bldc2207 => "BLDC 2207 Outrunner",
            Self::RcServo20kg => "20 kg·cm RC Servo",
            Self::Custom { name, .. } => name.as_str(),
        }
    }

    /// Available continuous/pull-out motor torque (N·m) at `motor_rpm`.
    pub fn torque_at_rpm_nm(&self, motor_rpm: f64) -> f64 {
        let rpm = motor_rpm.max(0.0);
        match self {
            Self::Nema17 => {
                if rpm >= 600.0 {
                    0.0
                } else {
                    // Realistic NEMA 17 pull-out curve: 0.45 N·m holding, rolls off smoothly to 0 at 600 rpm
                    let frac = rpm / 600.0;
                    0.45 * (1.0 - frac).powf(0.85) / (1.0 + 1.4 * frac * frac)
                }
            }
            Self::Bldc2207 => {
                if rpm >= 15_000.0 {
                    0.0
                } else {
                    0.35 * (1.0 - rpm / 15_000.0)
                }
            }
            Self::RcServo20kg => {
                if rpm >= 60.0 {
                    0.0
                } else {
                    1.96 * (1.0 - rpm / 60.0)
                }
            }
            Self::Custom {
                stall_torque_nm,
                max_rpm,
                ..
            } => {
                let m = max_rpm.max(1.0);
                if rpm >= m {
                    0.0
                } else {
                    stall_torque_nm.max(0.0) * (1.0 - rpm / m)
                }
            }
        }
    }
}

/// Multi-stage geared actuator & gravity-arm drivetrain specification.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrivetrainSpec {
    pub actuator: ActuatorKind,
    /// Reduction ratio per stage (e.g. `[3.0, 2.5]` for 7.5:1 overall reduction).
    pub gear_stages: Vec<f64>,
    pub stage_efficiency: f64,
    pub operating_output_rpm: f64,
    pub arm_length_mm: f64,
    pub payload_mass_kg: f64,
    pub external_torque_nm: f64,
    /// Counterbalance / assist spring torque reducing required actuator effort (N·m).
    pub spring_assist_torque_nm: f64,
    pub required_sf: f64,
}

/// Drivetrain sizing, torque margin, and output power report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrivetrainReport {
    pub total_gear_ratio: f64,
    pub overall_efficiency: f64,
    pub motor_rpm: f64,
    pub motor_available_torque_nm: f64,
    pub output_available_torque_nm: f64,
    pub gravity_torque_nm: f64,
    pub required_output_torque_nm: f64,
    pub torque_safety_factor: f64,
    pub output_power_w: f64,
    pub passed: bool,
    pub summary: String,
}

/// Evaluate actuator + multi-stage gearbox + spring assist torque safety factor against gravity/load.
pub fn analyze_drivetrain(spec: &DrivetrainSpec) -> DrivetrainReport {
    let stage_eff = spec.stage_efficiency.clamp(0.4, 1.0);
    let total_gear_ratio: f64 = spec
        .gear_stages
        .iter()
        .copied()
        .map(|r| r.max(0.05))
        .product::<f64>()
        .max(0.05);
    let overall_efficiency = stage_eff.powi(spec.gear_stages.len() as i32);

    let motor_rpm = spec.operating_output_rpm.max(0.0) * total_gear_ratio;
    let motor_available_torque_nm = spec.actuator.torque_at_rpm_nm(motor_rpm);
    let output_available_torque_nm =
        motor_available_torque_nm * total_gear_ratio * overall_efficiency;

    let gravity_torque_nm =
        spec.payload_mass_kg.max(0.0) * GRAVITY_MPS2 * (spec.arm_length_mm.max(0.0) * 1e-3);
    let required_output_torque_nm = (gravity_torque_nm + spec.external_torque_nm.max(0.0)
        - spec.spring_assist_torque_nm.max(0.0))
    .max(1e-6);

    let torque_safety_factor = output_available_torque_nm / required_output_torque_nm;
    let omega_out = spec.operating_output_rpm.max(0.0) * 2.0 * PI / 60.0;
    let output_power_w = output_available_torque_nm * omega_out;
    let passed = torque_safety_factor >= spec.required_sf.max(1.0);

    let summary = format!(
        "{} ({total_gear_ratio:.2}:1, η={:.0}%, {motor_rpm:.0} rpm): avail {output_available_torque_nm:.2} N·m vs req {required_output_torque_nm:.2} N·m (SF {torque_safety_factor:.2}×, {}).",
        spec.actuator.name(),
        overall_efficiency * 100.0,
        if passed { "PASS" } else { "FAIL" }
    );

    DrivetrainReport {
        total_gear_ratio,
        overall_efficiency,
        motor_rpm,
        motor_available_torque_nm,
        output_available_torque_nm,
        gravity_torque_nm,
        required_output_torque_nm,
        torque_safety_factor,
        output_power_w,
        passed,
        summary,
    }
}

// ============================================================================
// 3. Lanczos Modal Vibration (`f1..f10`) + Klipper Input Shaper
// ============================================================================

/// Recommended Klipper Input Shaper profile based on fundamental structural resonance `f1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum KlipperShaper {
    /// Zero Vibration (high resonance `>= 80 Hz`, minimal corner rounding).
    Zv,
    /// Modified Zero Vibration (`45..80 Hz`, robust against ±10% frequency shift).
    Mzv,
    /// Extra Insensitive (`< 45 Hz`, wide damping notch for compliant frames).
    Ei,
}

impl KlipperShaper {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Zv => "ZV",
            Self::Mzv => "MZV",
            Self::Ei => "EI",
        }
    }
}

/// Cantilever beam specification for Lanczos modal eigenvalue extraction (`f1..f10`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CantileverModalSpec {
    pub length_mm: f64,
    pub width_mm: f64,
    pub height_mm: f64,
    pub e_mpa: f64,
    pub density_g_cm3: f64,
    pub num_modes: usize,
    pub min_required_hz: f64,
}

impl Default for CantileverModalSpec {
    fn default() -> Self {
        Self {
            length_mm: 120.0,
            width_mm: 16.0,
            height_mm: 8.0,
            e_mpa: 69_000.0,
            density_g_cm3: 2.70,
            num_modes: 10,
            min_required_hz: 180.0,
        }
    }
}

/// Modal vibration & Klipper Input Shaper analysis report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalVibrationReport {
    /// Natural frequencies `f_1 .. f_k` (Hz), sorted ascending.
    pub frequencies_hz: Vec<f64>,
    /// Fundamental mode shape transverse amplitudes along the beam (normalized to `[-1, 1]`).
    pub mode1_shape: Vec<f64>,
    pub fundamental_hz: f64,
    pub min_required_hz: f64,
    pub klipper_shaper: KlipperShaper,
    pub klipper_shaper_freq_hz: f64,
    pub klipper_max_accel_mm_s2: f64,
    /// Normalized per-vertex mode field (`0..1` centered on `0.5` nodal line) for `RenderMode::ModalMode`.
    pub mode_field: StressField,
    pub passed: bool,
    pub summary: String,
}

/// Exact analytical clamped-free Euler–Bernoulli cantilever natural frequencies `f_1..f_k` (Hz):
///
/// `f_n = (β_n L)^2 / (2π L^2) * sqrt(E I / (ρ A))`.
pub fn analytical_cantilever_modes_hz(spec: &CantileverModalSpec, count: usize) -> Vec<f64> {
    let l = (spec.length_mm * 1e-3).max(1e-5);
    let b = (spec.width_mm * 1e-3).max(1e-5);
    let h = (spec.height_mm * 1e-3).max(1e-5);
    let e_pa = spec.e_mpa.max(1.0) * 1e6;
    let rho_kg_m3 = spec.density_g_cm3.max(1e-4) * 1e3;

    let i_m4 = b * h * h * h / 12.0;
    let a_m2 = b * h;
    let base = (e_pa * i_m4 / (rho_kg_m3 * a_m2)).sqrt() / (2.0 * PI * l * l);

    let k = count.min(CANTILEVER_BETA_L.len());
    (0..k)
        .map(|idx| CANTILEVER_BETA_L[idx] * CANTILEVER_BETA_L[idx] * base)
        .collect()
}

/// Dense lower-triangular Cholesky factorization `A = L L^T` for small/medium SPD matrices.
fn cholesky_dense(a: &[f64], n: usize) -> Vec<f64> {
    let mut l = vec![0.0_f64; n * n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = a[i * n + j];
            for k in 0..j {
                sum -= l[i * n + k] * l[j * n + k];
            }
            if i == j {
                l[i * n + i] = sum.max(1e-30).sqrt();
            } else {
                l[i * n + j] = sum / l[j * n + j];
            }
        }
    }
    l
}

fn solve_lower(l: &[f64], n: usize, rhs: &[f64]) -> Vec<f64> {
    let mut y = vec![0.0_f64; n];
    for i in 0..n {
        let mut sum = rhs[i];
        for j in 0..i {
            sum -= l[i * n + j] * y[j];
        }
        y[i] = sum / l[i * n + i];
    }
    y
}

fn solve_upper_transpose(l: &[f64], n: usize, rhs: &[f64]) -> Vec<f64> {
    let mut x = rhs.to_vec();
    for i in (0..n).rev() {
        let mut sum = x[i];
        for k in (i + 1)..n {
            sum -= l[k * n + i] * x[k];
        }
        x[i] = sum / l[i * n + i];
    }
    x
}

/// Implicit Wilkinson-shifted symmetric tridiagonal QR (`tql2`) returning `(eigenvalues, eigenvectors_col_major)`.
fn symmetric_tridiagonal_qr(mut d: Vec<f64>, off_diag: &[f64]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = d.len();
    if n == 0 {
        return (Vec::new(), Vec::new());
    }
    let mut e = vec![0.0_f64; n];
    for (i, &val) in off_diag.iter().take(n.saturating_sub(1)).enumerate() {
        e[i] = val;
    }
    // `z[row][col]` initialized to identity
    let mut z = vec![vec![0.0_f64; n]; n];
    for (i, row) in z.iter_mut().enumerate() {
        row[i] = 1.0;
    }

    for l in 0..n {
        let mut iter = 0usize;
        loop {
            // Find small subdiagonal element
            let mut m = l;
            while m + 1 < n {
                let dd = d[m].abs() + d[m + 1].abs();
                if e[m].abs() <= 1e-14 * dd {
                    break;
                }
                m += 1;
            }
            if m == l || iter >= 80 {
                break;
            }
            iter += 1;

            // Wilkinson shift
            let mut g = (d[l + 1] - d[l]) / (2.0 * e[l]);
            let mut r = g.hypot(1.0);
            g = d[m] - d[l] + e[l] / (g + r.copysign(g));

            let mut s = 1.0_f64;
            let mut c = 1.0_f64;
            let mut p = 0.0_f64;

            for i in (l..m).rev() {
                let f = s * e[i];
                let b = c * e[i];
                r = f.hypot(g);
                e[i + 1] = r;
                if r.abs() < 1e-30 {
                    d[i + 1] -= p;
                    e[m] = 0.0;
                    break;
                }
                s = f / r;
                c = g / r;
                g = d[i + 1] - p;
                r = (d[i] - g) * s + 2.0 * c * b;
                p = s * r;
                d[i + 1] = g + p;
                g = c * r - b;

                for z_row in &mut z {
                    let t = z_row[i + 1];
                    z_row[i + 1] = s * z_row[i] + c * t;
                    z_row[i] = c * z_row[i] - s * t;
                }
            }
            d[l] -= p;
            e[l] = g;
            e[m] = 0.0;
        }
    }

    // Extract eigenvectors as columns
    let mut evecs = vec![vec![0.0_f64; n]; n];
    for (col, vec_col) in evecs.iter_mut().enumerate() {
        for (row, z_row) in z.iter().enumerate() {
            vec_col[row] = z_row[col];
        }
    }
    (d, evecs)
}

/// Lanczos tridiagonalization with two-pass Modified Gram–Schmidt full reorthogonalization
/// for symmetric operator `B(v) -> out`, returning top eigenvalues (descending) & eigenvectors.
fn lanczos_top_eigenpairs<F>(n: usize, steps: usize, mut apply_b: F) -> Vec<(f64, Vec<f64>)>
where
    F: FnMut(&[f64], &mut [f64]),
{
    let m = steps.clamp(1, n);
    let mut q_basis: Vec<Vec<f64>> = Vec::with_capacity(m);
    let mut alpha = Vec::with_capacity(m);
    let mut beta = Vec::with_capacity(m);

    // Deterministic non-symmetric seed vector exciting all symmetric & antisymmetric modes
    let mut q0 = vec![0.0_f64; n];
    for (i, qi) in q0.iter_mut().enumerate() {
        *qi = 1.0 + 0.37 * ((i as f64 * 1.317_29).sin()) + 0.13 * (i as f64 / n as f64);
    }
    let norm0 = q0.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-30);
    for qi in &mut q0 {
        *qi /= norm0;
    }

    let mut w = vec![0.0_f64; n];
    q_basis.push(q0);

    for j in 0..m {
        apply_b(&q_basis[j], &mut w);
        if j > 0 {
            let b_prev = beta[j - 1];
            let q_prev = &q_basis[j - 1];
            for i in 0..n {
                w[i] -= b_prev * q_prev[i];
            }
        }

        let a_j: f64 = q_basis[j].iter().zip(w.iter()).map(|(a, b)| a * b).sum();
        alpha.push(a_j);
        for i in 0..n {
            w[i] -= a_j * q_basis[j][i];
        }

        // Two-pass Modified Gram–Schmidt full reorthogonalization against all Krylov basis vectors
        for _ in 0..2 {
            for qk in &q_basis {
                let proj: f64 = qk.iter().zip(w.iter()).map(|(a, b)| a * b).sum();
                for i in 0..n {
                    w[i] -= proj * qk[i];
                }
            }
        }

        let b_j = w.iter().map(|v| v * v).sum::<f64>().sqrt();
        if j + 1 < m {
            if b_j < 1e-13 {
                break;
            }
            beta.push(b_j);
            let q_next: Vec<f64> = w.iter().map(|v| v / b_j).collect();
            q_basis.push(q_next);
        }
    }

    let k_eff = alpha.len();
    let (ritz_vals, ritz_vecs) = symmetric_tridiagonal_qr(alpha, &beta);

    let mut pairs: Vec<(f64, Vec<f64>)> = Vec::with_capacity(k_eff);
    for (idx, &lam) in ritz_vals.iter().enumerate() {
        let s = &ritz_vecs[idx];
        let mut v = vec![0.0_f64; n];
        for (j, &sj) in s.iter().enumerate() {
            let qj = &q_basis[j];
            for i in 0..n {
                v[i] += sj * qj[i];
            }
        }
        pairs.push((lam, v));
    }

    // Largest μ = 1 / ω^2 corresponds to lowest natural frequency ω
    pairs.sort_by(|a, b| b.0.total_cmp(&a.0));
    pairs
}

/// Recommend Klipper Input Shaper profile & safe max acceleration from fundamental frequency `f1`.
fn recommend_klipper_shaper(f1_hz: f64) -> (KlipperShaper, f64, f64) {
    let f = f1_hz.max(5.0);
    if f >= 80.0 {
        (KlipperShaper::Zv, f, (2.9 * f * f).min(25_000.0))
    } else if f >= 45.0 {
        (KlipperShaper::Mzv, f, (1.47 * f * f).min(15_000.0))
    } else {
        (KlipperShaper::Ei, f, (0.94 * f * f).min(8_000.0))
    }
}

/// Solve the clamped-free cantilever generalized eigenproblem `K φ = ω^2 M φ` using
/// 24-element Hermite beam consistent mass/stiffness matrices + Cholesky shift-invert +
/// Lanczos tridiagonalization + Wilkinson QR, returning `f_1 .. f_k` (up to `f_10`).
pub fn solve_cantilever_modal(spec: &CantileverModalSpec) -> ModalVibrationReport {
    solve_cantilever_modal_impl(spec, None)
}

fn solve_cantilever_modal_impl(
    spec: &CantileverModalSpec,
    mesh: Option<&SceneMesh>,
) -> ModalVibrationReport {
    let n_elem = 24usize;
    let n_free = 2 * n_elem;
    let num_modes = spec.num_modes.clamp(1, 10);

    // Consistent SI units (m, N, kg) -> ω directly in rad/s
    let l_m = (spec.length_mm * 1e-3).max(1e-4);
    let b_m = (spec.width_mm * 1e-3).max(1e-4);
    let h_m = (spec.height_mm * 1e-3).max(1e-4);
    let e_pa = spec.e_mpa.max(1.0) * 1e6;
    let rho_kg_m3 = spec.density_g_cm3.max(1e-4) * 1e3;

    let ei = e_pa * (b_m * h_m * h_m * h_m / 12.0);
    let rho_a = rho_kg_m3 * (b_m * h_m);
    let le = l_m / n_elem as f64;

    let kc = ei / (le * le * le);
    let ke = [
        [12.0 * kc, 6.0 * le * kc, -12.0 * kc, 6.0 * le * kc],
        [
            6.0 * le * kc,
            4.0 * le * le * kc,
            -6.0 * le * kc,
            2.0 * le * le * kc,
        ],
        [-12.0 * kc, -6.0 * le * kc, 12.0 * kc, -6.0 * le * kc],
        [
            6.0 * le * kc,
            2.0 * le * le * kc,
            -6.0 * le * kc,
            4.0 * le * le * kc,
        ],
    ];

    let mc = rho_a * le / 420.0;
    let me = [
        [156.0 * mc, 22.0 * le * mc, 54.0 * mc, -13.0 * le * mc],
        [
            22.0 * le * mc,
            4.0 * le * le * mc,
            13.0 * le * mc,
            -3.0 * le * le * mc,
        ],
        [54.0 * mc, 13.0 * le * mc, 156.0 * mc, -22.0 * le * mc],
        [
            -13.0 * le * mc,
            -3.0 * le * le * mc,
            -22.0 * le * mc,
            4.0 * le * le * mc,
        ],
    ];

    let mut k_mat = vec![0.0_f64; n_free * n_free];
    let mut m_mat = vec![0.0_f64; n_free * n_free];

    for e in 0..n_elem {
        let dofs: [Option<usize>; 4] = if e == 0 {
            [None, None, Some(0), Some(1)]
        } else {
            let i0 = 2 * (e - 1);
            [Some(i0), Some(i0 + 1), Some(i0 + 2), Some(i0 + 3)]
        };
        for a in 0..4 {
            let Some(ga) = dofs[a] else { continue };
            for b in 0..4 {
                let Some(gb) = dofs[b] else { continue };
                k_mat[ga * n_free + gb] += ke[a][b];
                m_mat[ga * n_free + gb] += me[a][b];
            }
        }
    }

    // Cholesky shift-invert: K = L_K L_K^T -> symmetric B = L_K^{-1} M L_K^{-T}, μ = 1 / ω^2
    let l_k = cholesky_dense(&k_mat, n_free);

    let lanczos_steps = (num_modes * 3 + 8).min(n_free);
    let eigenpairs = lanczos_top_eigenpairs(n_free, lanczos_steps, |v, out| {
        let u = solve_upper_transpose(&l_k, n_free, v);
        let mut mu = vec![0.0_f64; n_free];
        for (r, mu_r) in mu.iter_mut().enumerate().take(n_free) {
            let mut acc = 0.0;
            let row = r * n_free;
            for c in 0..n_free {
                acc += m_mat[row + c] * u[c];
            }
            *mu_r = acc;
        }
        let res = solve_lower(&l_k, n_free, &mu);
        out.copy_from_slice(&res);
    });

    let mut frequencies_hz = Vec::with_capacity(num_modes);
    for &(mu, _) in eigenpairs.iter().take(num_modes) {
        if mu > 1e-30 {
            let omega = 1.0 / mu.sqrt();
            frequencies_hz.push(omega / (2.0 * PI));
        }
    }

    // Extract normalized fundamental mode shape w(x) at nodes 0..=n_elem
    let mut mode1_shape = vec![0.0_f64; n_elem + 1];
    if let Some((_, y1)) = eigenpairs.first() {
        let phi1 = solve_upper_transpose(&l_k, n_free, y1);
        let mut max_abs = 0.0_f64;
        for e in 0..n_elem {
            let w_val = phi1[2 * e];
            mode1_shape[e + 1] = w_val;
            if w_val.abs() > max_abs {
                max_abs = w_val.abs();
            }
        }
        if max_abs > 1e-15 {
            let sign = if mode1_shape[n_elem] < 0.0 { -1.0 } else { 1.0 };
            for val in &mut mode1_shape {
                *val = sign * (*val) / max_abs;
            }
        }
    }

    let fundamental_hz = frequencies_hz.first().copied().unwrap_or(0.0);
    let (klipper_shaper, klipper_shaper_freq_hz, klipper_max_accel_mm_s2) =
        recommend_klipper_shaper(fundamental_hz);
    let passed = fundamental_hz >= spec.min_required_hz;

    // Build StressField mapped 0..1 around 0.5 nodal line for RenderMode::ModalMode
    let mode_field = if let Some(m) = mesh {
        let bmin = m.bounds.min;
        let bsize = m.bounds.size();
        // Identify longest principal span axis for cantilever mapping
        let axis = if bsize.x >= bsize.y && bsize.x >= bsize.z {
            0
        } else if bsize.y >= bsize.z {
            1
        } else {
            2
        };
        let min_c = [bmin.x, bmin.y, bmin.z][axis];
        let span = [bsize.x, bsize.y, bsize.z][axis].max(1e-3);
        let mut vals = Vec::with_capacity(m.vertices.len());
        for v in &m.vertices {
            let s = ((v.pos[axis] - min_c) / span).clamp(0.0, 1.0) as f64;
            let pos = s * n_elem as f64;
            let i0 = (pos.floor() as usize).min(n_elem - 1);
            let frac = pos - i0 as f64;
            let amp = mode1_shape[i0] * (1.0 - frac) + mode1_shape[i0 + 1] * frac;
            vals.push((0.5 + 0.5 * amp).clamp(0.0, 1.0) as f32);
        }
        StressField {
            vertex_stress_01: vals,
            peak_mpa: fundamental_hz as f32,
            zones: vec![StressZone {
                center: m.bounds.max,
                radius_mm: span * 0.2,
                stress_mpa: fundamental_hz as f32,
                z_tension_ratio: 0.0,
                face_path: Some("modal.antinode".to_string()),
            }],
        }
    } else {
        let vals: Vec<f32> = mode1_shape
            .iter()
            .map(|&a| (0.5 + 0.5 * a).clamp(0.0, 1.0) as f32)
            .collect();
        StressField {
            vertex_stress_01: vals,
            peak_mpa: fundamental_hz as f32,
            zones: vec![StressZone {
                center: Vec3::new(spec.length_mm as f32, 0.0, 0.0),
                radius_mm: (spec.length_mm * 0.15) as f32,
                stress_mpa: fundamental_hz as f32,
                z_tension_ratio: 0.0,
                face_path: Some("modal.tip_antinode".to_string()),
            }],
        }
    };

    let summary = format!(
        "Lanczos modal ({} modes): f1={fundamental_hz:.1} Hz (req >= {:.0} Hz, {}), Klipper {} @ {klipper_shaper_freq_hz:.1} Hz (max accel {klipper_max_accel_mm_s2:.0} mm/s²).",
        frequencies_hz.len(),
        spec.min_required_hz,
        if passed { "PASS" } else { "FAIL" },
        klipper_shaper.as_str()
    );

    ModalVibrationReport {
        frequencies_hz,
        mode1_shape,
        fundamental_hz,
        min_required_hz: spec.min_required_hz,
        klipper_shaper,
        klipper_shaper_freq_hz,
        klipper_max_accel_mm_s2,
        mode_field,
        passed,
        summary,
    }
}

/// Extract structural dimensions from a `SceneMesh`, compute its Lanczos modal spectrum
/// `f1..f10`, recommend a Klipper Input Shaper, and map mode 1 onto `mesh.vertices`.
pub fn solve_mesh_modal_vibration(
    mesh: &SceneMesh,
    e_mpa: f64,
    density_g_cm3: f64,
    min_required_hz: f64,
) -> ModalVibrationReport {
    let size = mesh.bounds.size();
    let mut dims = [size.x as f64, size.y as f64, size.z as f64];
    dims.sort_by(|a, b| a.total_cmp(b));
    let length_mm = dims[2].max(10.0);
    let width_mm = dims[1].max(4.0);

    // Use BVH minimum wall thickness when present for thin-walled parts, capped by bounding thickness
    let mut bvh_wall = f64::INFINITY;
    for p in &mesh.parts {
        if matches!(p.kind, PartKind::Printed)
            && let Some((w, _)) = measure_part_min_wall(mesh, p.part_id)
        {
            bvh_wall = bvh_wall.min(w as f64);
        }
    }
    let height_mm = if bvh_wall.is_finite() {
        dims[0].min(bvh_wall.max(dims[0] * 0.45)).max(1.2)
    } else {
        dims[0].max(1.2)
    };

    let spec = CantileverModalSpec {
        length_mm,
        width_mm,
        height_mm,
        e_mpa,
        density_g_cm3,
        num_modes: 10,
        min_required_hz,
    };
    solve_cantilever_modal_impl(&spec, Some(mesh))
}

// ============================================================================
// 4. Harmonic PSD Random Vibration (Miles' Equation) & Helmholtz Acoustics
// ============================================================================

/// Random vibration PSD fatigue check specification (Miles' equation).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PsdVibrationSpec {
    pub natural_freq_hz: f64,
    /// Viscous damping ratio `ζ` (e.g. `0.05` -> `Q = 10`).
    pub damping_ratio: f64,
    /// Power Spectral Density at `f_n` in `G² / Hz`.
    pub psd_g2_per_hz: f64,
    pub f_min_hz: f64,
    pub f_max_hz: f64,
    pub max_allowable_g_rms: f64,
    pub mass_g: f64,
    pub moment_arm_mm: f64,
    pub section_modulus_mm3: f64,
    pub endurance_limit_mpa: f64,
}

/// Miles' equation random vibration response & 3-sigma fatigue report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PsdVibrationReport {
    pub q_factor: f64,
    pub g_rms: f64,
    pub g_3sigma: f64,
    pub resonance_in_band: bool,
    pub inertial_load_3sigma_n: f64,
    pub stress_3sigma_mpa: f64,
    pub fatigue_sf: f64,
    pub passed: bool,
    pub summary: String,
}

/// Evaluate random vibration RMS acceleration via Miles' equation `g_rms = sqrt((π/2) f_n Q PSD)`
/// and Steinberg 3-sigma bending fatigue safety factor.
pub fn analyze_psd_vibration(spec: &PsdVibrationSpec) -> PsdVibrationReport {
    let fn_hz = spec.natural_freq_hz.max(0.1);
    let zeta = spec.damping_ratio.clamp(0.002, 0.5);
    let q_factor = 1.0 / (2.0 * zeta);
    let psd = spec.psd_g2_per_hz.max(0.0);

    let g_rms = ((0.5 * PI) * fn_hz * q_factor * psd).sqrt();
    let g_3sigma = 3.0 * g_rms;
    let resonance_in_band = fn_hz >= spec.f_min_hz && fn_hz <= spec.f_max_hz;

    let mass_kg = spec.mass_g.max(0.0) * 1e-3;
    let inertial_load_3sigma_n = mass_kg * g_3sigma * GRAVITY_MPS2;
    let stress_3sigma_mpa =
        (inertial_load_3sigma_n * spec.moment_arm_mm.max(0.0)) / spec.section_modulus_mm3.max(1e-3);
    let fatigue_sf = if stress_3sigma_mpa > 1e-9 {
        spec.endurance_limit_mpa.max(0.1) / stress_3sigma_mpa
    } else {
        99.9
    };
    let passed = g_rms <= spec.max_allowable_g_rms && fatigue_sf >= 1.5;

    let summary = format!(
        "Miles PSD (f_n={fn_hz:.1} Hz, Q={q_factor:.1}, PSD={psd:.4} G²/Hz): g_rms={g_rms:.2} G (3σ={g_3sigma:.2} G), σ_3σ={stress_3sigma_mpa:.1} MPa (SF {fatigue_sf:.2}×, {}).",
        if passed { "PASS" } else { "FAIL" }
    );

    PsdVibrationReport {
        q_factor,
        g_rms,
        g_3sigma,
        resonance_in_band,
        inertial_load_3sigma_n,
        stress_3sigma_mpa,
        fatigue_sf,
        passed,
        summary,
    }
}

/// Helmholtz acoustic cavity + bass-reflex / muffler port specification.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HelmholtzSpec {
    pub cavity_volume_cm3: f64,
    pub port_diameter_mm: f64,
    pub port_length_mm: f64,
    /// Speed of sound in air (m/s), default `343.0`.
    pub speed_of_sound_mps: f64,
    pub target_freq_hz: Option<f64>,
}

impl Default for HelmholtzSpec {
    fn default() -> Self {
        Self {
            cavity_volume_cm3: 250.0,
            port_diameter_mm: 20.0,
            port_length_mm: 40.0,
            speed_of_sound_mps: 343.0,
            target_freq_hz: None,
        }
    }
}

/// Exact Helmholtz cavity resonator acoustic tuning report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HelmholtzReport {
    pub resonance_hz: f64,
    pub effective_port_length_mm: f64,
    pub port_area_mm2: f64,
    pub wavelength_m: f64,
    pub target_error_pct: Option<f64>,
    pub summary: String,
}

/// Exact Helmholtz cavity frequency `f_H = (c / 2π) * sqrt(A / (V * (L + 1.7 * r)))`.
pub fn analyze_helmholtz_cavity(spec: &HelmholtzSpec) -> HelmholtzReport {
    let c = spec.speed_of_sound_mps.max(50.0);
    let v_m3 = (spec.cavity_volume_cm3.max(1e-3)) * 1e-6;
    let r_m = 0.5 * (spec.port_diameter_mm.max(0.5)) * 1e-3;
    let l_m = spec.port_length_mm.max(0.0) * 1e-3;
    let a_m2 = PI * r_m * r_m;
    let l_eff_m = (l_m + 1.7 * r_m).max(1e-6);

    let resonance_hz = (c / (2.0 * PI)) * (a_m2 / (v_m3 * l_eff_m)).sqrt();
    let wavelength_m = c / resonance_hz.max(1e-6);
    let target_error_pct = spec.target_freq_hz.map(|tgt| {
        if tgt > 1e-6 {
            100.0 * (resonance_hz - tgt).abs() / tgt
        } else {
            0.0
        }
    });

    let summary = format!(
        "Helmholtz resonator (V={:.1} cm³, Ø{:.1}×{:.1} mm, L_eff={:.2} mm): f_H={resonance_hz:.2} Hz (λ={wavelength_m:.2} m).",
        spec.cavity_volume_cm3,
        spec.port_diameter_mm,
        spec.port_length_mm,
        l_eff_m * 1e3
    );

    HelmholtzReport {
        resonance_hz,
        effective_port_length_mm: l_eff_m * 1e3,
        port_area_mm2: a_m2 * 1e6,
        wavelength_m,
        target_error_pct,
        summary,
    }
}

// ============================================================================
// 5. Explicit 14-Orientation Drop-Test Impact Simulator (Velocity-Verlet)
// ============================================================================

/// Impact floor material presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DropSurface {
    /// Concrete slab (`E = 30 GPa`, `ν = 0.20`).
    Concrete,
    /// Hardwood floor (`E = 10 GPa`, `ν = 0.30`).
    Wood,
    /// Steel anvil (`E = 200 GPa`, `ν = 0.30`).
    Steel,
}

impl DropSurface {
    pub const fn modulus_mpa(self) -> f64 {
        match self {
            Self::Concrete => 30_000.0,
            Self::Wood => 10_000.0,
            Self::Steel => 200_000.0,
        }
    }

    pub const fn nu(self) -> f64 {
        match self {
            Self::Concrete => 0.20,
            Self::Wood => 0.30,
            Self::Steel => 0.30,
        }
    }
}

/// Complete 14-orientation drop-test impact envelope (6 faces + 8 corners).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DropOrientation {
    FacePosX,
    FaceNegX,
    FacePosY,
    FaceNegY,
    FacePosZ,
    FaceNegZ,
    CornerPPP,
    CornerPPN,
    CornerPNP,
    CornerPNN,
    CornerNPP,
    CornerNPN,
    CornerNNP,
    CornerNNN,
}

impl DropOrientation {
    pub const ALL_14: [Self; 14] = [
        Self::FacePosX,
        Self::FaceNegX,
        Self::FacePosY,
        Self::FaceNegY,
        Self::FacePosZ,
        Self::FaceNegZ,
        Self::CornerPPP,
        Self::CornerPPN,
        Self::CornerPNP,
        Self::CornerPNN,
        Self::CornerNPP,
        Self::CornerNPN,
        Self::CornerNNP,
        Self::CornerNNN,
    ];

    pub const fn is_corner(self) -> bool {
        matches!(
            self,
            Self::CornerPPP
                | Self::CornerPPN
                | Self::CornerPNP
                | Self::CornerPNN
                | Self::CornerNPP
                | Self::CornerNPN
                | Self::CornerNNP
                | Self::CornerNNN
        )
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::FacePosX => "Face +X",
            Self::FaceNegX => "Face -X",
            Self::FacePosY => "Face +Y",
            Self::FaceNegY => "Face -Y",
            Self::FacePosZ => "Face +Z",
            Self::FaceNegZ => "Face -Z",
            Self::CornerPPP => "Corner (+X,+Y,+Z)",
            Self::CornerPPN => "Corner (+X,+Y,-Z)",
            Self::CornerPNP => "Corner (+X,-Y,+Z)",
            Self::CornerPNN => "Corner (+X,-Y,-Z)",
            Self::CornerNPP => "Corner (-X,+Y,+Z)",
            Self::CornerNPN => "Corner (-X,+Y,-Z)",
            Self::CornerNNP => "Corner (-X,-Y,+Z)",
            Self::CornerNNN => "Corner (-X,-Y,-Z)",
        }
    }
}

/// Configuration for explicit 14-orientation drop-test simulation.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct DropTestSpec {
    pub drop_height_m: f64,
    pub mass_g: f64,
    /// Bounding box dimensions `[length, width, height]` (mm).
    pub dims_mm: [f64; 3],
    pub wall_thickness_mm: f64,
    pub part_e_mpa: f64,
    pub part_nu: f64,
    pub part_yield_mpa: f64,
    pub surface: DropSurface,
    pub boss_od_mm: f64,
    pub boss_id_mm: f64,
    pub boss_count: usize,
    /// Fraction of total mass carried by internal mounting bosses (`0..1`).
    pub internal_mass_ratio: f64,
    /// Elastoplastic coefficient of restitution (`0.2..1.0`, `1.0` = purely elastic).
    pub restitution: f64,
    /// Explicit Velocity-Verlet time step (s), default `1e-6 s`.
    pub dt_s: f64,
    pub min_boss_sf: f64,
}

impl Default for DropTestSpec {
    fn default() -> Self {
        Self {
            drop_height_m: 1.5,
            mass_g: 250.0,
            dims_mm: [80.0, 52.0, 26.0],
            wall_thickness_mm: 2.8,
            part_e_mpa: 2100.0,
            part_nu: 0.35,
            part_yield_mpa: 26.0,
            surface: DropSurface::Concrete,
            boss_od_mm: 7.4,
            boss_id_mm: 4.14,
            boss_count: 4,
            internal_mass_ratio: 0.55,
            restitution: 0.55,
            dt_s: 1e-6,
            min_boss_sf: 1.5,
        }
    }
}

/// Single-orientation drop impact result.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DropOrientationResult {
    pub orientation: DropOrientation,
    pub peak_deceleration_g: f64,
    pub peak_force_n: f64,
    pub max_penetration_mm: f64,
    pub pulse_duration_ms: f64,
    pub boss_shear_stress_mpa: f64,
    pub boss_shear_sf: f64,
    pub energy_drift_pct: f64,
}

/// Complete 14-orientation explicit drop-test summary report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DropTestReport {
    pub impact_velocity_mps: f64,
    pub peak_deceleration_g: f64,
    pub peak_force_n: f64,
    pub worst_face_g: f64,
    pub worst_corner_g: f64,
    pub boss_shear_sf: f64,
    pub worst_orientation: DropOrientation,
    pub energy_drift_pct: f64,
    pub orientations: Vec<DropOrientationResult>,
    pub passed: bool,
    pub summary: String,
}

/// Pure elastic rebound symplectic energy conservation check report.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ElasticReboundReport {
    pub initial_energy_j: f64,
    pub final_energy_j: f64,
    pub max_energy_drift_pct: f64,
    pub peak_force_n: f64,
    pub peak_deceleration_g: f64,
    pub rebound_velocity_mps: f64,
    pub steps: usize,
    pub passed: bool,
}

/// Compute effective Hertzian contact constant `K_h` (N/m^(3/2)) and structural shell stiffness
/// `k_struct` (N/m) for a given drop orientation.
fn orientation_contact_params(spec: &DropTestSpec, ori: DropOrientation) -> (f64, f64, f64) {
    let e1 = spec.part_e_mpa.max(10.0) * 1e6;
    let nu1 = spec.part_nu.clamp(0.05, 0.48);
    let e2 = spec.surface.modulus_mpa() * 1e6;
    let nu2 = spec.surface.nu();
    let e_star = 1.0 / ((1.0 - nu1 * nu1) / e1 + (1.0 - nu2 * nu2) / e2);

    let lx = (spec.dims_mm[0] * 1e-3).max(0.005);
    let ly = (spec.dims_mm[1] * 1e-3).max(0.005);
    let lz = (spec.dims_mm[2] * 1e-3).max(0.005);
    let t = (spec.wall_thickness_mm * 1e-3).max(0.0006);

    if ori.is_corner() {
        // Rigid trihedral corner where 3 orthogonal shell walls meet:
        // Timoshenko/Pogorelov corner shell indentation stiffness `k_shell ~ 0.48 E t^2 / min_dim`
        // (much stiffer than flat-face panel bending) + localized boss shock concentration (`0.65`)
        let min_dim = lx.min(ly).min(lz).max(2.0 * t);
        let r_corner = (1.5 * t).clamp(0.002, 0.012);
        let k_hertz = (4.0 / 3.0) * e_star * r_corner.sqrt();
        let k_struct = 0.48 * e1 * t * t / min_dim;
        (k_hertz, k_struct, 0.65)
    } else {
        // Flat face panel bends elastically like a diaphragm in series with contact, yielding
        // a longer, softer shock pulse and sharing internal inertia evenly across all bosses.
        let (span_a, span_b) = match ori {
            DropOrientation::FacePosX | DropOrientation::FaceNegX => (ly, lz),
            DropOrientation::FacePosY | DropOrientation::FaceNegY => (lx, lz),
            DropOrientation::FacePosZ | DropOrientation::FaceNegZ => (lx, ly),
            _ => (lx, ly),
        };
        let min_span = span_a.min(span_b).max(2.0 * t);
        let r_eff = (0.25 * min_span).max(0.005);
        let k_hertz = (4.0 / 3.0) * e_star * r_eff.sqrt();
        // Simply supported wall panel bending compliance `k_plate ~ 1.8 E t^3 / (min_span^2 (1 - ν^2))`
        let k_plate = 1.8 * e1 * t * t * t / (min_span * min_span * (1.0 - nu1 * nu1));
        let boss_share = 1.0 / (spec.boss_count.max(1) as f64);
        (k_hertz, k_plate, boss_share)
    }
}

/// Conservative contact force `F(δ)` and exact stored elastic potential `U(δ) = ∫_0^δ F(s) ds`
/// for series Hertzian + structural shell compliance, evaluated smoothly without iteration.
#[inline]
fn series_contact_force_and_energy(delta: f64, k_hertz: f64, k_struct: f64) -> (f64, f64) {
    if delta <= 0.0 {
        return (0.0, 0.0);
    }
    // Exact equivalent nonlinear spring smoothly transitioning from Hertzian `K_h δ^(3/2)`
    // at tiny indentation to structural stiffness `k_struct δ` at larger compression:
    // Define force as harmonic-series blend `F(δ) = 1 / (1 / (K_h δ^(3/2)) + 1 / (k_struct δ))`
    // = `k_struct * δ / (1 + (k_struct / K_h) / sqrt(δ))`!
    // Exact analytical antiderivative U(δ) = ∫_0^δ F(s) ds (set u = sqrt(s), s = u^2, ds = 2u du):
    // ∫ 2 k_struct u^4 / (u + c) du = 2 k_struct * [ u^4/4 - c u^3/3 + c^2 u^2/2 - c^3 u + c^4 ln(1 + u/c) ]!
    let c = k_struct / k_hertz.max(1e-6);
    let u = delta.sqrt();
    let f = k_struct * delta * u / (u + c);

    // Numerically stable evaluation of `u^4/4 - c u^3/3 + c^2 u^2/2 - c^3 u + c^4 ln(1 + u/c)`
    let x = u / c;
    let energy = if x < 0.05 {
        // Taylor series: c^4 * (x^5/5 - x^6/6 + x^7/7 - x^8/8 + x^9/9)
        let x5 = x * x * x * x * x;
        2.0 * k_struct * c.powi(4) * x5 * (0.2 - x / 6.0 + x * x / 7.0 - x.powi(3) / 8.0)
    } else {
        let u2 = delta;
        let u3 = u2 * u;
        let u4 = u2 * u2;
        2.0 * k_struct
            * (0.25 * u4 - (c / 3.0) * u3 + 0.5 * c * c * u2 - c.powi(3) * u
                + c.powi(4) * (1.0 + x).ln())
    };
    (f, energy)
}

/// Pure elastic rebound symplectic Velocity-Verlet energy conservation check (`dt = 1e-6 s`).
pub fn simulate_elastic_rebound_energy_check(spec: &DropTestSpec) -> ElasticReboundReport {
    let m = (spec.mass_g.max(1.0)) * 1e-3;
    let dt = spec.dt_s.clamp(1e-7, 5e-6);
    let v0 = (2.0 * GRAVITY_MPS2 * spec.drop_height_m.max(0.01)).sqrt();
    let (k_hertz, k_struct, _) = orientation_contact_params(spec, DropOrientation::CornerPPP);

    // Start at floor contact `z = 0`, downward velocity `v = -v0`
    let mut z = 0.0_f64;
    let mut v = -v0;
    let e0 = 0.5 * m * v0 * v0;

    let accel_fn = |z_pos: f64| -> (f64, f64, f64) {
        let delta = (-z_pos).max(0.0);
        let (f_c, u_c) = series_contact_force_and_energy(delta, k_hertz, k_struct);
        let a = (f_c / m) - GRAVITY_MPS2;
        (a, f_c, u_c)
    };

    let (mut a, mut peak_f, _) = accel_fn(z);
    let mut max_drift_pct = 0.0_f64;
    let mut steps = 0usize;
    let max_steps = 80_000usize;

    for step in 1..=max_steps {
        steps = step;
        // Symplectic Velocity-Verlet step
        let v_half = v + 0.5 * dt * a;
        z += dt * v_half;
        let (a_new, f_c, u_c) = accel_fn(z);
        v = v_half + 0.5 * dt * a_new;
        a = a_new;

        if f_c > peak_f {
            peak_f = f_c;
        }

        let e_cur = 0.5 * m * v * v + m * GRAVITY_MPS2 * z + u_c;
        let drift_pct = 100.0 * (e_cur - e0).abs() / e0.max(1e-12);
        if drift_pct > max_drift_pct {
            max_drift_pct = drift_pct;
        }

        // Exit cleanly after full elastic rebound leaves the floor
        if step > 10 && z > 0.0 && v > 0.0 {
            break;
        }
    }

    let final_u = series_contact_force_and_energy((-z).max(0.0), k_hertz, k_struct).1;
    let final_energy_j = 0.5 * m * v * v + m * GRAVITY_MPS2 * z + final_u;
    let peak_deceleration_g = (peak_f / m) / GRAVITY_MPS2;

    ElasticReboundReport {
        initial_energy_j: e0,
        final_energy_j,
        max_energy_drift_pct: max_drift_pct,
        peak_force_n: peak_f,
        peak_deceleration_g,
        rebound_velocity_mps: v,
        steps,
        passed: max_drift_pct < 0.1,
    }
}

/// Simulate explicit Velocity-Verlet (`dt = 1e-6 s`) impact for all 14 orientations
/// (6 faces + 8 corners) with elastoplastic hysteresis and M3 boss shear verification.
pub fn simulate_drop_test(spec: &DropTestSpec) -> DropTestReport {
    let m = (spec.mass_g.max(1.0)) * 1e-3;
    let dt = spec.dt_s.clamp(1e-7, 5e-6);
    let impact_velocity_mps = (2.0 * GRAVITY_MPS2 * spec.drop_height_m.max(0.01)).sqrt();
    let e_rest = spec.restitution.clamp(0.2, 1.0);

    // Boss annular shear cross-sectional area (mm²) and von Mises shear yield strength (MPa)
    let boss_od = spec.boss_od_mm.max(spec.boss_id_mm + 0.2);
    let boss_id = spec.boss_id_mm.max(0.0);
    let boss_area_mm2 = (0.25 * PI * (boss_od * boss_od - boss_id * boss_id)).max(0.5);
    let tau_yield_mpa = spec.part_yield_mpa.max(1.0) / 3.0_f64.sqrt();

    let mut orientations = Vec::with_capacity(14);
    let mut worst_face_g = 0.0_f64;
    let mut worst_corner_g = 0.0_f64;
    let mut worst_g = 0.0_f64;
    let mut worst_force = 0.0_f64;
    let mut worst_boss_sf = f64::INFINITY;
    let mut worst_ori = DropOrientation::CornerPPP;
    let mut max_drift_pct = 0.0_f64;

    for ori in DropOrientation::ALL_14 {
        let (k_hertz, k_struct, boss_load_share) = orientation_contact_params(spec, ori);
        let mut z = 0.0_f64;
        let mut v = -impact_velocity_mps;
        let e0 = 0.5 * m * impact_velocity_mps * impact_velocity_mps;

        // Elastoplastic unloading factor: during rebound (`v > 0`), contact stiffness is scaled
        // by `e_rest^2` so kinetic rebound energy equals `e_rest^2 * E_0` while dissipating
        // plastic work `W_plastic = (1 - e_rest^2) * U_max`!
        let unload_scale = e_rest * e_rest;
        let mut max_delta = 0.0_f64;
        let mut u_at_max_delta = 0.0_f64;
        let mut peak_f = 0.0_f64;
        let mut in_rebound = false;
        let mut steps_in_contact = 0usize;
        let mut drift_this = 0.0_f64;

        let contact_force = |z_pos: f64, rebounding: bool| -> (f64, f64) {
            let delta = (-z_pos).max(0.0);
            let (f_el, u_el) = series_contact_force_and_energy(delta, k_hertz, k_struct);
            if rebounding {
                (unload_scale * f_el, unload_scale * u_el)
            } else {
                (f_el, u_el)
            }
        };

        let (f0, _) = contact_force(z, false);
        let mut a = (f0 / m) - GRAVITY_MPS2;

        for step in 1..=80_000usize {
            let v_half = v + 0.5 * dt * a;
            z += dt * v_half;
            if !in_rebound && v_half >= 0.0 && step > 2 {
                in_rebound = true;
                u_at_max_delta = series_contact_force_and_energy(max_delta, k_hertz, k_struct).1;
            }
            let delta = (-z).max(0.0);
            if delta > max_delta {
                max_delta = delta;
            }
            if delta > 0.0 {
                steps_in_contact += 1;
            }

            let (f_c, u_c) = contact_force(z, in_rebound);
            let a_new = (f_c / m) - GRAVITY_MPS2;
            v = v_half + 0.5 * dt * a_new;
            a = a_new;

            if f_c > peak_f {
                peak_f = f_c;
            }

            // Total energy balance: E_kin + E_grav + E_elastic + E_plastic_dissipated == E_0
            let e_plastic = if in_rebound {
                (1.0 - unload_scale) * u_at_max_delta
            } else {
                0.0
            };
            let e_tot = 0.5 * m * v * v + m * GRAVITY_MPS2 * z + u_c + e_plastic;
            let d_pct = 100.0 * (e_tot - e0).abs() / e0.max(1e-12);
            if d_pct > drift_this {
                drift_this = d_pct;
            }

            if step > 10 && z > 0.0 && v > 0.0 {
                break;
            }
        }

        let peak_deceleration_g = (peak_f / m) / GRAVITY_MPS2;
        let pulse_duration_ms = (steps_in_contact as f64) * dt * 1e3;

        // Internal assembly inertial shear carried by the impacted mounting boss
        let boss_shear_n = peak_f * spec.internal_mass_ratio.clamp(0.1, 1.0) * boss_load_share;
        let boss_shear_stress_mpa = boss_shear_n / boss_area_mm2;
        let boss_shear_sf = (tau_yield_mpa / boss_shear_stress_mpa.max(1e-6)).min(99.9);

        if ori.is_corner() {
            worst_corner_g = worst_corner_g.max(peak_deceleration_g);
        } else {
            worst_face_g = worst_face_g.max(peak_deceleration_g);
        }
        if peak_deceleration_g > worst_g {
            worst_g = peak_deceleration_g;
            worst_force = peak_f;
            worst_ori = ori;
        }
        if boss_shear_sf < worst_boss_sf {
            worst_boss_sf = boss_shear_sf;
        }
        if drift_this > max_drift_pct {
            max_drift_pct = drift_this;
        }

        orientations.push(DropOrientationResult {
            orientation: ori,
            peak_deceleration_g,
            peak_force_n: peak_f,
            max_penetration_mm: max_delta * 1e3,
            pulse_duration_ms,
            boss_shear_stress_mpa,
            boss_shear_sf,
            energy_drift_pct: drift_this,
        });
    }

    let passed = worst_boss_sf >= spec.min_boss_sf.max(1.0);
    let summary = format!(
        "14-orientation explicit drop ({:.2} m onto {:?}, v={impact_velocity_mps:.2} m/s): worst {} at {worst_g:.0} G ({worst_force:.0} N; corner {worst_corner_g:.0} G vs face {worst_face_g:.0} G), min boss shear SF {worst_boss_sf:.2}× ({}).",
        spec.drop_height_m,
        spec.surface,
        worst_ori.label(),
        if passed { "PASS" } else { "FAIL" }
    );

    DropTestReport {
        impact_velocity_mps,
        peak_deceleration_g: worst_g,
        peak_force_n: worst_force,
        worst_face_g,
        worst_corner_g,
        boss_shear_sf: worst_boss_sf,
        worst_orientation: worst_ori,
        energy_drift_pct: max_drift_pct,
        orientations,
        passed,
        summary,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lanczos_cantilever_modes_1_to_5_within_2_pct() {
        let spec = CantileverModalSpec::default();
        let rep = solve_cantilever_modal(&spec);
        let exact = analytical_cantilever_modes_hz(&spec, 5);
        for i in 0..5 {
            let err_pct = 100.0 * (rep.frequencies_hz[i] - exact[i]).abs() / exact[i];
            assert!(
                err_pct < 2.0,
                "mode {} got {:.2} Hz vs exact {:.2} Hz (err {:.3}%)",
                i + 1,
                rep.frequencies_hz[i],
                exact[i],
                err_pct
            );
        }
    }

    #[test]
    fn elastic_rebound_conserves_energy() {
        let rep = simulate_elastic_rebound_energy_check(&DropTestSpec::default());
        assert!(
            rep.max_energy_drift_pct < 0.1,
            "energy drift = {:.5}%",
            rep.max_energy_drift_pct
        );
    }
}
