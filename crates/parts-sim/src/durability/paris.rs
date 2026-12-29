//! Mode-I growth. Lengths in metres, stress in MPa, K in MPa sqrt(m).
use super::{Diagnostic, FATIGUE_LIFE, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum CrackGeometry {
    Constant(f64),
    Edge,
    /// Half-crack length a in a strip of total width 2W.
    Center,
    /// Deepest point approximation, fixed depth/half-length ratio in (0,1].
    Surface {
        aspect_ratio: f64,
    },
    /// Angle from the XY path towards the Z seam. None uses the document layer
    /// height in the unified entry point. The notch factors are screening estimates.
    FdmSeam {
        layer_mm: Option<f64>,
        angle_deg: f64,
    },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ParisSpec {
    pub geometry: CrackGeometry,
    /// Ignored for FDM seams.
    pub initial_flaw_m: f64,
    pub width_m: f64,
    pub c: f64,
    pub m: f64,
    pub toughness_mpa_sqrt_m: f64,
    pub sigma_max_mpa: f64,
    pub stress_ratio: f64,
    /// 1 disables mean stress correction.
    pub walker_gamma: f64,
    pub threshold_mpa_sqrt_m: f64,
    pub cycles_per_year: f64,
    pub target_cycles: f64,
}

impl Default for ParisSpec {
    fn default() -> Self {
        Self {
            geometry: CrackGeometry::Edge,
            initial_flaw_m: 0.0001,
            width_m: 0.02,
            c: 1e-10,
            m: 3.2,
            toughness_mpa_sqrt_m: 2.5,
            sigma_max_mpa: 18.,
            stress_ratio: 0.1,
            walker_gamma: 0.5,
            threshold_mpa_sqrt_m: 0.1,
            cycles_per_year: 100_000.,
            target_cycles: 1e6,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CrackPoint {
    pub cycles: f64,
    pub length_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ParisReport {
    pub initial_flaw_m: f64,
    pub critical_length_m: f64,
    /// None means threshold arrest under this constant amplitude load.
    pub cycles_to_failure: Option<f64>,
    pub remaining_life_years: Option<f64>,
    pub curve: Vec<CrackPoint>,
    pub diagnostics: Vec<Diagnostic>,
}

impl CrackGeometry {
    fn initial(self, supplied: f64) -> Result<f64, &'static str> {
        match self {
            Self::FdmSeam {
                layer_mm: Some(h),
                angle_deg,
            } if angle_deg.is_finite() => {
                Ok(h * 1e-3 * (0.25 + 0.75 * angle_deg.to_radians().sin().powi(2)))
            }
            Self::FdmSeam { .. } => Err("Provide a seam angle and layer height in mm"),
            Self::Surface { aspect_ratio } if !positive(aspect_ratio) || aspect_ratio > 1. => {
                Err("Surface crack requires 0 < a/c <= 1")
            }
            Self::Constant(y) if !positive(y) => Err("Invalid constant geometry factor"),
            _ => Ok(supplied),
        }
    }

    fn factor(self, x: f64) -> f64 {
        let t = PI * x / 2.;
        // Finite-strip single-edge correction. Avoid the removable singularity at x=0.
        let edge = || {
            (if t == 0. { 1. } else { (t.tan() / t).sqrt() })
                * (0.752 + 2.02 * x + 0.37 * (1. - t.sin()).powi(3))
                / t.cos()
        };
        match self {
            Self::Constant(y) => y,
            Self::Edge => edge(),
            Self::Center => 1. / t.cos().sqrt(),
            Self::Surface { aspect_ratio: r } => {
                // Wide plate, tensile membrane loading, deepest front point.
                let q = 1. + 1.464 * r.powf(1.65);
                let m1 = 1.13 - 0.09 * r;
                let m2 = -0.54 + 0.89 / (0.2 + r);
                let m3 = 0.5 - 1. / (0.65 + r) + 14. * (1. - r).powi(24);
                (m1 + m2 * x * x + m3 * x.powi(4)) / q.sqrt()
            }
            Self::FdmSeam { angle_deg, .. } => {
                edge() * (1. + 0.2 * angle_deg.to_radians().sin().powi(2))
            }
        }
    }
}

/// Constant-Y closed form. Supply the Walker-adjusted stress range. Includes
/// the logarithmic m=2 limit and uses expm1 for exponents close to it.
pub fn paris_closed_form(
    a0_m: f64,
    ac_m: f64,
    c: f64,
    m: f64,
    y: f64,
    delta_mpa: f64,
) -> Result<f64, &'static str> {
    if ![a0_m, ac_m, c, m, y, delta_mpa].into_iter().all(positive) || ac_m < a0_m {
        return Err("Invalid Paris integral parameters");
    }
    let p = 1. - 0.5 * m;
    let log_ratio = (ac_m / a0_m).ln();
    let integral = if p == 0. {
        log_ratio
    } else {
        a0_m.powf(p) * (p * log_ratio).exp_m1() / p
    };
    let cycles = integral / (c * (y * delta_mpa * PI.sqrt()).powf(m));
    cycles
        .is_finite()
        .then_some(cycles)
        .ok_or("Paris integral overflow")
}

/// Invert the ODE to dN/d(ln a) = a / (C ΔK_eff^m). This makes the
/// fracture endpoint exact and removes the steep near-fracture growth rate.
/// RK4 for a derivative independent of N has two equal midpoint stages.
fn integrate(
    a0: f64,
    ac: f64,
    derivative: impl Fn(f64) -> f64,
    curve: &mut Vec<CrackPoint>,
) -> Result<f64, &'static str> {
    let step =
        |x: f64, h: f64| h / 6. * (derivative(x) + 4. * derivative(x + h / 2.) + derivative(x + h));
    let end = (ac / a0).ln();
    let mut x = 0.;
    let mut cycles = 0.;
    let mut h = end / 64.;
    for _ in 0..16384 {
        h = h.min(end - x);
        let full = step(x, h);
        let halves = step(x, h / 2.) + step(x + h / 2., h / 2.);
        if !positive(halves) || x + h <= x {
            return Err("Paris step outside floating point range");
        }
        let error = (halves - full).abs() / halves;
        if error > 1e-7 {
            h *= 0.5;
            continue;
        }
        cycles += halves;
        x += h;
        let done = x >= end;
        curve.push(CrackPoint {
            cycles,
            length_m: if done { ac } else { a0 * x.exp() },
        });
        if done {
            return Ok(cycles);
        }
        if error < 1e-9 {
            h = (2. * h).min(end / 32.);
        }
    }
    Err("Paris integration did not converge")
}

pub fn analyze_paris(spec: &ParisSpec) -> Result<ParisReport, &'static str> {
    let s = spec;
    let a0 = s.geometry.initial(s.initial_flaw_m)?;
    if ![
        a0,
        s.width_m,
        s.c,
        s.m,
        s.toughness_mpa_sqrt_m,
        s.sigma_max_mpa,
        s.cycles_per_year,
    ]
    .into_iter()
    .all(positive)
        || !s.target_cycles.is_finite()
        || s.target_cycles < 0.
        || !s.threshold_mpa_sqrt_m.is_finite()
        || s.threshold_mpa_sqrt_m < 0.
        || !(-1.0..1.0).contains(&s.stress_ratio)
        || !(0.0..=1.0).contains(&s.walker_gamma)
        || a0 >= s.width_m
    {
        return Err("Invalid Paris loading, material or crack dimensions");
    }
    let k_max = |a: f64| s.geometry.factor(a / s.width_m) * s.sigma_max_mpa * (PI * a).sqrt();
    // Kmax drives instability, Walker affects growth only. Stop at ligament
    // exhaustion if the strip is too narrow to reach KIc.
    let mut low = 0.;
    let mut high = s.width_m;
    for _ in 0..80 {
        let mid = 0.5 * (low + high);
        if k_max(mid) >= s.toughness_mpa_sqrt_m {
            high = mid;
        } else {
            low = mid;
        }
    }
    let effective = |a: f64| k_max(a) * (1. - s.stress_ratio).powf(s.walker_gamma);
    let mut curve = vec![CrackPoint {
        cycles: 0.,
        length_m: a0,
    }];
    let cycles = if a0 >= high {
        Some(0.)
    } else if effective(a0) <= s.threshold_mpa_sqrt_m {
        None
    } else {
        Some(integrate(
            a0,
            high,
            |x| {
                let a = a0 * x.exp();
                a / (s.c * effective(a).powf(s.m))
            },
            &mut curve,
        )?)
    };
    let years = cycles.map(|n| n / s.cycles_per_year);
    if years.is_some_and(|v| !v.is_finite()) {
        return Err("Non-finite fatigue life");
    }
    let mut diagnostics = Vec::new();
    if let Some(n) = cycles
        && n < s.target_cycles
    {
        diagnostics.push(Diagnostic::new(
            FATIGUE_LIFE,
            format!(
                "Predicted {n:.1} cycles below target {:.1}",
                s.target_cycles
            ),
        ));
    }
    Ok(ParisReport {
        initial_flaw_m: a0,
        critical_length_m: high,
        cycles_to_failure: cycles,
        remaining_life_years: years,
        curve,
        diagnostics,
    })
}
