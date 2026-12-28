#![forbid(unsafe_code)]

//! Deterministic Monte Carlo tolerance-stackup & thermal-expansion physics (`GIN-5850`).
//!
//! Uses a clean-room `SplitMix64` PRNG with Box-Muller standard normal variates (zero external
//! RNG dependencies, bit-for-bit reproducible across OSes and architectures for CI).

use crate::iso286::{evaluate_iso286_fit, parse_iso286_fit};
use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// Typical linear coefficient of thermal expansion for PETG (`60 × 10^-6 / K`).
pub const CTE_PETG_PER_K: f64 = 60.0e-6;
/// Typical linear coefficient of thermal expansion for bearing/alloy steel (`11.5 × 10^-6 / K`).
pub const CTE_STEEL_PER_K: f64 = 11.5e-6;
/// Typical linear coefficient of thermal expansion for 6061 aluminum (`23.1 × 10^-6 / K`).
pub const CTE_ALUMINUM_PER_K: f64 = 23.1e-6;
/// Default deterministic seed (`"PARTS_MC"` in ASCII hex) for reproducible CI stackup runs.
pub const DEFAULT_MONTE_CARLO_SEED: u64 = 0x5041_5254_535F_4D43;

/// Clean-room deterministic SplitMix64 PRNG with Box-Muller Gaussian sampling.
#[derive(Debug, Clone)]
pub struct SplitMix64 {
    state: u64,
    cached_normal: Option<f64>,
}

impl SplitMix64 {
    /// Create a new deterministic generator from `seed`.
    pub const fn new(seed: u64) -> Self {
        Self {
            state: seed,
            cached_normal: None,
        }
    }

    /// Generate the next uniform 64-bit unsigned integer.
    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Generate a uniform `f64` strictly inside `(0.0, 1.0)` using 53 bits of significand precision.
    #[inline]
    pub fn next_f64_open01(&mut self) -> f64 {
        let bits = self.next_u64() >> 11;
        ((bits as f64) + 0.5) * (1.0 / ((1u64 << 53) as f64))
    }

    /// Generate a standard normal variate `N(0, 1)` via the exact Box-Muller transform.
    #[inline]
    pub fn next_normal(&mut self) -> f64 {
        if let Some(z) = self.cached_normal.take() {
            return z;
        }
        let u1 = self.next_f64_open01();
        let u2 = self.next_f64_open01();
        let r = (-2.0 * u1.ln()).sqrt();
        let theta = TAU * u2;
        let (s, c) = theta.sin_cos();
        self.cached_normal = Some(r * s);
        r * c
    }
}

/// One dimensional contributor in a 1D tolerance-stackup loop.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToleranceContributor {
    pub name: String,
    /// Nominal feature size at `ref_temp_c` in mm.
    pub nominal_mm: f64,
    /// Systematic mean bias relative to `nominal_mm` in mm (e.g., residual calibration offset).
    pub bias_mm: f64,
    /// 1-sigma Gaussian standard deviation in mm (`>= 0.0`).
    pub sigma_mm: f64,
    /// Linear thermal expansion coefficient in `1/K` (e.g. PETG `60e-6`, steel `11.5e-6`).
    pub coeff_thermal_per_k: f64,
    /// Loop sensitivity sign (`+1.0` opens gap e.g. hole/bore; `-1.0` closes gap e.g. shaft/OD).
    pub sign: f64,
}

/// Specification for a Monte Carlo tolerance & thermal stackup simulation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MonteCarloStackSpec {
    pub name: String,
    pub contributors: Vec<ToleranceContributor>,
    /// Lower specification limit (LSL): gaps below this bind/interfere.
    pub min_clearance_mm: f64,
    /// Upper specification limit (USL): gaps above this are excessively loose.
    pub max_clearance_mm: f64,
    /// Operating temperature envelope `[min_c, max_c]` sampled uniformly per assembly.
    pub temp_range_c: [f64; 2],
    /// Metrology / nominal reference temperature in °C (typically `20.0` or `22.0`).
    pub ref_temp_c: f64,
    /// Number of Monte Carlo assembly realizations (typically `1_000..=10_000`).
    pub sample_count: usize,
    /// Deterministic PRNG seed for 100% reproducible CI runs.
    pub seed: u64,
    /// Minimum passing assembly yield percentage (`0.0..=100.0`, e.g. `99.5`).
    pub required_yield_pct: f64,
}

/// Statistical output of [`run_monte_carlo_stackup`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MonteCarloReport {
    pub name: String,
    pub sample_count: usize,
    pub min_clearance_mm: f64,
    pub max_clearance_mm: f64,
    pub required_yield_pct: f64,
    pub mean_gap_mm: f64,
    pub std_dev_mm: f64,
    /// Closed-form analytical RSS standard deviation (including uniform thermal variance) in mm.
    pub analytical_rss_sigma_mm: f64,
    pub p01_mm: f64,
    pub p05_mm: f64,
    pub p50_mm: f64,
    pub p95_mm: f64,
    pub p99_mm: f64,
    pub min_observed_mm: f64,
    pub max_observed_mm: f64,
    /// Percentage of simulated assemblies with `gap < min_clearance_mm`.
    pub binding_pct: f64,
    /// Percentage of simulated assemblies with `gap > max_clearance_mm`.
    pub loose_pct: f64,
    /// Percentage of simulated assemblies inside `[min_clearance_mm, max_clearance_mm]`.
    pub assembly_yield_pct: f64,
    /// Process capability index `min((USL - mu)/(3*sigma), (mu - LSL)/(3*sigma))`.
    pub cpk: f64,
    /// `true` iff `assembly_yield_pct >= required_yield_pct`.
    pub passed: bool,
    pub summary: String,
}

/// Construct a calibrated FDM bore-vs-hardware Monte Carlo stackup combining:
/// - Printed PETG bore (`CTE = 60e-6 / K`) with mean bias `cal_bias_mm` relative to `nominal_mm`
///   and ±3σ repeatability band `cal_rep_mm` (`sigma = cal_rep_mm / 3.0`), and
/// - Mating steel bearing/hardware OD (`CTE = 11.5e-6 / K`) with ±3σ tolerance half-band
///   `sku_tol_mm` (`sigma = sku_tol_mm / 3.0`).
#[allow(clippy::too_many_arguments)]
pub fn stack_from_calibrated_fit(
    name: impl Into<String>,
    nominal_mm: f64,
    cal_bias_mm: f64,
    cal_rep_mm: f64,
    sku_tol_mm: f64,
    target_gap: [f64; 2],
    temp_range_c: [f64; 2],
    sample_count: usize,
) -> MonteCarloStackSpec {
    let min_c = target_gap[0].min(target_gap[1]);
    let max_c = target_gap[0].max(target_gap[1]);
    MonteCarloStackSpec {
        name: name.into(),
        contributors: vec![
            ToleranceContributor {
                name: "Printed PETG bore".into(),
                nominal_mm,
                bias_mm: cal_bias_mm,
                sigma_mm: cal_rep_mm.abs() / 3.0,
                coeff_thermal_per_k: CTE_PETG_PER_K,
                sign: 1.0,
            },
            ToleranceContributor {
                name: "Steel hardware OD".into(),
                nominal_mm,
                bias_mm: 0.0,
                sigma_mm: sku_tol_mm.abs() / 3.0,
                coeff_thermal_per_k: CTE_STEEL_PER_K,
                sign: -1.0,
            },
        ],
        min_clearance_mm: min_c,
        max_clearance_mm: max_c,
        temp_range_c,
        ref_temp_c: 22.0,
        sample_count: sample_count.max(1),
        seed: DEFAULT_MONTE_CARLO_SEED,
        required_yield_pct: 99.5,
    }
}

/// Construct a machined metal ISO 286-1/2 Monte Carlo stackup (e.g., `"H7/g6"`, `"H7/p6"`, `"H7/js6"`)
/// sampling Gaussian hole and shaft zones (`±3σ = IT/2`) plus steel thermal expansion (`11.5e-6 / K`).
pub fn stack_from_iso286(
    name: impl Into<String>,
    nominal_mm: f64,
    fit_spec: &str,
    temp_range_c: [f64; 2],
    sample_count: usize,
) -> Result<MonteCarloStackSpec, String> {
    let parsed = parse_iso286_fit(fit_spec)?;
    let fit = evaluate_iso286_fit(nominal_mm, &parsed)?;

    let hole_mid_mm = 0.5 * (fit.hole.min_mm + fit.hole.max_mm);
    let hole_half_mm = 0.5 * (fit.hole.max_mm - fit.hole.min_mm);
    let shaft_mid_mm = 0.5 * (fit.shaft.min_mm + fit.shaft.max_mm);
    let shaft_half_mm = 0.5 * (fit.shaft.max_mm - fit.shaft.min_mm);

    Ok(MonteCarloStackSpec {
        name: name.into(),
        contributors: vec![
            ToleranceContributor {
                name: format!("ISO 286 {} hole", fit.spec.hole),
                nominal_mm,
                bias_mm: hole_mid_mm - nominal_mm,
                sigma_mm: hole_half_mm / 3.0,
                coeff_thermal_per_k: CTE_STEEL_PER_K,
                sign: 1.0,
            },
            ToleranceContributor {
                name: format!("ISO 286 {} shaft", fit.spec.shaft),
                nominal_mm,
                bias_mm: shaft_mid_mm - nominal_mm,
                sigma_mm: shaft_half_mm / 3.0,
                coeff_thermal_per_k: CTE_STEEL_PER_K,
                sign: -1.0,
            },
        ],
        min_clearance_mm: fit.min_clearance_um * 1e-3,
        max_clearance_mm: fit.max_clearance_um * 1e-3,
        temp_range_c,
        ref_temp_c: 20.0, // ISO 1 standard metrology temperature
        sample_count: sample_count.max(1),
        seed: DEFAULT_MONTE_CARLO_SEED,
        required_yield_pct: 99.5,
    })
}

/// Execute a deterministic Monte Carlo tolerance & thermal stackup simulation.
pub fn run_monte_carlo_stackup(spec: &MonteCarloStackSpec) -> MonteCarloReport {
    let n = spec.sample_count.max(1);
    let t_lo = spec.temp_range_c[0].min(spec.temp_range_c[1]);
    let t_hi = spec.temp_range_c[0].max(spec.temp_range_c[1]);
    let t_span = t_hi - t_lo;

    let mut rng = SplitMix64::new(spec.seed);
    let mut gaps = Vec::with_capacity(n);

    let mut sum = 0.0_f64;
    let mut binding_count = 0usize;
    let mut loose_count = 0usize;
    let mut ok_count = 0usize;

    for _ in 0..n {
        let temp_c = if t_span.abs() <= 1e-12 {
            t_lo
        } else {
            t_lo + rng.next_f64_open01() * t_span
        };
        let dt = temp_c - spec.ref_temp_c;

        let mut gap = 0.0_f64;
        for c in &spec.contributors {
            let dim_ref = c.nominal_mm + c.bias_mm + c.sigma_mm.abs() * rng.next_normal();
            let dim_t = dim_ref * (1.0 + c.coeff_thermal_per_k * dt);
            gap += c.sign * dim_t;
        }

        sum += gap;
        if gap < spec.min_clearance_mm {
            binding_count += 1;
        } else if gap > spec.max_clearance_mm {
            loose_count += 1;
        } else {
            ok_count += 1;
        }
        gaps.push(gap);
    }

    let n_f = n as f64;
    let mean_gap_mm = sum / n_f;
    let denom = if n > 1 { (n - 1) as f64 } else { 1.0 };
    let var_sample: f64 = gaps
        .iter()
        .map(|&g| {
            let d = g - mean_gap_mm;
            d * d
        })
        .sum::<f64>()
        / denom;
    let std_dev_mm = var_sample.sqrt();

    // Closed-form analytical RSS sigma (dimensional RSS + uniform operating-temperature variance)
    let var_dim: f64 = spec
        .contributors
        .iter()
        .map(|c| {
            let s = c.sign * c.sigma_mm.abs();
            s * s
        })
        .sum();
    let k_thermal: f64 = spec
        .contributors
        .iter()
        .map(|c| c.sign * (c.nominal_mm + c.bias_mm) * c.coeff_thermal_per_k)
        .sum();
    let var_temp = (t_span * t_span) / 12.0;
    let analytical_rss_sigma_mm = (var_dim + k_thermal * k_thermal * var_temp).sqrt();

    gaps.sort_by(f64::total_cmp);

    let p01_mm = sorted_quantile(&gaps, 0.01);
    let p05_mm = sorted_quantile(&gaps, 0.05);
    let p50_mm = sorted_quantile(&gaps, 0.50);
    let p95_mm = sorted_quantile(&gaps, 0.95);
    let p99_mm = sorted_quantile(&gaps, 0.99);
    let min_observed_mm = gaps[0];
    let max_observed_mm = gaps[n - 1];

    let binding_pct = 100.0 * (binding_count as f64) / n_f;
    let loose_pct = 100.0 * (loose_count as f64) / n_f;
    let assembly_yield_pct = 100.0 * (ok_count as f64) / n_f;

    let cpk = if std_dev_mm > 1e-12 {
        let cpu = (spec.max_clearance_mm - mean_gap_mm) / (3.0 * std_dev_mm);
        let cpl = (mean_gap_mm - spec.min_clearance_mm) / (3.0 * std_dev_mm);
        cpu.min(cpl)
    } else if mean_gap_mm >= spec.min_clearance_mm && mean_gap_mm <= spec.max_clearance_mm {
        99.99
    } else {
        -99.99
    };

    let passed = assembly_yield_pct >= spec.required_yield_pct;
    let summary = if passed {
        format!(
            "{} (N={n}, T=[{t_lo:.0}..{t_hi:.0}°C]): yield {assembly_yield_pct:.2}% >= {:.1}% (Cpk={cpk:.2}, mean={mean_gap_mm:+.4} mm, σ={std_dev_mm:.4} mm, P01..P99=[{p01_mm:+.4}, {p99_mm:+.4}] mm).",
            spec.name, spec.required_yield_pct
        )
    } else {
        format!(
            "{} FAILED (N={n}, T=[{t_lo:.0}..{t_hi:.0}°C]): yield {assembly_yield_pct:.2}% < {:.1}% (binding {binding_pct:.2}%, loose {loose_pct:.2}%, Cpk={cpk:.2}, mean={mean_gap_mm:+.4} mm, σ={std_dev_mm:.4} mm, target [{:+.4}, {:+.4}] mm).",
            spec.name,
            spec.required_yield_pct,
            spec.min_clearance_mm,
            spec.max_clearance_mm
        )
    };

    MonteCarloReport {
        name: spec.name.clone(),
        sample_count: n,
        min_clearance_mm: spec.min_clearance_mm,
        max_clearance_mm: spec.max_clearance_mm,
        required_yield_pct: spec.required_yield_pct,
        mean_gap_mm,
        std_dev_mm,
        analytical_rss_sigma_mm,
        p01_mm,
        p05_mm,
        p50_mm,
        p95_mm,
        p99_mm,
        min_observed_mm,
        max_observed_mm,
        binding_pct,
        loose_pct,
        assembly_yield_pct,
        cpk,
        passed,
        summary,
    }
}

/// Convert a [`MonteCarloReport`] into a standard [`CheckItem`] (`DiagnosticCode::Fit`).
pub fn montecarlo_to_check_item(report: &MonteCarloReport) -> CheckItem {
    let severity = if !report.passed {
        Severity::Fail
    } else if report.cpk < 1.0 {
        Severity::Warn
    } else {
        Severity::Pass
    };

    CheckItem {
        code: DiagnosticCode::Fit,
        severity,
        title: format!("Monte Carlo stackup: {}", report.name),
        face: None,
        detail: report.summary.clone(),
        measured: format!(
            "{:.2}% yield · Cpk {:.2} · [{:+.3}, {:+.3}] mm",
            report.assembly_yield_pct, report.cpk, report.p01_mm, report.p99_mm
        ),
        limit: format!(
            "≥ {:.1}% yield in [{:+.3}, {:+.3}] mm",
            report.required_yield_pct, report.min_clearance_mm, report.max_clearance_mm
        ),
        evidence: EvidenceKind::Calculated,
        calibration: format!("Monte Carlo N={}", report.sample_count),
    }
}

fn sorted_quantile(sorted: &[f64], q: f64) -> f64 {
    debug_assert!(!sorted.is_empty());
    if sorted.len() == 1 {
        return sorted[0];
    }
    let pos = q.clamp(0.0, 1.0) * ((sorted.len() - 1) as f64);
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let frac = pos - (lo as f64);
    sorted[lo] * (1.0 - frac) + sorted[hi] * frac
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splitmix64_box_muller_is_deterministic_and_unit_normal() {
        let mut r1 = SplitMix64::new(42);
        let mut r2 = SplitMix64::new(42);
        let mut sum = 0.0;
        let mut sum_sq = 0.0;
        let n = 4000usize;
        for _ in 0..n {
            let z1 = r1.next_normal();
            let z2 = r2.next_normal();
            assert_eq!(z1.to_bits(), z2.to_bits());
            assert!(z1.is_finite());
            sum += z1;
            sum_sq += z1 * z1;
        }
        let mean = sum / n as f64;
        let std = (sum_sq / n as f64 - mean * mean).sqrt();
        assert!(mean.abs() < 0.05, "mean={mean}");
        assert!((std - 1.0).abs() < 0.05, "std={std}");
    }

    #[test]
    fn isothermal_rss_and_cpk_match_analytical_formulas() {
        let spec = MonteCarloStackSpec {
            name: "RSS Sanity".into(),
            contributors: vec![
                ToleranceContributor {
                    name: "Hole".into(),
                    nominal_mm: 20.10,
                    bias_mm: 0.0,
                    sigma_mm: 0.012,
                    coeff_thermal_per_k: 0.0,
                    sign: 1.0,
                },
                ToleranceContributor {
                    name: "Shaft".into(),
                    nominal_mm: 20.00,
                    bias_mm: 0.0,
                    sigma_mm: 0.009,
                    coeff_thermal_per_k: 0.0,
                    sign: -1.0,
                },
            ],
            min_clearance_mm: 0.04,
            max_clearance_mm: 0.16,
            temp_range_c: [22.0, 22.0],
            ref_temp_c: 22.0,
            sample_count: 2_000,
            seed: DEFAULT_MONTE_CARLO_SEED,
            required_yield_pct: 99.5,
        };
        let rep = run_monte_carlo_stackup(&spec);
        let expected_sigma = (0.012_f64.powi(2) + 0.009_f64.powi(2)).sqrt(); // 0.015 mm exact
        assert!((rep.analytical_rss_sigma_mm - expected_sigma).abs() < 1e-12);
        let sigma_rel_err = (rep.std_dev_mm - expected_sigma).abs() / expected_sigma;
        assert!(sigma_rel_err < 0.05, "sigma rel err = {sigma_rel_err}");
        let expected_cpk = (0.16 - 0.10) / (3.0 * expected_sigma); // 1.3333
        let cpk_rel_err = (rep.cpk - expected_cpk).abs() / expected_cpk;
        assert!(cpk_rel_err < 0.05, "cpk rel err = {cpk_rel_err}");
    }
}
