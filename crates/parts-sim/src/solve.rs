#![forbid(unsafe_code)]

//! Bounded inverse design. The caller owns the model, physical solvers and proof rules.
//! Every entry in the history and every recommendation is an actual callback evaluation.

use crate::{CantileverAdjointSpec, solve_cantilever_adjoint};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::fmt::Write;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamBound {
    pub name: String,
    pub label: String,
    pub initial: f32,
    pub min: f32,
    pub max: f32,
    /// Grid spacing from min. Zero denotes a continuous variable.
    pub step: f32,
    pub unit: String,
}

impl ParamBound {
    fn span(&self) -> f32 {
        self.max - self.min
    }

    fn snap_to_step(&self, x: f32) -> f32 {
        let x = x.clamp(self.min, self.max);
        if self.step == 0.0 {
            return x;
        }
        let ticks = ((x - self.min) / self.step).round();
        let snapped = self.step.mul_add(ticks, self.min);
        if snapped > self.max + 4.0 * f32::EPSILON * self.max.abs() {
            self.step.mul_add(ticks - 1.0, self.min).max(self.min)
        } else {
            snapped.min(self.max)
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConstraintMargin {
    pub code: String,
    pub name: String,
    pub measured: f32,
    pub limit: f32,
    /// Signed slack, nonnegative for satisfied inequalities.
    pub margin: f32,
    pub passed: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DesignEvaluation {
    pub params: Vec<f32>,
    pub mass_g: f32,
    pub est_cost_eur: f32,
    pub min_sf: f32,
    pub peak_temp_c: Option<f32>,
    pub modal_f1_hz: Option<f32>,
    pub constraints: Vec<ConstraintMargin>,
    pub all_passed: bool,
    pub violation_l2: f32,
    /// Derivatives of the selected scalar objective in native parameter units.
    pub gradients_obj: Option<Vec<f32>>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum SolveObjective {
    MinimizeMass,
    MinimizeCost,
    MaximizeSafetyFactor,
    /// Minimize mass_g - sf_weight * min_sf (weight in grams per unit SF).
    BalancedMassAndSf {
        sf_weight: f32,
    },
}

impl SolveObjective {
    fn value(self, e: &DesignEvaluation) -> f32 {
        match self {
            Self::MinimizeMass => e.mass_g,
            Self::MinimizeCost => e.est_cost_eur,
            Self::MaximizeSafetyFactor => -e.min_sf,
            Self::BalancedMassAndSf { sf_weight } => e.mass_g - sf_weight * e.min_sf,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct SolveConfig {
    pub objective: SolveObjective,
    pub max_evaluations: usize,
    /// Maximum number of evenly spaced ranks retained from the feasible front.
    pub pareto_samples: usize,
    pub tol_param: f32,
    pub use_adjoint_gradients: bool,
    pub seed: u64,
}

impl Default for SolveConfig {
    fn default() -> Self {
        Self {
            objective: SolveObjective::MinimizeMass,
            max_evaluations: 80,
            pareto_samples: 16,
            tol_param: 1e-4,
            use_adjoint_gradients: true,
            seed: 5862,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolveIteration {
    pub iter: usize,
    pub params: Vec<f32>,
    pub mass_g: f32,
    pub min_sf: f32,
    pub violation_l2: f32,
    pub all_passed: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParetoPoint {
    pub params: Vec<f32>,
    pub param_map: Vec<(String, f32)>,
    pub mass_g: f32,
    pub min_sf: f32,
    pub est_cost_eur: f32,
    pub all_passed: bool,
    pub is_recommended: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolveReport {
    /// A feasible design was verified within budget. No global optimum is guaranteed.
    pub converged: bool,
    pub initial: DesignEvaluation,
    pub best: DesignEvaluation,
    pub best_param_map: Vec<(String, f32)>,
    pub mass_delta_pct: f32,
    pub sf_delta_pct: f32,
    pub constraints_fixed: usize,
    pub evaluations_used: usize,
    pub history: Vec<SolveIteration>,
    pub pareto_frontier: Vec<ParetoPoint>,
    pub summary: String,
}

struct Search<'a, F> {
    bounds: &'a [ParamBound],
    config: &'a SolveConfig,
    evaluate: F,
    samples: Vec<DesignEvaluation>,
    best: usize,
    limit: usize,
    scales: Vec<f32>,
}

impl<F: FnMut(&[f32]) -> DesignEvaluation> Search<'_, F> {
    // Feasibility always wins, even if the current Lagrangian prefers an infeasible step.
    fn compare(&self, a: usize, b: usize) -> Ordering {
        let (a, b) = (&self.samples[a], &self.samples[b]);
        let obj = self.config.objective;
        b.all_passed
            .cmp(&a.all_passed)
            .then_with(|| self.residual(a).total_cmp(&self.residual(b)))
            .then_with(|| obj.value(a).total_cmp(&obj.value(b)))
            .then_with(|| b.min_sf.total_cmp(&a.min_sf))
            .then_with(|| a.mass_g.total_cmp(&b.mass_g))
    }

    fn residual(&self, e: &DesignEvaluation) -> f32 {
        if e.violation_l2 == f32::MAX {
            return f32::MAX;
        }
        e.constraints
            .iter()
            .zip(&self.scales)
            .map(|(c, s)| (c.margin.min(0.0) / s).powi(2))
            .sum()
    }

    fn sample(&mut self, mut x: Vec<f32>) -> Option<usize> {
        // Preserve the actual baseline even when a document's initial value is off-grid.
        if !self.samples.is_empty() {
            for (v, b) in x.iter_mut().zip(self.bounds) {
                *v = b.snap_to_step(*v);
            }
        }
        if let Some(i) = self.samples.iter().position(|e| e.params == x) {
            return Some(i);
        }
        let i = self.samples.len();
        if i >= self.limit || x.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let mut e = (self.evaluate)(&x);
        e.params = x;
        let mut valid = [e.mass_g, e.est_cost_eur, e.min_sf]
            .into_iter()
            .all(f32::is_finite)
            && e.peak_temp_c.is_none_or(f32::is_finite)
            && e.modal_f1_hz.is_none_or(f32::is_finite);
        if let Some(initial) = self.samples.first() {
            valid &= initial
                .constraints
                .iter()
                .map(|c| (&c.code, &c.name))
                .eq(e.constraints.iter().map(|c| (&c.code, &c.name)));
        } else {
            // Equalize the initial violations across mixed units (mm, °C, SF, ...).
            self.scales = e
                .constraints
                .iter()
                .map(|c| c.margin.abs().max(0.001 * c.limit.abs()).max(1e-6))
                .collect();
        }
        e.violation_l2 = 0.0;
        for c in &mut e.constraints {
            valid &= c.margin.is_finite() && c.measured.is_finite() && c.limit.is_finite();
            c.passed &= c.margin >= 0.0;
            e.all_passed &= c.passed;
            e.violation_l2 = e.violation_l2.hypot(c.margin.min(0.0));
        }
        if !valid {
            e.all_passed = false;
            e.violation_l2 = f32::MAX;
        }
        self.samples.push(e);
        if self.compare(i, self.best).is_lt() {
            self.best = i;
        }
        Some(i)
    }

    fn axis(&mut self, i: usize, axis: usize, value: f32) -> Option<usize> {
        let mut x = self.samples[i].params.clone();
        x[axis] = value;
        self.sample(x)
    }

    fn screen(&mut self) {
        let mut seed = self.config.seed.max(1);
        let mut random = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        // One independent permutation of the strata per parameter.
        let n = (self.limit - 1).div_ceil(2);
        let mut points = vec![vec![0.0; self.bounds.len()]; n];
        for (j, b) in self.bounds.iter().enumerate() {
            let mut strata: Vec<_> = (0..n).collect();
            for k in (1..n).rev() {
                strata.swap(k, (random() % (k + 1) as u64) as usize);
            }
            for (x, k) in points.iter_mut().zip(strata) {
                let jitter = (random() >> 40) as f32 / 16_777_216.0;
                x[j] = b.min + b.span() * (k as f32 + jitter) / n as f32;
            }
        }
        for x in points {
            self.sample(x);
        }
        // Greedy coordinate sweep from the baseline can combine independent repairs.
        let mut anchor = 0;
        for (j, b) in self.bounds.iter().enumerate() {
            let mut next = anchor;
            for value in [b.max, b.min, b.min + 0.5 * b.span()] {
                let Some(i) = self.axis(anchor, j, value) else {
                    return;
                };
                if self.compare(i, next).is_lt() {
                    next = i;
                }
            }
            anchor = next;
        }
    }

    fn descend(&mut self) {
        let obj = self.config.objective;
        let scale = obj.value(&self.samples[0]).abs().max(1e-6);
        let mut lambda = vec![0.0_f32; self.scales.len()];
        let mut rho = 4.0_f32;
        let mut current = self.best;
        let scales = self.scales.clone();
        for _ in 0..8 {
            let penalty = |e: &DesignEvaluation| -> f32 {
                if e.violation_l2 == f32::MAX {
                    return f32::INFINITY;
                }
                e.constraints
                    .iter()
                    .zip(&scales)
                    .zip(&lambda)
                    .map(|((c, s), l)| (l - rho * c.margin / s).max(0.0).powi(2) / (2.0 * rho))
                    .sum()
            };
            let merit = |e: &DesignEvaluation| obj.value(e) / scale + penalty(e);
            for _ in 0..3 {
                if self.samples.len() >= self.limit {
                    return;
                }
                let base = self.samples[current].clone();
                let exact = base.gradients_obj.as_ref().filter(|g| {
                    self.config.use_adjoint_gradients
                        && g.len() == self.bounds.len()
                        && g.iter().all(|v| v.is_finite())
                });
                let mut gradient = vec![0.0; self.bounds.len()];
                for (j, b) in self.bounds.iter().enumerate() {
                    let x = base.params[j];
                    let mut df = exact.map_or(0.0, |g| g[j] / scale);
                    if exact.is_none() || !lambda.is_empty() {
                        let h = b.step.max(0.001 * b.span()).max(self.config.tol_param);
                        let Some(lo) = self.axis(current, j, x - h) else {
                            return;
                        };
                        let Some(hi) = self.axis(current, j, x + h) else {
                            return;
                        };
                        let (lo, hi) = (&self.samples[lo], &self.samples[hi]);
                        let dx = hi.params[j] - lo.params[j];
                        if dx <= 0.0 {
                            continue;
                        }
                        df = if exact.is_some() {
                            df + (penalty(hi) - penalty(lo)) / dx
                        } else {
                            (merit(hi) - merit(lo)) / dx
                        };
                    }
                    // Project outward-pointing components before normalizing the direction.
                    if (x > b.min || df < 0.0) && (x < b.max || df > 0.0) {
                        gradient[j] = df * b.span();
                    }
                }
                let norm = gradient.iter().fold(0.0_f32, |m, v| m.max(v.abs()));
                if norm == 0.0 || !norm.is_finite() {
                    break;
                }
                let mut step = 0.25;
                let mut accepted = false;
                for _ in 0..16 {
                    let trial = self
                        .bounds
                        .iter()
                        .enumerate()
                        .map(|(j, b)| base.params[j] - step * (gradient[j] / norm) * b.span())
                        .collect();
                    let Some(i) = self.sample(trial) else { return };
                    if i == current {
                        break;
                    }
                    if merit(&self.samples[i]) < merit(&base) {
                        current = i;
                        accepted = true;
                        break;
                    }
                    step *= 0.5;
                }
                if !accepted {
                    break;
                }
            }
            let e = &self.samples[current];
            if e.violation_l2 == f32::MAX {
                return;
            }
            for ((l, c), s) in lambda.iter_mut().zip(&e.constraints).zip(&scales) {
                *l = (*l - rho * c.margin / s).max(0.0);
            }
            if e.all_passed {
                break;
            }
            rho *= 4.0;
        }
    }

    fn polish(&mut self) {
        let start = self.best;
        let mut simplex = vec![start];
        for (j, b) in self.bounds.iter().enumerate() {
            let x = self.samples[start].params[j];
            let h = (0.08 * b.span()).max(b.step);
            let Some(i) = self.axis(start, j, if x + h <= b.max { x + h } else { x - h }) else {
                return;
            };
            if i != start {
                simplex.push(i);
            }
        }
        let n = simplex.len() - 1;
        if n == 0 {
            return;
        }
        // Bound the number of moves as well as evaluations in case a discrete
        // simplex cycles entirely through cached designs.
        for _ in 0..self.limit {
            if self.samples.len() >= self.limit {
                break;
            }
            simplex.sort_by(|&a, &b| self.compare(a, b));
            let (best, worst) = (simplex[0], simplex[n]);
            let mut center = vec![0.0; self.bounds.len()];
            let mut diameter = 0.0_f32;
            for &i in &simplex {
                for (j, v) in self.samples[i].params.iter().enumerate() {
                    diameter = diameter.max((v - self.samples[best].params[j]).abs());
                }
            }
            if diameter <= self.config.tol_param {
                break;
            }
            for &i in &simplex[..n] {
                for (c, v) in center.iter_mut().zip(&self.samples[i].params) {
                    *c += v / n as f32;
                }
            }
            let w = self.samples[worst].params.clone();
            let along = |factor: f32| {
                center
                    .iter()
                    .zip(&w)
                    .map(|(c, v)| c + factor * (c - v))
                    .collect()
            };
            let previous = simplex.clone();
            let Some(r) = self.sample(along(1.0)) else {
                return;
            };
            if self.compare(r, best).is_lt() {
                let Some(e) = self.sample(along(2.0)) else {
                    return;
                };
                simplex[n] = if self.compare(e, r).is_lt() { e } else { r };
            } else if self.compare(r, simplex[n - 1]).is_lt() {
                simplex[n] = r;
            } else {
                let outside = self.compare(r, worst).is_lt();
                let Some(c) = self.sample(along(if outside { 0.5 } else { -0.5 })) else {
                    return;
                };
                if self.compare(c, if outside { r } else { worst }).is_lt() {
                    simplex[n] = c;
                } else {
                    for i in &mut simplex[1..] {
                        let x = self.samples[*i]
                            .params
                            .iter()
                            .zip(&self.samples[best].params)
                            .map(|(a, b)| (a + b) * 0.5)
                            .collect();
                        let Some(shrunk) = self.sample(x) else { return };
                        *i = shrunk;
                    }
                }
            }
            // A cache hit can still improve the simplex. Stop on a collapsed grid
            // simplex or a repeated vertex set, even if budget remains.
            if simplex == previous {
                break;
            }
        }
    }

    fn report(self) -> SolveReport {
        let initial = &self.samples[0];
        let best = &self.samples[self.best];
        let param_map = |e: &DesignEvaluation| {
            self.bounds
                .iter()
                .zip(&e.params)
                .map(|(b, &v)| (b.name.clone(), v))
                .collect()
        };
        let mut feasible: Vec<_> = self.samples.iter().filter(|e| e.all_passed).collect();
        feasible.sort_by(|a, b| {
            a.mass_g
                .total_cmp(&b.mass_g)
                .then_with(|| b.min_sf.total_cmp(&a.min_sf))
        });
        let mut high = f32::NEG_INFINITY;
        feasible.retain(|e| {
            let keep = e.min_sf > high;
            high = high.max(e.min_sf);
            keep
        });
        let count = self.config.pareto_samples.min(feasible.len());
        let pareto_frontier = (0..count)
            .map(|i| {
                let e = feasible[i * (feasible.len() - 1) / (count - 1).max(1)];
                ParetoPoint {
                    params: e.params.clone(),
                    param_map: param_map(e),
                    mass_g: e.mass_g,
                    min_sf: e.min_sf,
                    est_cost_eur: e.est_cost_eur,
                    all_passed: true,
                    is_recommended: i == 0,
                }
            })
            .collect();
        let history = self
            .samples
            .iter()
            .enumerate()
            .map(|(iter, e)| SolveIteration {
                iter,
                params: e.params.clone(),
                mass_g: e.mass_g,
                min_sf: e.min_sf,
                violation_l2: e.violation_l2,
                all_passed: e.all_passed,
            })
            .collect();
        let constraints_fixed = initial
            .constraints
            .iter()
            .zip(&best.constraints)
            .filter(|(a, b)| !a.passed && b.passed && a.code == b.code && a.name == b.name)
            .count();
        let delta = |a: f32, b: f32| {
            if a == 0.0 {
                0.0
            } else {
                100.0 * (b - a) / a.abs()
            }
        };
        let evaluations_used = self.samples.len();
        let status = if best.all_passed {
            "Feasible"
        } else {
            "No feasible design found"
        };
        SolveReport {
            converged: best.all_passed,
            initial: initial.clone(),
            best: best.clone(),
            best_param_map: param_map(best),
            mass_delta_pct: delta(initial.mass_g, best.mass_g),
            sf_delta_pct: delta(initial.min_sf, best.min_sf),
            constraints_fixed,
            evaluations_used,
            history,
            pareto_frontier,
            summary: format!(
                "{status} in {evaluations_used} evaluations. Mass {:.3} g, SF {:.3}, {constraints_fixed} constraints fixed.",
                best.mass_g, best.min_sf
            ),
        }
    }
}

/// Optimize a deterministic evaluator in declaration order. Return the same constraint
/// codes and names in the same order on every call, including satisfied constraints.
/// Supply explicit pass flags. Negative margins and invalid measurements veto a pass.
/// The solver fills in params and recomputes violation_l2 from negative margins.
///
/// # Panics
/// The budget must allow the initial evaluation. Bounds must be finite and ordered,
/// contain the initial value and have nonnegative steps.
pub fn solve_parametric_design(
    bounds: &[ParamBound],
    config: &SolveConfig,
    evaluate: impl FnMut(&[f32]) -> DesignEvaluation,
) -> SolveReport {
    assert!(
        config.max_evaluations > 0,
        "initial evaluation requires a positive budget"
    );
    assert!(
        bounds.iter().all(|b| b.span().is_finite()
            && b.min <= b.initial
            && b.initial <= b.max
            && b.step.is_finite()
            && b.step >= 0.0),
        "invalid parameter bounds"
    );
    let budget = config.max_evaluations;
    let mut search = Search {
        bounds,
        config,
        evaluate,
        samples: Vec::new(),
        best: 0,
        limit: (budget / 3).max(1),
        scales: Vec::new(),
    };
    search.sample(bounds.iter().map(|b| b.initial).collect());
    if !bounds.is_empty() && budget > 1 {
        search.screen();
        search.limit = budget - budget / 3;
        search.descend();
        // Keep room for a final one-tick sweep, including integer-valued parameters.
        search.limit = budget - (2 * bounds.len()).min(budget / 6);
        search.polish();
        search.limit = budget;
        for (j, b) in bounds.iter().enumerate() {
            let i = search.best;
            let x = search.samples[i].params[j];
            let h = b.step.max(config.tol_param);
            search.axis(i, j, x - h);
            search.axis(i, j, x + h);
        }
    }
    search.report()
}

/// Vary the thickness of a rectangular cantilever with an SF >= 2 root stress check.
pub fn solve_cantilever_bracket_demo() -> SolveReport {
    let bound = ParamBound {
        name: "wall".into(),
        label: "Bracket wall".into(),
        unit: "mm".into(),
        initial: 5.0,
        min: 2.0,
        max: 14.0,
        step: 0.05,
    };
    let spec = CantileverAdjointSpec::default();
    // Select the load for SF = 0.85 at the unmodified wall thickness.
    let load_n = spec.yield_mpa * spec.width_mm * f64::from(bound.initial).powi(2)
        / (6.0 * spec.length_mm * 0.85);
    solve_parametric_design(&[bound], &SolveConfig::default(), |x| {
        let beam = solve_cantilever_adjoint(&CantileverAdjointSpec {
            height_mm: x[0] as f64,
            load_n,
            ..spec
        });
        let sf = beam.safety_factor as f32;
        let mass_g = beam.mass_g as f32;
        DesignEvaluation {
            params: x.to_vec(),
            mass_g,
            est_cost_eur: mass_g * 0.03,
            min_sf: sf,
            peak_temp_c: None,
            modal_f1_hz: None,
            constraints: vec![ConstraintMargin {
                code: "#STRESS!".into(),
                name: "Root bending SF".into(),
                measured: sf,
                limit: 2.0,
                margin: sf - 2.0,
                passed: sf >= 2.0,
            }],
            all_passed: sf >= 2.0,
            violation_l2: (2.0 - sf).max(0.0),
            gradients_obj: Some(vec![beam.d_mass_dh as f32]),
        }
    })
}

/// CLI table of the sampled nondominated set, marking its lightest feasible design.
pub fn format_pareto_ascii(report: &SolveReport) -> String {
    let mut out = String::from("    Mass (g)    Min SF  Cost (EUR)  Parameters\n");
    for p in &report.pareto_frontier {
        let mark = if p.is_recommended { '*' } else { ' ' };
        let _ = write!(
            out,
            "{mark} {:>10.3} {:>9.3} {:>11.2} ",
            p.mass_g, p.min_sf, p.est_cost_eur
        );
        for (name, value) in &p.param_map {
            let _ = write!(out, " {name}={value}");
        }
        out.push('\n');
    }
    if report.pareto_frontier.is_empty() {
        out.push_str("No Pareto samples.\n");
    } else {
        out.push_str("* Lightest feasible design\n");
    }
    out
}
