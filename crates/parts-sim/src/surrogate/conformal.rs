//! Design-level split conformal calibration. Each scalar band has marginal
//! coverage. The field score is the largest error on a sampled vertex set.
//! These are pre-abstention statistics, not conditional safety guarantees.
#![forbid(unsafe_code)]
use super::deeponet::{DeepONet, Heads, Point, Sample};

#[derive(Clone, Debug)]
pub(super) struct Calibration {
    pub radius: Heads,
    pub field_radius: f32,
    pub spread_limit: Heads,
    pub field_limit: f32,
}

pub(super) struct Estimate {
    pub mean: Heads,
    pub std: Heads,
    pub field: Vec<f32>,
    pub field_std: f32,
}

pub(super) fn estimate(models: &[DeepONet; 3], x: &[f32], points: &[Point]) -> Estimate {
    let [a, b, c] = models.each_ref().map(|m| m.predict(x, points));
    let mut mean = [0.0; 5];
    let mut std = [0.0; 5];
    for i in 0..5 {
        (mean[i], std[i]) = moments(a.0[i], b.0[i], c.0[i]);
    }
    let mut field = a.1;
    let mut field_std = 0.0f32;
    for ((v, u), w) in field.iter_mut().zip(b.1).zip(c.1) {
        let (m, s) = moments(*v, u, w);
        *v = m;
        field_std = field_std.max(s);
    }
    Estimate {
        mean,
        std,
        field,
        field_std,
    }
}

#[inline]
fn moments(a: f32, b: f32, c: f32) -> (f32, f32) {
    let m = (a + b + c) / 3.0;
    let var = ((a - m) * (a - m) + (b - m) * (b - m) + (c - m) * (c - m)) * 0.5;
    (m, var.sqrt())
}

/// ceil(0.9 * (n + 1)), one-based. At least nine scores are required.
fn quantile(mut scores: Vec<f32>) -> f32 {
    let index = (9 * (scores.len() + 1)).div_ceil(10) - 1;
    scores.select_nth_unstable_by(index, f32::total_cmp);
    scores[index]
}

impl Calibration {
    pub fn fit(models: &[DeepONet; 3], train: &[Sample], samples: &[Sample]) -> Self {
        // Calibrate ONE maximum over the standardized head spreads. Five
        // separate 90% gates would compound their false-abstention rates.
        // Freeze the scales on the training set before scoring calibration.
        let mut scales = [0.0f64; 5];
        for s in train {
            let e = estimate(models, &s.x, &[]);
            for (sum, std) in scales.iter_mut().zip(e.std) {
                *sum += f64::from(std).powi(2);
            }
        }
        let scales = scales.map(|sum| (sum / train.len() as f64).sqrt().max(1e-8) as f32);
        let mut errors: [Vec<f32>; 5] = Default::default();
        let mut spreads = Vec::new();
        let mut field_errors = Vec::new();
        let mut field_spreads = Vec::new();
        for s in samples {
            let coords: Vec<_> = s.field.iter().map(|p| p.0).collect();
            let e = estimate(models, &s.x, &coords);
            let mut spread = 0.0f32;
            for j in 0..5 {
                errors[j].push((e.mean[j] - s.y[j]).abs());
                spread = spread.max(e.std[j] / scales[j]);
            }
            spreads.push(spread);
            if !coords.is_empty() {
                field_errors.push(
                    e.field
                        .iter()
                        .zip(&s.field)
                        .map(|(p, (_, t))| (p - t).abs())
                        .fold(0.0, f32::max),
                );
                field_spreads.push(e.field_std);
            }
        }
        let limit = quantile(spreads);
        Self {
            radius: errors.map(quantile),
            field_radius: quantile(field_errors),
            spread_limit: scales.map(|s| s * limit),
            field_limit: quantile(field_spreads),
        }
    }

    pub fn rejects(&self, e: &Estimate) -> bool {
        e.field_std > self.field_limit
            || e.field.iter().any(|v| !v.is_finite())
            || (0..5).any(|i| {
                !e.mean[i].is_finite() || !e.std[i].is_finite() || e.std[i] > self.spread_limit[i]
            })
    }
}
