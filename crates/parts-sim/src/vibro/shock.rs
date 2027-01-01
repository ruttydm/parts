//! Smallwood (1981) ramp-invariant absolute acceleration, zero initial state.
//! The record is zero extended. The first residual extremum is evaluated
//! analytically, so low-frequency results need no arbitrary padding duration.
use super::{
    SRS_EXCEED, positive,
    psd::{interpolate, validate_curve},
};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum ShockPulse {
    HalfSine {
        peak_g: f64,
        duration_s: f64,
    },
    Haversine {
        peak_g: f64,
        duration_s: f64,
    },
    DampedSine {
        amplitude_g: f64,
        frequency_hz: f64,
        decay_per_s: f64,
        duration_s: f64,
    },
}

impl ShockPulse {
    pub fn sample(self, sample_rate_hz: f64) -> Result<Vec<f64>, &'static str> {
        let (amplitude, tau) = match self {
            Self::HalfSine { peak_g, duration_s } | Self::Haversine { peak_g, duration_s } => {
                (peak_g, duration_s)
            }
            Self::DampedSine {
                amplitude_g,
                frequency_hz,
                decay_per_s,
                duration_s,
            } => {
                if !positive(&[frequency_hz, decay_per_s]) || frequency_hz >= sample_rate_hz / 2. {
                    return Err("Invalid or aliased damped sinusoid");
                }
                (amplitude_g, duration_s)
            }
        };
        let n = (sample_rate_hz * tau).ceil();
        if !positive(&[tau, sample_rate_hz])
            || !amplitude.is_finite()
            || !(2.0..=10_000_000.).contains(&n)
        {
            return Err("Pulse needs a finite amplitude and 2 to 10 million sample intervals");
        }
        Ok((0..=n as usize)
            .map(|i| {
                let t = i as f64 / sample_rate_hz;
                if t > tau {
                    return 0.;
                }
                amplitude
                    * match self {
                        Self::HalfSine { .. } => (PI * t / tau).sin(),
                        Self::Haversine { .. } => (PI * t / tau).sin().powi(2),
                        Self::DampedSine {
                            frequency_hz,
                            decay_per_s,
                            ..
                        } => (-decay_per_s * t).exp() * (TAU * t * frequency_hz).sin(),
                    }
            })
            .collect())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SrsSpec {
    pub sample_rate_hz: f64,
    pub min_hz: f64,
    pub max_hz: f64,
    pub bins_per_octave: u32,
    pub q: f64,
    /// Optional log-log upper bound (Hz, g) covering the full analysis band.
    pub limit_g: Vec<(f64, f64)>,
}

impl Default for SrsSpec {
    fn default() -> Self {
        Self {
            sample_rate_hz: 100000.,
            min_hz: 10.,
            max_hz: 10000.,
            bins_per_octave: 12,
            q: 10.,
            limit_g: Vec::new(),
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SmallwoodCoefficients {
    pub b0: f64,
    pub b1: f64,
    pub b2: f64,
    pub a1: f64,
    pub a2: f64,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SrsBin {
    pub frequency_hz: f64,
    pub max_abs_g: f64,
    pub limit_g: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SrsReport {
    pub bins: Vec<SrsBin>,
    pub max_limit_ratio: Option<f64>,
    pub diagnostics: Vec<String>,
}

struct Oscillator {
    coeff: SmallwoodCoefficients,
    decay: f64,
    angle: f64,
    stiffness: f64,
}

impl Oscillator {
    fn new(f: f64, rate: f64, q: f64) -> Result<Self, &'static str> {
        if !positive(&[rate, f, q]) || q <= 0.5 || f >= rate / 2. {
            return Err("SRS requires Q > 0.5 and frequencies strictly below Nyquist");
        }
        let step = TAU * (f / rate);
        let zeta = 0.5 / q;
        let decay = zeta * step;
        let angle = step * (1. - zeta * zeta).sqrt();
        if angle < 1e-12 {
            return Err("Unresolvable SRS frequency");
        }
        let e = (-decay).exp();
        let em1 = (-decay).exp_m1();
        // Keep 1-sinc and 1-cos accurate even when f << sample rate.
        let loss = if angle < 0.01 {
            angle.powi(2) * (1. / 6. - angle.powi(2) * (1. / 120. - angle.powi(2) / 5040.))
        } else {
            1. - angle.sin() / angle
        };
        let versine = 2. * (angle / 2.).sin().powi(2);
        let coeff = SmallwoodCoefficients {
            b0: -em1 + e * loss,
            b1: 2. * e * (versine - loss),
            b2: e * (em1 + loss),
            a1: -2. * e * angle.cos(),
            a2: e * e,
        };
        Ok(Self {
            coeff,
            decay,
            angle,
            stiffness: em1 * em1 + 2. * e * versine,
        })
    }

    fn peak(&self, record: &[f64]) -> f64 {
        let c = self.coeff;
        let (mut y, mut dy, mut x1, mut x2) = (0., 0., 0., 0.);
        let mut step = |x: f64| {
            // First-difference form of y[n] = sum(b*x) - a1*y[n-1] - a2*y[n-2].
            dy = c.a2 * dy - self.stiffness * y + c.b0 * x + c.b1 * x1 + c.b2 * x2;
            y += dy;
            x2 = x1;
            x1 = x;
            y
        };
        let mut peak = 0_f64;
        for &x in record {
            peak = peak.max(step(x).abs());
        }
        // After the final ramp to zero, y(t) = exp(-decay*t)(a cos + b sin)
        // in sample intervals. Every later extremum is smaller in magnitude.
        let a = step(0.);
        let b = (step(0.) * self.decay.exp() - a * self.angle.cos()) / self.angle.sin();
        let phase = (b.atan2(a) - self.decay.atan2(self.angle)).rem_euclid(PI);
        let extreme =
            (-self.decay * phase / self.angle).exp() * (a * phase.cos() + b * phase.sin());
        peak.max(a.abs()).max(extreme.abs())
    }
}

/// Denominator convention 1 + a1 z^-1 + a2 z^-2.
pub fn smallwood_coefficients(
    frequency_hz: f64,
    sample_rate_hz: f64,
    q: f64,
) -> Result<SmallwoodCoefficients, &'static str> {
    Ok(Oscillator::new(frequency_hz, sample_rate_hz, q)?.coeff)
}

/// Uniformly sampled base acceleration in g. Use at least ten samples per
/// shortest oscillator period to reduce missed peaks during the forcing.
pub fn smallwood_srs(record_g: &[f64], spec: &SrsSpec) -> Result<SrsReport, &'static str> {
    let lo = spec.min_hz;
    let hi = spec.max_hz;
    let resolution = f64::from(spec.bins_per_octave);
    let count = ((hi.log2() - lo.log2()) * resolution).ceil();
    if record_g.len() < 2
        || !record_g.iter().all(|x| x.is_finite())
        || !positive(&[lo, hi])
        || !(1.0..=100000.).contains(&count)
    {
        return Err("Expected finite shock history and a positive ascending SRS grid");
    }
    Oscillator::new(hi, spec.sample_rate_hz, spec.q)?;
    let limits = &spec.limit_g;
    let mut frequencies: Vec<_> = (0..count as usize)
        .map(|i| lo * 2_f64.powf(i as f64 / resolution))
        .filter(|&f| f < hi)
        .collect();
    frequencies.push(hi);
    if !limits.is_empty() {
        validate_curve(limits)?;
        if limits[0].0 > lo || limits[limits.len() - 1].0 < hi {
            return Err("SRS limit must cover the analysis band");
        }
        frequencies.extend(limits.iter().map(|p| p.0).filter(|&f| f > lo && f < hi));
        frequencies.sort_by(f64::total_cmp);
        frequencies.dedup();
    }
    let mut bins = Vec::new();
    let mut max_limit_ratio: Option<f64> = None;
    for frequency_hz in frequencies {
        let max_abs_g = Oscillator::new(frequency_hz, spec.sample_rate_hz, spec.q)?.peak(record_g);
        if !max_abs_g.is_finite() {
            return Err("SRS overflow");
        }
        let limit_g = (!limits.is_empty()).then(|| interpolate(limits, frequency_hz));
        if let Some(limit) = limit_g {
            let ratio = max_abs_g / limit;
            if !ratio.is_finite() {
                return Err("SRS limit ratio overflow");
            }
            max_limit_ratio = Some(max_limit_ratio.unwrap_or(0.).max(ratio));
        }
        bins.push(SrsBin {
            frequency_hz,
            max_abs_g,
            limit_g,
        });
    }
    let mut diagnostics = Vec::new();
    if max_limit_ratio.is_some_and(|ratio| ratio > 1.) {
        diagnostics.push(SRS_EXCEED.to_owned());
    }
    Ok(SrsReport {
        bins,
        max_limit_ratio,
        diagnostics,
    })
}
