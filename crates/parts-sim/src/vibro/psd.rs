//! Coherent, common-base excitation. Each mode contributes a signed
//! complex absolute acceleration transfer before squaring the sum.
use super::{FatigueReport, FatigueSpec, SpectralMoments, VIBE_PSD, positive, spectral_fatigue};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub enum PsdProfile {
    /// GSFC-STD-7000B Table 2.4-3, component qualification up to 22.7 kg.
    #[default]
    NasaGevs,
    /// Screening envelope scaled to 6.8 g RMS from Falcon9Mpe. The scale
    /// factor is a design assumption, not a SpaceX qualification requirement.
    Falcon9Payload,
    /// Falcon User's Guide (May 2025), Table 5-10, PAF MPE P95/50.
    Falcon9Mpe,
    /// MIL-STD-810H, 514.8C-VIII, unknown orientation, composite wheeled.
    MilStd810HTruck,
    /// Ascending positive (Hz, g²/Hz) breakpoints. Zero outside the band.
    Custom(Vec<(f64, f64)>),
}

impl PsdProfile {
    pub fn breakpoints(&self) -> Vec<(f64, f64)> {
        match self {
            Self::NasaGevs => vec![(20., 0.026), (50., 0.16), (800., 0.16), (2000., 0.026)],
            Self::Falcon9Mpe => vec![
                (20., 0.0044),
                (100., 0.0044),
                (300., 0.01),
                (700., 0.01),
                (800., 0.03),
                (925., 0.03),
                (2000., 0.00644),
            ],
            Self::Falcon9Payload => {
                let mut points = Self::Falcon9Mpe.breakpoints();
                let scale = 6.8_f64.powi(2) / area(&points);
                for (_, p) in &mut points {
                    *p *= scale;
                }
                points
            }
            Self::MilStd810HTruck => vec![
                (5., 0.12765),
                (6., 0.12926),
                (7., 0.3),
                (8., 0.3),
                (9., 0.1),
                (12., 0.1),
                (14., 0.15),
                (16., 0.15),
                (19., 0.04),
                (90., 0.006),
                (125., 0.004),
                (190., 0.004),
                (211., 0.006),
                (440., 0.006),
                (500., 0.00204),
            ],
            Self::Custom(points) => points.clone(),
        }
    }

    pub fn rms_g(&self) -> Result<f64, &'static str> {
        let points = self.breakpoints();
        validate_curve(&points)?;
        let rms = area(&points).sqrt();
        if !positive(&[rms]) {
            return Err("PSD area outside numerical range");
        }
        Ok(rms)
    }
}

pub(super) fn validate_curve(p: &[(f64, f64)]) -> Result<(), &'static str> {
    if p.len() < 2
        || p.iter().any(|&(f, y)| !positive(&[f, y]))
        || p.windows(2).any(|w| w[0].0 >= w[1].0)
    {
        return Err("Expected positive finite values at strictly increasing positive frequencies");
    }
    Ok(())
}

fn area(p: &[(f64, f64)]) -> f64 {
    p.windows(2)
        .map(|w| {
            let (f, y) = w[0];
            let width = (w[1].0 / f).ln();
            let z = width + (w[1].1 / y).ln();
            // Integral of y*(x/f)^s, with z=(1+s)*ln(f_end/f).
            f * y * width * if z == 0. { 1. } else { z.exp_m1() / z }
        })
        .sum()
}

pub(super) fn interpolate(p: &[(f64, f64)], f: f64) -> f64 {
    if f < p[0].0 || f > p[p.len() - 1].0 {
        return 0.;
    }
    let i = p.partition_point(|&(x, _)| x < f);
    if p[i].0 == f {
        return p[i].1;
    }
    let (a, y) = p[i - 1];
    let (b, z) = p[i];
    y * (z / y).powf((f / a).ln() / (b / a).ln())
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct VibroMode {
    pub frequency_hz: f64,
    pub q: f64,
    /// Signed modal acceleration participation at the response point.
    pub participation: f64,
    /// Signed co-located uniaxial bending stress per g of modal response.
    pub stress_mpa_per_g: f64,
}

impl VibroMode {
    /// Unit-participation (1+i r/Q)/(1-r²+i r/Q), real and imaginary parts.
    pub fn transfer(self, f_hz: f64) -> (f64, f64) {
        let r = f_hz / self.frequency_hz;
        let x = 1. - r * r;
        let y = r / self.q;
        let denom = x * x + y * y;
        ((x + y * y) / denom, -r * r * y / denom)
    }

    pub fn transfer_squared(self, f_hz: f64) -> f64 {
        let (re, im) = self.transfer(f_hz);
        re * re + im * im
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PsdReport {
    pub input_rms_g: f64,
    pub response_rms_g: f64,
    /// Per-oscillator Miles reference before participation weighting.
    pub miles_rms_g: Vec<f64>,
    pub acceleration: SpectralMoments,
    pub stress: SpectralMoments,
    /// 3σ of a signed uniaxial Gaussian stress, whose magnitude is von Mises.
    pub peak_von_mises_mpa: f64,
    pub fatigue: FatigueReport,
    /// (Representative Hz, RMS m/s), disjoint bands up to 1/12 octave wide.
    pub velocity_bands: Vec<(f64, f64)>,
    pub diagnostics: Vec<String>,
}

pub fn miles_rms_g(frequency_hz: f64, q: f64, psd_g2_per_hz: f64) -> f64 {
    (PI / 2. * frequency_hz * q * psd_g2_per_hz).sqrt()
}

// Positive abscissas and weights of eight-point Gauss-Legendre quadrature.
const GAUSS: [(f64, f64); 4] = [
    (0.1834346424956498, 0.362683783378362),
    (0.525532409916329, 0.3137066458778873),
    (0.7966664774136267, 0.2223810344533745),
    (0.9602898564975363, 0.1012285362903763),
];

pub fn solve_psd(
    profile: &PsdProfile,
    modes: &[VibroMode],
    sn: FatigueSpec,
) -> Result<PsdReport, &'static str> {
    let input_rms_g = profile.rms_g()?;
    let p = profile.breakpoints();
    let lo = p[0].0;
    let hi = p[p.len() - 1].0;
    if modes.is_empty()
        || modes.iter().any(|m| {
            !positive(&[m.frequency_hz, m.q])
                || !m.participation.is_finite()
                || !m.stress_mpa_per_g.is_finite()
        })
    {
        return Err("Expected finite modes with positive frequency and Q");
    }
    let mut edges: Vec<_> = p.iter().map(|x| x.0).collect();
    let mut miles = Vec::new();
    for m in modes {
        let f = m.frequency_hz;
        miles.push(miles_rms_g(f, m.q, interpolate(&p, f)));
        // Resolve even very narrow poles, including tails entering at an edge.
        let mut delta = f / (2. * m.q);
        if delta == 0. || f + delta == f {
            return Err("Unresolvable modal bandwidth");
        }
        if (lo..hi).contains(&f) {
            edges.push(f);
        }
        while delta < hi.max(f) {
            for x in [f - delta, f + delta] {
                if x > lo && x < hi {
                    edges.push(x);
                }
            }
            delta *= 2.;
        }
    }
    let count = ((hi.log2() - lo.log2()) * 12.).ceil().max(1.) as usize;
    for i in 1..count {
        edges.push(lo * 2_f64.powf(i as f64 / 12.));
    }
    edges.sort_by(f64::total_cmp);
    edges.dedup();
    let mut acceleration = SpectralMoments::default();
    let mut stress = SpectralMoments::default();
    let mut velocity_bands = Vec::new();
    for pair in edges.windows(2) {
        let half = (pair[1] - pair[0]) / 2.;
        let mid = pair[0] + half;
        let mut velocity_squared = 0.;
        let mut weighted_frequency = 0.;
        for (x, w) in GAUSS {
            for f in [mid - half * x, mid + half * x] {
                let mut acc = [0.; 2];
                let mut sigma = [0.; 2];
                for m in modes {
                    let (re, im) = m.transfer(f);
                    for (i, h) in [re, im].into_iter().enumerate() {
                        let gain = m.participation * h;
                        acc[i] += gain;
                        sigma[i] += gain * m.stress_mpa_per_g;
                    }
                }
                let base = half * w * interpolate(&p, f);
                let power = base * (acc[0] * acc[0] + acc[1] * acc[1]);
                acceleration.accumulate(f, power);
                stress.accumulate(f, base * (sigma[0] * sigma[0] + sigma[1] * sigma[1]));
                let dv = power * (9.80665 / (TAU * f)).powi(2);
                velocity_squared += dv;
                weighted_frequency += f * dv;
            }
        }
        if velocity_squared > 0. {
            velocity_bands.push((
                weighted_frequency / velocity_squared,
                velocity_squared.sqrt(),
            ));
        }
    }
    let fatigue = spectral_fatigue(stress, sn)?;
    let peak_von_mises_mpa = 3. * stress.m0.sqrt();
    let response_rms_g = acceleration.m0.sqrt();
    if ![
        response_rms_g,
        acceleration.m1,
        acceleration.m2,
        acceleration.m4,
        peak_von_mises_mpa,
    ]
    .iter()
    .chain(&miles)
    .all(|x| x.is_finite())
    {
        return Err("Modal response outside numerical range");
    }
    let mut diagnostics = Vec::new();
    if peak_von_mises_mpa > sn.allowable_mpa
        || fatigue.dirlik_damage >= 1.
        || fatigue.steinberg_damage >= 1.
    {
        diagnostics.push(VIBE_PSD.to_owned());
    }
    Ok(PsdReport {
        input_rms_g,
        response_rms_g,
        miles_rms_g: miles,
        acceleration,
        stress,
        peak_von_mises_mpa,
        fatigue,
        velocity_bands,
        diagnostics,
    })
}
