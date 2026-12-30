//! Power spectrum of the complete impulse, including its initial transient.
#![forbid(unsafe_code)]

use super::SAMPLE_RATE_HZ;
use std::f64::consts::TAU;

/// In-place radix-2 FFT on zero-padded real samples. Do not taper away the
/// attack, which carries much of the energy for highly damped materials.
fn fft(samples: &[f32]) -> Vec<(f64, f64)> {
    let n = samples.len().max(2).next_power_of_two();
    let mut bins = vec![(0., 0.); n];
    for (i, &v) in samples.iter().enumerate() {
        bins[i.reverse_bits() >> (usize::BITS - n.trailing_zeros())].0 = f64::from(v);
    }
    let mut width = 2;
    while width <= n {
        let (sin, cos) = (-TAU / width as f64).sin_cos();
        for group in bins.chunks_exact_mut(width) {
            let (left, right) = group.split_at_mut(width / 2);
            let (mut re, mut im) = (1., 0.);
            for (a, b) in left.iter_mut().zip(right) {
                let x = re * b.0 - im * b.1;
                let y = im * b.0 + re * b.1;
                *b = (a.0 - x, a.1 - y);
                *a = (a.0 + x, a.1 + y);
                (re, im) = (re * cos - im * sin, re * sin + im * cos);
            }
        }
        width *= 2;
    }
    bins
}

/// Power centroid, strongest non-DC bin and approximate sharpness in acum.
/// The 24 Bark band loudness proxy lacks SPL calibration and masking.
pub(super) fn descriptors(samples: &[f32]) -> (f64, f64, f64) {
    let bins = fft(samples);
    let df = f64::from(SAMPLE_RATE_HZ) / bins.len() as f64;
    let (mut peak, mut dominant, mut total, mut moment) = (0., 0., 0., 0.);
    let mut bands = [0.; 24];
    for (i, &(x, y)) in bins.iter().enumerate().take(bins.len() / 2 + 1).skip(1) {
        let f = i as f64 * df;
        let power = x * x + y * y;
        if power > peak {
            (peak, dominant) = (power, f);
        }
        total += power;
        moment += f * power;
        let bark = 13. * (0.00076 * f).atan() + 3.5 * (f / 7500.).powi(2).atan();
        bands[(bark as usize).min(23)] += power;
    }
    let (mut loudness, mut weighted) = (0., 0.);
    for (i, energy) in bands.iter().enumerate() {
        let z = i as f64 + 0.5;
        let g = if z <= 15.8 {
            1.
        } else {
            0.15 * (0.42 * (z - 15.8)).exp() + 0.85
        };
        let specific = energy.powf(0.23);
        loudness += specific;
        weighted += specific * g * z;
    }
    if total == 0. {
        return (0., 0., 0.);
    }
    (moment / total, dominant, 0.11 * weighted / loudness)
}
