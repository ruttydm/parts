//! Row-major transforms. Forward uses exp(-i 2πkn/N), inverse divides by N.
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;
use std::ops::{Add, Div, Mul, Sub};

#[derive(Clone, Copy, Default, Debug, PartialEq, Serialize, Deserialize)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    pub fn cis(phase: f64) -> Self {
        let (im, re) = phase.sin_cos();
        Self { re, im }
    }

    pub fn norm_sq(self) -> f64 {
        self.re * self.re + self.im * self.im
    }

    pub(crate) fn finite(self) -> bool {
        self.re.is_finite() && self.im.is_finite()
    }
}

impl Add for Complex {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self::new(self.re + b.re, self.im + b.im)
    }
}
impl Sub for Complex {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self::new(self.re - b.re, self.im - b.im)
    }
}
impl Mul for Complex {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        Self::new(
            self.re * b.re - self.im * b.im,
            self.re * b.im + self.im * b.re,
        )
    }
}
impl Mul<f64> for Complex {
    type Output = Self;
    fn mul(self, b: f64) -> Self {
        Self::new(self.re * b, self.im * b)
    }
}
impl Div for Complex {
    type Output = Self;
    fn div(self, b: Self) -> Self {
        self * Self::new(b.re, -b.im) * b.norm_sq().recip()
    }
}

struct Plan {
    roots: Vec<Complex>,
    swaps: Vec<(usize, usize)>,
    inverse: bool,
}

impl Plan {
    fn new(n: usize, inverse: bool) -> Self {
        let angle = if inverse { TAU } else { -TAU } / n as f64;
        let roots = (0..n / 2).map(|k| Complex::cis(angle * k as f64)).collect();
        let swaps = (1..n)
            .filter_map(|i| {
                let j = i.reverse_bits() >> (usize::BITS - n.ilog2());
                (i < j).then_some((i, j))
            })
            .collect();
        Self {
            roots,
            swaps,
            inverse,
        }
    }

    fn apply(&self, x: &mut [Complex]) {
        for &(i, j) in &self.swaps {
            x.swap(i, j);
        }
        let mut half = 1;
        while half < x.len() {
            let stride = x.len() / (2 * half);
            for chunk in x.chunks_exact_mut(2 * half) {
                let (left, right) = chunk.split_at_mut(half);
                for i in 0..half {
                    let t = right[i] * self.roots[i * stride];
                    right[i] = left[i] - t;
                    left[i] = left[i] + t;
                }
            }
            half *= 2;
        }
        if self.inverse {
            let scale = 1. / x.len() as f64;
            for v in x {
                *v = *v * scale;
            }
        }
    }
}

pub fn fft_1d(data: &mut [Complex], inverse: bool) -> Result<(), &'static str> {
    if !data.len().is_power_of_two() {
        return Err("#REF! Expected a radix-2 length");
    }
    Plan::new(data.len(), inverse).apply(data);
    Ok(())
}

pub fn fft_2d(
    data: &mut [Complex],
    width: usize,
    height: usize,
    inverse: bool,
) -> Result<(), &'static str> {
    if !width.is_power_of_two()
        || !height.is_power_of_two()
        || width.checked_mul(height) != Some(data.len())
    {
        return Err("#REF! Expected a rectangular radix-2 field");
    }
    let rows = Plan::new(width, inverse);
    for row in data.chunks_exact_mut(width) {
        rows.apply(row);
    }
    let columns = Plan::new(height, inverse);
    let mut column = vec![Complex::default(); height];
    for x in 0..width {
        for y in 0..height {
            column[y] = data[y * width + x];
        }
        columns.apply(&mut column);
        for y in 0..height {
            data[y * width + x] = column[y];
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Propagation {
    AngularSpectrum,
    Fresnel,
}

/// In-place propagation on a periodic, square-pixel grid. Pad the field to
/// avoid wrap-around. Only forward distances are allowed for evanescent modes.
pub fn propagate(
    field: &mut [Complex],
    width: usize,
    height: usize,
    pitch_m: f64,
    wavelength_m: f64,
    distance_m: f64,
    method: Propagation,
) -> Result<(), &'static str> {
    if !super::positive(&[pitch_m, wavelength_m])
        || !distance_m.is_finite()
        || distance_m < 0.
        || !field.iter().all(|v| v.finite())
    {
        return Err("#REF! Invalid propagation parameters");
    }
    fft_2d(field, width, height, false)?;
    let k = TAU / wavelength_m;
    let freq = |i: usize, n: usize| TAU * i.min(n - i) as f64 / (n as f64 * pitch_m);
    for (i, v) in field.iter_mut().enumerate() {
        let kt2 = freq(i % width, width).powi(2) + freq(i / width, height).powi(2);
        let kz2 = k * k - kt2;
        *v = match method {
            Propagation::AngularSpectrum if kz2 < 0. => *v * (-distance_m * (-kz2).sqrt()).exp(),
            Propagation::AngularSpectrum => *v * Complex::cis(distance_m * kz2.sqrt()),
            Propagation::Fresnel => *v * Complex::cis(distance_m * (k - kt2 / (2. * k))),
        };
    }
    fft_2d(field, width, height, true)
}
