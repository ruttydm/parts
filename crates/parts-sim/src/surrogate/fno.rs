//! One spectral block on periodic scalar grids, x varying fastest. The
//! half-plane stores one member of each conjugate pair. DC occurs once.
//! Even Nyquist modes are deliberately excluded from the low-pass filter.
#![forbid(unsafe_code)]
use super::tensor::{Activation, AdamW, Dense, Init, SplitMix64, cosine_lr};

const C: usize = 3;
type Channels = [f32; C];

#[derive(Debug, Clone)]
struct Mode {
    // exp(-i k·x), stored as (real, imaginary)
    phase: Vec<[f32; 2]>,
    multiplicity: f32,
}

impl Mode {
    fn dft(&self, x: &[Channels]) -> [Channels; 2] {
        let mut re = [0.0; C];
        let mut im = [0.0; C];
        for (v, &[a, b]) in x.iter().zip(&self.phase) {
            for j in 0..C {
                re[j] += a * v[j];
                im[j] += b * v[j];
            }
        }
        [re, im]
    }

    fn add_idft(&self, y: &mut [Channels], [re, im]: [Channels; 2]) {
        let scale = self.multiplicity / y.len() as f32;
        for (v, &[a, b]) in y.iter_mut().zip(&self.phase) {
            for j in 0..C {
                v[j] += scale * (a * re[j] + b * im[j]);
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Fno {
    lift: Dense,
    skip: Dense,
    project: Dense,
    modes: Vec<Mode>,
    spectral: Vec<f32>,
    input_scale: f32,
    output_scale: f32,
}

struct Tape {
    input: Vec<Channels>,
    hidden: Vec<Channels>,
    derivative: Vec<Channels>,
    y: Vec<f32>,
}

struct Grad {
    lift: AdamW,
    skip: AdamW,
    project: AdamW,
    spectral: AdamW,
}

impl Fno {
    /// Set ny=1 for a line. k_max is inclusive on both frequency axes.
    pub fn new(nx: usize, ny: usize, k_max: usize, seed: u64) -> Result<Self, String> {
        if nx < 2 || ny == 0 || k_max > (nx - 1) / 2 || (ny > 1 && k_max > (ny - 1) / 2) {
            return Err("invalid grid or aliased Fourier modes".into());
        }
        let ky_max = if ny == 1 { 0 } else { k_max };
        let count = (2 * k_max + 1)
            .checked_mul(ky_max)
            .and_then(|n| n.checked_add(k_max + 1));
        if count
            .and_then(|m| m.checked_mul(nx)?.checked_mul(ny))
            .is_none_or(|n| n > 16_777_216)
        {
            return Err("Fourier plan too large".into());
        }
        let mut modes = Vec::new();
        let k = k_max as isize;
        for ky in 0..=ky_max {
            for kx in (if ky == 0 { 0 } else { -k })..=k {
                let phase = (0..nx * ny)
                    .map(|p| {
                        let angle = -std::f64::consts::TAU
                            * (kx as f64 * (p % nx) as f64 / nx as f64
                                + ky as f64 * (p / nx) as f64 / ny as f64);
                        let (sin, cos) = angle.sin_cos();
                        [cos as f32, sin as f32]
                    })
                    .collect();
                modes.push(Mode {
                    phase,
                    multiplicity: if kx == 0 && ky == 0 { 1.0 } else { 2.0 },
                });
            }
        }
        let mut rng = SplitMix64(seed);
        let spectral = (0..modes.len() * 2 * C * C)
            .map(|_| Init::Xavier.weight(C, C, &mut rng) * 0.5)
            .collect();
        Ok(Self {
            lift: Dense::new(1, C, Init::He, &mut rng),
            skip: Dense::new(C, C, Init::Xavier, &mut rng),
            project: Dense::new(C, 1, Init::Xavier, &mut rng),
            modes,
            spectral,
            input_scale: 1.0,
            output_scale: 1.0,
        })
    }

    fn forward(&self, x: &[f32]) -> Tape {
        let n = x.len();
        let mut input = vec![[0.0; C]; n];
        let mut hidden = input.clone();
        let mut derivative = input.clone();
        let mut y = vec![0.0; n];
        for i in 0..n {
            self.lift.forward(&[x[i] / self.input_scale], &mut input[i]);
            self.skip.forward(&input[i], &mut hidden[i]);
        }
        for (mode, w) in self
            .modes
            .iter()
            .zip(self.spectral.as_chunks::<{ 2 * C * C }>().0)
        {
            let [u, v] = mode.dft(&input);
            let mut z = [[0.0; C]; 2];
            for i in 0..C {
                for j in 0..C {
                    let k = 2 * (i * C + j);
                    z[0][i] += w[k] * u[j] - w[k + 1] * v[j];
                    z[1][i] += w[k] * v[j] + w[k + 1] * u[j];
                }
            }
            mode.add_idft(&mut hidden, z);
        }
        for i in 0..n {
            for j in 0..C {
                (hidden[i][j], derivative[i][j]) = Activation::Gelu.eval(hidden[i][j]);
            }
            self.project.forward(&hidden[i], &mut y[i..=i]);
        }
        Tape {
            input,
            hidden,
            derivative,
            y,
        }
    }

    fn backward(&self, x: &[f32], target: &[f32], g: &mut Grad) {
        let t = self.forward(x);
        let n = x.len();
        let mut dh = vec![[0.0; C]; n];
        let mut dx = dh.clone();
        for i in 0..n {
            let dy = t.y[i] - target[i] / self.output_scale;
            self.project
                .backward(&t.hidden[i], &[dy], &mut dh[i], &mut g.project.grad);
            for j in 0..C {
                dh[i][j] *= t.derivative[i][j];
            }
            self.skip
                .backward(&t.input[i], &dh[i], &mut dx[i], &mut g.skip.grad);
        }
        for ((mode, w), dw) in self
            .modes
            .iter()
            .zip(self.spectral.as_chunks::<{ 2 * C * C }>().0)
            .zip(g.spectral.grad.as_chunks_mut::<{ 2 * C * C }>().0)
        {
            let [u, v] = mode.dft(&t.input);
            let [a, b] = mode.dft(&dh);
            let scale = mode.multiplicity / n as f32;
            let mut adj = [[0.0; C]; 2];
            for i in 0..C {
                for j in 0..C {
                    let k = 2 * (i * C + j);
                    // dR = dy * conj(x), dx = Rᴴ dy. add_idft applies
                    // multiplicity/N once on the latter path.
                    dw[k] += scale * (a[i] * u[j] + b[i] * v[j]);
                    dw[k + 1] += scale * (b[i] * u[j] - a[i] * v[j]);
                    adj[0][j] += w[k] * a[i] + w[k + 1] * b[i];
                    adj[1][j] += w[k] * b[i] - w[k + 1] * a[i];
                }
            }
            mode.add_idft(&mut dx, adj);
        }
        for (i, d) in dx.iter().enumerate() {
            self.lift
                .backward(&[x[i] / self.input_scale], d, &mut [0.0], &mut g.lift.grad);
        }
    }

    fn valid(&self, x: &[f32]) -> bool {
        x.len() == self.modes[0].phase.len() && x.iter().all(|v| v.is_finite())
    }

    /// Fit with full-batch AdamW on RMS-normalized pairs.
    pub fn fit(
        &mut self,
        pairs: &[(Vec<f32>, Vec<f32>)],
        epochs: usize,
        lr: f32,
    ) -> Result<(), String> {
        if pairs.is_empty()
            || epochs == 0
            || !lr.is_finite()
            || lr <= 0.0
            || pairs.iter().any(|(x, y)| !self.valid(x) || !self.valid(y))
        {
            return Err("invalid FNO training data or schedule".into());
        }
        let count = (pairs.len() * pairs[0].0.len()) as f64;
        type Select = fn(&(Vec<f32>, Vec<f32>)) -> &Vec<f32>;
        let rms = |f: Select| {
            (pairs
                .iter()
                .flat_map(f)
                .map(|&v| f64::from(v).powi(2))
                .sum::<f64>()
                / count)
                .sqrt()
                .max(1e-12) as f32
        };
        self.input_scale = rms(|p| &p.0);
        self.output_scale = rms(|p| &p.1);
        let mut g = Grad {
            lift: self.lift.optimizer(),
            skip: self.skip.optimizer(),
            project: self.project.optimizer(),
            spectral: AdamW::new(self.spectral.len()),
        };
        for epoch in 0..epochs {
            for (x, y) in pairs {
                self.backward(x, y, &mut g);
            }
            let rate = cosine_lr(lr, epoch, epochs);
            let scale = 1.0 / count as f32;
            g.lift.step(self.lift.weights(), scale, rate, 1e-5);
            g.skip.step(self.skip.weights(), scale, rate, 1e-5);
            g.project.step(self.project.weights(), scale, rate, 1e-5);
            g.spectral.step(&mut self.spectral, scale, rate, 1e-5);
        }
        self.predict(&pairs[0].0).map(|_| ())
    }

    pub fn predict(&self, x: &[f32]) -> Result<Vec<f32>, String> {
        if !self.valid(x) {
            return Err("invalid FNO grid".into());
        }
        let mut out = self.forward(x).y;
        for v in &mut out {
            *v *= self.output_scale;
            if !v.is_finite() {
                return Err("non-finite FNO output".into());
            }
        }
        Ok(out)
    }
}
