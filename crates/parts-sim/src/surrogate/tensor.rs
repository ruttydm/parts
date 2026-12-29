//! Row-major dense kernels. Inference owns only weights. Gradients and
//! optimizer moments live separately and never enter a sidecar.
#![forbid(unsafe_code)]

#[derive(Clone, Copy, Debug)]
pub enum Activation {
    Gelu,
    Silu,
    Tanh,
}

impl Activation {
    /// Value and analytic derivative. GELU uses the tanh approximation.
    #[inline]
    pub fn eval(self, x: f32) -> (f32, f32) {
        match self {
            Self::Tanh => {
                let t = x.tanh();
                (t, 1.0 - t * t)
            }
            Self::Silu => {
                let s = 1.0 / (1.0 + (-x).exp());
                (x * s, s * (1.0 + x * (1.0 - s)))
            }
            Self::Gelu => {
                let a = 0.797_884_6;
                let b = 0.044715 * x * x;
                let t = (a * x * (1.0 + b)).tanh();
                let s = 0.5 * (1.0 + t);
                (x * s, s + 0.5 * x * (1.0 - t * t) * a * (1.0 + 3.0 * b))
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct SplitMix64(pub u64);

impl SplitMix64 {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut x = self.0;
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
        x ^ (x >> 31)
    }
    pub fn uniform(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / 16_777_216.0
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Init {
    Xavier,
    He,
}

impl Init {
    pub fn weight(self, inputs: usize, outputs: usize, rng: &mut SplitMix64) -> f32 {
        let denom = match self {
            Self::Xavier => inputs + outputs,
            Self::He => inputs,
        };
        (rng.uniform() * 2.0 - 1.0) * (6.0 / denom as f32).sqrt()
    }
}

#[derive(Clone, Debug)]
pub struct Dense {
    pub(super) inputs: usize,
    // Each output row ends with its bias.
    pub(super) data: Vec<f32>,
}

impl Dense {
    pub fn new(inputs: usize, outputs: usize, init: Init, rng: &mut SplitMix64) -> Self {
        let mut data = vec![0.0; (inputs + 1) * outputs];
        for row in data.chunks_exact_mut(inputs + 1) {
            for w in &mut row[..inputs] {
                *w = init.weight(inputs, outputs, rng);
            }
        }
        Self { inputs, data }
    }

    pub fn forward(&self, x: &[f32], y: &mut [f32]) {
        assert_eq!(x.len(), self.inputs);
        assert_eq!(y.len() * (self.inputs + 1), self.data.len());
        for (row, v) in self.data.chunks_exact(self.inputs + 1).zip(y) {
            *v = row[self.inputs] + dot(x, &row[..self.inputs]);
        }
    }

    /// Accumulate the outer product dy·xᵀ and the input adjoint Wᵀdy.
    pub fn backward(&self, x: &[f32], dy: &[f32], dx: &mut [f32], grad: &mut [f32]) {
        let n = self.inputs;
        assert_eq!(grad.len(), self.data.len());
        assert_eq!(dy.len() * (n + 1), grad.len());
        assert_eq!((x.len(), dx.len()), (n, n));
        for ((w, g), &d) in self
            .data
            .chunks_exact(n + 1)
            .zip(grad.chunks_exact_mut(n + 1))
            .zip(dy)
        {
            for j in 0..n {
                g[j] += d * x[j];
                dx[j] += d * w[j];
            }
            g[n] += d;
        }
    }
    pub fn optimizer(&self) -> AdamW {
        AdamW::new(self.data.len())
    }
    pub fn weights(&mut self) -> &mut [f32] {
        &mut self.data
    }
}

#[inline]
pub(super) fn dot(a: &[f32], b: &[f32]) -> f32 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

pub struct AdamW {
    pub grad: Vec<f32>,
    m: Vec<f32>,
    v: Vec<f32>,
    steps: i32,
}
impl AdamW {
    pub fn new(size: usize) -> Self {
        Self {
            grad: vec![0.0; size],
            m: vec![0.0; size],
            v: vec![0.0; size],
            steps: 0,
        }
    }

    /// `scale` converts summed gradients to means. Weight decay is decoupled.
    pub fn step(&mut self, weights: &mut [f32], scale: f32, lr: f32, decay: f32) {
        assert_eq!(weights.len(), self.grad.len());
        self.steps += 1;
        let c1 = 1.0 / (1.0 - 0.9f32.powi(self.steps));
        let c2 = 1.0 / (1.0 - 0.999f32.powi(self.steps));
        for (i, w) in weights.iter_mut().enumerate() {
            let g = self.grad[i] * scale;
            self.m[i] = 0.9 * self.m[i] + 0.1 * g;
            self.v[i] = 0.999 * self.v[i] + 0.001 * g * g;
            *w -= lr * (self.m[i] * c1 / ((self.v[i] * c2).sqrt() + 1e-8) + decay * *w);
        }
        self.grad.fill(0.0);
    }
}

pub fn cosine_lr(initial: f32, epoch: usize, epochs: usize) -> f32 {
    let fraction = epoch as f32 / epochs.max(1) as f32;
    initial * 0.5 * (1.0 + (std::f32::consts::PI * fraction).cos())
}

/// Multi-output ridge regression for an affine readout (last column is a
/// constant). Accumulate normal equations in f64 and solve by Cholesky.
pub(super) fn readout<const N: usize>(rows: &[(Vec<f32>, [f32; N])], lambda: f64) -> Dense {
    let n = rows[0].0.len() + 1;
    let mut gram = vec![0.0f64; n * n];
    let mut rhs = vec![[0.0f64; N]; n];
    for (x, y) in rows {
        let mut row: Vec<_> = x.iter().map(|&v| f64::from(v)).collect();
        row.push(1.0);
        for i in 0..n {
            for j in 0..=i {
                gram[i * n + j] += row[i] * row[j];
            }
            for (r, &v) in rhs[i].iter_mut().zip(y) {
                *r += row[i] * f64::from(v);
            }
        }
    }
    for i in 0..n {
        if i + 1 < n {
            gram[i * n + i] += lambda;
        }
        for j in 0..=i {
            let mut s = gram[i * n + j];
            for k in 0..j {
                s -= gram[i * n + k] * gram[j * n + k];
            }
            gram[i * n + j] = if i == j {
                s.sqrt()
            } else {
                s / gram[j * n + j]
            };
        }
    }
    let mut data = vec![0.0; N * n];
    for c in 0..N {
        for i in 0..n {
            let mut v = rhs[i][c];
            for j in 0..i {
                v -= gram[i * n + j] * rhs[j][c];
            }
            rhs[i][c] = v / gram[i * n + i];
        }
        for i in (0..n).rev() {
            let mut v = rhs[i][c];
            for j in i + 1..n {
                v -= gram[j * n + i] * rhs[j][c];
            }
            rhs[i][c] = v / gram[i * n + i];
            data[c * n + i] = rhs[i][c] as f32;
        }
    }
    Dense {
        inputs: n - 1,
        data,
    }
}
