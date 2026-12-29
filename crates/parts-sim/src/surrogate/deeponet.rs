//! A shared branch with five log-space scalar heads and a low-rank
//! branch/trunk factorization of normalized von Mises stress.
#![forbid(unsafe_code)]
use super::tensor::{AdamW, Dense, Init, SplitMix64, cosine_lr, readout};

pub(super) const WIDTH: usize = 16;
pub(super) const RANK: usize = 8;
pub(super) const BASIS: usize = 7;
pub(super) type Heads = [f32; 5];
pub(super) type Point = [f32; 3];

pub(super) struct Sample {
    pub x: Vec<f32>,
    pub y: Heads,
    pub field: Vec<(Point, f32)>,
}

#[derive(Clone, Debug)]
pub(super) struct DeepONet {
    pub branch: Dense,
    pub coeff: Dense,
    pub trunk: [[f32; BASIS]; RANK],
    pub bias: f32,
    pub heads: Dense,
}

impl DeepONet {
    fn encode(&self, x: &[f32]) -> ([f32; WIDTH], [f32; RANK]) {
        let mut hidden = [0.0; WIDTH];
        self.branch.forward(x, &mut hidden);
        for h in &mut hidden {
            *h = h.tanh();
        }
        let mut b = [0.0; RANK];
        self.coeff.forward(&hidden, &mut b);
        (hidden, b)
    }

    fn features(x: &[f32], hidden: &[f32; WIDTH]) -> Vec<f32> {
        // Linear residual path preserves log-linear scaling laws.
        [x, hidden].concat()
    }

    #[inline]
    fn basis(w: &[f32; BASIS], [x, y, z]: Point) -> f32 {
        // Quadratic position features let a small trunk represent interior peaks.
        (w[0] * x + w[1] * y + w[2] * z + w[3] * x * x + w[4] * y * y + w[5] * z * z + w[6]).tanh()
    }

    pub fn predict(&self, x: &[f32], points: &[Point]) -> (Heads, Vec<f32>) {
        let (h, b) = self.encode(x);
        let mut y = [0.0; 5];
        self.heads.forward(&Self::features(x, &h), &mut y);
        let field = points
            .iter()
            .map(|&p| {
                let mut s = self.bias;
                for (i, w) in self.trunk.iter().enumerate() {
                    s += b[i] * Self::basis(w, p);
                }
                s.clamp(0.0, 1.0)
            })
            .collect();
        (y.map(f32::exp), field)
    }

    pub fn train(samples: &[Sample], epochs: usize, seed: u64) -> Self {
        let n = samples[0].x.len();
        let mut rng = SplitMix64(seed);
        let mut net = Self {
            branch: Dense::new(n, WIDTH, Init::Xavier, &mut rng),
            coeff: Dense::new(WIDTH, RANK, Init::Xavier, &mut rng),
            trunk: std::array::from_fn(|_| {
                std::array::from_fn(|_| Init::He.weight(BASIS - 1, RANK, &mut rng))
            }),
            bias: 0.0,
            heads: Dense {
                inputs: 0,
                data: vec![],
            },
        };
        // Start near a common field and learn design-dependent deviations.
        for w in net.coeff.weights() {
            *w *= 0.1;
        }
        let mut branch = net.branch.optimizer();
        let mut coeff = net.coeff.optimizer();
        let mut trunk = AdamW::new(BASIS * RANK);
        let mut bias = AdamW::new(1);
        let field: Vec<_> = samples.iter().filter(|s| !s.field.is_empty()).collect();
        let count = field.iter().map(|s| s.field.len()).sum::<usize>();
        let mut dx = vec![0.0; n];
        for epoch in 0..epochs {
            for s in &field {
                let (h, b) = net.encode(&s.x);
                let mut db = [0.0; RANK];
                for &(p, truth) in &s.field {
                    let t = net.trunk.map(|w| Self::basis(&w, p));
                    let err = net.bias + super::tensor::dot(&b, &t) - truth;
                    bias.grad[0] += err;
                    for k in 0..RANK {
                        db[k] += err * t[k];
                        let dt = err * b[k] * (1.0 - t[k] * t[k]);
                        for (j, &coord) in p.iter().enumerate() {
                            trunk.grad[BASIS * k + j] += dt * coord;
                            trunk.grad[BASIS * k + 3 + j] += dt * coord * coord;
                        }
                        trunk.grad[BASIS * k + 6] += dt;
                    }
                }
                let mut dh = [0.0; WIDTH];
                net.coeff.backward(&h, &db, &mut dh, &mut coeff.grad);
                for i in 0..WIDTH {
                    dh[i] *= 1.0 - h[i] * h[i];
                }
                dx.fill(0.0);
                net.branch.backward(&s.x, &dh, &mut dx, &mut branch.grad);
            }
            let scale = 1.0 / count as f32;
            let lr = cosine_lr(0.022, epoch, epochs);
            branch.step(net.branch.weights(), scale, lr, 1e-4);
            coeff.step(net.coeff.weights(), scale, lr, 1e-4);
            trunk.step(net.trunk.as_flattened_mut(), scale, lr, 1e-4);
            bias.step(std::slice::from_mut(&mut net.bias), scale, lr, 0.0);
        }
        // With the encoder fixed, solve all five linear heads together
        // using every design, including designs without a field solve.
        let rows: Vec<_> = samples
            .iter()
            .map(|s| {
                let (h, _) = net.encode(&s.x);
                (Self::features(&s.x, &h), s.y.map(|y| y.max(1e-12).ln()))
            })
            .collect();
        net.heads = readout(&rows, 0.001);
        net
    }
}
