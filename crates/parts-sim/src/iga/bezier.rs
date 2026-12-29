//! Bézier extraction and Gaussian integration on non-empty knot spans.
use super::bspline::{Axis, Basis};

#[derive(Debug, Clone)]
pub struct BezierElement {
    pub first: usize,
    pub range: [f64; 2],
    /// Local polynomial basis N_i = sum_j C_ij B_j. Apply weights afterwards.
    pub matrix: Vec<Vec<f64>>,
}

/// Exact polynomial recurrence for the Bézier extraction operator. At each
/// degree, multiply the two Cox-de Boor branches by their affine Bernstein
/// factors on this span. No sampling, fitting or knot perturbation.
pub fn extraction(axis: &Axis) -> Vec<BezierElement> {
    let k = &axis.knots;
    axis.spans()
        .map(|s| {
            let [a, b] = [k[s], k[s + 1]];
            let mut c = vec![vec![1.]];
            for d in 1..=axis.degree {
                let mut next = vec![vec![0.; d + 1]; d + 1];
                for (i, row) in c.iter().enumerate() {
                    let lo = k[s + 1 + i - d];
                    let hi = k[s + 1 + i];
                    for (j, &v) in row.iter().enumerate() {
                        let v = v / (d as f64 * (hi - lo));
                        let left = (d - j) as f64 * v;
                        let right = (j + 1) as f64 * v;
                        next[i][j] += (hi - a) * left;
                        next[i][j + 1] += (hi - b) * right;
                        next[i + 1][j] += (a - lo) * left;
                        next[i + 1][j + 1] += (b - lo) * right;
                    }
                }
                c = next;
            }
            BezierElement {
                first: s - axis.degree,
                range: [a, b],
                matrix: c,
            }
        })
        .collect()
}

impl BezierElement {
    pub fn basis(&self, t: f64) -> Basis {
        let [a, b] = self.range;
        let x = (t - a) / (b - a);
        let mut bern = vec![[0.; 3]; self.matrix.len()];
        bern[0][0] = 1.;
        for d in 1..bern.len() {
            let mut carry = [0.; 3];
            for r in &mut bern[..d] {
                let [f, g, h] = *r;
                let next = [x * f, x * g + f / (b - a), x * h + 2. * g / (b - a)];
                for k in 0..3 {
                    r[k] += carry[k] - next[k];
                }
                carry = next;
            }
            bern[d] = carry;
        }
        let values = self
            .matrix
            .iter()
            .map(|row| {
                let mut v = [0.; 3];
                for (&c, r) in row.iter().zip(&bern) {
                    for k in 0..3 {
                        v[k] += c * r[k];
                    }
                }
                v
            })
            .collect();
        Basis {
            first: self.first,
            values,
        }
    }
}

/// Nodes and weights on [0,1], exact through polynomial degree 2n-1.
/// Rational stiffness integrands generally require quadrature convergence.
pub fn gauss_legendre(n: usize) -> Vec<(f64, f64)> {
    assert!((1..=64).contains(&n));
    let mut rule = vec![(0., 0.); n];
    for i in 0..n.div_ceil(2) {
        let mut x = (std::f64::consts::PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        for _ in 0..32 {
            let (mut f, mut g) = (1., 0.);
            for k in 1..=n {
                let k = k as f64;
                (f, g) = (((2. * k - 1.) * x * f - (k - 1.) * g) / k, f);
            }
            let df = n as f64 * (g - x * f) / (1. - x * x);
            let dx = f / df;
            if dx.abs() < 1e-15 {
                let w = 1. / ((1. - x * x) * df * df);
                rule[i] = ((1. - x) * 0.5, w);
                rule[n - 1 - i] = ((1. + x) * 0.5, w);
                break;
            }
            x -= dx;
        }
    }
    rule
}
