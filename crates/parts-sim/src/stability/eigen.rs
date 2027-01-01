//! Dense small-system solver. K = LLᵀ, so A = -L⁻¹ KG L⁻ᵀ has eigenvalues
//! 1/λ. This accommodates singular and indefinite stress stiffness.
use serde::{Deserialize, Serialize};

type Matrix = Vec<Vec<f64>>;
pub(super) const MAX_DOF: usize = 384;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BucklingMatrices {
    /// Reduced matrices (restrained coordinates eliminated).
    pub elastic: Matrix,
    pub geometric: Matrix,
    /// Map reduced indices back to full DOFs, or Ritz coefficient indices.
    pub free_dofs: Vec<usize>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BucklingMode {
    pub load_factor: f64,
    /// Euclidean unit vector in free_dofs order.
    pub shape: Vec<f64>,
}

fn dot(x: &[f64], y: &[f64]) -> f64 {
    x.iter().zip(y).map(|(a, b)| a * b).sum()
}

fn normalize(x: &mut [f64]) -> Result<(), &'static str> {
    let n = dot(x, x).sqrt();
    if !super::positive(&[n]) {
        return Err("Singular or non-finite mode");
    }
    for v in x {
        *v /= n;
    }
    Ok(())
}

fn cholesky(k: &Matrix) -> Result<Matrix, &'static str> {
    let mut l = vec![vec![0.; k.len()]; k.len()];
    for (i, row) in k.iter().enumerate() {
        for j in 0..=i {
            let v = row[j] - dot(&l[i][..j], &l[j][..j]);
            l[i][j] = if i == j {
                if !v.is_finite() || v <= 1e-14 * row[i].abs() {
                    return Err("Elastic matrix is singular or not positive definite");
                }
                v.sqrt()
            } else {
                v / l[j][j]
            };
        }
    }
    Ok(l)
}

fn forward(l: &Matrix, x: &mut [f64]) {
    for (i, row) in l.iter().enumerate() {
        x[i] = (x[i] - dot(&row[..i], &x[..i])) / row[i];
    }
}

fn whiten(l: &Matrix, g: &Matrix) -> Matrix {
    let n = l.len();
    let mut a = g.clone();
    for row in &mut a {
        forward(l, row);
    }
    for i in 0..n {
        for j in 0..i {
            let tmp = a[i][j];
            a[i][j] = a[j][i];
            a[j][i] = tmp;
        }
    }
    for row in &mut a {
        forward(l, row);
        for v in row {
            *v = -*v;
        }
    }
    a
}

// Householder similarity transforms. Store trailing reflectors for mode recovery.
fn tridiagonal(mut a: Matrix) -> (Vec<f64>, Vec<f64>, Matrix) {
    let n = a.len();
    let mut reflectors = Vec::new();
    for i in 0..n.saturating_sub(2) {
        let mut v = a[i][i + 1..].to_vec();
        let beta = -dot(&v, &v).sqrt().copysign(v[0]);
        if beta == 0. {
            continue;
        }
        a[i][i + 1] = beta;
        v[0] -= beta;
        let norm = dot(&v, &v).sqrt();
        for x in &mut v {
            *x /= norm;
        }
        let block = &mut a[i + 1..];
        let mut w: Vec<_> = block
            .iter()
            .map(|row| 2. * dot(&row[i + 1..], &v))
            .collect();
        let s = dot(&w, &v);
        for (x, y) in w.iter_mut().zip(&v) {
            *x -= s * y;
        }
        for (j, row) in block.iter_mut().enumerate() {
            for (k, x) in row[i + 1..].iter_mut().enumerate() {
                *x -= v[j] * w[k] + w[j] * v[k];
            }
        }
        reflectors.push(v);
    }
    let d = a.iter().enumerate().map(|(i, r)| r[i]).collect();
    let e = a
        .iter()
        .enumerate()
        .take(n - 1)
        .map(|(i, r)| r[i + 1])
        .collect();
    (d, e, reflectors)
}

// LDLᵀ pivots of T - σI. Guard exact zeros in the Sturm recurrence.
fn pivots(d: &[f64], e: &[f64], shift: f64) -> Vec<f64> {
    let mut p = Vec::with_capacity(d.len());
    for (i, t) in d.iter().enumerate() {
        let x: f64 = t
            - shift
            - if i == 0 {
                0.
            } else {
                e[i - 1].powi(2) / p[i - 1]
            };
        p.push(if x.abs() < 1e-100 { -1e-100 } else { x });
    }
    p
}

fn inverse_mode(d: &[f64], e: &[f64], mu: f64, prior: &Matrix) -> Result<Vec<f64>, &'static str> {
    let p = pivots(d, e, mu + 2e-12);
    let n = d.len();
    // Try independent starts for repeated roots and disconnected substructures.
    for seed in 0..n {
        let mut x: Vec<_> = (0..n)
            .map(|i| (((i + 1) * (seed + 1)) as f64).sin())
            .collect();
        for _ in 0..8 {
            for i in 1..n {
                x[i] -= e[i - 1] / p[i - 1] * x[i - 1];
            }
            x[n - 1] /= p[n - 1];
            for i in (0..n - 1).rev() {
                x[i] = (x[i] - e[i] * x[i + 1]) / p[i];
            }
            for _ in 0..2 {
                for q in prior {
                    let projection = dot(&x, q);
                    for (v, w) in x.iter_mut().zip(q) {
                        *v -= projection * w;
                    }
                }
            }
            if normalize(&mut x).is_err() {
                break;
            }
            let mut r: Vec<_> = d.iter().zip(&x).map(|(t, v)| (t - mu) * v).collect();
            for (i, b) in e.iter().enumerate() {
                r[i] += b * x[i + 1];
                r[i + 1] += b * x[i];
            }
            if dot(&r, &r).sqrt() < 1e-13 + mu * 1e-11 {
                return Ok(x);
            }
        }
    }
    Err("Shifted inverse iteration failed to converge")
}

impl BucklingMatrices {
    /// Lowest positive factors, up to count. Returns an error if none exist.
    pub fn modes(&self, count: usize) -> Result<Vec<BucklingMode>, &'static str> {
        let n = self.free_dofs.len();
        if count == 0 || !(1..=MAX_DOF).contains(&n) {
            return Err("Invalid mode count or system size");
        }
        for a in [&self.elastic, &self.geometric] {
            if a.len() != n || a.iter().any(|r| r.len() != n) {
                return Err("Invalid matrix dimensions");
            }
            for (i, row) in a.iter().enumerate() {
                for (j, x) in row.iter().enumerate() {
                    if !x.is_finite() || (x - a[j][i]).abs() > 1e-10 * x.abs().max(1.) {
                        return Err("Expected finite symmetric matrices");
                    }
                }
            }
        }
        let l = cholesky(&self.elastic)?;
        let mut a = whiten(&l, &self.geometric);
        let scale = a
            .iter()
            .map(|row| row.iter().map(|v| v.abs()).sum::<f64>())
            .fold(0., f64::max);
        if !super::positive(&[scale]) {
            return Err("Invalid or zero stress stiffness");
        }
        for v in a.iter_mut().flatten() {
            *v /= scale;
        }
        let (d, e, reflectors) = tridiagonal(a);
        let mut result = Vec::new();
        let mut prior = Vec::new();
        for rank in 0..count.min(n) {
            let (mut lo, mut hi) = (0., 1.01);
            for _ in 0..62 {
                let mid = (lo + hi) * 0.5;
                let above = pivots(&d, &e, mid).iter().filter(|x| **x > 0.).count();
                if above > rank {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            if lo <= 1e-13 {
                break;
            }
            let mut shape = inverse_mode(&d, &e, lo, &prior)?;
            prior.push(shape.clone());
            for v in reflectors.iter().rev() {
                let tail = &mut shape[n - v.len()..];
                let s = 2. * dot(tail, v);
                for (x, y) in tail.iter_mut().zip(v) {
                    *x -= s * y;
                }
            }
            for i in (0..n).rev() {
                let sum: f64 = (i + 1..n).map(|j| l[j][i] * shape[j]).sum();
                shape[i] = (shape[i] - sum) / l[i][i];
            }
            normalize(&mut shape)?;
            let load_factor = (lo * scale).recip();
            if !super::positive(&[load_factor]) {
                return Err("Non-finite buckling factor");
            }
            result.push(BucklingMode { load_factor, shape });
        }
        if result.is_empty() {
            return Err("No positive buckling factors resolved");
        }
        Ok(result)
    }
}
