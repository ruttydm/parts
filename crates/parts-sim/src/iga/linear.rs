//! Symmetric band storage. A tensor product element spans at most
//! sum(degree[d] * stride[d]) control indices.
pub(super) struct Band {
    width: usize,
    entries: Vec<f64>,
}
impl Band {
    pub fn new(n: usize, width: usize) -> Self {
        Self {
            width,
            entries: vec![0.; n * width],
        }
    }
    pub fn add(&mut self, i: usize, j: usize, value: f64) {
        debug_assert!(j >= i && j - i < self.width);
        self.entries[i * self.width + j - i] += value;
    }
    /// In-place A = U^T U, with zero Dirichlet DOFs eliminated symmetrically.
    pub fn solve(mut self, mut rhs: Vec<f64>, fixed: &[bool]) -> Result<Vec<f64>, String> {
        let n = rhs.len();
        let w = self.width;
        let a = &mut self.entries;
        let mut active = false;
        for i in 0..n {
            if fixed[i] || a[i * w] == 0. {
                if !fixed[i] && rhs[i] != 0. {
                    return Err("load outside active trim".into());
                }
                for j in (i + 1).saturating_sub(w)..i {
                    a[j * w + i - j] = 0.;
                }
                a[i * w..(i + 1) * w].fill(0.);
                a[i * w] = 1.;
                rhs[i] = 0.;
            } else {
                active = true;
            }
        }
        if !active {
            return Err("no free active DOFs".into());
        }
        // Relative pivot test catches unconstrained rigid modes even if
        // roundoff leaves a tiny positive diagonal.
        let original: Vec<_> = a.iter().step_by(w).copied().collect();
        for i in 0..n {
            let start = i * w;
            let diag = a[start].sqrt();
            if !diag.is_finite() || a[start] <= 64. * f64::EPSILON * original[i] {
                return Err(format!("singular stiffness pivot at DOF {i}"));
            }
            a[start] = diag;
            rhs[i] /= diag;
            let len = w.min(n - i);
            for j in 1..len {
                a[start + j] /= diag;
                rhs[i + j] -= a[start + j] * rhs[i];
            }
            for j in 1..len {
                let c = a[start + j];
                if c == 0. {
                    continue;
                }
                let row = (i + j) * w;
                for k in j..len {
                    a[row + k - j] -= c * a[start + k];
                }
            }
        }
        for i in (0..n).rev() {
            for j in 1..w.min(n - i) {
                rhs[i] -= a[i * w + j] * rhs[i + j];
            }
            rhs[i] /= a[i * w];
        }
        if rhs.iter().any(|x| !x.is_finite()) {
            return Err("non-finite displacement".into());
        }
        Ok(rhs)
    }
}
