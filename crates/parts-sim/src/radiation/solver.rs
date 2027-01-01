use super::{SIGMA, ViewFactors};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ThermalNode {
    pub emissivity: f64,
    pub capacity_j_k: f64,
    pub internal_w: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Conductance {
    /// Indices in view-factor order.
    pub i: usize,
    pub j: usize,
    pub w_k: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Radiosity {
    pub j_w_m2: Vec<f64>,
    /// Positive for radiative cooling.
    pub net_out_w: Vec<f64>,
}

type Matrix = Vec<Vec<f64>>;

/// Compiled response for a constant diffuse enclosure. Supply emissivity
/// for longwave, or absorptance for the non-emitting shortwave band.
pub(super) struct Exchange {
    inverse: Matrix,
    properties: Vec<f64>,
    loss: Matrix,
    absorption: Matrix,
}

impl Exchange {
    pub fn new(view: &ViewFactors, properties: Vec<f64>) -> Result<Self, String> {
        let n = view.f.len();
        if properties.len() != n || properties.iter().any(|&e| !(e > 0. && e <= 1.)) {
            return Err("optical properties must be in (0,1]".into());
        }
        let mut m = vec![vec![0.; n]; n];
        let mut identity = m.clone();
        for (i, row) in m.iter_mut().enumerate() {
            for (j, a) in row.iter_mut().enumerate() {
                *a = -(1. - properties[i]) * view.f[i][j];
            }
            row[i] += 1.;
            identity[i][i] = 1.;
        }
        // J = M^-1 [eps E + (1-eps) H]. H is incoming boundary
        // irradiance. Using eps(E-FJ-H) avoids a singularity at eps=1.
        let inverse = solve(m, identity)?;
        let mut absorption = vec![vec![0.; n]; n];
        let mut loss = absorption.clone();
        for i in 0..n {
            for (j, &e) in properties.iter().enumerate() {
                let b: f64 = view.f[i].iter().zip(&inverse).map(|(f, r)| f * r[j]).sum();
                let a = view.areas_m2[i] * properties[i];
                let delta = if i == j { 1. } else { 0. };
                loss[i][j] = a * (delta - b * e);
                absorption[i][j] = a * (delta + b * (1. - e));
            }
        }
        Ok(Self {
            inverse,
            properties,
            loss,
            absorption,
        })
    }

    pub fn absorbed(&self, incident: &[f64]) -> Vec<f64> {
        product(&self.absorption, incident)
    }
}

/// A reusable dense thermal network. All vectors use view-factor row
/// order. The deep space boundary is included in every energy balance.
pub struct ThermalNetwork {
    nodes: Vec<ThermalNode>,
    ir: Exchange,
    conduction: Matrix,
    sky: Vec<f64>,
    sky_w: Vec<f64>,
}

impl ThermalNetwork {
    pub fn new(
        view: &ViewFactors,
        nodes: &[ThermalNode],
        links: &[Conductance],
        space_k: f64,
    ) -> Result<Self, String> {
        view.validate()?;
        let n = nodes.len();
        if n != view.f.len()
            || !space_k.is_finite()
            || space_k < 0.
            || nodes.iter().any(|p| {
                !p.internal_w.is_finite() || !p.capacity_j_k.is_finite() || p.capacity_j_k <= 0.
            })
        {
            return Err("invalid thermal nodes or sink temperature".into());
        }
        let ir = Exchange::new(view, nodes.iter().map(|p| p.emissivity).collect())?;
        let sky: Vec<_> = view
            .space
            .iter()
            .map(|f| f * SIGMA * space_k.powi(4))
            .collect();
        let sky_w = ir.absorbed(&sky);
        let mut conduction = vec![vec![0.; n]; n];
        for &Conductance { i, j, w_k } in links {
            if i >= n || j >= n || i == j || !w_k.is_finite() || w_k < 0. {
                return Err("invalid thermal link".into());
            }
            conduction[i][i] += w_k;
            conduction[j][j] += w_k;
            conduction[i][j] -= w_k;
            conduction[j][i] -= w_k;
        }
        Ok(Self {
            nodes: nodes.to_vec(),
            ir,
            conduction,
            sky,
            sky_w,
        })
    }

    fn validate_t(&self, t: &[f64]) -> Result<(), String> {
        if t.len() != self.nodes.len() || t.iter().any(|&x| !x.is_finite() || x <= 0.) {
            return Err("expected one positive Kelvin temperature per node".into());
        }
        Ok(())
    }

    pub fn radiosity(&self, t_k: &[f64]) -> Result<Radiosity, String> {
        self.validate_t(t_k)?;
        let emission = blackbody(t_k);
        let rhs: Vec<_> = self
            .ir
            .properties
            .iter()
            .enumerate()
            .map(|(i, e)| e * emission[i] + (1. - e) * self.sky[i])
            .collect();
        let j_w_m2 = product(&self.ir.inverse, &rhs);
        let mut net_out_w = product(&self.ir.loss, &emission);
        for (q, s) in net_out_w.iter_mut().zip(&self.sky_w) {
            *q -= s;
        }
        if j_w_m2.iter().chain(&net_out_w).any(|x| !x.is_finite()) {
            return Err("radiosity overflow".into());
        }
        Ok(Radiosity { j_w_m2, net_out_w })
    }

    /// Newton equilibrium with specified absorbed external powers in W.
    pub fn steady(&self, guess_k: &[f64], external_w: &[f64]) -> Result<Vec<f64>, String> {
        self.newton(guess_k, external_w, 0., &[])
    }

    /// One implicit Euler (BDF1) step with constant forcing over dt.
    pub fn step(&self, old_k: &[f64], external_w: &[f64], dt_s: f64) -> Result<Vec<f64>, String> {
        if !dt_s.is_finite() || dt_s <= 0. {
            return Err("invalid time step".into());
        }
        self.newton(old_k, external_w, dt_s.recip(), &[])
    }

    pub(super) fn absorb_ir(&self, incident: &[f64]) -> Vec<f64> {
        self.ir.absorbed(incident)
    }

    // Heaters are proportional over the final kelvin below set point.
    // Include their slope in the Jacobian for long eclipse time steps.
    pub(super) fn newton(
        &self,
        old: &[f64],
        external: &[f64],
        inv_dt: f64,
        heaters: &[(f64, f64)],
    ) -> Result<Vec<f64>, String> {
        self.validate_t(old)?;
        let n = old.len();
        if external.len() != n || external.iter().any(|x| !x.is_finite()) {
            return Err("invalid absorbed power vector".into());
        }
        let mut t = old.to_vec();
        let residual = |t: &[f64]| {
            let rad = product(&self.ir.loss, &blackbody(t));
            let cond = product(&self.conduction, t);
            (0..n)
                .map(|i| {
                    let p = self.nodes[i];
                    let heat = heaters
                        .get(i)
                        .map_or(0., |&(set, max)| max * (set - t[i]).clamp(0., 1.));
                    p.internal_w + external[i] + self.sky_w[i] + heat
                        - rad[i]
                        - cond[i]
                        - p.capacity_j_k * inv_dt * (t[i] - old[i])
                })
                .collect::<Vec<_>>()
        };
        let norm = |r: &[f64]| r.iter().map(|v| v.abs()).sum::<f64>();
        for _ in 0..80 {
            let r = residual(&t);
            let error = norm(&r);
            if !error.is_finite() {
                return Err("nonfinite heat balance".into());
            }
            if error < 1e-10 * n as f64 {
                return Ok(t);
            }
            let mut jac = self.conduction.clone();
            for (i, row) in jac.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    *v += self.ir.loss[i][j] * 4. * SIGMA * t[j].powi(3);
                }
                row[i] += self.nodes[i].capacity_j_k * inv_dt;
                if let Some(&(set, max)) = heaters.get(i)
                    && set - t[i] > 0.
                    && set - t[i] < 1.
                {
                    row[i] += max;
                }
            }
            let delta = solve(jac, r.into_iter().map(|x| vec![x]).collect())?;
            if delta.iter().all(|d| d[0].abs() < 1e-10) {
                return Ok(t);
            }
            let mut scale = 1.;
            loop {
                let trial: Vec<_> = t
                    .iter()
                    .zip(&delta)
                    .map(|(v, d)| v + scale * d[0])
                    .collect();
                if trial.iter().all(|&x| x > 0.) && norm(&residual(&trial)) < error {
                    t = trial;
                    break;
                }
                scale *= 0.5;
                if scale < 1e-14 {
                    return Err("thermal Newton line search stalled".into());
                }
            }
        }
        Err("thermal Newton iteration limit".into())
    }
}

fn blackbody(t: &[f64]) -> Vec<f64> {
    t.iter().map(|v| SIGMA * v.powi(4)).collect()
}

fn product(m: &Matrix, x: &[f64]) -> Vec<f64> {
    m.iter()
        .map(|r| r.iter().zip(x).map(|(a, b)| a * b).sum())
        .collect()
}

// Partial pivoting, including multiple right hand sides for the constant
// radiosity operator. Eliminate only below the pivot: each Newton update
// has just one RHS, so back substitution is cheap even for a large mesh.
fn solve(mut a: Matrix, mut b: Matrix) -> Result<Matrix, String> {
    let n = a.len();
    for k in 0..n {
        let mut pivot = k;
        for i in k + 1..n {
            if a[i][k].abs() > a[pivot][k].abs() {
                pivot = i;
            }
        }
        a.swap(k, pivot);
        b.swap(k, pivot);
        let d = a[k][k];
        if !d.is_finite() || d.abs() < 1e-18 {
            return Err("singular thermal system".into());
        }
        let (top, below) = a.split_at_mut(k + 1);
        let (known, rhs) = b.split_at_mut(k + 1);
        let pivot = &mut top[k][k + 1..];
        for v in pivot.iter_mut().chain(&mut known[k]) {
            *v /= d;
        }
        for (row, r) in below.iter_mut().zip(rhs) {
            let factor = row[k];
            if factor != 0. {
                subtract(&mut row[k + 1..], factor, pivot);
                subtract(r, factor, &known[k]);
            }
        }
    }
    for k in (0..n).rev() {
        let (rhs, solved) = b.split_at_mut(k + 1);
        for (&factor, x) in a[k][k + 1..].iter().zip(solved) {
            if factor != 0. {
                subtract(&mut rhs[k], factor, x);
            }
        }
    }
    if b.iter().flatten().any(|v| !v.is_finite()) {
        return Err("nonfinite thermal solution".into());
    }
    Ok(b)
}

fn subtract(row: &mut [f64], factor: f64, other: &[f64]) {
    for (v, w) in row.iter_mut().zip(other) {
        *v -= factor * w;
    }
}
