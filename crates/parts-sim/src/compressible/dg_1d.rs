//! Strong-form, collocated Legendre-Gauss-Lobatto DG on uniform elements.
//! Integrate A U with the same discrete derivative for A F and p dA/dx,
//! so a stationary constant-pressure gas stays stationary in a variable duct.
use super::{Gas, State, hllc_flux};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum Degree {
    P1,
    P2,
}

impl Degree {
    fn rule(self) -> (usize, [f64; 3], [[f64; 3]; 3]) {
        match self {
            Self::P1 => (2, [1., 1., 0.], [[-0.5, 0.5, 0.], [-0.5, 0.5, 0.], [0.; 3]]),
            Self::P2 => (
                3,
                [1. / 3., 4. / 3., 1. / 3.],
                [[-1.5, 2., -0.5], [-0.5, 0., 0.5], [0.5, -2., 1.5]],
            ),
        }
    }
}

#[derive(Clone, Debug)]
pub struct DgSolution {
    pub dx: f64,
    pub degree: Degree,
    pub averages: Vec<State>,
    /// Element-local nodal values, in order from left to right.
    pub nodes: Vec<State>,
    pub steps: usize,
}

pub(crate) fn minmod(a: State, b: State, c: State) -> State {
    fn mm(x: f64, y: f64, z: f64) -> f64 {
        if x > 0. {
            x.min(y).min(z).max(0.)
        } else {
            x.max(y).max(z).min(0.)
        }
    }
    State {
        rho: mm(a.rho, b.rho, c.rho),
        mx: mm(a.mx, b.mx, c.mx),
        my: mm(a.my, b.my, c.my),
        energy: mm(a.energy, b.energy, c.energy),
    }
}

type Cell = [State; 3];
pub(crate) struct Grid {
    pub gas: Gas,
    pub degree: Degree,
    pub cells: usize,
    pub length: f64,
    pub duration: f64,
}

impl Grid {
    pub(crate) fn solve(
        &self,
        area: impl Fn(f64) -> f64,
        initial: impl Fn(f64) -> State,
        boundary: impl Fn(State, State) -> (State, State),
    ) -> Result<DgSolution, &'static str> {
        let Self {
            gas,
            degree,
            cells,
            length,
            duration,
        } = *self;
        if !gas.valid()
            || cells < 2
            || !length.is_finite()
            || length <= 0.
            || !duration.is_finite()
            || duration < 0.
        {
            return Err("invalid DG grid, gas or duration");
        }
        let (n, w, d) = degree.rule();
        let dx = length / cells as f64;
        let x = |i: usize, j: usize| (i as f64 + j as f64 / (n - 1) as f64) * dx;
        let mut a = vec![[0.; 3]; cells];
        let mut u = vec![[State::default(); 3]; cells];
        for i in 0..cells {
            for j in 0..n {
                a[i][j] = area(x(i, j));
                // One-sided traces at discontinuous initial interfaces.
                let pos = x(i, j);
                u[i][j] = initial(if j == n - 1 { pos.next_down() } else { pos });
                if !u[i][j].physical(gas) || !a[i][j].is_finite() || a[i][j] <= 0. {
                    return Err("inadmissible initial state or area");
                }
            }
        }
        let mut means = vec![State::default(); cells];
        let average = |v: &[Cell], means: &mut [State]| {
            for i in 0..cells {
                let mut sum = State::default();
                let mut volume = 0.;
                for (j, &weight) in w[..n].iter().enumerate() {
                    let mass = weight * a[i][j];
                    sum = sum + v[i][j] * mass;
                    volume += mass;
                }
                means[i] = sum * (1. / volume);
            }
        };
        let limit = |v: &mut [Cell], means: &mut [State]| {
            average(v, means);
            if means.iter().any(|m| !m.physical(gas)) {
                return false;
            }
            for i in 0..cells {
                let m = means[i];
                let mean_a = a[i][..n].iter().zip(w).map(|(ar, wt)| ar * wt).sum::<f64>();
                let center = (a[i][n - 1] * w[n - 1] - a[i][0] * w[0]) / mean_a;
                let slope = (v[i][n - 1] - v[i][0]) * 0.5;
                let left = if i == 0 { slope * 2. } else { m - means[i - 1] };
                let right = if i + 1 == cells {
                    slope * 2.
                } else {
                    means[i + 1] - m
                };
                let sonic = v[i][0].mach(gas) < 1. && v[i][n - 1].mach(gas) > 1.;
                let bound = if n == 2 || sonic { 0.5 } else { 1. };
                let limited = minmod(slope, left * bound, right * bound);
                // Preserve smooth P2 curvature unless an endpoint overshoots.
                let troubled = n == 2
                    || limited != slope
                    || (i > 0
                        && i + 1 < cells
                        && (minmod(m - v[i][0], left, right) != m - v[i][0]
                            || minmod(v[i][n - 1] - m, left, right) != v[i][n - 1] - m));
                if troubled {
                    for (j, q) in v[i][..n].iter_mut().enumerate() {
                        let xi = 2. * j as f64 / (n - 1) as f64 - 1.;
                        *q = m + limited * (xi - center);
                    }
                }
                // A common contraction preserves the area-weighted cell integral.
                for _ in 0..48 {
                    if v[i][..n].iter().all(|q| q.physical(gas)) {
                        break;
                    }
                    for q in &mut v[i][..n] {
                        *q = m * 0.5 + *q * 0.5;
                    }
                }
                if v[i][..n].iter().any(|q| !q.physical(gas)) {
                    return false;
                }
            }
            true
        };
        let mut faces = vec![State::default(); cells + 1];
        let mut stage = u.clone();
        let mut next = u.clone();
        let mut time = 0.;
        let mut steps = 0;
        while time < duration {
            let speed = u
                .iter()
                .flat_map(|c| &c[..n])
                .map(|q| q.u().abs() + q.sound_speed(gas))
                .fold(0., f64::max);
            let mut dt = (0.8 * dx / (speed * (2 * n - 1) as f64)).min(duration - time);
            'retry: loop {
                if time + dt <= time || steps >= 1_000_000 {
                    return Err("DG time step stalled");
                }
                stage.copy_from_slice(&u);
                for alpha in [1., 0.25, 2. / 3.] {
                    let (l, r) = boundary(stage[0][0], stage[cells - 1][n - 1]);
                    if !l.physical(gas) || !r.physical(gas) {
                        return Err("invalid boundary state");
                    }
                    for i in 0..=cells {
                        let ql = if i == 0 { l } else { stage[i - 1][n - 1] };
                        let qr = if i == cells { r } else { stage[i][0] };
                        faces[i] = hllc_flux(ql, qr, gas, [1., 0.]);
                    }
                    for i in 0..cells {
                        let mut f = [State::default(); 3];
                        for (j, fj) in f[..n].iter_mut().enumerate() {
                            *fj = stage[i][j].flux(gas, [1., 0.]) * a[i][j];
                        }
                        for j in 0..n {
                            let q = stage[i][j];
                            let mut rhs = State::default();
                            for (k, &fk) in f[..n].iter().enumerate() {
                                rhs = rhs - fk * d[j][k];
                                rhs.mx += q.pressure(gas) * d[j][k] * a[i][k];
                            }
                            if j == 0 {
                                rhs = rhs + (faces[i] * a[i][j] - f[j]) * (1. / w[j]);
                            }
                            if j == n - 1 {
                                rhs = rhs - (faces[i + 1] * a[i][j] - f[j]) * (1. / w[j]);
                            }
                            next[i][j] = u[i][j] * (1. - alpha)
                                + (q + rhs * (2. * dt / (dx * a[i][j]))) * alpha;
                        }
                    }
                    if !limit(&mut next, &mut means) {
                        dt *= 0.5;
                        continue 'retry;
                    }
                    std::mem::swap(&mut stage, &mut next);
                }
                break;
            }
            std::mem::swap(&mut stage, &mut u);
            time += dt;
            steps += 1;
        }
        average(&u, &mut means);
        Ok(DgSolution {
            dx,
            degree,
            averages: means,
            nodes: u.iter().flat_map(|c| c[..n].iter().copied()).collect(),
            steps,
        })
    }
}

/// Transmissive end conditions on [0, length]. Align discontinuities to cell faces.
pub fn solve_dg_1d(
    gas: Gas,
    degree: Degree,
    cells: usize,
    length: f64,
    duration: f64,
    initial: impl Fn(f64) -> State,
) -> Result<DgSolution, &'static str> {
    Grid {
        gas,
        degree,
        cells,
        length,
        duration,
    }
    .solve(|_| 1., initial, |l, r| (l, r))
}

pub fn solve_sod(cells: usize, degree: Degree, duration: f64) -> Result<DgSolution, &'static str> {
    if !cells.is_multiple_of(2) {
        return Err("Sod requires an even element count");
    }
    solve_dg_1d(Gas::AIR, degree, cells, 1., duration, |x| {
        if x < 0.5 {
            Gas::AIR.state(1., 0., 0., 1.)
        } else {
            Gas::AIR.state(0.125, 0., 0., 0.1)
        }
    })
}
