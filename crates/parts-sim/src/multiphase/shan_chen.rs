//! Single-component Shan–Chen BGK in lattice units (dx = dt = 1, cs² = 1/3).
//! Paired directions make halfway bounce-back independent of dimension.
use serde::{Deserialize, Serialize};

const C: [[i32; 3]; 19] = [
    [0, 0, 0],
    [1, 0, 0],
    [-1, 0, 0],
    [0, 1, 0],
    [0, -1, 0],
    [1, 1, 0],
    [-1, -1, 0],
    [1, -1, 0],
    [-1, 1, 0],
    [0, 0, 1],
    [0, 0, -1],
    [1, 0, 1],
    [-1, 0, -1],
    [1, 0, -1],
    [-1, 0, 1],
    [0, 1, 1],
    [0, -1, -1],
    [0, 1, -1],
    [0, -1, 1],
];
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ShanChenSpec {
    pub rho0: f64,
    pub g: f64,
    pub tau: f64,
    pub contact_angle_deg: f64,
}

impl Default for ShanChenSpec {
    fn default() -> Self {
        Self {
            rho0: 1.,
            g: -5.,
            tau: 1.,
            contact_angle_deg: 90.,
        }
    }
}

impl ShanChenSpec {
    pub fn psi(self, rho: f64) -> f64 {
        -self.rho0 * (-rho / self.rho0).exp_m1()
    }
    pub fn pressure(self, rho: f64) -> f64 {
        (rho + 0.5 * self.g * self.psi(rho).powi(2)) / 3.
    }
    /// Virtual wall potential. This cosine interpolation needs calibration
    /// against a sessile drop for each density ratio and lattice resolution.
    pub fn g_ads(self) -> f64 {
        self.g * self.rho0 * 0.5 * (1. + self.contact_angle_deg.to_radians().cos())
    }
    fn valid(self) -> bool {
        self.rho0.is_finite()
            && self.rho0 > 0.
            && self.g.is_finite()
            && self.tau.is_finite()
            && self.tau > 0.5
            && (20.0..=150.).contains(&self.contact_angle_deg)
    }
}

/// Periodic lattice with a stationary solid mask. Unit z extent selects D2Q9.
/// Indexing is x + nx*(y + ny*z). The step buffers are disjoint.
pub struct ShanChenLattice {
    spec: ShanChenSpec,
    q: usize,
    weights: [f64; 19],
    solid: Vec<bool>,
    links: Vec<usize>,
    f: Vec<f64>,
    next: Vec<f64>,
    psi: Vec<f64>,
    rho: Vec<f64>,
}

impl ShanChenLattice {
    pub fn new(
        shape: [usize; 3],
        rho: Vec<f64>,
        solid: Vec<bool>,
        spec: ShanChenSpec,
    ) -> Result<Self, &'static str> {
        Self::build(shape, rho, solid, spec, false)
    }

    // Reflection across cell faces reduces a centered drop to one quadrant/octant.
    fn build(
        shape: [usize; 3],
        rho: Vec<f64>,
        solid: Vec<bool>,
        spec: ShanChenSpec,
        mirror: bool,
    ) -> Result<Self, &'static str> {
        let q = if shape[2] == 1 { 9 } else { 19 };
        let count = shape.into_iter().try_fold(1usize, usize::checked_mul);
        if count != Some(rho.len())
            || rho.is_empty()
            || solid.len() != rho.len()
            || !spec.valid()
            || rho
                .iter()
                .zip(&solid)
                .any(|(&r, &s)| !r.is_finite() || (!s && r <= 0.))
        {
            return Err("invalid Shan-Chen grid, density or parameters");
        }
        let weights = std::array::from_fn(|i| match (q, C[i].iter().map(|x| x * x).sum::<i32>()) {
            (9, 0) => 4. / 9.,
            (9, 1) => 1. / 9.,
            (19, 0) => 1. / 3.,
            (19, 1) => 1. / 18.,
            _ => 1. / 36.,
        });
        let mut f = Vec::with_capacity(q * rho.len());
        let mut links = Vec::with_capacity(q * rho.len());
        let [nx, ny, _] = shape;
        for (i, &r) in rho.iter().enumerate() {
            let here = [i % nx, (i / nx) % ny, i / (nx * ny)];
            for (a, &dir) in C[..q].iter().enumerate() {
                f.push(weights[a] * r);
                let mut reflected = dir;
                let [x, y, z] = std::array::from_fn(|k| {
                    let p = here[k] as isize + dir[k] as isize;
                    if mirror && !(0..shape[k] as isize).contains(&p) {
                        reflected[k] *= -1;
                        here[k]
                    } else {
                        p.rem_euclid(shape[k] as isize) as usize
                    }
                });
                let b = if reflected == dir {
                    a
                } else {
                    C.iter().position(|&d| d == reflected).unwrap()
                };
                links.push(q * (x + nx * (y + ny * z)) + b);
            }
        }
        Ok(Self {
            spec,
            q,
            weights,
            solid,
            links,
            next: vec![0.; f.len()],
            f,
            psi: vec![0.; rho.len()],
            rho,
        })
    }

    pub fn densities(&self) -> &[f64] {
        &self.rho
    }
    /// Guo forcing, including the half-step velocity shift.
    pub fn step(&mut self) -> Result<(), &'static str> {
        let s = self.spec;
        let omega = s.tau.recip();
        let ads = s.g_ads();
        for (v, &r) in self.psi.iter_mut().zip(&self.rho) {
            *v = s.psi(r);
        }
        let q = self.q;
        for (i, &rho) in self.rho.iter().enumerate() {
            if self.solid[i] {
                continue;
            }
            let mut force = [0.; 3];
            let mut u = [0.; 3];
            let f = &self.f[i * q..(i + 1) * q];
            let links = &self.links[i * q..(i + 1) * q];
            for a in 1..q {
                let j = links[a] / q;
                let interaction = if self.solid[j] {
                    ads
                } else {
                    s.g * self.psi[j]
                };
                let k = -self.psi[i] * self.weights[a] * interaction;
                let c = C[a].map(f64::from);
                force[0] += k * c[0];
                force[1] += k * c[1];
                force[2] += k * c[2];
                u[0] += f[a] * c[0];
                u[1] += f[a] * c[1];
                u[2] += f[a] * c[2];
            }
            for k in 0..3 {
                u[k] = (u[k] + 0.5 * force[k]) / rho;
            }
            let base = 1. - 1.5 * dot(u, u);
            let uf = dot(u, force);
            for a in 0..q {
                let c = C[a].map(f64::from);
                let cu = dot(u, c);
                let eq = rho * (base + 3. * cu + 4.5 * cu * cu);
                let guo = (1. - 0.5 * omega) * 3. * ((1. + 3. * cu) * dot(c, force) - uf);
                let dest = if self.solid[links[a] / q] {
                    i * q + 1 + ((a - 1) ^ 1)
                } else {
                    links[a]
                };
                self.next[dest] = (1. - omega) * f[a] + self.weights[a] * (omega * eq + guo);
            }
        }
        std::mem::swap(&mut self.f, &mut self.next);
        for (i, cell) in self.f.chunks_exact(q).enumerate() {
            if !self.solid[i] {
                let r: f64 = cell.iter().sum();
                if !r.is_finite() || r <= 0. {
                    return Err("unstable Shan-Chen step");
                }
                self.rho[i] = r;
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum Inclusion {
    Droplet,
    Bubble,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct InterfaceReport {
    pub rho_l: f64,
    pub rho_v: f64,
    pub radius: f64,
    pub pressure_jump: f64,
    pub surface_tension: f64,
    pub steps: usize,
    /// Relative change in bulk pressure contrast, or relative EOS error for analytic balance.
    pub residual: f64,
}

/// Exact continuum cylinder (D2) or sphere (D3) pressure contrast.
pub fn young_laplace(surface_tension: f64, radius: f64, dimensions: usize) -> f64 {
    assert!(matches!(dimensions, 2 | 3) && radius > 0.);
    (dimensions - 1) as f64 * surface_tension / radius
}

/// Relax a flat interface between mirror planes to obtain coexistence densities.
/// Integrate the normal minus tangential link stress, summed by parts.
pub fn planar_coexistence(spec: ShanChenSpec) -> Result<(f64, f64, f64), &'static str> {
    if !spec.valid() || spec.g * spec.rho0 >= -4. {
        return Err("no subcritical two-phase EOS");
    }
    let rho = (0..32)
        .map(|i| spec.rho0 * (1. + 0.8 * ((15.5 - i as f64) / 2.).tanh()))
        .collect();
    let mut grid = ShanChenLattice::build([32, 1, 1], rho, vec![false; 32], spec, true)?;
    for _ in 0..9000 {
        grid.step()?;
    }
    let r = grid.densities();
    if r[0] - r[31] < 0.1 * spec.rho0
        || (spec.pressure(r[0]) - spec.pressure(r[31])).abs() > 1e-5 * spec.rho0
    {
        return Err("flat interface did not equilibrate");
    }
    let gamma = -spec.g / 18.
        * r.windows(2)
            .map(|w| (spec.psi(w[1]) - spec.psi(w[0])).powi(2))
            .sum::<f64>();
    Ok((r[0], r[31], gamma))
}

/// Relax a circular or spherical inclusion. The pressure measurement uses
/// the homogeneous EOS at opposite bulk plateaus, never the Laplace law.
/// Radius is the interpolated mid-density crossing on the positive x axis.
pub fn simulate_inclusion(
    spec: ShanChenSpec,
    kind: Inclusion,
    dimensions: usize,
    radius: usize,
    max_steps: usize,
) -> Result<InterfaceReport, &'static str> {
    if !matches!(dimensions, 2 | 3) || !(8..=128).contains(&radius) || max_steps < 100 {
        return Err("expected 2D/3D, radius 8..128 and at least 100 steps");
    }
    let (liquid, vapor, _) = planar_coexistence(spec)?;
    let (inside, outside) = match kind {
        Inclusion::Droplet => (liquid, vapor),
        Inclusion::Bubble => (vapor, liquid),
    };
    let n = radius + 12;
    let nz = if dimensions == 2 { 1 } else { n };
    let size = n * n * nz;
    let mut rho = Vec::with_capacity(size);
    for i in 0..size {
        let square = |x: usize| (x as f64 + 0.5).powi(2);
        let d = (square(i % n) + square(i / n % n) + if nz == 1 { 0. } else { square(i / n / n) })
            .sqrt();
        rho.push(outside + 0.5 * (inside - outside) * (1. + ((radius as f64 - d) / 2.).tanh()));
    }
    let mut grid = ShanChenLattice::build([n, n, nz], rho, vec![false; size], spec, true)?;
    let mut last = 0.;
    let mut residual = 0.;
    let mut stable = 0;
    let mut steps = 0;
    for step in 1..=max_steps {
        grid.step()?;
        steps = step;
        if step % 25 == 0 || step == max_steps {
            let dp = spec.pressure(grid.rho[0]) - spec.pressure(grid.rho[size - 1]);
            residual = (dp - last).abs() / dp.abs().max(1e-12);
            last = dp;
            if residual < 0.001 {
                stable += 1;
            } else {
                stable = 0;
            }
            if stable >= 6 {
                break;
            }
        }
    }
    if stable < 6 {
        return Err("bulk pressures did not converge within step budget");
    }
    let r = &grid.rho;
    let (a, b) = (r[0], r[size - 1]);
    if (a - b) / (inside - outside) < 0.5 || last <= 0. {
        return Err("inclusion collapsed or unresolved");
    }
    let mid = (a + b) * 0.5;
    let i = r[..n]
        .windows(2)
        .position(|w| (w[0] - mid) * (w[1] - mid) <= 0.)
        .ok_or("no interface crossing")?;
    let radius = i as f64 + 0.5 + (mid - r[i]) / (r[i + 1] - r[i]);
    Ok(InterfaceReport {
        rho_l: a.max(b),
        rho_v: a.min(b),
        radius,
        pressure_jump: last,
        surface_tension: last * radius / (dimensions - 1) as f64,
        steps,
        residual,
    })
}

/// Exact mechanical balance for a prescribed exterior bulk density. Use
/// the planar link tension and invert the EOS on the stable interior branch.
/// This sets the far-field pressure explicitly, unlike the closed lattice
/// which conserves mass and allows its exterior density to drift.
pub fn equilibrium_inclusion(
    spec: ShanChenSpec,
    kind: Inclusion,
    dimensions: usize,
    radius: f64,
    exterior_density: f64,
) -> Result<InterfaceReport, &'static str> {
    if !matches!(dimensions, 2 | 3)
        || radius <= 0.
        || !radius.is_finite()
        || exterior_density <= 0.
        || !exterior_density.is_finite()
    {
        return Err("invalid equilibrium boundary");
    }
    let (_, _, gamma) = planar_coexistence(spec)?;
    let dp = young_laplace(gamma, radius, dimensions);
    let target = spec.pressure(exterior_density) + dp;
    // dp/drho=0 at y(1-y)=-1/(G rho0), y=exp(-rho/rho0).
    let disc = (1. + 4. / (spec.g * spec.rho0)).sqrt();
    let vapor_limit = -spec.rho0 * (0.5 * (1. + disc)).ln();
    let liquid_limit = -spec.rho0 * (0.5 * (1. - disc)).ln();
    let (mut lo, mut hi) = match kind {
        Inclusion::Droplet if exterior_density <= vapor_limit => {
            (liquid_limit, 3. * target - 0.5 * spec.g * spec.rho0.powi(2))
        }
        Inclusion::Bubble if exterior_density >= liquid_limit => (0., vapor_limit),
        _ => return Err("exterior density outside stable branch"),
    };
    if !target.is_finite() || spec.pressure(lo) > target || spec.pressure(hi) < target {
        return Err("requested pressure exceeds stable branch");
    }
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if spec.pressure(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let inner = (lo + hi) * 0.5;
    Ok(InterfaceReport {
        rho_l: inner.max(exterior_density),
        rho_v: inner.min(exterior_density),
        radius,
        pressure_jump: dp,
        surface_tension: gamma,
        steps: 0,
        residual: (spec.pressure(inner) - target).abs() / dp,
    })
}
