//! Single-species Bird NTC in one spatial dimension with 3D velocities.
//! Equal statistical weights, elastic VHS collisions, unit transverse area.
use super::{
    AMU, KB, Vector,
    orbit::{add, dot, scale},
    positive,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, SQRT_2, TAU};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Gas {
    N2,
    Ar,
    Xe,
}

impl Gas {
    // Mass (u), nominal VHS diameter (m) at 273 K, viscosity exponent,
    // Gamma(5/2 - exponent). Fixed reference sets, not gas mixtures.
    fn parameters(self) -> (f64, f64, f64, f64) {
        match self {
            Self::N2 => (28.0134, 4.17e-10, 0.74, 0.9213748846111611),
            Self::Ar => (39.948, 4.17e-10, 0.81, 0.9067818160205746),
            Self::Xe => (131.293, 5.74e-10, 0.85, 0.9001168163172315),
        }
    }
    pub fn mass_kg(self) -> f64 {
        self.parameters().0 * AMU
    }
    pub fn mean_free_path_m(self, density_m3: f64, temp_k: f64) -> f64 {
        let (_, d, w, _) = self.parameters();
        (temp_k / 273.).powf(w - 0.5) / (SQRT_2 * PI * d * d * density_m3)
    }
    pub fn sigma_g_m3_s(self, g_m_s: f64) -> f64 {
        let (_, d, w, gamma) = self.parameters();
        PI * d * d / gamma
            * (4. * KB * 273. / self.mass_kg()).powf(w - 0.5)
            * g_m_s.powf(2. - 2. * w)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Molecule {
    pub x_m: f64,
    pub velocity_m_s: Vector,
    /// Optional frozen internal energy transported between boundaries.
    pub internal_j: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GasMoments {
    pub mean_m_s: Vector,
    pub temperature_k: f64,
    /// Normalized component fourth moment pooled over all three axes.
    pub kurtosis: f64,
    pub kinetic_j: f64,
    pub momentum_kg_m_s: Vector,
}

pub fn gas_moments(gas: Gas, particles: &[Molecule]) -> Result<GasMoments, &'static str> {
    if particles.is_empty() {
        return Err("empty gas");
    }
    let n = particles.len() as f64;
    let mut sum = [0.; 3];
    let mut energy = 0.;
    for m in particles {
        let v = m.velocity_m_s;
        sum = add(sum, v);
        energy += dot(v, v);
    }
    let mean = scale(sum, 1. / n);
    let mut second = 0.;
    let mut fourth = 0.;
    for m in particles {
        let v = add(m.velocity_m_s, scale(mean, -1.));
        second += dot(v, v);
        fourth += v.iter().map(|x| x.powi(4)).sum::<f64>();
    }
    let variance = second / (3. * n);
    if !positive(&[variance]) || !fourth.is_finite() {
        return Err("undefined thermal moments");
    }
    let mass = gas.mass_kg();
    Ok(GasMoments {
        mean_m_s: mean,
        temperature_k: variance * mass / KB,
        kurtosis: fourth / (3. * n * variance * variance),
        kinetic_j: 0.5 * mass * energy,
        momentum_kg_m_s: scale(sum, mass),
    })
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Dsmc {
    pub gas: Gas,
    pub length_m: f64,
    pub cells: usize,
    /// Real molecules represented per square metre by each simulated molecule.
    pub weight_m2: f64,
    pub particles: Vec<Molecule>,
    pub seed: u64,
}

impl Dsmc {
    // SplitMix64. Open interval for logarithms and integer bucket selection.
    pub(super) fn uniform(&mut self) -> f64 {
        self.seed = self.seed.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.seed;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        (((z ^ (z >> 31)) >> 12) as f64 + 0.5) / 4503599627370496.
    }
    pub(super) fn thermal_pair(&mut self, sigma: f64) -> [f64; 2] {
        let r = sigma * (-2. * self.uniform().ln()).sqrt();
        let (s, c) = (TAU * self.uniform()).sin_cos();
        [r * c, r * s]
    }

    /// Periodic streaming keeps total momentum and energy in the closed box.
    /// Use a step small compared to a cell transit and mean collision time.
    pub fn step_periodic(&mut self, dt_s: f64) -> Result<usize, &'static str> {
        if !positive(&[self.length_m, self.weight_m2, dt_s]) || !(1..=65536).contains(&self.cells) {
            return Err("invalid DSMC domain or timestep");
        }
        for p in &mut self.particles {
            p.x_m = (p.x_m + p.velocity_m_s[0] * dt_s).rem_euclid(self.length_m);
        }
        self.collide(dt_s)
    }

    pub(super) fn bins(&self) -> Vec<Vec<usize>> {
        let mut bins = vec![vec![]; self.cells];
        for (i, p) in self.particles.iter().enumerate() {
            let j = (p.x_m / self.length_m * self.cells as f64) as usize;
            bins[j.min(self.cells - 1)].push(i);
        }
        bins
    }

    pub(super) fn collide(&mut self, dt: f64) -> Result<usize, &'static str> {
        let mut accepted = 0;
        let dx = self.length_m / self.cells as f64;
        for bin in self.bins() {
            let n = bin.len();
            if n < 2 {
                continue;
            }
            let velocity = |&i: &usize| self.particles[i].velocity_m_s;
            let mean = scale(bin.iter().map(velocity).fold([0.; 3], add), 1. / n as f64);
            // 2 sum |v_i - mean|^2 bounds any pair's g^2 and is invariant
            // under collisions, including newly sampled pairs in this step.
            let sum: f64 = bin
                .iter()
                .map(velocity)
                .map(|v| {
                    let c = add(v, scale(mean, -1.));
                    dot(c, c)
                })
                .sum();
            let majorant = self.gas.sigma_g_m3_s((2. * sum).sqrt());
            let expected = 0.5 * n as f64 * (n - 1) as f64 * self.weight_m2 / dx * majorant * dt;
            if !expected.is_finite() || expected > 1e7 {
                return Err("excessive NTC rate, reduce timestep or loading");
            }
            let trials = (expected + self.uniform()) as usize;
            for _ in 0..trials {
                let a = (self.uniform() * n as f64) as usize;
                let b = (self.uniform() * (n - 1) as f64) as usize;
                let (i, j) = (bin[a], bin[b + usize::from(b >= a)]);
                let u = self.particles[i].velocity_m_s;
                let v = self.particles[j].velocity_m_s;
                let g = add(u, scale(v, -1.));
                let speed = dot(g, g).sqrt();
                if self.uniform() * majorant >= self.gas.sigma_g_m3_s(speed) {
                    continue;
                }
                let center = scale(add(u, v), 0.5);
                let z = 2. * self.uniform() - 1.;
                let r = (1. - z * z).sqrt();
                let (sin, cos) = (TAU * self.uniform()).sin_cos();
                let relative = scale([r * cos, r * sin, z], 0.5 * speed);
                self.particles[i].velocity_m_s = add(center, relative);
                self.particles[j].velocity_m_s = add(center, scale(relative, -1.));
                accepted += 1;
            }
        }
        Ok(accepted)
    }
}
