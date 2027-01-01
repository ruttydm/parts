//! Normal flow onto a diffuse, fully accommodating plate. Open upstream
//! reservoir, no lateral gradients. N2 has frozen rotational energy between
//! boundary interactions. No chemistry, dissociation or radiation.
use super::{Dsmc, Gas, KB, KNUDSEN_HEAT, Molecule, gas_moments, orbit::dot, positive};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FlowSpec {
    pub gas: Gas,
    pub density_m3: f64,
    pub speed_m_s: f64,
    pub temperature_k: f64,
    pub wall_k: f64,
    pub length_m: f64,
    pub heat_limit_w_m2: f64,
    pub seed: u64,
    pub cells: usize,
    pub particles_per_cell: usize,
    pub warmup_steps: usize,
    pub sample_steps: usize,
}
impl Default for FlowSpec {
    fn default() -> Self {
        Self {
            gas: Gas::N2,
            density_m3: 1.2e19,
            speed_m_s: 7800.,
            temperature_k: 195.,
            wall_k: 400.,
            length_m: 0.1,
            heat_limit_w_m2: 20000.,
            seed: 5976,
            cells: 10,
            particles_per_cell: 32,
            warmup_steps: 400,
            sample_steps: 800,
        }
    }
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct WallFlux {
    pub heat_w_m2: f64,
    pub drag_coefficient: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FlowReport {
    pub knudsen: f64,
    /// Final instantaneous cell moments. None for empty or cold cells.
    pub local_knudsen: Vec<Option<f64>>,
    pub free_molecular: WallFlux,
    pub sampled: WallFlux,
    pub impacts: usize,
    pub collisions: usize,
    pub diagnostics: Vec<String>,
}

impl FlowSpec {
    fn validate(&self) -> Result<(), &'static str> {
        if !positive(&[
            self.density_m3,
            self.speed_m_s,
            self.temperature_k,
            self.wall_k,
            self.length_m,
            self.heat_limit_w_m2,
        ]) {
            return Err("invalid upstream or wall state");
        }
        Ok(())
    }
    fn rotation(&self, temp: f64) -> f64 {
        if matches!(self.gas, Gas::N2) {
            KB * temp
        } else {
            0.
        }
    }
    fn sigma(&self, temp: f64) -> f64 {
        (KB * temp / self.gas.mass_kg()).sqrt()
    }
    fn dynamic_pressure(&self) -> f64 {
        0.5 * self.gas.mass_kg() * self.density_m3 * self.speed_m_s.powi(2)
    }
    /// Half-space moments of a drifting Maxwellian. The positive-term
    /// expansion computes Phi(x) for x >= 0 without an erf dependency.
    fn incident(&self) -> [f64; 3] {
        let sigma = self.sigma(self.temperature_k);
        let u = self.speed_m_s;
        let x = u / sigma;
        let pdf = (-0.5 * x * x).exp() / (2. * PI).sqrt();
        let m0 = if x >= 8.3 {
            1.
        } else {
            let mut term = x;
            let mut sum = x;
            for k in 1..160 {
                term *= x * x / (2 * k + 1) as f64;
                sum += term;
                if term <= f64::EPSILON * sum {
                    break;
                }
            }
            0.5 + pdf * sum
        };
        let m1 = u * m0 + sigma * pdf;
        let m2 = u * m1 + sigma * sigma * m0;
        [m1, m2, u * m2 + 2. * sigma * sigma * m1]
    }
}

/// Schaaf–Chambre free-molecular normal-incidence limit by half-range
/// integration. Effusing molecules carry 2 kT of translational energy.
pub fn free_molecular_flux(s: &FlowSpec) -> Result<WallFlux, &'static str> {
    s.validate()?;
    let [m1, m2, m3] = s.incident();
    let m = s.gas.mass_kg();
    let incoming = 0.5 * m * m3 + m1 * (KB * s.temperature_k + s.rotation(s.temperature_k));
    let outgoing = m1 * (2. * KB * s.wall_k + s.rotation(s.wall_k));
    let pressure = s.density_m3 * m * (m2 + m1 * (PI / 2.).sqrt() * s.sigma(s.wall_k));
    let flux = WallFlux {
        heat_w_m2: s.density_m3 * (incoming - outgoing),
        drag_coefficient: pressure / s.dynamic_pressure(),
    };
    if !flux.heat_w_m2.is_finite() || !flux.drag_coefficient.is_finite() {
        return Err("nonfinite free-molecular flux");
    }
    Ok(flux)
}

// Sample the flux-weighted incident law v f(v), v>0. The envelope is
// [U + max(0,v-U)] f(v), a Gaussian plus a shifted Rayleigh distribution.
fn incident_speed(d: &mut Dsmc, u: f64, sigma: f64) -> f64 {
    loop {
        if d.uniform() * (u + sigma / (2. * PI).sqrt()) >= u {
            return u + sigma * (-2. * d.uniform().ln()).sqrt();
        }
        let v = u + d.thermal_pair(sigma)[0];
        if v > u * d.uniform() {
            return v;
        }
    }
}

pub fn simulate_plate(s: &FlowSpec) -> Result<FlowReport, &'static str> {
    let free = free_molecular_flux(s)?;
    if !(1..=512).contains(&s.cells)
        || !(2..=4096).contains(&s.particles_per_cell)
        || s.sample_steps == 0
        || s.warmup_steps.checked_add(s.sample_steps).is_none()
    {
        return Err("invalid sampling grid or duration");
    }
    let dx = s.length_m / s.cells as f64;
    let sigma = s.sigma(s.temperature_k);
    let wall = s.sigma(s.wall_k);
    let dt = 0.3 * dx / (s.speed_m_s + 4. * sigma.max(wall));
    let mut d = Dsmc {
        gas: s.gas,
        length_m: s.length_m,
        cells: s.cells,
        weight_m2: s.density_m3 * dx / s.particles_per_cell as f64,
        particles: vec![],
        seed: s.seed,
    };
    let injected = s.density_m3 * s.incident()[0] * dt / d.weight_m2;
    if !positive(&[dt, d.weight_m2, injected]) {
        return Err("invalid reservoir flux");
    }
    let m = s.gas.mass_kg();
    let mut impacts = 0;
    let mut collisions = 0;
    let mut heat = 0.;
    let mut impulse = 0.;
    // Empty start, then a continuous reservoir. Random crossing times avoid
    // synchronized particle sheets even in the cold-beam limit.
    for step in 0..s.warmup_steps + s.sample_steps {
        let arrivals = (injected + d.uniform()) as usize;
        for _ in 0..arrivals {
            let vx = incident_speed(&mut d, s.speed_m_s, sigma);
            let [vy, vz] = d.thermal_pair(sigma);
            let x_m = -vx * dt * d.uniform();
            d.particles.push(Molecule {
                x_m,
                velocity_m_s: [vx, vy, vz],
                internal_j: s.rotation(s.temperature_k),
            });
        }
        for i in 0..d.particles.len() {
            let mut p = d.particles[i];
            let v = p.velocity_m_s;
            p.x_m += v[0] * dt;
            if p.x_m >= s.length_m {
                let remaining = (p.x_m - s.length_m) / v[0];
                let [y, z] = d.thermal_pair(wall);
                let out = [-wall * (-2. * d.uniform().ln()).sqrt(), y, z];
                if step >= s.warmup_steps {
                    impacts += 1;
                    impulse += m * (v[0] - out[0]);
                    heat +=
                        0.5 * m * (dot(v, v) - dot(out, out)) + p.internal_j - s.rotation(s.wall_k);
                }
                p.velocity_m_s = out;
                p.x_m = s.length_m + remaining * out[0];
                p.internal_j = s.rotation(s.wall_k);
            }
            d.particles[i] = p;
        }
        d.particles.retain(|p| p.x_m >= 0.);
        collisions += d.collide(dt)?;
    }
    if impacts == 0 {
        return Err("no sampled wall impacts");
    }
    let rate = d.weight_m2 / (dt * s.sample_steps as f64);
    let sampled = WallFlux {
        heat_w_m2: rate * heat,
        drag_coefficient: rate * impulse / s.dynamic_pressure(),
    };
    if !sampled.heat_w_m2.is_finite() || !sampled.drag_coefficient.is_finite() {
        return Err("nonfinite wall sample");
    }
    let kn = |n, t| s.gas.mean_free_path_m(n, t) / s.length_m;
    let local_knudsen = d
        .bins()
        .iter()
        .map(|bin| {
            let particles: Vec<_> = bin.iter().map(|&i| d.particles[i]).collect();
            let moments = gas_moments(s.gas, &particles).ok()?;
            Some(kn(
                bin.len() as f64 * d.weight_m2 / dx,
                moments.temperature_k,
            ))
        })
        .collect();
    let mut diagnostics = vec![];
    if sampled.heat_w_m2 > s.heat_limit_w_m2 {
        diagnostics.push(KNUDSEN_HEAT.to_string());
    }
    Ok(FlowReport {
        knudsen: kn(s.density_m3, s.temperature_k),
        local_knudsen,
        free_molecular: free,
        sampled,
        impacts,
        collisions,
        diagnostics,
    })
}
