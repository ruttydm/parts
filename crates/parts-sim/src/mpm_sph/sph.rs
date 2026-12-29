//! Free surface SPH in a closed rectangular tank. The one-layer XZ slice
//! represents one metre of depth. Symmetric pairs conserve linear momentum.
use super::constitutive::*;
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct SphSloshSpec {
    pub tank_m: Vector,
    /// Initial liquid block at the tank origin. ny=1 selects the XZ slice.
    pub counts: [usize; 3],
    pub spacing_m: f64,
    pub density_kg_m3: f64,
    pub sound_speed_m_s: f64,
    pub gravity_m_s2: Vector,
    pub initial_velocity_m_s: Vector,
    /// Fraction of kernel-weighted relative velocity mixed per step.
    pub xsph: f64,
    /// Zero selects WCSPH. Positive values add Jacobi density-rate and
    /// predicted density projections to the Tait predictor.
    pub projection_iterations: usize,
    pub max_dt_s: f64,
    pub duration_s: f64,
}
impl Default for SphSloshSpec {
    fn default() -> Self {
        Self {
            tank_m: [0.6, 1., 0.4],
            counts: [10, 1, 16],
            spacing_m: 0.01,
            density_kg_m3: 1000.,
            sound_speed_m_s: 14.,
            gravity_m_s2: [0., 0., -9.81],
            initial_velocity_m_s: [0.; 3],
            xsph: 0.02,
            projection_iterations: 2,
            max_dt_s: 0.00025,
            duration_s: 0.2,
        }
    }
}
#[derive(Debug, Default)]
pub struct SphSloshReport {
    pub positions_m: Vec<Vector>,
    pub velocities_m_s: Vec<Vector>,
    /// Time and rightmost particle surface, including half the particle spacing.
    pub front_history: Vec<[f64; 2]>,
    pub initial_mass_kg: f64,
    pub final_mass_kg: f64,
    /// Scalar sum of normal impulse magnitudes, all six faces.
    pub wall_impulse_ns: f64,
    pub right_wall_impulse_ns: f64,
    /// Net force exerted by the fluid on the tank, averaged over the run.
    pub tank_force_n: Vector,
    pub elapsed_s: f64,
    pub diagnostics: Vec<&'static str>,
}

/// M4 cubic kernel W and radial derivative dW/dr, support radius 2h.
pub fn cubic_spline_kernel(r: f64, h: f64, slice: bool) -> (f64, f64) {
    let q = r / h;
    if q >= 2. {
        return (0., 0.);
    }
    let a = if slice {
        10. / (7. * PI * h * h)
    } else {
        1. / (PI * h * h * h)
    };
    if q < 1. {
        (
            a * (1. - 1.5 * q * q + 0.75 * q * q * q),
            a / h * (-3. * q + 2.25 * q * q),
        )
    } else {
        (
            a * 0.25 * (2. - q).powi(3),
            -a / h * 0.75 * (2. - q).powi(2),
        )
    }
}
struct Pair {
    i: usize,
    j: usize,
    weight: f64,
    grad: Vector,
}
#[derive(Default)]
struct Neighbors {
    cells: HashMap<[i32; 3], Vec<usize>>,
    pairs: Vec<Pair>,
}
impl Neighbors {
    fn build(&mut self, positions: &[Vector], h: f64, slice: bool, volume: f64, ratio: &mut [f64]) {
        self.cells.clear();
        self.pairs.clear();
        ratio.fill(volume * cubic_spline_kernel(0., h, slice).0);
        let dy = i32::from(!slice);
        for (i, &p) in positions.iter().enumerate() {
            let cell = p.map(|x| (x / (2. * h)).floor() as i32);
            let [cx, cy, cz] = cell;
            for z in cz - 1..=cz + 1 {
                for y in cy - dy..=cy + dy {
                    for x in cx - 1..=cx + 1 {
                        let Some(bucket) = self.cells.get(&[x, y, z]) else {
                            continue;
                        };
                        for &j in bucket {
                            let delta = sub(p, positions[j]);
                            let r = norm(delta);
                            if r >= 2. * h {
                                continue;
                            }
                            let (w, dw) = cubic_spline_kernel(r, h, slice);
                            let weight = volume * w;
                            let grad = delta.map(|e| e * volume * dw / r.max(1e-12 * h));
                            ratio[i] += weight;
                            ratio[j] += weight;
                            self.pairs.push(Pair { i, j, weight, grad });
                        }
                    }
                }
            }
            self.cells.entry(cell).or_default().push(i);
        }
    }
}
fn pair_add(v: &mut [Vector], i: usize, j: usize, amount: Vector) {
    for (d, x) in amount.into_iter().enumerate() {
        v[i][d] += x;
        v[j][d] -= x
    }
}

/// For D_i = Σ V ∇W_ij · (v_i-v_j), diag(DDᵀ) includes both the
/// center gradient and each neighbor gradient. Apply −Dᵀ k in pairs.
fn project(pairs: &[Pair], v: &mut [Vector], ratio: &[f64], dt: f64, iterations: usize) {
    if iterations == 0 {
        return;
    }
    let mut center = vec![[0.; 3]; v.len()];
    let mut diagonal = vec![0.; v.len()];
    for &Pair { i, j, grad, .. } in pairs {
        pair_add(&mut center, i, j, grad);
        let g2 = dot(grad, grad);
        diagonal[i] += g2;
        diagonal[j] += g2;
    }
    for (a, c) in diagonal.iter_mut().zip(center) {
        *a += dot(c, c)
    }
    let mut k = vec![0.; v.len()];
    for density_pass in [false, true] {
        for _ in 0..iterations {
            k.fill(0.);
            for &Pair { i, j, grad, .. } in pairs {
                let rate = dot(grad, sub(v[i], v[j]));
                k[i] += rate;
                k[j] += rate;
            }
            for (i, ki) in k.iter_mut().enumerate() {
                let bias = if density_pass {
                    (ratio[i] - 1.) / dt
                } else {
                    0.
                };
                // Free surfaces can expand. Do not enforce zero divergence in spray.
                *ki = if diagonal[i] > 1e-12 && (density_pass || ratio[i] > 0.95) {
                    0.4 * (*ki + bias).max(0.) / diagonal[i]
                } else {
                    0.
                };
            }
            for &Pair { i, j, grad, .. } in pairs {
                pair_add(v, i, j, grad.map(|x| -(k[i] + k[j]) * x));
            }
        }
    }
}

fn valid(s: &SphSloshSpec) -> bool {
    let pos = |x: f64| x.is_finite() && x > 0.;
    let n = s.counts.into_iter().fold(1usize, usize::saturating_mul);
    (1..=1_000_000).contains(&n)
        && pos(s.spacing_m)
        && pos(s.density_kg_m3)
        && pos(s.sound_speed_m_s)
        && pos(s.max_dt_s)
        && pos(s.duration_s)
        && s.projection_iterations <= 100
        && (0.0..=1.).contains(&s.xsph)
        && (0..3).all(|d| {
            pos(s.tank_m[d])
                && s.tank_m[d] / s.spacing_m < 1e8
                && s.counts[d] as f64 * s.spacing_m <= s.tank_m[d] + 1e-12
        })
        && s.gravity_m_s2
            .iter()
            .chain(&s.initial_velocity_m_s)
            .all(|x| x.is_finite())
}

pub fn simulate_sph_slosh(s: &SphSloshSpec) -> SphSloshReport {
    let mut out = SphSloshReport::default();
    if !valid(s) {
        out.diagnostics.push("#INPUT!");
        return out;
    }
    let [nx, ny, nz] = s.counts;
    let slice = ny == 1;
    let dx = s.spacing_m;
    let h = 1.3 * dx;
    let volume = if slice { dx * dx } else { dx.powi(3) };
    let mass = volume * s.density_kg_m3;
    let c = s.sound_speed_m_s;
    let mut v0 = s.initial_velocity_m_s;
    let mut gravity = s.gravity_m_s2;
    if slice {
        v0[1] = 0.;
        gravity[1] = 0.
    }
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                out.positions_m
                    .push([x, y, z].map(|i| (i as f64 + 0.5) * dx));
                out.velocities_m_s.push(v0);
            }
        }
    }
    let n = out.positions_m.len();
    out.initial_mass_kg = mass * n as f64;
    out.front_history.push([0., nx as f64 * dx]);
    let mut neighbors = Neighbors::default();
    let mut ratio = vec![0.; n];
    let mut pressure = vec![0.; n];
    let mut dv = vec![[0.; 3]; n];
    let mut impulse = [0.; 3];
    while out.elapsed_s < s.duration_s {
        let v = &mut out.velocities_m_s;
        let vmax = v.iter().copied().map(norm).fold(0., f64::max);
        let dt = s
            .max_dt_s
            .min(0.25 * h / (c + vmax))
            .min(s.duration_s - out.elapsed_s);
        if dt <= 0. || out.front_history.len() > 100_000 {
            out.diagnostics.push("#UNSTABLE!");
            break;
        }
        neighbors.build(&out.positions_m, h, slice, volume, &mut ratio);
        for (p, &r) in pressure.iter_mut().zip(&ratio) {
            // Tait EOS with γ=7, scaled by ρ₀/ρ². No tensile pressure in air.
            *p = c * c / 7. * (r.powi(7) - 1.).max(0.) / (r * r);
        }
        dv.fill(gravity.map(|a| dt * a));
        for &Pair { i, j, grad, weight } in &neighbors.pairs {
            let visc = s.xsph * 2. * weight / (ratio[i] + ratio[j]);
            let delta = std::array::from_fn(|d| {
                -dt * (pressure[i] + pressure[j]) * grad[d] + visc * (v[j][d] - v[i][d])
            });
            pair_add(&mut dv, i, j, delta);
        }
        for (vi, delta) in v.iter_mut().zip(&dv) {
            for d in 0..3 {
                vi[d] += delta[d]
            }
        }
        project(&neighbors.pairs, v, &ratio, dt, s.projection_iterations);
        let mut front = 0f64;
        for (x, u) in out.positions_m.iter_mut().zip(v) {
            for d in 0..3 {
                if slice && d == 1 {
                    continue;
                }
                let old = u[d];
                // Short-range penalty followed by a non-penetration projection.
                let gap = x[d].min(s.tank_m[d] - x[d]);
                let sign = if x[d] < s.tank_m[d] / 2. { 1. } else { -1. };
                u[d] += sign * dt * (c / dx).powi(2) * (0.5 * dx - gap).max(0.);
                x[d] += dt * u[d];
                if x[d] < 0.25 * dx {
                    x[d] = 0.25 * dx;
                    u[d] = u[d].max(0.)
                }
                if x[d] > s.tank_m[d] - 0.25 * dx {
                    x[d] = s.tank_m[d] - 0.25 * dx;
                    u[d] = u[d].min(0.)
                }
                let reaction = mass * (old - u[d]);
                out.wall_impulse_ns += reaction.abs();
                if d == 0 {
                    out.right_wall_impulse_ns += reaction.max(0.)
                }
                impulse[d] += reaction;
            }
            front = front.max(x[0] + 0.5 * dx);
        }
        out.elapsed_s += dt;
        out.front_history
            .push([out.elapsed_s, front.min(s.tank_m[0])]);
        if !out.wall_impulse_ns.is_finite() || out.velocities_m_s.iter().any(|&v| norm(v) > c) {
            out.diagnostics.push("#UNSTABLE!");
            break;
        }
    }
    out.final_mass_kg = mass * out.positions_m.len() as f64;
    if out.elapsed_s > 0. {
        out.tank_force_n = impulse.map(|j| j / out.elapsed_s)
    }
    out
}
