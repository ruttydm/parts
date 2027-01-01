//! Electrostatic PIC. Cartesian electrodes normal to x, SI dimensions.
use super::{E_CHARGE, EPSILON_0, Ion, Particle, boris_push, positive};
use serde::{Deserialize, Serialize};

pub fn child_langmuir_a_m2(ion: Ion, voltage_v: f64, gap_m: f64) -> f64 {
    (4. / 9.) * EPSILON_0 * (2. * E_CHARGE / ion.mass_kg()).sqrt() * voltage_v.powf(1.5)
        / gap_m.powi(2)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DiodeReport {
    pub gap_m: f64,
    pub electric_v_m: Vec<f64>,
    pub current_density_a_m2: f64,
    pub potential_v: Vec<f64>,
    pub charge_density_c_m3: Vec<f64>,
    pub transit_s: f64,
    pub iterations: usize,
}

impl DiodeReport {
    /// Linear gather of the nodal field. Returns None outside the electrodes.
    pub fn interpolate(&self, x_m: f64) -> Option<f64> {
        if !(0.0..=self.gap_m).contains(&x_m)
            || self.electric_v_m.len() < 2
            || !positive(&[self.gap_m])
        {
            return None;
        }
        let n = self.electric_v_m.len() - 1;
        let s = x_m / self.gap_m * n as f64;
        let i = (s as usize).min(n - 1);
        let a = s - i as f64;
        Some((1. - a) * self.electric_v_m[i] + a * self.electric_v_m[i + 1])
    }
}

/// Steady cold-emission PIC by successive trajectory deposition. Per unit
/// current, a particle sheet represents its residence time in a subinterval.
/// Exact work in each linear potential segment gives its time of flight.
/// Integrate Gauss's law with E(0)=0, then choose the injected current that
/// gives the specified electrode drop. No analytical current in this loop.
pub fn solve_diode(
    ion: Ion,
    screen_v: f64,
    accel_v: f64,
    gap_m: f64,
    cells: usize,
) -> Result<DiodeReport, &'static str> {
    let drop = screen_v - accel_v;
    if !positive(&[drop, gap_m]) || !(8..=65536).contains(&cells) {
        return Err("invalid extraction gap, voltage or resolution");
    }
    let dx = gap_m / cells as f64;
    let mut work: Vec<_> = (0..=cells)
        .map(|i| drop * i as f64 / cells as f64)
        .collect();
    let mut sheets = vec![0.; cells + 1];
    let mut next = vec![0.; cells + 1];
    let qm = E_CHARGE / ion.mass_kg();
    for iterations in 1..=100 {
        sheets.fill(0.);
        let mut v = 0.;
        let mut transit = 0.;
        for i in 0..cells {
            let field = (work[i + 1] - work[i]) / dx;
            // Under constant acceleration the time-averaged location is
            // (2 v_in + v_out)/(3 (v_in + v_out)) across each subinterval.
            for k in 0..8 {
                let v1 = (v * v + 2. * qm * field * dx / 8.).sqrt();
                let dt = 2. * dx / (8. * (v + v1));
                let frac = (k as f64 + (2. * v + v1) / (3. * (v + v1))) / 8.;
                sheets[i] += dt * (1. - frac);
                sheets[i + 1] += dt * frac;
                transit += dt;
                v = v1;
            }
        }
        let mut field = 0.;
        for i in 0..cells {
            field += sheets[i] / EPSILON_0;
            next[i + 1] = next[i] + field * dx;
        }
        let j = drop / next[cells];
        if !positive(&[j, transit]) {
            return Err("singular diode trajectory");
        }
        let mut residual: f64 = 0.;
        for (u, &target) in work.iter_mut().zip(&next) {
            residual = residual.max((*u - j * target).abs() / drop);
            *u = 0.5 * (*u + j * target);
        }
        if residual < 1e-10 {
            // Gather from node-centred fields. Average adjacent segment
            // fields in the interior, integrate the final half volume at exit.
            let mut electric_v_m = vec![0.; cells + 1];
            for i in 1..cells {
                electric_v_m[i] = (work[i + 1] - work[i - 1]) / (2. * dx);
            }
            electric_v_m[cells] = j * transit / EPSILON_0;
            // Half dual volumes on the two electrodes.
            sheets[0] *= 2.;
            sheets[cells] *= 2.;
            return Ok(DiodeReport {
                gap_m,
                electric_v_m,
                current_density_a_m2: j,
                potential_v: work.iter().map(|u| screen_v - u).collect(),
                charge_density_c_m3: sheets.iter().map(|t| t * j / dx).collect(),
                transit_s: transit,
                iterations,
            });
        }
    }
    Err("diode PIC did not converge")
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Grid2d {
    pub gap_m: f64,
    pub width_m: f64,
    pub nx: usize,
    pub ny: usize,
    pub screen_v: f64,
    pub accel_v: f64,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct MacroIon {
    pub particle: Particle,
    /// Number of real particles represented per metre in z.
    pub weight_per_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PicField {
    pub grid: Grid2d,
    /// Flattened [x][y], including both electrodes. Periodic in y.
    pub potential_v: Vec<f64>,
    pub charge_density_c_m3: Vec<f64>,
    pub electric_v_m: Vec<[f64; 2]>,
    pub iterations: usize,
}

impl Grid2d {
    fn weights(self, x: f64, y: f64) -> [(usize, f64); 4] {
        let u = (x / self.gap_m).clamp(0., 1.) * self.nx as f64;
        let v = y.rem_euclid(self.width_m) / self.width_m * self.ny as f64;
        let i = (u as usize).min(self.nx - 1);
        let j = v as usize % self.ny;
        let a = u - i as f64;
        let b = v.fract();
        let k = i * self.ny + j;
        let l = i * self.ny + (j + 1) % self.ny;
        [
            (k, (1. - a) * (1. - b)),
            (l, (1. - a) * b),
            (k + self.ny, a * (1. - b)),
            (l + self.ny, a * b),
        ]
    }

    /// CIC deposition followed by a five-point Dirichlet/periodic Poisson
    /// solve. Electrode nodes retain their assigned voltage.
    pub fn solve(self, ions: &[MacroIon]) -> Result<PicField, &'static str> {
        let Self {
            nx,
            ny,
            gap_m,
            width_m,
            screen_v,
            accel_v,
        } = self;
        if !(2..=512).contains(&nx)
            || !(3..=512).contains(&ny)
            || !positive(&[gap_m, width_m])
            || !screen_v.is_finite()
            || !accel_v.is_finite()
        {
            return Err("invalid 2D grid");
        }
        let dx = gap_m / nx as f64;
        let dy = width_m / ny as f64;
        let n = (nx + 1) * ny;
        let mut rho = vec![0.; n];
        for ion in ions {
            let [x, y, _] = ion.particle.position_m;
            if !(0.0..=gap_m).contains(&x)
                || !y.is_finite()
                || !positive(&[ion.weight_per_m, ion.particle.mass_kg])
                || !ion.particle.charge_c.is_finite()
                || !ion.particle.u_m_s.iter().all(|v| v.is_finite())
            {
                return Err("invalid macroparticle");
            }
            for (k, w) in self.weights(x, y) {
                let volume = dx * dy * if k / ny == 0 || k / ny == nx { 0.5 } else { 1. };
                rho[k] += w * ion.weight_per_m * ion.particle.charge_c / volume;
            }
        }
        let mut phi: Vec<_> = (0..n)
            .map(|k| screen_v + (accel_v - screen_v) * (k / ny) as f64 / nx as f64)
            .collect();
        let (ax, ay) = (dx.powi(-2), dy.powi(-2));
        let omega = 2. / (1. + (std::f64::consts::PI / nx as f64).sin());
        let neighbors = |k: usize| (k / ny * ny + (k + ny - 1) % ny, k / ny * ny + (k + 1) % ny);
        let tol = 1e-10 * (1. + (screen_v - accel_v).abs());
        for iterations in 1..=20_000 {
            let mut max_change: f64 = 0.;
            for k in ny..nx * ny {
                let (lo, hi) = neighbors(k);
                let rhs = ax * (phi[k - ny] + phi[k + ny])
                    + ay * (phi[lo] + phi[hi])
                    + rho[k] / EPSILON_0;
                let delta = omega * (rhs / (2. * (ax + ay)) - phi[k]);
                if !delta.is_finite() {
                    return Err("nonfinite potential");
                }
                phi[k] += delta;
                max_change = max_change.max(delta.abs());
            }
            if max_change < tol {
                let electric_v_m = (0..n)
                    .map(|k| {
                        let (lo, hi) = neighbors(k);
                        let ex = match k / ny {
                            0 => (phi[k] - phi[k + ny]) / dx,
                            i if i == nx => (phi[k - ny] - phi[k]) / dx,
                            _ => (phi[k - ny] - phi[k + ny]) / (2. * dx),
                        };
                        [ex, (phi[lo] - phi[hi]) / (2. * dy)]
                    })
                    .collect();
                return Ok(PicField {
                    grid: self,
                    potential_v: phi,
                    charge_density_c_m3: rho,
                    electric_v_m,
                    iterations,
                });
            }
        }
        Err("2D Poisson iteration limit")
    }

    /// Return the pre-step field. Absorb particles at either electrode.
    pub fn advance(self, ions: &mut Vec<MacroIon>, dt_s: f64) -> Result<PicField, &'static str> {
        if !positive(&[dt_s]) {
            return Err("invalid timestep");
        }
        let field = self.solve(ions)?;
        for ion in ions.iter_mut() {
            boris_push(&mut ion.particle, dt_s, false, |[x, y, _]| {
                let [ex, ey] = field.interpolate(x, y);
                ([ex, ey, 0.], [0.; 3])
            });
            ion.particle.position_m[1] = ion.particle.position_m[1].rem_euclid(self.width_m);
        }
        ions.retain(|ion| (0.0..self.gap_m).contains(&ion.particle.position_m[0]));
        Ok(field)
    }
}

impl PicField {
    pub fn interpolate(&self, x_m: f64, y_m: f64) -> [f64; 2] {
        let mut e = [0.; 2];
        for (k, w) in self.grid.weights(x_m, y_m) {
            e[0] += w * self.electric_v_m[k][0];
            e[1] += w * self.electric_v_m[k][1];
        }
        e
    }
}
