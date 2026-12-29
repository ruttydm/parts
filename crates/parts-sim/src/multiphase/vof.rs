//! Algebraic VOF on a square-cell grid and a cross-section averaged tube.
//! SI units. The resolved interface and tube approximation are separate models.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone)]
pub struct VofGrid {
    nx: usize,
    ny: usize,
    dx: f64,
    alpha: Vec<f64>,
}

impl VofGrid {
    pub fn new(nx: usize, ny: usize, dx_m: f64, alpha: Vec<f64>) -> Result<Self, &'static str> {
        if nx < 3
            || ny < 3
            || nx.checked_mul(ny) != Some(alpha.len())
            || !dx_m.is_finite()
            || dx_m <= 0.
            || alpha.iter().any(|a| !(0.0..=1.).contains(a))
        {
            return Err("invalid VOF dimensions or volume fractions");
        }
        Ok(Self {
            nx,
            ny,
            dx: dx_m,
            alpha,
        })
    }
    pub fn fractions(&self) -> &[f64] {
        &self.alpha
    }
    fn neighbors(&self, i: usize) -> [usize; 4] {
        let x = i % self.nx;
        let y = i / self.nx;
        [
            i - x + (x + self.nx - 1) % self.nx,
            i - x + (x + 1) % self.nx,
            x + ((y + self.ny - 1) % self.ny) * self.nx,
            x + ((y + 1) % self.ny) * self.nx,
        ]
    }
    /// Unsplit donor-cell fluxes for uniform incompressible flow, periodic
    /// boundaries. The CFL condition makes the update a convex combination.
    pub fn advect(&mut self, velocity_m_s: [f64; 2], dt_s: f64) -> Result<(), &'static str> {
        let [cx, cy] = velocity_m_s.map(|v| v * dt_s / self.dx);
        let cfl = cx.abs() + cy.abs();
        if !cfl.is_finite() || cfl > 1. || dt_s < 0. {
            return Err("invalid VOF time step or CFL > 1");
        }
        self.alpha = self
            .alpha
            .iter()
            .enumerate()
            .map(|(i, &a)| {
                let [l, r, b, t] = self.neighbors(i);
                ((1. - cfl) * a
                    + cx.abs() * self.alpha[if cx >= 0. { l } else { r }]
                    + cy.abs() * self.alpha[if cy >= 0. { b } else { t }])
                .clamp(0., 1.)
            })
            .collect();
        Ok(())
    }

    /// Brackbill force density in N/m³. An optional angle through liquid
    /// imposes a wall normal at both x faces. The y axis remains periodic.
    pub fn csf(
        &self,
        gamma_n_m: f64,
        angle_deg: Option<f64>,
    ) -> Result<Vec<CsfCell>, &'static str> {
        if !gamma_n_m.is_finite()
            || gamma_n_m < 0.
            || angle_deg.is_some_and(|x| !(0.0..=180.).contains(&x))
        {
            return Err("invalid surface tension or angle");
        }
        let mut grad = Vec::with_capacity(self.alpha.len());
        let mut normals = Vec::with_capacity(self.alpha.len());
        for i in 0..self.alpha.len() {
            let [l, r, b, t] = self.neighbors(i);
            let x = i % self.nx;
            let left = x == 0 && angle_deg.is_some();
            let right = x == self.nx - 1 && angle_deg.is_some();
            // Isotropic nine-point gradient reduces the orientation bias of
            // curvature evaluated from a thin diffuse interface.
            let a = &self.alpha;
            let (gx, gy) = if left || right {
                (
                    (a[if right { i } else { r }] - a[if left { i } else { l }]) / self.dx,
                    (a[t] - a[b]) / (2. * self.dx),
                )
            } else {
                let [bl, br, _, _] = self.neighbors(b);
                let [tl, tr, _, _] = self.neighbors(t);
                let scale = 12. * self.dx;
                (
                    (4. * (a[r] - a[l]) + (a[tr] - a[tl]) + (a[br] - a[bl])) / scale,
                    (4. * (a[t] - a[b]) + (a[tr] - a[br]) + (a[tl] - a[bl])) / scale,
                )
            };
            let mag = gx.hypot(gy);
            let mut n = [0., 0.];
            if mag > 1e-12 / self.dx {
                n = [gx / mag, gy / mag];
                if let Some(angle) = angle_deg
                    && (left || right)
                {
                    let (sin, cos) = angle.to_radians().sin_cos();
                    n = [if left { -cos } else { cos }, sin.copysign(gy)];
                }
            }
            grad.push([gx, gy]);
            normals.push(n);
        }
        Ok(grad
            .iter()
            .enumerate()
            .map(|(i, g)| {
                let [l, r, b, t] = self.neighbors(i);
                let dx = if angle_deg.is_some() && i % self.nx == 0 {
                    (normals[r][0] - normals[i][0]) / self.dx
                } else if angle_deg.is_some() && i % self.nx == self.nx - 1 {
                    (normals[i][0] - normals[l][0]) / self.dx
                } else {
                    (normals[r][0] - normals[l][0]) / (2. * self.dx)
                };
                let kappa = -dx - (normals[t][1] - normals[b][1]) / (2. * self.dx);
                CsfCell {
                    normal: normals[i],
                    curvature_m_inv: kappa,
                    force_n_m3: g.map(|v| gamma_n_m * kappa * v),
                }
            })
            .collect())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CsfCell {
    pub normal: [f64; 2],
    pub curvature_m_inv: f64,
    pub force_n_m3: [f64; 2],
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct CapillarySpec {
    pub radius_m: f64,
    pub contact_angle_deg: f64,
    pub gamma_n_m: f64,
    pub rho_kg_m3: f64,
    pub viscosity_pa_s: f64,
    pub gravity_m_s2: f64,
    /// Length below the reservoir surface, also the initial wetted length.
    pub immersed_m: f64,
    pub above_surface_m: f64,
    pub cells: usize,
}
impl Default for CapillarySpec {
    fn default() -> Self {
        Self {
            radius_m: 0.0005,
            contact_angle_deg: 30.,
            gamma_n_m: 0.072,
            rho_kg_m3: 1000.,
            viscosity_pa_s: 0.001,
            gravity_m_s2: 9.81,
            immersed_m: 0.05,
            above_surface_m: 0.05,
            cells: 256,
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CapillaryReport {
    pub height_m: f64,
    pub fractions: Vec<f64>,
    pub reached_end: bool,
}

/// Overdamped Lucas–Washburn filling with gravity. A single plug front is
/// remapped by liquid volume onto axial cells. Integrate the gravity term
/// implicitly and lag viscous resistance by one step. No inertial overshoot.
pub fn fill_capillary(
    s: &CapillarySpec,
    dt_s: f64,
    steps: usize,
) -> Result<CapillaryReport, &'static str> {
    if [
        s.radius_m,
        s.rho_kg_m3,
        s.gamma_n_m,
        s.viscosity_pa_s,
        s.immersed_m,
        s.above_surface_m,
        dt_s,
    ]
    .iter()
    .any(|x| !x.is_finite() || *x <= 0.)
        || !(0.0..=180.).contains(&s.contact_angle_deg)
        || s.gravity_m_s2 < 0.
        || !s.gravity_m_s2.is_finite()
        || s.cells == 0
    {
        return Err("invalid tube or fluid properties");
    }
    let head = 2. * s.gamma_n_m * s.contact_angle_deg.to_radians().cos() / s.radius_m;
    let length = s.immersed_m + s.above_surface_m;
    let dz = length / s.cells as f64;
    let mut fractions = vec![0.; s.cells];
    let remap = |a: &mut [f64], wet: f64| {
        for (i, v) in a.iter_mut().enumerate() {
            *v = (wet / dz - i as f64).clamp(0., 1.);
        }
    };
    remap(&mut fractions, s.immersed_m);
    let mut reached_end = false;
    for _ in 0..steps {
        let wet = dz * fractions.iter().sum::<f64>();
        let resistance = 8. * s.viscosity_pa_s * wet / s.radius_m.powi(2);
        let weight = s.rho_kg_m3 * s.gravity_m_s2;
        let shift = dt_s * (head - weight * (wet - s.immersed_m)) / (resistance + dt_s * weight);
        let new_wet = wet + shift;
        if !new_wet.is_finite() {
            return Err("non-finite capillary front");
        }
        remap(&mut fractions, new_wet);
        reached_end = new_wet <= 0. || new_wet >= length;
        if reached_end || shift.abs() < 1e-14 * length {
            break;
        }
    }
    Ok(CapillaryReport {
        height_m: dz * fractions.iter().sum::<f64>() - s.immersed_m,
        fractions,
        reached_end,
    })
}
