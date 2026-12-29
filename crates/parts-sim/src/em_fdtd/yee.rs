//! SI units. E components live on edges (half index along the component),
//! H on faces (half indices along both transverse directions).
use super::{Boundary, cpml::Stretch};
use std::f64::consts::PI;
pub const C_0: f64 = 299_792_458.;
pub const MU_0: f64 = 4e-7 * PI;
pub const EPS_0: f64 = 1. / (MU_0 * C_0 * C_0);
pub const ETA_0: f64 = MU_0 * C_0;
pub type Point = [usize; 3];
pub type Vector = [f64; 3];

#[derive(Clone, Copy, Debug)]
pub enum Material {
    Pec,
    Medium { eps_r: f64, sigma_s_m: f64 },
}
impl Material {
    pub const AIR: Self = Self::Medium {
        eps_r: 1.,
        sigma_s_m: 0.,
    };
    fn coefficients(self, dt: f64) -> (f64, f64) {
        match self {
            Self::Pec => (0., 0.),
            Self::Medium { eps_r, sigma_s_m } => {
                assert!(
                    eps_r.is_finite() && eps_r >= 1. && sigma_s_m.is_finite() && sigma_s_m >= 0.
                );
                let eps = eps_r * EPS_0;
                let loss = sigma_s_m * dt * 0.5;
                ((eps - loss) / (eps + loss), dt / (eps + loss))
            }
        }
    }
}

#[derive(Clone)]
struct Update {
    decay: Vector,
    scale: Vector,
}

#[derive(Clone)]
pub struct YeeGrid {
    pub(super) cells: Point,
    pub(super) dx: Vector,
    pub(super) dt: f64,
    pub(super) stride: Point,
    pub(super) e: Vec<Vector>,
    pub(super) h: Vec<Vector>,
    coeff: Vec<Update>,
    profiles: [Vec<[Stretch; 2]>; 3],
    psi_e: Vec<[f64; 6]>,
    psi_h: Vec<[f64; 6]>,
    pub(super) inset: Point,
    pub(super) step_index: usize,
    pub(super) bridges: Vec<super::seam::Bridge>,
}

impl YeeGrid {
    /// Counts are physical cell intervals including any absorbing layers.
    pub fn new(cells: Point, dx: Vector, courant: f64, boundary: Boundary) -> Self {
        Self::with_faces(cells, dx, courant, [[boundary; 2]; 3])
    }
    /// Face pairs are ordered [low, high] along x, y, z.
    pub fn with_faces(cells: Point, dx: Vector, courant: f64, faces: [[Boundary; 2]; 3]) -> Self {
        assert!(dx.iter().all(|d| d.is_finite() && *d > 0.) && courant > 0. && courant <= 0.98);
        let dt = courant / (C_0 * dx.iter().map(|d| 1. / (d * d)).sum::<f64>().sqrt());
        let inset = std::array::from_fn(|a| {
            let depths = faces[a].map(|b| match b {
                Boundary::Pec => 0,
                Boundary::Open(p) => {
                    assert!(
                        p.layers > 0
                            && p.reflection > 0.
                            && p.reflection < 1.
                            && p.order >= 1.
                            && p.kappa_max >= 1.
                            && p.alpha_fraction >= 0.
                    );
                    p.layers
                }
            });
            assert!(cells[a] >= depths[0] + depths[1] + 2);
            depths[0].max(depths[1])
        });
        let [nx, ny, nz] = cells.map(|n| n + 1);
        let len = nx * ny * nz;
        let profiles = std::array::from_fn(|a| {
            (0..=cells[a])
                .map(|q| {
                    [0., 0.5]
                        .map(|offset| Stretch::at(q as f64 + offset, cells[a], dx[a], dt, faces[a]))
                })
                .collect()
        });
        let mut grid = Self {
            bridges: vec![],
            cells,
            dx,
            dt,
            stride: [1, nx, nx * ny],
            profiles,
            inset,
            e: vec![[0.; 3]; len],
            h: vec![[0.; 3]; len],
            psi_e: vec![[0.; 6]; len],
            psi_h: vec![[0.; 6]; len],
            coeff: vec![
                Update {
                    decay: [0.; 3],
                    scale: [0.; 3]
                };
                len
            ],
            step_index: 0,
        };
        for z in 0..nz {
            for y in 0..ny {
                for x in 0..nx {
                    for axis in 0..3 {
                        grid.set_edge([x, y, z], axis, Material::AIR);
                    }
                }
            }
        }
        grid
    }
    pub fn cells(&self) -> Point {
        self.cells
    }
    pub fn spacing_m(&self) -> Vector {
        self.dx
    }
    pub fn dt_s(&self) -> f64 {
        self.dt
    }
    pub fn time_s(&self) -> f64 {
        self.step_index as f64 * self.dt
    }
    pub(super) fn index(&self, p: Point) -> usize {
        assert!(p[0] <= self.cells[0] && p[1] <= self.cells[1] && p[2] <= self.cells[2]);
        p[0] + p[1] * self.stride[1] + p[2] * self.stride[2]
    }
    pub fn electric(&self, p: Point) -> Vector {
        self.e[self.index(p)]
    }
    pub fn magnetic(&self, p: Point) -> Vector {
        self.h[self.index(p)]
    }
    pub fn is_pec(&self, p: Point, axis: usize) -> bool {
        self.coeff[self.index(p)].scale[axis] == 0.
    }
    /// Assign a material to one edge. Outer tangential E is always zero,
    /// including the PEC backing plane behind an open face.
    pub fn set_edge(&mut self, p: Point, axis: usize, material: Material) {
        let i = self.index(p);
        if p[axis] == self.cells[axis]
            || (0..3).any(|a| a != axis && (p[a] == 0 || p[a] == self.cells[a]))
        {
            return;
        }
        let (decay, scale) = material.coefficients(self.dt);
        self.coeff[i].decay[axis] = decay;
        self.coeff[i].scale[axis] = scale;
        if scale == 0. {
            self.e[i][axis] = 0.;
        }
    }
    /// Apply impressed J (A/m²) at n+1/2 immediately after step().
    pub fn inject_current(&mut self, p: Point, axis: usize, j: f64) {
        let i = self.index(p);
        self.e[i][axis] -= self.coeff[i].scale[axis] * j;
    }
    /// Implicit Norton equivalent of a resistive voltage source across one edge.
    /// Returns time-centred terminal voltage and current delivered to the grid.
    pub fn step_gap(&mut self, p: Point, axis: usize, volts: f64, ohms: f64) -> (f64, f64) {
        let i = self.index(p);
        let old = self.e[i][axis];
        let length = self.dx[axis];
        let area = self.dx[(axis + 1) % 3] * self.dx[(axis + 2) % 3];
        let beta = self.coeff[i].scale[axis] / area;
        assert!(ohms > 0. && beta > 0.);
        self.step();
        let e = &mut self.e[i][axis];
        let current = (volts - 0.5 * length * (old + *e)) / (ohms + 0.5 * length * beta);
        *e += beta * current;
        (0.5 * length * (old + *e), current)
    }

    pub fn step(&mut self) {
        for b in &mut self.bridges {
            b.old = self.e[b.index][b.axis];
        }
        let [nx, ny, nz] = self.cells;
        let [_, sy, sz] = self.stride;
        let [xs, ys, zs] = &self.profiles;
        let scale = self.dt / MU_0;
        for (z, &[_, dz]) in zs[..nz].iter().enumerate() {
            for (y, &[_, dy]) in ys[..ny].iter().enumerate() {
                let row = z * sz + y * sy;
                for (x, &[_, dx]) in xs[..nx].iter().enumerate() {
                    let i = row + x;
                    let curl = curl(
                        self.e[i],
                        self.e[i + 1],
                        self.e[i + sy],
                        self.e[i + sz],
                        dx,
                        dy,
                        dz,
                        &mut self.psi_h[i],
                    );
                    let h = &mut self.h[i];
                    h[0] -= scale * curl[0];
                    h[1] -= scale * curl[1];
                    h[2] -= scale * curl[2];
                }
            }
        }
        for (z, &[dz, _]) in zs.iter().enumerate() {
            for (y, &[dy, _]) in ys.iter().enumerate() {
                let row = z * sz + y * sy;
                for (x, &[dx, _]) in xs.iter().enumerate() {
                    let i = row + x;
                    // Reversing the difference reverses the sign of both
                    // curl and psi. Invalid wall components have zero scale.
                    let c = curl(
                        self.h[i],
                        self.h[i.saturating_sub(1)],
                        self.h[i.saturating_sub(sy)],
                        self.h[i.saturating_sub(sz)],
                        dx,
                        dy,
                        dz,
                        &mut self.psi_e[i],
                    );
                    let u = &self.coeff[i];
                    let e = &mut self.e[i];
                    e[0] = u.decay[0] * e[0] - u.scale[0] * c[0];
                    e[1] = u.decay[1] * e[1] - u.scale[1] * c[1];
                    e[2] = u.decay[2] * e[2] - u.scale[2] * c[2];
                }
            }
        }
        for b in &mut self.bridges {
            b.advance(
                &mut self.e[b.index][b.axis],
                self.coeff[b.index].scale[b.axis],
                self.dt,
            );
        }
        self.step_index += 1;
    }
    /// Discrete vacuum field energy (E at n and H at n-1/2).
    pub fn vacuum_energy_j(&self) -> f64 {
        let mut total = 0.;
        for (e, h) in self.e.iter().zip(&self.h) {
            for a in 0..3 {
                total += EPS_0 * e[a] * e[a] + MU_0 * h[a] * h[a];
            }
        }
        0.5 * total * self.dx.iter().product::<f64>()
    }
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn curl(
    v: Vector,
    x: Vector,
    y: Vector,
    z: Vector,
    dx: Stretch,
    dy: Stretch,
    dz: Stretch,
    psi: &mut [f64; 6],
) -> Vector {
    [
        dy.diff(y[2] - v[2], &mut psi[0]) - dz.diff(z[1] - v[1], &mut psi[1]),
        dz.diff(z[0] - v[0], &mut psi[2]) - dx.diff(x[2] - v[2], &mut psi[3]),
        dx.diff(x[1] - v[1], &mut psi[4]) - dy.diff(y[0] - v[0], &mut psi[5]),
    ]
}
