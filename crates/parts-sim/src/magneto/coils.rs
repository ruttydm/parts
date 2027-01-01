//! Filament fields and thin-wall winding loads.
use super::MU_0;
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

fn minus(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Lorentz body force in N/m³. Right handed Cartesian SI coordinates.
pub fn lorentz_force_density(j_a_m2: [f64; 3], b_t: [f64; 3]) -> [f64; 3] {
    cross(j_a_m2, b_t)
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let [x, y, z] = a;
    let [u, v, w] = b;
    [y * w - z * v, z * u - x * w, x * v - y * u]
}

pub fn magnetic_pressure_pa(b_t: f64) -> f64 {
    b_t * b_t / (2. * MU_0)
}

pub fn hoop_stress_pa(b_t: f64, radius_m: f64, thickness_m: f64) -> f64 {
    magnetic_pressure_pa(b_t) * radius_m / thickness_m
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Coil {
    /// Ordered vertices, last segment closes automatically.
    pub points_m: Vec<[f64; 3]>,
    pub ampere_turns: f64,
}

impl Coil {
    /// Segment resultants NI Δℓ × B, using a mean external field per
    /// segment. For a winding's own field use the mean of the fields on
    /// the two sides of the current sheet, excluding the filament singularity.
    pub fn segment_forces_n(&self, fields_t: &[[f64; 3]]) -> Result<Vec<[f64; 3]>, &'static str> {
        let n = self.points_m.len();
        if n < 3 || fields_t.len() != n {
            return Err("supply one field per segment of a closed coil");
        }
        let mut forces = Vec::with_capacity(n);
        for (i, &b) in fields_t.iter().enumerate() {
            let dl = minus(self.points_m[(i + 1) % n], self.points_m[i]);
            let force = cross(dl, b).map(|v| v * self.ampere_turns);
            if dot(dl, dl) == 0. || !force.iter().all(|v| v.is_finite()) {
                return Err("invalid segment geometry, excitation or field");
            }
            forces.push(force);
        }
        Ok(forces)
    }

    /// Circular winding normal to +Z.
    pub fn circle(radius_m: f64, z_m: f64, ampere_turns: f64, segments: usize) -> Self {
        let points_m = (0..segments)
            .map(|i| {
                let (s, c) = (TAU * i as f64 / segments as f64).sin_cos();
                [radius_m * c, radius_m * s, z_m]
            })
            .collect();
        Self {
            points_m,
            ampere_turns,
        }
    }

    pub fn helmholtz(radius_m: f64, ampere_turns: f64, segments: usize) -> [Self; 2] {
        [-0.5, 0.5].map(|z| Self::circle(radius_m, z * radius_m, ampere_turns, segments))
    }

    /// Toroidal field windings around Z. For a circular section set
    /// half_width = half_height and d_shape = false. The D option clips
    /// the inboard arc into a straight leg, preserving the radial envelope.
    pub fn toroidal(
        major_m: f64,
        half_width_m: f64,
        half_height_m: f64,
        count: usize,
        ampere_turns: f64,
        segments: usize,
        d_shape: bool,
    ) -> Vec<Self> {
        (0..count)
            .map(|k| {
                let (sp, cp) = (TAU * k as f64 / count as f64).sin_cos();
                let points_m = (0..segments)
                    .map(|i| {
                        let (s, c) = (TAU * i as f64 / segments as f64).sin_cos();
                        let radial = if d_shape {
                            (1.25 * c - 0.25).max(-1.)
                        } else {
                            c
                        };
                        let r = major_m + half_width_m * radial;
                        [r * cp, r * sp, -half_height_m * s]
                    })
                    .collect();
                Self {
                    points_m,
                    ampere_turns,
                }
            })
            .collect()
    }
}

/// Analytic Biot–Savart integral along each finite straight segment.
/// Observation on a filament is singular. Current is uniform along the
/// path, and the surrounding medium is vacuum.
pub fn biot_savart_t(coils: &[Coil], point_m: [f64; 3]) -> Result<[f64; 3], &'static str> {
    let mut field = [0.; 3];
    for coil in coils {
        let path = &coil.points_m;
        if path.len() < 3 {
            return Err("a coil needs at least three vertices");
        }
        for (i, &start) in path.iter().enumerate() {
            let end = path[(i + 1) % path.len()];
            let dl = minus(end, start);
            let length = dot(dl, dl).sqrt();
            if length == 0. {
                return Err("zero length coil segment");
            }
            let u = dl.map(|x| x / length);
            let a = minus(point_m, start);
            let b = minus(point_m, end);
            let normal = cross(u, a);
            let rho2 = dot(normal, normal);
            let z = dot(u, a);
            if rho2 <= (length * 1e-13).powi(2) {
                if z >= 0. && z <= length {
                    return Err("field undefined on filament");
                }
                continue;
            }
            let integral = (z / dot(a, a).sqrt() - dot(u, b) / dot(b, b).sqrt()) / rho2;
            let coefficient = MU_0 * coil.ampere_turns / (2. * TAU) * integral;
            for (f, n) in field.iter_mut().zip(normal) {
                *f += n * coefficient;
            }
        }
    }
    if !field.iter().all(|v| v.is_finite()) {
        return Err("invalid coil geometry or field point");
    }
    Ok(field)
}
