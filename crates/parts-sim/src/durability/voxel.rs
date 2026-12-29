//! Cell-centred Fick diffusion in the union of printed solids. All voids,
//! including internal cavities, are treated as exposed to ambient humidity.
use super::moisture::tridiagonal;
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MoistureField {
    pub shape: [usize; 3],
    pub origin_mm: [f64; 3],
    pub cell_mm: [f64; 3],
    /// x fastest, None in void. Values are fractions of equilibrium uptake.
    pub uptake_01: Vec<Option<f64>>,
    pub mean_uptake_01: f64,
}

impl MoistureField {
    /// Nearest occupied cell in a 3x3x3 neighbourhood of a surface vertex.
    pub fn sample(&self, pos: [f32; 3]) -> Option<f64> {
        let coords: [f64; 3] =
            std::array::from_fn(|i| (f64::from(pos[i]) - self.origin_mm[i]) / self.cell_mm[i]);
        if coords
            .iter()
            .zip(self.shape)
            .any(|(&c, n)| !c.is_finite() || c < -1. || c > n as f64 + 1.)
        {
            return None;
        }
        let [nx, ny, nz] = self.shape;
        let [x, y, z] = coords.map(|v| v.floor() as isize);
        let mut nearest = None;
        let mut best = f64::INFINITY;
        for k in (z - 1).max(0)..=(z + 1).min(nz as isize - 1) {
            for j in (y - 1).max(0)..=(y + 1).min(ny as isize - 1) {
                for i in (x - 1).max(0)..=(x + 1).min(nx as isize - 1) {
                    let idx = (k as usize * ny + j as usize) * nx + i as usize;
                    if let Some(value) = self.uptake_01[idx] {
                        let dist = [i, j, k]
                            .into_iter()
                            .zip(coords)
                            .zip(self.cell_mm)
                            .map(|((u, v), h)| ((u as f64 + 0.5 - v) * h).powi(2))
                            .sum::<f64>();
                        if dist < best {
                            best = dist;
                            nearest = Some(value);
                        }
                    }
                }
            }
        }
        nearest
    }
}

// Consecutive occupied lines terminate even at internal holes.
fn runs(shape: [usize; 3], active: &[bool], axis: usize, stride: usize) -> Vec<(usize, usize)> {
    let mut lines = Vec::new();
    for (i, &solid) in active.iter().enumerate() {
        let pos = i / stride % shape[axis];
        if !solid || (pos > 0 && active[i - stride]) {
            continue;
        }
        let mut n = 1;
        while pos + n < shape[axis] && active[i + n * stride] {
            n += 1;
        }
        lines.push((i, n));
    }
    lines
}

/// Locally one-dimensional backward Euler splitting. Each directional
/// implicit solve is positivity-preserving for arbitrarily large time steps.
/// Integrate in D*t (mm²), growing steps as the sharp initial fronts smooth.
fn diffuse(
    shape: [usize; 3],
    cell: [f64; 3],
    active: &[bool],
    duration: f64,
) -> Result<Vec<f64>, &'static str> {
    let mut deficit = vec![1.; active.len()];
    let strides = [1, shape[0], shape[0] * shape[1]];
    let lines: [Vec<_>; 3] = std::array::from_fn(|i| runs(shape, active, i, strides[i]));
    let mut rhs = vec![0.; *shape.iter().max().unwrap()];
    let mut upper = rhs.clone();
    let mut dt = 0.05 * cell.into_iter().fold(f64::INFINITY, f64::min).powi(2);
    let mut t = 0.;
    for _ in 0..2048 {
        if t >= duration {
            return Ok(deficit);
        }
        dt = dt.min(duration - t);
        for axis in 0..3 {
            let r = dt / cell[axis].powi(2);
            let stride = strides[axis];
            for &(start, n) in &lines[axis] {
                for (j, v) in rhs[..n].iter_mut().enumerate() {
                    *v = deficit[start + j * stride];
                }
                tridiagonal(&mut rhs[..n], &mut upper, r);
                for (j, &v) in rhs[..n].iter().enumerate() {
                    deficit[start + j * stride] = v;
                }
            }
        }
        t += dt;
        dt *= 1.04;
    }
    Err("Voxel time stepping failed to converge")
}

pub fn solve_mesh_moisture(
    mesh: &SceneMesh,
    d_m2_s: f64,
    time_s: f64,
    voxels_longest: usize,
) -> Result<MoistureField, &'static str> {
    if !(3..=64).contains(&voxels_longest)
        || !d_m2_s.is_finite()
        || d_m2_s < 0.
        || !time_s.is_finite()
        || time_s < 0.
        || !(d_m2_s * time_s * 1e6).is_finite()
    {
        return Err("Invalid mesh diffusion inputs");
    }
    if !mesh.indices.len().is_multiple_of(3)
        || mesh
            .indices
            .iter()
            .any(|&i| i as usize >= mesh.vertices.len())
        || mesh
            .vertices
            .iter()
            .any(|v| !v.pos.into_iter().all(f32::is_finite))
    {
        return Err("Invalid triangle mesh");
    }
    let bodies = if mesh.parts.is_empty() {
        vec![MeshBvh::from_scene(mesh)]
    } else {
        mesh.parts
            .iter()
            .filter(|p| matches!(p.kind, PartKind::Printed))
            .map(|p| MeshBvh::from_part(mesh, p.part_id))
            .collect()
    };
    let mut bounds = Aabb::EMPTY;
    for body in &bodies {
        if body.is_empty() {
            return Err("Empty diffusion mesh");
        }
        bounds.include_aabb(body.bounds());
    }
    let size = bounds.size();
    let extent = [size.x, size.y, size.z].map(f64::from);
    if !bounds.is_valid() || !extent.into_iter().all(super::positive) {
        return Err("No solid diffusion volume");
    }
    let origin_mm = [bounds.min.x, bounds.min.y, bounds.min.z].map(f64::from);
    let pitch = extent.into_iter().fold(0., f64::max) / voxels_longest as f64;
    let shape = extent.map(|v| ((v / pitch).round() as usize).max(3));
    let cell_mm = std::array::from_fn(|i| extent[i] / shape[i] as f64);
    let [nx, ny, nz] = shape;
    let active: Vec<_> = (0..nx * ny * nz)
        .map(|idx| {
            let ijk = [idx % nx, idx / nx % ny, idx / (nx * ny)];
            let center = Vec3::from_array(std::array::from_fn(|i| {
                (origin_mm[i] + (ijk[i] as f64 + 0.5) * cell_mm[i]) as f32
            }));
            bodies.iter().any(|b| b.point_inside(center))
        })
        .collect();
    let count = active.iter().filter(|&&b| b).count();
    if count == 0 {
        return Err("No solid cells at requested resolution");
    }
    let deficit = diffuse(shape, cell_mm, &active, d_m2_s * time_s * 1e6)?;
    let uptake_01: Vec<_> = active
        .into_iter()
        .zip(deficit)
        .map(|(solid, v)| solid.then_some((1. - v).clamp(0., 1.)))
        .collect();
    let mean_uptake_01 = uptake_01.iter().flatten().sum::<f64>() / count as f64;
    if !mean_uptake_01.is_finite() {
        return Err("Non-finite mesh uptake");
    }
    Ok(MoistureField {
        shape,
        origin_mm,
        cell_mm,
        uptake_01,
        mean_uptake_01,
    })
}
