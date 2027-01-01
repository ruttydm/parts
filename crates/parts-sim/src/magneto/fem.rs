//! First-order triangular finite elements. All lengths in metres.
use super::{MagneticMaterial, SATURATION};
use crate::solve_jacobi_pcg;
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MagneticTriangle {
    pub nodes: [usize; 3],
    pub material: MagneticMaterial,
    pub current_density_a_m2: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MagneticMesh {
    /// (x,y) for A_z, or (r,z) for axisymmetric A_φ.
    pub points_m: Vec<[f64; 2]>,
    /// One label per point. 0 fixes A=0. Equal positive labels tie
    /// equipotential nodes together. Use consecutive labels starting at 1.
    pub dofs: Vec<usize>,
    pub triangles: Vec<MagneticTriangle>,
    /// Optional concentrated weak loads (A planar, A·m axisymmetric).
    pub loads: Vec<(usize, f64)>,
    pub axisymmetric: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MagneticSolution {
    pub potential_tm: Vec<f64>,
    /// Element-centroid (Bx,By) or (Br,Bz) in triangle order.
    pub flux_t: Vec<[f64; 2]>,
    pub peak_b_t: f64,
    pub iterations: usize,
    pub relative_residual: f64,
    pub diagnostics: Vec<String>,
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

struct Element {
    dof: [usize; 3],
    curl: [[f64; 2]; 3],
    weight: f64,
    material: MagneticMaterial,
}

impl Element {
    fn flux(&self, a: &[f64]) -> [f64; 2] {
        let mut b = [0.; 2];
        for (i, c) in self.dof.into_iter().zip(self.curl) {
            b[0] += a[i] * c[0];
            b[1] += a[i] * c[1];
        }
        b
    }
}

impl MagneticMesh {
    fn assemble(&self) -> Result<(Vec<Element>, Vec<f64>), &'static str> {
        let n = self.dofs.iter().copied().max().unwrap_or(0);
        if self.points_m.len() != self.dofs.len()
            || n == 0
            || n >= self.dofs.len()
            || self.points_m.iter().zip(&self.dofs).any(|(&[r, z], &i)| {
                !r.is_finite()
                    || !z.is_finite()
                    || (self.axisymmetric && (r < 0. || (r == 0. && i != 0)))
            })
        {
            return Err("invalid coordinates or potential labels");
        }
        let mut rhs = vec![0.; n + 1];
        for &(node, value) in &self.loads {
            rhs[*self.dofs.get(node).ok_or("invalid load node")?] += value;
        }
        let mut elements = Vec::with_capacity(self.triangles.len());
        let mut links = vec![vec![]; n + 1];
        for t in &self.triangles {
            if t.nodes.iter().any(|&i| i >= self.points_m.len()) {
                return Err("invalid triangle node");
            }
            let p = t.nodes.map(|i| self.points_m[i]);
            let dof = t.nodes.map(|i| self.dofs[i]);
            let [[x, y], [u, v], [s, w]] = p;
            let det = (u - x) * (w - y) - (s - x) * (v - y);
            if !det.is_finite() || det == 0. || !t.current_density_a_m2.is_finite() {
                return Err("degenerate triangle or invalid excitation");
            }
            let r = (x + u + s) / 3.;
            let weight = 0.5 * det.abs() * if self.axisymmetric { TAU * r } else { 1. };
            let curl = [0, 1, 2].map(|i| {
                let j = (i + 1) % 3;
                let k = (i + 2) % 3;
                let dx = (p[j][1] - p[k][1]) / det;
                let dy = (p[k][0] - p[j][0]) / det;
                links[dof[i]].push(dof[j]);
                // Integrate J N_i exactly, including the radial measure.
                let load_weight = if self.axisymmetric {
                    weight * (3. * r + p[i][0]) / (12. * r)
                } else {
                    weight / 3.
                };
                rhs[dof[i]] += load_weight * t.current_density_a_m2;
                if self.axisymmetric {
                    [-dy, dx + 1. / (3. * r)]
                } else {
                    [dy, -dx]
                }
            });
            elements.push(Element {
                dof,
                curl,
                weight,
                material: t.material,
            });
        }
        let mut visited = vec![false; n + 1];
        let mut stack = vec![0];
        while let Some(i) = stack.pop() {
            if !visited[i] {
                visited[i] = true;
                stack.extend(&links[i]);
            }
        }
        if visited.contains(&false) || rhs.iter().any(|f| !f.is_finite()) {
            return Err("ungrounded component, unused label or invalid load");
        }
        rhs[0] = 0.;
        Ok((elements, rhs))
    }
}

type Tangent = [[f64; 3]; 3];

/// Assemble the negative weak residual and optionally the consistent
/// element Jacobians Kij = ∫ curl Ni · (ν I + 2ν' B⊗B) curl Nj dV.
fn residual(
    elements: &[Element],
    a: &[f64],
    rhs: &[f64],
    mut tangent: Option<&mut [Tangent]>,
) -> Vec<f64> {
    let mut res = rhs.to_vec();
    for (idx, e) in elements.iter().enumerate() {
        let b = e.flux(a);
        let (nu, dnu) = e.material.reluctivity(dot(b, b));
        let proj = e.curl.map(|c| dot(c, b));
        for (i, &row) in e.dof.iter().enumerate() {
            res[row] -= e.weight * nu * proj[i];
            if let Some(k) = &mut tangent {
                k[idx][i] = [0, 1, 2].map(|j| {
                    e.weight * (nu * dot(e.curl[i], e.curl[j]) + 2. * dnu * proj[i] * proj[j])
                });
            }
        }
    }
    res[0] = 0.;
    res
}

fn norm(x: &[f64]) -> f64 {
    x.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// Damped Newton with a Jacobi-PCG inner solve. The convergence measure
/// is the Euclidean norm of the free residual divided by the load norm.
pub fn solve_magnetostatic(mesh: &MagneticMesh) -> Result<MagneticSolution, &'static str> {
    let (elements, rhs) = mesh.assemble()?;
    let scale = norm(&rhs).max(f64::MIN_POSITIVE);
    let mut a = vec![0.; rhs.len()];
    let mut tangent = vec![[[0.; 3]; 3]; elements.len()];
    for iterations in 0..=80 {
        let res = residual(&elements, &a, &rhs, Some(&mut tangent));
        let relative_residual = norm(&res) / scale;
        if relative_residual < 1e-8 {
            let flux_t: Vec<_> = elements.iter().map(|e| e.flux(&a)).collect();
            let peak_b_t = flux_t.iter().map(|&b| dot(b, b).sqrt()).fold(0., f64::max);
            let saturated = elements.iter().zip(&flux_t).any(|(e, &b)| {
                e.material
                    .properties()
                    .0
                    .is_some_and(|bs| dot(b, b).sqrt() > 0.9 * bs)
            });
            return Ok(MagneticSolution {
                potential_tm: mesh.dofs.iter().map(|&i| a[i]).collect(),
                flux_t,
                peak_b_t,
                iterations,
                relative_residual,
                diagnostics: if saturated {
                    vec![SATURATION.into()]
                } else {
                    vec![]
                },
            });
        }
        let mut diag = vec![0.; a.len()];
        for (e, k) in elements.iter().zip(&tangent) {
            for (row, &i) in e.dof.iter().enumerate() {
                for (col, &j) in e.dof.iter().enumerate() {
                    if i == j {
                        diag[i] += k[row][col];
                    }
                }
            }
        }
        let apply = |x: &[f64], y: &mut [f64]| {
            y.fill(0.);
            for (e, k) in elements.iter().zip(&tangent) {
                for (&i, row) in e.dof.iter().zip(k) {
                    for (&j, &value) in e.dof.iter().zip(row) {
                        y[i] += value * x[j];
                    }
                }
            }
            y[0] = x[0];
        };
        let (step, error, _) = solve_jacobi_pcg(a.len(), &diag, &res, apply, 1e-10, 4 * a.len());
        if !error.is_finite() || error > 1e-4 {
            return Err("magnetic tangent solve failed");
        }
        let mut damping = 1.;
        loop {
            let candidate: Vec<_> = a.iter().zip(&step).map(|(x, d)| x + damping * d).collect();
            if norm(&residual(&elements, &candidate, &rhs, None)) / scale < relative_residual {
                a = candidate;
                break;
            }
            damping *= 0.5;
            if damping < 1e-10 {
                return Err("magnetic line search stalled");
            }
        }
    }
    Err("magnetic Newton iteration limit")
}

/// Split annular C-core with a radial wedge gap. Inner and outer boundaries
/// confine flux (no leakage or fringing), with a linked current through the
/// window. The first 2*layers triangles span the air gap.
pub fn c_core_mesh(
    material: MagneticMaterial,
    radius_m: f64,
    width_m: f64,
    gap_m: f64,
    ampere_turns: f64,
    sectors: usize,
    layers: usize,
) -> Result<MagneticMesh, &'static str> {
    let gap = gap_m / radius_m;
    if !(width_m > 0.
        && width_m < 2. * radius_m
        && gap > 0.
        && gap < 3.
        && sectors >= 4
        && layers >= 1)
    {
        return Err("invalid C-core geometry");
    }
    let mut mesh = MagneticMesh {
        points_m: vec![],
        dofs: vec![],
        triangles: vec![],
        loads: vec![(0, ampere_turns)],
        axisymmetric: false,
    };
    for i in 0..=sectors {
        let angle = if i == 0 {
            0.
        } else {
            gap + (TAU - gap) * (i - 1) as f64 / sectors as f64
        };
        let (sin, cos) = angle.sin_cos();
        for j in 0..=layers {
            let r = radius_m + width_m * (j as f64 / layers as f64 - 0.5);
            mesh.points_m.push([r * cos, r * sin]);
            mesh.dofs.push(if j == 0 {
                1
            } else if j == layers {
                0
            } else {
                1 + i * (layers - 1) + j
            });
            if j < layers {
                let a = i * (layers + 1) + j;
                let b = ((i + 1) % (sectors + 1)) * (layers + 1) + j;
                for nodes in [[a, a + 1, b + 1], [a, b + 1, b]] {
                    mesh.triangles.push(MagneticTriangle {
                        nodes,
                        material: if i == 0 {
                            MagneticMaterial::Air
                        } else {
                            material
                        },
                        current_density_a_m2: 0.,
                    });
                }
            }
        }
    }
    Ok(mesh)
}
