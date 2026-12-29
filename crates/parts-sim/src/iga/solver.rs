//! Small-strain isotropic elasticity. Units are mm, N and MPa.
use super::{Axis, NurbsPatch, Shape, linear::Band, quadrature::integrate};

pub type Vector = [f64; 3];
pub type Tensor = [Vector; 3];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Formulation {
    PlaneStress,
    PlaneStrain,
    Solid,
}

#[derive(Debug, Clone)]
pub struct IgaProblem {
    pub patch: NurbsPatch,
    pub formulation: Formulation,
    pub young: f64,
    pub poisson: f64,
    /// Out-of-plane thickness for 2D only.
    pub thickness: f64,
    pub order: usize,
    /// Consistent nodal forces, held fixed during shape differentiation.
    pub forces: Vec<Vector>,
    pub fixed: Vec<[bool; 3]>,
}

#[derive(Debug, Clone)]
pub struct IgaSolution {
    pub displacement: Vec<Vector>,
    pub compliance: f64,
}
#[derive(Debug, Clone)]
pub struct Stress {
    pub point: Vector,
    pub cauchy: Tensor,
    pub von_mises: f64,
}
pub(super) fn dot(a: Vector, b: Vector) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn cross(a: Vector, b: Vector) -> Vector {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(super) struct Sample {
    pub point: Vector,
    pub inverse: Tensor,
    pub det: f64,
    pub gradients: Vec<(usize, Vector)>,
}
impl Sample {
    fn new(patch: &NurbsPatch, basis: &[Shape]) -> Result<Self, String> {
        let mut tangents = [[0.; 3]; 3];
        let mut point = [0.; 3];
        for b in basis {
            let p = patch.points[b.index];
            for i in 0..3 {
                point[i] += b.value * p[i];
                for (j, t) in tangents.iter_mut().enumerate() {
                    t[i] += b.derivative[j] * p[i];
                }
            }
        }
        if patch.axes.len() == 2 {
            tangents[2] = [0., 0., 1.];
        }
        let [a, b, c] = tangents;
        let cof = [cross(b, c), cross(c, a), cross(a, b)];
        let det = dot(a, cof[0]);
        if !det.is_finite() || det.abs() <= 1e-14 * (dot(a, a) * dot(b, b) * dot(c, c)).sqrt() {
            return Err("singular NURBS geometry Jacobian".into());
        }
        let inverse = cof.map(|row| row.map(|x| x / det));
        let gradients = basis
            .iter()
            .map(|r| {
                let grad = std::array::from_fn(|i| {
                    r.derivative[0] * inverse[0][i]
                        + r.derivative[1] * inverse[1][i]
                        + r.derivative[2] * inverse[2][i]
                });
                (r.index, grad)
            })
            .collect();
        Ok(Self {
            point,
            inverse,
            det,
            gradients,
        })
    }
    pub fn displacement_gradient(&self, u: &IgaSolution) -> Tensor {
        let mut h = [[0.; 3]; 3];
        for &(i, g) in &self.gradients {
            for (row, v) in h.iter_mut().zip(u.displacement[i]) {
                for (entry, x) in row.iter_mut().zip(g) {
                    *entry += v * x;
                }
            }
        }
        h
    }
}

impl NurbsPatch {
    /// Director-based 3D continuum shell. Directors are full bottom-to-top
    /// control offsets. Linear through thickness by default, refinable in w.
    pub fn continuum_shell(&self, directors: &[Vector]) -> Self {
        assert_eq!(self.axes.len(), 2);
        assert_eq!(directors.len(), self.points.len());
        let mut axes = self.axes.clone();
        axes.push(Axis::bezier(1));
        let mut points = vec![];
        let mut weights = vec![];
        for (i, d) in directors.iter().enumerate() {
            for t in [-0.5, 0.5] {
                points.push(std::array::from_fn(|j| self.points[i][j] + t * d[j]));
                weights.push(self.weights[i]);
            }
        }
        let mut p = Self::new(axes, points, weights);
        p.trims.clone_from(&self.trims);
        p
    }
}

impl IgaProblem {
    pub fn new(patch: NurbsPatch, formulation: Formulation, young: f64, poisson: f64) -> Self {
        let n = patch.points.len();
        let order = patch.axes.iter().map(|a| a.degree + 2).max().unwrap();
        Self {
            patch,
            formulation,
            young,
            poisson,
            thickness: 1.,
            order,
            forces: vec![[0.; 3]; n],
            fixed: vec![[false; 3]; n],
        }
    }
    fn validate(&self) -> Result<(), String> {
        let n = self.patch.points.len();
        if self.patch.axes.len()
            != if self.formulation == Formulation::Solid {
                3
            } else {
                2
            }
            || self.forces.len() != n
            || self.fixed.len() != n
            || self.patch.weights.len() != n
            || !self.young.is_finite()
            || self.young <= 0.
            || !(-1.0..0.5).contains(&self.poisson)
            || self.poisson == -1.
            || !self.thickness.is_finite()
            || self.thickness <= 0.
            || !(1..=64).contains(&self.order)
            || self.patch.axes.iter().any(|a| a.degree >= self.order)
        {
            return Err("invalid patch dimension, material, load grid or integration order".into());
        }
        if self.formulation != Formulation::Solid
            && self
                .patch
                .points
                .iter()
                .any(|p| p[2] != self.patch.points[0][2])
        {
            return Err(
                "plane models require an XY patch, use a continuum shell for curved surfaces"
                    .into(),
            );
        }
        Ok(())
    }
    fn scale(&self) -> f64 {
        if self.formulation == Formulation::Solid {
            1.
        } else {
            self.thickness
        }
    }
    fn lame(&self) -> (f64, f64) {
        let nu = self.poisson;
        let mu = self.young / (2. * (1. + nu));
        let lambda = 2. * mu * nu
            / if self.formulation == Formulation::PlaneStress {
                1. - nu
            } else {
                1. - 2. * nu
            };
        (lambda, mu)
    }
    pub fn fix_boundary(&mut self, axis: usize, end: bool, component: usize) {
        for i in self.patch.boundary(axis, end) {
            self.fixed[i][component] = true;
        }
    }
    /// Consistent force integration over an isoparametric boundary. The
    /// callback receives physical position and outward unit normal.
    pub fn traction(
        &mut self,
        axis: usize,
        end: bool,
        load: impl Fn(Vector, Vector) -> Vector,
    ) -> Result<(), String> {
        self.validate()?;
        if axis >= self.patch.axes.len() || (!self.patch.trims.is_empty() && axis < 2) {
            return Err("expected untrimmed isoparametric boundary or shell cap".into());
        }
        let scale = self.scale();
        let mut result = Ok(());
        let mut forces = self.forces.clone();
        integrate(&self.patch, self.order, Some((axis, end)), |_, w, basis| {
            let q = match Sample::new(&self.patch, &basis) {
                Ok(q) => q,
                Err(e) => {
                    result = Err(e);
                    return;
                }
            };
            let g = q.inverse[axis];
            let length = dot(g, g).sqrt();
            let normal = g.map(|v| if end { v / length } else { -v / length });
            let t = load(q.point, normal);
            let area = scale * w * q.det.abs() * length;
            for b in basis {
                for (f, v) in forces[b.index].iter_mut().zip(t) {
                    *f += v * area * b.value;
                }
            }
        });
        result?;
        self.forces = forces;
        Ok(())
    }
    pub(super) fn samples(
        &self,
        mut visit: impl FnMut(Vector, f64, &Sample),
    ) -> Result<(), String> {
        self.validate()?;
        let mut orientation = 0.;
        let mut result = Ok(());
        integrate(&self.patch, self.order, None, |uv, w, basis| {
            if result.is_err() {
                return;
            }
            match Sample::new(&self.patch, &basis) {
                Ok(q) => {
                    if orientation * q.det < 0. {
                        result = Err("folded NURBS patch".into());
                        return;
                    }
                    orientation = q.det.signum();
                    visit(uv, w * q.det.abs() * self.scale(), &q);
                }
                Err(e) => result = Err(e),
            }
        });
        result
    }
    pub fn solve(&self) -> Result<IgaSolution, String> {
        self.validate()?;
        let d = self.patch.axes.len();
        let n = self.patch.points.len();
        let width = (1 + self
            .patch
            .axes
            .iter()
            .enumerate()
            .map(|(i, a)| a.degree * self.patch.stride(i))
            .sum::<usize>())
            * d;
        let mut k = Band::new(n * d, width);
        let (lambda, mu) = self.lame();
        self.samples(|_, weight, q| {
            // B_i^T D B_j = mu (gi.gj) I + lambda gi gj^T + mu gj gi^T.
            for (s, &(i, a)) in q.gradients.iter().enumerate() {
                for &(j, b) in &q.gradients[s..] {
                    let diag = mu * dot(a, b);
                    for l in 0..d {
                        for m in (if i == j { l } else { 0 })..d {
                            let v = lambda * a[l] * b[m]
                                + mu * a[m] * b[l]
                                + if l == m { diag } else { 0. };
                            k.add(i * d + l, j * d + m, v * weight);
                        }
                    }
                }
            }
        })?;
        let rhs = self
            .forces
            .iter()
            .flat_map(|f| f[..d].iter().copied())
            .collect();
        let fixed: Vec<_> = self
            .fixed
            .iter()
            .flat_map(|c| c[..d].iter().copied())
            .collect();
        let u = k.solve(rhs, &fixed)?;
        let displacement: Vec<_> = u
            .chunks_exact(d)
            .map(|v| {
                let mut r = [0.; 3];
                r[..d].copy_from_slice(v);
                r
            })
            .collect();
        let compliance = displacement
            .iter()
            .zip(&self.forces)
            .map(|(&v, &f)| dot(v, f))
            .sum();
        Ok(IgaSolution {
            displacement,
            compliance,
        })
    }
    pub(super) fn stress_tensor(&self, h: Tensor) -> Tensor {
        let (lambda, mu) = self.lame();
        let trace = h[0][0] + h[1][1] + h[2][2];
        let mut sigma: Tensor = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                mu * (h[i][j] + h[j][i]) + if i == j { lambda * trace } else { 0. }
            })
        });
        if self.formulation == Formulation::PlaneStress {
            sigma[2][2] = 0.;
        }
        sigma
    }
    fn recover(&self, u: &IgaSolution, q: &Sample) -> Stress {
        let s = self.stress_tensor(q.displacement_gradient(u));
        let [a, b, c] = [s[0][0], s[1][1], s[2][2]];
        let vm2 = 0.5 * ((a - b).powi(2) + (a - c).powi(2) + (b - c).powi(2))
            + 3. * (s[0][1].powi(2) + s[0][2].powi(2) + s[1][2].powi(2));
        Stress {
            point: q.point,
            cauchy: s,
            von_mises: vm2.sqrt(),
        }
    }
    pub fn stress(&self, u: &IgaSolution, uv: &[f64]) -> Result<Stress, String> {
        if u.displacement.len() != self.patch.points.len()
            || uv.len() != self.patch.axes.len()
            || self
                .patch
                .axes
                .iter()
                .zip(uv)
                .any(|(a, t)| !(a.knots[0]..=a.knots[a.count()]).contains(t))
            || !super::quadrature::retained(&self.patch, uv)
        {
            return Err("invalid displacement or requested point is outside the patch".into());
        }
        let q = Sample::new(&self.patch, &self.patch.basis(uv))?;
        Ok(self.recover(u, &q))
    }
    pub fn gauss_stresses(&self, u: &IgaSolution) -> Result<Vec<Stress>, String> {
        let mut out = vec![];
        if u.displacement.len() != self.patch.points.len() {
            return Err("invalid displacement count".into());
        }
        self.samples(|_, _, q| out.push(self.recover(u, q)))?;
        Ok(out)
    }
    pub fn greville_stresses(&self, u: &IgaSolution) -> Result<Vec<Stress>, String> {
        let mut out = vec![];
        for i in 0..self.patch.points.len() {
            let uv: Vec<_> = self
                .patch
                .axes
                .iter()
                .enumerate()
                .map(|(d, a)| {
                    a.greville(i / self.patch.stride(d) % a.count())
                        .clamp(a.knots[0], a.knots[a.count()])
                })
                .collect();
            if super::quadrature::retained(&self.patch, &uv) {
                out.push(self.stress(u, &uv)?);
            }
        }
        Ok(out)
    }
}

impl IgaProblem {
    /// Integrate an in-plane traction over an entire UV ring (0 = outer,
    /// 1.. = holes). Split segments at knot lines before mapping to the
    /// NURBS surface. Ring winding is inferred from signed parametric area.
    pub fn trim_traction(
        &mut self,
        ring: usize,
        load: impl Fn(Vector, Vector) -> Vector,
    ) -> Result<(), String> {
        self.validate()?;
        if self.formulation == Formulation::Solid {
            return Err("trim traction requires a plane model".into());
        }
        let vertices = self.patch.trims.get(ring).ok_or("missing trim loop")?;
        let edges = vertices.iter().zip(vertices.iter().cycle().skip(1));
        let area: f64 = edges.clone().map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum();
        if area == 0. || !area.is_finite() {
            return Err("invalid trim loop area".into());
        }
        let sign = if ring == 0 {
            area.signum()
        } else {
            -area.signum()
        };
        let mut forces = self.forces.clone();
        let rule = super::gauss_legendre(self.order);
        for (&a, &b) in edges {
            let du = b[0] - a[0];
            let dv = b[1] - a[1];
            if du == 0. && dv == 0. {
                continue;
            }
            let mut cuts = vec![0., 1.];
            for (i, axis) in self.patch.axes.iter().enumerate() {
                if a[i] < axis.knots[0] || a[i] > axis.knots[axis.count()] {
                    return Err("trim outside patch".into());
                }
                if a[i] != b[i] {
                    for t in &axis.knots {
                        let s = (t - a[i]) / (b[i] - a[i]);
                        if s > 0. && s < 1. {
                            cuts.push(s);
                        }
                    }
                }
            }
            cuts.sort_by(f64::total_cmp);
            cuts.dedup();
            for w in cuts.windows(2) {
                for &(s, weight) in &rule {
                    let t = w[0] + s * (w[1] - w[0]);
                    let basis = self.patch.basis(&[a[0] + du * t, a[1] + dv * t]);
                    let q = Sample::new(&self.patch, &basis)?;
                    // Pull back the UV normal covector and include ds/dt.
                    let g: Vector = std::array::from_fn(|i| {
                        sign * (dv * q.inverse[0][i] - du * q.inverse[1][i])
                    });
                    let norm = dot(g, g).sqrt();
                    let f = load(q.point, g.map(|x| x / norm));
                    let da = weight * (w[1] - w[0]) * q.det.abs() * norm * self.thickness;
                    for r in basis {
                        for (v, x) in forces[r.index].iter_mut().zip(f) {
                            *v += x * r.value * da;
                        }
                    }
                }
            }
        }
        self.forces = forces;
        Ok(())
    }
}
