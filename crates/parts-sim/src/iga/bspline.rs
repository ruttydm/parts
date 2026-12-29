//! Open clamped splines. The last parameter varies fastest in every tensor grid.
use super::bezier::extraction;
use parts_geom::TrimmedNurbsFace;

#[derive(Clone, Debug)]
pub struct Axis {
    pub degree: usize,
    pub knots: Vec<f64>,
}

/// Active polynomial basis, parameter derivatives and second derivatives.
#[derive(Clone, Debug)]
pub struct Basis {
    pub first: usize,
    pub values: Vec<[f64; 3]>,
}

impl Axis {
    pub fn new(degree: usize, knots: Vec<f64>) -> Self {
        assert!(degree > 0 && knots.len() >= 2 * (degree + 1));
        assert!(knots.iter().all(|t| t.is_finite()) && knots.is_sorted());
        let n = knots.len() - degree - 1;
        assert!(knots[0] == knots[degree] && knots[n] == knots[n + degree]);
        assert!((0..n).all(|i| knots[i] < knots[i + degree + 1]));
        assert!((degree + 1..n).all(|i| knots[i] != knots[i + degree]));
        Self { degree, knots }
    }
    pub fn bezier(p: usize) -> Self {
        Self::new(p, [vec![0.; p + 1], vec![1.; p + 1]].concat())
    }
    pub fn count(&self) -> usize {
        self.knots.len() - 1 - self.degree
    }
    pub fn spans(&self) -> impl Iterator<Item = usize> + '_ {
        (self.degree..self.count()).filter(|&i| self.knots[i] < self.knots[i + 1])
    }
    pub fn greville(&self, i: usize) -> f64 {
        self.knots[i + 1..=i + self.degree].iter().sum::<f64>() / self.degree as f64
    }
    /// At a knot use the right limit, except at the upper endpoint.
    pub fn basis(&self, t: f64) -> Basis {
        let k = &self.knots;
        let p = self.degree;
        assert!(k[p] <= t && t <= k[self.count()]);
        let s = k.partition_point(|u| *u <= t).min(self.count()) - 1;
        let mut b = vec![[0.; 3]; p + 1];
        b[0][0] = 1.;
        for d in 1..=p {
            let mut carry = [0.; 3];
            for (j, v) in b[..d].iter_mut().enumerate() {
                let a = k[s + 1 + j - d];
                let z = k[s + 1 + j];
                let inv = 1. / (z - a);
                let [f, g, h] = v.map(|x| x * inv);
                *v = [
                    carry[0] + (z - t) * f,
                    carry[1] + (z - t) * g - f,
                    carry[2] + (z - t) * h - 2. * g,
                ];
                carry = [(t - a) * f, (t - a) * g + f, (t - a) * h + 2. * g];
            }
            b[d] = carry;
        }
        Basis {
            first: s - p,
            values: b,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Shape {
    pub index: usize,
    pub value: f64,
    pub derivative: [f64; 3],
    pub second: [[f64; 3]; 3],
}

#[derive(Clone, Debug)]
pub struct NurbsPatch {
    pub axes: Vec<Axis>,
    pub points: Vec<[f64; 3]>,
    pub weights: Vec<f64>,
    pub(crate) trims: Vec<Vec<[f64; 2]>>,
}

impl NurbsPatch {
    pub fn new(axes: Vec<Axis>, points: Vec<[f64; 3]>, weights: Vec<f64>) -> Self {
        assert!((1..=3).contains(&axes.len()));
        assert_eq!(
            points.len(),
            axes.iter().map(Axis::count).product::<usize>()
        );
        assert_eq!(points.len(), weights.len());
        assert!(weights.iter().all(|&w| w.is_finite() && w > 0.));
        assert!(points.iter().flatten().all(|x| x.is_finite()));
        Self {
            axes,
            points,
            weights,
            trims: Vec::new(),
        }
    }
    /// Preserve the source surface and all simple non-intersecting UV trim rings.
    pub fn from_trimmed_face(face: &TrimmedNurbsFace) -> Self {
        let s = &face.surface;
        let mut patch = Self::new(
            vec![
                Axis::new(s.degree_u, s.knots_u.clone()),
                Axis::new(s.degree_v, s.knots_v.clone()),
            ],
            s.control_points.clone(),
            s.weights.clone(),
        );
        patch.trims = std::iter::once(&face.outer_loop)
            .chain(&face.inner_loops)
            .map(|t| t.points_uv.clone())
            .collect();
        patch
    }
    /// Exact quadratic arc, centered at the origin, starting on +X.
    pub fn arc(radius: f64, angle: f64) -> Self {
        assert!(radius > 0. && angle > 0. && angle < std::f64::consts::PI);
        let half = 0.5 * angle;
        Self::new(
            vec![Axis::bezier(2)],
            vec![
                [radius, 0., 0.],
                [radius, radius * half.tan(), 0.],
                [radius * angle.cos(), radius * angle.sin(), 0.],
            ],
            vec![1., half.cos(), 1.],
        )
    }
    pub fn basis(&self, uv: &[f64]) -> Vec<Shape> {
        assert_eq!(uv.len(), self.axes.len());
        let bases: Vec<_> = self.axes.iter().zip(uv).map(|(a, &t)| a.basis(t)).collect();
        self.tensor(&bases)
    }
    pub(crate) fn tensor(&self, bases: &[Basis]) -> Vec<Shape> {
        let mut shapes = vec![Shape {
            index: 0,
            value: 1.,
            derivative: [0.; 3],
            second: [[0.; 3]; 3],
        }];
        for (d, b) in bases.iter().enumerate() {
            let mut next = Vec::with_capacity(shapes.len() * b.values.len());
            for s in shapes {
                for (i, &[f, g, h]) in b.values.iter().enumerate() {
                    let mut r = Shape {
                        index: s.index * self.axes[d].count() + b.first + i,
                        value: s.value * f,
                        derivative: s.derivative.map(|x| x * f),
                        second: s.second.map(|row| row.map(|x| x * f)),
                    };
                    r.derivative[d] = s.value * g;
                    r.second[d][d] = s.value * h;
                    for k in 0..d {
                        r.second[d][k] = s.derivative[k] * g;
                        r.second[k][d] = r.second[d][k];
                    }
                    next.push(r);
                }
            }
            shapes = next;
        }
        let mut w = 0.;
        let mut dw = [0.; 3];
        let mut ddw = [[0.; 3]; 3];
        let n = bases.len();
        for r in &shapes {
            let a = self.weights[r.index];
            w += a * r.value;
            for i in 0..n {
                dw[i] += a * r.derivative[i];
                for j in 0..n {
                    ddw[i][j] += a * r.second[i][j];
                }
            }
        }
        for r in &mut shapes {
            let a = self.weights[r.index];
            r.value *= a / w;
            for (i, &di) in dw[..n].iter().enumerate() {
                r.derivative[i] = (a * r.derivative[i] - r.value * di) / w;
            }
            for i in 0..n {
                for j in 0..n {
                    r.second[i][j] = (a * r.second[i][j]
                        - dw[i] * r.derivative[j]
                        - dw[j] * r.derivative[i]
                        - ddw[i][j] * r.value)
                        / w;
                }
            }
        }
        shapes
    }
    pub fn point(&self, uv: &[f64]) -> [f64; 3] {
        let mut p = [0.; 3];
        for b in self.basis(uv) {
            for (x, y) in p.iter_mut().zip(self.points[b.index]) {
                *x += b.value * y;
            }
        }
        p
    }
    pub(crate) fn stride(&self, d: usize) -> usize {
        self.axes[d + 1..].iter().map(Axis::count).product()
    }
    pub fn boundary(&self, d: usize, end: bool) -> impl Iterator<Item = usize> + '_ {
        let stride = self.stride(d);
        let n = self.axes[d].count();
        (0..self.points.len()).filter(move |i| i / stride % n == if end { n - 1 } else { 0 })
    }
    fn transform(&mut self, d: usize, axis: Axis, mut op: impl FnMut(&[H]) -> Vec<H>) {
        let n = self.axes[d].count();
        let stride = self.stride(d);
        let m = axis.count();
        let mut points = vec![[0.; 3]; self.points.len() / n * m];
        let mut weights = vec![0.; points.len()];
        for block in 0..self.points.len() / (n * stride) {
            for j in 0..stride {
                let line: Vec<_> = (0..n)
                    .map(|i| {
                        let k = (block * n + i) * stride + j;
                        let [x, y, z] = self.points[k];
                        let w = self.weights[k];
                        [x * w, y * w, z * w, w]
                    })
                    .collect();
                for (i, [x, y, z, w]) in op(&line).into_iter().enumerate() {
                    let k = (block * m + i) * stride + j;
                    points[k] = [x / w, y / w, z / w];
                    weights[k] = w;
                }
            }
        }
        self.axes[d] = axis;
        self.points = points;
        self.weights = weights;
    }
    /// Boehm insertion in homogeneous coordinates.
    pub fn insert_knot(&mut self, d: usize, t: f64) {
        let mut axis = self.axes[d].clone();
        let step = Insertion::new(&mut axis, t);
        self.transform(d, axis, |line| step.apply(line));
    }
    pub fn refine(&mut self, d: usize, subdivisions: usize) {
        assert!(subdivisions > 0);
        let old = self.axes[d].clone();
        for s in old.spans() {
            let a = old.knots[s];
            for i in 1..subdivisions {
                self.insert_knot(
                    d,
                    a + (old.knots[s + 1] - a) * i as f64 / subdivisions as f64,
                );
            }
        }
    }
    /// Raise degree by one and retain continuity at every old knot. Elevate
    /// extracted Bézier segments, then undo temporary C0 insertions in reverse.
    pub fn elevate_degree(&mut self, d: usize) {
        let old = &self.axes[d];
        let segments = extraction(old);
        let p = old.degree + 1;
        let mut knots = vec![];
        let mut extra = vec![];
        for group in old.knots.chunk_by(|x, y| x == y) {
            knots.extend_from_slice(group);
            knots.push(group[0]);
            for _ in group.len() + 1..p {
                extra.push(group[0]);
            }
        }
        let target = Axis::new(p, knots);
        let mut tmp = target.clone();
        let steps: Vec<_> = extra
            .into_iter()
            .map(|t| Insertion::new(&mut tmp, t))
            .collect();
        self.transform(d, target, |line| {
            let mut out = vec![line[0]];
            for e in &segments {
                let mut b = vec![[0.; 4]; p];
                for (i, row) in e.matrix.iter().enumerate() {
                    for (v, &c) in b.iter_mut().zip(row) {
                        for (x, y) in v.iter_mut().zip(line[e.first + i]) {
                            *x += c * y;
                        }
                    }
                }
                for j in 1..p {
                    out.push(blend(b[j], b[j - 1], j as f64 / p as f64));
                }
                out.push(b[p - 1]);
            }
            for step in steps.iter().rev() {
                step.undo(&mut out);
            }
            out
        });
    }
}
type H = [f64; 4];
fn blend(x: H, y: H, a: f64) -> H {
    std::array::from_fn(|i| x[i] + a * (y[i] - x[i]))
}
struct Insertion {
    first: usize,
    alpha: Vec<f64>,
}
impl Insertion {
    fn new(axis: &mut Axis, t: f64) -> Self {
        let k = &axis.knots;
        assert!(k[0] < t && t < k[axis.count()]);
        let end = k.partition_point(|u| *u <= t);
        let start = k.partition_point(|u| *u < t);
        assert!(end - start < axis.degree);
        let first = end - axis.degree;
        let alpha = (first..start)
            .map(|i| (t - k[i]) / (k[i + axis.degree] - k[i]))
            .collect();
        axis.knots.insert(end, t);
        Self { first, alpha }
    }
    fn apply(&self, line: &[H]) -> Vec<H> {
        let mut out = line[..self.first].to_vec();
        for (j, &a) in self.alpha.iter().enumerate() {
            let i = self.first + j;
            out.push(blend(line[i - 1], line[i], a));
        }
        out.extend_from_slice(&line[self.first + self.alpha.len() - 1..]);
        out
    }
    fn undo(&self, v: &mut Vec<H>) {
        // Use the better-conditioned direction on each side.
        let mut left = 0;
        let mut right = self.alpha.len() - 1;
        while left < right {
            if self.alpha[left] >= 1. - self.alpha[right] {
                let i = self.first + left;
                v[i] = blend(v[i - 1], v[i], 1. / self.alpha[left]);
                left += 1;
            } else {
                let i = self.first + right;
                v[i] = blend(v[i + 1], v[i], 1. / (1. - self.alpha[right]));
                right -= 1;
            }
        }
        v.remove(self.first + left);
    }
}
