//! Clean-room pure-Rust NURBS kernel (`f64` precision):
//! - Exact Cox-de Boor evaluation, analytic rational derivatives, Boehm knot insertion,
//!   and exact rational conic/quadric constructors (`line`, `circular_arc`, `full_circle`,
//!   `plane`, `cylinder`, `sphere`, `torus`, `loft_curves`, `coons_patch`).
//! - Trimmed NURBS faces (`TrimLoop2D`, `TrimmedNurbsFace`) with UV point-in-trim classification
//!   and curvature-adaptive Constrained Delaunay Tessellation honoring arbitrary cutout holes.
//! - General Surface–Surface Marching Intersection (SSI) with AABB grid seeding, periodic seam
//!   wrapping, damped Gauss-Newton/LM projection, and predictor-corrector tangent marching.
//! - Variable-Radius Rolling-Ball Fillets (`RadiusLaw`, `rolling_ball_variable_fillet`) with
//!   exact rational quadratic arc sections and Multi-Edge Corner Blend Patches (`corner_blend_patch`).

use crate::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, TAU};

// ============================================================================
// High-Precision 3D Vector (`f64`)
// ============================================================================

/// High-precision `f64` 3D vector for internal NURBS differential geometry & root-finding.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Vec3d {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3d {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    pub const X: Self = Self {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    };
    pub const Y: Self = Self {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    };
    pub const Z: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub const fn from_array(a: [f64; 3]) -> Self {
        Self {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }

    #[inline]
    pub const fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    pub const fn from_vec3(v: Vec3) -> Self {
        Self {
            x: v.x as f64,
            y: v.y as f64,
            z: v.z as f64,
        }
    }

    #[inline]
    pub const fn to_vec3(self) -> Vec3 {
        Vec3::new(self.x as f32, self.y as f32, self.z as f32)
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }

    #[inline]
    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    #[inline]
    pub fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    #[inline]
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    #[inline]
    pub fn len_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn len(self) -> f64 {
        self.len_sq().sqrt()
    }

    #[inline]
    pub fn dist(self, o: Self) -> f64 {
        self.sub(o).len()
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let l = self.len();
        if l > 1e-14 {
            self.scale(1.0 / l)
        } else {
            Self::Z
        }
    }

    #[inline]
    pub fn lerp(self, o: Self, t: f64) -> Self {
        self.add(o.sub(self).scale(t))
    }

    #[inline]
    pub fn min(self, o: Self) -> Self {
        Self::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }

    #[inline]
    pub fn max(self, o: Self) -> Self {
        Self::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
}

impl From<Vec3> for Vec3d {
    fn from(v: Vec3) -> Self {
        Self::from_vec3(v)
    }
}

impl From<Vec3d> for Vec3 {
    fn from(v: Vec3d) -> Self {
        v.to_vec3()
    }
}

impl From<[f64; 3]> for Vec3d {
    fn from(a: [f64; 3]) -> Self {
        Self::from_array(a)
    }
}

impl From<Vec3d> for [f64; 3] {
    fn from(v: Vec3d) -> Self {
        v.to_array()
    }
}

pub fn ortho_basis_d(axis: Vec3d) -> (Vec3d, Vec3d) {
    let z = axis.normalize();
    let ref_v = if z.z.abs() < 0.9 { Vec3d::Z } else { Vec3d::X };
    let x = ref_v.cross(z).normalize();
    let y = z.cross(x).normalize();
    (x, y)
}

// ============================================================================
// Exact Cox-de Boor Basis Algorithms (Piegl & Tiller A2.1, A2.2, A2.3)
// ============================================================================

/// Find the knot span index `i` such that `knots[i] <= u < knots[i + 1]`
/// (or `n` when `u == knots[n + 1]`), where `n = num_control_points - 1`.
pub fn find_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    debug_assert!(knots.len() >= n + p + 2);
    if u >= knots[n + 1] - 1e-15 {
        return n;
    }
    if u <= knots[p] {
        return p;
    }
    let mut low = p;
    let mut high = n + 1;
    let mut mid = (low + high) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        if low + 1 >= high {
            return low.min(n);
        }
        mid = (low + high) / 2;
    }
    mid
}

/// Compute the `p + 1` non-vanishing B-spline basis functions `N_{span-p, p}(u) .. N_{span, p}(u)`.
pub fn basis_funs(span: usize, u: f64, p: usize, knots: &[f64]) -> Vec<f64> {
    let mut n = vec![0.0f64; p + 1];
    let mut left = vec![0.0f64; p + 1];
    let mut right = vec![0.0f64; p + 1];
    n[0] = 1.0;

    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let denom = right[r + 1] + left[j - r];
            let temp = if denom.abs() > 1e-15 {
                n[r] / denom
            } else {
                0.0
            };
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

/// Compute non-vanishing B-spline basis functions and their derivatives up to order `n_ders`.
/// Returns `ders[k][j] = d^k/du^k N_{span - p + j, p}(u)` for `k in 0..=n_ders`, `j in 0..=p`.
pub fn ders_basis_funs(
    span: usize,
    u: f64,
    p: usize,
    n_ders: usize,
    knots: &[f64],
) -> Vec<Vec<f64>> {
    ders_basis_funs_exact(span, u, p, n_ders, knots)
}

fn ders_basis_funs_exact(
    span: usize,
    u: f64,
    p: usize,
    n_ders: usize,
    knots: &[f64],
) -> Vec<Vec<f64>> {
    let nd = n_ders.min(p);
    let mut ders = vec![vec![0.0f64; p + 1]; n_ders + 1];
    let mut ndu = vec![vec![0.0f64; p + 1]; p + 1];
    let mut left = vec![0.0f64; p + 1];
    let mut right = vec![0.0f64; p + 1];

    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = if ndu[j][r].abs() > 1e-15 {
                ndu[r][j - 1] / ndu[j][r]
            } else {
                0.0
            };
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let mut a = vec![vec![0.0f64; p + 1]; 2];
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        a[0][0] = 1.0;
        for k in 1..=nd {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p as isize - k as isize;
            if r >= k {
                let denom = ndu[(pk + 1) as usize][rk as usize];
                a[s2][0] = if denom.abs() > 1e-15 {
                    a[s1][0] / denom
                } else {
                    0.0
                };
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1: usize = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2: usize = if (r as isize - 1) <= pk { k - 1 } else { p - r };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                let denom = ndu[(pk + 1) as usize][idx];
                a[s2][j] = if denom.abs() > 1e-15 {
                    (a[s1][j] - a[s1][j - 1]) / denom
                } else {
                    0.0
                };
                d += a[s2][j] * ndu[idx][pk as usize];
            }
            if r <= pk as usize {
                let denom = ndu[(pk + 1) as usize][r];
                a[s2][k] = if denom.abs() > 1e-15 {
                    -a[s1][k - 1] / denom
                } else {
                    0.0
                };
                d += a[s2][k] * ndu[r][pk as usize];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut factor = p as f64;
    for (k, row) in ders.iter_mut().enumerate().take(nd + 1).skip(1) {
        for val in row.iter_mut() {
            *val *= factor;
        }
        factor *= (p - k) as f64;
    }
    ders
}

/// Convert a flat knot vector into `(multiplicities, unique_knots)` for STEP ISO-10303-21.
pub fn compress_knots(knots: &[f64]) -> (Vec<usize>, Vec<f64>) {
    let mut mults: Vec<usize> = Vec::new();
    let mut unique: Vec<f64> = Vec::new();
    for &k in knots {
        if let Some(&last) = unique.last()
            && (k - last).abs() < 1e-12
        {
            *mults.last_mut().unwrap() += 1;
            continue;
        }
        unique.push(k);
        mults.push(1);
    }
    (mults, unique)
}

/// Expand `(multiplicities, unique_knots)` from STEP back into a flat knot vector.
pub fn expand_knots(mults: &[usize], unique: &[f64]) -> Vec<f64> {
    let total: usize = mults.iter().sum();
    let mut out = Vec::with_capacity(total);
    for (&m, &u) in mults.iter().zip(unique.iter()) {
        for _ in 0..m {
            out.push(u);
        }
    }
    out
}

/// Greville abscissae for a knot vector of degree `p` with `n_ctrl` control points.
pub fn greville_abscissae(knots: &[f64], degree: usize, n_ctrl: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity(n_ctrl);
    if degree == 0 {
        out.extend(knots.iter().take(n_ctrl).copied());
        return out;
    }
    for i in 0..n_ctrl {
        let sum: f64 = knots[i + 1..=i + degree].iter().sum();
        out.push(sum / degree as f64);
    }
    out
}

// ============================================================================
// NURBS Curve
// ============================================================================

/// Non-Uniform Rational B-Spline (NURBS) 3D curve in `f64` precision.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NurbsCurve {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub control_points: Vec<[f64; 3]>,
    pub weights: Vec<f64>,
}

impl NurbsCurve {
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        control_points: Vec<[f64; 3]>,
        weights: Vec<f64>,
    ) -> Result<Self, String> {
        if control_points.len() <= degree {
            return Err(format!(
                "NurbsCurve needs at least degree+1 ({}) control points, got {}",
                degree + 1,
                control_points.len()
            ));
        }
        if weights.len() != control_points.len() {
            return Err("NurbsCurve weights length mismatch".into());
        }
        if weights.iter().any(|&w| w <= 0.0 || !w.is_finite()) {
            return Err("NurbsCurve weights must be strictly positive and finite".into());
        }
        let expected_knots = control_points.len() + degree + 1;
        if knots.len() != expected_knots {
            return Err(format!(
                "NurbsCurve expected {expected_knots} knots, got {}",
                knots.len()
            ));
        }
        for w in knots.windows(2) {
            if w[1] + 1e-15 < w[0] {
                return Err("NurbsCurve knot vector must be non-decreasing".into());
            }
        }
        Ok(Self {
            degree,
            knots,
            control_points,
            weights,
        })
    }

    pub fn domain(&self) -> (f64, f64) {
        let u0 = self.knots[self.degree];
        let u1 = self.knots[self.control_points.len()];
        (u0, u1)
    }

    pub fn is_rational(&self) -> bool {
        self.weights.iter().any(|&w| (w - 1.0).abs() > 1e-10)
    }

    /// Evaluate homogeneous curve `(x*w, y*w, z*w, w)` and derivatives `0..=order`.
    fn eval_homog_ders(&self, u: f64, order: usize) -> Vec<[f64; 4]> {
        let (u0, u1) = self.domain();
        let uc = u.clamp(u0, u1);
        let n = self.control_points.len() - 1;
        let span = find_span(n, self.degree, uc, &self.knots);
        let ders = ders_basis_funs_exact(span, uc, self.degree, order, &self.knots);
        let mut out = vec![[0.0f64; 4]; order + 1];
        for (k, d_row) in ders.iter().enumerate() {
            let mut acc = [0.0f64; 4];
            for (j, &b) in d_row.iter().enumerate() {
                let idx = span - self.degree + j;
                let cp = self.control_points[idx];
                let w = self.weights[idx];
                acc[0] += b * cp[0] * w;
                acc[1] += b * cp[1] * w;
                acc[2] += b * cp[2] * w;
                acc[3] += b * w;
            }
            out[k] = acc;
        }
        out
    }

    /// Exact rational evaluation `C(u)`.
    pub fn eval(&self, u: f64) -> [f64; 3] {
        let (u0, u1) = self.domain();
        let uc = u.clamp(u0, u1);
        let n = self.control_points.len() - 1;
        let span = find_span(n, self.degree, uc, &self.knots);
        let basis = basis_funs(span, uc, self.degree, &self.knots);
        let mut x = 0.0;
        let mut y = 0.0;
        let mut z = 0.0;
        let mut w_sum = 0.0;
        for (j, &b) in basis.iter().enumerate() {
            let idx = span - self.degree + j;
            let cp = self.control_points[idx];
            let w = self.weights[idx];
            let bw = b * w;
            x += bw * cp[0];
            y += bw * cp[1];
            z += bw * cp[2];
            w_sum += bw;
        }
        let inv = if w_sum.abs() > 1e-15 {
            1.0 / w_sum
        } else {
            1.0
        };
        [x * inv, y * inv, z * inv]
    }

    /// Exact rational first derivative `C'(u)` via quotient rule.
    pub fn deriv1(&self, u: f64) -> [f64; 3] {
        let h = self.eval_homog_ders(u, 1);
        let w = h[0][3];
        let inv_w = if w.abs() > 1e-15 { 1.0 / w } else { 1.0 };
        let c = [h[0][0] * inv_w, h[0][1] * inv_w, h[0][2] * inv_w];
        let wp = h[1][3];
        [
            (h[1][0] - wp * c[0]) * inv_w,
            (h[1][1] - wp * c[1]) * inv_w,
            (h[1][2] - wp * c[2]) * inv_w,
        ]
    }

    /// Exact rational second derivative `C''(u)` via second quotient rule.
    pub fn deriv2(&self, u: f64) -> [f64; 3] {
        let h = self.eval_homog_ders(u, 2);
        let w = h[0][3];
        let inv_w = if w.abs() > 1e-15 { 1.0 / w } else { 1.0 };
        let c = [h[0][0] * inv_w, h[0][1] * inv_w, h[0][2] * inv_w];
        let wp = h[1][3];
        let c1 = [
            (h[1][0] - wp * c[0]) * inv_w,
            (h[1][1] - wp * c[1]) * inv_w,
            (h[1][2] - wp * c[2]) * inv_w,
        ];
        let wpp = h[2][3];
        [
            (h[2][0] - 2.0 * wp * c1[0] - wpp * c[0]) * inv_w,
            (h[2][1] - 2.0 * wp * c1[1] - wpp * c[1]) * inv_w,
            (h[2][2] - 2.0 * wp * c1[2] - wpp * c[2]) * inv_w,
        ]
    }

    /// Boehm's exact single-knot insertion algorithm (Piegl & Tiller A5.1).
    /// Produces a mathematically identical curve (`|C_new(t) - C_old(t)| < 1e-12`).
    pub fn knot_insert(&self, u: f64) -> Result<Self, String> {
        let (u0, u1) = self.domain();
        if u < u0 - 1e-12 || u > u1 + 1e-12 {
            return Err(format!(
                "knot_insert parameter {u} outside domain [{u0}, {u1}]"
            ));
        }
        let u = u.clamp(u0, u1);
        let p = self.degree;
        let n = self.control_points.len() - 1;
        let k = find_span(n, p, u, &self.knots);

        let mut new_knots = Vec::with_capacity(self.knots.len() + 1);
        new_knots.extend_from_slice(&self.knots[..=k]);
        new_knots.push(u);
        new_knots.extend_from_slice(&self.knots[k + 1..]);

        let homog = |idx: usize| -> [f64; 4] {
            let cp = self.control_points[idx];
            let w = self.weights[idx];
            [cp[0] * w, cp[1] * w, cp[2] * w, w]
        };

        let mut new_cp = Vec::with_capacity(self.control_points.len() + 1);
        let mut new_w = Vec::with_capacity(self.weights.len() + 1);

        for i in 0..=(n + 1) {
            let q = if i <= k.saturating_sub(p) {
                homog(i)
            } else if i <= k {
                let denom = self.knots[i + p] - self.knots[i];
                let alpha = if denom.abs() > 1e-15 {
                    (u - self.knots[i]) / denom
                } else {
                    0.0
                };
                let prev = homog(i - 1);
                let cur = homog(i);
                [
                    alpha * cur[0] + (1.0 - alpha) * prev[0],
                    alpha * cur[1] + (1.0 - alpha) * prev[1],
                    alpha * cur[2] + (1.0 - alpha) * prev[2],
                    alpha * cur[3] + (1.0 - alpha) * prev[3],
                ]
            } else {
                homog(i - 1)
            };
            let inv_w = if q[3].abs() > 1e-15 { 1.0 / q[3] } else { 1.0 };
            new_cp.push([q[0] * inv_w, q[1] * inv_w, q[2] * inv_w]);
            new_w.push(q[3]);
        }

        Ok(Self {
            degree: p,
            knots: new_knots,
            control_points: new_cp,
            weights: new_w,
        })
    }

    /// Return a reversed copy of this curve (`C_rev(u) = C(u0 + u1 - u)`).
    pub fn reversed(&self) -> Self {
        let (u0, u1) = self.domain();
        let mut knots: Vec<f64> = self.knots.iter().rev().map(|&k| u0 + u1 - k).collect();
        // Normalize to [0, 1] if domain was [0, 1]
        if (u0 - 0.0).abs() < 1e-14 && (u1 - 1.0).abs() < 1e-14 {
            for k in &mut knots {
                *k = k.clamp(0.0, 1.0);
            }
        }
        let mut control_points = self.control_points.clone();
        control_points.reverse();
        let mut weights = self.weights.clone();
        weights.reverse();
        Self {
            degree: self.degree,
            knots,
            control_points,
            weights,
        }
    }

    /// Normalize knot vector linearly to `[0, 1]`.
    pub fn normalized_domain(&self) -> Self {
        let (u0, u1) = self.domain();
        let span = (u1 - u0).max(1e-15);
        let knots = self
            .knots
            .iter()
            .map(|&k| ((k - u0) / span).clamp(0.0, 1.0))
            .collect();
        Self {
            degree: self.degree,
            knots,
            control_points: self.control_points.clone(),
            weights: self.weights.clone(),
        }
    }

    /// High-accuracy arc length via composite 4-point Gauss-Legendre quadrature over `samples` spans.
    pub fn arc_length(&self, samples: usize) -> f64 {
        const GL_X: [f64; 4] = [
            -0.861_136_311_594_052_6,
            -0.339_981_043_584_856_26,
            0.339_981_043_584_856_26,
            0.861_136_311_594_052_6,
        ];
        const GL_W: [f64; 4] = [
            0.347_854_845_137_453_85,
            0.652_145_154_862_546_1,
            0.652_145_154_862_546_1,
            0.347_854_845_137_453_85,
        ];
        let (u0, u1) = self.domain();
        let n = samples.max(4);
        let du = (u1 - u0) / n as f64;
        let half = 0.5 * du;
        let mut total = 0.0;
        for i in 0..n {
            let mid = u0 + (i as f64 + 0.5) * du;
            for (&gx, &gw) in GL_X.iter().zip(GL_W.iter()) {
                let d = self.deriv1(mid + half * gx);
                total += gw * (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            }
        }
        total * half
    }

    /// Exact degree-1 NURBS line segment from `p0` to `p1`.
    pub fn line(p0: [f64; 3], p1: [f64; 3]) -> Self {
        Self {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 1.0],
            control_points: vec![p0, p1],
            weights: vec![1.0, 1.0],
        }
    }

    /// Exact rational quadratic NURBS circular arc (Piegl & Tiller A7.1).
    /// Radial error `< 1e-14` everywhere on `[start_angle, end_angle]`.
    pub fn circular_arc(
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Self {
        let c = Vec3d::from_array(center);
        let x = Vec3d::from_array(x_axis).normalize();
        let y_raw = Vec3d::from_array(y_axis);
        let y = y_raw.sub(x.scale(y_raw.dot(x))).normalize();

        let mut theta = end_angle - start_angle;
        if theta.abs() < 1e-12 {
            let p = c
                .add(x.scale(radius * start_angle.cos()))
                .add(y.scale(radius * start_angle.sin()))
                .to_array();
            return Self::line(p, p);
        }
        let dir = theta.signum();
        theta = theta.abs();
        let narcs = (theta / FRAC_PI_2).ceil().max(1.0) as usize;
        let dtheta = dir * (theta / narcs as f64);
        let w1 = (0.5 * dtheta).cos();

        let mut cps = Vec::with_capacity(2 * narcs + 1);
        let mut weights = Vec::with_capacity(2 * narcs + 1);

        let pt_at = |ang: f64| -> Vec3d {
            c.add(x.scale(radius * ang.cos()))
                .add(y.scale(radius * ang.sin()))
        };
        let tan_at = |ang: f64| -> Vec3d { x.scale(-ang.sin()).add(y.scale(ang.cos())).scale(dir) };

        let p0 = pt_at(start_angle);
        cps.push(p0.to_array());
        weights.push(1.0);

        let mut angle = start_angle;
        let mut p_prev = p0;
        let mut t_prev = tan_at(start_angle);
        for _ in 0..narcs {
            angle += dtheta;
            let p_next = pt_at(angle);
            let t_next = tan_at(angle);
            // Intersection of tangent rays `p_prev + s * t_prev` and `p_next - s * t_next`:
            // Exact shoulder point = center + (r / cos(dtheta/2)) * radial(mid_angle)
            let mid = angle - 0.5 * dtheta;
            let shoulder = c
                .add(x.scale((radius / w1) * mid.cos()))
                .add(y.scale((radius / w1) * mid.sin()));
            let _ = (p_prev, t_prev, t_next);
            cps.push(shoulder.to_array());
            weights.push(w1);
            cps.push(p_next.to_array());
            weights.push(1.0);
            p_prev = p_next;
            t_prev = t_next;
        }

        let mut knots = Vec::with_capacity(2 * narcs + 4);
        knots.extend_from_slice(&[0.0, 0.0, 0.0]);
        for i in 1..narcs {
            let kv = i as f64 / narcs as f64;
            knots.push(kv);
            knots.push(kv);
        }
        knots.extend_from_slice(&[1.0, 1.0, 1.0]);

        Self {
            degree: 2,
            knots,
            control_points: cps,
            weights,
        }
    }

    /// Exact rational quadratic NURBS full 360° circle (9 control points, 4 quadrants).
    pub fn full_circle(center: [f64; 3], normal: [f64; 3], radius: f64) -> Self {
        let (x, y) = ortho_basis_d(Vec3d::from_array(normal));
        Self::circular_arc(center, x.to_array(), y.to_array(), radius, 0.0, TAU)
    }

    /// Global B-spline interpolation passing strictly through `points` (chord-length parameterized).
    pub fn interpolate_points(points: &[[f64; 3]], desired_degree: usize) -> Result<Self, String> {
        let m = points.len();
        if m < 2 {
            return Err("interpolate_points requires at least 2 points".into());
        }
        let p = desired_degree.min(m - 1).max(1);
        let params = chord_length_params(points);
        let knots = averaging_knots(&params, p);
        let mat = collocation_matrix(&params, &knots, p, m);

        let mut rx = vec![0.0; m];
        let mut ry = vec![0.0; m];
        let mut rz = vec![0.0; m];
        for i in 0..m {
            rx[i] = points[i][0];
            ry[i] = points[i][1];
            rz[i] = points[i][2];
        }
        let cx = solve_linear_system(&mat, &rx)?;
        let cy = solve_linear_system(&mat, &ry)?;
        let cz = solve_linear_system(&mat, &rz)?;

        let mut cps = Vec::with_capacity(m);
        for i in 0..m {
            cps.push([cx[i], cy[i], cz[i]]);
        }
        Ok(Self {
            degree: p,
            knots,
            control_points: cps,
            weights: vec![1.0; m],
        })
    }

    /// Global 4D homogeneous NURBS interpolation through `(pos, weight)` pairs with given parameters.
    fn interpolate_homogeneous(
        points: &[[f64; 3]],
        weights: &[f64],
        params: &[f64],
        desired_degree: usize,
    ) -> Result<Self, String> {
        let m = points.len();
        if m < 2 || weights.len() != m || params.len() != m {
            return Err("interpolate_homogeneous invalid input lengths".into());
        }
        let p = desired_degree.min(m - 1).max(1);
        let knots = averaging_knots(params, p);
        let mat = collocation_matrix(params, &knots, p, m);

        let mut rhs = [vec![0.0; m], vec![0.0; m], vec![0.0; m], vec![0.0; m]];
        for i in 0..m {
            let w = weights[i];
            rhs[0][i] = points[i][0] * w;
            rhs[1][i] = points[i][1] * w;
            rhs[2][i] = points[i][2] * w;
            rhs[3][i] = w;
        }
        let sx = solve_linear_system(&mat, &rhs[0])?;
        let sy = solve_linear_system(&mat, &rhs[1])?;
        let sz = solve_linear_system(&mat, &rhs[2])?;
        let sw = solve_linear_system(&mat, &rhs[3])?;

        let mut cps = Vec::with_capacity(m);
        let mut ws = Vec::with_capacity(m);
        for i in 0..m {
            let w = sw[i].max(1e-6);
            cps.push([sx[i] / w, sy[i] / w, sz[i] / w]);
            ws.push(w);
        }
        Ok(Self {
            degree: p,
            knots,
            control_points: cps,
            weights: ws,
        })
    }
}

// ============================================================================
// NURBS Surface
// ============================================================================

/// Second-order surface derivatives at `(u, v)`.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceDerivs2 {
    pub pos: [f64; 3],
    pub du: [f64; 3],
    pub dv: [f64; 3],
    pub duu: [f64; 3],
    pub duv: [f64; 3],
    pub dvv: [f64; 3],
}

/// Differential surface curvature invariants at `(u, v)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SurfaceCurvature {
    pub gaussian: f64,
    pub mean: f64,
    pub k1: f64,
    pub k2: f64,
}

/// Non-Uniform Rational B-Spline (NURBS) tensor-product surface (`nu × nv` control grid).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NurbsSurface {
    pub degree_u: usize,
    pub degree_v: usize,
    pub knots_u: Vec<f64>,
    pub knots_v: Vec<f64>,
    pub nu: usize,
    pub nv: usize,
    /// Row-major `nu × nv` control point grid (`idx = i * nv + j`).
    pub control_points: Vec<[f64; 3]>,
    /// Row-major `nu × nv` positive weights (`idx = i * nv + j`).
    pub weights: Vec<f64>,
}

impl NurbsSurface {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        degree_u: usize,
        degree_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        nu: usize,
        nv: usize,
        control_points: Vec<[f64; 3]>,
        weights: Vec<f64>,
    ) -> Result<Self, String> {
        if nu <= degree_u || nv <= degree_v {
            return Err(format!(
                "NurbsSurface control grid ({nu}x{nv}) too small for degrees ({degree_u}, {degree_v})"
            ));
        }
        if control_points.len() != nu * nv || weights.len() != nu * nv {
            return Err("NurbsSurface control_points/weights length must equal nu * nv".into());
        }
        if knots_u.len() != nu + degree_u + 1 || knots_v.len() != nv + degree_v + 1 {
            return Err("NurbsSurface knot vector length mismatch".into());
        }
        if weights.iter().any(|&w| w <= 0.0 || !w.is_finite()) {
            return Err("NurbsSurface weights must be strictly positive and finite".into());
        }
        Ok(Self {
            degree_u,
            degree_v,
            knots_u,
            knots_v,
            nu,
            nv,
            control_points,
            weights,
        })
    }

    #[inline]
    pub fn cp(&self, i: usize, j: usize) -> [f64; 3] {
        self.control_points[i * self.nv + j]
    }

    #[inline]
    pub fn weight(&self, i: usize, j: usize) -> f64 {
        self.weights[i * self.nv + j]
    }

    pub fn domain_u(&self) -> (f64, f64) {
        (self.knots_u[self.degree_u], self.knots_u[self.nu])
    }

    pub fn domain_v(&self) -> (f64, f64) {
        (self.knots_v[self.degree_v], self.knots_v[self.nv])
    }

    pub fn is_rational(&self) -> bool {
        self.weights.iter().any(|&w| (w - 1.0).abs() > 1e-10)
    }

    pub fn is_periodic_u(&self) -> bool {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        for k in 0..=4 {
            let v = v0 + (v1 - v0) * (k as f64 / 4.0);
            let p0 = Vec3d::from_array(self.eval(u0, v));
            let p1 = Vec3d::from_array(self.eval(u1, v));
            if p0.dist(p1) > 1e-5 {
                return false;
            }
        }
        true
    }

    pub fn is_periodic_v(&self) -> bool {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        for k in 0..=4 {
            let u = u0 + (u1 - u0) * (k as f64 / 4.0);
            let p0 = Vec3d::from_array(self.eval(u, v0));
            let p1 = Vec3d::from_array(self.eval(u, v1));
            if p0.dist(p1) > 1e-5 {
                return false;
            }
        }
        true
    }

    /// Control-point convex-hull AABB (guaranteed to enclose the entire surface for positive weights).
    pub fn aabb(&self) -> ([f64; 3], [f64; 3]) {
        let mut mn = [f64::INFINITY; 3];
        let mut mx = [f64::NEG_INFINITY; 3];
        for p in &self.control_points {
            for k in 0..3 {
                mn[k] = mn[k].min(p[k]);
                mx[k] = mx[k].max(p[k]);
            }
        }
        (mn, mx)
    }

    /// Evaluate homogeneous surface derivatives `S_w^{(ku, kv)}` for `ku + kv <= order`.
    fn eval_homog_ders(&self, u: f64, v: f64, order: usize) -> Vec<Vec<[f64; 4]>> {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let uc = u.clamp(u0, u1);
        let vc = v.clamp(v0, v1);

        let su = find_span(self.nu - 1, self.degree_u, uc, &self.knots_u);
        let sv = find_span(self.nv - 1, self.degree_v, vc, &self.knots_v);
        let du_b = ders_basis_funs_exact(su, uc, self.degree_u, order, &self.knots_u);
        let dv_b = ders_basis_funs_exact(sv, vc, self.degree_v, order, &self.knots_v);

        let mut sk = vec![vec![[0.0f64; 4]; order + 1]; order + 1];
        for ku in 0..=order {
            // Pre-contract along u for each j in 0..=degree_v
            let mut temp = vec![[0.0f64; 4]; self.degree_v + 1];
            for (jv, slot) in temp.iter_mut().enumerate() {
                let col = sv - self.degree_v + jv;
                let mut acc = [0.0f64; 4];
                for (iu, &bu) in du_b[ku].iter().enumerate() {
                    let row = su - self.degree_u + iu;
                    let idx = row * self.nv + col;
                    let cp = self.control_points[idx];
                    let w = self.weights[idx];
                    let bw = bu * w;
                    acc[0] += bw * cp[0];
                    acc[1] += bw * cp[1];
                    acc[2] += bw * cp[2];
                    acc[3] += bw;
                }
                *slot = acc;
            }
            for kv in 0..=(order - ku) {
                let mut acc = [0.0f64; 4];
                for (jv, &bv) in dv_b[kv].iter().enumerate() {
                    acc[0] += bv * temp[jv][0];
                    acc[1] += bv * temp[jv][1];
                    acc[2] += bv * temp[jv][2];
                    acc[3] += bv * temp[jv][3];
                }
                sk[ku][kv] = acc;
            }
        }
        sk
    }

    /// Exact rational evaluation `S(u, v)`.
    pub fn eval(&self, u: f64, v: f64) -> [f64; 3] {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let uc = u.clamp(u0, u1);
        let vc = v.clamp(v0, v1);

        let su = find_span(self.nu - 1, self.degree_u, uc, &self.knots_u);
        let sv = find_span(self.nv - 1, self.degree_v, vc, &self.knots_v);
        let bu = basis_funs(su, uc, self.degree_u, &self.knots_u);
        let bv = basis_funs(sv, vc, self.degree_v, &self.knots_v);

        let mut x = 0.0;
        let mut y = 0.0;
        let mut z = 0.0;
        let mut w_sum = 0.0;
        for (iu, &nu_val) in bu.iter().enumerate() {
            let row = su - self.degree_u + iu;
            for (jv, &nv_val) in bv.iter().enumerate() {
                let col = sv - self.degree_v + jv;
                let idx = row * self.nv + col;
                let cp = self.control_points[idx];
                let bw = nu_val * nv_val * self.weights[idx];
                x += bw * cp[0];
                y += bw * cp[1];
                z += bw * cp[2];
                w_sum += bw;
            }
        }
        let inv = if w_sum.abs() > 1e-15 {
            1.0 / w_sum
        } else {
            1.0
        };
        [x * inv, y * inv, z * inv]
    }

    /// Exact rational point and first partials `(S, dS/du, dS/dv)` via quotient rule.
    pub fn eval_derivs(&self, u: f64, v: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let h = self.eval_homog_ders(u, v, 1);
        let w = h[0][0][3];
        let inv_w = if w.abs() > 1e-15 { 1.0 / w } else { 1.0 };
        let s = [h[0][0][0] * inv_w, h[0][0][1] * inv_w, h[0][0][2] * inv_w];
        let wu = h[1][0][3];
        let wv = h[0][1][3];
        let du = [
            (h[1][0][0] - wu * s[0]) * inv_w,
            (h[1][0][1] - wu * s[1]) * inv_w,
            (h[1][0][2] - wu * s[2]) * inv_w,
        ];
        let dv = [
            (h[0][1][0] - wv * s[0]) * inv_w,
            (h[0][1][1] - wv * s[1]) * inv_w,
            (h[0][1][2] - wv * s[2]) * inv_w,
        ];
        (s, du, dv)
    }

    /// Exact rational point, first partials, and second partials at `(u, v)`.
    pub fn eval_derivs2(&self, u: f64, v: f64) -> SurfaceDerivs2 {
        let h = self.eval_homog_ders(u, v, 2);
        let w = h[0][0][3];
        let inv_w = if w.abs() > 1e-15 { 1.0 / w } else { 1.0 };
        let pos = [h[0][0][0] * inv_w, h[0][0][1] * inv_w, h[0][0][2] * inv_w];
        let wu = h[1][0][3];
        let wv = h[0][1][3];
        let wuu = h[2][0][3];
        let wuv = h[1][1][3];
        let wvv = h[0][2][3];
        let mut du = [0.0; 3];
        let mut dv = [0.0; 3];
        let mut duu = [0.0; 3];
        let mut duv = [0.0; 3];
        let mut dvv = [0.0; 3];
        for k in 0..3 {
            du[k] = (h[1][0][k] - wu * pos[k]) * inv_w;
            dv[k] = (h[0][1][k] - wv * pos[k]) * inv_w;
            duu[k] = (h[2][0][k] - 2.0 * wu * du[k] - wuu * pos[k]) * inv_w;
            duv[k] = (h[1][1][k] - wu * dv[k] - wv * du[k] - wuv * pos[k]) * inv_w;
            dvv[k] = (h[0][2][k] - 2.0 * wv * dv[k] - wvv * pos[k]) * inv_w;
        }
        SurfaceDerivs2 {
            pos,
            du,
            dv,
            duu,
            duv,
            dvv,
        }
    }

    /// Unit surface normal `normalize(dS/du × dS/dv)` with smooth pole/degenerate-edge fallback.
    pub fn normal(&self, u: f64, v: f64) -> [f64; 3] {
        let (_, du, dv) = self.eval_derivs(u, v);
        let n = Vec3d::from_array(du).cross(Vec3d::from_array(dv));
        if n.len_sq() > 1e-22 {
            return n.normalize().to_array();
        }
        // Step slightly inward from degenerate boundary/pole (e.g., sphere poles or triangular apex)
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let eps_u = (u1 - u0) * 1e-4;
        let eps_v = (v1 - v0) * 1e-4;
        let u_in = if (u - u0).abs() < eps_u {
            u0 + eps_u
        } else if (u1 - u).abs() < eps_u {
            u1 - eps_u
        } else {
            u
        };
        let v_in = if (v - v0).abs() < eps_v {
            v0 + eps_v
        } else if (v1 - v).abs() < eps_v {
            v1 - eps_v
        } else {
            v
        };
        let (_, du2, dv2) = self.eval_derivs(u_in, v_in);
        let n2 = Vec3d::from_array(du2).cross(Vec3d::from_array(dv2));
        if n2.len_sq() > 1e-22 {
            n2.normalize().to_array()
        } else {
            [0.0, 0.0, 1.0]
        }
    }

    /// Compute exact Gaussian (`K`), Mean (`H`), and principal curvatures (`k1, k2`) at `(u, v)`.
    pub fn curvature(&self, u: f64, v: f64) -> SurfaceCurvature {
        let d = self.eval_derivs2(u, v);
        let du = Vec3d::from_array(d.du);
        let dv = Vec3d::from_array(d.dv);
        let n_raw = du.cross(dv);
        let n_len = n_raw.len();
        if n_len < 1e-12 {
            return SurfaceCurvature {
                gaussian: 0.0,
                mean: 0.0,
                k1: 0.0,
                k2: 0.0,
            };
        }
        let n = n_raw.scale(1.0 / n_len);
        let e = du.dot(du);
        let f = du.dot(dv);
        let g = dv.dot(dv);
        let det1 = e * g - f * f;
        if det1.abs() < 1e-18 {
            return SurfaceCurvature {
                gaussian: 0.0,
                mean: 0.0,
                k1: 0.0,
                k2: 0.0,
            };
        }
        let l = Vec3d::from_array(d.duu).dot(n);
        let m = Vec3d::from_array(d.duv).dot(n);
        let nn = Vec3d::from_array(d.dvv).dot(n);
        let gaussian = (l * nn - m * m) / det1;
        let mean = (e * nn - 2.0 * f * m + g * l) / (2.0 * det1);
        let disc = (mean * mean - gaussian).max(0.0).sqrt();
        SurfaceCurvature {
            gaussian,
            mean,
            k1: mean + disc,
            k2: mean - disc,
        }
    }

    /// Closest point on `self` to `target` via global grid seed (when `seed_uv` is `None`)
    /// followed by damped Newton-Raphson / Gauss-Newton with domain clamping.
    /// Returns `(uv, closest_point_3d, distance)`.
    pub fn closest_point(
        &self,
        target: [f64; 3],
        seed_uv: Option<[f64; 2]>,
    ) -> ([f64; 2], [f64; 3], f64) {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let tgt = Vec3d::from_array(target);

        let (mut u, mut v) = if let Some([su, sv]) = seed_uv {
            (su.clamp(u0, u1), sv.clamp(v0, v1))
        } else {
            let grid = 12usize;
            let mut best_uv = [0.5 * (u0 + u1), 0.5 * (v0 + v1)];
            let mut best_d2 = f64::INFINITY;
            for i in 0..=grid {
                let uu = u0 + (u1 - u0) * (i as f64 / grid as f64);
                for j in 0..=grid {
                    let vv = v0 + (v1 - v0) * (j as f64 / grid as f64);
                    let p = Vec3d::from_array(self.eval(uu, vv));
                    let d2 = p.sub(tgt).len_sq();
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_uv = [uu, vv];
                    }
                }
            }
            (best_uv[0], best_uv[1])
        };

        let mut best_p = Vec3d::from_array(self.eval(u, v));
        let mut best_d2 = best_p.sub(tgt).len_sq();

        for _ in 0..36 {
            let d = self.eval_derivs2(u, v);
            let p = Vec3d::from_array(d.pos);
            let r = p.sub(tgt);
            let cur_d2 = r.len_sq();
            if cur_d2 < best_d2 {
                best_d2 = cur_d2;
                best_p = p;
            }
            let du = Vec3d::from_array(d.du);
            let dv = Vec3d::from_array(d.dv);
            let g0 = r.dot(du);
            let g1 = r.dot(dv);
            if g0.hypot(g1) < 1e-13 {
                break;
            }
            // Full Newton Hessian with Gauss-Newton fallback if not SPD
            let mut h00 = du.dot(du) + r.dot(Vec3d::from_array(d.duu));
            let mut h01 = du.dot(dv) + r.dot(Vec3d::from_array(d.duv));
            let mut h11 = dv.dot(dv) + r.dot(Vec3d::from_array(d.dvv));
            let det = h00 * h11 - h01 * h01;
            if h00 <= 1e-14 || det <= 1e-18 {
                h00 = du.dot(du) + 1e-9;
                h01 = du.dot(dv);
                h11 = dv.dot(dv) + 1e-9;
            }
            let det_safe = h00 * h11 - h01 * h01;
            if det_safe.abs() < 1e-20 {
                break;
            }
            let step_u = -(h11 * g0 - h01 * g1) / det_safe;
            let step_v = -(-h01 * g0 + h00 * g1) / det_safe;

            let mut alpha = 1.0;
            let mut improved = false;
            for _ in 0..10 {
                let nu = (u + alpha * step_u).clamp(u0, u1);
                let nv = (v + alpha * step_v).clamp(v0, v1);
                let np = Vec3d::from_array(self.eval(nu, nv));
                let nd2 = np.sub(tgt).len_sq();
                if nd2 <= cur_d2 + 1e-15 {
                    let moved = (nu - u).hypot(nv - v);
                    u = nu;
                    v = nv;
                    best_p = np;
                    best_d2 = nd2;
                    improved = true;
                    if moved < 1e-13 {
                        return ([u, v], best_p.to_array(), best_d2.sqrt());
                    }
                    break;
                }
                alpha *= 0.5;
            }
            if !improved {
                break;
            }
        }

        ([u, v], best_p.to_array(), best_d2.sqrt())
    }

    // ------------------------------------------------------------------------
    // Exact Rational & Freeform Surface Constructors
    // ------------------------------------------------------------------------

    /// Exact degree-(1,1) planar NURBS patch over `[0, u_len] × [0, v_len]`.
    pub fn plane(
        origin: [f64; 3],
        u_axis: [f64; 3],
        v_axis: [f64; 3],
        u_len: f64,
        v_len: f64,
    ) -> Self {
        let o = Vec3d::from_array(origin);
        let u = Vec3d::from_array(u_axis).normalize().scale(u_len);
        let v = Vec3d::from_array(v_axis).normalize().scale(v_len);
        Self {
            degree_u: 1,
            degree_v: 1,
            knots_u: vec![0.0, 0.0, 1.0, 1.0],
            knots_v: vec![0.0, 0.0, 1.0, 1.0],
            nu: 2,
            nv: 2,
            control_points: vec![
                o.to_array(),
                o.add(v).to_array(),
                o.add(u).to_array(),
                o.add(u).add(v).to_array(),
            ],
            weights: vec![1.0; 4],
        }
    }

    /// Exact rational NURBS cylinder (radial accuracy `< 1e-14`, outward normal `dS/du × dS/dv`).
    pub fn cylinder(origin: [f64; 3], axis: [f64; 3], radius: f64, height: f64) -> Self {
        let ax = Vec3d::from_array(axis).normalize();
        let circle = NurbsCurve::full_circle(origin, ax.to_array(), radius);
        let nu = circle.control_points.len();
        let nv = 2;
        let shift = ax.scale(height);
        let mut cps = Vec::with_capacity(nu * nv);
        let mut ws = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            let p0 = Vec3d::from_array(circle.control_points[i]);
            let p1 = p0.add(shift);
            cps.push(p0.to_array());
            cps.push(p1.to_array());
            ws.push(circle.weights[i]);
            ws.push(circle.weights[i]);
        }
        Self {
            degree_u: 2,
            degree_v: 1,
            knots_u: circle.knots,
            knots_v: vec![0.0, 0.0, 1.0, 1.0],
            nu,
            nv,
            control_points: cps,
            weights: ws,
        }
    }

    /// Exact rational NURBS sphere (radial accuracy `< 1e-14`, outward normal).
    pub fn sphere(center: [f64; 3], radius: f64) -> Self {
        let c = Vec3d::from_array(center);
        let s = std::f64::consts::FRAC_1_SQRT_2;
        // Unit circle in XY (9 CPs, degree 2)
        let cx = [1.0, 1.0, 0.0, -1.0, -1.0, -1.0, 0.0, 1.0, 1.0];
        let cy = [0.0, 1.0, 1.0, 1.0, 0.0, -1.0, -1.0, -1.0, 0.0];
        let wc = [1.0, s, 1.0, s, 1.0, s, 1.0, s, 1.0];
        // Unit meridian semicircle from south pole (-Z) to north pole (+Z) (5 CPs, degree 2)
        let mr = [0.0, 1.0, 1.0, 1.0, 0.0];
        let mz = [-1.0, -1.0, 0.0, 1.0, 1.0];
        let wm = [1.0, s, 1.0, s, 1.0];

        let nu = 9;
        let nv = 5;
        let mut cps = Vec::with_capacity(nu * nv);
        let mut ws = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            for j in 0..nv {
                let p = [
                    c.x + radius * mr[j] * cx[i],
                    c.y + radius * mr[j] * cy[i],
                    c.z + radius * mz[j],
                ];
                cps.push(p);
                ws.push(wc[i] * wm[j]);
            }
        }
        Self {
            degree_u: 2,
            degree_v: 2,
            knots_u: vec![
                0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
            ],
            knots_v: vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0],
            nu,
            nv,
            control_points: cps,
            weights: ws,
        }
    }

    /// Exact rational NURBS torus (surface equation residual `< 1e-14`, outward normal).
    pub fn torus(center: [f64; 3], axis: [f64; 3], major_r: f64, minor_r: f64) -> Self {
        let c = Vec3d::from_array(center);
        let z = Vec3d::from_array(axis).normalize();
        let (x, y) = ortho_basis_d(z);
        let s = std::f64::consts::FRAC_1_SQRT_2;

        let cx = [1.0, 1.0, 0.0, -1.0, -1.0, -1.0, 0.0, 1.0, 1.0];
        let cy = [0.0, 1.0, 1.0, 1.0, 0.0, -1.0, -1.0, -1.0, 0.0];
        let wc = [1.0, s, 1.0, s, 1.0, s, 1.0, s, 1.0];

        let nu = 9;
        let nv = 9;
        let mut cps = Vec::with_capacity(nu * nv);
        let mut ws = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            let radial = x.scale(cx[i]).add(y.scale(cy[i]));
            for j in 0..nv {
                let r_j = major_r + minor_r * cx[j];
                let z_j = minor_r * cy[j];
                let p = c.add(radial.scale(r_j)).add(z.scale(z_j));
                cps.push(p.to_array());
                ws.push(wc[i] * wc[j]);
            }
        }
        let k9 = vec![
            0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
        ];
        Self {
            degree_u: 2,
            degree_v: 2,
            knots_u: k9.clone(),
            knots_v: k9,
            nu,
            nv,
            control_points: cps,
            weights: ws,
        }
    }

    /// Ruled / cubic lofted NURBS surface interpolating a sequence of cross-section curves.
    /// Passes smoothly through every input curve (`S(u, v_k) == curves[k](u)`).
    pub fn loft_curves(curves: &[NurbsCurve]) -> Result<Self, String> {
        let nv = curves.len();
        if nv < 2 {
            return Err("loft_curves requires at least 2 curves".into());
        }
        let compat = make_curves_compatible(curves)?;
        let deg_u = compat[0].degree;
        let knots_u = compat[0].knots.clone();
        let nu = compat[0].control_points.len();

        // Compute average chord-length v-parameters across corresponding control points
        let mut v_params = vec![0.0f64; nv];
        if nv == 2 {
            v_params[1] = 1.0;
        } else {
            let mut chord_sum = vec![0.0f64; nv];
            for i in 0..nu {
                let col: Vec<[f64; 3]> = compat.iter().map(|c| c.control_points[i]).collect();
                let cp = chord_length_params(&col);
                for k in 0..nv {
                    chord_sum[k] += cp[k];
                }
            }
            for k in 0..nv {
                v_params[k] = chord_sum[k] / nu as f64;
            }
            v_params[0] = 0.0;
            v_params[nv - 1] = 1.0;
        }

        let deg_v = (nv - 1).min(3);
        let knots_v = averaging_knots(&v_params, deg_v);

        let mut control_points = vec![[0.0; 3]; nu * nv];
        let mut weights = vec![1.0; nu * nv];

        if nv == 2 {
            for i in 0..nu {
                for j in 0..nv {
                    control_points[i * nv + j] = compat[j].control_points[i];
                    weights[i * nv + j] = compat[j].weights[i];
                }
            }
        } else {
            for i in 0..nu {
                let col_pts: Vec<[f64; 3]> = compat.iter().map(|c| c.control_points[i]).collect();
                let col_w: Vec<f64> = compat.iter().map(|c| c.weights[i]).collect();
                let interp =
                    NurbsCurve::interpolate_homogeneous(&col_pts, &col_w, &v_params, deg_v)?;
                for j in 0..nv {
                    control_points[i * nv + j] = interp.control_points[j];
                    weights[i * nv + j] = interp.weights[j];
                }
            }
        }

        Ok(Self {
            degree_u: deg_u,
            degree_v: deg_v,
            knots_u,
            knots_v,
            nu,
            nv,
            control_points,
            weights,
        })
    }

    /// Bilinearly blended Coons patch spanning 4 boundary curves:
    /// - `c_u0(u)`: `v = 0` (`P00 -> P10`)
    /// - `c_u1(u)`: `v = 1` (`P01 -> P11`)
    /// - `c_v0(v)`: `u = 0` (`P00 -> P01`)
    /// - `c_v1(v)`: `u = 1` (`P10 -> P11`)
    pub fn coons_patch(
        c_u0: &NurbsCurve,
        c_u1: &NurbsCurve,
        c_v0: &NurbsCurve,
        c_v1: &NurbsCurve,
    ) -> Result<Self, String> {
        let u_pair = make_curves_compatible(&[c_u0.clone(), c_u1.clone()])?;
        let v_pair = make_curves_compatible(&[c_v0.clone(), c_v1.clone()])?;

        let u0 = &u_pair[0];
        let u1 = &u_pair[1];
        let v0 = &v_pair[0];
        let v1 = &v_pair[1];

        let p00 = Vec3d::from_array(u0.eval(0.0));
        let p10 = Vec3d::from_array(u0.eval(1.0));
        let p01 = Vec3d::from_array(u1.eval(0.0));
        let p11 = Vec3d::from_array(u1.eval(1.0));

        let any_rational =
            u0.is_rational() || u1.is_rational() || v0.is_rational() || v1.is_rational();

        if !any_rational {
            // Exact Marsden-identity Greville Coons patch (machine precision on all 4 boundaries!)
            let nu = u0.control_points.len();
            let nv = v0.control_points.len();
            let g_u = greville_abscissae(&u0.knots, u0.degree, nu);
            let g_v = greville_abscissae(&v0.knots, v0.degree, nv);

            let mut cps = Vec::with_capacity(nu * nv);
            for (i, &gu) in g_u.iter().enumerate() {
                let a = Vec3d::from_array(u0.control_points[i]);
                let b = Vec3d::from_array(u1.control_points[i]);
                for (j, &gv) in g_v.iter().enumerate() {
                    let c = Vec3d::from_array(v0.control_points[j]);
                    let d = Vec3d::from_array(v1.control_points[j]);
                    let bilin = p00
                        .scale((1.0 - gu) * (1.0 - gv))
                        .add(p10.scale(gu * (1.0 - gv)))
                        .add(p01.scale((1.0 - gu) * gv))
                        .add(p11.scale(gu * gv));
                    let pt = a
                        .scale(1.0 - gv)
                        .add(b.scale(gv))
                        .add(c.scale(1.0 - gu))
                        .add(d.scale(gu))
                        .sub(bilin);
                    cps.push(pt.to_array());
                }
            }
            return Ok(Self {
                degree_u: u0.degree,
                degree_v: v0.degree,
                knots_u: u0.knots.clone(),
                knots_v: v0.knots.clone(),
                nu,
                nv,
                control_points: cps,
                weights: vec![1.0; nu * nv],
            });
        }

        // General rational boundary case: dense bicubic tensor-product interpolation of exact Coons surface
        let nu = u0.control_points.len().max(9);
        let nv = v0.control_points.len().max(9);
        let us: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
        let vs: Vec<f64> = (0..nv).map(|j| j as f64 / (nv - 1) as f64).collect();
        let mut grid = vec![[0.0; 3]; nu * nv];
        for (i, &uu) in us.iter().enumerate() {
            let cu0 = Vec3d::from_array(u0.eval(uu));
            let cu1 = Vec3d::from_array(u1.eval(uu));
            for (j, &vv) in vs.iter().enumerate() {
                let cv0 = Vec3d::from_array(v0.eval(vv));
                let cv1 = Vec3d::from_array(v1.eval(vv));
                let bilin = p00
                    .scale((1.0 - uu) * (1.0 - vv))
                    .add(p10.scale(uu * (1.0 - vv)))
                    .add(p01.scale((1.0 - uu) * vv))
                    .add(p11.scale(uu * vv));
                let pt = cu0
                    .scale(1.0 - vv)
                    .add(cu1.scale(vv))
                    .add(cv0.scale(1.0 - uu))
                    .add(cv1.scale(uu))
                    .sub(bilin);
                grid[i * nv + j] = pt.to_array();
            }
        }
        interpolate_surface_grid(&grid, nu, nv, &us, &vs, 3, 3)
    }
}

/// Make a slice of NURBS curves share identical `[0, 1]` domain, degree, and knot vector.
fn make_curves_compatible(curves: &[NurbsCurve]) -> Result<Vec<NurbsCurve>, String> {
    if curves.is_empty() {
        return Err("empty curve slice".into());
    }
    let norm: Vec<NurbsCurve> = curves.iter().map(|c| c.normalized_domain()).collect();

    // Fast path: all curves already have identical degree and knots
    let same_struct = norm.iter().all(|c| {
        c.degree == norm[0].degree
            && c.knots.len() == norm[0].knots.len()
            && c.knots
                .iter()
                .zip(norm[0].knots.iter())
                .all(|(a, b)| (a - b).abs() < 1e-11)
    });
    if same_struct {
        return Ok(norm);
    }

    // If degrees match, unify knot vectors via exact Boehm knot insertion!
    let same_deg = norm.iter().all(|c| c.degree == norm[0].degree);
    if same_deg {
        let mut union_knots: Vec<(f64, usize)> = Vec::new();
        for c in &norm {
            let (mults, uniq) = compress_knots(&c.knots);
            for (&u, &m) in uniq.iter().zip(mults.iter()) {
                if let Some(entry) = union_knots.iter_mut().find(|(k, _)| (*k - u).abs() < 1e-11) {
                    entry.1 = entry.1.max(m);
                } else {
                    union_knots.push((u, m));
                }
            }
        }
        union_knots.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut out = Vec::with_capacity(norm.len());
        for c in norm {
            let mut cur = c;
            let (cm, cu) = compress_knots(&cur.knots);
            for &(u, target_m) in &union_knots {
                let have = cu
                    .iter()
                    .zip(cm.iter())
                    .find(|&(&ku, _)| (ku - u).abs() < 1e-11)
                    .map(|(_, &m)| m)
                    .unwrap_or(0);
                for _ in have..target_m {
                    cur = cur.knot_insert(u)?;
                }
            }
            out.push(cur);
        }
        return Ok(out);
    }

    // Heterogeneous degrees: resample each curve onto a shared cubic B-spline grid
    let target_deg = norm.iter().map(|c| c.degree).max().unwrap_or(3).min(3);
    let n_pts = norm
        .iter()
        .map(|c| c.control_points.len())
        .max()
        .unwrap_or(4)
        .max(target_deg + 1)
        .max(9);
    let us: Vec<f64> = (0..n_pts).map(|i| i as f64 / (n_pts - 1) as f64).collect();
    let mut out = Vec::with_capacity(norm.len());
    for c in &norm {
        let pts: Vec<[f64; 3]> = us.iter().map(|&u| c.eval(u)).collect();
        let ws = vec![1.0; n_pts];
        out.push(NurbsCurve::interpolate_homogeneous(
            &pts, &ws, &us, target_deg,
        )?);
    }
    Ok(out)
}

fn interpolate_surface_grid(
    grid: &[[f64; 3]],
    nu: usize,
    nv: usize,
    us: &[f64],
    vs: &[f64],
    deg_u: usize,
    deg_v: usize,
) -> Result<NurbsSurface, String> {
    let du = deg_u.min(nu - 1).max(1);
    let dv = deg_v.min(nv - 1).max(1);
    let ku = averaging_knots(us, du);
    let kv = averaging_knots(vs, dv);
    let mu = collocation_matrix(us, &ku, du, nu);
    let mv = collocation_matrix(vs, &kv, dv, nv);

    // Step 1: solve along U for each V column
    let mut r_grid = vec![[0.0; 3]; nu * nv];
    for j in 0..nv {
        let mut bx = vec![0.0; nu];
        let mut by = vec![0.0; nu];
        let mut bz = vec![0.0; nu];
        for i in 0..nu {
            let p = grid[i * nv + j];
            bx[i] = p[0];
            by[i] = p[1];
            bz[i] = p[2];
        }
        let sx = solve_linear_system(&mu, &bx)?;
        let sy = solve_linear_system(&mu, &by)?;
        let sz = solve_linear_system(&mu, &bz)?;
        for i in 0..nu {
            r_grid[i * nv + j] = [sx[i], sy[i], sz[i]];
        }
    }
    // Step 2: solve along V for each U row
    let mut cps = vec![[0.0; 3]; nu * nv];
    for i in 0..nu {
        let mut bx = vec![0.0; nv];
        let mut by = vec![0.0; nv];
        let mut bz = vec![0.0; nv];
        for j in 0..nv {
            let p = r_grid[i * nv + j];
            bx[j] = p[0];
            by[j] = p[1];
            bz[j] = p[2];
        }
        let sx = solve_linear_system(&mv, &bx)?;
        let sy = solve_linear_system(&mv, &by)?;
        let sz = solve_linear_system(&mv, &bz)?;
        for j in 0..nv {
            cps[i * nv + j] = [sx[j], sy[j], sz[j]];
        }
    }

    Ok(NurbsSurface {
        degree_u: du,
        degree_v: dv,
        knots_u: ku,
        knots_v: kv,
        nu,
        nv,
        control_points: cps,
        weights: vec![1.0; nu * nv],
    })
}

// ============================================================================
// Trimmed NURBS Face + Curvature-Adaptive Constrained Delaunay Tessellation
// ============================================================================

/// 2D parametric UV trimming loop on a `NurbsSurface`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrimLoop2D {
    pub points_uv: Vec<[f64; 2]>,
    pub is_outer: bool,
}

impl TrimLoop2D {
    pub fn rect(u0: f64, u1: f64, v0: f64, v1: f64, is_outer: bool) -> Self {
        Self {
            points_uv: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
            is_outer,
        }
    }

    pub fn circle(
        center_u: f64,
        center_v: f64,
        radius_u: f64,
        radius_v: f64,
        segments: usize,
        is_outer: bool,
    ) -> Self {
        let n = segments.max(8);
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let a = TAU * (i as f64 / n as f64);
            pts.push([center_u + radius_u * a.cos(), center_v + radius_v * a.sin()]);
        }
        Self {
            points_uv: pts,
            is_outer,
        }
    }

    pub fn polygon(points_uv: Vec<[f64; 2]>, is_outer: bool) -> Self {
        Self {
            points_uv,
            is_outer,
        }
    }

    /// Point-in-polygon classification in 2D UV space (even-odd ray cast + boundary tolerance).
    pub fn contains_point(&self, u: f64, v: f64) -> bool {
        let n = self.points_uv.len();
        if n < 3 {
            return false;
        }
        // Check boundary proximity first
        for i in 0..n {
            let a = self.points_uv[i];
            let b = self.points_uv[(i + 1) % n];
            if point_seg_dist_2d([u, v], a, b) < 1e-10 {
                return true;
            }
        }
        let mut inside = false;
        let mut j = n - 1;
        for i in 0..n {
            let pi = self.points_uv[i];
            let pj = self.points_uv[j];
            if ((pi[1] > v) != (pj[1] > v))
                && (u < (pj[0] - pi[0]) * (v - pi[1]) / (pj[1] - pi[1]) + pi[0])
            {
                inside = !inside;
            }
            j = i;
        }
        inside
    }

    /// Strict interior check (excludes boundary within `eps`).
    pub fn strictly_contains_point(&self, u: f64, v: f64, eps: f64) -> bool {
        let n = self.points_uv.len();
        if n < 3 {
            return false;
        }
        for i in 0..n {
            let a = self.points_uv[i];
            let b = self.points_uv[(i + 1) % n];
            if point_seg_dist_2d([u, v], a, b) <= eps {
                return false;
            }
        }
        self.contains_point(u, v)
    }
}

/// A trimmed NURBS B-rep face with semantic naming, outer loop, optional inner cutout loops, and RGB color.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrimmedNurbsFace {
    pub face_path: String,
    pub surface: NurbsSurface,
    pub outer_loop: TrimLoop2D,
    pub inner_loops: Vec<TrimLoop2D>,
    pub color_rgb: [f32; 3],
    pub is_inward: bool,
}

/// Detailed tessellation result retaining exact UV coordinates and ordered boundary vertex rings
/// so thick trimmed-NURBS shells can be stitched into 100% watertight manifold solids.
#[derive(Debug, Clone)]
pub struct TrimmedTessellation {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub uvs: Vec<[f64; 2]>,
    pub triangles: Vec<[u32; 3]>,
    pub outer_ring: Vec<u32>,
    pub inner_rings: Vec<Vec<u32>>,
}

impl TrimmedNurbsFace {
    /// Returns `true` if `(u, v)` lies inside `outer_loop` and NOT strictly inside any `inner_loops`.
    pub fn contains_uv(&self, u: f64, v: f64) -> bool {
        if !self.outer_loop.contains_point(u, v) {
            return false;
        }
        for hole in &self.inner_loops {
            if hole.strictly_contains_point(u, v, 1e-9) {
                return false;
            }
        }
        true
    }

    /// Adaptive curvature-driven tessellation returning `(positions, normals, triangles)`
    /// cleanly respecting both outer and inner trim cutouts.
    pub fn tessellate(&self, chord_tol_mm: f64) -> (Vec<Vec3>, Vec<Vec3>, Vec<[u32; 3]>) {
        let t = self.tessellate_detailed(chord_tol_mm);
        (t.positions, t.normals, t.triangles)
    }

    /// Detailed adaptive tessellation exposing UV parameters and boundary rings for watertight shell stitching.
    pub fn tessellate_detailed(&self, chord_tol_mm: f64) -> TrimmedTessellation {
        let tol = chord_tol_mm.clamp(1e-3, 5.0);
        let (u0, u1) = self.surface.domain_u();
        let (v0, v1) = self.surface.domain_v();

        // 1. Adaptive 1D subdivision in U and V driven by 3D midpoint chord error
        let u_vals = adaptive_param_grid(u0, u1, 6, 48, |ua, ub| {
            let um = 0.5 * (ua + ub);
            let mut max_err = 0.0f64;
            for k in 0..=4 {
                let v = v0 + (v1 - v0) * (k as f64 / 4.0);
                let pa = Vec3d::from_array(self.surface.eval(ua, v));
                let pb = Vec3d::from_array(self.surface.eval(ub, v));
                let pm = Vec3d::from_array(self.surface.eval(um, v));
                max_err = max_err.max(pm.dist(pa.lerp(pb, 0.5)));
            }
            max_err > tol
        });
        let v_vals = adaptive_param_grid(v0, v1, 6, 48, |va, vb| {
            let vm = 0.5 * (va + vb);
            let mut max_err = 0.0f64;
            for k in 0..=4 {
                let u = u0 + (u1 - u0) * (k as f64 / 4.0);
                let pa = Vec3d::from_array(self.surface.eval(u, va));
                let pb = Vec3d::from_array(self.surface.eval(u, vb));
                let pm = Vec3d::from_array(self.surface.eval(u, vm));
                max_err = max_err.max(pm.dist(pa.lerp(pb, 0.5)));
            }
            max_err > tol
        });

        // Fast path: untrimmed full rectangular domain -> structured quad mesh
        if self.inner_loops.is_empty() && is_full_domain_rect(&self.outer_loop, u0, u1, v0, v1) {
            return self.tessellate_structured_rect(&u_vals, &v_vals);
        }

        // General trimmed path: Constrained Delaunay Triangulation in normalized UV space
        let du_span = (u1 - u0).max(1e-12);
        let dv_span = (v1 - v0).max(1e-12);

        let subdivide_loop = |lp: &TrimLoop2D, target_seg_len: f64| -> Vec<[f64; 2]> {
            let n = lp.points_uv.len();
            let mut out = Vec::new();
            for i in 0..n {
                let a = lp.points_uv[i];
                let b = lp.points_uv[(i + 1) % n];
                let p_a = Vec3d::from_array(self.surface.eval(a[0], a[1]));
                let p_b = Vec3d::from_array(self.surface.eval(b[0], b[1]));
                let p_m =
                    Vec3d::from_array(self.surface.eval(0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])));
                let chord_err = p_m.dist(p_a.lerp(p_b, 0.5));
                let len3d = p_a.dist(p_b);
                let by_len = (len3d / target_seg_len.max(0.5)).ceil() as usize;
                let by_curv = if chord_err > tol {
                    ((chord_err / tol).sqrt().ceil() as usize).clamp(2, 16)
                } else {
                    1
                };
                let segs = by_len.max(by_curv).clamp(1, 24);
                for s in 0..segs {
                    let t = s as f64 / segs as f64;
                    out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
                }
            }
            out
        };

        // Estimate characteristic 3D span for boundary subdivision step
        let diag3d = Vec3d::from_array(self.surface.eval(u0, v0))
            .dist(Vec3d::from_array(self.surface.eval(u1, v1)))
            .max(1.0);
        let target_edge = (diag3d / 14.0).clamp(1.0, 6.0);

        let outer_uv = subdivide_loop(&self.outer_loop, target_edge);
        let inner_uvs: Vec<Vec<[f64; 2]>> = self
            .inner_loops
            .iter()
            .map(|h| subdivide_loop(h, target_edge * 0.6))
            .collect();

        // Collect all UV points + constrained boundary edges
        let mut pts_uv: Vec<[f64; 2]> = Vec::new();
        let mut constraints: Vec<(usize, usize)> = Vec::new();

        let outer_start = pts_uv.len();
        pts_uv.extend_from_slice(&outer_uv);
        let outer_ring: Vec<u32> = (outer_start..pts_uv.len()).map(|i| i as u32).collect();
        for i in 0..outer_uv.len() {
            constraints.push((outer_start + i, outer_start + (i + 1) % outer_uv.len()));
        }

        let mut inner_rings = Vec::with_capacity(inner_uvs.len());
        for ring in &inner_uvs {
            let start = pts_uv.len();
            pts_uv.extend_from_slice(ring);
            inner_rings.push((start..pts_uv.len()).map(|i| i as u32).collect());
            for i in 0..ring.len() {
                constraints.push((start + i, start + (i + 1) % ring.len()));
            }
        }

        // Minimum UV clearance so interior Steiner points don't create sliver triangles next to trim edges
        let min_clear_norm = 0.018;
        let to_norm =
            |uv: [f64; 2]| -> [f64; 2] { [(uv[0] - u0) / du_span, (uv[1] - v0) / dv_span] };

        let mut norm_segs: Vec<([f64; 2], [f64; 2])> = Vec::with_capacity(constraints.len());
        for &(a, b) in &constraints {
            norm_segs.push((to_norm(pts_uv[a]), to_norm(pts_uv[b])));
        }

        // Add interior adaptive grid points strictly inside the trimmed domain
        for &u in &u_vals {
            for &v in &v_vals {
                if !self.contains_uv(u, v) {
                    continue;
                }
                let np = to_norm([u, v]);
                let near_boundary = norm_segs
                    .iter()
                    .any(|&(sa, sb)| point_seg_dist_2d(np, sa, sb) < min_clear_norm);
                if !near_boundary {
                    pts_uv.push([u, v]);
                }
            }
        }

        // Run Constrained Delaunay Triangulation in normalized UV space
        let pts_norm: Vec<[f64; 2]> = pts_uv.iter().map(|&p| to_norm(p)).collect();
        let raw_tris = constrained_delaunay_2d(&pts_norm, &constraints);

        // Filter triangles to those whose centroid lies strictly inside the trimmed UV region
        let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(raw_tris.len());
        for [a, b, c] in raw_tris {
            let pa = pts_uv[a];
            let pb = pts_uv[b];
            let pc = pts_uv[c];
            let cu = (pa[0] + pb[0] + pc[0]) / 3.0;
            let cv = (pa[1] + pb[1] + pc[1]) / 3.0;
            if !self.contains_uv(cu, cv) {
                continue;
            }
            // Also verify edge midpoints don't cross deep into any hole
            let mid_ok = [
                [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1])],
                [0.5 * (pb[0] + pc[0]), 0.5 * (pb[1] + pc[1])],
                [0.5 * (pc[0] + pa[0]), 0.5 * (pc[1] + pa[1])],
            ]
            .iter()
            .all(|m| {
                !self
                    .inner_loops
                    .iter()
                    .any(|h| h.strictly_contains_point(m[0], m[1], 1e-6))
            });
            if !mid_ok {
                continue;
            }
            // Ensure CCW in UV space, then apply is_inward flip
            let area = orient2d(pa, pb, pc);
            let mut tri = if area >= 0.0 {
                [a as u32, b as u32, c as u32]
            } else {
                [a as u32, c as u32, b as u32]
            };
            if self.is_inward {
                tri.swap(1, 2);
            }
            triangles.push(tri);
        }

        let mut positions = Vec::with_capacity(pts_uv.len());
        let mut normals = Vec::with_capacity(pts_uv.len());
        for &[u, v] in &pts_uv {
            let p = Vec3d::from_array(self.surface.eval(u, v)).to_vec3();
            let mut n = Vec3d::from_array(self.surface.normal(u, v));
            if self.is_inward {
                n = n.scale(-1.0);
            }
            positions.push(p);
            normals.push(n.to_vec3());
        }

        TrimmedTessellation {
            positions,
            normals,
            uvs: pts_uv,
            triangles,
            outer_ring,
            inner_rings,
        }
    }

    fn tessellate_structured_rect(&self, u_vals: &[f64], v_vals: &[f64]) -> TrimmedTessellation {
        let nu = u_vals.len();
        let nv = v_vals.len();
        let mut positions = Vec::with_capacity(nu * nv);
        let mut normals = Vec::with_capacity(nu * nv);
        let mut uvs = Vec::with_capacity(nu * nv);

        for &u in u_vals {
            for &v in v_vals {
                let p = Vec3d::from_array(self.surface.eval(u, v)).to_vec3();
                let mut n = Vec3d::from_array(self.surface.normal(u, v));
                if self.is_inward {
                    n = n.scale(-1.0);
                }
                positions.push(p);
                normals.push(n.to_vec3());
                uvs.push([u, v]);
            }
        }

        let idx = |i: usize, j: usize| -> u32 { (i * nv + j) as u32 };
        let mut triangles = Vec::with_capacity((nu - 1) * (nv - 1) * 2);
        for i in 0..(nu - 1) {
            for j in 0..(nv - 1) {
                let a = idx(i, j);
                let b = idx(i + 1, j);
                let c = idx(i + 1, j + 1);
                let d = idx(i, j + 1);
                if self.is_inward {
                    triangles.push([a, c, b]);
                    triangles.push([a, d, c]);
                } else {
                    triangles.push([a, b, c]);
                    triangles.push([a, c, d]);
                }
            }
        }

        // CCW perimeter ring around the structured grid
        let mut outer_ring = Vec::with_capacity(2 * (nu + nv) - 4);
        for i in 0..nu {
            outer_ring.push(idx(i, 0));
        }
        for j in 1..nv {
            outer_ring.push(idx(nu - 1, j));
        }
        for i in (0..(nu - 1)).rev() {
            outer_ring.push(idx(i, nv - 1));
        }
        for j in (1..(nv - 1)).rev() {
            outer_ring.push(idx(0, j));
        }

        TrimmedTessellation {
            positions,
            normals,
            uvs,
            triangles,
            outer_ring,
            inner_rings: Vec::new(),
        }
    }
}

fn is_full_domain_rect(lp: &TrimLoop2D, u0: f64, u1: f64, v0: f64, v1: f64) -> bool {
    if lp.points_uv.len() != 4 {
        return false;
    }
    let eps = 1e-6;
    let corners = [[u0, v0], [u1, v0], [u1, v1], [u0, v1]];
    corners.iter().all(|c| {
        lp.points_uv
            .iter()
            .any(|p| (p[0] - c[0]).abs() < eps && (p[1] - c[1]).abs() < eps)
    })
}

fn adaptive_param_grid<F: Fn(f64, f64) -> bool>(
    t0: f64,
    t1: f64,
    min_segs: usize,
    max_segs: usize,
    needs_split: F,
) -> Vec<f64> {
    let mut vals: Vec<f64> = (0..=min_segs)
        .map(|i| t0 + (t1 - t0) * (i as f64 / min_segs as f64))
        .collect();
    for _ in 0..6 {
        if vals.len() > max_segs {
            break;
        }
        let mut next = Vec::with_capacity(vals.len() * 2);
        let mut changed = false;
        for w in vals.windows(2) {
            next.push(w[0]);
            if next.len() + 1 < max_segs && needs_split(w[0], w[1]) {
                next.push(0.5 * (w[0] + w[1]));
                changed = true;
            }
        }
        next.push(*vals.last().unwrap());
        vals = next;
        if !changed {
            break;
        }
    }
    vals
}

// ============================================================================
// General Surface–Surface Marching Intersection (SSI)
// ============================================================================

/// Traced 3D surface–surface intersection curve with matched `(u, v)` preimages on both surfaces.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IntersectionCurve {
    pub points_3d: Vec<[f64; 3]>,
    pub uv1: Vec<[f64; 2]>,
    pub uv2: Vec<[f64; 2]>,
    pub is_closed: bool,
}

#[derive(Clone, Copy)]
struct SsiDomain {
    u1: (f64, f64),
    v1: (f64, f64),
    u2: (f64, f64),
    v2: (f64, f64),
    per_u1: bool,
    per_v1: bool,
    per_u2: bool,
    per_v2: bool,
}

impl SsiDomain {
    fn from_surfaces(s1: &NurbsSurface, s2: &NurbsSurface) -> Self {
        Self {
            u1: s1.domain_u(),
            v1: s1.domain_v(),
            u2: s2.domain_u(),
            v2: s2.domain_v(),
            per_u1: s1.is_periodic_u(),
            per_v1: s1.is_periodic_v(),
            per_u2: s2.is_periodic_u(),
            per_v2: s2.is_periodic_v(),
        }
    }

    fn wrap_or_clamp(&self, q: [f64; 4]) -> ([f64; 4], bool) {
        let mut out = q;
        let mut hit_bound = false;
        let adjust = |val: f64, (lo, hi): (f64, f64), periodic: bool, hit: &mut bool| -> f64 {
            if periodic {
                let span = (hi - lo).max(1e-12);
                lo + (val - lo).rem_euclid(span)
            } else if val < lo {
                *hit = true;
                lo
            } else if val > hi {
                *hit = true;
                hi
            } else {
                val
            }
        };
        out[0] = adjust(out[0], self.u1, self.per_u1, &mut hit_bound);
        out[1] = adjust(out[1], self.v1, self.per_v1, &mut hit_bound);
        out[2] = adjust(out[2], self.u2, self.per_u2, &mut hit_bound);
        out[3] = adjust(out[3], self.v2, self.per_v2, &mut hit_bound);
        (out, hit_bound)
    }

    fn is_strictly_outside(&self, q: [f64; 4], margin: f64) -> bool {
        let out_of = |val: f64, (lo, hi): (f64, f64), periodic: bool| -> bool {
            !periodic && (val < lo - margin || val > hi + margin)
        };
        out_of(q[0], self.u1, self.per_u1)
            || out_of(q[1], self.v1, self.per_v1)
            || out_of(q[2], self.u2, self.per_u2)
            || out_of(q[3], self.v2, self.per_v2)
    }
}

/// General Surface–Surface Marching Intersection (SSI):
/// 1. Coarse AABB grid subdivision & triangle-pair crossing detection to discover all branch seeds.
/// 2. 4-variable damped Gauss-Newton/LM projection onto `S1(u1, v1) = S2(u2, v2)`.
/// 3. Predictor-corrector tangent marching along `t = normalize(n1 × n2)` with step adaptation,
///    periodic seam wrapping, exact domain boundary stopping, loop closure, and deduplication.
pub fn intersect_surfaces(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    tol: f64,
) -> Vec<IntersectionCurve> {
    let tol = tol.clamp(1e-9, 1e-1);
    let dom = SsiDomain::from_surfaces(s1, s2);

    // Compute scale from smaller surface diagonal
    let (mn1, mx1) = s1.aabb();
    let (mn2, mx2) = s2.aabb();
    let diag1 = Vec3d::from_array(mn1).dist(Vec3d::from_array(mx1));
    let diag2 = Vec3d::from_array(mn2).dist(Vec3d::from_array(mx2));
    let char_scale = diag1.min(diag2).max(1.0);
    let step_init = (char_scale * 0.025).clamp(0.15, 2.0);
    let step_min = (step_init * 0.04).max(1e-3);
    let step_max = step_init * 2.2;

    // 1. Coarse grid discretization + AABB overlap + triangle-triangle crossing seeds
    let n_grid = 20usize;
    let grid1 = sample_surface_grid(s1, n_grid);
    let grid2 = sample_surface_grid(s2, n_grid);

    let cells1 = build_cell_aabbs(&grid1, n_grid, 1e-3);
    let cells2 = build_cell_aabbs(&grid2, n_grid, 1e-3);

    let mut raw_seeds: Vec<[f64; 4]> = Vec::new();
    for c1 in &cells1 {
        for c2 in &cells2 {
            if !aabb_overlap(c1.mn, c1.mx, c2.mn, c2.mx) {
                continue;
            }
            // Test the 2x2 triangle pairs for exact crossing
            for t1 in &c1.tris {
                for t2 in &c2.tris {
                    if let Some((uv1, uv2)) = tri_tri_crossing_uv(t1, t2) {
                        raw_seeds.push([uv1[0], uv1[1], uv2[0], uv2[1]]);
                    }
                }
            }
        }
    }

    // Project candidate seeds onto S1(u1,v1) = S2(u2,v2)
    let mut converged_seeds: Vec<([f64; 4], Vec3d)> = Vec::new();
    for seed in raw_seeds {
        if let Some((q, pt)) = ssi_project_point(s1, s2, &dom, seed, tol * 0.25) {
            // Quick seed cluster thinning to avoid redundant work
            if converged_seeds
                .iter()
                .all(|(_, p)| p.dist(pt) > step_init * 0.4)
            {
                converged_seeds.push((q, pt));
            }
        }
    }

    // 2. Trace each distinct intersection branch with deduplication
    let mut curves: Vec<IntersectionCurve> = Vec::new();
    for (seed_q, seed_p) in converged_seeds {
        if point_near_any_curve(seed_p, &curves, step_init * 1.6) {
            continue;
        }
        if let Some(curve) = ssi_trace_branch(
            s1, s2, &dom, seed_q, step_init, step_min, step_max, tol, &curves,
        ) && curve.points_3d.len() >= 3
        {
            curves.push(curve);
        }
    }

    curves
}

#[derive(Clone, Copy)]
struct GridSample {
    pos: Vec3d,
    uv: [f64; 2],
}

#[derive(Clone, Copy)]
struct TriPatch {
    p: [Vec3d; 3],
    uv: [[f64; 2]; 3],
}

struct CellPatch {
    mn: [f64; 3],
    mx: [f64; 3],
    tris: [TriPatch; 2],
}

fn sample_surface_grid(s: &NurbsSurface, n: usize) -> Vec<GridSample> {
    let (u0, u1) = s.domain_u();
    let (v0, v1) = s.domain_v();
    let mut out = Vec::with_capacity((n + 1) * (n + 1));
    for i in 0..=n {
        let u = u0 + (u1 - u0) * (i as f64 / n as f64);
        for j in 0..=n {
            let v = v0 + (v1 - v0) * (j as f64 / n as f64);
            out.push(GridSample {
                pos: Vec3d::from_array(s.eval(u, v)),
                uv: [u, v],
            });
        }
    }
    out
}

fn build_cell_aabbs(grid: &[GridSample], n: usize, pad: f64) -> Vec<CellPatch> {
    let stride = n + 1;
    let mut cells = Vec::with_capacity(n * n);
    for i in 0..n {
        for j in 0..n {
            let g00 = grid[i * stride + j];
            let g10 = grid[(i + 1) * stride + j];
            let g11 = grid[(i + 1) * stride + (j + 1)];
            let g01 = grid[i * stride + (j + 1)];
            let mut mn = [f64::INFINITY; 3];
            let mut mx = [f64::NEG_INFINITY; 3];
            for g in [g00, g10, g11, g01] {
                let a = g.pos.to_array();
                for k in 0..3 {
                    mn[k] = mn[k].min(a[k] - pad);
                    mx[k] = mx[k].max(a[k] + pad);
                }
            }
            cells.push(CellPatch {
                mn,
                mx,
                tris: [
                    TriPatch {
                        p: [g00.pos, g10.pos, g11.pos],
                        uv: [g00.uv, g10.uv, g11.uv],
                    },
                    TriPatch {
                        p: [g00.pos, g11.pos, g01.pos],
                        uv: [g00.uv, g11.uv, g01.uv],
                    },
                ],
            });
        }
    }
    cells
}

fn aabb_overlap(mn1: [f64; 3], mx1: [f64; 3], mn2: [f64; 3], mx2: [f64; 3]) -> bool {
    mn1[0] <= mx2[0]
        && mx1[0] >= mn2[0]
        && mn1[1] <= mx2[1]
        && mx1[1] >= mn2[1]
        && mn1[2] <= mx2[2]
        && mx1[2] >= mn2[2]
}

/// Fast edge-vs-triangle piercing test returning the interpolated `(uv1, uv2)` of a crossing.
fn tri_tri_crossing_uv(t1: &TriPatch, t2: &TriPatch) -> Option<([f64; 2], [f64; 2])> {
    if let Some((uv1, uv2)) = edges_pierce_tri(t1, t2) {
        return Some((uv1, uv2));
    }
    if let Some((uv2, uv1)) = edges_pierce_tri(t2, t1) {
        return Some((uv1, uv2));
    }
    None
}

fn edges_pierce_tri(src: &TriPatch, dst: &TriPatch) -> Option<([f64; 2], [f64; 2])> {
    let e1 = dst.p[1].sub(dst.p[0]);
    let e2 = dst.p[2].sub(dst.p[0]);
    let n = e1.cross(e2);
    if n.len_sq() < 1e-20 {
        return None;
    }
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        let p0 = src.p[a];
        let dir = src.p[b].sub(p0);
        let h = dir.cross(e2);
        let det = e1.dot(h);
        if det.abs() < 1e-14 {
            continue;
        }
        let inv = 1.0 / det;
        let s = p0.sub(dst.p[0]);
        let u = inv * s.dot(h);
        if !(-1e-6..=1.0 + 1e-6).contains(&u) {
            continue;
        }
        let q = s.cross(e1);
        let v = inv * dir.dot(q);
        if v < -1e-6 || u + v > 1.0 + 1e-6 {
            continue;
        }
        let t = inv * e2.dot(q);
        if (-1e-6..=1.0 + 1e-6).contains(&t) {
            let tc = t.clamp(0.0, 1.0);
            let uc = u.clamp(0.0, 1.0);
            let vc = v.clamp(0.0, 1.0 - uc);
            let w0 = 1.0 - uc - vc;
            let uv_src = [
                src.uv[a][0] + tc * (src.uv[b][0] - src.uv[a][0]),
                src.uv[a][1] + tc * (src.uv[b][1] - src.uv[a][1]),
            ];
            let uv_dst = [
                w0 * dst.uv[0][0] + uc * dst.uv[1][0] + vc * dst.uv[2][0],
                w0 * dst.uv[0][1] + uc * dst.uv[1][1] + vc * dst.uv[2][1],
            ];
            return Some((uv_src, uv_dst));
        }
    }
    None
}

/// Minimum-norm damped Gauss-Newton / Levenberg-Marquardt projection onto `S1(u1,v1) = S2(u2,v2)`.
fn ssi_project_point(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    dom: &SsiDomain,
    mut q: [f64; 4],
    tol: f64,
) -> Option<([f64; 4], Vec3d)> {
    let mut lambda = 1e-7;
    for _ in 0..40 {
        let (qc, _) = dom.wrap_or_clamp(q);
        q = qc;
        let (p1, u1, v1) = s1.eval_derivs(q[0], q[1]);
        let (p2, u2, v2) = s2.eval_derivs(q[2], q[3]);
        let f = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
        let err = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
        if err < tol {
            let mid = Vec3d::new(
                0.5 * (p1[0] + p2[0]),
                0.5 * (p1[1] + p2[1]),
                0.5 * (p1[2] + p2[2]),
            );
            return Some((q, mid));
        }
        // J is 3x4: cols = [u1, v1, -u2, -v2]
        let j = [
            [u1[0], v1[0], -u2[0], -v2[0]],
            [u1[1], v1[1], -u2[1], -v2[1]],
            [u1[2], v1[2], -u2[2], -v2[2]],
        ];
        // Normal equations M = J * J^T + lambda * I_3
        let mut m = [[0.0f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] =
                    j[r][0] * j[c][0] + j[r][1] * j[c][1] + j[r][2] * j[c][2] + j[r][3] * j[c][3];
            }
            m[r][r] += lambda;
        }
        let Some(y) = solve_3x3(m, [-f[0], -f[1], -f[2]]) else {
            lambda *= 10.0;
            continue;
        };
        let mut dq = [0.0f64; 4];
        for col in 0..4 {
            dq[col] = j[0][col] * y[0] + j[1][col] * y[1] + j[2][col] * y[2];
        }
        // Backtracking check
        let mut accepted = false;
        let mut alpha = 1.0;
        for _ in 0..6 {
            let cand_raw = [
                q[0] + alpha * dq[0],
                q[1] + alpha * dq[1],
                q[2] + alpha * dq[2],
                q[3] + alpha * dq[3],
            ];
            let (cand, _) = dom.wrap_or_clamp(cand_raw);
            let cp1 = s1.eval(cand[0], cand[1]);
            let cp2 = s2.eval(cand[2], cand[3]);
            let nerr = Vec3d::from_array(cp1).dist(Vec3d::from_array(cp2));
            if nerr < err {
                q = cand;
                lambda = (lambda * 0.5).max(1e-12);
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }
        if !accepted {
            lambda *= 10.0;
            if lambda > 1e6 {
                break;
            }
        }
    }
    let p1 = Vec3d::from_array(s1.eval(q[0], q[1]));
    let p2 = Vec3d::from_array(s2.eval(q[2], q[3]));
    if p1.dist(p2) <= tol * 4.0 {
        Some((q, p1.lerp(p2, 0.5)))
    } else {
        None
    }
}

/// Constrained 4x4 corrector solving `S1(u1,v1) - S2(u2,v2) = 0` AND
/// `(0.5*(S1+S2) - plane_pt) · plane_n = 0`.
#[allow(clippy::too_many_arguments)]
fn ssi_correct_on_plane(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    dom: &SsiDomain,
    mut q: [f64; 4],
    plane_pt: Vec3d,
    plane_n: Vec3d,
    tol: f64,
) -> Option<([f64; 4], Vec3d, bool)> {
    let mut hit_bound = false;
    for _ in 0..20 {
        let (qc, hb) = dom.wrap_or_clamp(q);
        q = qc;
        hit_bound |= hb;

        let (p1, u1, v1) = s1.eval_derivs(q[0], q[1]);
        let (p2, u2, v2) = s2.eval_derivs(q[2], q[3]);
        let mid = Vec3d::new(
            0.5 * (p1[0] + p2[0]),
            0.5 * (p1[1] + p2[1]),
            0.5 * (p1[2] + p2[2]),
        );
        let f = [
            p1[0] - p2[0],
            p1[1] - p2[1],
            p1[2] - p2[2],
            mid.sub(plane_pt).dot(plane_n),
        ];
        let surf_err = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
        if surf_err < tol && f[3].abs() < tol * 2.0 {
            return Some((q, mid, hit_bound));
        }

        let j = [
            [u1[0], v1[0], -u2[0], -v2[0]],
            [u1[1], v1[1], -u2[1], -v2[1]],
            [u1[2], v1[2], -u2[2], -v2[2]],
            [
                0.5 * Vec3d::from_array(u1).dot(plane_n),
                0.5 * Vec3d::from_array(v1).dot(plane_n),
                0.5 * Vec3d::from_array(u2).dot(plane_n),
                0.5 * Vec3d::from_array(v2).dot(plane_n),
            ],
        ];
        let Some(dq) = solve_4x4(j, [-f[0], -f[1], -f[2], -f[3]]) else {
            break;
        };
        let q_next = [q[0] + dq[0], q[1] + dq[1], q[2] + dq[2], q[3] + dq[3]];
        if dom.is_strictly_outside(q_next, 0.05) {
            return None;
        }
        q = q_next;
    }
    let (qc, hb) = dom.wrap_or_clamp(q);
    let p1 = Vec3d::from_array(s1.eval(qc[0], qc[1]));
    let p2 = Vec3d::from_array(s2.eval(qc[2], qc[3]));
    if p1.dist(p2) <= tol * 2.0 {
        Some((qc, p1.lerp(p2, 0.5), hit_bound || hb))
    } else {
        None
    }
}

/// Compute exact 3D unit tangent `t = ±normalize(n1 × n2)` and 4D parameter velocity `dq/ds`.
fn ssi_tangent(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    q: [f64; 4],
    dir_sign: f64,
    prev_tan: Option<Vec3d>,
) -> Option<(Vec3d, [f64; 4])> {
    let (_, u1, v1) = s1.eval_derivs(q[0], q[1]);
    let (_, u2, v2) = s2.eval_derivs(q[2], q[3]);
    let n1 = Vec3d::from_array(u1).cross(Vec3d::from_array(v1));
    let n2 = Vec3d::from_array(u2).cross(Vec3d::from_array(v2));
    if n1.len_sq() < 1e-22 || n2.len_sq() < 1e-22 {
        return None;
    }
    let cross = n1.normalize().cross(n2.normalize());
    if cross.len_sq() < 1e-14 {
        return None;
    }
    let mut t = cross.normalize().scale(dir_sign);
    if let Some(pt) = prev_tan
        && t.dot(pt) < 0.0
    {
        t = t.scale(-1.0);
    }

    let [du1, dv1] = solve_param_velocity(Vec3d::from_array(u1), Vec3d::from_array(v1), t)?;
    let [du2, dv2] = solve_param_velocity(Vec3d::from_array(u2), Vec3d::from_array(v2), t)?;
    Some((t, [du1, dv1, du2, dv2]))
}

fn solve_param_velocity(su: Vec3d, sv: Vec3d, t: Vec3d) -> Option<[f64; 2]> {
    let a = su.dot(su);
    let b = su.dot(sv);
    let c = sv.dot(sv);
    let det = a * c - b * b;
    if det.abs() < 1e-18 {
        return None;
    }
    let rhs0 = su.dot(t);
    let rhs1 = sv.dot(t);
    Some([(c * rhs0 - b * rhs1) / det, (-b * rhs0 + a * rhs1) / det])
}

#[allow(clippy::too_many_arguments)]
fn ssi_trace_branch(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    dom: &SsiDomain,
    seed_q: [f64; 4],
    step_init: f64,
    step_min: f64,
    step_max: f64,
    tol: f64,
    existing: &[IntersectionCurve],
) -> Option<IntersectionCurve> {
    let seed_p = Vec3d::from_array(s1.eval(seed_q[0], seed_q[1]))
        .lerp(Vec3d::from_array(s2.eval(seed_q[2], seed_q[3])), 0.5);

    let (fwd_pts, fwd_qs, is_closed) = ssi_march_one_way(
        s1, s2, dom, seed_q, seed_p, 1.0, step_init, step_min, step_max, tol, existing,
    );

    if is_closed {
        let points_3d = fwd_pts.iter().map(|p| p.to_array()).collect();
        let uv1 = fwd_qs.iter().map(|q| [q[0], q[1]]).collect();
        let uv2 = fwd_qs.iter().map(|q| [q[2], q[3]]).collect();
        return Some(IntersectionCurve {
            points_3d,
            uv1,
            uv2,
            is_closed: true,
        });
    }

    let (bwd_pts, bwd_qs, _) = ssi_march_one_way(
        s1, s2, dom, seed_q, seed_p, -1.0, step_init, step_min, step_max, tol, existing,
    );

    // Combine backward (reversed, excluding duplicate seed) + forward
    let mut all_pts = Vec::with_capacity(bwd_pts.len() + fwd_pts.len());
    let mut all_qs = Vec::with_capacity(bwd_qs.len() + fwd_qs.len());
    for i in (1..bwd_pts.len()).rev() {
        all_pts.push(bwd_pts[i]);
        all_qs.push(bwd_qs[i]);
    }
    all_pts.extend(fwd_pts);
    all_qs.extend(fwd_qs);

    if all_pts.len() < 2 {
        return None;
    }

    // Check if combined open ends actually meet (loop closure through start)
    let closed_ends = all_pts.len() >= 6
        && all_pts.first().unwrap().dist(*all_pts.last().unwrap()) < step_max * 1.3;
    if closed_ends {
        all_pts.push(all_pts[0]);
        all_qs.push(all_qs[0]);
    }

    Some(IntersectionCurve {
        points_3d: all_pts.iter().map(|p| p.to_array()).collect(),
        uv1: all_qs.iter().map(|q| [q[0], q[1]]).collect(),
        uv2: all_qs.iter().map(|q| [q[2], q[3]]).collect(),
        is_closed: closed_ends,
    })
}

#[allow(clippy::too_many_arguments)]
fn ssi_march_one_way(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    dom: &SsiDomain,
    start_q: [f64; 4],
    start_p: Vec3d,
    dir_sign: f64,
    step_init: f64,
    step_min: f64,
    step_max: f64,
    tol: f64,
    existing: &[IntersectionCurve],
) -> (Vec<Vec3d>, Vec<[f64; 4]>, bool) {
    let mut pts = vec![start_p];
    let mut qs = vec![start_q];
    let mut cur_q = start_q;
    let mut cur_p = start_p;
    let mut prev_tan: Option<Vec3d> = None;
    let mut ds = step_init;

    for step_idx in 0..800 {
        let Some((tan, dq_ds)) = ssi_tangent(s1, s2, cur_q, dir_sign, prev_tan) else {
            break;
        };

        // Check closure back to start_p after leaving start neighborhood
        if step_idx >= 5 {
            let to_start = start_p.sub(cur_p);
            let d_start = to_start.len();
            if d_start < ds * 1.45 && to_start.dot(tan) > 0.0 {
                pts.push(start_p);
                qs.push(start_q);
                return (pts, qs, true);
            }
        }

        let mut advanced = false;
        let mut hit_boundary = false;
        let mut local_ds = ds;

        for _ in 0..7 {
            let q_pred_raw = [
                cur_q[0] + local_ds * dq_ds[0],
                cur_q[1] + local_ds * dq_ds[1],
                cur_q[2] + local_ds * dq_ds[2],
                cur_q[3] + local_ds * dq_ds[3],
            ];
            let p_pred = cur_p.add(tan.scale(local_ds));
            if let Some((next_q, next_p, hb)) =
                ssi_correct_on_plane(s1, s2, dom, q_pred_raw, p_pred, tan, tol * 0.25)
            {
                let moved = next_p.dist(cur_p);
                if moved > step_min * 0.25 && next_p.sub(cur_p).dot(tan) > 0.0 {
                    // Check tangent turning angle for curvature adaptation
                    let turn_ok = match ssi_tangent(s1, s2, next_q, dir_sign, Some(tan)) {
                        Some((nt, _)) => nt.dot(tan) > 0.94 || local_ds <= step_min * 1.5,
                        None => true,
                    };
                    if turn_ok {
                        // Avoid marching into an already-traced curve
                        if step_idx > 2 && point_near_any_curve(next_p, existing, step_min * 1.5) {
                            return (pts, qs, false);
                        }
                        pts.push(next_p);
                        qs.push(next_q);
                        cur_q = next_q;
                        cur_p = next_p;
                        prev_tan = Some(tan);
                        hit_boundary = hb;
                        // Adapt step size smoothly
                        if let Some((nt, _)) = ssi_tangent(s1, s2, next_q, dir_sign, Some(tan)) {
                            if nt.dot(tan) > 0.996 {
                                ds = (local_ds * 1.25).min(step_max);
                            } else {
                                ds = local_ds;
                            }
                        }
                        advanced = true;
                        break;
                    }
                }
            }
            local_ds *= 0.5;
            if local_ds < step_min {
                break;
            }
        }

        if !advanced || hit_boundary {
            break;
        }
    }

    (pts, qs, false)
}

fn point_near_any_curve(p: Vec3d, curves: &[IntersectionCurve], thresh: f64) -> bool {
    let t2 = thresh * thresh;
    for c in curves {
        for w in c.points_3d.windows(2) {
            let a = Vec3d::from_array(w[0]);
            let b = Vec3d::from_array(w[1]);
            let ab = b.sub(a);
            let len2 = ab.len_sq();
            let proj = if len2 > 1e-18 {
                (p.sub(a).dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let closest = a.add(ab.scale(proj));
            if closest.sub(p).len_sq() < t2 {
                return true;
            }
        }
    }
    false
}

// ============================================================================
// Variable-Radius Rolling-Ball Fillet + Multi-Edge Corner Blend Patch
// ============================================================================

/// Radius variation law along a rolling-ball fillet spine (`t ∈ [0, 1]`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum RadiusLaw {
    Constant(f64),
    Linear { start_r: f64, end_r: f64 },
    CubicSmooth { start_r: f64, end_r: f64 },
    Sampled(Vec<(f64, f64)>),
}

impl RadiusLaw {
    pub fn eval(&self, t: f64) -> f64 {
        let tc = t.clamp(0.0, 1.0);
        match self {
            Self::Constant(r) => *r,
            Self::Linear { start_r, end_r } => start_r + (end_r - start_r) * tc,
            Self::CubicSmooth { start_r, end_r } => {
                let s = tc * tc * (3.0 - 2.0 * tc);
                start_r + (end_r - start_r) * s
            }
            Self::Sampled(pts) => {
                if pts.is_empty() {
                    return 1.0;
                }
                if pts.len() == 1 || tc <= pts[0].0 {
                    return pts[0].1;
                }
                let last = *pts.last().unwrap();
                if tc >= last.0 {
                    return last.1;
                }
                for w in pts.windows(2) {
                    if tc >= w[0].0 && tc <= w[1].0 {
                        let span = (w[1].0 - w[0].0).max(1e-12);
                        let f = (tc - w[0].0) / span;
                        return w[0].1 + (w[1].1 - w[0].1) * f;
                    }
                }
                last.1
            }
        }
    }
}

/// Result of `rolling_ball_variable_fillet` containing the exact rational NURBS fillet surface,
/// spine centers, tangency rails on both support surfaces, and verified G1 tangency error.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VariableFilletPatch {
    pub surface: NurbsSurface,
    pub spine_points: Vec<[f64; 3]>,
    pub rail1_points: Vec<[f64; 3]>,
    pub rail2_points: Vec<[f64; 3]>,
    pub rail1_uv: Vec<[f64; 2]>,
    pub rail2_uv: Vec<[f64; 2]>,
    pub max_tangency_err_deg: f64,
}

/// Build an exact variable-radius rolling-ball fillet NURBS surface tangent to `s1` and `s2`.
///
/// At every station `t_k`, solves the offset-surface intersection:
///   `S1(u1, v1) + side1 * r(t_k) * N1(u1, v1) = S2(u2, v2) + side2 * r(t_k) * N2(u2, v2)`
/// constrained to the plane normal to `spine_seed`, and constructs an exact rational quadratic-in-`v`
/// `NurbsSurface` whose cross-section is the exact rolling-ball circular arc from `P1(t)` to `P2(t)`.
pub fn rolling_ball_variable_fillet(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    spine_seed: &[[f64; 3]],
    radius_law: &RadiusLaw,
    samples: usize,
) -> Result<VariableFilletPatch, String> {
    if spine_seed.len() < 2 {
        return Err("rolling_ball_variable_fillet requires at least 2 spine_seed points".into());
    }
    let n_st = samples.max(4);
    let seed_curve = resample_polyline(spine_seed, n_st);

    // Determine the exact offset side signs `(side1, side2)` at midpoint so contact rails lie interior to S1, S2
    let mid_idx = n_st / 2;
    let q_mid = seed_curve[mid_idx];
    let t_mid = polyline_tangent(&seed_curve, mid_idx);
    let r_mid = radius_law.eval(mid_idx as f64 / (n_st - 1) as f64);
    if r_mid <= 1e-5 {
        return Err("rolling_ball_variable_fillet radius must be positive".into());
    }

    let (side1, side2, seed_q_mid) = select_fillet_sides(s1, s2, q_mid, t_mid, r_mid)?;

    // Solve stations outward from mid_idx (and also forward from 0..n_st) using continuation
    type FilletStationSol = ([f64; 4], Vec3d, Vec3d, Vec3d);
    let mut solved: Vec<Option<FilletStationSol>> = vec![None; n_st];
    solved[mid_idx] = Some(solve_fillet_station(
        s1, s2, side1, side2, q_mid, t_mid, r_mid, seed_q_mid,
    )?);

    // Forward continuation mid_idx + 1 .. n_st
    for k in (mid_idx + 1)..n_st {
        let t_frac = k as f64 / (n_st - 1) as f64;
        let r_k = radius_law.eval(t_frac).max(1e-4);
        let q_k = seed_curve[k];
        let tan_k = polyline_tangent(&seed_curve, k);
        let prev_uv = solved[k - 1].unwrap().0;
        let sol = solve_fillet_station(s1, s2, side1, side2, q_k, tan_k, r_k, prev_uv)?;
        solved[k] = Some(sol);
    }

    // Backward continuation (0..mid_idx).rev()
    for k in (0..mid_idx).rev() {
        let t_frac = k as f64 / (n_st - 1) as f64;
        let r_k = radius_law.eval(t_frac).max(1e-4);
        let q_k = seed_curve[k];
        let tan_k = polyline_tangent(&seed_curve, k);
        let prev_uv = solved[k + 1].unwrap().0;
        let sol = solve_fillet_station(s1, s2, side1, side2, q_k, tan_k, r_k, prev_uv)?;
        solved[k] = Some(sol);
    }

    // Extract rails, exact rational quadratic arc shoulder points `M(t)`, and shoulder weights `w_m = cos(alpha)`
    let mut spine_points = Vec::with_capacity(n_st);
    let mut rail1_points = Vec::with_capacity(n_st);
    let mut rail2_points = Vec::with_capacity(n_st);
    let mut shoulder_points = Vec::with_capacity(n_st);
    let mut shoulder_weights = Vec::with_capacity(n_st);
    let mut rail1_uv = Vec::with_capacity(n_st);
    let mut rail2_uv = Vec::with_capacity(n_st);

    for (k, entry) in solved.into_iter().enumerate() {
        let (q_uv, center, p1, p2) = entry.unwrap();
        let r_k = radius_law.eval(k as f64 / (n_st - 1) as f64).max(1e-4);
        let d1 = p1.sub(center).normalize();
        let d2 = p2.sub(center).normalize();
        let cos_full = d1.dot(d2).clamp(-0.999999, 0.999999);
        let alpha = 0.5 * cos_full.acos();
        let w_m = alpha.cos().max(0.1);
        let bisector = d1.add(d2).normalize();
        let shoulder = center.add(bisector.scale(r_k / w_m));

        spine_points.push(center.to_array());
        rail1_points.push(p1.to_array());
        rail2_points.push(p2.to_array());
        shoulder_points.push(shoulder.to_array());
        shoulder_weights.push(w_m);
        rail1_uv.push([q_uv[0], q_uv[1]]);
        rail2_uv.push([q_uv[2], q_uv[3]]);
    }

    // Interpolate the 3 control rails along U using shared chord-length parameters
    let u_params = chord_length_params(&spine_points);
    let deg_u = (n_st - 1).min(3);
    let ones = vec![1.0; n_st];
    let c_r1 = NurbsCurve::interpolate_homogeneous(&rail1_points, &ones, &u_params, deg_u)?;
    let c_m =
        NurbsCurve::interpolate_homogeneous(&shoulder_points, &shoulder_weights, &u_params, deg_u)?;
    let c_r2 = NurbsCurve::interpolate_homogeneous(&rail2_points, &ones, &u_params, deg_u)?;

    let nu = c_r1.control_points.len();
    let nv = 3;
    let mut cps = Vec::with_capacity(nu * nv);
    let mut ws = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        cps.push(c_r1.control_points[i]);
        cps.push(c_m.control_points[i]);
        cps.push(c_r2.control_points[i]);
        ws.push(c_r1.weights[i]);
        ws.push(c_m.weights[i]);
        ws.push(c_r2.weights[i]);
    }

    let surface = NurbsSurface {
        degree_u: deg_u,
        degree_v: 2,
        knots_u: c_r1.knots,
        knots_v: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        nu,
        nv,
        control_points: cps,
        weights: ws,
    };

    // Measure worst-case G1 tangency error (degrees) at both contact rails (v = 0 and v = 1)
    let mut max_err_deg = 0.0f64;
    let check_n = (n_st * 2).max(16);
    for k in 0..=check_n {
        let u = k as f64 / check_n as f64;
        // Rail 1 (v = 0)
        let p_r1 = surface.eval(u, 0.0);
        let n_f1 = Vec3d::from_array(surface.normal(u, 0.0));
        let (uv1, _, _) = s1.closest_point(p_r1, None);
        let n_s1 = Vec3d::from_array(s1.normal(uv1[0], uv1[1]));
        let ang1 = n_f1.dot(n_s1).abs().clamp(0.0, 1.0).acos().to_degrees();
        max_err_deg = max_err_deg.max(ang1);

        // Rail 2 (v = 1)
        let p_r2 = surface.eval(u, 1.0);
        let n_f2 = Vec3d::from_array(surface.normal(u, 1.0));
        let (uv2, _, _) = s2.closest_point(p_r2, None);
        let n_s2 = Vec3d::from_array(s2.normal(uv2[0], uv2[1]));
        let ang2 = n_f2.dot(n_s2).abs().clamp(0.0, 1.0).acos().to_degrees();
        max_err_deg = max_err_deg.max(ang2);
    }

    Ok(VariableFilletPatch {
        surface,
        spine_points,
        rail1_points,
        rail2_points,
        rail1_uv,
        rail2_uv,
        max_tangency_err_deg: max_err_deg,
    })
}

fn select_fillet_sides(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    q_mid: Vec3d,
    t_mid: Vec3d,
    r: f64,
) -> Result<(f64, f64, [f64; 4]), String> {
    let (uv1_0, p1_0, _) = s1.closest_point(q_mid.to_array(), None);
    let (uv2_0, p2_0, _) = s2.closest_point(q_mid.to_array(), None);
    let (u1a, u1b) = s1.domain_u();
    let (v1a, v1b) = s1.domain_v();
    let (u2a, u2b) = s2.domain_u();
    let (v2a, v2b) = s2.domain_v();

    let c1 = Vec3d::from_array(s1.eval(0.5 * (u1a + u1b), 0.5 * (v1a + v1b)));
    let c2 = Vec3d::from_array(s2.eval(0.5 * (u2a + u2b), 0.5 * (v2a + v2b)));
    let seed_is_offset = q_mid.dist(Vec3d::from_array(p1_0)) > 0.1 * r
        && q_mid.dist(Vec3d::from_array(p2_0)) > 0.1 * r;

    let mut best: Option<(f64, f64, f64, [f64; 4])> = None;
    for side1 in [1.0f64, -1.0f64] {
        for side2 in [1.0f64, -1.0f64] {
            let init = [uv1_0[0], uv1_0[1], uv2_0[0], uv2_0[1]];
            let Ok((q_sol, center, p1, p2)) =
                solve_fillet_station(s1, s2, side1, side2, q_mid, t_mid, r, init)
            else {
                continue;
            };
            // Check how cleanly contact points lie strictly inside both domains
            let m1 = interior_margin(q_sol[0], u1a, u1b).min(interior_margin(q_sol[1], v1a, v1b));
            let m2 = interior_margin(q_sol[2], u2a, u2b).min(interior_margin(q_sol[3], v2a, v2b));
            let sep = p1.dist(p2);
            if sep < 0.05 * r {
                continue;
            }
            // Score: prefer strictly interior contact points, plus alignment with offset seed or surface centroids
            let mut score = if m1 > 1e-4 && m2 > 1e-4 { 100.0 } else { 0.0 };
            score += (m1 + m2) * 10.0;
            if seed_is_offset {
                score -= center.dist(q_mid) / r.max(1e-3);
            } else {
                // Prefer ball whose contact points step toward the interiors of S1 and S2
                let d1 = p1.dist(c1) + p2.dist(c2);
                score -= d1 * 1e-2;
                if side1 > 0.0 && side2 > 0.0 {
                    score += 0.05;
                }
            }
            if best.is_none_or(|b| score > b.0) {
                best = Some((score, side1, side2, q_sol));
            }
        }
    }

    best.map(|(_, s1s, s2s, q)| (s1s, s2s, q)).ok_or_else(|| {
        "rolling_ball_variable_fillet: failed to find valid offset contact quadrant".into()
    })
}

fn interior_margin(val: f64, lo: f64, hi: f64) -> f64 {
    let span = (hi - lo).max(1e-12);
    ((val - lo) / span).min((hi - val) / span)
}

#[allow(clippy::too_many_arguments)]
fn solve_fillet_station(
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    side1: f64,
    side2: f64,
    plane_pt: Vec3d,
    plane_n: Vec3d,
    radius: f64,
    seed: [f64; 4],
) -> Result<([f64; 4], Vec3d, Vec3d, Vec3d), String> {
    let (u1a, u1b) = s1.domain_u();
    let (v1a, v1b) = s1.domain_v();
    let (u2a, u2b) = s2.domain_u();
    let (v2a, v2b) = s2.domain_v();

    let eval_offset = |surf: &NurbsSurface, u: f64, v: f64, side: f64| -> (Vec3d, Vec3d) {
        let p = Vec3d::from_array(surf.eval(u, v));
        let n = Vec3d::from_array(surf.normal(u, v));
        (p, p.add(n.scale(side * radius)))
    };

    let residual = |q: [f64; 4]| -> ([f64; 4], Vec3d, Vec3d, Vec3d) {
        let (p1, o1) = eval_offset(s1, q[0], q[1], side1);
        let (p2, o2) = eval_offset(s2, q[2], q[3], side2);
        let center = o1.lerp(o2, 0.5);
        let diff = o1.sub(o2);
        let f = [diff.x, diff.y, diff.z, center.sub(plane_pt).dot(plane_n)];
        (f, center, p1, p2)
    };

    let clamp_q = |q: [f64; 4]| -> [f64; 4] {
        [
            q[0].clamp(u1a, u1b),
            q[1].clamp(v1a, v1b),
            q[2].clamp(u2a, u2b),
            q[3].clamp(v2a, v2b),
        ]
    };

    let mut q = clamp_q(seed);
    let h_steps = [
        ((u1b - u1a) * 1e-5).max(1e-7),
        ((v1b - v1a) * 1e-5).max(1e-7),
        ((u2b - u2a) * 1e-5).max(1e-7),
        ((v2b - v2a) * 1e-5).max(1e-7),
    ];

    for _ in 0..32 {
        let (f, center, p1, p2) = residual(q);
        let err = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2] + f[3] * f[3]).sqrt();
        if err < 1e-9 {
            return Ok((q, center, p1, p2));
        }

        // Central-difference Jacobian (accurate to O(h^2) ~ 1e-11)
        let mut jac = [[0.0f64; 4]; 4];
        for col in 0..4 {
            let h = h_steps[col];
            let mut qp = q;
            let mut qm = q;
            qp[col] = (q[col] + h).clamp([u1a, v1a, u2a, v2a][col], [u1b, v1b, u2b, v2b][col]);
            qm[col] = (q[col] - h).clamp([u1a, v1a, u2a, v2a][col], [u1b, v1b, u2b, v2b][col]);
            let dh = (qp[col] - qm[col]).max(1e-12);
            let (fp, _, _, _) = residual(qp);
            let (fm, _, _, _) = residual(qm);
            for row in 0..4 {
                jac[row][col] = (fp[row] - fm[row]) / dh;
            }
        }

        let Some(dq) = solve_4x4(jac, [-f[0], -f[1], -f[2], -f[3]]) else {
            break;
        };

        let mut alpha = 1.0;
        let mut improved = false;
        for _ in 0..8 {
            let cand = clamp_q([
                q[0] + alpha * dq[0],
                q[1] + alpha * dq[1],
                q[2] + alpha * dq[2],
                q[3] + alpha * dq[3],
            ]);
            let (fc, _, _, _) = residual(cand);
            let nerr = (fc[0] * fc[0] + fc[1] * fc[1] + fc[2] * fc[2] + fc[3] * fc[3]).sqrt();
            if nerr < err {
                q = cand;
                improved = true;
                break;
            }
            alpha *= 0.5;
        }
        if !improved {
            break;
        }
    }

    let (f, center, p1, p2) = residual(q);
    let err = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
    if err < 1e-3 {
        Ok((q, center, p1, p2))
    } else {
        Err(format!(
            "rolling-ball fillet station failed to converge (err={err:.5})"
        ))
    }
}

/// Multi-edge vertex corner blend patch joining 3 converging fillet rails smoothly around `apex`.
///
/// Automatically orients `(rail1, rail2, rail3)` into a continuous 3-sided boundary loop
/// `A -> B -> C -> A` and constructs a smooth degenerate-edge Coons NURBS surface whose 3 non-degenerate
/// boundaries match `rail1` (`v=0`), `rail2` (`u=1`), and `rail3` (`u=0`) with zero gaps, plus a smooth
/// interior spherical-bulge shaping guided by `apex` and `radii`.
pub fn corner_blend_patch(
    rail1: &NurbsCurve,
    rail2: &NurbsCurve,
    rail3: &NurbsCurve,
    apex: [f64; 3],
    radii: [f64; 3],
) -> NurbsSurface {
    let r1 = rail1.normalized_domain();
    let r2_raw = rail2.normalized_domain();
    let r3_raw = rail3.normalized_domain();

    let a = Vec3d::from_array(r1.eval(0.0));
    let b = Vec3d::from_array(r1.eval(1.0));

    // Orient r2 so it starts at B (`u=1` rail: B -> C)
    let r2 = if Vec3d::from_array(r2_raw.eval(0.0)).dist(b)
        <= Vec3d::from_array(r2_raw.eval(1.0)).dist(b)
    {
        r2_raw
    } else {
        r2_raw.reversed()
    };
    let c = Vec3d::from_array(r2.eval(1.0));

    // Orient r3 so it runs from A -> C (`u=0` rail: A -> C)
    let r3 = if Vec3d::from_array(r3_raw.eval(0.0)).dist(a)
        <= Vec3d::from_array(r3_raw.eval(1.0)).dist(a)
    {
        r3_raw
    } else {
        r3_raw.reversed()
    };

    // Degenerate top edge collapsed smoothly to vertex C (`v=1`)
    let c_arr = c.to_array();
    let top_deg = NurbsCurve::line(c_arr, c_arr);

    // Build exact boundary-conforming Coons patch (handles both rational and non-rational rails!)
    let mut patch = NurbsSurface::coons_patch(&r1, &top_deg, &r3, &r2).unwrap_or_else(|_| {
        // Fallback bilinear patch if curves were degenerate
        NurbsSurface::plane(
            a.to_array(),
            b.sub(a).to_array(),
            c.sub(a).to_array(),
            1.0,
            1.0,
        )
    });

    // Apply smooth interior-only bubble shaping toward the rolling-corner sphere around `apex`
    // (zero on all 4 boundaries `i=0, i=nu-1, j=0, j=nv-1` -> preserves exact boundary continuity!)
    let ap = Vec3d::from_array(apex);
    let r_avg = ((radii[0] + radii[1] + radii[2]) / 3.0).max(1e-4);
    let centroid = a.add(b).add(c).scale(1.0 / 3.0);
    let outward = centroid.sub(ap);
    if outward.len() > 1e-6 && patch.nu >= 3 && patch.nv >= 3 {
        let dir = outward.normalize();
        // Estimate ideal sphere center inside corner from boundary centroid & average fillet radius
        let cur_mid = Vec3d::from_array(patch.eval(0.5, 0.5));
        let target_dist = (outward.len() + 0.12 * r_avg).min(outward.len() * 1.25);
        let bulge = (target_dist - cur_mid.sub(ap).dot(dir)).clamp(-0.2 * r_avg, 0.25 * r_avg);
        if bulge.abs() > 1e-6 {
            let g_u = greville_abscissae(&patch.knots_u, patch.degree_u, patch.nu);
            let g_v = greville_abscissae(&patch.knots_v, patch.degree_v, patch.nv);
            for (i, &ui) in g_u.iter().enumerate().take(patch.nu - 1).skip(1) {
                for (j, &vj) in g_v.iter().enumerate().take(patch.nv - 1).skip(1) {
                    let bub = 16.0 * ui * (1.0 - ui) * vj * (1.0 - vj);
                    let idx = i * patch.nv + j;
                    let p =
                        Vec3d::from_array(patch.control_points[idx]).add(dir.scale(bulge * bub));
                    patch.control_points[idx] = p.to_array();
                }
            }
        }
    }

    patch
}

// ============================================================================
// Linear Algebra, Spline Utilities, and 2D Constrained Delaunay Triangulation
// ============================================================================

fn chord_length_params(pts: &[[f64; 3]]) -> Vec<f64> {
    let m = pts.len();
    if m <= 1 {
        return vec![0.0; m];
    }
    let mut dists = vec![0.0f64; m];
    let mut total = 0.0;
    for i in 1..m {
        total += Vec3d::from_array(pts[i]).dist(Vec3d::from_array(pts[i - 1]));
        dists[i] = total;
    }
    if total < 1e-12 {
        return (0..m).map(|i| i as f64 / (m - 1) as f64).collect();
    }
    dists.iter().map(|&d| (d / total).clamp(0.0, 1.0)).collect()
}

fn averaging_knots(params: &[f64], p: usize) -> Vec<f64> {
    let m = params.len();
    let mut knots = Vec::with_capacity(m + p + 1);
    knots.resize(p + 1, 0.0);
    for j in 1..(m - p) {
        let sum: f64 = params[j..(j + p)].iter().sum();
        knots.push(sum / p as f64);
    }
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    knots
}

fn collocation_matrix(params: &[f64], knots: &[f64], p: usize, m: usize) -> Vec<Vec<f64>> {
    let mut mat = vec![vec![0.0f64; m]; m];
    for (row, &u) in params.iter().enumerate() {
        let span = find_span(m - 1, p, u, knots);
        let b = basis_funs(span, u, p, knots);
        for (j, &val) in b.iter().enumerate() {
            mat[row][span - p + j] = val;
        }
    }
    mat
}

/// Gaussian elimination with partial pivoting for dense `N × N` linear system `A x = b`.
fn solve_linear_system(a_in: &[Vec<f64>], b_in: &[f64]) -> Result<Vec<f64>, String> {
    let n = b_in.len();
    let mut a: Vec<Vec<f64>> = a_in.to_vec();
    let mut b: Vec<f64> = b_in.to_vec();

    for col in 0..n {
        let mut pivot = col;
        let mut max_val = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            if row[col].abs() > max_val {
                max_val = row[col].abs();
                pivot = r;
            }
        }
        if max_val < 1e-14 {
            return Err("singular linear system in NURBS interpolation".into());
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let piv = a[col][col];
        for r in (col + 1)..n {
            let factor = a[r][col] / piv;
            if factor.abs() < 1e-18 {
                continue;
            }
            for c in col..n {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }

    let mut x = vec![0.0f64; n];
    for r in (0..n).rev() {
        let mut s = b[r];
        for c in (r + 1)..n {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Ok(x)
}

fn solve_3x3(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det.abs() < 1e-22 {
        return None;
    }
    let inv = 1.0 / det;
    let x0 = (b[0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (b[1] * m[2][2] - m[1][2] * b[2])
        + m[0][2] * (b[1] * m[2][1] - m[1][1] * b[2]))
        * inv;
    let x1 = (m[0][0] * (b[1] * m[2][2] - m[1][2] * b[2])
        - b[0] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * b[2] - b[1] * m[2][0]))
        * inv;
    let x2 = (m[0][0] * (m[1][1] * b[2] - b[1] * m[2][1])
        - m[0][1] * (m[1][0] * b[2] - b[1] * m[2][0])
        + b[0] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        * inv;
    Some([x0, x1, x2])
}

fn solve_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            if row[col].abs() > best {
                best = row[col].abs();
                piv = r;
            }
        }
        if best < 1e-16 {
            return None;
        }
        if piv != col {
            a.swap(col, piv);
            b.swap(col, piv);
        }
        let d = a[col][col];
        for r in (col + 1)..4 {
            let f = a[r][col] / d;
            for c in col..4 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f64; 4];
    for r in (0..4).rev() {
        let mut s = b[r];
        for c in (r + 1)..4 {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

fn resample_polyline(pts: &[[f64; 3]], count: usize) -> Vec<Vec3d> {
    let v: Vec<Vec3d> = pts.iter().map(|&p| Vec3d::from_array(p)).collect();
    if v.len() < 2 || count <= 2 {
        return v;
    }
    let mut cum = vec![0.0f64; v.len()];
    for i in 1..v.len() {
        cum[i] = cum[i - 1] + v[i].dist(v[i - 1]);
    }
    let total = *cum.last().unwrap();
    if total < 1e-12 {
        return vec![v[0]; count];
    }
    let mut out = Vec::with_capacity(count);
    for k in 0..count {
        let s = total * (k as f64 / (count - 1) as f64);
        let mut seg = 0;
        while seg + 1 < v.len() - 1 && cum[seg + 1] < s {
            seg += 1;
        }
        let seg_len = (cum[seg + 1] - cum[seg]).max(1e-12);
        let f = ((s - cum[seg]) / seg_len).clamp(0.0, 1.0);
        out.push(v[seg].lerp(v[seg + 1], f));
    }
    out
}

fn polyline_tangent(pts: &[Vec3d], idx: usize) -> Vec3d {
    let n = pts.len();
    if n < 2 {
        return Vec3d::X;
    }
    if idx == 0 {
        pts[1].sub(pts[0]).normalize()
    } else if idx + 1 >= n {
        pts[n - 1].sub(pts[n - 2]).normalize()
    } else {
        pts[idx + 1].sub(pts[idx - 1]).normalize()
    }
}

#[inline]
fn orient2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_seg_dist_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 1e-24 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let qx = a[0] + t * dx;
    let qy = a[1] + t * dy;
    (p[0] - qx).hypot(p[1] - qy)
}

fn in_circumcircle(a: [f64; 2], b: [f64; 2], c: [f64; 2], p: [f64; 2]) -> bool {
    let ax = a[0] - p[0];
    let ay = a[1] - p[1];
    let bx = b[0] - p[0];
    let by = b[1] - p[1];
    let cx = c[0] - p[0];
    let cy = c[1] - p[1];
    let det = (ax * ax + ay * ay) * (bx * cy - cx * by) - (bx * bx + by * by) * (ax * cy - cx * ay)
        + (cx * cx + cy * cy) * (ax * by - bx * ay);
    det > 1e-13
}

fn segs_strictly_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);
    (o1 * o2 < -1e-13) && (o3 * o4 < -1e-13)
}

/// Pure-Rust Bowyer-Watson 2D Delaunay triangulation + Sloan constrained-edge recovery.
fn constrained_delaunay_2d(pts: &[[f64; 2]], constraints: &[(usize, usize)]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }

    let mut all_pts = Vec::with_capacity(n + 3);
    all_pts.extend_from_slice(pts);
    // Super-triangle comfortably enclosing [-1, 2] x [-1, 2]
    let s0 = n;
    let s1 = n + 1;
    let s2 = n + 2;
    all_pts.push([-10.0, -10.0]);
    all_pts.push([20.0, -10.0]);
    all_pts.push([0.5, 20.0]);

    let mut tris: Vec<[usize; 3]> = vec![[s0, s1, s2]];

    for pi in 0..n {
        let p = all_pts[pi];
        let mut bad = Vec::new();
        let mut kept = Vec::with_capacity(tris.len());
        for t in tris {
            if in_circumcircle(all_pts[t[0]], all_pts[t[1]], all_pts[t[2]], p) {
                bad.push(t);
            } else {
                kept.push(t);
            }
        }
        // Boundary polygon edges of cavity (edges appearing only once among bad triangles)
        let mut edges: Vec<(usize, usize)> = Vec::with_capacity(bad.len() * 3);
        for t in &bad {
            edges.push((t[0], t[1]));
            edges.push((t[1], t[2]));
            edges.push((t[2], t[0]));
        }
        let mut poly = Vec::new();
        for &(ea, eb) in &edges {
            let shared = edges.iter().any(|&(oa, ob)| oa == eb && ob == ea);
            if !shared {
                poly.push((ea, eb));
            }
        }
        for (ea, eb) in poly {
            if orient2d(all_pts[ea], all_pts[eb], p) > 1e-14 {
                kept.push([ea, eb, pi]);
            } else if orient2d(all_pts[eb], all_pts[ea], p) > 1e-14 {
                kept.push([eb, ea, pi]);
            }
        }
        tris = kept;
    }

    // Remove triangles referencing super-triangle vertices
    tris.retain(|t| t[0] < n && t[1] < n && t[2] < n);

    // Sloan edge-flipping constraint enforcement so every trim edge exists cleanly in the mesh
    for &(ca, cb) in constraints {
        if ca == cb || ca >= n || cb >= n {
            continue;
        }
        enforce_edge_constraint(&all_pts, &mut tris, ca, cb);
    }

    tris
}

fn edge_in_tris(tris: &[[usize; 3]], a: usize, b: usize) -> bool {
    tris.iter().any(|t| {
        (t[0] == a && (t[1] == b || t[2] == b))
            || (t[1] == a && (t[0] == b || t[2] == b))
            || (t[2] == a && (t[0] == b || t[1] == b))
    })
}

fn enforce_edge_constraint(pts: &[[f64; 2]], tris: &mut [[usize; 3]], ca: usize, cb: usize) {
    if edge_in_tris(tris, ca, cb) {
        return;
    }
    let pa = pts[ca];
    let pb = pts[cb];

    for _ in 0..64 {
        if edge_in_tris(tris, ca, cb) {
            return;
        }
        // Find an interior edge shared by two triangles that strictly crosses (ca, cb)
        let mut flipped = false;
        let m = tris.len();
        'search: for i in 0..m {
            let ti = tris[i];
            let edges_i = [
                (ti[0], ti[1], ti[2]),
                (ti[1], ti[2], ti[0]),
                (ti[2], ti[0], ti[1]),
            ];
            for (u, v, opp_i) in edges_i {
                if u == ca || u == cb || v == ca || v == cb {
                    continue;
                }
                if !segs_strictly_intersect(pa, pb, pts[u], pts[v]) {
                    continue;
                }
                // Find adjacent triangle sharing reversed edge (v, u)
                for j in (i + 1)..m {
                    let tj = tris[j];
                    let opp_j = if tj[0] == v && tj[1] == u {
                        Some(tj[2])
                    } else if tj[1] == v && tj[2] == u {
                        Some(tj[0])
                    } else if tj[2] == v && tj[0] == u {
                        Some(tj[1])
                    } else {
                        None
                    };
                    let Some(oj) = opp_j else {
                        continue;
                    };
                    // Flip diagonal (u, v) -> (opp_i, oj) iff quad (u, oj, v, opp_i) is strictly convex
                    let o1 = orient2d(pts[opp_i], pts[oj], pts[u]);
                    let o2 = orient2d(pts[opp_i], pts[oj], pts[v]);
                    let o3 = orient2d(pts[u], pts[oj], pts[v]);
                    let o4 = orient2d(pts[v], pts[opp_i], pts[u]);
                    if o1 * o2 < -1e-13 && o3 > 1e-13 && o4 > 1e-13 {
                        tris[i] = if orient2d(pts[opp_i], pts[u], pts[oj]) > 0.0 {
                            [opp_i, u, oj]
                        } else {
                            [opp_i, oj, u]
                        };
                        tris[j] = if orient2d(pts[opp_i], pts[oj], pts[v]) > 0.0 {
                            [opp_i, oj, v]
                        } else {
                            [opp_i, v, oj]
                        };
                        flipped = true;
                        break 'search;
                    }
                }
            }
        }
        if !flipped {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_rational_circle_and_knot_insertion_invariance() {
        let c = NurbsCurve::full_circle([1.0, -2.0, 3.0], [0.0, 0.0, 1.0], 10.0);
        for k in 0..=100 {
            let u = k as f64 / 100.0;
            let p = Vec3d::from_array(c.eval(u));
            let r = (p.x - 1.0).hypot(p.y + 2.0);
            assert!(
                (r - 10.0).abs() < 1e-12,
                "circle radial error = {}",
                (r - 10.0).abs()
            );
            assert!((p.z - 3.0).abs() < 1e-12);
        }
        let len = c.arc_length(64);
        assert!((len - TAU * 10.0).abs() < 1e-9, "arc length = {len}");

        let inserted = c.knot_insert(0.37).unwrap().knot_insert(0.62).unwrap();
        for k in 0..=80 {
            let u = k as f64 / 80.0;
            let d = Vec3d::from_array(c.eval(u)).dist(Vec3d::from_array(inserted.eval(u)));
            assert!(d < 1e-12, "knot insertion drift = {d}");
        }
    }

    #[test]
    fn sphere_cylinder_torus_curvatures_and_closest_point() {
        let sph = NurbsSurface::sphere([0.0, 0.0, 0.0], 12.0);
        let curv = sph.curvature(0.31, 0.52);
        assert!(
            (curv.gaussian - 1.0 / 144.0).abs() < 1e-6,
            "K={}",
            curv.gaussian
        );
        assert!(
            (curv.mean.abs() - 1.0 / 12.0).abs() < 1e-6,
            "H={}",
            curv.mean
        );

        let cyl = NurbsSurface::cylinder([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 8.0, 20.0);
        let c_curv = cyl.curvature(0.2, 0.5);
        assert!(c_curv.gaussian.abs() < 1e-6);
        assert!((c_curv.mean.abs() - 1.0 / 16.0).abs() < 1e-6);

        let (_, cp, dist) = cyl.closest_point([15.0, 0.0, 10.0], None);
        assert!((dist - 7.0).abs() < 1e-8);
        assert!((cp[0] - 8.0).abs() < 1e-8 && (cp[2] - 10.0).abs() < 1e-8);
    }

    #[test]
    fn trimmed_nurbs_face_excludes_hole_and_tessellates_cleanly() {
        let surf = NurbsSurface::plane(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            40.0,
            40.0,
        );
        let face = TrimmedNurbsFace {
            face_path: "test.skin".into(),
            surface: surf,
            outer_loop: TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true),
            inner_loops: vec![TrimLoop2D::circle(0.5, 0.5, 0.2, 0.2, 24, false)],
            color_rgb: [0.8, 0.4, 0.2],
            is_inward: false,
        };
        assert!(!face.contains_uv(0.5, 0.5));
        assert!(face.contains_uv(0.1, 0.1));
        let (pos, _, tris) = face.tessellate(0.05);
        assert!(!tris.is_empty());
        // Verify zero triangles lie inside the circular cutout (radius 8 mm centered at (20, 20))
        for [a, b, c] in &tris {
            let pa = pos[*a as usize];
            let pb = pos[*b as usize];
            let pc = pos[*c as usize];
            let cx = (pa.x + pb.x + pc.x) / 3.0;
            let cy = (pa.y + pb.y + pc.y) / 3.0;
            let r = (cx - 20.0).hypot(cy - 20.0);
            assert!(
                r >= 7.8,
                "triangle centroid leaked into cutout hole at r={r}"
            );
        }
    }

    #[test]
    fn coons_patch_matches_all_four_boundaries() {
        let c_u0 = NurbsCurve::interpolate_points(
            &[[0.0, 0.0, 0.0], [10.0, 0.0, 2.0], [20.0, 0.0, 0.0]],
            2,
        )
        .unwrap();
        let c_u1 = NurbsCurve::interpolate_points(
            &[[0.0, 20.0, 1.0], [10.0, 20.0, 4.0], [20.0, 20.0, 1.0]],
            2,
        )
        .unwrap();
        let c_v0 = NurbsCurve::interpolate_points(
            &[[0.0, 0.0, 0.0], [0.0, 10.0, 3.0], [0.0, 20.0, 1.0]],
            2,
        )
        .unwrap();
        let c_v1 = NurbsCurve::interpolate_points(
            &[[20.0, 0.0, 0.0], [20.0, 10.0, -1.0], [20.0, 20.0, 1.0]],
            2,
        )
        .unwrap();
        let patch = NurbsSurface::coons_patch(&c_u0, &c_u1, &c_v0, &c_v1).unwrap();
        for k in 0..=20 {
            let t = k as f64 / 20.0;
            assert!(
                Vec3d::from_array(patch.eval(t, 0.0)).dist(Vec3d::from_array(c_u0.eval(t))) < 1e-11
            );
            assert!(
                Vec3d::from_array(patch.eval(t, 1.0)).dist(Vec3d::from_array(c_u1.eval(t))) < 1e-11
            );
            assert!(
                Vec3d::from_array(patch.eval(0.0, t)).dist(Vec3d::from_array(c_v0.eval(t))) < 1e-11
            );
            assert!(
                Vec3d::from_array(patch.eval(1.0, t)).dist(Vec3d::from_array(c_v1.eval(t))) < 1e-11
            );
        }
    }
}
