#![forbid(unsafe_code)]
//! Featherstone motion coordinates [angular, linear], dual force coordinates
//! [moment, force]. A transform maps parent motion to the child frame.
use serde::{Deserialize, Serialize};
use std::array::from_fn;
use std::ops::{Add, Mul, Sub};

pub type Vector3 = [f64; 3];
pub type Matrix3 = [Vector3; 3];
pub(super) fn dot(a: Vector3, b: Vector3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn cross(a: Vector3, b: Vector3) -> Vector3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(super) fn plus(a: Vector3, b: Vector3) -> Vector3 {
    from_fn(|i| a[i] + b[i])
}
pub(super) fn scale(a: Vector3, k: f64) -> Vector3 {
    a.map(|x| x * k)
}
fn apply(m: Matrix3, v: Vector3) -> Vector3 {
    m.map(|r| dot(r, v))
}
fn transpose(m: Matrix3) -> Matrix3 {
    from_fn(|i| from_fn(|j| m[j][i]))
}
fn basis(i: usize) -> Vector3 {
    from_fn(|j| f64::from(i == j))
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SpatialVec(pub [f64; 6]);
impl SpatialVec {
    pub const ZERO: Self = Self([0.; 6]);
    pub fn new(w: Vector3, v: Vector3) -> Self {
        Self([w[0], w[1], w[2], v[0], v[1], v[2]])
    }
    pub fn angular(self) -> Vector3 {
        [self.0[0], self.0[1], self.0[2]]
    }
    pub fn linear(self) -> Vector3 {
        [self.0[3], self.0[4], self.0[5]]
    }
    pub fn dot(self, b: Self) -> f64 {
        self.0.iter().zip(b.0).map(|(x, y)| x * y).sum()
    }
    pub fn cross_motion(self, b: Self) -> Self {
        Self::new(
            cross(self.angular(), b.angular()),
            plus(
                cross(self.linear(), b.angular()),
                cross(self.angular(), b.linear()),
            ),
        )
    }
    pub fn cross_force(self, b: Self) -> Self {
        Self::new(
            plus(
                cross(self.angular(), b.angular()),
                cross(self.linear(), b.linear()),
            ),
            cross(self.angular(), b.linear()),
        )
    }
}
impl Add for SpatialVec {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self(from_fn(|i| self.0[i] + b.0[i]))
    }
}
impl Sub for SpatialVec {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self(from_fn(|i| self.0[i] - b.0[i]))
    }
}
impl Mul<f64> for SpatialVec {
    type Output = Self;
    fn mul(self, k: f64) -> Self {
        Self(self.0.map(|x| x * k))
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct SpatialMat6(pub [[f64; 6]; 6]);
impl SpatialMat6 {
    fn columns(f: impl Fn(SpatialVec) -> SpatialVec) -> Self {
        let cols: [SpatialVec; 6] = from_fn(|j| f(SpatialVec(from_fn(|i| f64::from(i == j)))));
        Self(from_fn(|i| from_fn(|j| cols[j].0[i])))
    }
    /// Eliminate one joint from the articulated inertia, I - U Uᵀ/d.
    pub(super) fn reduced(self, u: SpatialVec, d: f64) -> Self {
        Self(from_fn(|i| from_fn(|j| self.0[i][j] - u.0[i] * u.0[j] / d)))
    }
}
impl Mul<SpatialVec> for SpatialMat6 {
    type Output = SpatialVec;
    fn mul(self, b: SpatialVec) -> SpatialVec {
        SpatialVec(self.0.map(|row| SpatialVec(row).dot(b)))
    }
}
impl Add for SpatialMat6 {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self(from_fn(|i| from_fn(|j| self.0[i][j] + b.0[i][j])))
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SpatialTransform {
    /// Passive parent-to-child rotation.
    pub rotation: Matrix3,
    /// Parent origin to child origin expressed in the parent frame.
    pub offset_m: Vector3,
}
impl SpatialTransform {
    /// Unit axis and positive right-handed joint angle.
    pub fn new(offset_m: Vector3, axis: Vector3, angle: f64) -> Self {
        let (s, c) = angle.sin_cos();
        // Rows are the rotated child basis vectors in parent coordinates.
        let rotation = from_fn(|i| {
            let e = basis(i);
            plus(
                plus(scale(e, c), scale(cross(axis, e), s)),
                scale(axis, (1. - c) * axis[i]),
            )
        });
        Self { rotation, offset_m }
    }
    pub fn motion(self, v: SpatialVec) -> SpatialVec {
        SpatialVec::new(
            apply(self.rotation, v.angular()),
            apply(
                self.rotation,
                plus(v.linear(), cross(v.angular(), self.offset_m)),
            ),
        )
    }
    /// Xᵀ maps a child wrench to its parent, preserving instantaneous power.
    pub fn force_to_parent(self, f: SpatialVec) -> SpatialVec {
        let t = transpose(self.rotation);
        let force = apply(t, f.linear());
        SpatialVec::new(
            plus(apply(t, f.angular()), cross(self.offset_m, force)),
            force,
        )
    }
    pub fn inertia_to_parent(self, i: SpatialMat6) -> SpatialMat6 {
        SpatialMat6::columns(|v| self.force_to_parent(i * self.motion(v)))
    }
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SpatialInertia {
    pub mass_kg: f64,
    pub com_m: Vector3,
    /// Symmetric inertia about the COM, expressed in the link frame (kg m²).
    pub tensor: Matrix3,
}
impl SpatialInertia {
    pub fn matrix(self) -> SpatialMat6 {
        SpatialMat6::columns(|v| {
            let p = scale(
                plus(v.linear(), cross(v.angular(), self.com_m)),
                self.mass_kg,
            );
            SpatialVec::new(
                plus(apply(self.tensor, v.angular()), cross(self.com_m, p)),
                p,
            )
        })
    }
    pub(super) fn valid(self) -> bool {
        let a = self.tensor;
        if !self.mass_kg.is_finite()
            || self.mass_kg <= 0.
            || !self
                .com_m
                .iter()
                .chain(a.iter().flatten())
                .all(|x| x.is_finite())
            || a != transpose(a)
        {
            return false;
        }
        // Sylvester's criterion, then triangle inequalities via the PSD
        // second moment matrix 1/2 tr(I) Id - I.
        let det = |m: Matrix3| dot(m[0], cross(m[1], m[2]));
        let h = (a[0][0] + a[1][1] + a[2][2]) * 0.5;
        let b: Matrix3 = from_fn(|i| from_fn(|j| if i == j { h - a[i][j] } else { -a[i][j] }));
        a[0][0] > 0.
            && a[0][0] * a[1][1] > a[0][1].powi(2)
            && det(a) > 0.
            && (0..3).all(|i| {
                let j = (i + 1) % 3;
                b[i][i] >= -1e-12 * h && b[i][i] * b[j][j] - b[i][j].powi(2) >= -1e-12 * h * h
            })
            && det(b) >= -1e-12 * h.powi(3)
    }
}
