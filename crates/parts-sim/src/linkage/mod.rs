//! Planar linkage and elastic joint synthesis. Lengths in mm, angles in
//! radians unless suffixed _deg, forces in N, stresses in MPa.
#![forbid(unsafe_code)]

pub mod burmester;
pub mod codegen;
pub mod flexure;
pub mod fourbar;

pub use burmester::*;
pub use codegen::*;
pub use flexure::*;
pub use fourbar::*;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point(pub f64, pub f64);

impl Point {
    pub fn norm(self) -> f64 {
        self.0.hypot(self.1)
    }
    pub fn angle(self) -> f64 {
        self.1.atan2(self.0)
    }
    pub fn rotate(self, theta: f64) -> Self {
        let (s, c) = theta.sin_cos();
        Self(c * self.0 - s * self.1, s * self.0 + c * self.1)
    }
    fn perp(self) -> Self {
        Self(-self.1, self.0)
    }
    fn dot(self, b: Self) -> f64 {
        self.0 * b.0 + self.1 * b.1
    }
    fn cross(self, b: Self) -> f64 {
        self.perp().dot(b)
    }
    fn finite(self) -> bool {
        self.0.is_finite() && self.1.is_finite()
    }
}
impl std::ops::Add for Point {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self(self.0 + b.0, self.1 + b.1)
    }
}
impl std::ops::Sub for Point {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self(self.0 - b.0, self.1 - b.1)
    }
}
impl std::ops::Mul<f64> for Point {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        Self(self.0 * s, self.1 * s)
    }
}

/// Coupler datum (x, y, orientation), independent of the line between pins.
pub type Pose = (f64, f64, f64);
fn transform((x, y, theta): Pose, local: Point) -> Point {
    Point(x, y) + local.rotate(theta)
}
fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}
