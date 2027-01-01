//! Diffuse view factors. Length arguments must be finite and positive,
//! with consistent units and the inner radius smaller than the outer.
use std::f64::consts::PI;

/// Congruent aligned rectangles, centre separation normal to the plates.
pub fn parallel_rectangles(width: f64, height: f64, gap: f64) -> f64 {
    let (x, y) = (width / gap, height / gap);
    let a = x.hypot(1.);
    let b = y.hypot(1.);
    2. / (PI * x * y)
        * (0.5 * (x * x * y * y / (1. + x * x + y * y)).ln_1p()
            + x * b * (x / b).atan()
            + y * a * (y / a).atan()
            - x * x.atan()
            - y * y.atan())
}

/// Parallel coaxial disks, from disk 1 to disk 2.
pub fn coaxial_disks(r1: f64, r2: f64, gap: f64) -> f64 {
    let sum = r1 * r1 + r2 * r2 + gap * gap;
    2. * r2 * r2 / (sum + (gap.hypot(r1 - r2) * gap.hypot(r1 + r2)))
}

/// Perpendicular rectangles of depths a and b, sharing their entire edge.
/// Integrate the cosine kernel in both depth directions, then along the
/// edge difference z with weight (1-z). Primitive below subtracts ln(z²).
pub fn perpendicular_rectangles(a: f64, b: f64, edge: f64) -> f64 {
    fn integral(c: f64) -> f64 {
        let q = c * c;
        0.5 * (q.ln_1p() - q * q.recip().ln_1p()) + 2. * c * c.recip().atan()
    }
    let (w, h) = (a / edge, b / edge);
    (integral(w) + integral(h) - integral(w.hypot(h))) / (2. * PI * w)
}

/// Rows and columns in inner, outer order. Includes outer self-view.
pub fn concentric_spheres(inner: f64, outer: f64) -> [[f64; 2]; 2] {
    concentric((inner / outer).powi(2))
}

/// Infinitely long concentric cylinders without end effects, inner first.
pub fn concentric_cylinders(inner: f64, outer: f64) -> [[f64; 2]; 2] {
    concentric(inner / outer)
}

fn concentric(ratio: f64) -> [[f64; 2]; 2] {
    [[0., 1.], [ratio, 1. - ratio]]
}
