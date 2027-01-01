//! Unit-RMS Noll modes over a uniformly illuminated unit disk.
use std::f64::consts::TAU;

/// Values of Z1 through Z15, with Z1 at index 0. Coordinates are normalized
/// by the pupil radius. Cartesian forms avoid an angular singularity at zero.
pub fn zernike_modes(x: f64, y: f64) -> [f64; 15] {
    let r2 = x * x + y * y;
    let c2 = x * x - y * y;
    let s2 = 2. * x * y;
    let coma = 8_f64.sqrt() * (3. * r2 - 2.);
    let astig = 10_f64.sqrt() * (4. * r2 - 3.);
    [
        1.,
        2. * x,
        2. * y,
        3_f64.sqrt() * (2. * r2 - 1.),
        6_f64.sqrt() * s2,
        6_f64.sqrt() * c2,
        coma * y,
        coma * x,
        8_f64.sqrt() * y * (3. * x * x - y * y),
        8_f64.sqrt() * x * (x * x - 3. * y * y),
        5_f64.sqrt() * (6. * r2 * (r2 - 1.) + 1.),
        astig * c2,
        astig * s2,
        10_f64.sqrt() * (c2 * c2 - s2 * s2),
        10_f64.sqrt() * 2. * c2 * s2,
    ]
}

pub fn zernike(noll: usize, rho: f64, theta_rad: f64) -> Option<f64> {
    if !(1..=15).contains(&noll) || !(0.0..=1.).contains(&rho) || !theta_rad.is_finite() {
        return None;
    }
    let (s, c) = theta_rad.sin_cos();
    Some(zernike_modes(rho * c, rho * s)[noll - 1])
}

/// Analytic piston-removed RMS for the full, uniform disk, including tilt.
pub fn rms_waves(coefficients: &[f64; 15]) -> f64 {
    coefficients[1..].iter().map(|a| a * a).sum::<f64>().sqrt()
}

pub fn marechal_strehl(rms_waves: f64) -> f64 {
    (-(TAU * rms_waves).powi(2)).exp()
}
