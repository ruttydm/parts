#![forbid(unsafe_code)]
//! Scalar coherent wave optics. Solver inputs use SI units and radians.
//! The CAD adapter projects the selected window along the scene Z axis.

mod coating;
mod fft;
mod pupil;
mod scene;
mod thermal;
mod zernike;

pub use coating::*;
pub use fft::*;
pub use pupil::*;
pub use scene::*;
pub use thermal::*;
pub use zernike::*;

pub const DIFFRACTION: &str = "#DIFFRACTION!";
pub const THERMAL_LENS: &str = "#THERMAL_LENS!";

fn positive(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v > 0.)
}
