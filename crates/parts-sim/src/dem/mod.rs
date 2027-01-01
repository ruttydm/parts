//! Granular dynamics in SI (Z up), wheel/soil interaction and hopper screening.
//! CAD dimensions and the named *_mm inputs are millimetres.
#![forbid(unsafe_code)]

mod contact;
mod dynamics;
mod hopper;
mod scene;
mod wheel;

pub use contact::{ContactMaterial, jkr_pull_off_n};
pub use dynamics::{Boundary, DemWorld, Particle};
pub use hopper::{HopperReport, HopperSpec, analyze_hopper, beverloo_kg_s, jenike_diameter_mm};
pub use scene::{DemReport, DemSpec, analyze_granular_terramechanics};
pub use wheel::{Soil, SoilPreset, WheelReport, WheelSpec, analyze_wheel, slip_sweep};

pub const SINKAGE: &str = "#SINKAGE!";
pub const ARCHING: &str = "#ARCHING!";

fn positive(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v > 0.)
}
fn nonnegative(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v >= 0.)
}

type V = [f64; 3];
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: V, k: f64) -> V {
    a.map(|x| x * k)
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
fn cross([x, y, z]: V, [a, b, c]: V) -> V {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}
