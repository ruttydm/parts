//! Elastic bifurcation, two-bar arch continuation and overhung rotor screening.
//! Structural quantities use N, mm and MPa. Rotor matrices use SI units.
#![forbid(unsafe_code)]

mod arch;
mod beam;
mod eigen;
mod rotor;
mod scene;
mod shell;

pub use arch::*;
pub use beam::*;
pub use eigen::{BucklingMatrices, BucklingMode};
pub use rotor::*;
pub use scene::*;
pub use shell::*;

use serde::{Deserialize, Serialize};

pub const BUCKLE: &str = "#BUCKLE!";
pub const WHIRL: &str = "#WHIRL!";

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StabilityDiagnostic {
    pub code: String,
    pub message: String,
    pub part_id: Option<u32>,
}

impl StabilityDiagnostic {
    fn new(code: &str, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            message: message.into(),
            part_id: None,
        }
    }
}

fn positive(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v > 0.)
}

fn check_load(factor: f64) -> Vec<StabilityDiagnostic> {
    if factor <= 1. {
        vec![StabilityDiagnostic::new(
            BUCKLE,
            format!("Compression reaches the stability limit (capacity/load = {factor:.5})"),
        )]
    } else {
        vec![]
    }
}
