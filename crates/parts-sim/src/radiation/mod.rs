#![forbid(unsafe_code)]
//! Gray diffuse thermal networks and orbital screening (P15.5).
//!
//! SI units except where indicated. Scene geometry is in millimetres. A part
//! is one isothermal patch, possibly concave. Use distinct part IDs for
//! independently heated surfaces. Results depend on mesh quality, optical
//! properties, attitude, contact conductances and sampling resolution.

mod analytical;
mod orbit;
mod scene;
mod solver;
mod trace;

pub use analytical::*;
pub use orbit::*;
pub use scene::*;
pub use solver::*;
pub use trace::{TraceSpec, ViewFactors, trace_view_factors};

pub use crate::STEFAN_BOLTZMANN as SIGMA;
pub const RAD_HOT: &str = "#RAD_HOT!";
pub const RAD_COLD: &str = "#RAD_COLD!";
