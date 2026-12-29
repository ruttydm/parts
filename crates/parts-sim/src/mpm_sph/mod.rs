//! MLS-MPM solids and SPH liquids. SI units, row-major tensors, Z up.
//! The CPU solvers are deterministic references. Shader strings require host dispatch.
#![forbid(unsafe_code)]

pub mod constitutive;
pub mod mpm;
pub mod sph;
pub mod wgsl;

pub use constitutive::*;
pub use mpm::*;
pub use sph::*;
pub use wgsl::*;
