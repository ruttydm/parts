//! Isogeometric analysis on rational tensor products and trimmed NURBS faces.
//! Open clamped inputs with positive weights. Physical units are mm, N and MPa.
#![forbid(unsafe_code)]

pub mod benchmarks;
pub mod bezier;
pub mod bspline;
mod linear;
mod quadrature;
mod scene;
pub mod shape_grad;
pub mod solver;

pub use benchmarks::*;
pub use bezier::*;
pub use bspline::*;
pub use scene::*;
pub use shape_grad::*;
pub use solver::*;
