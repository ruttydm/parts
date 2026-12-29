//! 3D Maxwell FDTD electromagnetics (P12.1 / GIN-5888).
//!
//! Use [analyze_enclosure_emi] for a CAD scene. The low-level [YeeGrid]
//! uses SI units and integer edge/face indices. Run [sweep_port] and
//! [radiation_pattern] on separate copies of the unexcited grid to evaluate
//! radiation at the frequency of best match. [qi_coupling] is a separate
//! magnetoquasistatic calculation for electrically small, parallel coils.
#![forbid(unsafe_code)]

mod antenna;
mod cpml;
mod ntff;
mod qi;
mod scene;
mod seam;
mod voxel;
mod wgsl;
mod yee;

pub use antenna::*;
pub use cpml::*;
pub use ntff::*;
pub use qi::*;
pub use scene::*;
pub use seam::*;
pub use voxel::*;
pub use wgsl::*;
pub use yee::*;
