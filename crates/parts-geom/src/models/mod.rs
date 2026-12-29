//! Parametric assemblies and their scene and B-rep builders.

mod actuator_pod;
mod bearing_block;
mod cable_clip;
mod common;
mod enclosure;
mod geared_latch;
mod servo_bracket;

pub use actuator_pod::{ActuatorPodParams, build_actuator_pod};
pub use bearing_block::build_bearing_block;
pub use cable_clip::build_cable_clip;
pub use enclosure::{build_electronics_enclosure, build_electronics_enclosure_brep};
pub use geared_latch::{build_geared_latch, build_geared_latch_brep};
pub use servo_bracket::{
    ServoBracketParams, build_servo_bracket, build_servo_bracket_ap242, build_servo_bracket_brep,
};
