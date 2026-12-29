//! Syntax tree and parsers for declarative .parts and Partdown programs.

#![forbid(unsafe_code)]

mod parser;
mod physics;
mod profile;
mod solid;
mod syntax;
#[cfg(test)]
mod tests;
mod types;

pub use parser::{parse_program, summarize_must};
pub use profile::parse_profile_expr;
pub use solid::parse_solid_expr;
pub use syntax::{extract_trailing_label, parse_quoted_or_raw, strip_line_comment};
pub use types::*;
