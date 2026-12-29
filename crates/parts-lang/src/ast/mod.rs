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

// Keep v4 and v6 on the same logical statements and argument grammar as the core parser.
pub(crate) fn logical_statements(source: &str) -> Result<Vec<(usize, String)>, String> {
    Ok(syntax::split_statements(source, 1)?
        .into_iter()
        .map(|s| (s.line, s.text))
        .collect())
}

pub(crate) fn declaration_args(body: &str, line: usize) -> Result<Vec<String>, String> {
    syntax::split_args(body, line)
}

pub(crate) fn declaration_field(arg: &str) -> Option<(&str, &str)> {
    syntax::split_kw(arg)
}
