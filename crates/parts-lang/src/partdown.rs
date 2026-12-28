#![forbid(unsafe_code)]

use crate::PartDoc;
use std::path::Path;

/// Detect whether `source` or `path` represents a Partdown 2 (`.part`) document.
pub fn is_partdown_source(source: &str, path: Option<&Path>) -> bool {
    if path
        .and_then(|p| p.extension())
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("part"))
    {
        return true;
    }
    source
        .lines()
        .map(str::trim)
        .find(|l| !l.is_empty() && !l.starts_with('#') && !l.starts_with("//"))
        .is_some_and(|l| l.starts_with("partdown"))
}

/// Parse a native Partdown 2 (`.part`) source into a valid `PartDoc` (`ModelKind::Declarative`)
/// that compiles through the exact same `FeatureGraph` DAG and `parts-geom` B-rep kernel pipeline.
pub fn parse_partdown2(source: &str, path: Option<&Path>) -> Result<PartDoc, String> {
    crate::parse_parts_inner(source, path, true)
}
