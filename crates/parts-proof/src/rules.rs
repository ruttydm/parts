//! Parse structural loads, face selectors and dimensional limits from proof rules.

use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

/// Parsed declared structural load proof rule (`must hold <F> N [kind] [on <face>][, safety_factor: <SF>]`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MustHoldSpec {
    pub force_n: f32,
    pub target_face: Option<String>,
    pub min_safety_factor: f32,
    pub raw: String,
}

/// Parse a declared `must hold ...` structural proof rule into its exact force (N), target face,
/// and required safety factor.
///
/// Examples:
/// - `must hold 20 N on cam.hook, safety_factor: 1.8`
/// - `must hold 35 N radial on housing.seat, safety_factor: 2.0`
/// - `must hold 18 N snap on latch.lip, safety_factor: 1.8`
pub fn parse_must_hold_rule(raw: &str) -> Option<MustHoldSpec> {
    let trimmed = raw.trim();
    let after_must = trimmed.strip_prefix("must ")?.trim();
    let after_hold = after_must.strip_prefix("hold ")?.trim();

    let mut tokens = after_hold.split_whitespace();
    let force_tok = tokens.next()?;
    let raw_val: f32 = force_tok.trim_end_matches(',').parse().ok()?;
    if !raw_val.is_finite() || raw_val <= 0.0 {
        return None;
    }

    let unit_tok = tokens.next().map(|u| u.trim_end_matches(','));
    let force_n = match unit_tok {
        Some("N") | Some("n") => raw_val,
        Some("kN") | Some("kn") | Some("KN") => raw_val * 1000.0,
        Some("lbf") | Some("lb") => raw_val * 4.448_221_6,
        Some("kgf") => raw_val * 9.806_65,
        _ => return None,
    };

    let target_face = after_hold.find(" on ").and_then(|idx| {
        let rest = after_hold[idx + 4..].trim();
        let face = rest
            .split([',', ' '])
            .next()
            .unwrap_or("")
            .trim()
            .trim_matches('"');
        if looks_like_face_path(face) {
            Some(face.to_string())
        } else {
            None
        }
    });

    let min_safety_factor = parse_safety_factor_clause(after_hold).unwrap_or(1.5);

    Some(MustHoldSpec {
        force_n,
        target_face,
        min_safety_factor,
        raw: trimmed.to_string(),
    })
}

/// Extract all declared `must hold ...` structural rules from a parsed `PartDoc`.
pub fn extract_must_hold_rules(doc: &PartDoc) -> Vec<MustHoldSpec> {
    doc.must_rules
        .iter()
        .filter_map(|r| parse_must_hold_rule(&r.raw))
        .collect()
}

fn parse_safety_factor_clause(s: &str) -> Option<f32> {
    let rest = if let Some((_, r)) = s.split_once("safety_factor") {
        r
    } else if let Some((_, r)) = s.split_once("sf:") {
        r
    } else if let Some((_, r)) = s.split_once("sf =") {
        r
    } else {
        return None;
    };
    let num: String = rest
        .trim_start_matches([':', '=', '>', ' '])
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    num.parse::<f32>()
        .ok()
        .filter(|v| v.is_finite() && *v > 0.0)
}

pub(super) fn extract_must_keep_above_mm(doc: &PartDoc, metric: &str) -> Option<f32> {
    let prefix = format!("must keep {metric} above ");
    let mut best: Option<f32> = None;
    for rule in &doc.must_rules {
        let low = rule.raw.trim().to_ascii_lowercase();
        if let Some(rest) = low.strip_prefix(&prefix)
            && let Some(mm) = parse_mm_value(rest.trim())
            && mm.is_finite()
            && mm > 0.0
        {
            best = Some(best.map_or(mm, |prev| prev.max(mm)));
        }
    }
    best
}

pub(super) fn extract_must_wall_min(doc: &PartDoc) -> Option<f32> {
    let mut max_req: Option<f32> = None;
    for rule in &doc.must_rules {
        let Some(expr) = rule.raw.trim().strip_prefix("must ") else {
            continue;
        };
        let t = expr.trim();
        if (t.starts_with("wall ") || t.starts_with("wall>") || t.starts_with("wall_around("))
            && let Some((_, rhs)) = t.split_once(">=")
            && let Some(mm) = parse_mm_value(rhs.trim())
        {
            max_req = Some(max_req.map_or(mm, |prev| prev.max(mm)));
        }
    }
    max_req
}

pub(super) fn extract_must_face_refs(raw: &str) -> Vec<String> {
    let mut out = Vec::new();
    let Some(expr) = raw.trim().strip_prefix("must ") else {
        return out;
    };
    let t = expr.trim();

    // 1. `fit(<item> in <face> ...)`
    if let Some(inner) = strip_call_inner(t, "fit")
        && let Some((_, rhs)) = inner.split_once(" in ")
    {
        let face = rhs.split(',').next().unwrap_or("").trim().trim_matches('"');
        if looks_like_face_path(face) {
            out.push(face.to_string());
        }
    }

    // 2. `wall_around(<face>)`
    if let Some(idx) = t.find("wall_around(") {
        let after = &t[idx + "wall_around(".len()..];
        if let Some(end) = after.find(')') {
            let face = after[..end].trim().trim_matches('"');
            if looks_like_face_path(face) {
                out.push(face.to_string());
            }
        }
    }

    // 3. `hold ... on <face>[, ...]` or `pull ... on <face>`
    if (t.starts_with("hold ") || t.starts_with("pull "))
        && let Some(idx) = t.find(" on ")
    {
        let after = &t[idx + 4..];
        let face = after
            .split([',', ' '])
            .next()
            .unwrap_or("")
            .trim()
            .trim_matches('"');
        if looks_like_face_path(face) {
            out.push(face.to_string());
        }
    }

    // 4. `keep <face> below <temp> C` (skips `keep warp below ...`)
    if let Some(rest) = t.strip_prefix("keep ")
        && let Some((lhs, _)) = rest.split_once(" below ")
    {
        let face = lhs.trim().trim_matches('"');
        if looks_like_face_path(face) {
            out.push(face.to_string());
        }
    }

    out
}

fn looks_like_face_path(s: &str) -> bool {
    !s.is_empty() && s.contains('.') && !s.contains(' ')
}

pub(super) fn strip_call_inner<'a>(s: &'a str, name: &str) -> Option<&'a str> {
    let rest = s.strip_prefix(name)?.trim_start();
    rest.strip_prefix('(')?.strip_suffix(')')
}

pub(super) fn parse_gap_range(s: &str) -> Option<(f32, f32)> {
    let idx = s.find("gap:")?;
    let after = s[idx + 4..].trim();
    let tok = after.split_whitespace().next()?;
    let (a, b) = tok.split_once("..")?;
    let lo: f32 = a.parse().ok()?;
    let hi: f32 = b.parse().ok()?;
    let scale = match after.split_whitespace().nth(1) {
        Some("cm") => 10.0,
        Some("in") => 25.4,
        _ => 1.0,
    };
    Some((lo * scale, hi * scale))
}

pub(super) fn parse_mm_value(s: &str) -> Option<f32> {
    let toks: Vec<&str> = s.split_whitespace().collect();
    let val: f32 = toks.first()?.parse().ok()?;
    match toks.get(1).copied() {
        None | Some("mm") => Some(val),
        Some("cm") => Some(val * 10.0),
        Some("in") => Some(val * 25.4),
        _ => None,
    }
}
