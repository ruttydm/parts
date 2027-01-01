#![forbid(unsafe_code)]

//! BrokenPipe-safe CLI output, `PARTS_JSON=1` detection, structured JSON error envelopes,
//! Levenshtein suggestions, and actionable `next_actions` builders.

use parts_proof::{CheckItem, DiagnosticCode, Severity};
use serde::Serialize;
use serde_json::json;
use std::cell::Cell;
use std::collections::BTreeSet;
use std::io::{self, ErrorKind, Write};

thread_local! {
    static ACTIVE_JSON_MODE: Cell<bool> = const { Cell::new(false) };
}

/// RAII scope guard that tracks whether the current CLI invocation is in JSON mode
/// (`--json` or `PARTS_JSON=1`) so fallback `errln!` calls emit valid JSON envelopes.
pub(crate) struct JsonModeGuard {
    prev: bool,
}

impl JsonModeGuard {
    pub(crate) fn enter(enabled: bool) -> Self {
        let prev = ACTIVE_JSON_MODE.with(|c| {
            let old = c.get();
            c.set(enabled);
            old
        });
        Self { prev }
    }
}

impl Drop for JsonModeGuard {
    fn drop(&mut self) {
        ACTIVE_JSON_MODE.with(|c| c.set(self.prev));
    }
}

pub(crate) fn is_active_json_mode() -> bool {
    ACTIVE_JSON_MODE.with(Cell::get)
}

/// Returns `true` when `PARTS_JSON` is set to a truthy value (`1`, `true`, `yes`, `on`).
pub(crate) fn env_json_enabled() -> bool {
    std::env::var("PARTS_JSON").ok().is_some_and(|v| {
        matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        )
    })
}

/// Pre-scans CLI arguments for `--json` or truthy `PARTS_JSON`.
pub(crate) fn has_json_flag(args: &[String]) -> bool {
    env_json_enabled() || args.iter().any(|a| a == "--json")
}

/// Writes `text` plus a trailing newline to stdout without panicking on `BrokenPipe`.
/// Returns `true` if written cleanly, `false` if stdout closed (`BrokenPipe`).
pub(crate) fn emit_stdout(text: &str) -> bool {
    let mut out = io::stdout().lock();
    if let Err(e) = out
        .write_all(text.as_bytes())
        .and_then(|_| out.write_all(b"\n"))
    {
        if e.kind() == ErrorKind::BrokenPipe {
            return false;
        }
        return false;
    }
    true
}

/// Writes `text` verbatim (without adding a newline) to stdout without panicking on `BrokenPipe`.
pub(crate) fn emit_stdout_raw(text: &str) -> bool {
    let mut out = io::stdout().lock();
    if let Err(e) = out.write_all(text.as_bytes()) {
        if e.kind() == ErrorKind::BrokenPipe {
            return false;
        }
        return false;
    }
    true
}

/// Serializes `value` as pretty JSON to stdout cleanly (returns `0` on success or `BrokenPipe`,
/// `2` only on serialization failure).
pub(crate) fn emit_json<T: Serialize>(value: &T) -> i32 {
    match serde_json::to_string_pretty(value) {
        Ok(s) => {
            let _ = emit_stdout(&s);
            0
        }
        Err(e) => {
            emit_error(&format!("error: failed to serialize JSON output: {e}"));
            2
        }
    }
}

/// Writes a line to stderr cleanly without panicking on `BrokenPipe`.
pub(crate) fn emit_error(msg: &str) {
    let mut err = io::stderr().lock();
    let _ = writeln!(err, "{msg}");
}

/// Emits a structured CLI error envelope when `json_mode` is true, or a crisp human error to
/// stderr when false. Always returns exit code `2`.
pub(crate) fn emit_cli_error(
    json_mode: bool,
    code: &str,
    msg: &str,
    line: Option<usize>,
    suggestions: &[String],
    next_actions: &[String],
) -> i32 {
    emit_cli_error_with_code(json_mode, code, msg, line, suggestions, next_actions, 2)
}

/// Same as [`emit_cli_error`] with an explicit process exit code (`1` or `2`).
pub(crate) fn emit_cli_error_with_code(
    json_mode: bool,
    code: &str,
    msg: &str,
    line: Option<usize>,
    suggestions: &[String],
    next_actions: &[String],
    exit_code: i32,
) -> i32 {
    if json_mode {
        let payload = json!({
            "ok": false,
            "error_code": code,
            "message": msg,
            "line": line,
            "suggestions": suggestions,
            "next_actions": next_actions,
        });
        let _ = emit_json(&payload);
    } else {
        if let Some(ln) = line {
            emit_error(&format!("error [{code}] (line {ln}): {msg}"));
        } else {
            emit_error(&format!("error [{code}]: {msg}"));
        }
        if !suggestions.is_empty() {
            emit_error(&format!("  did you mean: {}", suggestions.join(", ")));
        }
        if !next_actions.is_empty() {
            emit_error("  next:");
            for act in next_actions {
                emit_error(&format!("    {act}"));
            }
        }
    }
    exit_code
}

/// Convenience helper for errors returned by `load_model_for_cli`.
pub(crate) fn emit_load_error(json_mode: bool, file: &str, err: &str) -> i32 {
    let code = classify_error_code(err);
    let line = extract_line_from_error(err);
    let mut next_actions = Vec::new();
    match code {
        "#IO!" => {
            next_actions.push(format!(
                "parts init {} --template bracket",
                shell_quote_arg(file)
            ));
            next_actions.push("parts schema --json".into());
        }
        "#UNIT!" | "#PARSE!" | "#REF!" => {
            next_actions.push(format!("parts check {} --json", shell_quote_arg(file)));
            next_actions.push("parts schema --json".into());
        }
        _ => {
            next_actions.push("parts schema --json".into());
        }
    }
    emit_cli_error(json_mode, code, err, line, &[], &next_actions)
}

/// Convenience helper for usage / bad-flag CLI errors.
pub(crate) fn emit_usage_error(json_mode: bool, msg: &str, usage: Option<&str>) -> i32 {
    let mut next_actions = Vec::new();
    if let Some(u) = usage {
        next_actions.push(u.to_string());
    }
    next_actions.push("parts schema --json".into());
    emit_cli_error(json_mode, "#USAGE!", msg, None, &[], &next_actions)
}

/// Infers the canonical structured error code from a raw error message.
pub(crate) fn classify_error_code(msg: &str) -> &'static str {
    for code in [
        "#UNIT!",
        "#REF!",
        "#RANGE!",
        "#SOLID!",
        "#FIT!",
        "#CAL!",
        "#CLASH!",
        "#WALL!",
        "#OVERHANG!",
        "#RETAIN!",
        "#STALE!",
        "#APPROX!",
        "#BEND!",
        "#CREEPAGE!",
        "#SKETCH!",
        "#GOUGE!",
        "#CLAMP!",
        "#CHATTER!",
        "#DRAFT!",
        "#METROLOGY!",
        "#AMPACITY!",
        "#RF_BLOCKED!",
        "#FOV_CLIP!",
        "#PARSE!",
        "#IO!",
        "#USAGE!",
    ] {
        if msg.contains(code) {
            return code;
        }
    }
    let lower = msg.to_ascii_lowercase();
    if lower.contains("not found")
        || lower.contains("no such file")
        || lower.contains("cannot find")
        || lower.contains("failed to read")
        || lower.contains("failed to write")
        || lower.contains("failed to create")
        || lower.contains("does not exist")
        || lower.contains("already exists")
    {
        "#IO!"
    } else if lower.contains("unknown option")
        || lower.contains("requires a value")
        || lower.contains("unexpected argument")
        || lower.contains("usage:")
    {
        "#USAGE!"
    } else {
        "#PARSE!"
    }
}

/// Best-effort extraction of a 1-based line number from parser/compiler diagnostics (`line 14`).
pub(crate) fn extract_line_from_error(msg: &str) -> Option<usize> {
    let lower = msg.to_ascii_lowercase();
    let idx = lower.find("line ")?;
    let rest = &msg[idx + 5..];
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<usize>().ok().filter(|&n| n > 0)
}

/// Classic Levenshtein edit distance (case-insensitive ASCII comparison).
pub(crate) fn levenshtein(a: &str, b: &str) -> usize {
    let a_chars: Vec<char> = a.to_ascii_lowercase().chars().collect();
    let b_chars: Vec<char> = b.to_ascii_lowercase().chars().collect();
    let m = a_chars.len();
    let n = b_chars.len();
    if m == 0 {
        return n;
    }
    if n == 0 {
        return m;
    }
    let mut prev: Vec<usize> = (0..=n).collect();
    let mut curr = vec![0usize; n + 1];
    for i in 1..=m {
        curr[0] = i;
        for j in 1..=n {
            let cost = usize::from(a_chars[i - 1] != b_chars[j - 1]);
            curr[j] = (prev[j] + 1).min(curr[j - 1] + 1).min(prev[j - 1] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[n]
}

/// Suggests up to `max_results` closest candidate identifiers using Levenshtein distance
/// and substring affinity.
pub(crate) fn suggest_closest(
    needle: &str,
    candidates: &[&str],
    max_results: usize,
) -> Vec<String> {
    if candidates.is_empty() || max_results == 0 {
        return Vec::new();
    }
    let needle_lc = needle.to_ascii_lowercase();
    let mut scored: Vec<(usize, usize, &str)> = candidates
        .iter()
        .map(|&cand| {
            let dist = levenshtein(&needle_lc, cand);
            let cand_lc = cand.to_ascii_lowercase();
            let substr_bonus = if cand_lc.contains(&needle_lc) || needle_lc.contains(&cand_lc) {
                0
            } else {
                1
            };
            (substr_bonus, dist, cand)
        })
        .collect();
    scored.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then_with(|| a.1.cmp(&b.1))
            .then_with(|| a.2.cmp(b.2))
    });

    let max_dist = (needle.chars().count() / 2 + 2).max(3);
    let mut out: Vec<String> = scored
        .iter()
        .filter(|(sub, dist, _)| *sub == 0 || *dist <= max_dist)
        .take(max_results)
        .map(|(_, _, c)| (*c).to_string())
        .collect();

    if out.is_empty() {
        out = scored
            .into_iter()
            .take(max_results.min(3))
            .map(|(_, _, c)| c.to_string())
            .collect();
    }
    out
}

/// Generates crisp, copy-pasteable next CLI commands from proof checks and open review pins.
pub(crate) fn build_next_actions_for_checks(
    file_path: &str,
    checks: &[CheckItem],
    has_pins: bool,
) -> Vec<String> {
    let q = shell_quote_arg(file_path);
    let mut actions = Vec::new();
    let mut seen = BTreeSet::new();
    let mut push = |actions: &mut Vec<String>, cmd: String| {
        if seen.insert(cmd.clone()) {
            actions.push(cmd);
        }
    };

    let mut needs_solve = false;
    let mut needs_cal = false;
    let mut needs_cam = false;
    let mut needs_board = false;
    let mut needs_harness = false;
    let mut needs_inspect = false;

    for c in checks {
        if c.severity == Severity::Pass {
            continue;
        }
        match c.code {
            DiagnosticCode::Cal => needs_cal = true,
            DiagnosticCode::Metrology => push(&mut actions, "parts schema scan-diff --json".into()),
            DiagnosticCode::Draft => push(&mut actions, format!("parts mold {q} --json")),
            DiagnosticCode::Ampacity => push(&mut actions, format!("parts circuit {q} --json")),
            DiagnosticCode::RfBlocked => push(&mut actions, format!("parts rf {q} --json")),
            DiagnosticCode::EmiLeak | DiagnosticCode::Vswr => {
                push(&mut actions, format!("parts em {q} --json"))
            }
            DiagnosticCode::Shatter => push(&mut actions, format!("parts mpm {q} --json")),
            DiagnosticCode::IpLeak => push(&mut actions, format!("parts multiphase {q} --json")),
            DiagnosticCode::Runaway | DiagnosticCode::Swell => {
                push(&mut actions, format!("parts battery {q} --json"))
            }
            DiagnosticCode::Choked | DiagnosticCode::Shock => {
                push(&mut actions, format!("parts compressible {q} --json"))
            }
            DiagnosticCode::FatigueLife | DiagnosticCode::Delam | DiagnosticCode::Moisture => {
                push(&mut actions, format!("parts durability {q} --json"))
            }
            DiagnosticCode::SurrogateOod => push(&mut actions, format!("parts try {q} --json")),
            DiagnosticCode::FovClip => push(&mut actions, format!("parts optics {q} --json")),
            DiagnosticCode::FingerProbe
            | DiagnosticCode::Pinch
            | DiagnosticCode::Choke
            | DiagnosticCode::BurnRisk
            | DiagnosticCode::Compliance => push(&mut actions, format!("parts comply {q} --json")),
            DiagnosticCode::Feel => push(&mut actions, format!("parts feel {q} --json")),
            DiagnosticCode::WrenchSwing
            | DiagnosticCode::ToolAccess
            | DiagnosticCode::ErgoTorque => push(&mut actions, format!("parts ergo {q} --json")),
            DiagnosticCode::Galvanic | DiagnosticCode::Chem | DiagnosticCode::UvDegrade => {
                push(&mut actions, format!("parts env {q} --json"))
            }
            DiagnosticCode::PackShock => push(&mut actions, format!("parts pack {q} --json")),
            DiagnosticCode::Hotspot
            | DiagnosticCode::WeldWarp
            | DiagnosticCode::Recoater
            | DiagnosticCode::PowderTrap => {
                push(&mut actions, format!("parts metal-fab {q} --json"))
            }
            DiagnosticCode::Binding => push(&mut actions, format!("parts linkage {q} --json")),
            DiagnosticCode::RepairScore => push(&mut actions, format!("parts repair {q} --json")),
            DiagnosticCode::Buckle | DiagnosticCode::Whirl => {
                push(&mut actions, format!("parts buckle {q} --json"))
            }
            DiagnosticCode::Sinkage | DiagnosticCode::Arching => {
                push(&mut actions, format!("parts dem {q} --json"))
            }
            DiagnosticCode::Scuff | DiagnosticCode::Pitting | DiagnosticCode::WearLife => {
                push(&mut actions, format!("parts tribology {q} --json"))
            }
            DiagnosticCode::VibePsd | DiagnosticCode::SrsExceed => {
                push(&mut actions, format!("parts vibe {q} --json"))
            }
            DiagnosticCode::RadHot | DiagnosticCode::RadCold => {
                push(&mut actions, format!("parts rad {q} --json"))
            }
            DiagnosticCode::Saturation | DiagnosticCode::EddyHeat => {
                push(&mut actions, format!("parts mag {q} --json"))
            }
            DiagnosticCode::Diffraction | DiagnosticCode::ThermalLens => {
                push(&mut actions, format!("parts wave-optics {q} --json"))
            }
            DiagnosticCode::SputterLife | DiagnosticCode::KnudsenHeat => {
                push(&mut actions, format!("parts plasma {q} --json"))
            }
            DiagnosticCode::Fit
            | DiagnosticCode::Wall
            | DiagnosticCode::Clash
            | DiagnosticCode::Overhang
            | DiagnosticCode::Retain => needs_solve = true,
            DiagnosticCode::Gouge | DiagnosticCode::Clamp | DiagnosticCode::Chatter => {
                needs_cam = true;
            }
            DiagnosticCode::Creepage => needs_board = true,
            DiagnosticCode::Bend => needs_harness = true,
            DiagnosticCode::Solid
            | DiagnosticCode::Approx
            | DiagnosticCode::Stale
            | DiagnosticCode::Ref
            | DiagnosticCode::Unit
            | DiagnosticCode::SketchDof => needs_inspect = true,
        }
    }

    if needs_solve {
        push(
            &mut actions,
            format!("parts solve {q} --objective balanced --write --json"),
        );
    }
    if needs_cal {
        push(
            &mut actions,
            "parts calibrate generate --format 3mf -o coupon.3mf".into(),
        );
        push(&mut actions, "parts calibrate show --json".into());
    }
    if needs_cam {
        push(&mut actions, format!("parts cam {q} --json"));
    }
    if needs_board {
        push(&mut actions, format!("parts board {q} --json"));
    }
    if needs_harness {
        push(&mut actions, format!("parts harness {q} --json"));
    }
    if needs_inspect {
        push(&mut actions, format!("parts inspect {q} --json"));
    }
    if has_pins {
        push(&mut actions, format!("parts notes {q} --json"));
    }
    if actions.is_empty() {
        push(
            &mut actions,
            format!("parts render {q} --views quad --changes -o diff.png"),
        );
        push(
            &mut actions,
            format!("parts build {q} --format step -o out.step"),
        );
    }
    actions
}

/// Shell-quotes an argument only when it contains whitespace or shell metacharacters.
pub(crate) fn shell_quote_arg(s: &str) -> String {
    if s.is_empty()
        || s.chars()
            .any(|c| c.is_whitespace() || matches!(c, '\'' | '"' | '$' | '`' | ';' | '&' | '|'))
    {
        format!("'{}'", s.replace('\'', "'\\''"))
    } else {
        s.to_string()
    }
}

macro_rules! outln {
    () => {{
        let _ = $crate::cli::output::emit_stdout("");
    }};
    ($($arg:tt)*) => {{
        let _ = $crate::cli::output::emit_stdout(&format!($($arg)*));
    }};
}

macro_rules! out {
    ($($arg:tt)*) => {{
        let _ = $crate::cli::output::emit_stdout_raw(&format!($($arg)*));
    }};
}

/// Emits either a structured JSON error envelope (when `--json` or `PARTS_JSON=1` is active)
/// or writes a plain line to stderr without panicking on `BrokenPipe`.
pub(crate) fn emit_error_or_json(msg: &str) {
    if is_active_json_mode() {
        let trimmed = msg.strip_prefix("error:").map(str::trim).unwrap_or(msg);
        let code = classify_error_code(trimmed);
        let line = extract_line_from_error(trimmed);
        let next_actions = vec!["parts schema --json".to_string()];
        let _ = emit_cli_error(true, code, trimmed, line, &[], &next_actions);
    } else {
        emit_error(msg);
    }
}

macro_rules! errln {
    () => {{
        $crate::cli::output::emit_error("");
    }};
    ($($arg:tt)*) => {{
        $crate::cli::output::emit_error_or_json(&format!($($arg)*));
    }};
}

pub(super) use errln;
pub(super) use out;
pub(super) use outln;
