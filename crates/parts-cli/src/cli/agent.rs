#![forbid(unsafe_code)]

//! Agent-first compound CLI verbs:
//! - `parts review` — one-shot engineering briefing (pins, checks, params, diff, adjoint levers, next_actions)
//! - `parts set`    — surgical, unit- and range-checked parameter mutation (`#REF!`, `#UNIT!`, `#RANGE!`)
//! - `parts schema` — offline self-describing CLI & diagnostic catalog
//! - `parts init`   — scaffold verified, compiling `.parts` templates

use super::output::{
    self, build_next_actions_for_checks, emit_cli_error, emit_json, emit_usage_error, outln,
    shell_quote_arg, suggest_closest,
};
use super::{load_model_for_cli, parse_param_kv, resolve_model_disk_path, truncate_str};
use crate::multiphysics;
use parts_lang::PartDoc;
use parts_proof::{ProofOptions, Severity};
use serde::Serialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;

// ============================================================================
// Structured Error Type Shared Between CLI and MCP
// ============================================================================

#[derive(Debug, Clone, Serialize)]
pub(crate) struct AgentOpError {
    pub code: &'static str,
    pub message: String,
    pub line: Option<usize>,
    pub suggestions: Vec<String>,
    pub next_actions: Vec<String>,
}

impl AgentOpError {
    pub(crate) fn to_json_value(&self) -> Value {
        json!({
            "ok": false,
            "error_code": self.code,
            "message": self.message,
            "line": self.line,
            "suggestions": self.suggestions,
            "next_actions": self.next_actions,
        })
    }

    pub(crate) fn emit_cli(&self, json_mode: bool) -> i32 {
        emit_cli_error(
            json_mode,
            self.code,
            &self.message,
            self.line,
            &self.suggestions,
            &self.next_actions,
        )
    }
}

// ============================================================================
// 1. `parts review`
// ============================================================================

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewPinJson {
    pub id: String,
    pub face: String,
    pub note: String,
    pub author: String,
    pub resolved: bool,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewIssueJson {
    pub code: String,
    pub severity: String,
    pub title: String,
    pub face: Option<String>,
    pub source_line: Option<usize>,
    pub measured: String,
    pub limit: String,
    pub detail: String,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewParamJson {
    pub name: String,
    pub label: String,
    pub value: f32,
    pub default: f32,
    pub min: f32,
    pub max: f32,
    pub step: f32,
    pub unit: String,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewParamDiffJson {
    pub name: String,
    pub from: f32,
    pub to: f32,
    pub unit: String,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewDiffJson {
    pub baseline: String,
    pub git_status: String,
    pub changed: bool,
    pub changed_params: Vec<ReviewParamDiffJson>,
    pub summary: String,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewLeverJson {
    pub param: String,
    pub d_sf_per_mm: f64,
    pub d_mass_g_per_mm: f64,
    pub sf_per_gram: f64,
    pub suggested_delta: f64,
    pub unit: String,
    pub suggestion: String,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ReviewPayload {
    pub ok: bool,
    pub file: String,
    pub title: String,
    pub material: String,
    pub passed: bool,
    pub pass_count: usize,
    pub warn_count: usize,
    pub fail_count: usize,
    pub mass_g: f32,
    pub summary: String,
    pub pins: Vec<ReviewPinJson>,
    pub issues: Vec<ReviewIssueJson>,
    pub params: Vec<ReviewParamJson>,
    pub diff: ReviewDiffJson,
    pub levers: Vec<ReviewLeverJson>,
    pub next_actions: Vec<String>,
}

/// Core `parts review` computation shared by both CLI (`parts review`) and MCP (`parts_review`).
pub(crate) fn build_review_payload(
    file: &str,
    cal_path: Option<&Path>,
    overrides: &BTreeMap<String, f32>,
) -> Result<ReviewPayload, AgentOpError> {
    let (doc, mesh, sidecar) = load_model_for_cli(file, overrides).map_err(|e| AgentOpError {
        code: output::classify_error_code(&e),
        message: e.clone(),
        line: output::extract_line_from_error(&e),
        suggestions: Vec::new(),
        next_actions: vec!["parts schema --json".into()],
    })?;

    let cal = match cal_path {
        Some(p) => parts_proof::load_calibration(p).map_err(|e| AgentOpError {
            code: output::classify_error_code(&e),
            message: e,
            line: None,
            suggestions: Vec::new(),
            next_actions: vec!["parts calibrate show --json".into()],
        })?,
        None => parts_proof::default_calibration(),
    };

    let mut effective = doc.current_params();
    for (k, v) in overrides {
        effective.insert(k.clone(), *v);
    }

    let report =
        parts_proof::evaluate_with_options(&doc, &mesh, &effective, &cal, &ProofOptions::default());

    let pins: Vec<ReviewPinJson> = sidecar
        .pins
        .iter()
        .map(|p| ReviewPinJson {
            id: p.id.clone(),
            face: p.face.clone(),
            note: p.text.clone(),
            author: p.author.clone(),
            resolved: p.resolved,
        })
        .collect();
    let open_pin_count = pins.iter().filter(|p| !p.resolved).count();

    let issues: Vec<ReviewIssueJson> = report
        .checks
        .iter()
        .filter(|c| c.severity != Severity::Pass)
        .map(|c| {
            let sev = match c.severity {
                Severity::Fail => "fail",
                Severity::Warn => "warn",
                Severity::Pass => "pass",
            };
            let source_line = c
                .face
                .as_deref()
                .and_then(|f| lookup_face_source_line(&doc, f))
                .or_else(|| lookup_rule_line_for_check(&doc, &c.title, c.face.as_deref()));
            ReviewIssueJson {
                code: c.code.as_str().to_string(),
                severity: sev.to_string(),
                title: c.title.clone(),
                face: c.face.clone(),
                source_line,
                measured: c.measured.clone(),
                limit: c.limit.clone(),
                detail: c.detail.clone(),
            }
        })
        .collect();

    let params: Vec<ReviewParamJson> = doc
        .params
        .iter()
        .map(|p| ReviewParamJson {
            name: p.name.clone(),
            label: p.label.clone(),
            value: effective.get(&p.name).copied().unwrap_or(p.value),
            default: p.default,
            min: p.min,
            max: p.max,
            step: p.step,
            unit: p.unit.clone(),
            line: p.line,
        })
        .collect();

    let diff = compute_review_diff(file, &doc, &effective);

    let load_n = parts_proof::extract_must_hold_rules(&doc)
        .first()
        .map(|r| r.force_n)
        .unwrap_or(35.0);

    let levers: Vec<ReviewLeverJson> = if !doc.params.is_empty() {
        let grad_report = multiphysics::run_gradients(&doc, &mesh, load_n);
        let q = shell_quote_arg(file);
        grad_report
            .gradients
            .into_iter()
            .take(5)
            .map(|g| {
                let param_spec = doc.params.iter().find(|p| p.name == g.param_name);
                let target_val = if let Some(ps) = param_spec {
                    let delta = if g.suggested_delta.abs() > 1e-6 {
                        g.suggested_delta as f32
                    } else if g.d_sf_dp >= 0.0 {
                        ps.step.max(0.2)
                    } else {
                        -ps.step.max(0.2)
                    };
                    (g.current_value as f32 + delta).clamp(ps.min, ps.max)
                } else {
                    (g.current_value + g.suggested_delta) as f32
                };
                let val_str = format_clean_f32(target_val);
                let suggestion = if g.unit.is_empty() {
                    format!("parts set {q} {}={val_str} --check", g.param_name)
                } else {
                    format!("parts set {q} {}={val_str}{} --check", g.param_name, g.unit)
                };
                ReviewLeverJson {
                    param: g.param_name,
                    d_sf_per_mm: g.d_sf_dp,
                    d_mass_g_per_mm: g.d_mass_dp,
                    sf_per_gram: g.sf_per_gram,
                    suggested_delta: g.suggested_delta,
                    unit: g.unit,
                    suggestion,
                }
            })
            .collect()
    } else {
        Vec::new()
    };

    let mut next_actions = build_next_actions_for_checks(file, &report.checks, open_pin_count > 0);
    if !report.passed
        && let Some(top) = levers.first()
        && !next_actions.contains(&top.suggestion)
    {
        next_actions.insert(0, top.suggestion.clone());
    }

    let passed = report.passed && report.fail_count == 0;
    let summary = format!(
        "{} ({}) · {} pass / {} warn / {} fail · {:.1} g · {} open pin(s)",
        doc.title,
        doc.material,
        report.pass_count,
        report.warn_count,
        report.fail_count,
        mesh.total_mass_g,
        open_pin_count
    );

    Ok(ReviewPayload {
        ok: true,
        file: file.to_string(),
        title: doc.title,
        material: doc.material,
        passed,
        pass_count: report.pass_count,
        warn_count: report.warn_count,
        fail_count: report.fail_count,
        mass_g: mesh.total_mass_g,
        summary,
        pins,
        issues,
        params,
        diff,
        levers,
        next_actions,
    })
}

pub(super) fn cmd_review(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut cal_path: Option<PathBuf> = None;
    let mut strict = false;
    let mut json = output::has_json_flag(args);
    let mut overrides = BTreeMap::new();

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--cal=") {
            cal_path = Some(PathBuf::from(val));
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--param=") {
            match parse_param_kv(val) {
                Ok((k, v)) => {
                    overrides.insert(k, v);
                }
                Err(e) => return emit_usage_error(json, &e, None),
            }
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts review <file> [--cal <cal.toml>] [--strict] [--param k=v ...] [--json]"
                );
                return 0;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--strict" => {
                strict = true;
                i += 1;
            }
            "--cal" => {
                let Some(v) = args.get(i + 1) else {
                    return emit_usage_error(json, "--cal requires a calibration TOML path", None);
                };
                cal_path = Some(PathBuf::from(v));
                i += 2;
            }
            "--param" => {
                let Some(kv) = args.get(i + 1) else {
                    return emit_usage_error(json, "--param requires k=v", None);
                };
                match parse_param_kv(kv) {
                    Ok((k, v)) => {
                        overrides.insert(k, v);
                    }
                    Err(e) => return emit_usage_error(json, &e, None),
                }
                i += 2;
            }
            a if a.starts_with('-') => {
                return emit_usage_error(
                    json,
                    &format!("unknown option '{a}' for review"),
                    Some("parts review <file> [--cal <cal.toml>] [--strict] [--json]"),
                );
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else {
                    return emit_usage_error(
                        json,
                        &format!("unexpected argument '{pos}'"),
                        Some("parts review <file> [--cal <cal.toml>] [--json]"),
                    );
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        return emit_usage_error(
            json,
            "missing required <file> argument",
            Some("parts review <file> [--cal <cal.toml>] [--json]"),
        );
    };

    let payload = match build_review_payload(&file, cal_path.as_deref(), &overrides) {
        Ok(p) => p,
        Err(err) => return err.emit_cli(json),
    };

    if json {
        let ser_code = emit_json(&payload);
        if ser_code != 0 {
            return ser_code;
        }
    } else {
        outln!("Review: {}", payload.summary);
        outln!("  File: {} · Diff: {}", payload.file, payload.diff.summary);

        if !payload.pins.is_empty() {
            outln!("\nReview Pins ({}):", payload.pins.len());
            for pin in &payload.pins {
                let tag = if pin.resolved { "DONE" } else { "OPEN" };
                outln!("  [{tag}] {} @{}: {}", pin.id, pin.face, pin.note);
            }
        }

        if !payload.issues.is_empty() {
            outln!("\nIssues ({}):", payload.issues.len());
            for iss in &payload.issues {
                let loc = iss
                    .source_line
                    .map(|l| format!(" (line {l})"))
                    .unwrap_or_default();
                let face = iss.face.as_deref().unwrap_or("model");
                outln!(
                    "  [{}] {} {} @{face}{loc}: {} (limit {})",
                    iss.severity.to_ascii_uppercase(),
                    iss.code,
                    iss.title,
                    iss.measured,
                    iss.limit
                );
            }
        }

        if !payload.levers.is_empty() {
            outln!("\nTop Parametric Levers:");
            for lv in &payload.levers {
                outln!(
                    "  {:<16} dSF/dp={:+.3}  dMass/dp={:+.2} g/{}  -> {}",
                    truncate_str(&lv.param, 16),
                    lv.d_sf_per_mm,
                    lv.d_mass_g_per_mm,
                    if lv.unit.is_empty() { "unit" } else { &lv.unit },
                    lv.suggestion
                );
            }
        }

        if !payload.params.is_empty() {
            outln!("\nParameters ({}):", payload.params.len());
            for p in &payload.params {
                outln!(
                    "  {:<16} = {} {}  [{}..{} step {}]  (L{})",
                    truncate_str(&p.name, 16),
                    format_clean_f32(p.value),
                    p.unit,
                    format_clean_f32(p.min),
                    format_clean_f32(p.max),
                    format_clean_f32(p.step),
                    p.line
                );
            }
        }

        if !payload.next_actions.is_empty() {
            outln!("\nNext Actions:");
            for act in &payload.next_actions {
                outln!("  $ {act}");
            }
        }
    }

    let failed = !payload.passed || payload.fail_count > 0 || (strict && payload.warn_count > 0);
    if failed { 1 } else { 0 }
}

fn lookup_face_source_line(doc: &PartDoc, face_path: &str) -> Option<usize> {
    if let Some(&ln) = doc.face_source_lines.get(face_path) {
        return Some(ln);
    }
    if let Some(end) = face_path.find(']')
        && let Some(&ln) = doc.face_source_lines.get(&face_path[..=end])
    {
        return Some(ln);
    }
    if let Some((part, _)) = face_path.split_once('.')
        && let Some(&ln) = doc.face_source_lines.get(part)
    {
        return Some(ln);
    }
    None
}

fn lookup_rule_line_for_check(doc: &PartDoc, title: &str, face: Option<&str>) -> Option<usize> {
    if let Some(f) = face
        && let Some(r) = doc.must_rules.iter().find(|r| r.raw.contains(f))
    {
        return Some(r.line);
    }
    let lower_title = title.to_ascii_lowercase();
    doc.must_rules
        .iter()
        .find(|r| {
            let rl = r.raw.to_ascii_lowercase();
            (lower_title.contains("wall") && rl.contains("wall"))
                || (lower_title.contains("fit") && rl.contains("fit("))
                || (lower_title.contains("clash") && rl.contains("no_clash"))
                || (lower_title.contains("watertight") && rl.contains("watertight"))
                || (lower_title.contains("hold") && rl.contains("hold"))
        })
        .map(|r| r.line)
}

fn compute_review_diff(
    file: &str,
    doc: &PartDoc,
    effective: &BTreeMap<String, f32>,
) -> ReviewDiffJson {
    let mut changed_params = Vec::new();
    let disk_path = doc
        .source_path
        .clone()
        .or_else(|| resolve_model_disk_path(file));

    // Try comparing against git HEAD when file lives in a git repository
    if let Some(ref p) = disk_path
        && let Some((git_status, head_doc)) = inspect_git_baseline(p)
    {
        if let Some(ref hdoc) = head_doc {
            for cur in &doc.params {
                let cur_val = effective.get(&cur.name).copied().unwrap_or(cur.value);
                if let Some(base) = hdoc.params.iter().find(|bp| bp.name == cur.name)
                    && (cur_val - base.value).abs() > 1e-4
                {
                    changed_params.push(ReviewParamDiffJson {
                        name: cur.name.clone(),
                        from: base.value,
                        to: cur_val,
                        unit: cur.unit.clone(),
                    });
                }
            }
        }
        let changed = git_status != "clean" || !changed_params.is_empty();
        let summary = if !changed {
            "clean vs HEAD".to_string()
        } else if !changed_params.is_empty() {
            let items: Vec<String> = changed_params
                .iter()
                .map(|c| {
                    format!(
                        "{}: {}->{} {}",
                        c.name,
                        format_clean_f32(c.from),
                        format_clean_f32(c.to),
                        c.unit
                    )
                    .trim()
                    .to_string()
                })
                .collect();
            format!("{git_status} vs HEAD ({})", items.join(", "))
        } else {
            format!("{git_status} vs HEAD")
        };
        return ReviewDiffJson {
            baseline: "HEAD".into(),
            git_status,
            changed,
            changed_params,
            summary,
        };
    }

    // Fallback: compare effective overrides against file's declared values
    for cur in &doc.params {
        if let Some(&ov) = effective.get(&cur.name)
            && (ov - cur.value).abs() > 1e-4
        {
            changed_params.push(ReviewParamDiffJson {
                name: cur.name.clone(),
                from: cur.value,
                to: ov,
                unit: cur.unit.clone(),
            });
        }
    }
    let changed = !changed_params.is_empty();
    let summary = if changed {
        format!("{} parameter override(s)", changed_params.len())
    } else if disk_path.is_some() {
        "not tracked in git (0 overrides)".into()
    } else {
        "built-in sample (0 overrides)".into()
    };
    ReviewDiffJson {
        baseline: "declared".into(),
        git_status: "not_in_git".into(),
        changed,
        changed_params,
        summary,
    }
}

fn inspect_git_baseline(path: &Path) -> Option<(String, Option<PartDoc>)> {
    let abs = std::fs::canonicalize(path).ok()?;
    let dir = abs.parent()?;
    let top = Command::new("git")
        .current_dir(dir)
        .args(["rev-parse", "--show-toplevel"])
        .output()
        .ok()?;
    if !top.status.success() {
        return None;
    }
    let repo_root_raw = String::from_utf8_lossy(&top.stdout).trim().to_string();
    let repo_root =
        std::fs::canonicalize(&repo_root_raw).unwrap_or_else(|_| PathBuf::from(&repo_root_raw));
    let rel = abs.strip_prefix(&repo_root).ok()?;
    let rel_posix = rel
        .components()
        .map(|c| c.as_os_str().to_string_lossy().to_string())
        .collect::<Vec<_>>()
        .join("/");

    let status_out = Command::new("git")
        .current_dir(&repo_root)
        .args(["status", "--porcelain", "--", &rel_posix])
        .output()
        .ok()?;
    let status_str = String::from_utf8_lossy(&status_out.stdout);
    let git_status = if status_str.trim().is_empty() {
        "clean".to_string()
    } else if status_str.starts_with("??") {
        "untracked".to_string()
    } else {
        "modified".to_string()
    };

    let spec = format!("HEAD:{rel_posix}");
    let head_doc = Command::new("git")
        .current_dir(&repo_root)
        .args(["show", &spec])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .and_then(|src| parts_lang::parse_parts(&src, Some(&abs)).ok());

    Some((git_status, head_doc))
}

// ============================================================================
// 2. `parts set`
// ============================================================================

#[derive(Debug, Clone, Serialize)]
pub(crate) struct ParamChangeJson {
    pub name: String,
    pub old_value: f32,
    pub new_value: f32,
    pub unit: String,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct SetPayload {
    pub ok: bool,
    pub file: String,
    pub forced: bool,
    pub changes: Vec<ParamChangeJson>,
    pub checked: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub before_passed: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub after_passed: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub before_fail_count: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub after_fail_count: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_before_g: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_after_g: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_delta_g: Option<f32>,
    pub next_actions: Vec<String>,
}

/// Parses a `name=value[unit]` assignment token (e.g. `wall=5.5mm`, `wall=5.5 mm`, `wall=5.5`).
pub(crate) fn parse_set_assignment(raw: &str) -> Result<(String, f32, String), String> {
    let (name_raw, val_raw) = raw
        .split_once('=')
        .ok_or_else(|| format!("expected `name=value` assignment, got '{raw}'"))?;
    let name = name_raw.trim();
    if name.is_empty() || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return Err(format!("invalid parameter identifier '{name}' in '{raw}'"));
    }

    let val_trim = val_raw.trim();
    if val_trim.is_empty() {
        return Err(format!("missing numeric value for '{name}' in '{raw}'"));
    }

    let bytes = val_trim.as_bytes();
    let mut idx = 0usize;
    if idx < bytes.len() && (bytes[idx] == b'+' || bytes[idx] == b'-') {
        idx += 1;
    }
    let mut saw_digit = false;
    while idx < bytes.len() && bytes[idx].is_ascii_digit() {
        saw_digit = true;
        idx += 1;
    }
    if idx < bytes.len() && bytes[idx] == b'.' {
        idx += 1;
        while idx < bytes.len() && bytes[idx].is_ascii_digit() {
            saw_digit = true;
            idx += 1;
        }
    }
    if saw_digit && idx < bytes.len() && (bytes[idx] == b'e' || bytes[idx] == b'E') {
        let save = idx;
        idx += 1;
        if idx < bytes.len() && (bytes[idx] == b'+' || bytes[idx] == b'-') {
            idx += 1;
        }
        let exp_start = idx;
        while idx < bytes.len() && bytes[idx].is_ascii_digit() {
            idx += 1;
        }
        if idx == exp_start {
            idx = save;
        }
    }
    if !saw_digit {
        return Err(format!(
            "invalid numeric value '{val_trim}' for parameter '{name}'"
        ));
    }

    let num_str = &val_trim[..idx];
    let val: f32 = num_str
        .parse()
        .map_err(|_| format!("cannot parse '{num_str}' as a number for '{name}'"))?;
    if !val.is_finite() {
        return Err(format!("non-finite numeric value for '{name}'"));
    }
    let unit = val_trim[idx..].trim().to_string();
    Ok((name.to_string(), val, unit))
}

fn convert_compatible_unit(
    val: f32,
    supplied_unit: &str,
    declared_unit: &str,
) -> Result<f32, String> {
    let sup = supplied_unit.trim();
    let dec = declared_unit.trim();
    if sup.is_empty() || sup.eq_ignore_ascii_case(dec) {
        return Ok(val);
    }
    if dec.is_empty() {
        return Err(format!(
            "unit '{sup}' supplied for dimensionless scalar parameter"
        ));
    }

    // Length conversions
    let len_mm = |u: &str| -> Option<f32> {
        match u.to_ascii_lowercase().as_str() {
            "mm" => Some(1.0),
            "cm" => Some(10.0),
            "m" => Some(1000.0),
            "in" | "inch" => Some(25.4),
            _ => None,
        }
    };
    if let (Some(s_mm), Some(d_mm)) = (len_mm(sup), len_mm(dec)) {
        return Ok(val * (s_mm / d_mm));
    }

    // Angle conversions
    let ang_deg = |u: &str| -> Option<f32> {
        match u.to_ascii_lowercase().as_str() {
            "deg" | "°" => Some(1.0),
            "rad" => Some(180.0 / std::f32::consts::PI),
            _ => None,
        }
    };
    if let (Some(s_deg), Some(d_deg)) = (ang_deg(sup), ang_deg(dec)) {
        return Ok(val * (s_deg / d_deg));
    }

    // Temperature alias C / °C
    if matches!(sup, "C" | "°C") && matches!(dec, "C" | "°C") {
        return Ok(val);
    }

    Err(format!(
        "incompatible unit '{sup}' for parameter declared in '{dec}'"
    ))
}

/// Core surgical parameter mutation shared by both CLI (`parts set`) and MCP (`parts_set`).
pub(crate) fn execute_set_params(
    file: &str,
    assignments: &[(String, f32, String)],
    force: bool,
    run_check: bool,
    cal_path: Option<&Path>,
) -> Result<SetPayload, AgentOpError> {
    let q = shell_quote_arg(file);
    if assignments.is_empty() {
        return Err(AgentOpError {
            code: "#USAGE!",
            message: "at least one `name=value` assignment is required".into(),
            line: None,
            suggestions: Vec::new(),
            next_actions: vec![format!("parts review {q} --json")],
        });
    }

    let disk_path = resolve_model_disk_path(file).ok_or_else(|| AgentOpError {
        code: "#IO!",
        message: format!("file not found on disk: '{file}'"),
        line: None,
        suggestions: Vec::new(),
        next_actions: vec![
            format!("parts init {q} --template bracket"),
            "parts schema set --json".into(),
        ],
    })?;

    let raw_src = std::fs::read_to_string(&disk_path).map_err(|e| AgentOpError {
        code: "#IO!",
        message: format!("failed to read {}: {e}", disk_path.display()),
        line: None,
        suggestions: Vec::new(),
        next_actions: vec!["parts schema set --json".into()],
    })?;

    let doc = parts_lang::parse_parts(&raw_src, Some(&disk_path)).map_err(|e| AgentOpError {
        code: output::classify_error_code(&e),
        message: e.clone(),
        line: output::extract_line_from_error(&e),
        suggestions: Vec::new(),
        next_actions: vec![format!("parts check {q} --json")],
    })?;

    let param_names: Vec<&str> = doc.params.iter().map(|p| p.name.as_str()).collect();
    let mut validated: Vec<(String, f32, f32, String, usize)> =
        Vec::with_capacity(assignments.len());

    for (name, raw_val, supplied_unit) in assignments {
        let Some(spec) = doc.params.iter().find(|p| p.name == *name) else {
            let suggestions = suggest_closest(name, &param_names, 4);
            let mut next_actions = vec![format!("parts review {q} --json")];
            if let Some(first) = suggestions.first() {
                next_actions.insert(
                    0,
                    format!(
                        "parts set {q} {first}={}{} --check",
                        format_clean_f32(*raw_val),
                        supplied_unit
                    ),
                );
            }
            return Err(AgentOpError {
                code: "#REF!",
                message: format!("unknown parameter '{name}' in {}", doc.title),
                line: None,
                suggestions,
                next_actions,
            });
        };

        let converted =
            convert_compatible_unit(*raw_val, supplied_unit, &spec.unit).map_err(|reason| {
                let suggested =
                    format!("{}={}{}", spec.name, format_clean_f32(*raw_val), spec.unit);
                AgentOpError {
                    code: "#UNIT!",
                    message: format!("#UNIT! parameter '{}': {reason}", spec.name),
                    line: Some(spec.line),
                    suggestions: vec![suggested.clone()],
                    next_actions: vec![format!("parts set {q} {suggested} --check")],
                }
            })?;

        let has_bounds = spec.max > spec.min;
        if has_bounds && !force && (converted < spec.min - 1e-5 || converted > spec.max + 1e-5) {
            let clamped = converted.clamp(spec.min, spec.max);
            let clamped_assign =
                format!("{}={}{}", spec.name, format_clean_f32(clamped), spec.unit);
            let forced_assign =
                format!("{}={}{}", spec.name, format_clean_f32(converted), spec.unit);
            return Err(AgentOpError {
                code: "#RANGE!",
                message: format!(
                    "#RANGE! parameter '{}' = {} {} is outside declared bounds {}..{} {}",
                    spec.name,
                    format_clean_f32(converted),
                    spec.unit,
                    format_clean_f32(spec.min),
                    format_clean_f32(spec.max),
                    spec.unit
                ),
                line: Some(spec.line),
                suggestions: vec![clamped_assign.clone()],
                next_actions: vec![
                    format!("parts set {q} {clamped_assign} --check"),
                    format!("parts set {q} {forced_assign} --force --check"),
                ],
            });
        }

        validated.push((
            spec.name.clone(),
            spec.value,
            converted,
            spec.unit.clone(),
            spec.line,
        ));
    }

    let cal = if run_check {
        Some(match cal_path {
            Some(p) => parts_proof::load_calibration(p).map_err(|e| AgentOpError {
                code: output::classify_error_code(&e),
                message: e,
                line: None,
                suggestions: Vec::new(),
                next_actions: vec!["parts calibrate show --json".into()],
            })?,
            None => parts_proof::default_calibration(),
        })
    } else {
        None
    };

    let (before_passed, before_fail_count, mass_before_g) =
        if let Some(ref cal) = cal {
            let before_mesh = parts_lang::build_scene_for_doc(&doc, &BTreeMap::new(), 0.0)
                .map_err(|e| AgentOpError {
                    code: output::classify_error_code(&e),
                    message: format!("failed to build pre-edit solid: {e}"),
                    line: output::extract_line_from_error(&e),
                    suggestions: Vec::new(),
                    next_actions: vec![format!("parts check {q} --json")],
                })?;
            let before_rep = parts_proof::evaluate(&doc, &before_mesh, &doc.current_params(), cal);
            (
                Some(before_rep.passed && before_rep.fail_count == 0),
                Some(before_rep.fail_count),
                Some(before_mesh.total_mass_g),
            )
        } else {
            (None, None, None)
        };

    let mut updated_src = raw_src.clone();
    let mut changes = Vec::with_capacity(validated.len());
    for (name, old_val, new_val, unit, line) in validated {
        updated_src =
            parts_lang::rewrite_param_in_source(&updated_src, &name, new_val).map_err(|e| {
                AgentOpError {
                    code: "#PARSE!",
                    message: format!("failed to rewrite parameter '{name}': {e}"),
                    line: Some(line),
                    suggestions: Vec::new(),
                    next_actions: vec![format!("parts review {q} --json")],
                }
            })?;
        changes.push(ParamChangeJson {
            name,
            old_value: old_val,
            new_value: new_val,
            unit,
            line,
        });
    }

    // Verify the rewritten source still parses cleanly before touching disk!
    let updated_doc =
        parts_lang::parse_parts(&updated_src, Some(&disk_path)).map_err(|e| AgentOpError {
            code: output::classify_error_code(&e),
            message: format!("rewritten source failed to parse: {e}"),
            line: output::extract_line_from_error(&e),
            suggestions: Vec::new(),
            next_actions: vec![format!("parts check {q} --json")],
        })?;

    std::fs::write(&disk_path, updated_src.as_bytes()).map_err(|e| AgentOpError {
        code: "#IO!",
        message: format!("failed to write {}: {e}", disk_path.display()),
        line: None,
        suggestions: Vec::new(),
        next_actions: Vec::new(),
    })?;

    let (after_passed, after_fail_count, mass_after_g, next_actions) = if let Some(ref cal) = cal {
        let after_mesh = parts_lang::build_scene_for_doc(&updated_doc, &BTreeMap::new(), 0.0)
            .map_err(|e| AgentOpError {
                code: output::classify_error_code(&e),
                message: format!("updated model failed to build: {e}"),
                line: output::extract_line_from_error(&e),
                suggestions: Vec::new(),
                next_actions: vec![format!("parts review {q} --json")],
            })?;
        let after_rep = parts_proof::evaluate(
            &updated_doc,
            &after_mesh,
            &updated_doc.current_params(),
            cal,
        );
        let sidecar = parts_lang::load_sidecar(&disk_path);
        let has_open_pins = sidecar.pins.iter().any(|p| !p.resolved);
        let acts = build_next_actions_for_checks(file, &after_rep.checks, has_open_pins);
        (
            Some(after_rep.passed && after_rep.fail_count == 0),
            Some(after_rep.fail_count),
            Some(after_mesh.total_mass_g),
            acts,
        )
    } else {
        (
            None,
            None,
            None,
            vec![
                format!("parts review {q} --json"),
                format!("parts render {q} --changes -o diff.png"),
            ],
        )
    };

    let mass_delta_g = match (mass_before_g, mass_after_g) {
        (Some(b), Some(a)) => Some(a - b),
        _ => None,
    };

    Ok(SetPayload {
        ok: true,
        file: file.to_string(),
        forced: force,
        changes,
        checked: run_check,
        before_passed,
        after_passed,
        before_fail_count,
        after_fail_count,
        mass_before_g,
        mass_after_g,
        mass_delta_g,
        next_actions,
    })
}

fn looks_like_standalone_unit(tok: &str) -> bool {
    matches!(
        tok,
        "mm" | "cm"
            | "m"
            | "in"
            | "inch"
            | "deg"
            | "rad"
            | "N"
            | "MPa"
            | "%"
            | "W"
            | "cfm"
            | "C"
            | "°C"
            | "Hz"
            | "fins"
            | "N*m"
    )
}

pub(super) fn cmd_set(args: &[String]) -> i32 {
    let mut file: Option<String> = None;
    let mut raw_assignments: Vec<String> = Vec::new();
    let mut force = false;
    let mut check = false;
    let mut cal_path: Option<PathBuf> = None;
    let mut json = output::has_json_flag(args);

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--cal=") {
            cal_path = Some(PathBuf::from(val));
            i += 1;
            continue;
        }
        match arg {
            "-h" | "--help" => {
                outln!(
                    "usage: parts set <file> name=value [name2=value2 ...] [--force] [--check] [--cal <cal.toml>] [--json]"
                );
                return 0;
            }
            "--force" => {
                force = true;
                i += 1;
            }
            "--check" => {
                check = true;
                i += 1;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--cal" => {
                let Some(v) = args.get(i + 1) else {
                    return emit_usage_error(json, "--cal requires a calibration TOML path", None);
                };
                cal_path = Some(PathBuf::from(v));
                i += 2;
            }
            a if a.starts_with('-') => {
                return emit_usage_error(
                    json,
                    &format!("unknown option '{a}' for set"),
                    Some("parts set <file> name=value [...] [--force] [--check] [--json]"),
                );
            }
            pos => {
                if file.is_none() {
                    file = Some(pos.to_string());
                } else if !pos.contains('=')
                    && looks_like_standalone_unit(pos)
                    && let Some(prev) = raw_assignments.last_mut()
                {
                    // Support unquoted `wall=5.5 mm` split across two shell argv entries
                    prev.push(' ');
                    prev.push_str(pos);
                } else {
                    raw_assignments.push(pos.to_string());
                }
                i += 1;
            }
        }
    }

    let Some(file) = file else {
        return emit_usage_error(
            json,
            "missing required <file> argument",
            Some("parts set <file> name=value [...] [--force] [--check] [--json]"),
        );
    };

    let mut parsed_assignments = Vec::with_capacity(raw_assignments.len());
    for raw in &raw_assignments {
        match parse_set_assignment(raw) {
            Ok(a) => parsed_assignments.push(a),
            Err(e) => {
                return emit_usage_error(
                    json,
                    &e,
                    Some("parts set <file> name=value [...] [--force] [--check] [--json]"),
                );
            }
        }
    }

    let payload = match execute_set_params(
        &file,
        &parsed_assignments,
        force,
        check,
        cal_path.as_deref(),
    ) {
        Ok(p) => p,
        Err(err) => return err.emit_cli(json),
    };

    if json {
        let code = emit_json(&payload);
        if code != 0 {
            return code;
        }
    } else {
        outln!("Updated {}:", payload.file);
        for c in &payload.changes {
            outln!(
                "  {} (L{}): {} -> {} {}",
                c.name,
                c.line,
                format_clean_f32(c.old_value),
                format_clean_f32(c.new_value),
                c.unit
            );
        }
        if payload.checked {
            let bp = payload.before_passed.unwrap_or(false);
            let ap = payload.after_passed.unwrap_or(false);
            let mb = payload.mass_before_g.unwrap_or(0.0);
            let ma = payload.mass_after_g.unwrap_or(0.0);
            outln!(
                "  Check: {} ({} fail) -> {} ({} fail) · Mass: {:.1} g -> {:.1} g ({:+.1} g)",
                if bp { "PASS" } else { "FAIL" },
                payload.before_fail_count.unwrap_or(0),
                if ap { "PASS" } else { "FAIL" },
                payload.after_fail_count.unwrap_or(0),
                mb,
                ma,
                ma - mb
            );
        }
        if !payload.next_actions.is_empty() {
            outln!("  Next: {}", payload.next_actions[0]);
        }
    }

    if payload.checked && payload.after_passed == Some(false) {
        1
    } else {
        0
    }
}

fn format_clean_f32(val: f32) -> String {
    let mut s = format!("{val:.3}");
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    s
}
