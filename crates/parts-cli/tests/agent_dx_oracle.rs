#![forbid(unsafe_code)]

//! Wave 2 (`GIN-5870` / `v3.1.0`) — 10× Agent-First CLI & MCP Developer Experience Oracle.
//!
//! End-to-end verification of:
//!   1. `parts review samples/bearing-block.parts --json` (pins, checks, params, diff, adjoint levers, next_actions)
//!   2. `parts set` surgical rewrite (`--check --json`, preserves comments & blank lines), `#UNIT!`, `#RANGE!` + `--force`, `#REF!` Levenshtein suggestion
//!   3. `parts schema --json` & `parts schema set --json` (all workflow groups, verbs, and 17 hard physical diagnostic codes)
//!   4. `parts init` across all 5 templates (`bracket`, `enclosure`, `mechanism`, `cnc`, `mechatronic`) — each compiles watertight & passes `parts check` with 0 failures
//!   5. Structured JSON error envelopes (`{"ok": false, "error_code": ...}`) on bad face / missing file & `PARTS_JSON=1`
//!   6. Real OS pipe `BrokenPipe` test on spawned `parts` binary — zero Rust panic
//!   7. Live stdio 18-tool MCP JSON-RPC round-trip for `parts_review` and `parts_set`

use serde_json::{Value, json};
use std::collections::HashSet;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};

static TMP_SEQ: AtomicUsize = AtomicUsize::new(1);

fn parts_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_parts"))
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("canonical repo root")
}

fn temp_dir(tag: &str) -> PathBuf {
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "parts-agent-dx-{tag}-{}-{seq}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    ));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn run_parts(args: &[&str]) -> Output {
    Command::new(parts_bin())
        .current_dir(repo_root())
        .args(args)
        .output()
        .unwrap_or_else(|e| panic!("failed to run parts {:?}: {e}", args))
}

fn run_parts_env(args: &[&str], envs: &[(&str, &str)]) -> Output {
    let mut cmd = Command::new(parts_bin());
    cmd.current_dir(repo_root()).args(args);
    for &(k, v) in envs {
        cmd.env(k, v);
    }
    cmd.output()
        .unwrap_or_else(|e| panic!("failed to run parts {:?}: {e}", args))
}

fn parse_stdout_json(out: &Output) -> Value {
    let s = String::from_utf8_lossy(&out.stdout);
    serde_json::from_str(&s).unwrap_or_else(|e| {
        panic!(
            "expected valid JSON on stdout (exit={:?}): {e}\nstdout:\n{s}\nstderr:\n{}",
            out.status.code(),
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

// ============================================================================
// 1. `parts review` one-shot briefing + `PARTS_JSON=1`
// ============================================================================

#[test]
fn oracle_1_review_briefing_pins_checks_params_levers_and_next_actions() {
    let out = run_parts(&["review", "samples/bearing-block.parts", "--json"]);
    assert_eq!(
        out.status.code(),
        Some(0),
        "bearing-block review should pass:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let body = parse_stdout_json(&out);

    assert_eq!(body["ok"], true);
    assert_eq!(body["passed"], true);
    assert_eq!(body["fail_count"], 0);
    assert!(body["pass_count"].as_u64().unwrap() >= 3);
    assert!(body["title"].as_str().unwrap().contains("Bearing"));
    assert_eq!(body["material"], "PETG");
    assert!(
        body["summary"].as_str().unwrap().contains("pass"),
        "missing summary digest: {body}"
    );

    // Pins loaded from samples/bearing-block.view.toml
    let pins = body["pins"].as_array().expect("pins array");
    assert!(
        pins.len() >= 2,
        "expected >=2 pins from bearing-block.view.toml, got {pins:?}"
    );
    assert!(
        pins.iter()
            .any(|p| p["face"] == "housing.seat" && p["note"].is_string())
    );

    // Declared params with line numbers and bounds
    let params = body["params"].as_array().expect("params array");
    assert!(params.len() >= 5);
    assert!(
        params
            .iter()
            .any(|p| p["name"] == "wall" && p["unit"] == "mm" && p["line"].as_u64().unwrap() > 0)
    );

    // Diff section present
    assert!(body["diff"]["git_status"].is_string());
    assert!(body["diff"]["summary"].is_string());

    // Top 3-5 adjoint sensitivity levers
    let levers = body["levers"].as_array().expect("levers array");
    assert!(
        (1..=5).contains(&levers.len()),
        "expected 1..=5 levers, got {}",
        levers.len()
    );
    assert!(levers[0]["param"].is_string());
    assert!(levers[0]["d_sf_per_mm"].is_f64());
    assert!(levers[0]["d_mass_g_per_mm"].is_f64());
    assert!(
        levers[0]["suggestion"]
            .as_str()
            .unwrap()
            .starts_with("parts set "),
        "lever suggestion should be copy-pasteable parts set command: {}",
        levers[0]
    );

    // Concrete copy-pasteable next_actions
    let next_actions = body["next_actions"].as_array().expect("next_actions array");
    assert!(!next_actions.is_empty());
    assert!(
        next_actions
            .iter()
            .any(|a| a.as_str().unwrap_or("").contains("parts notes")),
        "expected `parts notes` action when open pins exist: {next_actions:?}"
    );

    // Failing override exits 1 with issues + solve/set next_actions
    let fail_out = run_parts(&[
        "review",
        "samples/bearing-block.parts",
        "--param",
        "pitch=34",
        "--json",
    ]);
    assert_eq!(fail_out.status.code(), Some(1));
    let fail_body = parse_stdout_json(&fail_out);
    assert_eq!(fail_body["passed"], false);
    assert!(fail_body["fail_count"].as_u64().unwrap() > 0);
    let issues = fail_body["issues"].as_array().unwrap();
    assert!(!issues.is_empty(), "expected failing issues list");
    assert!(issues[0]["code"].as_str().unwrap().starts_with('#'));

    // `PARTS_JSON=1` auto-enables JSON without `--json`
    let env_out = run_parts_env(
        &["review", "samples/bearing-block.parts"],
        &[("PARTS_JSON", "1")],
    );
    assert_eq!(env_out.status.code(), Some(0));
    let env_body = parse_stdout_json(&env_out);
    assert_eq!(env_body["ok"], true);
}

// ============================================================================
// 2. `parts set`: happy path, comment preservation, #UNIT!, #RANGE!, --force, #REF!
// ============================================================================

#[test]
fn oracle_2_set_surgical_edit_unit_range_force_and_ref_suggestions() {
    let dir = temp_dir("set");
    let model = dir.join("block.parts");
    let orig_src = std::fs::read_to_string(repo_root().join("samples/bearing-block.parts"))
        .expect("read sample bearing-block");
    std::fs::write(&model, &orig_src).expect("write temp copy");
    let model_s = model.to_str().unwrap();

    // 2a. Happy path with `--check --json` + comment preservation
    let ok_out = run_parts(&[
        "set",
        model_s,
        "wall=6.0mm",
        "pitch=58 mm",
        "--check",
        "--json",
    ]);
    assert_eq!(
        ok_out.status.code(),
        Some(0),
        "parts set happy path failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&ok_out.stdout),
        String::from_utf8_lossy(&ok_out.stderr)
    );
    let body = parse_stdout_json(&ok_out);
    assert_eq!(body["ok"], true);
    assert_eq!(body["checked"], true);
    assert_eq!(body["before_passed"], true);
    assert_eq!(body["after_passed"], true);
    assert_eq!(body["before_fail_count"], 0);
    assert_eq!(body["after_fail_count"], 0);
    assert!(body["mass_after_g"].as_f64().unwrap() > body["mass_before_g"].as_f64().unwrap());
    let changes = body["changes"].as_array().unwrap();
    assert_eq!(changes.len(), 2);
    assert_eq!(changes[0]["name"], "wall");
    assert!((changes[0]["old_value"].as_f64().unwrap() - 5.0).abs() < 1e-3);
    assert!((changes[0]["new_value"].as_f64().unwrap() - 6.0).abs() < 1e-3);

    // Verify comments, blank lines, and range declarations are preserved verbatim!
    let updated_src = std::fs::read_to_string(&model).unwrap();
    assert!(updated_src.contains("# 608-2RS Pillow-Block Bearing Housing"));
    assert!(
        updated_src
            .contains("# Parametric dimensions (live sliders; Keep surgically rewrites one token)")
    );
    assert!(
        updated_src.contains("param wall   = 6.0 mm   in 1.4..9.0     step 0.5  \"Tower wall\"")
    );
    assert!(
        updated_src.contains("param pitch  = 58.0 mm  in 32.0..72.0   step 1.0  \"Bolt pitch\"")
    );
    assert_eq!(updated_src.lines().count(), orig_src.lines().count());

    // 2b. `#UNIT!` rejection when supplying `deg` for a `mm` param
    let unit_out = run_parts(&["set", model_s, "wall=45deg", "--json"]);
    assert_eq!(unit_out.status.code(), Some(2));
    let unit_err = parse_stdout_json(&unit_out);
    assert_eq!(unit_err["ok"], false);
    assert_eq!(unit_err["error_code"], "#UNIT!");
    assert!(unit_err["line"].as_u64().unwrap() > 0);
    assert!(!unit_err["suggestions"].as_array().unwrap().is_empty());

    // 2c. `#RANGE!` rejection when out of declared `in 1.4..9.0` bounds
    let range_out = run_parts(&["set", model_s, "wall=25mm", "--json"]);
    assert_eq!(range_out.status.code(), Some(2));
    let range_err = parse_stdout_json(&range_out);
    assert_eq!(range_err["ok"], false);
    assert_eq!(range_err["error_code"], "#RANGE!");
    assert!(
        range_err["next_actions"]
            .as_array()
            .unwrap()
            .iter()
            .any(|a| a.as_str().unwrap_or("").contains("--force")),
        "expected --force recovery action: {range_err}"
    );

    // 2d. `--force` overrides declared range cleanly
    let force_out = run_parts(&["set", model_s, "wall=10.5mm", "--force", "--json"]);
    assert_eq!(force_out.status.code(), Some(0));
    let force_body = parse_stdout_json(&force_out);
    assert_eq!(force_body["ok"], true);
    assert_eq!(force_body["forced"], true);
    assert!(std::fs::read_to_string(&model).unwrap().contains("10.5 mm"));

    // 2e. `#REF!` with Levenshtein suggestion on misspelled param name (`wal` -> `wall`)
    let ref_out = run_parts(&["set", model_s, "wal=5.0mm", "--json"]);
    assert_eq!(ref_out.status.code(), Some(2));
    let ref_err = parse_stdout_json(&ref_out);
    assert_eq!(ref_err["ok"], false);
    assert_eq!(ref_err["error_code"], "#REF!");
    let suggs: Vec<&str> = ref_err["suggestions"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert!(
        suggs.contains(&"wall"),
        "expected Levenshtein suggestion 'wall' for 'wal', got {suggs:?}"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 3. `parts schema` offline catalog + command zoom
// ============================================================================

#[test]
fn oracle_3_schema_catalog_and_command_zoom() {
    let skill = run_parts(&["skill", "--tokens", "--json"]);
    assert!(skill.status.success());
    let tokens = parse_stdout_json(&skill)["tokens_estimate"]
        .as_u64()
        .unwrap();
    assert!(tokens < 2000, "skill budget exceeded at {tokens} tokens");

    let out = run_parts(&["schema", "--json"]);
    assert_eq!(out.status.code(), Some(0));
    let body = parse_stdout_json(&out);
    assert_eq!(body["ok"], true);
    assert_eq!(body["version"], env!("CARGO_PKG_VERSION"));

    let commands = body["commands"].as_array().expect("commands array");
    let cmd_names: HashSet<&str> = commands.iter().filter_map(|c| c["name"].as_str()).collect();
    for required in [
        "review",
        "set",
        "schema",
        "init",
        "check",
        "inspect",
        "measure",
        "diff",
        "notes",
        "render",
        "build",
        "cam",
        "solve",
        "decompile",
        "board",
        "harness",
        "mcp",
        "skill",
    ] {
        assert!(
            cmd_names.contains(required),
            "schema missing verb '{required}'"
        );
    }

    let diags = body["diagnostics"].as_array().expect("diagnostics array");
    let diag_codes: HashSet<&str> = diags.iter().filter_map(|d| d["code"].as_str()).collect();
    assert!(
        diag_codes.len() >= 16,
        "expected all >=16 hard physical diagnostic codes, got {}",
        diag_codes.len()
    );
    for code in [
        "#UNIT!",
        "#REF!",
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
    ] {
        assert!(
            diag_codes.contains(code),
            "schema missing diagnostic {code}"
        );
    }

    // Zoom into `parts schema set --json`
    let zoom = run_parts(&["schema", "set", "--json"]);
    assert_eq!(zoom.status.code(), Some(0));
    let zbody = parse_stdout_json(&zoom);
    assert_eq!(zbody["ok"], true);
    assert_eq!(zbody["command"]["name"], "set");
    assert_eq!(zbody["command"]["group"], "Safe Param Edits");

    // Unknown command returns structured `#REF!` with Levenshtein suggestion
    let bad = run_parts(&["schema", "reveiw", "--json"]);
    assert_eq!(bad.status.code(), Some(2));
    let bad_body = parse_stdout_json(&bad);
    assert_eq!(bad_body["ok"], false);
    assert_eq!(bad_body["error_code"], "#REF!");
    assert!(
        bad_body["suggestions"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s == "review"),
        "expected suggestion 'review' for 'reveiw': {bad_body}"
    );
}

// ============================================================================
// 4. `parts init` across all 5 templates — each compiles watertight & passes `parts check`
// ============================================================================

#[test]
fn oracle_4_init_all_five_templates_compile_watertight_and_pass_check() {
    let dir = temp_dir("init");

    for tmpl in ["bracket", "enclosure", "mechanism", "cnc", "mechatronic"] {
        let dest = dir.join(format!("my-{tmpl}.parts"));
        let dest_s = dest.to_str().unwrap();

        let init_out = run_parts(&["init", dest_s, "--template", tmpl, "--json"]);
        assert_eq!(
            init_out.status.code(),
            Some(0),
            "parts init --template {tmpl} failed:\nstdout:\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&init_out.stdout),
            String::from_utf8_lossy(&init_out.stderr)
        );
        let init_body = parse_stdout_json(&init_out);
        assert_eq!(init_body["ok"], true);
        assert_eq!(init_body["template"], tmpl);
        assert!(dest.is_file());

        // Refuses overwrite without --force (#IO!)
        let refuse = run_parts(&["init", dest_s, "--template", tmpl, "--json"]);
        assert_eq!(refuse.status.code(), Some(2));
        let ref_body = parse_stdout_json(&refuse);
        assert_eq!(ref_body["ok"], false);
        assert_eq!(ref_body["error_code"], "#IO!");

        // Overwrites cleanly with --force
        let forced = run_parts(&["init", dest_s, "--template", tmpl, "--force", "--json"]);
        assert_eq!(forced.status.code(), Some(0));

        // Must compile watertight and pass `parts check` with 0 failures!
        let chk = run_parts(&["check", dest_s, "--json"]);
        assert_eq!(
            chk.status.code(),
            Some(0),
            "template '{tmpl}' failed `parts check`:\nstdout:\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&chk.stdout),
            String::from_utf8_lossy(&chk.stderr)
        );
        let chk_body = parse_stdout_json(&chk);
        assert_eq!(
            chk_body["passed"], true,
            "template '{tmpl}' check: {chk_body}"
        );
        assert_eq!(
            chk_body["fail_count"], 0,
            "template '{tmpl}' fails: {chk_body}"
        );
        assert_eq!(
            chk_body["watertight"], true,
            "template '{tmpl}' not watertight"
        );
    }

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 5. Structured JSON error envelopes on bad face / missing file
// ============================================================================

#[test]
fn oracle_5_structured_json_error_envelopes_on_bad_face_and_missing_file() {
    // Bad face in `parts inspect`
    let bad_face = run_parts(&["inspect", "bearing-block", "housing.seet", "--json"]);
    assert_eq!(bad_face.status.code(), Some(1));
    let bf = parse_stdout_json(&bad_face);
    assert_eq!(bf["ok"], false);
    assert_eq!(bf["error_code"], "#REF!");
    assert!(bf["message"].is_string());
    assert!(
        bf["suggestions"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s == "housing.seat"),
        "expected Levenshtein suggestion 'housing.seat' for 'housing.seet': {bf}"
    );
    assert!(!bf["next_actions"].as_array().unwrap().is_empty());

    // Missing file in `parts inspect`
    let missing = run_parts(&[
        "inspect",
        "/tmp/definitely_missing_parts_model_310.parts",
        "--json",
    ]);
    assert_eq!(missing.status.code(), Some(2));
    let mf = parse_stdout_json(&missing);
    assert_eq!(mf["ok"], false);
    assert_eq!(mf["error_code"], "#IO!");
    assert!(mf["message"].is_string());
    assert!(!mf["next_actions"].as_array().unwrap().is_empty());

    // Missing file via PARTS_JSON=1 without explicit `--json`
    let missing_env = run_parts_env(
        &["check", "/tmp/definitely_missing_parts_model_310.parts"],
        &[("PARTS_JSON", "1")],
    );
    assert_eq!(missing_env.status.code(), Some(2));
    let mfe = parse_stdout_json(&missing_env);
    assert_eq!(mfe["ok"], false);
    assert_eq!(mfe["error_code"], "#IO!");
}

// ============================================================================
// 6. Real OS pipe `BrokenPipe` test — zero Rust panic
// ============================================================================

#[test]
fn oracle_6_broken_pipe_exits_cleanly_without_panic() {
    for args in [
        vec!["inspect", "bearing-block"],
        vec!["schema"],
        vec!["--help"],
    ] {
        let mut child = Command::new(parts_bin())
            .current_dir(repo_root())
            .args(&args)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap_or_else(|e| panic!("failed to spawn parts {:?}: {e}", args));

        // Read a tiny 1-byte chunk (or drop immediately) to force OS EPIPE / BrokenPipe
        let mut stdout = child.stdout.take().expect("piped stdout");
        let mut one = [0u8; 1];
        let _ = stdout.read(&mut one);
        drop(stdout); // Immediately close read end of the OS pipe!

        let mut stderr_str = String::new();
        if let Some(mut stderr) = child.stderr.take() {
            let _ = stderr.read_to_string(&mut stderr_str);
        }
        let status = child.wait().expect("wait child");

        assert!(
            !stderr_str.contains("panicked at")
                && !stderr_str.contains("BrokenPipe")
                && !stderr_str.contains("failed printing to stdout"),
            "parts {:?} panicked on BrokenPipe! status={:?}\nstderr:\n{}",
            args,
            status.code(),
            stderr_str
        );
        assert_eq!(
            status.code(),
            Some(0),
            "expected clean exit 0 on BrokenPipe for parts {:?}, got {:?}\nstderr:\n{}",
            args,
            status.code(),
            stderr_str
        );
    }
}

// ============================================================================
// 7. Live 18-tool MCP JSON-RPC round-trip (`parts_review` & `parts_set`)
// ============================================================================

#[test]
fn oracle_7_mcp_18_tools_review_and_set_roundtrip() {
    let dir = temp_dir("mcp18");
    let model = dir.join("block.parts");
    let sidecar = dir.join("block.view.toml");
    std::fs::copy(repo_root().join("samples/bearing-block.parts"), &model).unwrap();
    std::fs::copy(
        repo_root().join("samples/bearing-block.view.toml"),
        &sidecar,
    )
    .unwrap();
    let model_s = model.to_str().unwrap();

    let requests = format!(
        "{}\n{}\n{}\n{}\n{}\n{}\n",
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": { "name": "agent-dx-oracle", "version": "4.0.0" }
            }
        }),
        json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
        json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/list" }),
        json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "parts_review",
                "arguments": { "file": model_s }
            }
        }),
        json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "parts_set",
                "arguments": {
                    "file": model_s,
                    "params": { "wall": "6.0mm" },
                    "check": true
                }
            }
        }),
        json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "parts_set",
                "arguments": {
                    "file": model_s,
                    "assignments": ["wall=99mm"]
                }
            }
        }),
    );

    let mut child = Command::new(parts_bin())
        .current_dir(repo_root())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn parts mcp");

    child
        .stdin
        .take()
        .unwrap()
        .write_all(requests.as_bytes())
        .unwrap();
    let out = child.wait_with_output().expect("wait parts mcp");
    assert!(
        out.status.success(),
        "parts mcp failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );

    let lines: Vec<Value> = String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).expect("valid jsonrpc line"))
        .collect();
    assert_eq!(lines.len(), 5, "expected 5 JSON-RPC responses");

    // 7a. Server version & 44 tools
    assert_eq!(
        lines[0]["result"]["serverInfo"]["version"],
        env!("CARGO_PKG_VERSION")
    );
    let tools = lines[1]["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 44, "expected exact 44 MCP tools");
    let names: HashSet<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert!(names.contains("parts_review"));
    assert!(names.contains("parts_set"));

    // 7b. `parts_review` response
    assert_eq!(lines[2]["result"]["isError"], false);
    let rev: Value =
        serde_json::from_str(lines[2]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(rev["ok"], true);
    assert_eq!(rev["passed"], true);
    assert!(rev["pins"].as_array().unwrap().len() >= 2);
    assert!(!rev["levers"].as_array().unwrap().is_empty());

    // 7c. `parts_set` happy path with check=true
    assert_eq!(lines[3]["result"]["isError"], false);
    let set_ok: Value =
        serde_json::from_str(lines[3]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(set_ok["ok"], true);
    assert_eq!(set_ok["after_passed"], true);
    assert!(std::fs::read_to_string(&model).unwrap().contains("6.0 mm"));

    // 7d. `parts_set` out-of-range returns structured `#RANGE!` error envelope
    assert_eq!(lines[4]["result"]["isError"], true);
    let set_err: Value =
        serde_json::from_str(lines[4]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(set_err["ok"], false);
    assert_eq!(set_err["error_code"], "#RANGE!");

    let _ = std::fs::remove_dir_all(&dir);
    let _ = Path::new("samples/bearing-block.parts");
}
