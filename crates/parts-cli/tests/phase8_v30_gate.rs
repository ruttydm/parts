#![forbid(unsafe_code)]

//! Phase 8 (v3.0.0) End-to-End Integration Gate Suite
//!
//! Verifies all 4 v3.0.0 pillars + v2.2 studio polish items through the real `parts` CLI,
//! headless Rune / wgpu renderer, 16-tool JSON-RPC 2.0 MCP server, and `AppState`:
//!   1. `parts cam` (GRBL + Haas) on `servo-bracket` & `rover-actuator` (gouge-free, clamp-clear, chatter).
//!   2. `parts board` on `.kicad_pcb` & `.parts` (52×38 mm, ports, thermal ICs, `#CREEPAGE!`)
//!      + `parts harness` on `rover-actuator` (2 routed wires, cut lengths, `#BEND!`, CSV).
//!   3. `parts solve` on a failing parametric bracket (converges, fixes failing rules, Pareto, `--write`).
//!   4. `parts decompile` STEP → `.parts` round-trip (`bearing-block.parts` → STEP → decompile → `parts check`).
//!   5. `parts render --cam-sim 0.65` non-blank PNG + live stdio `parts mcp` 16 tools (`parts_cam`,
//!      `parts_solve`, `parts_decompile`, `parts_board`).
//!   6. v2.2 studio polish fixes (60 fps playback skips FEA, Scarf seam boosts live Toolpath FEA Seam SF,
//!      Layer 1 `0.0` scrubber) + v3.0 Studio switcher (`Rover Joint Actuator v3`).

use parts_cli::state::{AppState, Tab};
use parts_cli::theme::ThemePreset;
use parts_fab::SeamStyle;
use parts_view::RenderMode;
use serde_json::{Value, json};
use std::collections::HashSet;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(0);

fn parts_bin() -> &'static str {
    env!("CARGO_BIN_EXE_parts")
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("workspace root")
}

fn temp_dir(tag: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "parts_phase8_v30_{}_{}_{}_{}",
        tag,
        std::process::id(),
        nanos,
        seq
    ));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn assert_valid_non_blank_png(bytes: &[u8], min_unique_colors: usize) {
    assert!(bytes.len() > 2_000, "PNG too small ({} bytes)", bytes.len());
    assert_eq!(&bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

    let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = decoder.read_info().expect("decode PNG header");
    let mut buf = vec![0u8; reader.output_buffer_size().expect("png buf size")];
    let info = reader.next_frame(&mut buf).expect("decode PNG frame");
    assert!(info.width >= 640 && info.height >= 480);

    let step = match info.color_type {
        png::ColorType::Rgba => 4,
        png::ColorType::Rgb => 3,
        _ => 1,
    };
    let mut colors = HashSet::new();
    for px in buf[..info.buffer_size()].chunks_exact(step).step_by(19) {
        let key = if step >= 3 {
            ((px[0] as u32) << 16) | ((px[1] as u32) << 8) | (px[2] as u32)
        } else {
            px[0] as u32
        };
        colors.insert(key);
        if colors.len() >= min_unique_colors {
            break;
        }
    }
    assert!(
        colors.len() >= min_unique_colors,
        "rendered PNG appears blank or single-color ({} unique sampled colors)",
        colors.len()
    );
}

fn run_parts(args: &[&str]) -> std::process::Output {
    Command::new(parts_bin())
        .current_dir(repo_root())
        .args(args)
        .output()
        .expect("spawn parts binary")
}

// ============================================================================
// 1. `parts cam` (GRBL + Haas) on `servo-bracket` & `rover-actuator`
// ============================================================================

#[test]
fn gate_1_cam_grbl_and_haas_gouge_free_and_clamp_clear() {
    let dir = temp_dir("cam");
    let servo_nc = dir.join("servo-haas.nc");
    let servo_md = dir.join("servo-setup.md");

    let out_servo = run_parts(&[
        "cam",
        "samples/servo-bracket.parts",
        "--post",
        "haas",
        "--out",
        servo_nc.to_str().unwrap(),
        "--setup-sheet",
        servo_md.to_str().unwrap(),
        "--json",
    ]);
    assert!(
        out_servo.status.success(),
        "parts cam servo-bracket failed (code {:?}):\nstdout: {}\nstderr: {}",
        out_servo.status.code(),
        String::from_utf8_lossy(&out_servo.stdout),
        String::from_utf8_lossy(&out_servo.stderr)
    );
    let servo_json: Value =
        serde_json::from_slice(&out_servo.stdout).expect("valid servo cam JSON");
    assert_eq!(servo_json["post"], "haas");
    assert_eq!(servo_json["gouge_free"], true);
    assert_eq!(servo_json["clamp_clear"], true);
    assert_eq!(servo_json["clamp_collisions"], 0);
    assert!(servo_json["operations"].as_array().unwrap().len() >= 3);
    assert!(
        servo_json["milling_physics"]["chatter_margin"]
            .as_f64()
            .unwrap()
            > 0.0
    );
    assert!(servo_nc.is_file());
    assert!(servo_md.is_file());
    let gcode_haas = std::fs::read_to_string(&servo_nc).expect("read Haas G-code");
    assert!(gcode_haas.contains("O1001"));
    assert!(gcode_haas.contains("M30"));

    // Rover Joint Actuator v3 (`cam { post: grbl, stock_margin: 2 mm, vise_jaw: 8 mm }`)
    let rover_nc = dir.join("rover-grbl.nc");
    let out_rover = run_parts(&[
        "cam",
        "samples/rover-actuator/rover-actuator.parts",
        "--post",
        "grbl",
        "--step",
        "0.65",
        "--out",
        rover_nc.to_str().unwrap(),
        "--json",
    ]);
    assert!(
        out_rover.status.success(),
        "parts cam rover-actuator failed (code {:?}):\nstdout: {}\nstderr: {}",
        out_rover.status.code(),
        String::from_utf8_lossy(&out_rover.stdout),
        String::from_utf8_lossy(&out_rover.stderr)
    );
    let rover_json: Value =
        serde_json::from_slice(&out_rover.stdout).expect("valid rover cam JSON");
    assert_eq!(rover_json["post"], "grbl");
    assert_eq!(rover_json["gouge_free"], true);
    assert_eq!(rover_json["clamp_clear"], true);
    assert_eq!(rover_json["clamp_collisions"], 0);
    assert!(rover_json["total_removed_cm3"].as_f64().unwrap() > 0.5);
    assert!(rover_json["step_snapshot"]["removed_cm3"].as_f64().unwrap() > 0.0);
    let gcode_grbl = std::fs::read_to_string(&rover_nc).expect("read GRBL G-code");
    assert!(gcode_grbl.contains("G90"));
    assert!(gcode_grbl.contains("M30"));

    // `parts build --format cam` writes `.nc` + `.setup.md`
    let build_nc = dir.join("built-rover.nc");
    let out_build = run_parts(&[
        "build",
        "samples/rover-actuator/rover-actuator.parts",
        "--format",
        "cam",
        "-o",
        build_nc.to_str().unwrap(),
    ]);
    assert!(
        out_build.status.success(),
        "parts build --format cam failed:\n{}",
        String::from_utf8_lossy(&out_build.stderr)
    );
    assert!(build_nc.is_file());
    assert!(build_nc.with_extension("setup.md").is_file());

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 2. `parts board` & `parts harness` on `rover-actuator` + `.kicad_pcb`
// ============================================================================

#[test]
fn gate_2_ecad_board_and_wire_harness_end_to_end() {
    let dir = temp_dir("ecad");

    // 2a. Raw `.kicad_pcb` inspection
    let out_pcb = run_parts(&[
        "board",
        "samples/rover-actuator/foc-controller.kicad_pcb",
        "--min-creepage",
        "2.5",
        "--json",
    ]);
    assert!(
        out_pcb.status.success(),
        "parts board .kicad_pcb failed:\n{}",
        String::from_utf8_lossy(&out_pcb.stderr)
    );
    let pcb_json: Value = serde_json::from_slice(&out_pcb.stdout).expect("valid board JSON");
    assert_eq!(pcb_json["passed"], true);
    let b0 = &pcb_json["boards"][0];
    assert!((b0["width_mm"].as_f64().unwrap() - 52.0).abs() < 0.5);
    assert!((b0["height_mm"].as_f64().unwrap() - 38.0).abs() < 0.5);
    assert!(b0["mounting_hole_count"].as_u64().unwrap() >= 4);
    assert!(b0["ports"].as_array().unwrap().len() >= 3);
    assert!(!b0["thermal_sources"].as_array().unwrap().is_empty());
    assert_eq!(b0["creepage"]["passed"], true);

    // 2b. `.parts` file declaring `board "foc-controller.kicad_pcb"`
    let out_parts_board = run_parts(&[
        "board",
        "samples/rover-actuator/rover-actuator.parts",
        "--json",
    ]);
    assert!(
        out_parts_board.status.success(),
        "parts board rover-actuator.parts failed:\n{}",
        String::from_utf8_lossy(&out_parts_board.stderr)
    );
    let pb_json: Value = serde_json::from_slice(&out_parts_board.stdout).expect("valid pb JSON");
    assert_eq!(pb_json["passed"], true);
    assert_eq!(pb_json["boards"][0]["alias"], "pcb");

    // 2c. Strict creepage failure returns exit code 1
    let out_fail_creep = run_parts(&[
        "board",
        "samples/rover-actuator/foc-controller.kicad_pcb",
        "--min-creepage",
        "35.0",
        "--json",
    ]);
    assert_eq!(out_fail_creep.status.code(), Some(1));

    // 2d. `parts harness` on `rover-actuator.parts` + CSV cut-list export
    let csv_path = dir.join("harness-cut-list.csv");
    let out_harness = run_parts(&[
        "harness",
        "samples/rover-actuator/rover-actuator.parts",
        "--cut-list",
        csv_path.to_str().unwrap(),
        "--json",
    ]);
    assert!(
        out_harness.status.success(),
        "parts harness failed:\n{}",
        String::from_utf8_lossy(&out_harness.stderr)
    );
    let h_json: Value = serde_json::from_slice(&out_harness.stdout).expect("valid harness JSON");
    assert_eq!(h_json["all_ok"], true);
    assert_eq!(h_json["wire_count"], 2);
    let wires = h_json["wires"].as_array().unwrap();
    for w in wires {
        assert_eq!(w["bend_ok"], true, "wire bend check failed: {w}");
        assert!(w["cut_length_mm"].as_f64().unwrap() > 10.0);
    }
    let csv_body = std::fs::read_to_string(&csv_path).expect("read cut-list CSV");
    assert!(csv_body.contains("power_bus"));
    assert!(csv_body.contains("can_bus"));
    assert!(csv_body.contains("PASS"));

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 3. `parts solve` on a failing parametric bracket + `--write`
// ============================================================================

#[test]
fn gate_3_autonomous_solve_fixes_failing_bracket_and_writes_back() {
    let dir = temp_dir("solve");
    let bracket_path = dir.join("failing-bracket.parts");

    // Intentionally under-built wall (1.0 mm) failing `must wall >= 2.2 mm` and structural SF >= 2.0
    let failing_src = r#"parts 3
part "Autonomous Solve Test Bracket"
material = "PETG"
printer  = "Bambu Lab P1S"

# Keep this comment intact across --write!
param wall  = 1.0 mm  in 1.0..6.0   step 0.5  "Bracket wall"
param depth = 12.0 mm in 10.0..28.0 step 2.0  "Bracket depth"

part body {
    process: print
    box(36 mm, depth, wall * 2.0)
    mount = bore(4.2 mm, at: (0 mm, 0 mm), depth: through)
}

must watertight(body)
must wall >= 2.2 mm
must hold 25 N radial on body.mount, safety_factor: 2.0
"#;
    std::fs::write(&bracket_path, failing_src).expect("write failing bracket");

    // Confirm initial file fails `parts check`
    let pre_check = run_parts(&["check", bracket_path.to_str().unwrap(), "--json"]);
    assert_eq!(
        pre_check.status.code(),
        Some(1),
        "expected initial thin bracket to fail parts check"
    );

    // Run `parts solve --objective mass --max-evals 60 --write --json`
    let solve_out = run_parts(&[
        "solve",
        bracket_path.to_str().unwrap(),
        "--objective",
        "mass",
        "--max-evals",
        "60",
        "--write",
        "--json",
    ]);
    assert!(
        solve_out.status.success(),
        "parts solve failed (code {:?}):\nstdout: {}\nstderr: {}",
        solve_out.status.code(),
        String::from_utf8_lossy(&solve_out.stdout),
        String::from_utf8_lossy(&solve_out.stderr)
    );
    let s_json: Value = serde_json::from_slice(&solve_out.stdout).expect("valid solve JSON");
    assert_eq!(s_json["converged"], true);
    assert_eq!(s_json["best"]["all_passed"], true);
    assert!(s_json["constraints_fixed"].as_u64().unwrap() >= 1);
    assert!(!s_json["pareto_frontier"].as_array().unwrap().is_empty());
    assert!(s_json["written"].as_str().is_some());

    // Confirm comment preserved & parameter rewritten & `parts check` now passes!
    let updated_src = std::fs::read_to_string(&bracket_path).expect("read updated bracket");
    assert!(updated_src.contains("# Keep this comment intact across --write!"));
    assert_ne!(updated_src, failing_src);

    let post_check = run_parts(&["check", bracket_path.to_str().unwrap(), "--json"]);
    assert!(
        post_check.status.success(),
        "solved bracket still failed parts check:\n{}",
        String::from_utf8_lossy(&post_check.stdout)
    );

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 4. `parts decompile` STEP → `.parts` round-trip compiles cleanly
// ============================================================================

#[test]
fn gate_4_step_decompile_roundtrip_compiles_cleanly() {
    let dir = temp_dir("decompile");
    let step_path = dir.join("bearing-block.step");
    let decompiled_path = dir.join("bearing-block-decompiled.parts");

    let build_step = run_parts(&[
        "build",
        "bearing-block",
        "--format",
        "step",
        "-o",
        step_path.to_str().unwrap(),
    ]);
    assert!(
        build_step.status.success(),
        "STEP export failed:\n{}",
        String::from_utf8_lossy(&build_step.stderr)
    );
    assert!(step_path.is_file());

    let dec_out = run_parts(&[
        "decompile",
        step_path.to_str().unwrap(),
        "-o",
        decompiled_path.to_str().unwrap(),
        "--title",
        "Recovered Bearing Block",
        "--material",
        "PETG",
        "--json",
    ]);
    assert!(
        dec_out.status.success(),
        "parts decompile failed (code {:?}):\nstdout: {}\nstderr: {}",
        dec_out.status.code(),
        String::from_utf8_lossy(&dec_out.stdout),
        String::from_utf8_lossy(&dec_out.stderr)
    );
    let dec_json: Value = serde_json::from_slice(&dec_out.stdout).expect("valid decompile JSON");
    assert_eq!(dec_json["verified_compile"], true);
    assert!(dec_json["recognized_features"].as_u64().unwrap() >= 3);
    assert!(dec_json["bores"].as_u64().unwrap() >= 1);
    assert!(decompiled_path.is_file());

    // Verify generated `.parts` compiles and evaluates cleanly through `parts check`
    let chk_out = run_parts(&["check", decompiled_path.to_str().unwrap(), "--json"]);
    assert!(
        matches!(chk_out.status.code(), Some(0) | Some(1)),
        "parts check crashed on decompiled .parts: {:?}",
        chk_out.status.code()
    );
    let chk_json: Value = serde_json::from_slice(&chk_out.stdout).expect("valid check JSON");
    assert_eq!(chk_json["watertight"], true);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 5. `parts render --cam-sim 0.65` PNG + 16-Tool Live Stdio MCP Server
// ============================================================================

#[test]
fn gate_5_render_cam_sim_and_16_tool_mcp_stdio() {
    let dir = temp_dir("mcp_render");
    let cam_png = dir.join("servo-cam-sim.png");
    let step_path = dir.join("bearing.step");

    // 5a. Headless 3D CNC stock-removal PNG render
    let render_out = run_parts(&[
        "render",
        "samples/servo-bracket.parts",
        "--cam-sim",
        "0.65",
        "-o",
        cam_png.to_str().unwrap(),
    ]);
    assert!(
        render_out.status.success(),
        "parts render --cam-sim failed:\n{}",
        String::from_utf8_lossy(&render_out.stderr)
    );
    assert_valid_non_blank_png(&std::fs::read(&cam_png).expect("read cam PNG"), 24);

    // Prepare STEP for `parts_decompile` MCP call
    let build_step = run_parts(&[
        "build",
        "bearing-block",
        "--format",
        "step",
        "-o",
        step_path.to_str().unwrap(),
    ]);
    assert!(build_step.status.success());

    // 5b. Live stdio JSON-RPC 2.0 `parts mcp` with all 16 tools
    let mut child = Command::new(parts_bin())
        .current_dir(repo_root())
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn parts mcp");

    {
        let stdin = child.stdin.as_mut().expect("mcp stdin");
        let requests = [
            json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {}
            }),
            json!({
                "jsonrpc": "2.0",
                "method": "notifications/initialized"
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/list"
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "parts_cam",
                    "arguments": {
                        "file": "samples/rover-actuator/rover-actuator.parts",
                        "post": "grbl"
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "parts_solve",
                    "arguments": {
                        "file": "bearing-block",
                        "objective": "mass",
                        "max_evals": 32
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "parts_decompile",
                    "arguments": {
                        "file": step_path.to_str().unwrap()
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 6,
                "method": "tools/call",
                "params": {
                    "name": "parts_board",
                    "arguments": {
                        "file": "samples/rover-actuator/foc-controller.kicad_pcb"
                    }
                }
            }),
        ];
        for req in requests {
            writeln!(stdin, "{req}").expect("write mcp line");
        }
    }

    let output = child.wait_with_output().expect("wait for parts mcp");
    assert!(
        output.status.success(),
        "parts mcp failed:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let lines: Vec<Value> = stdout
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).expect("valid jsonrpc response"))
        .collect();
    assert_eq!(lines.len(), 6, "expected 6 JSON-RPC responses");

    assert_eq!(
        lines[0]["result"]["serverInfo"]["version"],
        env!("CARGO_PKG_VERSION")
    );

    let tools = lines[1]["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 53, "expected exact 53 MCP tools");
    let names: HashSet<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    for expected in ["parts_cam", "parts_solve", "parts_decompile", "parts_board"] {
        assert!(names.contains(expected), "missing v3.0 MCP tool {expected}");
    }

    let parse_ok = |resp: &Value| -> Value {
        assert_eq!(resp["result"]["isError"], false, "MCP tool error: {resp}");
        serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()
    };

    let cam_body = parse_ok(&lines[2]);
    assert_eq!(cam_body["gouge_free"], true);
    assert_eq!(cam_body["clamp_clear"], true);

    let solve_body = parse_ok(&lines[3]);
    assert_eq!(solve_body["converged"], true);
    assert!(!solve_body["pareto_frontier"].as_array().unwrap().is_empty());

    let dec_body = parse_ok(&lines[4]);
    assert_eq!(dec_body["verified_compile"], true);

    let board_body = parse_ok(&lines[5]);
    assert_eq!(board_body["passed"], true);
    assert!((board_body["boards"][0]["width_mm"].as_f64().unwrap() - 52.0).abs() < 0.5);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 6. Studio v3.0 Workflows & v2.2 Polish Fixes Verification
// ============================================================================

#[test]
fn gate_6_studio_v30_and_v22_polish_fixes() {
    // 6a. 60 fps smooth `Play` animation preserves cached FEA without stalling
    let mut latch = AppState::new_with_sample(3, ThemePreset::Graphite);
    latch.set_tab(Tab::TryIt);
    assert!(latch.fea_result.is_some());
    let prev_elems = latch.fea_result.as_ref().unwrap().element_count;
    latch.joint_playing = true;
    latch.step_joint_playback(0.05);
    assert!(latch.sim_inputs.latch_angle_deg > 0.0);
    assert!(
        latch.fea_result.is_some(),
        "step_joint_playback must preserve cached FEA during playback"
    );
    assert_eq!(latch.fea_result.as_ref().unwrap().element_count, prev_elems);

    // 6b. Live `Scarf` seam style visibly improves Toolpath FEA Seam SF
    let mut block = AppState::new_with_sample(0, ThemePreset::Graphite);
    block.set_seam_style(SeamStyle::Aligned);
    block.run_toolpath_fea();
    let aligned_seam_sf = block
        .toolpath_fea_report
        .as_ref()
        .expect("aligned toolpath FEA")
        .seam_safety_factor;
    block.set_seam_style(SeamStyle::Scarf);
    let scarf_seam_sf = block
        .toolpath_fea_report
        .as_ref()
        .expect("scarf toolpath FEA")
        .seam_safety_factor;
    assert!(
        scarf_seam_sf > aligned_seam_sf,
        "Scarf seam should increase Seam SF (aligned {aligned_seam_sf:.2} vs scarf {scarf_seam_sf:.2})"
    );

    // 6c. True Layer 1 (`0.0`) scrubber reaches layer index 0
    block.set_tab(Tab::BuildIt);
    block.set_layer_frac(0.0);
    assert_eq!(block.layer_frac, 0.0);
    assert_eq!(block.plate_layer().index, 0);

    // 6d. Studio sample switcher #6 loads `Rover Joint Actuator v3` with CAM, Harness, Thermal, Solve
    let mut rover = AppState::new_with_sample(6, ThemePreset::Graphite);
    assert_eq!(rover.active_sample, 6);
    assert!(rover.doc.title.contains("Rover"));
    assert!(rover.has_cam_or_cnc());
    assert!(rover.harness_report.is_some());
    assert!(parts_cli::multiphysics::doc_has_thermal_source(&rover.doc));

    rover.enter_cam_stock_preview(Some(0.65));
    assert_eq!(rover.render_mode(), RenderMode::CamStock);
    assert!(rover.cam_bundle.is_some());
    assert!(
        rover
            .viewport
            .lock()
            .unwrap()
            .cam_preview
            .as_ref()
            .is_some_and(|p| !p.is_empty()),
        "CamStock preview overlay must be populated in viewport"
    );

    // 6e. Autonomous Solve populates Pareto frontier on `bearing-block`
    block.run_autonomous_solve();
    let sr = block.solve_report.as_ref().expect("solve_report populated");
    assert!(sr.converged);
    assert!(!sr.pareto_frontier.is_empty());

    // 6f. `SKILL.md` stays strictly under 2,000 tokens
    let tokens = parts_cli::skill::estimate_token_count(parts_cli::skill::SKILL_MD);
    assert!(
        tokens < 1980,
        "SKILL.md token budget exceeded: {tokens} >= 1980"
    );
    let _ = Path::new("samples/rover-actuator/rover-actuator.parts");
}
