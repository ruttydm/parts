#![forbid(unsafe_code)]

use parts_cli::cli::snap_state_to_png_bytes;
use parts_cli::skill::estimate_token_count;
use parts_cli::state::{AppState, DiffLineKind, Tab};
use parts_cli::theme::ThemePreset;
use parts_cli::ui;
use serde_json::{Value, json};
use std::collections::HashSet;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

fn parts_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_parts"))
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "parts-phase1-oracle-{tag}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    ));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn assert_valid_non_blank_png(png_bytes: &[u8], min_colors: usize) {
    assert!(
        png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "invalid PNG signature"
    );
    let decoder = png::Decoder::new(std::io::Cursor::new(png_bytes));
    let mut reader = decoder.read_info().expect("decode PNG info");
    let mut buf = vec![0u8; reader.output_buffer_size().expect("png buf size")];
    let info = reader.next_frame(&mut buf).expect("decode PNG frame");
    assert!(info.width >= 128 && info.height >= 128);

    let mut colors: HashSet<[u8; 3]> = HashSet::new();
    for px in buf[..info.buffer_size()]
        .as_chunks::<4>()
        .0
        .iter()
        .step_by(31)
    {
        colors.insert([px[0], px[1], px[2]]);
        if colors.len() >= min_colors {
            break;
        }
    }
    assert!(
        colors.len() >= min_colors,
        "PNG appears blank (only {} distinct sampled colors)",
        colors.len()
    );
}

#[test]
fn p1_skill_tokens_under_2000_and_install_all_targets() {
    let dir = temp_dir("skill");
    let repo_dir = dir.join("repo");
    let home_dir = dir.join("home");
    std::fs::create_dir_all(&repo_dir).unwrap();
    std::fs::create_dir_all(&home_dir).unwrap();

    // 1. `parts skill --tokens --json`
    let tok_out = Command::new(parts_bin())
        .args(["skill", "--tokens", "--json"])
        .output()
        .expect("run parts skill --tokens --json");
    assert!(
        tok_out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&tok_out.stderr)
    );
    let tok_json: Value = serde_json::from_slice(&tok_out.stdout).expect("valid skill json");
    let tokens = tok_json["tokens_estimate"]
        .as_u64()
        .expect("tokens_estimate");
    assert!(
        tokens > 200 && tokens < 2000,
        "unexpected token count: {tokens}"
    );
    assert_eq!(tok_json["within_budget"], true);

    // Also plain `--tokens` text mode.
    let tok_txt = Command::new(parts_bin())
        .args(["skill", "--tokens"])
        .output()
        .expect("run parts skill --tokens");
    assert!(tok_txt.status.success());
    let stdout = String::from_utf8_lossy(&tok_txt.stdout);
    assert!(
        stdout.contains("est. tokens"),
        "unexpected output: {stdout}"
    );

    // 2. `parts skill --install --target all` writes all 5 harness files into isolated dirs.
    let inst_out = Command::new(parts_bin())
        .env("HOME", &home_dir)
        .args([
            "skill",
            "--install",
            "--target",
            "all",
            "--dir",
            repo_dir.to_str().unwrap(),
        ])
        .output()
        .expect("run parts skill --install --target all");
    assert!(
        inst_out.status.success(),
        "install failed: {}",
        String::from_utf8_lossy(&inst_out.stderr)
    );

    let expected = [
        repo_dir.join(".agents/skills/parts/SKILL.md"),
        home_dir.join(".claude/skills/parts/SKILL.md"),
        home_dir.join(".codex/skills/parts/SKILL.md"),
        home_dir.join(".config/opencode/skills/parts/SKILL.md"),
        repo_dir.join(".cursor/rules/parts.mdc"),
    ];
    for path in &expected {
        assert!(
            path.is_file(),
            "missing installed skill file: {}",
            path.display()
        );
        let body = std::fs::read_to_string(path).expect("read skill file");
        assert!(
            body.contains("parts 1"),
            "missing DSL header in {}",
            path.display()
        );
        assert!(
            body.contains("parts check"),
            "missing CLI ref in {}",
            path.display()
        );
        assert!(
            estimate_token_count(&body) < 2000,
            "installed skill exceeds 2,000 tokens at {}",
            path.display()
        );
    }

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p1_mcp_stdio_jsonrpc_roundtrip_all_five_tools() {
    let dir = temp_dir("mcp");
    let model_copy = dir.join("bearing-block.parts");
    std::fs::write(&model_copy, parts_lang::sample_bearing_block_source()).unwrap();
    let diff_png = dir.join("mcp-diff.png");
    let render_png = dir.join("mcp-render.png");

    let mut child = Command::new(parts_bin())
        .arg("mcp")
        .current_dir(repo_root())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn parts mcp");

    {
        let mut stdin = child.stdin.take().expect("mcp stdin");
        let requests = [
            json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {
                    "protocolVersion": "2024-11-05",
                    "capabilities": {},
                    "clientInfo": { "name": "phase1-oracle", "version": "0.1" }
                }
            }),
            // Notification: must produce zero stdout response line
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
                    "name": "parts_check",
                    "arguments": { "file": "bearing-block" }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "parts_inspect",
                    "arguments": { "file": "bearing-block", "face": "housing.seat" }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "parts_diff",
                    "arguments": {
                        "file": "bearing-block",
                        "params": { "pitch": 60.0 },
                        "out": diff_png.to_str().unwrap()
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 6,
                "method": "tools/call",
                "params": {
                    "name": "parts_notes",
                    "arguments": {
                        "file": model_copy.to_str().unwrap(),
                        "action": "add",
                        "face": "housing.seat",
                        "text": "Phase 1 oracle pin",
                        "author": "oracle"
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 7,
                "method": "tools/call",
                "params": {
                    "name": "parts_notes",
                    "arguments": {
                        "file": model_copy.to_str().unwrap(),
                        "action": "list"
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 8,
                "method": "tools/call",
                "params": {
                    "name": "parts_render",
                    "arguments": {
                        "file": "electronics-enclosure",
                        "views": "iso",
                        "theme": "graphite",
                        "out": render_png.to_str().unwrap()
                    }
                }
            }),
        ];
        for req in requests {
            writeln!(stdin, "{req}").expect("write mcp line");
        }
    }

    let output = child.wait_with_output().expect("wait parts mcp");
    assert!(
        output.status.success(),
        "parts mcp failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let lines: Vec<Value> = stdout
        .lines()
        .map(|l| serde_json::from_str(l).expect("valid json-rpc response"))
        .collect();
    assert_eq!(
        lines.len(),
        8,
        "expected 8 responses (notification emits none)"
    );

    // 1. initialize
    assert_eq!(lines[0]["id"], 1);
    assert_eq!(lines[0]["result"]["protocolVersion"], "2024-11-05");

    // 2. tools/list -> 53 tools
    let tools = lines[1]["result"]["tools"].as_array().expect("tools array");
    assert_eq!(tools.len(), 53);
    let tool_names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert_eq!(
        tool_names,
        vec![
            "parts_check",
            "parts_inspect",
            "parts_render",
            "parts_diff",
            "parts_notes",
            "parts_try",
            "parts_cnc",
            "parts_unfold",
            "parts_optimize",
            "parts_multiphysics",
            "parts_measure",
            "parts_drawing",
            "parts_cam",
            "parts_solve",
            "parts_decompile",
            "parts_board",
            "parts_review",
            "parts_set",
            "parts_mold",
            "parts_scan_diff",
            "parts_circuit",
            "parts_sim",
            "parts_factory",
            "parts_pr_pack",
            "parts_em",
            "parts_mpm",
            "parts_multiphase",
            "parts_battery",
            "parts_iga",
            "parts_compressible",
            "parts_durability",
            "parts_train_surrogate",
            "parts_comply",
            "parts_feel",
            "parts_ergo",
            "parts_env",
            "parts_pack",
            "parts_metal_fab",
            "parts_linkage",
            "parts_repair",
            "parts_lca",
            "parts_clone",
            "parts_buckle",
            "parts_dem",
            "parts_tribology",
            "parts_vibe",
            "parts_rad",
            "parts_mag",
            "parts_wave_optics",
            "parts_plasma",
            "parts_frontiers_verify",
            "parts_hand_status",
            "parts_xr_status",
        ]
    );

    let parse_tool = |resp: &Value| -> Value {
        assert_eq!(resp["result"]["isError"], false, "tool error: {resp}");
        serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap()
    };

    // 3. parts_check
    let check = parse_tool(&lines[2]);
    assert_eq!(check["passed"], true);

    // 4. parts_inspect
    let inspect = parse_tool(&lines[3]);
    assert_eq!(inspect["face"]["path"], "housing.seat");

    // 5. parts_diff (real parts_geom::compute_spatial_diff)
    let diff = parse_tool(&lines[4]);
    let iou = diff["volumetric_iou"].as_f64().unwrap();
    assert!(iou > 0.0 && iou < 1.0, "expected partial IoU, got {iou}");
    let shifted: Vec<&str> = diff["shifted_faces"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert!(shifted.contains(&"housing.mounts[left]"));
    assert!(shifted.contains(&"housing.mounts[right]"));
    let bore_drifts = diff["bore_drifts"].as_array().unwrap();
    for mount in ["housing.mounts[left]", "housing.mounts[right]"] {
        let entry = bore_drifts
            .iter()
            .find(|b| b["face_path"] == mount)
            .unwrap_or_else(|| panic!("missing bore drift for {mount}: {bore_drifts:?}"));
        let shift = entry["center_shift_mm"].as_f64().unwrap();
        assert!(
            (shift - 3.0).abs() < 0.05,
            "expected 3.00 mm shift for {mount}, got {shift}"
        );
    }
    assert_valid_non_blank_png(&std::fs::read(&diff_png).expect("read mcp diff png"), 6);

    // 6 & 7. parts_notes add + list
    let note_add = parse_tool(&lines[5]);
    assert_eq!(note_add["persisted"], true);
    let note_list = parse_tool(&lines[6]);
    assert!(
        note_list["pins"]
            .as_array()
            .unwrap()
            .iter()
            .any(|p| p["text"] == "Phase 1 oracle pin")
    );

    // 8. parts_render
    let render = parse_tool(&lines[7]);
    assert_eq!(render["views"], "iso");
    assert_valid_non_blank_png(&std::fs::read(&render_png).expect("read mcp render png"), 6);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p1_cli_diff_param_shift_and_git_head_and_png() {
    let dir = temp_dir("diff");
    let diff_png = dir.join("bearing-diff.png");
    let sample_path = repo_root().join("samples/bearing-block.parts");

    // 1. `parts diff samples/bearing-block.parts --param pitch=60 --json -o diff.png`
    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "diff",
            sample_path.to_str().unwrap(),
            "--param",
            "pitch=60",
            "--json",
            "-o",
            diff_png.to_str().unwrap(),
        ])
        .output()
        .expect("run parts diff");
    assert!(
        out.status.success(),
        "parts diff failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let report: Value = serde_json::from_slice(&out.stdout).expect("valid diff json");

    let shifted: Vec<&str> = report["shifted_faces"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert!(
        shifted.contains(&"housing.mounts[left]") && shifted.contains(&"housing.mounts[right]"),
        "expected both mounting bores in shifted_faces: {shifted:?}"
    );

    let drifts = report["bore_drifts"].as_array().unwrap();
    for mount in ["housing.mounts[left]", "housing.mounts[right]"] {
        let entry = drifts
            .iter()
            .find(|b| b["face_path"] == mount)
            .unwrap_or_else(|| panic!("missing bore drift for {mount}: {drifts:?}"));
        let shift = entry["center_shift_mm"].as_f64().unwrap();
        assert!(
            (shift - 3.0).abs() < 0.05,
            "expected exact 3.00 mm shift on {mount}, got {shift:.3}"
        );
    }

    assert_valid_non_blank_png(&std::fs::read(&diff_png).expect("read diff png"), 6);

    // 2. Also verify `--against HEAD` in a clean temp Git repo.
    let git_repo = dir.join("git-repo");
    std::fs::create_dir_all(&git_repo).unwrap();
    let git_model = git_repo.join("block.parts");
    let base_src = parts_lang::sample_bearing_block_source();
    std::fs::write(&git_model, base_src).unwrap();

    let git_init = Command::new("git")
        .current_dir(&git_repo)
        .args(["init", "-q"])
        .status()
        .expect("git init");
    assert!(git_init.success());
    let _ = Command::new("git")
        .current_dir(&git_repo)
        .args(["config", "user.email", "oracle@parts.local"])
        .status();
    let _ = Command::new("git")
        .current_dir(&git_repo)
        .args(["config", "user.name", "Parts Oracle"])
        .status();
    let git_add = Command::new("git")
        .current_dir(&git_repo)
        .args(["add", "block.parts"])
        .status()
        .expect("git add");
    assert!(git_add.success());
    let git_commit = Command::new("git")
        .current_dir(&git_repo)
        .args(["commit", "-q", "-m", "initial bearing block"])
        .status()
        .expect("git commit");
    assert!(git_commit.success());

    // Mutate pitch 54 -> 60 in working tree.
    let edited_src = parts_lang::rewrite_param_in_source(base_src, "pitch", 60.0).unwrap();
    std::fs::write(&git_model, &edited_src).unwrap();

    let head_out = Command::new(parts_bin())
        .current_dir(&git_repo)
        .args(["diff", "block.parts", "--against", "HEAD", "--json"])
        .output()
        .expect("run parts diff --against HEAD");
    assert!(
        head_out.status.success(),
        "parts diff --against HEAD failed: {}",
        String::from_utf8_lossy(&head_out.stderr)
    );
    let head_json: Value = serde_json::from_slice(&head_out.stdout).expect("valid HEAD diff json");
    assert_eq!(head_json["baseline"], "HEAD:block.parts");
    let head_shifted: Vec<&str> = head_json["shifted_faces"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert!(head_shifted.contains(&"housing.mounts[left]"));
    assert!(head_shifted.contains(&"housing.mounts[right]"));

    // Verify AppState Git diff hook also parses the exact uncommitted change cleanly.
    let mut app = AppState::from_target(Some(git_model.to_str().unwrap()), ThemePreset::Graphite)
        .expect("load git-tracked model");
    app.toggle_code_diff();
    assert!(app.code_show_diff);
    assert!(
        app.code_diff_lines
            .iter()
            .any(|l| l.kind == DiffLineKind::Added && l.text.contains("60.0")),
        "expected git diff Added line for 60.0, got: {:?}",
        app.code_diff_lines
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p1_mode3_reverse_engineering_diff_against_exported_step() {
    let dir = temp_dir("mode3-step");
    let step_path = dir.join("bearing-block.step");
    let sample_path = repo_root().join("samples/bearing-block.parts");

    // 1. Export bearing-block to STEP AP214
    let build_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "build",
            sample_path.to_str().unwrap(),
            "--format",
            "step",
            "-o",
            step_path.to_str().unwrap(),
        ])
        .output()
        .expect("run parts build --format step");
    assert!(
        build_out.status.success(),
        "parts build step failed: {}",
        String::from_utf8_lossy(&build_out.stderr)
    );
    let step_bytes = std::fs::read(&step_path).expect("read exported step");
    assert!(step_bytes.starts_with(b"ISO-10303-21"));

    // 2. Run `parts diff samples/bearing-block.parts --against <tmp.step> --json`
    let diff_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "diff",
            sample_path.to_str().unwrap(),
            "--against",
            step_path.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts diff --against step");
    assert!(
        diff_out.status.success(),
        "parts diff --against step failed: {}",
        String::from_utf8_lossy(&diff_out.stderr)
    );

    let report: Value = serde_json::from_slice(&diff_out.stdout).expect("valid mode3 diff json");
    let iou = report["volumetric_iou"].as_f64().expect("volumetric_iou");
    let bbox = report["bbox_delta_mm"].as_array().expect("bbox_delta_mm");
    let dx = bbox[0].as_f64().unwrap().abs();
    let dy = bbox[1].as_f64().unwrap().abs();
    let dz = bbox[2].as_f64().unwrap().abs();

    assert!(
        iou >= 0.85,
        "expected high volumetric IoU for STEP round-trip, got {iou:.3} (report: {report})"
    );
    assert!(
        dx <= 0.5 && dy <= 0.5 && dz <= 0.5,
        "expected small bbox delta against exported STEP, got ({dx:.3}, {dy:.3}, {dz:.3})"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p1_last_good_solid_ui_fallback_renders_error_banner_cleanly() {
    let dir = temp_dir("last-good");
    let model_path = dir.join("bearing-block.parts");
    std::fs::write(&model_path, parts_lang::sample_bearing_block_source()).unwrap();

    let mut state =
        AppState::from_target(Some(model_path.to_str().unwrap()), ThemePreset::Graphite)
            .expect("load valid bearing-block");
    assert!(!state.mesh.vertices.is_empty());
    assert!(state.mesh.watertight);
    let good_vertex_count = state.mesh.vertices.len();
    let good_part_count = state.mesh.parts.len();

    // Inject broken `.parts` syntax (`#UNIT!` missing unit) via reload.
    let broken_src =
        "parts 1\nname = \"Broken Block\"\nparam bore_d = 22.2 in 21..23 \"Missing unit\"\n";
    let err = state.reload_source_str(broken_src).unwrap_err();
    assert!(
        err.contains("#UNIT!"),
        "expected #UNIT! diagnostic, got: {err}"
    );
    assert!(state.source_error.is_some());

    // Verify last valid watertight solid is preserved untouched.
    assert!(!state.mesh.vertices.is_empty());
    assert!(state.mesh.watertight);
    assert_eq!(state.mesh.vertices.len(), good_vertex_count);
    assert_eq!(state.mesh.parts.len(), good_part_count);

    // Verify Rune layout mounts the non-destructive error banner alongside the 3D viewport.
    {
        let mut check_state =
            AppState::from_target(Some(model_path.to_str().unwrap()), ThemePreset::Graphite)
                .unwrap();
        let _ = check_state.reload_source_str(broken_src);
        check_state.tab = Tab::View;
        let mut rt = rune::Runtime::new(
            check_state,
            ui::view,
            (960.0, 640.0),
            rune::Env::new(true, 1.0),
        );
        rt.frame(0.0);
        rt.frame(0.016);
        assert!(
            rt.presented("syntax_error_strip").is_some(),
            "error banner must render when source_error is set"
        );
        assert!(
            rt.presented("cad_viewport").is_some(),
            "3D viewport must stay visible showing last good solid"
        );
    }

    // Verify full headless Rune PNG render succeeds cleanly with zero panics.
    match snap_state_to_png_bytes(state, 960, 640) {
        Ok(png_bytes) => assert_valid_non_blank_png(&png_bytes, 6),
        Err(err) if err.contains("failed to create headless GPU") => {
            // Headless GPU unavailable in sandbox; element-tree assertion above already verified banner.
        }
        Err(err) => panic!("last-good-solid snap failed unexpectedly: {err}"),
    }

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p1_partdown2_file_and_third_flagship_enclosure_work_in_cli_and_state() {
    let dir = temp_dir("partdown2");
    let part_file = dir.join("spacer.part");
    let partdown_src = r##"partdown 2
name = "Partdown Spacer"
param od = 20.0 mm in 12.0..32.0 step 1.0 "Outer Ø"
param h  = 10.0 mm in 4.0..24.0  step 1.0 "Height"
part spacer {
  material "PETG"
  color "#5a8f8a"
  solid = cylinder(d: od, h: h) |> bore(d: 6.0 mm, at: (0 mm, 0 mm))
}
must watertight(spacer)
must wall >= 1.6 mm
"##;
    std::fs::write(&part_file, partdown_src).unwrap();

    // 1. CLI `parts check` on `.part` file
    let chk = Command::new(parts_bin())
        .args(["check", part_file.to_str().unwrap(), "--json"])
        .output()
        .expect("run parts check on .part");
    assert!(
        chk.status.success(),
        "parts check on .part failed: {}",
        String::from_utf8_lossy(&chk.stderr)
    );
    let chk_json: Value = serde_json::from_slice(&chk.stdout).expect("valid check json");
    assert_eq!(chk_json["watertight"], true);

    // 2. CLI `parts diff` on `.part` file with param override
    let diff = Command::new(parts_bin())
        .args([
            "diff",
            part_file.to_str().unwrap(),
            "--param",
            "h=14",
            "--json",
        ])
        .output()
        .expect("run parts diff on .part");
    assert!(
        diff.status.success(),
        "parts diff on .part failed: {}",
        String::from_utf8_lossy(&diff.stderr)
    );
    let diff_json: Value = serde_json::from_slice(&diff.stdout).expect("valid diff json");
    assert!(diff_json["volume_delta_mm3"].as_f64().unwrap() > 100.0);

    // 3. AppState loads `.part` directly and also switches cleanly to 3rd flagship enclosure.
    let mut st = AppState::from_target(Some(part_file.to_str().unwrap()), ThemePreset::Graphite)
        .expect("load .part into AppState");
    assert_eq!(st.active_sample, 7);
    assert!(st.mesh.watertight);
    assert!(!st.mesh.vertices.is_empty());

    st.switch_model(2);
    assert_eq!(st.active_sample, 2);
    assert!(st.mesh.watertight);
    assert!(!st.mesh.vertices.is_empty());

    // 4. CLI `parts check electronics-enclosure --json`
    let enc_chk = Command::new(parts_bin())
        .current_dir(repo_root())
        .args(["check", "electronics-enclosure", "--json"])
        .output()
        .expect("run parts check electronics-enclosure");
    assert!(
        matches!(enc_chk.status.code(), Some(0) | Some(1)),
        "unexpected exit for electronics-enclosure check: {:?}\n{}",
        enc_chk.status.code(),
        String::from_utf8_lossy(&enc_chk.stderr)
    );
    let enc_json: Value =
        serde_json::from_slice(&enc_chk.stdout).expect("valid enclosure check json");
    assert_eq!(enc_json["watertight"], true);

    let _ = std::fs::remove_dir_all(&dir);
}
