#![forbid(unsafe_code)]

use parts_cli::state::{AppState, Tab};
use parts_cli::theme::ThemePreset;
use parts_cli::ui;
use parts_fab::{SeamStyle, SupportStyle};
use parts_sim::{FilamentKind, PrintOrientation};
use parts_view::RenderMode;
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
        "parts-phase3-gate-{tag}-{}-{}",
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
    assert!(
        info.width >= 320 && info.height >= 240,
        "unexpected PNG size {}x{}",
        info.width,
        info.height
    );

    let mut colors: HashSet<[u8; 3]> = HashSet::new();
    for px in buf[..info.buffer_size()]
        .as_chunks::<4>()
        .0
        .iter()
        .step_by(23)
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
fn p3_try_cli_xpbd_fea_and_heatmap_png() {
    let dir = temp_dir("try-cli");
    let fea_png = dir.join("cable-clip-fea.png");
    let clip_path = repo_root().join("samples/cable-clip.parts");
    let latch_path = repo_root().join("samples/geared-latch.parts");

    // 1. `parts try samples/cable-clip.parts --test all --fea --json -o <tmp.png>`
    let clip_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "try",
            clip_path.to_str().unwrap(),
            "--test",
            "all",
            "--fea",
            "--json",
            "-o",
            fea_png.to_str().unwrap(),
        ])
        .output()
        .expect("run parts try on cable-clip");
    assert!(
        clip_out.status.success(),
        "parts try cable-clip failed (exit {:?}):\nstdout: {}\nstderr: {}",
        clip_out.status.code(),
        String::from_utf8_lossy(&clip_out.stdout),
        String::from_utf8_lossy(&clip_out.stderr)
    );
    let clip_json: Value = serde_json::from_slice(&clip_out.stdout).expect("valid try json");
    assert_eq!(clip_json["passed"], true);
    assert_eq!(clip_json["xpbd_passed"], true);
    assert_eq!(clip_json["fea_passed"], true);
    let clip_assertions = clip_json["try_it"]["assertions"]
        .as_array()
        .expect("assertions array");
    assert!(clip_assertions.len() >= 4);
    assert!(
        clip_assertions.iter().all(|a| a["passed"] == true),
        "expected 100% assertion pass on cable-clip: {clip_assertions:?}"
    );
    let clip_elems = clip_json["fea"]["element_count"].as_u64().unwrap();
    let clip_res = clip_json["fea"]["residual"].as_f64().unwrap();
    assert!(
        clip_elems > 50,
        "expected >50 H8 elements, got {clip_elems}"
    );
    assert!(
        clip_res < 1e-4,
        "expected H8 PCG residual < 1e-4, got {clip_res}"
    );
    assert!(
        clip_json["provenance"]
            .as_str()
            .unwrap_or("")
            .contains("linear orthotropic H8 PCG")
    );
    assert_valid_non_blank_png(&std::fs::read(&fea_png).expect("read FEA heatmap PNG"), 10);

    // 2. `parts try samples/geared-latch.parts --test all --fea --json`
    let latch_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "try",
            latch_path.to_str().unwrap(),
            "--test",
            "all",
            "--fea",
            "--json",
        ])
        .output()
        .expect("run parts try on geared-latch");
    assert!(
        latch_out.status.success(),
        "parts try geared-latch failed (exit {:?}):\nstdout: {}\nstderr: {}",
        latch_out.status.code(),
        String::from_utf8_lossy(&latch_out.stdout),
        String::from_utf8_lossy(&latch_out.stderr)
    );
    let latch_json: Value = serde_json::from_slice(&latch_out.stdout).expect("valid latch json");
    assert_eq!(latch_json["passed"], true);
    assert_eq!(latch_json["xpbd_passed"], true);
    assert_eq!(latch_json["fea_passed"], true);
    let latch_assertions = latch_json["try_it"]["assertions"]
        .as_array()
        .expect("latch assertions");
    assert!(latch_assertions.len() >= 4);
    assert!(
        latch_assertions.iter().all(|a| a["passed"] == true),
        "expected 100% assertion pass on geared-latch: {latch_assertions:?}"
    );
    assert!(latch_json["fea"]["element_count"].as_u64().unwrap() > 50);
    assert!(latch_json["fea"]["residual"].as_f64().unwrap() < 1e-4);

    // 3. `parts try samples/geared-latch.parts --test all --fea --orientation compare --json`
    let cmp_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "try",
            latch_path.to_str().unwrap(),
            "--test",
            "all",
            "--fea",
            "--orientation",
            "compare",
            "--json",
        ])
        .output()
        .expect("run parts try --orientation compare");
    assert!(
        cmp_out.status.success(),
        "parts try compare failed: {}",
        String::from_utf8_lossy(&cmp_out.stderr)
    );
    let cmp_json: Value = serde_json::from_slice(&cmp_out.stdout).expect("valid compare json");
    let comps = cmp_json["orientation_comparison"]
        .as_array()
        .expect("orientation_comparison array");
    assert_eq!(
        comps.len(),
        3,
        "expected UprightZ, FlatOnSideX, FlatOnSideY"
    );
    for row in comps {
        assert!(row["element_count"].as_u64().unwrap() > 50);
        assert!(row["residual"].as_f64().unwrap() < 1e-4);
    }

    // 4. Negative test: extreme load fails `--test all` with exit code 1
    let fail_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "try",
            clip_path.to_str().unwrap(),
            "--test",
            "all",
            "--load",
            "2500",
            "--fea",
            "--json",
        ])
        .output()
        .expect("run overloaded parts try");
    assert_eq!(
        fail_out.status.code(),
        Some(1),
        "extreme load must exit 1 under --test all"
    );
    let fail_json: Value = serde_json::from_slice(&fail_out.stdout).expect("valid fail json");
    assert_eq!(fail_json["fea_passed"], false);
    assert_eq!(fail_json["passed"], false);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p3_fea_to_slicer_tree_scarf_reinforce_and_oracle() {
    let dir = temp_dir("slice-p3");
    let clip_path = repo_root().join("samples/cable-clip.parts");
    let latch_path = repo_root().join("samples/geared-latch.parts");

    for (tag, model_path) in [("cable-clip", &clip_path), ("geared-latch", &latch_path)] {
        let gcode_out = dir.join(format!("{tag}-p3.gcode"));
        let out = Command::new(parts_bin())
            .current_dir(repo_root())
            .args([
                "slice",
                model_path.to_str().unwrap(),
                "--support-style",
                "tree",
                "--seam-style",
                "scarf",
                "--scarf-len",
                "8.0",
                "--reinforce-fea",
                "--auto-orient",
                "--multi-material",
                "2",
                "--json",
                "-o",
                gcode_out.to_str().unwrap(),
            ])
            .output()
            .expect("run phase 3 parts slice");
        assert!(
            out.status.success(),
            "parts slice {tag} failed (exit {:?}):\nstdout: {}\nstderr: {}",
            out.status.code(),
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        let j: Value = serde_json::from_slice(&out.stdout).expect("valid slice json");
        assert_eq!(j["passed"], true, "{tag}: slice failed: {j}");
        assert_eq!(j["oracle"]["passed"], true, "{tag}: oracle failed: {j}");
        assert_eq!(j["support_style"], "tree");
        assert_eq!(j["seam_style"], "scarf");
        assert_eq!(j["reinforce_fea"], true);
        assert!(
            j["total_reinforced_moves"].as_u64().unwrap() > 0,
            "{tag}: expected total_reinforced_moves > 0, got {j}"
        );
        assert!(
            j["scarf_seams"].as_u64().unwrap() > 0,
            "{tag}: expected scarf_seams > 0, got {j}"
        );
        assert_eq!(j["oracle"]["bed_bounds_violations"], 0);
        assert_eq!(j["oracle"]["exclusion_zone_violations"], 0);
        assert_eq!(j["oracle"]["flow_violations"], 0);
        assert_eq!(j["oracle"]["protected_seam_violations"], 0);
        assert!(j["auto_orient"]["summary"].as_str().is_some());
        assert!(j["purge"]["tool_count"].as_u64().unwrap() >= 2);
        assert!(gcode_out.is_file());
        let gcode = std::fs::read_to_string(&gcode_out).expect("read gcode");
        assert!(gcode.contains("SCARF") || gcode.contains("REINFORCED"));
    }

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p3_guide_pdf_and_markdown_export() {
    let dir = temp_dir("guide");
    let latch_path = repo_root().join("samples/geared-latch.parts");
    let pdf_out = dir.join("geared-latch-guide.pdf");
    let md_out = dir.join("geared-latch-guide.md");

    // 1. Multi-page pure-Rust %PDF-1.4 A4 vector PDF export
    let pdf_cmd = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "guide",
            latch_path.to_str().unwrap(),
            "--format",
            "pdf",
            "-o",
            pdf_out.to_str().unwrap(),
        ])
        .output()
        .expect("run parts guide --format pdf");
    assert!(
        pdf_cmd.status.success(),
        "parts guide pdf failed: {}",
        String::from_utf8_lossy(&pdf_cmd.stderr)
    );
    let pdf_bytes = std::fs::read(&pdf_out).expect("read exported PDF");
    assert!(
        pdf_bytes.starts_with(b"%PDF-1.4"),
        "PDF must begin with %PDF-1.4"
    );
    assert!(
        pdf_bytes.len() > 2048,
        "expected >2 KB vector PDF, got {} bytes",
        pdf_bytes.len()
    );
    let pdf_text = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_text.contains("xref"), "PDF missing xref table");
    assert!(pdf_text.contains("%%EOF"), "PDF missing %%EOF trailer");
    assert!(
        pdf_text.contains("Geared Compliant Latch"),
        "PDF missing model title"
    );
    assert!(
        pdf_text.contains("STEP 01") && pdf_text.contains("STEP-BY-STEP ASSEMBLY GUIDE"),
        "PDF missing assembly steps"
    );
    assert!(
        pdf_text.contains("BILL OF MATERIALS") && pdf_text.contains("din6325/d3x16-steel"),
        "PDF missing BOM content"
    );

    // 2. Standalone Markdown export (`-o` and stdout)
    let md_cmd = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "guide",
            latch_path.to_str().unwrap(),
            "--format",
            "md",
            "-o",
            md_out.to_str().unwrap(),
        ])
        .output()
        .expect("run parts guide --format md");
    assert!(
        md_cmd.status.success(),
        "parts guide md failed: {}",
        String::from_utf8_lossy(&md_cmd.stderr)
    );
    let md = std::fs::read_to_string(&md_out).expect("read exported markdown guide");
    assert!(md.contains("# Assembly Guide — Geared Compliant Latch"));
    assert!(md.contains("## Bill of Materials"));
    assert!(md.contains("## Step-by-Step Assembly Instructions"));
    assert!(md.contains("### Step 1:"));
    assert!(md.contains("din6325/d3x16-steel"));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p3_mcp_six_verbs_including_parts_try_and_fea_render() {
    let dir = temp_dir("mcp-p3");
    let try_png = dir.join("mcp-try-fea.png");
    let render_fea_png = dir.join("mcp-render-fea.png");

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
                    "clientInfo": { "name": "phase3-gate", "version": "0.1" }
                }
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
                    "name": "parts_try",
                    "arguments": {
                        "file": "geared-latch",
                        "orientation": "compare",
                        "out": try_png.to_str().unwrap()
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "parts_render",
                    "arguments": {
                        "file": "geared-latch",
                        "views": "iso",
                        "fea": true,
                        "latch": 35.0,
                        "out": render_fea_png.to_str().unwrap()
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
    assert_eq!(lines.len(), 4);

    // 1. tools/list returns all 53 verbs including v3.1 agent-first tools
    let tools = lines[1]["result"]["tools"].as_array().expect("tools array");
    assert_eq!(tools.len(), 53);
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert_eq!(
        names,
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

    // 2. parts_try succeeds with real H8 FEA + XPBD + comparison + PNG
    let try_body = parse_tool(&lines[2]);
    assert_eq!(try_body["passed"], true);
    assert_eq!(try_body["xpbd_passed"], true);
    assert_eq!(try_body["fea_passed"], true);
    assert!(try_body["fea"]["element_count"].as_u64().unwrap() > 50);
    assert!(try_body["fea"]["residual"].as_f64().unwrap() < 1e-4);
    assert_eq!(
        try_body["orientation_comparison"].as_array().unwrap().len(),
        3
    );
    assert_valid_non_blank_png(&std::fs::read(&try_png).expect("read mcp try png"), 10);

    // 3. parts_render with fea: true renders RenderMode::FeaStress heatmap PNG
    let render_body = parse_tool(&lines[3]);
    assert_eq!(render_body["mode"], "fea");
    assert!(render_body["fea"]["element_count"].as_u64().unwrap() > 50);
    assert_valid_non_blank_png(
        &std::fs::read(&render_fea_png).expect("read mcp fea render png"),
        10,
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p3_snap_geared_latch_fea_try_and_build_tabs() {
    let dir = temp_dir("snap-p3");
    let latch_path = repo_root().join("samples/geared-latch.parts");
    let bearing_path = repo_root().join("samples/bearing-block.parts");

    // 1. Verify live AppState Phase 3 hooks & Rune UI tree on geared-latch and bearing-block
    let mut state =
        AppState::from_target(Some(latch_path.to_str().unwrap()), ThemePreset::Graphite)
            .expect("load geared-latch");
    assert_eq!(state.active_sample, 3);
    assert!(state.mesh.watertight);
    assert!(state.fea_result.is_none(), "FEA stays lazy on View tab");

    state.set_tab(Tab::TryIt);
    state.set_latch_angle(45.0);
    state.set_render_mode(RenderMode::FeaStress);
    state.set_fea_orientation(PrintOrientation::FlatOnSideY);
    state.set_fea_material(FilamentKind::Petg);
    state.set_creep_hours(1000.0);
    state.step_xpbd_frame();
    assert!(state.fea_result.as_ref().unwrap().element_count > 50);
    assert!(state.try_it_suite.as_ref().unwrap().passed);
    assert!(state.viewport.lock().unwrap().stress_values.is_some());

    {
        let mut rt =
            rune::Runtime::new(state, ui::view, (1280.0, 800.0), rune::Env::new(true, 1.0));
        rt.frame(0.0);
        rt.frame(0.016);
        for key in [
            "model_switcher",
            "try_fea_controls",
            "fea_orient_upright",
            "fea_orient_flat_x",
            "fea_orient_flat_y",
            "btn_try_fea_stress",
            "fea_creep_0h",
            "fea_creep_1000h",
            "try_xpbd_summary",
            "btn_xpbd_step",
        ] {
            assert!(
                rt.presented(key).is_some(),
                "expected Try It Phase 3 element `{key}`"
            );
        }
    }

    let mut build_state =
        AppState::from_target(Some(bearing_path.to_str().unwrap()), ThemePreset::Graphite)
            .expect("load bearing-block");
    build_state.set_tab(Tab::BuildIt);
    build_state.set_support_style(SupportStyle::Tree);
    build_state.set_seam_style(SeamStyle::Scarf);
    build_state.toggle_fea_reinforce();
    build_state.step_guide(1);
    assert!(build_state.fea_reinforce_enabled);
    assert!(!build_state.slice_options.stress_zones.is_empty());
    assert!(build_state.orient_rec.is_some());
    assert!(build_state.assembly_guide.is_some());

    {
        let mut rt = rune::Runtime::new(
            build_state,
            ui::view,
            (1280.0, 800.0),
            rune::Env::new(true, 1.0),
        );
        rt.frame(0.0);
        rt.frame(0.016);
        for key in [
            "support_grid_btn",
            "support_tree_btn",
            "seam_aligned_btn",
            "seam_scarf_btn",
            "toggle_fea_reinforce_btn",
            "export_guide_pdf_btn",
            "auto_orient_row",
        ] {
            assert!(
                rt.presented(key).is_some(),
                "expected Build It Phase 3 element `{key}`"
            );
        }
    }

    // 2. Headless `parts snap` CLI verification across View+FEA, Try+FEA+Latch, and Build+Tree+Scarf+Reinforce
    let snaps: [(&str, Vec<String>); 3] = [
        (
            "geared-latch-view-fea.png",
            vec![
                "snap".into(),
                latch_path.to_str().unwrap().into(),
                "--tab".into(),
                "view".into(),
                "--fea".into(),
            ],
        ),
        (
            "geared-latch-try-fea-45.png",
            vec![
                "snap".into(),
                latch_path.to_str().unwrap().into(),
                "--tab".into(),
                "try".into(),
                "--fea".into(),
                "--latch".into(),
                "45".into(),
            ],
        ),
        (
            "bearing-block-build-p3.png",
            vec![
                "snap".into(),
                bearing_path.to_str().unwrap().into(),
                "--tab".into(),
                "build".into(),
                "--support-style".into(),
                "tree".into(),
                "--seam-style".into(),
                "scarf".into(),
                "--reinforce-fea".into(),
                "--guide-step".into(),
                "1".into(),
            ],
        ),
    ];

    for (fname, mut args) in snaps {
        let out_png = dir.join(fname);
        args.push("-o".into());
        args.push(out_png.to_str().unwrap().into());

        let cmd = Command::new(parts_bin())
            .current_dir(repo_root())
            .args(&args)
            .output()
            .expect("run parts snap");
        if cmd.status.success() {
            assert_valid_non_blank_png(&std::fs::read(&out_png).expect("read snap png"), 10);
        } else {
            let stderr = String::from_utf8_lossy(&cmd.stderr);
            assert!(
                stderr.contains("failed to create headless GPU"),
                "parts snap {fname} failed unexpectedly: {stderr}"
            );
        }
    }

    let _ = std::fs::remove_dir_all(&dir);
}
