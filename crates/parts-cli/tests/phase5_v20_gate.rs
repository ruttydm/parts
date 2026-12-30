#![forbid(unsafe_code)]

use parts_cli::state::AppState;
use parts_cli::theme::ThemePreset;
use parts_geom::check_part_interference;
use parts_lang::ModelKind;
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
        "parts-phase5-gate-{tag}-{}-{}",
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

// ============================================================================
// 1. Flagship `actuator-pod.parts` loads (watertight, 0 clashes), parses
//    v2.0 heat/fan/magnet/motor declarations, and passes `parts check --strict`
// ============================================================================

#[test]
fn p5_1_actuator_pod_loads_parses_multiphysics_and_passes_strict_check() {
    let pod_path = repo_root().join("samples/actuator-pod.parts");
    assert!(pod_path.is_file(), "missing {}", pod_path.display());
    assert!(
        repo_root().join("samples/actuator-pod.view.toml").is_file(),
        "missing samples/actuator-pod.view.toml"
    );

    let state = AppState::from_target(Some("actuator-pod"), ThemePreset::Graphite)
        .expect("load built-in actuator-pod");
    assert_eq!(state.active_sample, 5);
    assert_eq!(state.doc.model_kind, ModelKind::ActuatorPod);
    // 6 core assemblies + 4 M3x10 SHCS fasteners = 10 distinct watertight parts
    assert_eq!(state.mesh.parts.len(), 10);
    assert!(
        state.mesh.watertight,
        "actuator pod mesh must be watertight"
    );
    assert!(
        check_part_interference(&state.mesh).is_empty(),
        "actuator pod must have zero BVH part interference"
    );

    // Verify v2.0 multi-physics declarations parsed cleanly
    assert_eq!(state.doc.heat_sources.len(), 1);
    assert!((state.doc.heat_sources[0].power_w - 15.0).abs() < 1e-3);
    assert_eq!(state.doc.heat_sources[0].target_face, "pcb_soc.die");
    assert_eq!(state.doc.fans.len(), 1);
    assert!((state.doc.fans[0].flow_cfm - 6.5).abs() < 1e-3);
    assert_eq!(state.doc.fans[0].target_face, "pod_housing.intake");
    assert_eq!(state.doc.magnets.len(), 1);
    assert_eq!(state.doc.magnets[0].target_face, "mag_lid.magnet");
    assert_eq!(state.doc.motors.len(), 1);
    assert!((state.doc.motors[0].torque_nm - 0.45).abs() < 1e-3);
    assert_eq!(state.doc.motors[0].target_face, "pod_housing.flange");
    assert!(state.doc.unit_errors.is_empty());
    assert!(state.doc.ref_errors.is_empty());
    assert_eq!(state.sidecar.pins.len(), 3);

    // CLI `parts check samples/actuator-pod.parts --strict --json`
    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args(["check", "samples/actuator-pod.parts", "--strict", "--json"])
        .output()
        .expect("run parts check --strict");
    assert!(
        out.status.success(),
        "actuator-pod failed `parts check --strict`:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let body: Value = serde_json::from_slice(&out.stdout).expect("valid check json");
    assert_eq!(body["passed"], true);
    assert_eq!(body["fail_count"], 0);
    assert_eq!(body["warn_count"], 0);
}

// ============================================================================
// 2. `parts try samples/actuator-pod.parts --thermal --cfd --magnet --modal
//    --drop 1.5 --montecarlo 1000 --gradients --json`
// ============================================================================

#[test]
fn p5_2_actuator_pod_full_multiphysics_try_suite() {
    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "try",
            "samples/actuator-pod.parts",
            "--thermal",
            "--cfd",
            "--magnet",
            "--modal",
            "--drop",
            "1.5",
            "--montecarlo",
            "1000",
            "--gradients",
            "--json",
        ])
        .output()
        .expect("run parts try multiphysics on actuator-pod");
    assert!(
        out.status.success(),
        "parts try actuator-pod failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    let body: Value = serde_json::from_slice(&out.stdout).expect("valid try json");
    assert_eq!(body["passed"], true, "multiphysics try failed: {body}");
    assert_eq!(body["multiphysics_passed"], true);

    // Thermal (CHT + wgpu kernel)
    let cht = &body["thermal"]["cht"];
    assert_eq!(cht["passed"], true);
    let max_soc_c = cht["max_soc_c"].as_f64().unwrap();
    assert!(
        max_soc_c > 25.0 && max_soc_c < 75.0,
        "expected SoC die temp in (25, 75) C, got {max_soc_c}"
    );
    assert!(
        body["thermal"]["gpu_thermal_max_c"].as_f64().unwrap() > 25.0,
        "wgpu thermal kernel should report > 25 C"
    );

    // CFD (D3Q19 LBM + wgpu kernel)
    let cfd = &body["cfd"]["lbm"];
    assert_eq!(cfd["converged"], true);
    assert!(cfd["mean_velocity_mps"].as_f64().unwrap() > 0.1);
    assert!(
        body["cfd"]["gpu_lbm_max_speed_mps"].as_f64().unwrap() > 0.0,
        "wgpu LBM kernel should report > 0 m/s"
    );

    // Magnetics (N52 6x3 keeper pull + Hall trigger)
    let mag = &body["magnet"];
    assert_eq!(mag["passed"], true);
    assert!(mag["pull"]["pull_force_n"].as_f64().unwrap() >= 2.0);
    assert!(mag["hall_trigger_5mt_mm"].as_f64().unwrap() > 1.0);

    // Modal (Lanczos f1..f10 + Klipper Input Shaper)
    let modal = &body["modal"];
    assert_eq!(modal["passed"], true);
    assert!(modal["fundamental_hz"].as_f64().unwrap() > 180.0);
    assert!(modal["frequencies_hz"].as_array().unwrap().len() >= 6);
    assert!(modal["klipper_max_accel_mm_s2"].as_f64().unwrap() > 0.0);

    // Drop test (14 orientations onto concrete)
    let drop = &body["drop"];
    assert_eq!(drop["orientations"].as_array().unwrap().len(), 14);
    assert!(drop["peak_deceleration_g"].as_f64().unwrap() > 10.0);

    // Monte Carlo tolerance + CTE stackup (1000 samples)
    let mc = &body["montecarlo"];
    assert_eq!(mc["passed"], true);
    assert_eq!(mc["sample_count"], 1000);
    assert!(mc["assembly_yield_pct"].as_f64().unwrap() >= 99.0);

    // Adjoint gradients
    let grads = body["gradients"]["gradients"].as_array().unwrap();
    assert!(!grads.is_empty(), "expected ranked parametric gradients");
}

// ============================================================================
// 3. `parts try samples/cable-clip.parts --toolpath-exact --nonlinear
//    --warp --gradients --json`
// ============================================================================

#[test]
fn p5_3_cable_clip_toolpath_nonlinear_warp_and_gradients() {
    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "try",
            "samples/cable-clip.parts",
            "--toolpath-exact",
            "--nonlinear",
            "--warp",
            "--gradients",
            "--json",
        ])
        .output()
        .expect("run parts try v2.0 structural on cable-clip");
    assert!(
        out.status.success(),
        "parts try cable-clip failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    let body: Value = serde_json::from_slice(&out.stdout).expect("valid try json");

    // Toolpath-exact FEA
    let tp = &body["toolpath_exact"];
    assert!(tp["sliced_layers"].as_u64().unwrap() > 10);
    assert!(tp["exported_roads"].as_u64().unwrap() > 50);
    assert!(tp["result"]["element_count"].as_u64().unwrap() > 30);
    assert!(tp["result"]["peak_von_mises_mpa"].as_f64().unwrap() > 0.0);
    assert!(tp["result"]["seam_safety_factor"].as_f64().unwrap() > 0.5);

    // Nonlinear suite (Riks snap-fit, TPU living hinge, buckling, bolted flange)
    let nl = &body["nonlinear"];
    assert!(nl["snap_fit"]["peak_insertion_force_n"].as_f64().unwrap() > 0.0);
    assert!(
        nl["living_hinge"]["max_engineering_strain_pct"]
            .as_f64()
            .unwrap()
            > 0.0
    );
    assert!(nl["buckling"]["critical_load_n"].as_f64().unwrap() > 10.0);
    assert!(nl["bolted_flange"]["preload_per_bolt_n"].as_f64().unwrap() > 500.0);

    // Thermal print warpage
    let warp = &body["warp"];
    assert!(warp["max_corner_lift_mm"].as_f64().unwrap() >= 0.0);
    assert!(warp["inverse_prewarp_field"].as_array().unwrap().len() >= 4);

    // Adjoint gradients
    let grads = body["gradients"]["gradients"].as_array().unwrap();
    assert!(!grads.is_empty());
}

// ============================================================================
// 4. `parts optimize samples/bearing-block.parts --vol-frac 0.45
//    --overhang 45 --json` reduces compliance with 0.0% overhang violations
// ============================================================================

#[test]
fn p5_4_optimize_bearing_block_overhang_45_zero_violations() {
    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "optimize",
            "samples/bearing-block.parts",
            "--vol-frac",
            "0.45",
            "--overhang",
            "45",
            "--json",
        ])
        .output()
        .expect("run parts optimize");
    assert!(
        out.status.success(),
        "parts optimize failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    let body: Value = serde_json::from_slice(&out.stdout).expect("valid optimize json");
    assert_eq!(body["passed"], true);
    let reduction = body["compliance_reduction_pct"].as_f64().unwrap();
    assert!(
        reduction > 15.0,
        "expected significant compliance reduction, got {reduction}%"
    );
    let achieved_vf = body["achieved_vol_frac"].as_f64().unwrap();
    assert!(
        (achieved_vf - 0.45).abs() < 0.025,
        "expected achieved_vol_frac ~0.45, got {achieved_vf}"
    );
    let overhang_viol = body["overhang_violation_pct"].as_f64().unwrap();
    assert!(
        overhang_viol <= 1e-6,
        "expected 0.0% overhang violations, got {overhang_viol}%"
    );
    assert!(body["graded_infill_count"].as_u64().unwrap() > 10);
    assert!(
        !body["recommended_rib_params"]
            .as_array()
            .unwrap()
            .is_empty()
    );
}

// ============================================================================
// 5. `parts calibrate strength generate` + `record --xy-n 64 --z-n 28`
// ============================================================================

#[test]
fn p5_5_calibrate_strength_generate_and_record_roundtrip() {
    let dir = temp_dir("strength-cal");
    let step_path = dir.join("strength-coupons.step");
    let mf3_path = dir.join("strength-coupons.3mf");
    let toml_path = dir.join("spool-petg.toml");

    // Generate B-rep STEP coupons
    let gen_step = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "calibrate",
            "strength",
            "generate",
            "--format",
            "step",
            "-o",
            step_path.to_str().unwrap(),
        ])
        .output()
        .expect("run calibrate strength generate step");
    assert!(
        gen_step.status.success(),
        "calibrate strength generate step failed: {}",
        String::from_utf8_lossy(&gen_step.stderr)
    );
    let step_txt = std::fs::read_to_string(&step_path).expect("read strength step");
    assert!(step_txt.contains("ISO-10303-21;"));
    assert!(step_txt.contains("CLOSED_SHELL"));

    // Generate 3MF coupons
    let gen_3mf = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "calibrate",
            "strength",
            "generate",
            "--format",
            "3mf",
            "-o",
            mf3_path.to_str().unwrap(),
        ])
        .output()
        .expect("run calibrate strength generate 3mf");
    assert!(
        gen_3mf.status.success(),
        "calibrate strength generate 3mf failed: {}",
        String::from_utf8_lossy(&gen_3mf.stderr)
    );
    assert!(std::fs::metadata(&mf3_path).unwrap().len() > 200);

    // Record measured 3-point bend break forces for default 40×10×4 mm coupon:
    // σ = 3*F*L / (2*b*h^2) => XY=64 N -> 24.00 MPa, Z=28 N -> 10.50 MPa
    let rec = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "calibrate",
            "strength",
            "record",
            "--printer",
            "Bambu Lab P1S",
            "--material",
            "PETG",
            "--xy-n",
            "64",
            "--z-n",
            "28",
            "--json",
            "-o",
            toml_path.to_str().unwrap(),
        ])
        .output()
        .expect("run calibrate strength record");
    assert!(
        rec.status.success(),
        "calibrate strength record failed: {}",
        String::from_utf8_lossy(&rec.stderr)
    );
    let body: Value = serde_json::from_slice(&rec.stdout).expect("valid strength record json");
    let sigma_xy = body["yield_xy_mpa"].as_f64().unwrap();
    let sigma_z = body["yield_z_mpa"].as_f64().unwrap();
    let ratio = body["anisotropy_ratio_z_over_xy"].as_f64().unwrap();
    assert!(
        (sigma_xy - 24.0).abs() < 0.05,
        "expected σ_xy = 24.0 MPa, got {sigma_xy}"
    );
    assert!(
        (sigma_z - 10.5).abs() < 0.05,
        "expected σ_z = 10.5 MPa, got {sigma_z}"
    );
    assert!((ratio - (28.0 / 64.0)).abs() < 0.01);

    // Verify TOML round-trip via `parts_proof::load_strength_calibration`
    let loaded = parts_proof::load_strength_calibration(&toml_path).expect("reload strength TOML");
    assert!((loaded.yield_xy_mpa - sigma_xy).abs() < 1e-3);
    assert!((loaded.yield_z_mpa - sigma_z).abs() < 1e-3);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 6. `parts slice samples/bearing-block.parts --pre-warp --mouse-ears --json`
// ============================================================================

#[test]
fn p5_6_slice_bearing_block_with_prewarp_and_mouse_ears() {
    let dir = temp_dir("slice-prewarp");
    let gcode_path = dir.join("bearing-prewarp.gcode");

    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "slice",
            "samples/bearing-block.parts",
            "--pre-warp",
            "--mouse-ears",
            "--json",
            "-o",
            gcode_path.to_str().unwrap(),
        ])
        .output()
        .expect("run parts slice --pre-warp --mouse-ears");
    assert!(
        out.status.success(),
        "parts slice failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );

    let body: Value = serde_json::from_slice(&out.stdout).expect("valid slice json");
    assert_eq!(body["passed"], true);
    assert_eq!(body["pre_warp_applied"], true);
    assert!(
        body["prewarp_comp"]["compensated_vertices"]
            .as_u64()
            .unwrap()
            > 50
    );
    assert!(
        body["mouse_ear_count"].as_u64().unwrap() >= 4,
        "expected >= 4 corner mouse ears, got {}",
        body["mouse_ear_count"]
    );

    let gcode = std::fs::read_to_string(&gcode_path).expect("read emitted gcode");
    assert!(
        gcode.contains("ANTI-WARP-MOUSE-EAR"),
        "G-code must include anti-warp mouse-ear comment header"
    );
    assert!(gcode.contains("G1 "));

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 7. Headless `parts render --thermal|--flow|--modal` AND `parts snap`
//    across `view|try|build` tabs on `samples/actuator-pod.parts`
// ============================================================================

#[test]
fn p5_7_headless_render_v20_modes_and_snap_all_tabs() {
    let dir = temp_dir("render-snap");

    for (flag, name) in [
        ("--thermal", "thermal.png"),
        ("--flow", "flow.png"),
        ("--modal", "modal.png"),
    ] {
        let out_png = dir.join(name);
        let out = Command::new(parts_bin())
            .current_dir(repo_root())
            .args([
                "render",
                "samples/actuator-pod.parts",
                flag,
                "--width",
                "640",
                "--height",
                "480",
                "-o",
                out_png.to_str().unwrap(),
            ])
            .output()
            .expect("run parts render v2.0 mode");
        assert!(
            out.status.success(),
            "parts render {flag} failed:\nstdout:\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        let bytes = std::fs::read(&out_png).expect("read rendered png");
        assert_valid_non_blank_png(&bytes, 12);
    }

    for tab in ["view", "try", "build"] {
        let out_png = dir.join(format!("snap_{tab}.png"));
        let out = Command::new(parts_bin())
            .current_dir(repo_root())
            .args([
                "snap",
                "samples/actuator-pod.parts",
                "--tab",
                tab,
                "--width",
                "960",
                "--height",
                "640",
                "-o",
                out_png.to_str().unwrap(),
            ])
            .output()
            .expect("run parts snap");
        assert!(
            out.status.success(),
            "parts snap --tab {tab} failed:\nstdout:\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        let bytes = std::fs::read(&out_png).expect("read snap png");
        assert_valid_non_blank_png(&bytes, 16);
    }

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 8. `parts mcp` exposes all 10 tools & runs `parts_optimize`/`parts_multiphysics`,
//    and `parts skill --tokens` stays strictly `< 2,000`
// ============================================================================

#[test]
fn p5_8_mcp_ten_tools_and_skill_under_2000_tokens() {
    // 1. Skill token check
    let skill_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args(["skill", "--tokens", "--json"])
        .output()
        .expect("run parts skill --tokens --json");
    assert!(
        skill_out.status.success(),
        "parts skill failed: {}",
        String::from_utf8_lossy(&skill_out.stderr)
    );
    let skill_json: Value = serde_json::from_slice(&skill_out.stdout).expect("valid skill json");
    let tokens = skill_json["tokens_estimate"].as_u64().unwrap();
    assert!(
        tokens < 2000,
        "parts skill must stay < 2,000 tokens, got {tokens}"
    );
    assert_eq!(skill_json["within_budget"], true);

    // 2. MCP stdio server: initialize + tools/list (10 tools) + parts_optimize + parts_multiphysics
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
        let reqs = [
            json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {
                    "protocolVersion": "2024-11-05",
                    "capabilities": {},
                    "clientInfo": { "name": "phase5-gate", "version": "2.0.0" }
                }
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
                    "name": "parts_optimize",
                    "arguments": {
                        "file": "samples/bearing-block.parts",
                        "vol_frac": 0.45,
                        "mfg_filter": "overhang",
                        "overhang_deg": 45.0
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "parts_multiphysics",
                    "arguments": {
                        "file": "samples/actuator-pod.parts",
                        "thermal": true,
                        "cfd": true,
                        "magnet": true,
                        "modal": true,
                        "gradients": true,
                        "montecarlo_n": 1000
                    }
                }
            }),
        ];
        for r in &reqs {
            writeln!(stdin, "{r}").expect("write mcp req");
        }
    }

    let out = child.wait_with_output().expect("wait parts mcp");
    assert!(
        out.status.success(),
        "parts mcp failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    let responses: Vec<Value> = stdout
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).expect("valid json-rpc response"))
        .collect();
    assert_eq!(responses.len(), 4);

    // Server version must match workspace package version (2.1.0)
    assert_eq!(
        responses[0]["result"]["serverInfo"]["version"],
        env!("CARGO_PKG_VERSION")
    );

    // Exact 44 tools exposed
    let tools = responses[1]["result"]["tools"]
        .as_array()
        .expect("tools array");
    assert_eq!(tools.len(), 44);
    let names: HashSet<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    for expected in [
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
    ] {
        assert!(names.contains(expected), "missing MCP tool `{expected}`");
    }

    // Check `parts_optimize` tool call
    assert_eq!(responses[2]["result"]["isError"], false);
    let opt_body: Value = serde_json::from_str(
        responses[2]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(opt_body["passed"], true);
    assert!(opt_body["overhang_violation_pct"].as_f64().unwrap() <= 1e-6);

    // Check `parts_multiphysics` tool call
    assert_eq!(responses[3]["result"]["isError"], false);
    let mp_body: Value = serde_json::from_str(
        responses[3]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(mp_body["passed"], true);
    assert_eq!(mp_body["thermal"]["passed"], true);
    assert_eq!(mp_body["cfd"]["converged"], true);
    assert_eq!(mp_body["magnet"]["passed"], true);
    assert_eq!(mp_body["modal"]["passed"], true);
    assert_eq!(mp_body["montecarlo"]["passed"], true);
}
