#![forbid(unsafe_code)]

use parts_cli::state::{AppState, Tab};
use parts_cli::theme::ThemePreset;
use parts_cli::ui;
use parts_fab::{parse_and_verify_dxf, validate_urdf};
use parts_geom::{check_part_interference, import_ap242_step};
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
        "parts-phase4-gate-{tag}-{}-{}",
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
// 1. Flagship `servo-bracket.parts` loads, builds watertight/clash-free, passes
//    `parts check --strict`, and fails `#FIT!` when `--param bore_d=19.70`
// ============================================================================

#[test]
fn p4_servo_bracket_loads_passes_strict_and_fails_fit_on_undersize_bore() {
    let servo_path = repo_root().join("samples/servo-bracket.parts");

    // In-process AppState check (also verifies built-in sample lookup from anywhere!)
    let state = AppState::from_target(Some("servo-bracket"), ThemePreset::Graphite)
        .expect("load built-in servo-bracket");
    assert_eq!(state.active_sample, 4);
    assert_eq!(state.doc.model_kind, ModelKind::ServoBracket);
    assert_eq!(state.mesh.parts.len(), 8);
    assert!(state.mesh.watertight);
    assert!(
        check_part_interference(&state.mesh).is_empty(),
        "servo-bracket must have 0 volumetric clashes"
    );
    assert!(
        state.proof.passed && state.proof.fail_count == 0 && state.proof.warn_count == 0,
        "servo-bracket proof must pass strictly: {:#?}",
        state.proof.checks
    );
    assert!(
        state.sim.passed && state.sim.safety_factor_xy > 2.5 && state.sim.safety_factor_z > 2.5,
        "6061-T6 servo-bracket sim must pass > 2.5x: {:?}",
        state.sim
    );

    // CLI `parts check samples/servo-bracket.parts --strict --json` -> exit 0
    let ok_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args(["check", servo_path.to_str().unwrap(), "--strict", "--json"])
        .output()
        .expect("run parts check --strict on servo-bracket");
    assert!(
        ok_out.status.success(),
        "parts check --strict failed on servo-bracket (exit {:?}):\nstdout: {}\nstderr: {}",
        ok_out.status.code(),
        String::from_utf8_lossy(&ok_out.stdout),
        String::from_utf8_lossy(&ok_out.stderr)
    );
    let ok_json: Value = serde_json::from_slice(&ok_out.stdout).expect("valid check json");
    assert_eq!(ok_json["passed"], true);
    assert_eq!(ok_json["fail_count"], 0);
    assert_eq!(ok_json["warn_count"], 0);
    assert_eq!(ok_json["watertight"], true);
    assert_eq!(ok_json["clash_count"], 0);

    // CLI `parts check samples/servo-bracket.parts --param bore_d=19.70 --json` -> exit 1 + #FIT!
    let bad_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "check",
            servo_path.to_str().unwrap(),
            "--param",
            "bore_d=19.70",
            "--json",
        ])
        .output()
        .expect("run parts check with undersize bore_d=19.70");
    assert_eq!(
        bad_out.status.code(),
        Some(1),
        "undersize bore_d=19.70 must exit 1: stdout={}",
        String::from_utf8_lossy(&bad_out.stdout)
    );
    let bad_json: Value = serde_json::from_slice(&bad_out.stdout).expect("valid fail check json");
    assert_eq!(bad_json["passed"], false);
    let checks = bad_json["checks"].as_array().expect("checks array");
    assert!(
        checks
            .iter()
            .any(|c| c["code"] == "Fit" && c["severity"] == "Fail"),
        "expected failing #FIT! check for bore_d=19.70, got: {checks:#?}"
    );
}

// ============================================================================
// 2. `parts build samples/servo-bracket.parts --format ap242` passes both
//    pure-Rust `import_ap242_step` AND `python3 tests/oracles/step_occt_oracle.py`
// ============================================================================

#[test]
fn p4_build_ap242_roundtrips_pure_rust_and_python_occt_oracle() {
    let dir = temp_dir("ap242");
    let step_path = dir.join("servo_bracket_ap242.step");
    let servo_path = repo_root().join("samples/servo-bracket.parts");

    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "build",
            servo_path.to_str().unwrap(),
            "--format",
            "ap242",
            "-o",
            step_path.to_str().unwrap(),
        ])
        .output()
        .expect("run parts build --format ap242");
    assert!(
        out.status.success(),
        "parts build --format ap242 failed (exit {:?}):\nstdout: {}\nstderr: {}",
        out.status.code(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(step_path.is_file());

    // Pure-Rust AP242 import verification
    let step_text = std::fs::read_to_string(&step_path).expect("read exported AP242 STEP");
    let ap_doc = import_ap242_step(&step_text).expect("import_ap242_step");
    assert!(
        ap_doc
            .schema
            .contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING")
    );
    assert_eq!(ap_doc.solid_count, 7);
    assert_eq!(ap_doc.open_shell_count, 1);
    assert!(ap_doc.nurbs_surfaces.len() >= 3);
    assert!(ap_doc.pmi.len() >= 8);
    assert!(ap_doc.colors.len() >= 6);
    assert!(
        ap_doc
            .nurbs_face_names
            .iter()
            .any(|n| n == "nurbs_shroud.skin")
    );
    assert!(
        ap_doc
            .analytic_face_names
            .iter()
            .any(|n| n == "cnc_base.bearing_bore")
    );

    // External Python STEP Oracle verification (`tests/oracles/step_occt_oracle.py`)
    let (bb_min, bb_max) = ap_doc.bbox_mm.expect("AP242 bbox");
    let manifest = format!(
        r#"{{
  "parts": [
    {{
      "name": "servo_bracket_ap242",
      "file": "servo_bracket_ap242.step",
      "require_schema": "AP242",
      "bbox_min": [{:.5}, {:.5}, {:.5}],
      "bbox_max": [{:.5}, {:.5}, {:.5}],
      "bore_diameters_mm": [20.0, 4.5],
      "surface_types": ["PLANE", "CYLINDRICAL_SURFACE", "B_SPLINE_SURFACE_WITH_KNOTS", "RATIONAL_B_SPLINE_SURFACE"],
      "min_nurbs_surfaces": 3,
      "min_rational_nurbs": 1,
      "min_colors": 6,
      "min_pmi": 8,
      "expected_face_names": [
        "cnc_base.bearing_bore",
        "cnc_base.pocket_left",
        "sheet_gusset.flange_top",
        "nurbs_shroud.skin",
        "cnc_base.rib_fillet_nurbs"
      ]
    }}
  ]
}}"#,
        bb_min[0], bb_min[1], bb_min[2], bb_max[0], bb_max[1], bb_max[2]
    );
    let manifest_path = dir.join("ap242_manifest.json");
    std::fs::write(&manifest_path, manifest).expect("write manifest");

    let oracle_script = repo_root().join("tests/oracles/step_occt_oracle.py");
    let py = Command::new("python3")
        .arg(&oracle_script)
        .arg(&dir)
        .arg("--manifest")
        .arg(&manifest_path)
        .arg("--json")
        .output()
        .expect("run step_occt_oracle.py");
    let py_stdout = String::from_utf8_lossy(&py.stdout);
    let py_stderr = String::from_utf8_lossy(&py.stderr);
    assert!(
        py.status.success(),
        "step_occt_oracle.py failed (exit {:?}):\nstdout: {py_stdout}\nstderr: {py_stderr}",
        py.status.code()
    );
    assert!(
        py_stdout.contains("\"passed\": 1") && py_stdout.contains("\"failed\": 0"),
        "expected 1/1 AP242 oracle pass, got:\n{py_stdout}"
    );

    // Also verify `parts build --format ap242` on another model (geared-latch)
    let latch_step = dir.join("geared_latch_ap242.step");
    let latch_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "build",
            "geared-latch",
            "--format",
            "ap242",
            "-o",
            latch_step.to_str().unwrap(),
        ])
        .output()
        .expect("run parts build --format ap242 on geared-latch");
    assert!(latch_out.status.success());
    let latch_text = std::fs::read_to_string(&latch_step).expect("read geared-latch AP242");
    let latch_ap = import_ap242_step(&latch_text).expect("parse geared-latch AP242");
    assert!(latch_ap.solid_count >= 5);
    assert!(!latch_ap.pmi.is_empty());
    assert!(!latch_ap.colors.is_empty());

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 3. `parts cnc` + `parts fit` exact ISO 286-2 micrometer checks
// ============================================================================

#[test]
fn p4_cnc_and_iso286_fit_cli_exact_bounds() {
    let servo_path = repo_root().join("samples/servo-bracket.parts");

    // 3a. `parts cnc samples/servo-bracket.parts --mode 3plus2 --material al6061 --json`
    let cnc_out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "cnc",
            servo_path.to_str().unwrap(),
            "--mode",
            "3plus2",
            "--material",
            "al6061",
            "--json",
        ])
        .output()
        .expect("run parts cnc");
    assert!(
        cnc_out.status.success(),
        "parts cnc failed (exit {:?}):\nstdout: {}\nstderr: {}",
        cnc_out.status.code(),
        String::from_utf8_lossy(&cnc_out.stdout),
        String::from_utf8_lossy(&cnc_out.stderr)
    );
    let cnc_json: Value = serde_json::from_slice(&cnc_out.stdout).expect("valid cnc json");
    assert_eq!(cnc_json["passed"], true);
    let fits = cnc_json["iso286_results"]
        .as_array()
        .expect("iso286_results");
    assert_eq!(fits.len(), 1);
    assert_eq!(fits[0]["min_clearance_um"], 7.0);
    assert_eq!(fits[0]["max_clearance_um"], 41.0);
    assert_eq!(fits[0]["fit_class"], "Clearance");

    // 3b. `parts fit 20 H7/g6 --json` -> exact +7..+41 µm Clearance
    let f1 = Command::new(parts_bin())
        .args(["fit", "20", "H7/g6", "--json"])
        .output()
        .expect("run parts fit 20 H7/g6");
    assert!(f1.status.success());
    let j1: Value = serde_json::from_slice(&f1.stdout).expect("fit H7/g6 json");
    assert_eq!(j1["fit_class"], "Clearance");
    assert_eq!(j1["hole"]["upper_dev_um"], 21.0);
    assert_eq!(j1["hole"]["lower_dev_um"], 0.0);
    assert_eq!(j1["shaft"]["upper_dev_um"], -7.0);
    assert_eq!(j1["shaft"]["lower_dev_um"], -20.0);
    assert_eq!(j1["min_clearance_um"], 7.0);
    assert_eq!(j1["max_clearance_um"], 41.0);

    // 3c. `parts fit 20 H7/p6 --json` -> exact -35..-1 µm Interference
    let f2 = Command::new(parts_bin())
        .args(["fit", "20", "H7/p6", "--json"])
        .output()
        .expect("run parts fit 20 H7/p6");
    assert!(f2.status.success());
    let j2: Value = serde_json::from_slice(&f2.stdout).expect("fit H7/p6 json");
    assert_eq!(j2["fit_class"], "Interference");
    assert_eq!(j2["shaft"]["upper_dev_um"], 35.0);
    assert_eq!(j2["shaft"]["lower_dev_um"], 22.0);
    assert_eq!(j2["min_clearance_um"], -35.0);
    assert_eq!(j2["max_clearance_um"], -1.0);

    // 3d. Out-of-tolerance measured shaft exits 1
    let f_bad = Command::new(parts_bin())
        .args([
            "fit", "20", "H7/g6", "--hole", "20.015", "--shaft", "20.005", "--json",
        ])
        .output()
        .expect("run parts fit failing measured check");
    assert_eq!(f_bad.status.code(), Some(1));
    let j_bad: Value = serde_json::from_slice(&f_bad.stdout).expect("fit bad json");
    assert_eq!(j_bad["passed"], false);
}

// ============================================================================
// 4. `parts unfold samples/servo-bracket.parts --format both --json` emits
//    valid DXF R12 and 1:1 `%PDF-1.4` cut template (`283.46` pt 100 mm bar)
// ============================================================================

#[test]
fn p4_unfold_emits_valid_dxf_r12_and_exact_1to1_pdf_template() {
    let dir = temp_dir("unfold");
    let servo_path = repo_root().join("samples/servo-bracket.parts");

    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "unfold",
            servo_path.to_str().unwrap(),
            "--format",
            "both",
            "-o",
            dir.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts unfold");
    assert!(
        out.status.success(),
        "parts unfold failed (exit {:?}):\nstdout: {}\nstderr: {}",
        out.status.code(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let j: Value = serde_json::from_slice(&out.stdout).expect("valid unfold json");
    assert_eq!(j["dfm_passed"], true);
    let dxf_path = PathBuf::from(j["dxf_path"].as_str().expect("dxf_path"));
    let pdf_path = PathBuf::from(j["pdf_path"].as_str().expect("pdf_path"));
    assert!(dxf_path.is_file(), "missing DXF at {}", dxf_path.display());
    assert!(pdf_path.is_file(), "missing PDF at {}", pdf_path.display());

    // Strict AutoCAD DXF R12 verification
    let dxf_text = std::fs::read_to_string(&dxf_path).expect("read DXF");
    let dxf_ver = parse_and_verify_dxf(&dxf_text).expect("parse_and_verify_dxf");
    assert_eq!(dxf_ver.acad_version, "AC1009");
    assert_eq!(dxf_ver.insunits, Some(4));
    assert!(dxf_ver.outer_contour_closed);
    assert!(dxf_ver.outer_cut_segments >= 4);
    assert!(dxf_ver.bend_up_count + dxf_ver.bend_down_count >= 1);

    // Strict 1:1 printable `%PDF-1.4` + exact `283.46` pt 100 mm calibration scale bar
    let pdf_bytes = std::fs::read(&pdf_path).expect("read cut-template PDF");
    let pdf_text = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_text.starts_with("%PDF-1.4"));
    assert!(pdf_text.contains("%%EOF"));
    assert!(
        pdf_text.contains("283.46"),
        "1:1 PDF must contain exact 100 mm = 283.46 pt verification scale bar"
    );

    // Also verify `parts build --format dxf` and `--format cut-pdf`
    let build_dxf = dir.join("build_flat.dxf");
    let build_pdf = dir.join("build_cut.pdf");
    assert!(
        Command::new(parts_bin())
            .current_dir(repo_root())
            .args([
                "build",
                "servo-bracket",
                "--format",
                "dxf",
                "-o",
                build_dxf.to_str().unwrap(),
            ])
            .output()
            .unwrap()
            .status
            .success()
    );
    assert!(
        Command::new(parts_bin())
            .current_dir(repo_root())
            .args([
                "build",
                "servo-bracket",
                "--format",
                "cut-pdf",
                "-o",
                build_pdf.to_str().unwrap(),
            ])
            .output()
            .unwrap()
            .status
            .success()
    );
    assert!(parse_and_verify_dxf(&std::fs::read_to_string(&build_dxf).unwrap()).is_ok());
    assert!(std::fs::read(&build_pdf).unwrap().starts_with(b"%PDF-1.4"));

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 5. `parts urdf samples/geared-latch.parts --json` writes valid URDF XML +
//    binary STL link meshes passing `validate_urdf`
// ============================================================================

#[test]
fn p4_urdf_exports_valid_xml_and_binary_stl_link_meshes() {
    let dir = temp_dir("urdf");
    let latch_path = repo_root().join("samples/geared-latch.parts");

    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "urdf",
            latch_path.to_str().unwrap(),
            "-o",
            dir.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts urdf");
    assert!(
        out.status.success(),
        "parts urdf failed (exit {:?}):\nstdout: {}\nstderr: {}",
        out.status.code(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let j: Value = serde_json::from_slice(&out.stdout).expect("valid urdf json");
    assert_eq!(j["valid"], true);

    let urdf_path = PathBuf::from(j["urdf_path"].as_str().expect("urdf_path"));
    assert!(urdf_path.is_file());
    let xml = std::fs::read_to_string(&urdf_path).expect("read URDF XML");
    let val = validate_urdf(&xml).expect("validate_urdf");
    assert!(val.link_count >= 3);
    assert!(val.joint_count >= 2);
    assert!(val.revolute_joints >= 1);
    assert!(val.total_mass_kg > 0.005);

    let stls = j["mesh_stl_paths"].as_array().expect("mesh_stl_paths");
    assert_eq!(stls.len(), val.link_count);
    for s in stls {
        let p = PathBuf::from(s.as_str().unwrap());
        let bytes = std::fs::read(&p).expect("read link binary STL");
        assert!(bytes.len() > 84, "binary STL too small: {}", p.display());
    }

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 6. Declared-load `must hold 20 N on cam.hook` evaluates cleanly at 20 N (PASS)
//    independently from the Try It 35 N bench overload (FAIL) in AppState & Code tab!
// ============================================================================

#[test]
fn p4_declared_hold_load_decoupled_from_try_it_bench_slider() {
    let latch_path = repo_root().join("samples/geared-latch.parts");
    let mut state =
        AppState::from_target(Some(latch_path.to_str().unwrap()), ThemePreset::Graphite)
            .expect("load geared-latch");

    // Try It bench defaults to 35 N -> interactive beam estimate is overloaded (`!sim.passed`)
    assert!((state.sim_inputs.load_n - 35.0).abs() < 1e-3);
    assert!(
        !state.sim.passed,
        "at 35 N interactive bench load, geared-latch beam estimate should fail"
    );

    // Declared `must hold 20 N on cam.hook, safety_factor: 1.8` MUST PASS at 20 N (~2.0x)!
    assert_eq!(state.declared_hold_verdicts.len(), 1);
    let (raw_rule, verdict) = &state.declared_hold_verdicts[0];
    assert!(raw_rule.contains("20 N") && raw_rule.contains("cam.hook"));
    assert!((verdict.force_n - 20.0).abs() < 1e-3);
    assert!((verdict.required_sf - 1.8).abs() < 1e-3);
    assert!(
        verdict.passed && verdict.min_sf >= 1.8,
        "declared 20 N rule on cam.hook must PASS independently of 35 N slider: {verdict:?}"
    );

    // Even cranking the Try It bench slider to 95 N does NOT corrupt the Code tab's 20 N verdict!
    state.set_load_n(95.0);
    assert!(!state.sim.passed);
    assert!(state.declared_hold_verdicts[0].1.passed);

    // Verify Code tab renders `PASS` pill + `20 N` evidence for `must hold 20 N on cam.hook`!
    state.set_tab(Tab::Code);
    let mut rt = rune::Runtime::new(state, ui::view, (1280.0, 800.0), rune::Env::new(true, 1.0));
    rt.frame(0.0);
    rt.frame(0.016);

    let code_texts: Vec<String> = rt.elements().into_iter().filter_map(|e| e.text).collect();
    assert!(
        code_texts.iter().any(|t| t.contains("at 20 N")),
        "Code tab must show declared 20 N evidence; texts sample: {:?}",
        code_texts
            .iter()
            .filter(|t| t.contains("N") || t.contains("PASS") || t.contains("FAIL"))
            .collect::<Vec<_>>()
    );
    assert!(
        !code_texts.iter().any(|t| t == "FAIL"),
        "Code tab on default geared-latch must have zero FAIL pills when 20 N rule passes"
    );

    // Also verify declared load PASS on servo-bracket (120 N), bearing-block (35 N), cable-clip (18 N)
    for (sample, exp_force) in [
        ("servo-bracket", 120.0_f32),
        ("bearing-block", 35.0_f32),
        ("cable-clip", 18.0_f32),
    ] {
        let st = AppState::from_target(Some(sample), ThemePreset::Graphite).unwrap();
        assert_eq!(st.declared_hold_verdicts.len(), 1, "{sample}");
        let (_, v) = &st.declared_hold_verdicts[0];
        assert!((v.force_n - exp_force).abs() < 1e-3, "{sample}");
        assert!(v.passed, "{sample} declared load failed: {v:?}");
    }
}

// ============================================================================
// 7. `parts mcp` exposes all 8 tools AND `parts skill --tokens` is < 2,000
// ============================================================================

#[test]
fn p4_mcp_exposes_8_tools_and_skill_under_2000_tokens() {
    let dir = temp_dir("mcp-v10");

    // 7a. `parts skill --tokens --json` strictly under 2,000 tokens
    let skill_out = Command::new(parts_bin())
        .args(["skill", "--tokens", "--json"])
        .output()
        .expect("run parts skill --tokens --json");
    assert!(skill_out.status.success());
    let sk: Value = serde_json::from_slice(&skill_out.stdout).expect("valid skill json");
    let tokens = sk["tokens_estimate"].as_u64().expect("tokens_estimate");
    assert!(
        tokens < 2000,
        "parts SKILL.md exceeded 2,000 token budget: {tokens}"
    );
    assert_eq!(sk["within_budget"], true);

    // 7b. Live stdio `parts mcp` exposes all 8 tools and executes `parts_cnc` + `parts_unfold`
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
                "params": {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "p4-gate", "version": "1.0.0"}}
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
                    "name": "parts_cnc",
                    "arguments": {
                        "file": "servo-bracket",
                        "mode": "3plus2",
                        "material": "al6061"
                    }
                }
            }),
            json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "parts_unfold",
                    "arguments": {
                        "file": "servo-bracket",
                        "format": "both",
                        "out": dir.display().to_string()
                    }
                }
            }),
        ];
        for r in &requests {
            writeln!(stdin, "{r}").expect("write mcp req");
        }
    }

    let out = child.wait_with_output().expect("wait mcp");
    assert!(out.status.success());
    let stdout = String::from_utf8_lossy(&out.stdout);
    let responses: Vec<Value> = stdout
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).expect("valid mcp json line"))
        .collect();
    assert_eq!(responses.len(), 4);

    // Check exact 34 tools
    let tools = responses[1]["result"]["tools"]
        .as_array()
        .expect("tools array");
    let names: HashSet<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert_eq!(tools.len(), 34);
    for expected in [
        "parts_check",
        "parts_diff",
        "parts_inspect",
        "parts_notes",
        "parts_render",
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

    // Check `parts_cnc` response
    let cnc_body: Value = serde_json::from_str(
        responses[2]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(cnc_body["passed"], true);
    assert_eq!(cnc_body["iso286_results"][0]["min_clearance_um"], 7.0);

    // Check `parts_unfold` response
    let unf_body: Value = serde_json::from_str(
        responses[3]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .unwrap();
    assert_eq!(unf_body["dfm_passed"], true);
    assert!(Path::new(unf_body["dxf_path"].as_str().unwrap()).is_file());
    assert!(Path::new(unf_body["pdf_path"].as_str().unwrap()).is_file());

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 8. Headless `parts snap samples/servo-bracket.parts --tab view|try|build`
//    renders crisp valid PNGs with zero panics
// ============================================================================

#[test]
fn p4_headless_snap_servo_bracket_view_try_and_build_tabs() {
    let dir = temp_dir("snap-servo");
    let servo_path = repo_root().join("samples/servo-bracket.parts");

    for tab in ["view", "try", "build"] {
        let png_path = dir.join(format!("servo-bracket-{tab}.png"));
        let out = Command::new(parts_bin())
            .current_dir(repo_root())
            .args([
                "snap",
                servo_path.to_str().unwrap(),
                "--tab",
                tab,
                "--theme",
                "graphite",
                "-o",
                png_path.to_str().unwrap(),
            ])
            .output()
            .unwrap_or_else(|e| panic!("run parts snap --tab {tab}: {e}"));
        assert!(
            out.status.success(),
            "parts snap servo-bracket --tab {tab} failed (exit {:?}):\nstdout: {}\nstderr: {}",
            out.status.code(),
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        let bytes = std::fs::read(&png_path).expect("read snapped PNG");
        assert_valid_non_blank_png(&bytes, 24);
    }

    let _ = std::fs::remove_dir_all(&dir);
}
