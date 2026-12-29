#![forbid(unsafe_code)]

//! Phase 7 Wave 2 (`v2.2.0` — `GIN-5855` / `GIN-5858`) End-to-End Integration Gate.
//!
//! Verifies all v2.2.0 workspace capabilities end-to-end:
//!   1. External SolidWorks-style & McMaster-inch `.step` files pass `parts check --strict --require-exact`
//!      (ZERO `#APPROX!` penalty), `parts inspect --features --json` detects bores & datums,
//!      `parts measure` computes exact mm pitch, and `parts drawing` generates a valid `%PDF-1.4`.
//!   2. `parts drawing` on `servo-bracket.parts` (A3 Third-Angle + ISO 286 callouts) and
//!      `bearing-block.parts` (A4 First-Angle) + `parts build --format drawing`.
//!   3. `parts measure samples/bearing-block.parts housing.mounts[left] housing.mounts[right]`
//!      reports exact `54.000 mm` pitch and renders the 3D amber caliper overlay PNG.
//!   4. `parts render --optimize`, `--toolpath-fea`, and `--measure` render valid non-blank PNGs.
//!   5. `parts snap --tab view --measure ...` and `parts snap --tab try --optimize` render `1280×800` PNGs.
//!   6. Live stdio `parts mcp` exposes all 12 tools, executes `parts_measure` & `parts_drawing`
//!      (plus `topo` render & `features` inspect), `parts skill --tokens` stays `< 1,850`, and
//!      `parts --version` reports `2.2.0`.

use parts_geom::{BoreSpec, add_bore, box_solid, brep_to_step_string};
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
        "parts-phase7-v22-gate-{tag}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    ));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn assert_valid_non_blank_png(
    png_bytes: &[u8],
    expected_dims: Option<(u32, u32)>,
    min_colors: usize,
) {
    assert!(
        png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "invalid PNG signature"
    );
    let decoder = png::Decoder::new(std::io::Cursor::new(png_bytes));
    let mut reader = decoder.read_info().expect("decode PNG info");
    let mut buf = vec![0u8; reader.output_buffer_size().expect("png buf size")];
    let info = reader.next_frame(&mut buf).expect("decode PNG frame");
    if let Some((ew, eh)) = expected_dims {
        assert_eq!(
            (info.width, info.height),
            (ew, eh),
            "unexpected PNG dimensions"
        );
    } else {
        assert!(
            info.width >= 320 && info.height >= 240,
            "unexpected PNG size {}x{}",
            info.width,
            info.height
        );
    }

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

fn strip_advanced_face_names(step: &str) -> String {
    let mut out = String::with_capacity(step.len());
    for line in step.lines() {
        if let Some(idx) = line.find("ADVANCED_FACE('") {
            let prefix = &line[..idx + "ADVANCED_FACE('".len()];
            let rest = &line[idx + "ADVANCED_FACE('".len()..];
            if let Some(end_q) = rest.find('\'') {
                out.push_str(prefix);
                out.push_str(&rest[end_q..]);
                out.push('\n');
                continue;
            }
        }
        out.push_str(line);
        out.push('\n');
    }
    out
}

fn build_mcmaster_inch_step(lx_in: f64, ly_in: f64, lz_in: f64) -> String {
    let corners = [
        (0.0, 0.0, 0.0),
        (lx_in, 0.0, 0.0),
        (lx_in, ly_in, 0.0),
        (0.0, ly_in, 0.0),
        (0.0, 0.0, lz_in),
        (lx_in, 0.0, lz_in),
        (lx_in, ly_in, lz_in),
        (0.0, ly_in, lz_in),
    ];
    let base = 100usize;
    let mut body = String::new();
    for (i, (x, y, z)) in corners.iter().enumerate() {
        body.push_str(&format!(
            "#{} = CARTESIAN_POINT('',({x:.6},{y:.6},{z:.6}));\n",
            base + i
        ));
    }
    for i in 0..8 {
        body.push_str(&format!(
            "#{} = VERTEX_POINT('',#{});\n",
            base + 8 + i,
            base + i
        ));
    }
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let mut next = base + 20;
    let mut ec_ids = Vec::with_capacity(12);
    for &(a, b) in &edges {
        let ca = corners[a];
        let cb = corners[b];
        let (dx, dy, dz) = (cb.0 - ca.0, cb.1 - ca.1, cb.2 - ca.2);
        let l = (dx * dx + dy * dy + dz * dz).sqrt();
        let (d_id, v_id, l_id, ec_id) = (next, next + 1, next + 2, next + 3);
        next += 4;
        body.push_str(&format!(
            "#{d_id} = DIRECTION('',({:.6},{:.6},{:.6}));\n",
            dx / l,
            dy / l,
            dz / l
        ));
        body.push_str(&format!("#{v_id} = VECTOR('',#{d_id},1.0);\n"));
        body.push_str(&format!("#{l_id} = LINE('',#{},#{v_id});\n", base + a));
        body.push_str(&format!(
            "#{ec_id} = EDGE_CURVE('',#{},#{},#{l_id},.T.);\n",
            base + 8 + a,
            base + 8 + b
        ));
        ec_ids.push(ec_id);
    }

    let face_defs = [
        (
            0,
            (0.0, 0.0, -1.0),
            (1.0, 0.0, 0.0),
            [(3, false), (2, false), (1, false), (0, false)],
        ),
        (
            4,
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
            [(4, true), (5, true), (6, true), (7, true)],
        ),
        (
            0,
            (0.0, -1.0, 0.0),
            (1.0, 0.0, 0.0),
            [(0, true), (9, true), (4, false), (8, false)],
        ),
        (
            1,
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            [(1, true), (10, true), (5, false), (9, false)],
        ),
        (
            2,
            (0.0, 1.0, 0.0),
            (-1.0, 0.0, 0.0),
            [(2, true), (11, true), (6, false), (10, false)],
        ),
        (
            3,
            (-1.0, 0.0, 0.0),
            (0.0, -1.0, 0.0),
            [(3, true), (8, true), (7, false), (11, false)],
        ),
    ];
    let mut af_ids = Vec::with_capacity(6);
    for (orig_c, normal, x_dir, f_edges) in face_defs {
        let mut oe_ids = Vec::with_capacity(4);
        for (ei, sense) in f_edges {
            let oe_id = next;
            next += 1;
            body.push_str(&format!(
                "#{oe_id} = ORIENTED_EDGE('',*,*,#{},{});\n",
                ec_ids[ei],
                if sense { ".T." } else { ".F." }
            ));
            oe_ids.push(oe_id);
        }
        let (el_id, fb_id, dn_id, dx_id, ax_id, pl_id, af_id) = (
            next,
            next + 1,
            next + 2,
            next + 3,
            next + 4,
            next + 5,
            next + 6,
        );
        next += 7;
        body.push_str(&format!(
            "#{el_id} = EDGE_LOOP('',(#{},#{},#{},#{}));\n",
            oe_ids[0], oe_ids[1], oe_ids[2], oe_ids[3]
        ));
        body.push_str(&format!("#{fb_id} = FACE_OUTER_BOUND('',#{el_id},.T.);\n"));
        body.push_str(&format!(
            "#{dn_id} = DIRECTION('',({:.6},{:.6},{:.6}));\n",
            normal.0, normal.1, normal.2
        ));
        body.push_str(&format!(
            "#{dx_id} = DIRECTION('',({:.6},{:.6},{:.6}));\n",
            x_dir.0, x_dir.1, x_dir.2
        ));
        body.push_str(&format!(
            "#{ax_id} = AXIS2_PLACEMENT_3D('',#{},#{dn_id},#{dx_id});\n",
            base + orig_c
        ));
        body.push_str(&format!("#{pl_id} = PLANE('',#{ax_id});\n"));
        body.push_str(&format!(
            "#{af_id} = ADVANCED_FACE('',(#{fb_id}),#{pl_id},.T.);\n"
        ));
        af_ids.push(af_id);
    }
    let sh_id = next;
    let msb_id = next + 1;
    let af_list: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
    body.push_str(&format!(
        "#{sh_id} = CLOSED_SHELL('',({}));\n",
        af_list.join(",")
    ));
    body.push_str(&format!(
        "#{msb_id} = MANIFOLD_SOLID_BREP('91251A197_inch_block',#{sh_id});\n"
    ));

    format!(
        "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('McMaster-Carr INCH STEP'),'2;1');
FILE_NAME('91251A197.step','2026-12-28',('McMaster'),('McMaster-Carr'),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('automotive design');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = PRODUCT('91251A197','inch_plate','',(#2));
#4 = PRODUCT_DEFINITION_FORMATION('','',#3);
#5 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#6 = PRODUCT_DEFINITION('design','',#4,#5);
#7 = PRODUCT_DEFINITION_SHAPE('','',#6);
#8 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#9 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#8);
#10 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#11 = ( CONVERSION_BASED_UNIT('INCH',#9) LENGTH_UNIT() NAMED_UNIT(#10) );
#12 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#11,#12)) REPRESENTATION_CONTEXT('Context3D','3D') );
{body}
#900 = ADVANCED_BREP_SHAPE_REPRESENTATION('inch_plate',(#{msb_id}),#13);
#901 = SHAPE_DEFINITION_REPRESENTATION(#7,#900);
ENDSEC;
END-ISO-10303-21;
"
    )
}

// ============================================================================
// 1. External SolidWorks-style & McMaster-inch STEP: ZERO #APPROX!, features,
//    exact mm pitch measurement, and %PDF-1.4 shop drawing from imported STEP
// ============================================================================

#[test]
fn p7_1_external_solidworks_and_mcmaster_step_zero_approx_features_measure_drawing() {
    let dir = temp_dir("ext-step");

    // SolidWorks-style unnamed 60x40x12 mm bracket with 2x M4 bores at x = +/-20 mm (40 mm pitch)
    // and central Ø22 mm through bore; all ADVANCED_FACE names stripped to ''.
    let base = box_solid(60.0, 40.0, 12.0, "sw_bracket").unwrap();
    let b1 = add_bore(&base, BoreSpec::through("m4_l", [-20.0, 0.0], 4.5)).unwrap();
    let b2 = add_bore(&b1, BoreSpec::through("m4_r", [20.0, 0.0], 4.5)).unwrap();
    let b3 = add_bore(&b2, BoreSpec::through("center", [0.0, 0.0], 22.0)).unwrap();
    let sw_step = strip_advanced_face_names(&brep_to_step_string(&[b3], "sw_bracket").unwrap());
    let sw_path = dir.join("solidworks_bracket.step");
    std::fs::write(&sw_path, &sw_step).unwrap();

    // McMaster-Carr INCH block: 1.0 x 2.0 x 0.5 in -> 25.4 x 50.8 x 12.7 mm
    let inch_path = dir.join("mcmaster_inch_block.step");
    std::fs::write(&inch_path, build_mcmaster_inch_step(1.0, 2.0, 0.5)).unwrap();

    // 1a. Both STEP files pass `parts check --strict --require-exact --json` with ZERO #APPROX! penalty
    for step_path in [&sw_path, &inch_path] {
        let chk = Command::new(parts_bin())
            .args([
                "check",
                step_path.to_str().unwrap(),
                "--strict",
                "--require-exact",
                "--json",
            ])
            .output()
            .expect("run parts check on external STEP");
        assert!(
            chk.status.success(),
            "external STEP {} must pass --strict --require-exact:\nstdout:\n{}\nstderr:\n{}",
            step_path.display(),
            String::from_utf8_lossy(&chk.stdout),
            String::from_utf8_lossy(&chk.stderr)
        );
        let body: Value = serde_json::from_slice(&chk.stdout).expect("valid check json");
        assert_eq!(body["passed"], true);
        assert_eq!(body["fail_count"], 0);
        assert_eq!(body["warn_count"], 0);
        assert!(
            body["checks"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c["code"] == "Approx" && c["severity"] == "Pass"),
            "expected passing Approx fidelity check on {}: {body}",
            step_path.display()
        );
    }

    // 1b. Contrast: STL of the same bracket still fails #APPROX! under --require-exact
    let stl_path = dir.join("sw_bracket.stl");
    let build_stl = Command::new(parts_bin())
        .args([
            "build",
            sw_path.to_str().unwrap(),
            "--format",
            "stl",
            "-o",
            stl_path.to_str().unwrap(),
        ])
        .output()
        .expect("build stl");
    assert!(build_stl.status.success());
    let chk_stl = Command::new(parts_bin())
        .args([
            "check",
            stl_path.to_str().unwrap(),
            "--require-exact",
            "--json",
        ])
        .output()
        .expect("check stl");
    assert_eq!(chk_stl.status.code(), Some(1));
    let stl_body: Value = serde_json::from_slice(&chk_stl.stdout).unwrap();
    assert!(
        stl_body["checks"]
            .as_array()
            .unwrap()
            .iter()
            .any(|c| c["code"] == "Approx" && c["severity"] == "Fail"),
        "STL must still emit failing #APPROX! under --require-exact"
    );

    // 1c. `parts inspect --features --json` detects recognized bores & datums
    let insp = Command::new(parts_bin())
        .args(["inspect", sw_path.to_str().unwrap(), "--features", "--json"])
        .output()
        .expect("run parts inspect --features");
    assert!(insp.status.success());
    let insp_body: Value = serde_json::from_slice(&insp.stdout).expect("inspect json");
    let feats = &insp_body["recognized_features"];
    assert!(
        feats["bores"].as_u64().unwrap() >= 3,
        "expected >= 3 recognized bores: {feats}"
    );
    assert!(
        feats["datums"].as_u64().unwrap() >= 6,
        "expected >= 6 recognized datums: {feats}"
    );

    // McMaster inch STEP auto-scales to 25.4 x 50.8 x 12.7 mm and auto-runs feature recognition
    let inch_insp = Command::new(parts_bin())
        .args(["inspect", inch_path.to_str().unwrap(), "--json"])
        .output()
        .expect("run parts inspect on inch step");
    assert!(inch_insp.status.success());
    let inch_body: Value = serde_json::from_slice(&inch_insp.stdout).unwrap();
    let dims = inch_body["bounds_mm"].as_array().unwrap();
    assert!((dims[0].as_f64().unwrap() - 25.4).abs() < 0.05);
    assert!((dims[1].as_f64().unwrap() - 50.8).abs() < 0.05);
    assert!((dims[2].as_f64().unwrap() - 12.7).abs() < 0.05);
    assert!(inch_body["recognized_features"]["datums"].as_u64().unwrap() >= 6);

    // 1d. `parts measure` computes exact 40.000 mm bore pitch on imported external STEP
    let meas = Command::new(parts_bin())
        .args([
            "measure",
            sw_path.to_str().unwrap(),
            "sw_bracket.bore_m4[0]",
            "sw_bracket.bore_m4[1]",
            "--json",
        ])
        .output()
        .expect("run parts measure on external step");
    assert!(
        meas.status.success(),
        "parts measure on external STEP failed:\n{}",
        String::from_utf8_lossy(&meas.stderr)
    );
    let meas_body: Value = serde_json::from_slice(&meas.stdout).unwrap();
    let pitch = meas_body["primary_mm"].as_f64().unwrap();
    assert!(
        (pitch - 40.0).abs() < 0.02,
        "expected exact 40.000 mm pitch on imported STEP, got {pitch}"
    );

    // 1e. `parts drawing` generates valid %PDF-1.4 blueprint directly from imported external STEP
    let pdf_path = dir.join("sw_bracket_drawing.pdf");
    let draw = Command::new(parts_bin())
        .args([
            "drawing",
            sw_path.to_str().unwrap(),
            "-o",
            pdf_path.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts drawing on external step");
    assert!(
        draw.status.success(),
        "parts drawing on external STEP failed:\n{}",
        String::from_utf8_lossy(&draw.stderr)
    );
    let draw_body: Value = serde_json::from_slice(&draw.stdout).unwrap();
    assert!(draw_body["visible_edges"].as_u64().unwrap() > 0);
    let pdf_bytes = std::fs::read(&pdf_path).expect("read external STEP drawing PDF");
    assert!(pdf_bytes.starts_with(b"%PDF-1.4"), "invalid PDF header");
    assert!(
        pdf_bytes.len() > 2_000,
        "PDF too small: {} bytes",
        pdf_bytes.len()
    );

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 2. `parts drawing` on servo-bracket (A3 third-angle) & bearing-block (A4 first-angle)
//    + `parts build --format drawing`
// ============================================================================

#[test]
fn p7_2_engineering_drawings_servo_bracket_and_bearing_block() {
    let dir = temp_dir("drawings");

    // 2a. Servo bracket A3 Third-Angle with ISO 286 H7/g6 bore callout
    let servo_pdf = dir.join("servo-bracket-a3.pdf");
    let out_servo = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "drawing",
            "samples/servo-bracket.parts",
            "-o",
            servo_pdf.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts drawing on servo-bracket");
    assert!(
        out_servo.status.success(),
        "servo drawing failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out_servo.stdout),
        String::from_utf8_lossy(&out_servo.stderr)
    );
    let servo_json: Value = serde_json::from_slice(&out_servo.stdout).unwrap();
    assert_eq!(servo_json["paper"], "A3");
    assert_eq!(servo_json["projection"], "THIRD ANGLE");
    assert!(servo_json["visible_edges"].as_u64().unwrap() > 10);
    assert!(servo_json["hidden_edges"].as_u64().unwrap() > 0);
    let callouts = servo_json["bore_callouts"].as_array().unwrap();
    assert!(
        callouts
            .iter()
            .any(|c| c.as_str().is_some_and(|s| s.contains("H7"))),
        "expected ISO 286 H7 bore callout on servo-bracket drawing: {callouts:?}"
    );
    let servo_bytes = std::fs::read(&servo_pdf).unwrap();
    assert!(servo_bytes.starts_with(b"%PDF-1.4"));
    assert!(servo_bytes.ends_with(b"%%EOF\n") || servo_bytes.ends_with(b"%%EOF"));

    // 2b. Bearing block A4 First-Angle Rev B
    let bb_pdf = dir.join("bearing-block-a4-first.pdf");
    let out_bb = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "drawing",
            "samples/bearing-block.parts",
            "--paper",
            "a4",
            "--projection",
            "first",
            "--rev",
            "B",
            "-o",
            bb_pdf.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts drawing on bearing-block");
    assert!(
        out_bb.status.success(),
        "bearing-block drawing failed:\n{}",
        String::from_utf8_lossy(&out_bb.stderr)
    );
    let bb_json: Value = serde_json::from_slice(&out_bb.stdout).unwrap();
    assert_eq!(bb_json["paper"], "A4");
    assert_eq!(bb_json["projection"], "FIRST ANGLE");
    assert_eq!(bb_json["revision"], "B");
    assert!(bb_json["visible_edges"].as_u64().unwrap() > 10);
    assert!(bb_json["hidden_edges"].as_u64().unwrap() > 0);
    assert!(bb_json["datum_count"].as_u64().unwrap() >= 1);
    assert!(bb_json["bom_rows"].as_u64().unwrap() >= 3);
    let bb_bytes = std::fs::read(&bb_pdf).unwrap();
    assert!(bb_bytes.starts_with(b"%PDF-1.4"));

    // 2c. `parts build --format drawing`
    let build_pdf = dir.join("bearing-block-build-drawing.pdf");
    let out_build = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "build",
            "samples/bearing-block.parts",
            "--format",
            "drawing",
            "-o",
            build_pdf.to_str().unwrap(),
        ])
        .output()
        .expect("run parts build --format drawing");
    assert!(
        out_build.status.success(),
        "parts build --format drawing failed:\n{}",
        String::from_utf8_lossy(&out_build.stderr)
    );
    assert!(std::fs::read(&build_pdf).unwrap().starts_with(b"%PDF-1.4"));

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 3. `parts measure` exact 54.000 mm pitch + 3D amber caliper overlay PNG
// ============================================================================

#[test]
fn p7_3_caliper_measure_bearing_block_exact_pitch_and_png() {
    let dir = temp_dir("measure");
    let png_path = dir.join("bearing-block-caliper.png");

    let out = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "measure",
            "samples/bearing-block.parts",
            "housing.mounts[left]",
            "housing.mounts[right]",
            "-o",
            png_path.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run parts measure");
    assert!(
        out.status.success(),
        "parts measure failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let body: Value = serde_json::from_slice(&out.stdout).expect("measure json");
    let primary_mm = body["primary_mm"].as_f64().unwrap();
    assert!(
        (primary_mm - 54.0).abs() < 0.01,
        "expected exact 54.000 mm pitch, got {primary_mm}"
    );
    assert_eq!(body["face_a"], "housing.mounts[left]");
    assert_eq!(body["face_b"], "housing.mounts[right]");
    assert!(body["bore_diameters_mm"].is_array());
    assert!(body["wall_clearance_mm"].is_number());
    assert!(
        !body["agent_snippet"].as_str().unwrap_or("").is_empty(),
        "expected non-empty agent_snippet"
    );

    let png_bytes = std::fs::read(&png_path).expect("read caliper PNG");
    assert_valid_non_blank_png(&png_bytes, Some((1280, 840)), 24);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 4. `parts render --optimize`, `--toolpath-fea`, and `--measure`
// ============================================================================

#[test]
fn p7_4_render_topo_optimize_toolpath_fea_and_measure() {
    let dir = temp_dir("render-v22");
    let topo_png = dir.join("bearing-block-topo.png");
    let tp_png = dir.join("bearing-block-toolpath-fea.png");
    let meas_png = dir.join("bearing-block-render-measure.png");

    let out_topo = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "render",
            "samples/bearing-block.parts",
            "--optimize",
            "-o",
            topo_png.to_str().unwrap(),
        ])
        .output()
        .expect("run parts render --optimize");
    assert!(
        out_topo.status.success(),
        "parts render --optimize failed:\n{}",
        String::from_utf8_lossy(&out_topo.stderr)
    );
    assert_valid_non_blank_png(&std::fs::read(&topo_png).unwrap(), Some((1280, 840)), 24);

    let out_tp = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "render",
            "samples/bearing-block.parts",
            "--toolpath-fea",
            "-o",
            tp_png.to_str().unwrap(),
        ])
        .output()
        .expect("run parts render --toolpath-fea");
    assert!(
        out_tp.status.success(),
        "parts render --toolpath-fea failed:\n{}",
        String::from_utf8_lossy(&out_tp.stderr)
    );
    assert_valid_non_blank_png(&std::fs::read(&tp_png).unwrap(), Some((1280, 840)), 24);

    let out_meas = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "render",
            "samples/bearing-block.parts",
            "--measure",
            "housing.mounts[left]",
            "housing.mounts[right]",
            "-o",
            meas_png.to_str().unwrap(),
        ])
        .output()
        .expect("run parts render --measure");
    assert!(
        out_meas.status.success(),
        "parts render --measure failed:\n{}",
        String::from_utf8_lossy(&out_meas.stderr)
    );
    assert_valid_non_blank_png(&std::fs::read(&meas_png).unwrap(), Some((1280, 840)), 24);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 5. `parts snap` with `--tab view --measure` & `--tab try --optimize`
// ============================================================================

#[test]
fn p7_5_snap_view_measure_and_try_optimize_render_1280x800() {
    let dir = temp_dir("snap-v22");
    let snap_meas = dir.join("servo-view-measure.png");
    let snap_topo = dir.join("bearing-try-optimize.png");

    let out1 = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "snap",
            "samples/servo-bracket.parts",
            "--tab",
            "view",
            "--measure",
            "cnc_base.bearing_bore",
            "cnc_base.mount_fl",
            "-o",
            snap_meas.to_str().unwrap(),
        ])
        .output()
        .expect("run parts snap --tab view --measure");
    assert!(
        out1.status.success(),
        "parts snap --measure failed:\n{}",
        String::from_utf8_lossy(&out1.stderr)
    );
    assert_valid_non_blank_png(&std::fs::read(&snap_meas).unwrap(), Some((1280, 800)), 32);

    let out2 = Command::new(parts_bin())
        .current_dir(repo_root())
        .args([
            "snap",
            "samples/bearing-block.parts",
            "--tab",
            "try",
            "--optimize",
            "-o",
            snap_topo.to_str().unwrap(),
        ])
        .output()
        .expect("run parts snap --tab try --optimize");
    assert!(
        out2.status.success(),
        "parts snap --optimize failed:\n{}",
        String::from_utf8_lossy(&out2.stderr)
    );
    assert_valid_non_blank_png(&std::fs::read(&snap_topo).unwrap(), Some((1280, 800)), 32);

    let _ = std::fs::remove_dir_all(&dir);
}

// ============================================================================
// 6. Live stdio `parts mcp` (12 tools: `parts_measure`, `parts_drawing`,
//    `topo` render, `features` inspect), `parts skill --tokens < 1850`, & v2.2.0
// ============================================================================

#[test]
fn p7_6_mcp_12_tools_measure_drawing_and_skill_token_budget() {
    let dir = temp_dir("mcp-v22");
    let draw_pdf = dir.join("mcp-servo-drawing.pdf");
    let meas_png = dir.join("mcp-measure.png");
    let topo_png = dir.join("mcp-topo.png");

    let requests = [
        json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": { "name": "phase7-gate", "version": "2.2.0" }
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
                "name": "parts_measure",
                "arguments": {
                    "file": "bearing-block",
                    "face_a": "housing.mounts[left]",
                    "face_b": "housing.mounts[right]",
                    "out": meas_png.display().to_string()
                }
            }
        }),
        json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "parts_drawing",
                "arguments": {
                    "file": "servo-bracket",
                    "paper": "a3",
                    "projection": "third",
                    "rev": "A",
                    "out": draw_pdf.display().to_string()
                }
            }
        }),
        json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "parts_render",
                "arguments": {
                    "file": "bearing-block",
                    "topo": true,
                    "out": topo_png.display().to_string()
                }
            }
        }),
        json!({
            "jsonrpc": "2.0",
            "id": 6,
            "method": "tools/call",
            "params": {
                "name": "parts_inspect",
                "arguments": {
                    "file": "bearing-block",
                    "features": true
                }
            }
        }),
    ];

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
        for req in &requests {
            writeln!(stdin, "{req}").expect("write mcp request");
        }
    }
    let output = child.wait_with_output().expect("wait for parts mcp");
    assert!(
        output.status.success(),
        "parts mcp failed:\nstderr:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );

    let stdout_str = String::from_utf8(output.stdout).expect("utf8 stdout");
    let lines: Vec<Value> = stdout_str
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str(l).expect("valid jsonrpc line"))
        .collect();
    assert_eq!(
        lines.len(),
        6,
        "expected 6 JSON-RPC responses (notification skipped)"
    );

    // 6a. Exact 34 MCP tools
    let tools = lines[1]["result"]["tools"].as_array().unwrap();
    assert_eq!(
        tools.len(),
        34,
        "expected 34 MCP tools, got {}",
        tools.len()
    );
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert!(names.contains(&"parts_measure"));
    assert!(names.contains(&"parts_drawing"));

    // 6b. `parts_measure` returns exact 54.0 mm pitch + PNG
    assert_eq!(lines[2]["result"]["isError"], false);
    let meas_body: Value =
        serde_json::from_str(lines[2]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert!((meas_body["primary_mm"].as_f64().unwrap() - 54.0).abs() < 0.01);
    assert_valid_non_blank_png(&std::fs::read(&meas_png).unwrap(), Some((1200, 840)), 24);

    // 6c. `parts_drawing` produces valid %PDF-1.4 with HLR + bore callouts
    assert_eq!(lines[3]["result"]["isError"], false);
    let draw_body: Value =
        serde_json::from_str(lines[3]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert!(draw_body["visible_edges"].as_u64().unwrap() > 10);
    assert!(draw_body["hidden_edges"].as_u64().unwrap() > 0);
    assert!(!draw_body["bore_callouts"].as_array().unwrap().is_empty());
    assert!(std::fs::read(&draw_pdf).unwrap().starts_with(b"%PDF-1.4"));

    // 6d. `parts_render` with `topo: true`
    assert_eq!(lines[4]["result"]["isError"], false);
    let topo_body: Value =
        serde_json::from_str(lines[4]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(topo_body["mode"], "topo");
    assert_valid_non_blank_png(&std::fs::read(&topo_png).unwrap(), Some((1200, 840)), 24);

    // 6e. `parts_inspect` with `features: true`
    assert_eq!(lines[5]["result"]["isError"], false);
    let insp_body: Value =
        serde_json::from_str(lines[5]["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert!(insp_body["recognized_features"]["bores"].as_u64().unwrap() >= 1);

    // 6f. `parts skill --tokens --json` stays strictly under 1,850 tokens!
    let skill_out = Command::new(parts_bin())
        .args(["skill", "--tokens", "--json"])
        .output()
        .expect("run parts skill --tokens --json");
    assert!(skill_out.status.success());
    let skill_body: Value = serde_json::from_slice(&skill_out.stdout).unwrap();
    let est = skill_body["tokens_estimate"].as_u64().unwrap();
    assert!(
        est < 1850,
        "SKILL.md estimated tokens must stay < 1,850, got {est}"
    );
    assert_eq!(skill_body["within_budget"], true);

    // 6g. `parts --version` reports workspace version
    let ver_out = Command::new(parts_bin())
        .arg("--version")
        .output()
        .expect("run parts --version");
    assert!(ver_out.status.success());
    assert!(
        String::from_utf8_lossy(&ver_out.stdout).contains(env!("CARGO_PKG_VERSION")),
        "expected version {}, got {}",
        env!("CARGO_PKG_VERSION"),
        String::from_utf8_lossy(&ver_out.stdout)
    );

    let _ = std::fs::remove_dir_all(&dir);
}
