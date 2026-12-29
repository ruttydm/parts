#![forbid(unsafe_code)]
//! Phase 10 integration gate. Exercise the installed contract over process boundaries.
use parts_cli::{state::AppState, theme::ThemePreset};
use serde_json::{Value, json};
use std::{
    collections::HashSet,
    fs,
    io::{Cursor, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

const POD: &str = "quad-drone-pod";
const CONFIG: &str = "samples/quad-drone-pod/factory.toml";
const BLOCK: &str = "bearing-block";

fn parts() -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_parts"));
    cmd.current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))
        .env_remove("PARTS_JSON");
    cmd
}
fn run(args: &[&str], exit: i32) -> Value {
    let p = parts().args(args).arg("--json").output().unwrap();
    assert_eq!(
        p.status.code(),
        Some(exit),
        "{args:?} {} {}",
        String::from_utf8_lossy(&p.stderr),
        String::from_utf8_lossy(&p.stdout[..p.stdout.len().min(500)])
    );
    serde_json::from_slice(&p.stdout).unwrap()
}

struct Temp(PathBuf);
impl Temp {
    fn new(tag: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("parts_phase10_{}_{}", std::process::id(), tag));
        fs::create_dir(&dir).unwrap();
        Self(dir)
    }
    fn path(&self, name: &str) -> String {
        self.0.join(name).to_str().unwrap().into()
    }
    fn read(&self, name: &str) -> String {
        fs::read_to_string(self.path(name)).unwrap()
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn tooling_mold_rtcp_and_turning_cycles() {
    let d = Temp::new("tools");
    let r = run(
        &[
            "mold",
            POD,
            "--polymer",
            "pa66",
            "--steel",
            "p20",
            "--min-draft",
            "1.5",
            "--out-dir",
            &d.path("tool"),
        ],
        0,
    );
    assert_eq!(r["fill"]["fill_fraction"], 1.);
    assert!(r["cooling"]["cooling_time_s"].as_f64().unwrap() > 0.);
    for body in ["core", "cavity"] {
        assert!(
            d.read(&format!("tool/{body}.step"))
                .contains("ISO-10303-21")
        );
        assert!(
            fs::metadata(d.path(&format!("tool/{body}.stl")))
                .unwrap()
                .len()
                > 84
        );
    }
    let report: Value = serde_json::from_str(&d.read("tool/report.json")).unwrap();
    assert_eq!(r["audit"], report["audit"]);
    assert!(
        run(&["mold", "cable-clip"], 1)["diagnostics"]
            .to_string()
            .contains("#DRAFT!")
    );
    let mill = run(
        &[
            "cam5x",
            "servo-bracket",
            "--mode",
            "swarf",
            "--machine",
            "ac",
            "--out",
            &d.path("mill.nc"),
        ],
        1,
    );
    assert!(
        mill["collisions"][0]["diagnostic"]
            .as_str()
            .unwrap()
            .contains("#COLLISION!")
    );
    assert!(d.read("mill.nc").contains("G43.4"));
    // The sample assemblies are not axisymmetric. Use a grooved, stepped shaft
    // with an actual 10 mm front land, rather than turning a bounding cylinder.
    let shaft = d.path("shaft.parts");
    fs::write(&shaft,r#"parts 4
name = "Spindle"
part shaft {
 material = "6061-T6"
 solid = revolve([(0 mm,0 mm),(11 mm,0 mm),(11 mm,9 mm),(10 mm,10 mm),(10 mm,17 mm),(4 mm,17 mm),(4 mm,20 mm),(5 mm,20 mm),(5 mm,40 mm),(0 mm,40 mm)],360 deg)
}
"#).unwrap();
    let turn = run(
        &[
            "lathe",
            &shaft,
            "--thread",
            "M10x1.5",
            "--post",
            "fanuc",
            "--out",
            &d.path("turn.nc"),
        ],
        0,
    );
    assert!(turn["cycle_time_s"].as_f64().unwrap() > 0.);
    let program = d.read("turn.nc");
    for cycle in ["G71 ", "G70 ", "G75 ", "G76 "] {
        assert!(program.contains(cycle), "{cycle}")
    }
}

#[test]
fn scan_caliper_and_junit_matrix() {
    let d = Temp::new("lab");
    let r = run(
        &[
            "scan-diff",
            BLOCK,
            "--synthetic",
            "--tol",
            "0.1",
            "--cal-out",
            &d.path("lock.toml"),
        ],
        0,
    );
    assert!(r["rms_mm"].as_f64().unwrap() < 0.1);
    assert!(r["gdt"]["planes"][0]["flatness_mm"].is_number());
    for name in ["true_position_mm", "cylindricity_mm", "perpendicularity_mm"] {
        assert!(
            r["gdt"]["cylinders"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c[name].is_number())
        );
    }
    assert!(d.read("lock.toml").contains("bore_undersize_mm"));
    let file = d.path("readings.csv");
    fs::write(
        &file,
        "Feature,Unit,Measurement\nbore_d,mm,22.21\npitch,mm,54.0\n",
    )
    .unwrap();
    let r = run(&["lab", BLOCK, "--caliper", &file], 0);
    assert_eq!(r["readings"].as_array().unwrap().len(), 2);
    assert_eq!(
        run(&["lab", BLOCK, "--caliper", "pitch 50 mm"], 1)["diagnostics"][0]["code"],
        "#METROLOGY!"
    );
    let suite = d.path("matrix.parttest");
    fs::write(
        d.path("bearing-block.parts"),
        include_str!("../../../samples/bearing-block.parts"),
    )
    .unwrap();
    for (mass, exit) in [(180., 0), (1., 1)] {
        fs::write(&suite,format!("suite \"Lab\"\ntarget \"bearing-block.parts\"\nmatrix temp_c = [20, 40]\nsweep param pitch = [52 mm, 54 mm]\nassert max_mass_g <= {mass}\n")).unwrap();
        let r = run(&["test", &suite, "--junit", &d.path("out.xml")], exit);
        assert_eq!(r["failed"], exit * 4);
        let xml = d.read("out.xml");
        assert_eq!(xml.matches("<testcase ").count(), 4);
        assert_eq!(xml.contains("<failure"), exit == 1);
    }
    assert_eq!(run(&["scan-diff", BLOCK], 2)["error_code"], "#USAGE!");
}

#[test]
fn electrical_and_motion_exports() {
    let d = Temp::new("motion");
    let r = run(
        &[
            "circuit",
            POD,
            "--battery",
            "6S",
            "--capacity-mah",
            "2200",
            "--current-a",
            "15",
        ],
        0,
    );
    assert!((r["bus_v"].as_f64().unwrap() - 21.61).abs() < 0.05);
    assert!(
        r["peak"]["branches"]["batt_bus"]["heat_w"]
            .as_f64()
            .unwrap()
            > 0.
    );
    assert!(r["nominal_minutes"].as_f64().unwrap() > r["peak_minutes"].as_f64().unwrap());
    assert!(
        run(&["circuit", "rover-actuator", "--current-a", "40"], 1)["diagnostics"]
            .to_string()
            .contains("#AMPACITY!")
    );
    let r = run(
        &[
            "sim",
            POD,
            "--duration",
            "0.05",
            "--export-mjcf",
            &d.path("r.xml"),
            "--export-usd",
            &d.path("r.usda"),
            "--export-sdf",
            &d.path("r.sdf"),
        ],
        0,
    );
    assert_eq!(r["steps"], 50);
    assert_eq!(r["assumptions"]["rotary_test_fixture"], false);
    assert!(r["min_tip_margin_m"].is_number());
    assert!(r["fatigue"][0]["damage_fraction"].is_number());
    assert!(d.read("r.xml").contains("<mujoco"));
    assert!(d.read("r.usda").starts_with("#usda 1.0"));
    assert!(d.read("r.sdf").contains("<sdf"));
}

#[test]
fn coupled_physics_and_shared_render_modes() {
    let d = Temp::new("physics");
    let aero = run(
        &["aero", "actuator-pod", "--rpm", "8000", "--cruise-ms", "12"],
        0,
    );
    for field in [
        "cl",
        "cd",
        "thrust_n",
        "shaft_torque_nm",
        "hover_efficiency_g_per_w",
        "tip_deflection_mm",
        "flutter_margin",
        "peak_spl_dba_1m",
    ] {
        assert!(aero[field].is_number(), "{field}");
    }
    let optics = run(&["optics", POD, "--fov", "70"], 0);
    assert_eq!(optics["occluded_percent"], 0.);
    assert!(
        run(&["rf", POD, "--freq-ghz", "2.4"], 0)["sky_view_percent"]
            .as_f64()
            .unwrap()
            > 90.
    );
    assert_eq!(run(&["rf", BLOCK], 1)["diagnostic"], "#RF_BLOCKED!");
    for cmd in ["render", "snap"] {
        let mut frames = HashSet::new();
        for flag in ["--metrology-sim", "--mold-fill", "--optics-rf"] {
            let path = d.path("overlay.png");
            let status = parts()
                .args([
                    cmd,
                    "cable-clip",
                    flag,
                    "--width",
                    "640",
                    "--height",
                    "480",
                    "-o",
                    &path,
                ])
                .status()
                .unwrap();
            assert!(status.success());
            let mut reader = png::Decoder::new(Cursor::new(fs::read(path).unwrap()))
                .read_info()
                .unwrap();
            let mut frame = vec![0; reader.output_buffer_size().unwrap()];
            let info = reader.next_frame(&mut frame).unwrap();
            assert!(info.width >= 640 && info.height >= 480);
            assert!(
                frame
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .step_by(101)
                    .collect::<HashSet<_>>()
                    .len()
                    > 32
            );
            assert!(frames.insert(frame), "identical {cmd} overlays");
        }
    }
}

#[test]
fn cost_curve_manifest_manual_and_spatial_pr() {
    let d = Temp::new("factory");
    let r = run(
        &[
            "factory",
            POD,
            "--qty",
            "1,100,1000",
            "--config",
            CONFIG,
            "--manual",
            &d.path("manual.html"),
            "--manifest",
            &d.path("rates.toml"),
        ],
        0,
    );
    assert_eq!(r["batch_curve"][1]["qty"], 100);
    assert!(r["batch_curve"][1]["unit_cost_eur"].as_f64().unwrap() < 180.);
    assert!(r["break_even_crossings"][0]["qty"].is_number());
    assert!(r["top_levers"][0]["action"].is_string());
    assert_eq!(
        parts_lang::parse_factory_toml(&d.read("rates.toml"))
            .unwrap()
            .quantities,
        [1, 100, 1000]
    );
    assert!(d.read("manual.html").contains("<script>"));
    let head = d.path("head.parts");
    fs::write(
        &head,
        include_str!("../../../samples/bearing-block.parts").replace("54.0 mm", "58.0 mm"),
    )
    .unwrap();
    let r = run(
        &[
            "pr-pack",
            &head,
            "--base",
            BLOCK,
            "-o",
            &d.path("review.html"),
        ],
        0,
    );
    assert_eq!(r["param_deltas"], 1);
    let html = d.read("review.html");
    assert_eq!(r["html_bytes"], html.len());
    for marker in [
        "<canvas",
        "id=\"review-data\"",
        "canvas.onpointermove",
        "pitch",
    ] {
        assert!(html.contains(marker))
    }
    assert!(!html.contains("<script src=") && !html.contains("https://"));
}

#[test]
fn catalog_and_stdio_roundtrip() {
    let d = Temp::new("mcp");
    let schema = run(&["schema"], 0);
    assert_eq!(schema["version"], env!("CARGO_PKG_VERSION"));
    assert_eq!(schema["diagnostics"].as_array().unwrap().len(), 22);
    let commands = schema["commands"].as_array().unwrap();
    for name in [
        "mold",
        "cam5x",
        "lathe",
        "scan-diff",
        "lab",
        "test",
        "circuit",
        "sim",
        "aero",
        "optics",
        "rf",
        "factory",
        "pr-pack",
    ] {
        assert!(commands.iter().any(|c| c["name"] == name), "{name}");
    }
    let mut child = parts()
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    writeln!(
        stdin,
        "{}",
        json!({"jsonrpc":"2.0","id":0,"method":"tools/list"})
    )
    .unwrap();
    let calls = [
        ("parts_mold", json!({"file":"cable-clip"}), "audit"),
        (
            "parts_scan_diff",
            json!({"file":BLOCK,"synthetic":true,"tol":0.1}),
            "rms_mm",
        ),
        ("parts_circuit", json!({"file":POD,"current_a":15}), "bus_v"),
        (
            "parts_sim",
            json!({"file":"geared-latch","duration":0.02}),
            "final_state",
        ),
        (
            "parts_factory",
            json!({"file":BLOCK,"qty":[1,10]}),
            "batch_curve",
        ),
        (
            "parts_pr_pack",
            json!({"file":BLOCK,"base":BLOCK,"out":d.path("pr.html")}),
            "html_bytes",
        ),
    ];
    for (i, (name, args, _)) in calls.iter().enumerate() {
        writeln!(stdin,"{}",json!({"jsonrpc":"2.0","id":i+1,"method":"tools/call","params":{"name":name,"arguments":args}})).unwrap();
    }
    drop(stdin);
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    let replies: Vec<Value> = serde_json::Deserializer::from_slice(&out.stdout)
        .into_iter()
        .map(Result::unwrap)
        .collect();
    let tools = replies[0]["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 24);
    assert_eq!(replies.len(), calls.len() + 1);
    for (i, (name, _, field)) in calls.iter().enumerate() {
        assert!(tools.iter().any(|t| t["name"] == *name));
        let result = &replies[i + 1]["result"];
        assert_eq!(result["isError"], false, "{name} {result}");
        let data: Value =
            serde_json::from_str(result["content"][0]["text"].as_str().unwrap()).unwrap();
        assert!(!data[field].is_null(), "{name}");
        assert_eq!(data["exit_code"], i32::from(i == 0));
    }
    assert!(d.read("pr.html").contains("review-data"));
}

#[test]
fn studio_fields_and_lazy_reports_follow_geometry() {
    let mut state = AppState::from_target(Some(POD), ThemePreset::Graphite).unwrap();
    assert_eq!(
        state.doc.source_path.as_ref().unwrap().file_name().unwrap(),
        "quad-drone-pod.parts"
    );
    assert!(std::ptr::eq(
        state.v4_circuit_report().unwrap(),
        state.v4_circuit_report().unwrap()
    ));
    assert!(std::ptr::eq(
        state.v4_factory_report().unwrap(),
        state.v4_factory_report().unwrap()
    ));
    state.run_v4_optics_rf_preview();
    {
        let v = state.viewport.lock().unwrap();
        assert!(!v.rays.is_empty() && v.clearance_cone.is_some());
    }
    state.switch_model(1);
    assert!(state.v4_circuit_report().is_none());
    state.run_v4_mold_preview();
    assert!(state.v4_mold_report.is_some());
    state.run_v4_metrology_preview();
    assert!(state.v4_scan_report.is_some());
    let vp = state.viewport.lock().unwrap();
    let field = vp.stress_values.as_ref().unwrap();
    assert_eq!(field.len(), state.mesh.vertices.len());
    assert!(field.iter().any(|v| *v != 0.5));
}
