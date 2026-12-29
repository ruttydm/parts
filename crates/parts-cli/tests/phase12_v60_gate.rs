#![forbid(unsafe_code)]

//! M12 release gate. Use the same binary and sidecars as an external agent.
use parts_cli::{state::AppState, theme::ThemePreset};
use parts_sim::{compressible, em_fdtd, mpm_sph, multiphase, surrogate};
use parts_view::RenderMode;
use serde_json::{Value, json};
use std::{
    collections::HashSet,
    fs,
    io::{Cursor, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

const EV: &str = "ev-battery-module";
const NOZZLE: &str = "aerospike-thruster";
const POD: &str = "quad-drone-pod";
const BLOCK: &str = "bearing-block";
const VERBS: [&str; 8] = [
    "em",
    "mpm",
    "multiphase",
    "battery",
    "iga",
    "compressible",
    "durability",
    "train-surrogate",
];

fn parts() -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_parts"));
    cmd.current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))
        .env_remove("PARTS_JSON");
    cmd
}
fn run(args: &[&str], expected: i32) -> Value {
    let out = parts().args(args).arg("--json").output().unwrap();
    assert_eq!(out.status.code(), Some(expected), "{args:?} {out:?}");
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    if args[0] != "schema" {
        assert_eq!(v["ok"], expected == 0, "{v}");
        if expected != 2 {
            assert_eq!(v["exit_code"], expected);
            assert_eq!(v["file"], args[1]);
            assert!(v["diagnostics"].is_array());
        } else {
            assert!(v["error_code"].is_string());
        }
    }
    v
}

struct Temp(PathBuf);
impl Temp {
    fn new(name: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("parts_v60_{}_{}", std::process::id(), name));
        fs::create_dir(&dir).unwrap();
        Self(dir)
    }
    fn path(&self, name: &str) -> String {
        self.0.join(name).to_str().unwrap().into()
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn frontier_reports_and_exit_codes() {
    let em = run(
        &["em", POD, "--freq-ghz", "2.45", "--seam-mm", "0.25", "--qi"],
        1,
    );
    assert_eq!(em["radiation"]["frequency_hz"], 2.45e9);
    assert_eq!(em["spec"]["seam"]["width_m"], 0.00025);
    assert!(em["qi"]["coupling"].as_f64().unwrap() > 0.);
    assert!(em["diagnostics"].to_string().contains("#EMI_LEAK!"));
    let impact = run(&["mpm", POD, "--drop-m", "1.8", "--slosh"], 0);
    assert!(impact["particles"].as_u64().unwrap() > 0);
    assert!(impact["slosh"]["wall_impulse_ns"].as_f64().unwrap() > 0.);
    let seal = run(&["multiphase", EV, "--ip68", "--depth-m", "3"], 0);
    assert_eq!(seal["seal"]["water_pa"], 29430.);
    assert_eq!(seal["seal"]["nominal_squeeze"], 0.25);
    assert_eq!(seal["spec"]["plate"]["heat_w"], 35.);
    let battery = run(&["battery", EV], 0);
    assert_eq!(battery["spec"]["firewall"]["grid"], json!([4, 2, 1]));
    assert_eq!(battery["propagation"]["cells"].as_array().unwrap().len(), 8);
    assert_eq!(battery["propagation"]["contained"], true);
    let abuse = run(
        &[
            "battery",
            EV,
            "--chemistry",
            "lipo",
            "--barrier-mm",
            "1",
            "--cycles",
            "2000",
        ],
        1,
    );
    assert!(abuse["diagnostics"].to_string().contains("#RUNAWAY!"));
    assert_eq!(abuse["spec"]["swelling"]["cycles"], 2000);
    let stress = run(&["iga", BLOCK, "--load-n", "120"], 0);
    assert!(stress["peak_von_mises_mpa"].as_f64().unwrap() > 0.);
    assert!(stress["face_path"].is_string());
    let flow = run(
        &[
            "compressible",
            NOZZLE,
            "--chamber-bar",
            "10",
            "--area-ratio",
            "2",
        ],
        1,
    );
    assert!(flow["exit_mach"].as_f64().unwrap() > 2.);
    assert!(flow["diagnostics"].to_string().contains("#CHOKED!"));
    let duct = run(
        &[
            "compressible",
            NOZZLE,
            "--mach",
            "0.35",
            "--chamber-bar",
            "20",
        ],
        1,
    );
    assert!(duct["spec"]["Planar"]["inlet"].is_object());
    assert!(duct["peak_mach"].as_f64().unwrap() > 0.);
    let life = run(
        &[
            "durability",
            BLOCK,
            "--years",
            "6",
            "--cycles",
            "200000",
            "--rh-pct",
            "75",
        ],
        0,
    );
    assert_eq!(life["moisture_years"], 10);
    assert_eq!(life["spec"]["moisture"]["rh_percent"], 75.);
    assert_eq!(life["spec"]["paris"]["target_cycles"], 200000.);
}

#[test]
fn declaration_defaults_and_independent_overrides() {
    let dir = Temp::new("declarations");
    let file = dir.path("coupon.parts");
    let src = include_str!("../../../samples/bearing-block.parts");
    fs::write(
        &file,
        format!(
            r#"{src}
mpm {{ drop_height: 1.8 m, material: "tpu_95a" }}
durability {{ years: 7, rh_pct: 85, cycles: 500000, layup: "[0/45/-45/90]s" }}
"#
        ),
    )
    .unwrap();
    let impact = run(&["mpm", &file], 0);
    assert_eq!(impact["drop_m"], 1.8);
    assert_eq!(impact["material"], "tpu_95a");
    let life = run(&["durability", &file, "--rh-pct", "75"], 0);
    assert_eq!(life["years"], 7.);
    assert_eq!(life["spec"]["paris"]["target_cycles"], 500000.);
    assert_eq!(life["spec"]["moisture"]["rh_percent"], 75.);
    assert_eq!(
        life["spec"]["laminate"]["plies"].as_array().unwrap().len(),
        8
    );
}

#[test]
fn reject_invalid_options_and_honor_environment() {
    for args in [
        &["multiphase", EV, "--ip67", "--ip68"],
        &["em", POD, "--freq-ghz", "NaN"],
        &["battery", EV, "--chemistry", "invalid"],
        &["durability", BLOCK, "--rh-pct", "101"],
        &["train-surrogate", BLOCK, "--samples", "0"],
    ] {
        run(args, 2);
    }
    let out = parts()
        .env("PARTS_JSON", "1")
        .args(["multiphase", EV, "--ip67", "--heat-w=20"])
        .output()
        .unwrap();
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert!(out.status.success());
    assert_eq!(v["spec"]["plate"]["heat_w"], 20.);
    assert_eq!(v["seal"]["water_pa"], 9810.);
}

#[test]
fn checksummed_surrogate_and_studio_drag() {
    let dir = Temp::new("train");
    let file = dir.path("bearing-block.parts");
    let src = include_str!("../../../samples/bearing-block.parts");
    fs::write(
        &file,
        format!("{src}\nsurrogate {{ samples: 12, max_ood_radius: 0.95 }}\n"),
    )
    .unwrap();
    let report = run(&["train-surrogate", &file], 0);
    assert_eq!(report["samples"], 12);
    assert_eq!(report["out"], dir.path("bearing-block.surrogate.bin"));
    assert!(
        report["validation_l2"]["field"]
            .as_f64()
            .unwrap()
            .is_finite()
    );
    assert!(report["median_latency_us"].as_u64().unwrap() < 1000);
    eprintln!("CLI prediction median {} µs", report["median_latency_us"]);
    let path = Path::new(report["out"].as_str().unwrap());
    let mut bytes = fs::read(path).unwrap();
    let mut state = AppState::from_target(Some(&file), ThemePreset::Graphite).unwrap();
    state.load_v6_surrogate(path).unwrap();
    let mut times: [u128; 31] = std::array::from_fn(|i| {
        let start = std::time::Instant::now();
        state.set_param("pitch", 55. + (i % 2) as f32);
        start.elapsed().as_micros()
    });
    times.sort_unstable();
    eprintln!("Median Studio drag {} µs", times[15]);
    assert!(times[15] < 1000);
    assert!(state.v6_drag_pending());
    let pred = state.v6_surrogate_pred.as_ref().unwrap();
    assert!(pred.latency_us < 1000);
    state.set_param("pitch", 72.);
    let ood = state.v6_surrogate_pred.as_ref().unwrap();
    assert_eq!(ood.diagnostic, Some("#SURROGATE_OOD!"));
    assert!(ood.requires_exact_verify && ood.globals.is_none());
    state.set_render_mode(RenderMode::Shaded);
    assert!(!state.v6_drag_pending());
    state.switch_model(9);
    assert!(state.v6_surrogate.is_none() && state.v6_surrogate_pred.is_none());
    bytes[12] ^= 1;
    assert!(surrogate::TrainedSurrogate::from_bytes(&bytes).is_err());
}

#[test]
fn schema_and_mcp_roundtrip() {
    let schema = run(&["schema"], 0);
    assert_eq!(schema["version"], env!("CARGO_PKG_VERSION"));
    assert!(
        schema["groups"]
            .as_array()
            .unwrap()
            .iter()
            .any(|g| g == "Frontier physics")
    );
    let codes: HashSet<_> = schema["diagnostics"]
        .as_array()
        .unwrap()
        .iter()
        .map(|d| d["code"].as_str().unwrap())
        .collect();
    assert_eq!(codes.len(), 34);
    for code in [
        "#EMI_LEAK!",
        "#VSWR!",
        "#SHATTER!",
        "#IP_LEAK!",
        "#RUNAWAY!",
        "#SWELL!",
        "#CHOKED!",
        "#SHOCK!",
        "#FATIGUE_LIFE!",
        "#DELAM!",
        "#MOISTURE!",
        "#SURROGATE_OOD!",
    ] {
        assert!(codes.contains(code), "{code}");
    }
    let dir = Temp::new("mcp");
    let path = dir.path("preview.bin");
    let mut child = parts()
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    for req in [
        json!({"jsonrpc":"2.0","id":1,"method":"tools/list"}),
        json!({"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"parts_battery","arguments":{"file":EV,"cycles":500,"barrier_mm":3.5}}}),
        json!({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"parts_train_surrogate","arguments":{"file":BLOCK,"out":path,"samples":12}}}),
    ] {
        writeln!(stdin, "{req}").unwrap();
    }
    drop(stdin);
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    let replies: Vec<Value> = serde_json::Deserializer::from_slice(&out.stdout)
        .into_iter()
        .map(Result::unwrap)
        .collect();
    assert_eq!(replies.len(), 3);
    let tools = replies[0]["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 32);
    for verb in VERBS {
        assert!(
            schema["commands"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c["name"] == verb)
        );
        let tool = format!("parts_{}", verb.replace('-', "_"));
        assert!(tools.iter().any(|t| t["name"] == tool), "{tool}");
    }
    let body = |i: usize| -> Value {
        let result = &replies[i]["result"];
        assert_eq!(result["isError"], false, "{result}");
        serde_json::from_str(result["content"][0]["text"].as_str().unwrap()).unwrap()
    };
    assert_eq!(body(1)["spec"]["swelling"]["cycles"], 500);
    assert_eq!(body(1)["spec"]["firewall"]["thickness_mm"], 3.5);
    assert_eq!(body(2)["out"], path);
    let model = surrogate::TrainedSurrogate::from_bytes(&fs::read(path).unwrap()).unwrap();
    assert_eq!(model.train.designs, 12);
}

#[test]
fn validate_all_frontier_compute_pipelines() {
    let kernels: [(&str, &[&str]); 5] = [
        (em_fdtd::MAXWELL_FDTD_WGSL, &["update_h", "update_e"]),
        (mpm_sph::MLS_MPM_WGSL, &["p2g", "grid_op", "g2p"]),
        (
            mpm_sph::DFSPH_SLOSH_WGSL,
            &[
                "density_pressure",
                "force_integrate",
                "projection_coeff",
                "projection_apply",
                "advect",
            ],
        ),
        (
            multiphase::MULTIPHASE_VOF_WGSL,
            &["shan_chen_step", "vof_csf_step"],
        ),
        (
            compressible::COMPRESSIBLE_DG_WGSL,
            &["compute_hllc_fluxes", "rk_update_state"],
        ),
    ];
    for (source, entries) in kernels {
        let gpu = parts_view::validate_compute_wgsl_on_gpu(source, entries).unwrap();
        assert_eq!(gpu, !rune::gpu_adapters().is_empty());
        eprintln!("{entries:?} GPU pipeline created = {gpu}");
    }
}

#[test]
fn studio_sample_and_lazy_overlays() {
    let mut state = AppState::new_with_sample(9, ThemePreset::Graphite);
    assert_eq!(state.active_sample, 9);
    assert_eq!(state.display_filename(), "ev-battery-module.parts");
    assert!(state.v6_battery_report.is_none());
    for mode in [
        RenderMode::BatteryThermal,
        RenderMode::MultiphaseSeal,
        RenderMode::MpmDamage,
        RenderMode::EmField,
        RenderMode::CompressibleMach,
        RenderMode::DurabilityRisk,
    ] {
        state.run_v6_overlay(mode);
        assert_eq!(state.render_mode(), mode);
        let vp = state.viewport.lock().unwrap();
        let data = vp
            .stress_values
            .as_ref()
            .unwrap_or_else(|| panic!("{mode:?} {:?}", state.status_toast));
        assert_eq!(data.len(), state.mesh.vertices.len());
        assert!(data.iter().all(|v| v.is_finite()));
    }
    assert!(state.v6_battery_report.is_some() && state.v6_em_report.is_some());
    state.set_render_mode(RenderMode::Shaded);
    state.switch_model(8);
    assert_eq!(state.active_sample, 8);
    assert!(state.v6_battery_report.is_none() && state.v6_em_report.is_none());
}

#[test]
fn headless_frontier_pngs() {
    let dir = Temp::new("png");
    for (file, flag) in [(EV, "--battery-thermal"), (NOZZLE, "--mach")] {
        for command in ["snap", "render"] {
            let path = dir.path(&format!("{file}-{command}.png"));
            let out = parts()
                .args([
                    command, file, flag, "--width", "800", "--height", "600", "-o", &path,
                ])
                .output()
                .unwrap();
            assert!(out.status.success(), "{out:?}");
            let mut reader = png::Decoder::new(Cursor::new(fs::read(path).unwrap()))
                .read_info()
                .unwrap();
            let mut frame = vec![0; reader.output_buffer_size().unwrap()];
            let info = reader.next_frame(&mut frame).unwrap();
            assert_eq!((info.width, info.height), (800, 600));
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
        }
    }
}
