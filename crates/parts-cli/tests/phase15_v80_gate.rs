#![forbid(unsafe_code)]
//! Exercise the real CLI, stdio MCP transport and both shared render paths.
use parts_cli::{state::AppState, theme::ThemePreset};
use parts_view::RenderMode;
use serde_json::{Value, json};
use std::{
    collections::HashSet,
    fs,
    io::{Cursor, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

const FAN: &str = "samples/frontiers/vtol-fan-pod.parts";
const SAT: &str = "samples/frontiers/cubesat-3u.parts";
const TORUS: &str = "samples/frontiers/tokamak-sector.parts";
const ION: &str = "samples/frontiers/ion-thruster.parts";
const VERBS: [&str; 9] = [
    "buckle",
    "dem",
    "tribology",
    "vibe",
    "rad",
    "mag",
    "wave-optics",
    "plasma",
    "frontiers-verify",
];
const OVERLAYS: [(&str, &str, RenderMode); 4] = [
    ("buckle", FAN, RenderMode::BuckleWhirl),
    ("tribology", "bearing-block", RenderMode::TribologyContact),
    ("radiation", SAT, RenderMode::OrbitalRadiation),
    ("magneto", TORUS, RenderMode::MagneticPlasma),
];

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}
fn parts() -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_parts"));
    c.current_dir(root()).env_remove("PARTS_JSON");
    c
}

struct Temp(PathBuf);
impl Temp {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("parts_v80_{}_{name}", std::process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run(args: &[&str]) -> Value {
    let out = parts().args(args).arg("--json").output().unwrap();
    let v: Value =
        serde_json::from_slice(&out.stdout).unwrap_or_else(|_| panic!("{args:?}: {out:?}"));
    if VERBS.contains(&args[0]) || args[0] == "rotor" {
        let pass = v["diagnostics"]
            .as_array()
            .unwrap_or_else(|| panic!("{args:?}: {v}"))
            .is_empty();
        assert_eq!(v["ok"], pass);
        assert_eq!(v["passed"], pass);
        assert_eq!(v["exit_code"], i32::from(!pass));
        assert_eq!(out.status.code(), Some(i32::from(!pass)));
        if args[0] != "frontiers-verify" {
            assert_eq!(v["file"], args[1]);
            assert!(v["spec"].is_object());
        }
    } else {
        assert!(out.status.success(), "{v}");
    }
    v
}

#[test]
fn catalog_and_skill() {
    let out = parts().arg("--version").output().unwrap();
    assert_eq!(String::from_utf8(out.stdout).unwrap().trim(), "parts 8.0.0");
    let schema = run(&["schema"]);
    assert_eq!(schema["version"], "8.0.0");
    let codes = schema["diagnostics"].as_array().unwrap();
    assert_eq!(codes.len(), 70);
    assert_eq!(
        codes
            .iter()
            .map(|d| d["code"].as_str().unwrap())
            .collect::<HashSet<_>>()
            .len(),
        70
    );
    for code in [
        "BUCKLE",
        "WHIRL",
        "SINKAGE",
        "ARCHING",
        "SCUFF",
        "PITTING",
        "WEAR_LIFE",
        "VIBE_PSD",
        "SRS_EXCEED",
        "RAD_HOT",
        "RAD_COLD",
        "SATURATION",
        "EDDY_HEAT",
        "DIFFRACTION",
        "THERMAL_LENS",
        "SPUTTER_LIFE",
        "KNUDSEN_HEAT",
    ] {
        let d = codes
            .iter()
            .find(|d| d["code"] == format!("#{code}!"))
            .unwrap();
        assert!(d["recovery"].as_str().unwrap().contains("parts "));
    }
    for verb in VERBS {
        assert_eq!(
            schema["commands"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|c| c["name"] == verb)
                .count(),
            1
        );
    }
    assert!(
        run(&["schema", "rotor"])
            .to_string()
            .contains("alias rotor")
    );
    assert!(
        run(&["skill", "--tokens"])["tokens_estimate"]
            .as_u64()
            .unwrap()
            < 2000
    );
}

#[test]
fn mechanical_screens_and_rotor_alias() {
    let mut args = [
        "buckle",
        FAN,
        "--bc",
        "fixed_free",
        "--load-n",
        "50",
        "--rpm",
        "4200",
        "--balance",
        "G1.0",
    ];
    let b = run(&args);
    args[0] = "rotor";
    assert_eq!(run(&args), b);
    assert!(b["buckle_sf"].as_f64().unwrap() > 0.);
    assert!(b["whirl_margin_pct"].is_number());
    assert_eq!(b["spec"]["balance_grade"], "G1.0");
    let d = run(&[
        "dem",
        "samples/frontiers/lunar-wheel.parts",
        "--soil",
        "dry_sand",
        "--gravity",
        "9.81",
        "--load-n",
        "12",
        "--slip",
        "0.2",
    ]);
    assert_eq!(d["wheel"]["slip_ratio"], 0.2);
    assert!(d["wheel"]["sinkage_mm"].as_f64().unwrap() > 0.);
    let t = run(&[
        "tribology",
        "bearing-block",
        "--lubricant",
        "pao46",
        "--rpm",
        "1200",
        "--load-n",
        "200",
        "--hours",
        "500",
    ]);
    assert!(t["bearing"]["l10h"].as_f64().unwrap() > 0.);
    assert!(t["bearing_contact"]["film"]["lambda"].as_f64().unwrap() > 0.);
    let v = run(&[
        "vibe",
        SAT,
        "--profile",
        "falcon9",
        "--q",
        "12",
        "--duration-s",
        "75",
        "--srs-g",
        "18",
    ]);
    assert_eq!(v["spec"]["fatigue"]["duration_s"], 75.);
    assert!(v["psd"]["response_rms_g"].as_f64().unwrap() > 0.);
    assert!(v["srs"]["max_limit_ratio"].is_number());
}

#[test]
fn orbital_magnetic_optical_and_plasma_screens() {
    let r = run(&[
        "rad",
        SAT,
        "--orbit",
        "leo_400",
        "--beta-deg",
        "-25",
        "--coating",
        "gold_mli",
        "--mli-layers",
        "3",
        "--internal-w",
        "4",
    ]);
    assert_eq!(r["cold"]["beta_deg"], -25.);
    assert!(r["t_max_c"].as_f64().unwrap() > r["t_min_c"].as_f64().unwrap());
    let m = run(&[
        "mag",
        TORUS,
        "--core",
        "air",
        "--ampere-turns",
        "2000",
        "--air-gap-mm",
        "0.8",
        "--rpm",
        "2400",
        "--freq-hz",
        "75",
    ]);
    assert_eq!(m["spec"]["frequency_hz"], 75.);
    assert!(m["peak_b_t"].as_f64().unwrap() > 0.);
    let w = run(&[
        "wave-optics",
        "samples/frontiers/abyss-pod.parts",
        "--wavelength-nm",
        "532",
        "--aperture-mm",
        "20",
        "--focal-mm",
        "50",
        "--coating",
        "bragg_9pair",
        "--laser-w",
        "1",
        "--substrate",
        "bk7",
    ]);
    assert!(w["diffraction"]["strehl"].as_f64().unwrap() > 0.);
    assert!(w["coating"]["reflectance"].as_f64().unwrap() > 0.99);
    assert!(w["thermal"]["center_rise_k"].as_f64().unwrap() > 0.);
    let p = run(&[
        "plasma",
        ION,
        "--mode",
        "ion_thruster",
        "--propellant",
        "kr",
        "--accel-v",
        "300",
        "--grid",
        "carbon",
    ]);
    assert_eq!(p["spec"]["thruster"]["accel_v"], -300.);
    assert!(p["thruster"]["thrust_n"].as_f64().unwrap() > 0.);
    let f = run(&[
        "plasma",
        "bearing-block",
        "--mode",
        "dsmc",
        "--propellant",
        "n2",
        "--altitude-km",
        "120",
    ]);
    assert!(f["flow"]["knudsen"].as_f64().unwrap() > 0.);
}

#[test]
fn declarations_overrides_rules_and_usage_errors() {
    let tmp = Temp::new("declarations");
    let path = tmp.0.join("column.parts");
    fs::write(
        &path,
        r#"parts 8
stability { bc: "fixed_pinned", axial_load_n: 25, rpm: 0 }
vibro { profile: "mil810h_truck", q_factor: 8, duration_s: 30, material: "6061-T6" }
radiation { orbit: "geo", beta_deg: -10, mli_layers: 2 }
plasma { propellant: "ar", accel_v: 250 }
param span = 100 mm in 50..150 step 1 "Span"
part column {
    box(4 mm, 4 mm, span)
}
must buckle_sf >= 1000000
must whirl_margin >= 5 %
must rad_max <= -100 C
"#,
    )
    .unwrap();
    let path = path.to_str().unwrap();
    let b = run(&["buckle", path, "--load-n", "40"]);
    assert_eq!(b["spec"]["bc"], "fixed_pinned");
    assert_eq!(b["spec"]["axial_load_n"], 40.);
    for code in ["#BUCKLE!", "#WHIRL!"] {
        assert!(b["diagnostics"].to_string().contains(code));
    }
    let v = run(&["vibe", path, "--q", "15"]);
    assert_eq!(v["profile"], "mil810h_truck");
    assert_eq!(v["spec"]["modal_q"], 15.);
    let r = run(&["rad", path, "--orbit", "deep_space"]);
    assert_eq!(r["orbit"], "deep_space");
    assert_eq!(r["hot"]["beta_deg"], -10.);
    assert!(r["diagnostics"].to_string().contains("#RAD_HOT!"));
    let p = run(&["plasma", path, "--grid", "carbon"]);
    assert_eq!(p["spec"]["thruster"]["ion"], "Ar");
    assert_eq!(p["spec"]["thruster"]["accel_v"], -250.);
    let mut s = AppState::from_target(Some(path), ThemePreset::Graphite).unwrap();
    let before = s.v8_stability_report().unwrap().buckle_sf.unwrap();
    assert!(s.v8_stability_summary().ends_with("review"));
    s.run_v8_overlay(RenderMode::BuckleWhirl);
    s.set_param("span", 140.);
    assert!(s.v8_stability_report().unwrap().buckle_sf.unwrap() < before);
    s.switch_model(0);
    assert!(s.v8_tribology_report().unwrap().bearing.is_some());
    assert_ne!(s.v8_stability_report().unwrap().buckle_sf, Some(before));
    for [verb, key, value] in [
        ["dem", "--slip", "1.1"],
        ["rad", "--beta-deg", "NaN"],
        ["buckle", "--bc", "bad"],
        ["vibe", "--q", "0"],
    ] {
        let out = parts()
            .args([verb, path, key, value, "--json"])
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2));
        assert_eq!(
            serde_json::from_slice::<Value>(&out.stdout).unwrap()["ok"],
            false
        );
    }
}

fn verify_gallery(v: &Value) {
    assert_eq!(v["assembly_count"], 10);
    assert_eq!(v["watertight_count"], 10);
    assert_eq!(v["part_count"], 872);
    let rows = v["assemblies"].as_array().unwrap();
    assert_eq!(rows.len(), 10);
    let mut engines = HashSet::new();
    for name in [
        "abyss-pod",
        "aerospike-thruster",
        "arc-stirling-core",
        "cubesat-3u",
        "dexterous-hand",
        "exo-actuator",
        "ion-thruster",
        "lunar-wheel",
        "tokamak-sector",
        "vtol-fan-pod",
    ] {
        let row = rows.iter().find(|r| r["name"] == name).unwrap();
        assert_eq!(row["watertight"], true);
        assert!(row["part_count"].as_u64().unwrap() > 0);
        let runs = row["engines"].as_array().unwrap();
        assert!(!runs.is_empty());
        for e in runs {
            let engine = e.as_str().unwrap();
            engines.insert(engine);
            assert!(
                row["metrics"][engine]
                    .as_object()
                    .unwrap()
                    .values()
                    .any(Value::is_number),
                "{row}"
            );
        }
        assert!(row["diagnostics"].is_array());
    }
    assert_eq!(engines.len(), 8);
}

#[test]
fn frontiers_scorecard() {
    verify_gallery(&run(&["frontiers-verify"]));
    let tmp = Temp::new("missing");
    let v = run(&["frontiers-verify", "--dir", tmp.0.to_str().unwrap()]);
    assert_eq!(v["watertight_count"], 0);
    assert_eq!(v["diagnostics"].as_array().unwrap().len(), 10);
}

#[test]
fn mcp_catalog_and_live_calls() {
    let mut child = parts()
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut input = child.stdin.take().unwrap();
    writeln!(
        input,
        "{}",
        json!({"jsonrpc":"2.0","id":0,"method":"tools/list"})
    )
    .unwrap();
    for (i, (tool, args)) in [
        ("parts_buckle", json!({"file":FAN,"rpm":4200})),
        (
            "parts_tribology",
            json!({"file":"bearing-block","load_n":250}),
        ),
        (
            "parts_rad",
            json!({"file":SAT,"beta_deg":30,"mli_layers":4}),
        ),
        ("parts_plasma", json!({"file":ION,"propellant":"xe"})),
        ("parts_frontiers_verify", json!({"dir":"samples/frontiers"})),
    ]
    .into_iter()
    .enumerate()
    {
        writeln!(input,"{}",json!({"jsonrpc":"2.0","id":i+1,"method":"tools/call","params":{"name":tool,"arguments":args}})).unwrap();
    }
    drop(input);
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    let replies: Vec<Value> = String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    assert_eq!(replies.len(), 6);
    let tools = replies[0]["result"]["tools"].as_array().unwrap();
    let names: HashSet<_> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert_eq!(tools.len(), 53);
    assert_eq!(names.len(), 53);
    for verb in VERBS {
        assert!(names.contains(format!("parts_{}", verb.replace('-', "_")).as_str()));
    }
    for (i, key) in ["buckle_sf", "bearing", "t_max_c", "thruster", "assemblies"]
        .iter()
        .enumerate()
    {
        let response = &replies[i + 1]["result"];
        assert_eq!(response["isError"], false, "{response}");
        let v: Value =
            serde_json::from_str(response["content"][0]["text"].as_str().unwrap()).unwrap();
        assert!(!v[key].is_null(), "{v}");
        if *key == "assemblies" {
            verify_gallery(&v);
        }
    }
}

#[test]
fn studio_fields_and_direct_cubesat_load() {
    for (_, file, mode) in OVERLAYS {
        let path = root().join(file);
        let target = if path.is_file() {
            path.to_str().unwrap()
        } else {
            file
        };
        let mut s = AppState::from_target(Some(target), ThemePreset::Graphite).unwrap();
        if file == SAT {
            assert_eq!(s.mesh.parts.len(), 146);
            assert!(s.mesh.watertight);
        }
        s.run_v8_overlay(mode);
        assert_eq!(s.render_mode(), mode);
        assert!(s.v8_overlay_readout(mode).is_some());
        assert!(s.v8_overlay_readout(RenderMode::Shaded).is_none());
        let viewport = s.viewport.lock().unwrap();
        let data = viewport.stress_values.as_ref().unwrap();
        assert_eq!(data.len(), s.mesh.vertices.len());
        assert!(data.iter().all(|v| *v == -1. || (0.0..=1.0).contains(v)));
        assert!(data.iter().any(|v| *v > 0.));
        if file != SAT {
            assert!(data.contains(&-1.));
        }
    }
}

#[test]
fn render_and_snap_nonblank_pngs() {
    let tmp = Temp::new("png");
    for (overlay, target, _) in OVERLAYS {
        for cmd in ["render", "snap"] {
            let path = tmp.0.join(format!("{cmd}-{overlay}.png"));
            let out = parts()
                .args([
                    cmd,
                    target,
                    "--overlay",
                    overlay,
                    "--width",
                    "640",
                    "--height",
                    "480",
                    "-o",
                ])
                .arg(&path)
                .output()
                .unwrap();
            assert!(out.status.success(), "{cmd} {overlay}: {out:?}");
            let mut reader = png::Decoder::new(Cursor::new(fs::read(path).unwrap()))
                .read_info()
                .unwrap();
            let mut buf = vec![0; reader.output_buffer_size().unwrap()];
            let info = reader.next_frame(&mut buf).unwrap();
            assert_eq!((info.width, info.height), (640, 480));
            assert!(
                buf[..info.buffer_size()]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .step_by(101)
                    .collect::<HashSet<_>>()
                    .len()
                    > 32,
                "{cmd} {overlay}"
            );
        }
    }
}
