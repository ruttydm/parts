#![forbid(unsafe_code)]
//! Exercise the release binary, its stdio protocol and the shared Studio reports.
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

const SYNTH: &str = "field-synth";
const VERBS: [&str; 11] = [
    "comply",
    "feel",
    "ergo",
    "env",
    "pack",
    "metal-fab",
    "linkage",
    "repair",
    "lca",
    "meta",
    "clone",
];

fn parts() -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_parts"));
    cmd.current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))
        .env_remove("PARTS_JSON");
    cmd
}
struct Temp(PathBuf);
impl Temp {
    fn new(label: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("parts_v70_{}_{label}", std::process::id()));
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

fn run(args: &[&str]) -> Value {
    let out = parts().args(args).arg("--json").output().unwrap();
    let v: Value =
        serde_json::from_slice(&out.stdout).unwrap_or_else(|_| panic!("{args:?}: {out:?}"));
    if VERBS.contains(&args[0]) {
        let diagnostics = v["diagnostics"]
            .as_array()
            .unwrap_or_else(|| panic!("{args:?}: {v}"));
        let failed = !diagnostics.is_empty();
        assert_eq!(v["ok"], !failed, "{args:?}");
        assert_eq!(v["passed"], !failed);
        assert_eq!(v["file"], args[1]);
        assert_eq!(v["exit_code"], i32::from(failed));
        assert_eq!(out.status.code(), Some(i32::from(failed)));
    } else {
        assert!(out.status.success(), "{v}");
    }
    v
}

#[test]
fn command_catalog_and_budget() {
    let out = parts().arg("--version").output().unwrap();
    assert!(out.status.success());
    assert_eq!(String::from_utf8(out.stdout).unwrap().trim(), "parts 7.0.0");
    let schema = run(&["schema"]);
    assert_eq!(schema["version"], "7.0.0");
    let diagnostics = schema["diagnostics"].as_array().unwrap();
    let codes: HashSet<_> = diagnostics
        .iter()
        .map(|d| d["code"].as_str().unwrap())
        .collect();
    assert_eq!(diagnostics.len(), 53);
    assert_eq!(codes.len(), 53);
    for code in [
        "#FINGER_PROBE!",
        "#PINCH!",
        "#CHOKE!",
        "#BURN_RISK!",
        "#COMPLIANCE!",
        "#FEEL!",
        "#WRENCH_SWING!",
        "#TOOL_ACCESS!",
        "#ERGO_TORQUE!",
        "#GALVANIC!",
        "#CHEM!",
        "#UV_DEGRADE!",
        "#PACK_SHOCK!",
        "#HOTSPOT!",
        "#WELD_WARP!",
        "#RECOATER!",
        "#POWDER_TRAP!",
        "#BINDING!",
        "#REPAIR_SCORE!",
    ] {
        assert!(codes.contains(code), "{code}");
    }
    for name in VERBS {
        let count = schema["commands"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|v| v["name"] == name)
            .count();
        assert_eq!(count, 1, "{name}");
    }
    let skill = run(&["skill", "--tokens"]);
    assert!(skill["tokens_estimate"].as_u64().unwrap() < 2000);
}

#[test]
fn safety_tactile_tools_and_exposure() {
    let dir = Temp::new("feel");
    let path = dir.path("click.wav");
    let c = run(&["comply", SYNTH, "--temp-c", "95", "--standard", "iec62368"]);
    assert_eq!(c["passed"], false);
    assert!(c["diagnostics"].to_string().contains("#BURN_RISK!"));
    let f = run(&[
        "feel",
        SYNTH,
        "--mechanism",
        "snap_dome",
        "--material",
        "aluminum",
        "--wav",
        &path,
    ]);
    assert_eq!(f["passed"], true);
    assert!(f["tactile"]["peak_force_n"].as_f64().unwrap() > 0.);
    assert_eq!(f["wav"], path);
    let bytes = fs::read(path).unwrap();
    assert_eq!(f["wav_bytes"], bytes.len());
    assert_eq!(&bytes[..4], b"RIFF");
    assert_eq!(&bytes[8..16], b"WAVEfmt ");
    assert_eq!(&bytes[20..24], &[1, 0, 1, 0]);
    assert_eq!(&bytes[34..36], &[16, 0]);
    assert_eq!(&bytes[36..40], b"data");
    assert_eq!(
        u32::from_le_bytes(bytes[40..44].try_into().unwrap()) as usize,
        bytes.len() - 44
    );
    assert!(bytes[44..].iter().any(|b| *b != 0));
    let e = run(&[
        "ergo",
        SYNTH,
        "--percentile",
        "p5_female",
        "--tool",
        "screwdriver",
    ]);
    assert_eq!(e["hand"]["hand"]["percentile"], 5);
    assert_eq!(e["tool"], "screwdriver");
    assert_eq!(e["fasteners"].as_array().unwrap().len(), 4);
    let env = run(&[
        "env",
        SYNTH,
        "--environment",
        "marine",
        "--exposure",
        "acetone",
        "--uv-hours",
        "200",
    ]);
    assert_eq!(env["uv_hours"], 200.);
    assert!(!env["polymers"].as_array().unwrap().is_empty());
    assert!(env["diagnostics"].to_string().contains("#CHEM!"));
}

#[test]
fn packaging_and_fabrication() {
    let dir = Temp::new("production");
    let carton = dir.path("box.dxf");
    let foam = dir.path("foam.dxf");
    let step = dir.path("cradle.step");
    let p = run(&[
        "pack",
        SYNTH,
        "--box",
        "fefco_0427",
        "--flute",
        "E",
        "--drop-mm",
        "620",
        "--foam",
        "eva_45",
        "--pallet",
        "us_gma",
        "--dxf",
        &carton,
        "--foam-dxf",
        &foam,
        "--cradle-step",
        &step,
    ]);
    assert_eq!(p["drops"].as_array().unwrap().len(), 10);
    assert!(
        p["drops"]
            .as_array()
            .unwrap()
            .iter()
            .all(|d| d["result"]["input"]["height_mm"] == 620.)
    );
    assert_eq!(p["pallets"][0]["pallet"], "UsGma");
    for path in [carton, foam] {
        let dxf = fs::read_to_string(path).unwrap();
        assert!(dxf.contains("ENTITIES") && dxf.trim_end().ends_with("EOF"));
    }
    let step = fs::read_to_string(step).unwrap();
    assert!(step.starts_with("ISO-10303-21;") && step.contains("END-ISO-10303-21;"));
    for (process, alloy) in [
        ("casting", "A356"),
        ("welding", "6061-T6"),
        ("lpbf", "Ti6Al4V"),
    ] {
        let m = run(&["metal-fab", SYNTH, "--process", process, "--alloy", alloy]);
        assert!(m[process].is_object(), "{m}");
    }
}

fn closed(path: &str) -> usize {
    let mesh = parts_lang::build_scene_from_path(Path::new(path)).unwrap();
    assert!(mesh.watertight && mesh.parts.iter().all(|p| p.watertight && p.volume_mm3 > 0.));
    mesh.parts.len()
}

#[test]
fn generated_designs_compile_and_cells_export() {
    let dir = Temp::new("generators");
    for kind in [
        "four_bar",
        "six_bar",
        "flexure_stage",
        "flexure_notch",
        "flexure_cross",
    ] {
        let path = dir.path(&format!("{kind}.parts"));
        let l = run(&["linkage", SYNTH, "--kind", kind, "--emit", &path]);
        assert_eq!(l["kind"], kind);
        let count = closed(&path);
        match kind {
            "four_bar" => assert_eq!(count, 4),
            "six_bar" => assert_eq!(count, 6),
            _ => assert!(l["safety_factor"].as_f64().unwrap() >= 2.),
        }
    }
    for (preset, kind) in [
        ("demo-broken-gear", "gear"),
        ("demo-broken-bracket", "bracket"),
    ] {
        let path = dir.path(&format!("{kind}.parts"));
        let c = run(&["clone", preset, "--reinforce", "--emit", &path]);
        assert_eq!(c["kind"], kind);
        assert_eq!(c["watertight"], true);
        assert_eq!(closed(&path), 1);
        assert_eq!(fs::read_to_string(path).unwrap(), c["parts_source"]);
        if kind == "gear" {
            assert_eq!(c["gear"]["teeth"], 24);
            assert_eq!(c["missing_teeth"], 4);
        } else {
            assert_eq!(c["bracket"]["bores"].as_array().unwrap().len(), 2);
        }
    }
    let stl = dir.path("pad.stl");
    let a = run(&["meta", "auxetic", "--poisson", "-0.5", "--stl", &stl]);
    assert!((a["nu_xy"].as_f64().unwrap() + 0.5).abs() < 1e-4);
    let mesh = parts_geom::load_external_cad(Path::new(&stl)).unwrap();
    assert!(mesh.watertight);
    assert_eq!(a["triangles"], mesh.indices.len() / 3);
    let p = run(&["meta", "phononic", "--stopband-hz", "1800"]);
    let band = &p["band_gap_hz"];
    assert!(band[0].as_f64().unwrap() < 1800. && band[1].as_f64().unwrap() > 1800.);
    assert!(
        run(&["meta", "thermal"])["anisotropy_ratio"]
            .as_f64()
            .unwrap()
            > 1.
    );
}

#[test]
fn lifecycle_and_declaration_precedence() {
    let r = run(&["repair", SYNTH, "--target-part", "battery_door"]);
    assert!(r["targets"].to_string().contains("battery_door"));
    assert!(r["total_seconds"].as_u64().unwrap() > 0);
    let l = run(&[
        "lca",
        SYNTH,
        "--grid",
        "renewable",
        "--recycled-pct",
        "75",
        "--freight",
        "rail",
        "--distance-km",
        "300",
    ]);
    assert_eq!(l["spec"]["recycled_aluminum_fraction"], 0.75);
    assert!(l["total_kg_co2e"].as_f64().unwrap() > 0.);
    let dir = Temp::new("decl");
    let path = dir.path("plate.parts");
    fs::write(
        &path,
        r#"parts 7
material = "PETG"
feel { mechanism: "detent", sound_material: "steel" }
env { environment: "marine", uv_hours: 321, exposure: "oil" }
lca { grid: "us", freight: "air", distance_km: 123 }
part plate {
    box(75 mm, 40 mm, 3 mm)
}
must feel peak_force <= 0.01 N
must carbon <= 0.0 kg_co2e
"#,
    )
    .unwrap();
    let f = run(&["feel", &path, "--material", "abs"]);
    assert_eq!(f["mechanism"], "detent");
    assert_eq!(f["sound"]["material"], "Abs");
    assert_eq!(f["passed"], false);
    let env = run(&["env", &path, "--environment", "outdoor"]);
    assert_eq!(env["environment"], "outdoor");
    assert_eq!(env["uv_hours"], 321.);
    let l = run(&["lca", &path, "--distance-km", "44"]);
    assert_eq!(l["grid"], "us");
    assert_eq!(l["spec"]["freight"][0]["distance_km"], 44.);
    assert_eq!(l["passed"], false);
    for args in [
        ["lca", "--recycled-pct", "101"],
        ["feel", "--mechanism", "bad"],
        ["env", "--uv-hours", "NaN"],
    ] {
        let out = parts()
            .args([args[0], &path, args[1], args[2], "--json"])
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(2));
        assert_eq!(
            serde_json::from_slice::<Value>(&out.stdout).unwrap()["ok"],
            false
        );
    }
}

#[test]
fn studio_sample_cache_and_overlays() {
    let mut s = AppState::new_with_sample(10, ThemePreset::Graphite);
    assert_eq!(s.active_sample, 10);
    assert_eq!(s.display_filename(), "field-synth.parts");
    assert_eq!(s.doc.boards.len(), 1);
    assert_eq!(s.sidecar.camera_distance, Some(255.));
    assert_eq!(s.mesh.parts.len(), 101);
    assert!(s.mesh.watertight && s.mesh.parts.iter().all(|p| p.watertight));
    let check = run(&["check", "field-synth.parts"]);
    assert_eq!(check["passed"], true);
    assert_eq!(check["watertight"], true);
    for mode in [
        RenderMode::SafetyCompliance,
        RenderMode::EnvCorrosion,
        RenderMode::MetalFabRisk,
    ] {
        s.run_v7_overlay(mode);
        assert_eq!(s.render_mode(), mode);
        assert!(s.v7_overlay_readout(mode).is_some());
        let vp = s.viewport.lock().unwrap();
        let data = vp.stress_values.as_ref().unwrap();
        assert_eq!(data.len(), s.mesh.vertices.len());
        assert!(data.iter().all(|v| *v == -1. || (0.0..=1.0).contains(v)));
        assert!(data.iter().any(|v| *v >= 0.));
        if mode == RenderMode::MetalFabRisk {
            assert!(data.contains(&-1.));
        }
    }
    s.set_render_mode(RenderMode::Shaded);
    let repair = s.v7_repair_report().unwrap();
    assert_eq!(repair.targets, ["li_ion_pack"]);
    assert!(repair.total_seconds > 0);
    assert!(s.v7_repair_summary().contains("/10"));
    assert!(s.v7_feel_summary().contains("peak"));
    assert!(s.v7_lca_summary().contains("CO₂e"));
    assert!(s.v7_pack_summary().contains("gross"));
    let mass = s.v7_packaging_report().unwrap().gross_kg;
    assert!(mass > 0.);
    s.set_param("wall_mm", 3.2);
    assert_ne!(s.v7_packaging_report().unwrap().gross_kg, mass);
    s.switch_model(9);
    assert_eq!(s.active_sample, 9);
    assert_ne!(
        s.v7_packaging_report().unwrap().product,
        "Field Synth | Tactile handheld instrument"
    );
    s.switch_model(10);
    assert_eq!(s.active_sample, 10);
}

#[test]
fn overlay_pngs() {
    let dir = Temp::new("png");
    for mode in ["compliance", "corrosion", "metal-fab"] {
        for command in ["render", "snap"] {
            let height = if command == "snap" { 480 } else { 400 };
            let path = dir.path(&format!("{command}-{mode}.png"));
            let out = parts()
                .args([
                    command,
                    SYNTH,
                    "--overlay",
                    mode,
                    "--width",
                    "640",
                    "--height",
                    &height.to_string(),
                    "-o",
                    &path,
                ])
                .output()
                .unwrap();
            assert!(out.status.success(), "{out:?}");
            let mut reader = png::Decoder::new(Cursor::new(fs::read(path).unwrap()))
                .read_info()
                .unwrap();
            let mut buf = vec![0; reader.output_buffer_size().unwrap()];
            let info = reader.next_frame(&mut buf).unwrap();
            assert_eq!((info.width, info.height), (640, height));
            assert!(
                buf.as_chunks::<4>()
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

#[test]
fn stdio_discovery_and_tool_calls() {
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
    for (idx, (tool, args)) in [
        ("parts_comply", json!({"file":SYNTH,"temp_c":56})),
        ("parts_feel", json!({"file":SYNTH,"mechanism":"detent"})),
        (
            "parts_repair",
            json!({"file":SYNTH,"target_part":"battery_door"}),
        ),
        (
            "parts_lca",
            json!({"file":SYNTH,"grid":"eu","distance_km":400}),
        ),
        (
            "parts_clone",
            json!({"file":"demo-broken-gear","reinforce":true}),
        ),
    ]
    .into_iter()
    .enumerate()
    {
        writeln!(input,"{}",json!({"jsonrpc":"2.0","id":idx+1,"method":"tools/call","params":{"name":tool,"arguments":args}})).unwrap();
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
    assert_eq!(names.len(), 44);
    assert_eq!(tools.len(), 44);
    for verb in VERBS {
        let tool = format!("parts_{}", verb.replace('-', "_"));
        assert_eq!(names.contains(tool.as_str()), verb != "meta", "{tool}");
    }
    for (i, key) in ["touches", "tactile", "score", "total_kg_co2e", "gear"]
        .iter()
        .enumerate()
    {
        let result = &replies[i + 1]["result"];
        assert_eq!(result["isError"], false, "{result}");
        let data: Value =
            serde_json::from_str(result["content"][0]["text"].as_str().unwrap()).unwrap();
        assert!(!data[key].is_null(), "{key}");
    }
}

#[test]
fn disk_scans_recover_a_different_gear() {
    // A real file with a different tooth count and missing sector keeps
    // both file readers independent of the embedded demonstration scan.
    let dir = Temp::new("cloud");
    let profile = parts_geom::involute_gear_2d(20, 2., 20., 8.);
    let mut xyz = Vec::new();
    let mut count = 0;
    for ring in [&profile.outer, &profile.holes[0]] {
        for (i, p) in ring.points.iter().enumerate() {
            let q = ring.points[(i + 1) % ring.points.len()];
            for step in 0..6 {
                let pt = p.add(q.sub(*p).scale(step as f32 / 6.));
                if pt.x.hypot(pt.y) > 10. && (45.0..81.0).contains(&pt.y.atan2(pt.x).to_degrees()) {
                    continue;
                }
                for h in [0, 3, 6] {
                    writeln!(xyz, "{} {} {h}", pt.x, pt.y).unwrap();
                    count += 1;
                }
            }
        }
    }
    let ply = format!(
        "ply\nformat ascii 1.0\nelement vertex {count}\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
    );
    for (name, header) in [("scan.xyz", ""), ("scan.ply", ply.as_str())] {
        let path = dir.path(name);
        fs::write(&path, [header.as_bytes(), &xyz].concat()).unwrap();
        let recovered = run(&["clone", &path, "--kind", "gear"]);
        assert_eq!(recovered["gear"]["teeth"], 20);
        assert_eq!(recovered["missing_teeth"], 2);
        assert_eq!(recovered["watertight"], true);
    }
}
