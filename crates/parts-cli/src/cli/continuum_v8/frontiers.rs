#![forbid(unsafe_code)]
use super::{Inputs, V4Args, V4Output, V4Result, load_model_for_cli};
use serde_json::{Value, json};
use std::path::Path;

// A fixed manifest makes a missing assembly visible and keeps row order stable.
const GALLERY: &[(&str, &[&str])] = &[
    ("abyss-pod", &["wave-optics"]),
    ("aerospike-thruster", &["vibe"]),
    ("arc-stirling-core", &["wave-optics"]),
    ("cubesat-3u", &["rad", "vibe"]),
    ("dexterous-hand", &["vibe"]),
    ("exo-actuator", &["tribology", "mag"]),
    ("ion-thruster", &["plasma"]),
    ("lunar-wheel", &["dem"]),
    ("tokamak-sector", &["mag", "plasma"]),
    ("vtol-fan-pod", &["buckle"]),
];

fn row(dir: &Path, name: &str, verbs: &[&str]) -> Result<Value, String> {
    let path = dir.join(format!("{name}.parts"));
    if !path.is_file() {
        return Err(format!("missing {}", path.display()));
    }
    let (doc, mesh, _) =
        load_model_for_cli(path.to_str().ok_or("invalid path")?, &Default::default())?;
    let args = V4Args::default();
    let inputs = Inputs::new(&doc, &mesh, &args)?;
    let watertight = mesh.watertight
        && !mesh.parts.is_empty()
        && mesh.parts.iter().all(|p| p.watertight && p.volume_mm3 > 0.);
    let mut diagnostics = Vec::new();
    if !watertight {
        diagnostics
            .push(json!({"code":"#SOLID!","message":"Expected closed positive-volume bodies"}));
    }
    let mut metrics = json!({});
    let mut engines = Vec::new();
    for &verb in verbs {
        match inputs.analyze(verb) {
            Ok(out) => {
                engines.push(verb);
                metrics[verb] = out.data["metrics"].clone();
                for mut d in out.data["diagnostics"].as_array().unwrap().iter().cloned() {
                    d["engine"] = json!(verb);
                    diagnostics.push(d);
                }
            }
            Err(e) => diagnostics.push(json!({"engine":verb,"code":"#UNIT!","message":e})),
        }
    }
    Ok(
        json!({"name":name,"part_count":mesh.parts.len(),"watertight":watertight,
        "engines":engines,"metrics":metrics,"diagnostics":diagnostics,"passed":diagnostics.is_empty()}),
    )
}

pub(super) fn verify(args: &V4Args) -> V4Result {
    let mut dir = Path::new(&args.file).to_owned();
    if args.get("--dir").is_none() && !dir.is_dir() {
        dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(dir);
    }
    if !dir.is_dir() {
        return Err(format!("not a Frontier directory: {}", dir.display()));
    }
    let mut assemblies = Vec::new();
    let mut diagnostics = Vec::new();
    let mut text = String::new();
    let mut parts = 0;
    let mut closed = 0;
    let mut runs = 0;
    // Bound peak mesh memory to five assemblies. Joining the batches in manifest
    // order makes output independent of completion order.
    let rows = std::thread::scope(|scope| {
        let dir = &dir;
        let batches: Vec<_> = GALLERY
            .chunks(2)
            .map(|batch| {
                scope.spawn(move || {
                    batch
                        .iter()
                        .map(|&(name, verbs)| row(dir, name, verbs))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        batches
            .into_iter()
            .flat_map(|batch| batch.join().expect("gallery worker"))
            .collect::<Vec<_>>()
    });
    for (&(name, _), result) in GALLERY.iter().zip(rows) {
        let r = result.unwrap_or_else(|e| {
            json!({
                "name":name,"part_count":0,"watertight":false,"engines":[],"metrics":{},
                "passed":false,"diagnostics":[{"code":"#REF!","message":e}]
            })
        });
        let n = r["part_count"].as_u64().unwrap();
        let water = r["watertight"] == true;
        parts += n;
        closed += usize::from(water);
        runs += r["engines"].as_array().unwrap().len();
        let issues = r["diagnostics"].as_array().unwrap();
        for mut d in issues.iter().cloned() {
            d["assembly"] = json!(name);
            diagnostics.push(d);
        }
        let status = if water { "closed" } else { "open/missing" };
        text.push_str(&format!("{name:20} {n:3} {status}  "));
        for (engine, values) in r["metrics"].as_object().unwrap() {
            text.push_str(&format!("{engine} "));
            for (key, v) in values.as_object().unwrap() {
                if let Some(n) = v.as_f64() {
                    text.push_str(&format!("{key}={n:.3e} "));
                }
            }
        }
        for d in issues {
            text.push_str(&format!("{} ", d["code"].as_str().unwrap_or_default()));
        }
        text.push('\n');
        assemblies.push(r);
    }
    let count = assemblies.len();
    let passed = diagnostics.is_empty();
    text.push_str(&format!(
        "{closed}/{count} watertight · {parts} parts · {runs} engine runs · {} diagnostics",
        diagnostics.len()
    ));
    Ok(V4Output::new(
        json!({"dir":dir,"assemblies":assemblies,"assembly_count":count,"part_count":parts,
        "watertight_count":closed,"engine_runs":runs,"diagnostics":diagnostics,"passed":passed}),
        text,
        !passed,
    ))
}
