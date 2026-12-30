#![forbid(unsafe_code)]
//! CLI and MCP adapters for the lifecycle screens. Studio consumes the same
//! typed assessments, including declaration limits and incomplete evidence.
mod generators;
mod inputs;
mod production;
use super::{V4Args, V4Output, V4Result, load_model_for_cli, write_output_file};
pub(crate) use inputs::Inputs;
use parts_fab::packaging::PackagingReport;
use parts_proof::{CheckItem, Severity};
use parts_sim::feel::{FeelReport, write_wav_file};
use serde_json::{Value, json};
use std::path::Path;

pub(crate) struct Assessment<T> {
    pub report: T,
    pub summary: String,
    data: Value,
}
type ResultOf<T> = Result<Assessment<T>, String>;

impl<T> Assessment<T> {
    fn new(report: T, summary: String, mut data: Value) -> Self {
        if data["diagnostics"].is_null() {
            data["diagnostics"] = json!([]);
        }
        Self {
            report,
            summary,
            data,
        }
    }
    fn issue(&mut self, code: &str, message: impl Into<String>) {
        self.data["diagnostics"]
            .as_array_mut()
            .unwrap()
            .push(json!({"code":code,"message":message.into()}));
    }
    fn checks(&mut self, items: fn(&T) -> &[CheckItem]) {
        let checks = items(&self.report);
        self.data["checks"] = json!(checks);
        self.data["diagnostics"] = checks
            .iter()
            .filter(|c| c.severity != Severity::Pass)
            .map(|c| {
                json!({
                    "code": c.code.as_str(),
                    "message": c.detail,
                    "severity": c.severity,
                    "face": c.face,
                })
            })
            .collect();
    }
    pub fn passed(&self) -> bool {
        self.data["diagnostics"]
            .as_array()
            .is_some_and(Vec::is_empty)
    }
    fn finish(mut self) -> V4Result {
        let passed = self.passed();
        self.data["passed"] = json!(passed);
        let mut text = self.summary;
        for key in [
            "assumption",
            "wav",
            "dxf",
            "foam_dxf",
            "cradle_step",
            "emit",
            "stl",
        ] {
            if let Some(value) = self.data[key].as_str() {
                text.push_str(&format!("\n{key} {value}"));
                if key == "wav" {
                    text.push_str(&format!(" ({} bytes)", self.data["wav_bytes"]));
                }
            }
        }
        for item in self.data["diagnostics"].as_array().into_iter().flatten() {
            text.push('\n');
            if let Some(s) = item.as_str() {
                text.push_str(s)
            } else {
                text.push_str(&format!(
                    "{} {}",
                    item["code"].as_str().unwrap_or(""),
                    item["message"].as_str().unwrap_or("")
                ))
            }
        }
        Ok(V4Output::new(self.data, text, !passed))
    }
}

fn prepare(path: &Path) -> Result<(), String> {
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(parent).map_err(|e| format!("{}: {e}", parent.display()))?;
    }
    Ok(())
}

pub(crate) fn wav(r: &FeelReport, path: &Path) -> Result<usize, String> {
    if r.samples.is_empty() {
        return Err("#FEEL! no modal impulse to export".into());
    }
    prepare(path)?;
    write_wav_file(path, &r.samples, r.sample_rate_hz)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(r.wav_bytes.len())
}

pub(crate) fn package(
    r: &PackagingReport,
    carton: Option<&Path>,
    foam: Option<&Path>,
    step: Option<&Path>,
) -> Result<(), String> {
    let cradle = r.cradle.as_ref().ok_or_else(|| r.diagnostics.join("\n"))?;
    if let Some(p) = step {
        let source =
            parts_geom::brep_to_step_string(std::slice::from_ref(&cradle.solid), "Foam cradle")?;
        write_output_file(p, source.as_bytes())?;
    }
    if let Some(p) = carton {
        write_output_file(p, r.fefco_dxf.as_bytes())?;
    }
    if let Some(p) = foam {
        write_output_file(p, r.foam_dxf.as_bytes())?;
    }
    Ok(())
}

pub(super) fn run(verb: &str, args: &V4Args) -> V4Result {
    let input = super::resolve_model_disk_path(&args.file).and_then(|p| p.canonicalize().ok());
    let mut outputs = std::collections::BTreeSet::new();
    for flag in [
        "--emit",
        "--wav",
        "--stl",
        "--dxf",
        "--foam-dxf",
        "--cradle-step",
    ] {
        if let Some(path) = args.get(flag) {
            let path = Path::new(path);
            let resolved = path.canonicalize().unwrap_or_else(|_| path.to_owned());
            if Some(&resolved) == input.as_ref() || !outputs.insert(resolved) {
                return Err("output paths must be distinct from the input and each other".into());
            }
        }
    }
    if matches!(verb, "linkage" | "meta" | "clone") {
        return generators::run(verb, args);
    }
    let (doc, mesh, _) = load_model_for_cli(&args.file, &Default::default())?;
    let i = Inputs::new(&doc, &mesh, args)?;
    match verb {
        "comply" => i.comply()?.finish(),
        "feel" => {
            let mut a = i.feel()?;
            if let Some(path) = args.get("--wav")
                && !a.report.samples.is_empty()
            {
                a.data["wav_bytes"] = json!(wav(&a.report, Path::new(path))?);
                a.data["wav"] = json!(path);
            }
            a.finish()
        }
        "ergo" => i.ergo()?.finish(),
        "env" => i.env()?.finish(),
        "pack" => {
            let mut a = i.pack()?;
            if a.report.cradle.is_some() {
                let [carton, foam, step] =
                    ["--dxf", "--foam-dxf", "--cradle-step"].map(|f| args.get(f).map(Path::new));
                package(&a.report, carton, foam, step)?;
                a.data["dxf"] = json!(carton);
                a.data["foam_dxf"] = json!(foam);
                a.data["cradle_step"] = json!(step);
            }
            a.finish()
        }
        "metal-fab" => i.metal()?.finish(),
        "repair" => i.repair()?.finish(),
        "lca" => i.lca()?.finish(),
        _ => Err(format!("unknown command {verb}")),
    }
}
