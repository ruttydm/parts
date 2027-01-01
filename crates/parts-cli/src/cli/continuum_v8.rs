#![forbid(unsafe_code)]
//! One set of typed assessments for the CLI, MCP, Studio and gallery.
mod fields;
mod frontiers;
mod mechanics;

use super::{V4Args, V4Output, V4Result, load_model_for_cli};
use parts_geom::SceneMesh;
use parts_lang::{PartDoc, V8Declarations, parse_v8_declarations};
use serde_json::{Value, json};

pub(crate) struct Inputs<'a> {
    mesh: &'a SceneMesh,
    args: &'a V4Args,
    decl: V8Declarations,
}

pub(crate) struct Assessment<T> {
    pub report: T,
    data: Value,
}

type ResultOf<T> = Result<Assessment<T>, String>;

impl<T> Assessment<T> {
    // Keep dense vertex fields, FFT grids and view matrices in the typed report.
    fn new(report: T, mut data: Value, metrics: Value) -> Self {
        data["metrics"] = metrics;
        for d in data["diagnostics"].as_array_mut().unwrap() {
            if let Some(text) = d.as_str() {
                let (code, message) = text.split_once(' ').unwrap_or_else(|| {
                    (
                        text,
                        super::schema::diagnostic_meaning(text).unwrap_or(text),
                    )
                });
                *d = json!({"code":code,"message":message});
            }
        }
        Self { report, data }
    }

    fn require(&mut self, satisfied: bool, code: &str, message: String) {
        if !satisfied {
            self.data["diagnostics"]
                .as_array_mut()
                .unwrap()
                .push(json!({
                    "code":code, "message":message
                }));
        }
    }

    pub fn summary(&self) -> String {
        let mut values = self.data["metrics"]
            .as_object()
            .unwrap()
            .iter()
            .filter_map(|(key, v)| {
                let n = v.as_f64()?;
                Some(match key.as_str() {
                    "buckle_sf" => format!("Buckling SF {n:.2}"),
                    "whirl_margin_pct" => format!("Whirl margin {n:.1}%"),
                    "drawbar_pull_n" => format!("Drawbar {n:.2} N"),
                    "sinkage_ratio" => format!("Sinkage {:.1}%", n * 100.),
                    "flow_kg_s" => format!("Flow {n:.3} kg/s"),
                    "discharged" => format!("{n:.0} grains"),
                    "ehl_lambda" => format!("Film λ {n:.2}"),
                    "l10_h" => format!("L10 {n:.0} h"),
                    "gear_sf" => format!("Gear SF {n:.2}"),
                    "rms_g" => format!("{n:.2} g RMS"),
                    "damage" => format!("Damage {n:.2e}"),
                    "t_min_c" => format!("Cold {n:.1} °C"),
                    "t_max_c" => format!("Hot {n:.1} °C"),
                    "peak_b_t" => format!("Peak {n:.3} T"),
                    "eddy_power_w" => format!("Eddy loss {n:.2e} W"),
                    "strehl" => format!("Strehl {n:.3}"),
                    "clear_area_mm2" => format!("Clear {n:.1} mm²"),
                    "thrust_n" => format!("Thrust {:.2} mN", n * 1000.),
                    "isp_s" => format!("Isp {n:.0} s"),
                    "sputter_life_h" => format!("Grid {n:.2e} h"),
                    "contained_fraction" => format!("Contained {:.1}%", n * 100.),
                    "trapped_fraction" => format!("Trapped {:.1}%", n * 100.),
                    "knudsen" => format!("Kn {n:.2e}"),
                    "heat_w_m2" => format!("Heat {n:.2e} W/m²"),
                    _ => format!("{key} {n:.2}"),
                })
            })
            .collect::<Vec<_>>();
        if values.is_empty() {
            values.push("No measurement".into());
        }
        if self.data["diagnostics"][0].is_object() {
            values.push("review".into());
        }
        values.join(" · ")
    }

    fn finish(mut self) -> V4Output {
        let mut text = self.summary();
        let diagnostics = self.data["diagnostics"].as_array().unwrap();
        for d in diagnostics {
            let code = d["code"].as_str().unwrap_or_default();
            text.push_str(&format!("\n{code}"));
            if let Some(msg) = d["message"].as_str().filter(|s| *s != code) {
                text.push_str(&format!(" {msg}"));
            }
        }
        let passed = diagnostics.is_empty();
        self.data["passed"] = json!(passed);
        V4Output::new(self.data, text, !passed)
    }
}

impl<'a> Inputs<'a> {
    pub fn new(doc: &PartDoc, mesh: &'a SceneMesh, args: &'a V4Args) -> Result<Self, String> {
        let decl = parse_v8_declarations(&doc.source);
        let errors = decl
            .errors
            .iter()
            .chain(&doc.unit_errors)
            .chain(&doc.ref_errors)
            .cloned()
            .collect::<Vec<_>>();
        if !errors.is_empty() {
            return Err(errors.join("\n"));
        }
        Ok(Self { mesh, args, decl })
    }

    fn select<'b>(&'b self, key: &str, declared: Option<&'b str>, default: &'b str) -> &'b str {
        self.args.get(key).or(declared).unwrap_or(default)
    }

    fn positive(&self, key: &str, default: f64) -> Result<f64, String> {
        let n = self.args.number(key, default)?;
        if n == 0. {
            return Err(format!("{key} must be positive"));
        }
        Ok(n)
    }

    fn has(&self, prefix: &str) -> bool {
        self.mesh.parts.iter().any(|p| p.name.starts_with(prefix))
    }

    fn analyze(&self, verb: &str) -> V4Result {
        Ok(match verb {
            "buckle" => self.stability()?.finish(),
            "dem" => self.dem()?.finish(),
            "tribology" => self.tribology()?.finish(),
            "vibe" => self.vibro()?.finish(),
            "rad" => self.radiation()?.finish(),
            "mag" => self.magneto()?.finish(),
            "wave-optics" => self.wave_optics()?.finish(),
            "plasma" => self.plasma()?.finish(),
            _ => return Err(format!("unknown command {verb}")),
        })
    }
}

pub(super) fn run(verb: &str, args: &V4Args) -> V4Result {
    if verb == "frontiers-verify" {
        return frontiers::verify(args);
    }
    let (doc, mesh, _) = load_model_for_cli(&args.file, &Default::default())?;
    Inputs::new(&doc, &mesh, args)?.analyze(verb)
}
