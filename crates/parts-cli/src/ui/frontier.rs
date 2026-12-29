//! The six frontier lenses, their readouts, and the learned preview.
//!
//! Most of these solvers fill in whatever a file leaves out. A result that stands on such a default
//! says "Assumed" and never wears a pass, and a learned estimate never stands in for a check.

use super::controls::{
    Glyph, floating_solid, glyph, quiet_button, sans_width, severity_color, severity_glyph,
};
use super::overlays::LabReadout;
use super::sidebar::Process;
use super::words::{plural, typographic};
use super::{Frame, META, META_STRONG, MONO_ADVANCE, MONO_SMALL};
use crate::state::AppState;
use crate::theme::Palette;
use parts_proof::Severity;
use parts_sim::{
    battery::BatteryPackReport,
    durability::{DurabilityReport, MoistureMaterial, MoistureSpec},
    em_fdtd::class_b_limits_dbuv_m,
    surrogate::{SURROGATE_OOD, SurrogateTrainSpec},
};
use parts_view::RenderMode;
use rune::{El, el, row, text};

/// Which frontier analyses this model gives a reason to run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) struct Relevance {
    pub(super) battery: bool,
    pub(super) seal: bool,
    pub(super) mach: bool,
    pub(super) em: bool,
    pub(super) impact: bool,
    pub(super) life: bool,
}

pub(super) fn relevance(s: &AppState) -> Relevance {
    let declared = s.v6_declarations();
    let parts = &s.mesh.parts;
    let has = |raw: &str, words: &[&str]| {
        raw.split(|c: char| !c.is_alphanumeric())
            .any(|word| words.iter().any(|w| word.eq_ignore_ascii_case(w)))
    };
    let named =
        |words: &[&str]| has(&s.doc.title, words) || parts.iter().any(|p| has(&p.name, words));
    let made_of = |words: &[&str]| parts.iter().any(|p| has(&p.material, words));

    let printed = parts.iter().any(|part| {
        matches!(
            Process::of_part_in_doc(part, &s.doc),
            Process::Print | Process::Tpms
        )
    });
    let board = !s.doc.boards.is_empty()
        || parts
            .iter()
            .any(|part| Process::of_part_in_doc(part, &s.doc) == Process::Pcb);
    let housing = has(&s.doc.title, &["enclosure", "pod"]);
    // A gasket keeps nothing out of a box with a hole in it.
    let open = || {
        !s.doc.fans.is_empty()
            || s.mesh.faces.iter().any(|face| {
                face.path.split(|c: char| !c.is_alphanumeric()).any(|w| {
                    ["vent", "duct"]
                        .iter()
                        .any(|open| w.eq_ignore_ascii_case(open))
                })
            })
    };
    Relevance {
        battery: declared.battery.is_some()
            || made_of(&["nmc", "nca", "lfp", "lipo", "21700", "18650"]),
        seal: declared.multiphase.is_some()
            || named(&["gasket", "seal", "seals", "oring"])
            || housing && !open(),
        mach: declared.compressible.is_some()
            || named(&["nozzle", "aerospike", "supersonic", "duct", "ducted"]),
        em: declared.em.is_some() || board || has(&s.doc.title, &["enclosure"]),
        impact: declared.mpm.is_some() || printed,
        life: declared.durability.is_some() || printed,
    }
}

/// A result judged on what it stands on: a fault in an assumed scenario is a warning, and an
/// assumed scenario without one proves nothing.
fn judge(fault: bool, declared: bool) -> Option<Severity> {
    match (fault, declared) {
        (true, true) => Some(Severity::Fail),
        (true, false) => Some(Severity::Warn),
        (false, true) => Some(Severity::Pass),
        (false, false) => None,
    }
}

/// The `#CODE!` tags in a list of solver notes, each once. `#APPROX!` only says how the result was
/// reached, so it stays in the tooltip.
fn codes<'a>(notes: impl Iterator<Item = &'a str>) -> Vec<&'a str> {
    let mut out: Vec<&str> = Vec::new();
    for note in notes {
        let code = note.split_whitespace().next().unwrap_or_default();
        if code.starts_with('#') && code != "#APPROX!" && !out.contains(&code) {
            out.push(code);
        }
    }
    out
}

const NO_BLOCK: &str = "The file declares none of this, so the solver's defaults stand in";

/// What the frontier overlay on screen came to, in one line.
pub(super) fn frontier_readout(s: &AppState) -> Option<LabReadout> {
    if let Some(err) = &s.preview_error {
        let first = err.lines().next().unwrap_or(err);
        return Some(LabReadout {
            severity: Some(Severity::Warn),
            figures: if first.starts_with("no valid") {
                "No result for this mesh".to_string()
            } else {
                typographic(first)
            },
            note: None,
            help: err.clone(),
        });
    }
    match s.render_mode() {
        RenderMode::EmField => em_readout(s),
        RenderMode::MpmDamage => impact_readout(s),
        RenderMode::MultiphaseSeal => seal_readout(s),
        RenderMode::BatteryThermal => battery_readout(s),
        RenderMode::CompressibleMach => mach_readout(s),
        RenderMode::DurabilityRisk => life_readout(s),
        _ => None,
    }
}

fn em_readout(s: &AppState) -> Option<LabReadout> {
    let report = s.v6_em_report.as_ref()?;
    let pattern = report.radiation.as_ref()?;
    let declared = s.v6_declarations().em.is_some();
    let codes = codes(report.diagnostics.iter().map(String::as_str));
    let leaks = codes.contains(&"#EMI_LEAK!");
    let mut figures = format!(
        "{:.1} dBµV/m at 3 m · {:.0} MHz",
        pattern.peak_3m_dbuv_m,
        pattern.frequency_hz / 1e6
    );
    if leaks {
        figures = format!("#EMI_LEAK! {figures}");
    }
    if let Some(limits) = class_b_limits_dbuv_m(pattern.frequency_hz) {
        figures += &format!(" · limit {:.0}", limits[0].min(limits[1]));
    }
    // The feed point is always picked by the solver, so staying under the limit proves nothing.
    let severity = judge(leaks, declared).filter(|sev| *sev != Severity::Pass);
    Some(LabReadout {
        severity,
        figures,
        note: Some("Assumed source".to_string()),
        help: format!(
            "Peak field against the Class B limits, from a source the solver placed itself on a \
             {:.1} mm grid. It compares designs. It is not an emissions test",
            report.cell_mm
        ),
    })
}

fn impact_readout(s: &AppState) -> Option<LabReadout> {
    let report = s.v6_mpm_report.as_ref()?;
    let block = s.v6_declarations().mpm.as_ref();
    let material = block.and_then(|b| b.material.as_deref());
    let height = block.and_then(|b| b.drop_height_m).unwrap_or(64.0 / 19.62);
    let codes = codes(report.diagnostics.iter().copied());
    let cracked = report.fractured_particles;
    let mut facts: Vec<String> = codes.iter().map(|code| code.to_string()).collect();
    facts.push(format!("Peak damage {:.0}%", report.peak_damage * 100.0));
    facts.push(format!(
        "{cracked} of {} {} cracked",
        report.particles.len(),
        plural(report.particles.len(), "sample", "samples")
    ));
    Some(LabReadout {
        severity: judge(!codes.is_empty() || cracked > 0, material.is_some()),
        figures: facts.join(" · "),
        note: Some(match material {
            Some(_) => format!("{height:.1} m drop"),
            None => format!("Assumed soft rubber, {height:.1} m drop"),
        }),
        help: format!(
            "The first {:.0} ms of a flat drop. {}",
            report.elapsed_s * 1000.0,
            if material.is_some() {
                "Samples are points in the solid, not single cracks"
            } else {
                "The part's own material is not used until the file has an `mpm` block that names one"
            }
        ),
    })
}

fn seal_readout(s: &AppState) -> Option<LabReadout> {
    let report = s.v6_multiphase_report.as_ref()?;
    let (seal, plate) = (report.seal.as_ref()?, report.plate.as_ref()?);
    let block = s.v6_declarations().multiphase.as_ref();
    let codes = codes(report.diagnostics.iter().map(String::as_str));
    let mut facts: Vec<String> = codes.iter().map(|code| code.to_string()).collect();
    facts.push(format!("Squeeze {:.1}%", seal.min_squeeze * 100.0));
    facts.push(format!("needs {:.1}%", seal.required_squeeze * 100.0));
    // Without a declared heat load the cold plate is not part of this model.
    if block.is_some_and(|b| b.heat_w.is_some()) {
        facts.push(format!("Cold plate {:.0} °C", plate.max_wall_k - 273.15));
    }
    let depth = block.and_then(|b| b.depth_m).unwrap_or(1.0);
    let rating = block
        .and_then(|b| b.ip_rating.as_deref())
        .unwrap_or("ip67")
        .to_uppercase();
    Some(LabReadout {
        severity: judge(!codes.is_empty(), block.is_some()),
        figures: facts.join(" · "),
        note: Some(if block.is_some() {
            format!("{rating} at {depth} m")
        } else {
            "Assumed IP67 O-ring".to_string()
        }),
        help: if block.is_some() {
            "Gasket squeeze midway between two bolts, and the hottest point of the cold plate. \
             Colours follow the coolant from inlet to outlet as it turns to steam, laid over the \
             whole model. The figures use the values in the `multiphase` block, not the sliders. \
             Other openings in the housing are not checked"
                .to_string()
        } else {
            format!("{NO_BLOCK}: a 240 mm O-ring under 1 m of water")
        },
    })
}

/// The battery's result in a few facts, the one a short line gives up last coming first.
fn battery_facts(report: &BatteryPackReport) -> (bool, Vec<String>) {
    let codes = codes(report.diagnostics.iter().map(String::as_str));
    let mut facts: Vec<String> = codes.iter().map(|code| code.to_string()).collect();
    if let Some(run) = &report.propagation {
        facts.push(match run.propagation_delay_s {
            Some(delay) => format!("Spreads in {delay:.0} s"),
            None => format!("Contained {:.0} min", run.window_s / 60.0),
        });
    }
    if let Some(swell) = &report.swelling {
        facts.push(format!("swell {:.2} mm", swell.stack_expansion_mm));
    }
    if let Some(peak) = report.propagation.as_ref().and_then(|r| r.neighbor_peak_c) {
        facts.push(format!("{peak:.0} °C"));
    }
    (!codes.is_empty(), facts)
}

fn battery_help(s: &AppState) -> String {
    let block = s.v6_declarations().battery.as_ref();
    let cycles = block.and_then(|b| b.cycles).unwrap_or(1000);
    format!(
        "One cell is forced into runaway: how long the others hold, how far the stack swells in \
         {cycles} cycles, and the hottest neighbour. {}",
        if block.is_some() {
            "The figures use the values in the `battery` block, not the sliders"
        } else {
            NO_BLOCK
        }
    )
}

fn battery_readout(s: &AppState) -> Option<LabReadout> {
    let report = s.v6_battery_report.as_ref()?;
    let block = s.v6_declarations().battery.as_ref();
    let (fault, mut facts) = battery_facts(report);
    if let Some(peak) = facts.last_mut().filter(|fact| fact.ends_with("°C")) {
        *peak = format!("Next cell {peak}");
    }
    let barrier = block.and_then(|b| {
        let name = b.barrier.as_deref()?.replace('_', " ");
        Some(format!("{} mm {name}, as declared", b.barrier_mm?))
    });
    Some(LabReadout {
        severity: judge(fault, block.is_some()),
        figures: facts.join(" · ").replace("· swell", "· Swell"),
        note: Some(match (block, barrier) {
            (Some(_), Some(barrier)) => barrier,
            (Some(_), None) => "Barrier assumed".to_string(),
            (None, _) => "Assumed NMC-811 pack".to_string(),
        }),
        help: format!(
            "{}. Colours are blended across the module's outline, not solved part by part",
            battery_help(s)
        ),
    })
}

fn mach_readout(s: &AppState) -> Option<LabReadout> {
    let report = s.v6_compressible_report.as_ref()?;
    let declared = s.v6_declarations().compressible.is_some();
    let codes = codes(report.diagnostics.iter().map(String::as_str));
    let mut facts = vec![format!("Peak Mach {:.2}", report.peak_mach)];
    // A choked throat is how a nozzle is meant to run. A shock costs pressure.
    for code in &codes {
        facts.push(match *code {
            "#CHOKED!" => "#CHOKED! at the throat".to_string(),
            "#SHOCK!" => format!("#SHOCK! +{:.0} kPa", report.shock_pressure_jump_pa / 1000.0),
            other => other.to_string(),
        });
    }
    facts.push(format!("{:.2} kg/s", report.mass_flow_kg_s));
    let fault = codes.iter().any(|code| *code != "#CHOKED!");
    Some(LabReadout {
        // The flow domain is prescribed, never read from the solid, so it cannot pass the solid.
        severity: judge(fault, declared).filter(|sev| *sev != Severity::Pass),
        figures: facts.join(" · "),
        note: Some(if declared {
            "Prescribed flow".to_string()
        } else {
            "Assumed air nozzle".to_string()
        }),
        help: if declared {
            "Flow through the nozzle in the `compressible` block, laid over the model from bottom \
             to top. It does not follow the solid's own walls"
        } else {
            "Air at 10 bar and 600 K through a nozzle that doubles in area, laid over the model \
             from bottom to top. Add a `compressible` block for the real one"
        }
        .to_string(),
    })
}

/// `−11%`, with a real minus sign and no decimals a screening estimate has not earned.
fn loss(fraction: f64) -> String {
    format!("−{:.0}%", fraction * 100.0)
}

fn moisture_facts(report: &DurabilityReport) -> Option<Vec<String>> {
    let wet = report.moisture.as_ref()?;
    Some(if wet.modulus_loss < 0.005 {
        vec!["No loss from moisture".to_string()]
    } else {
        vec![
            format!("{} stiffness", loss(wet.modulus_loss)),
            format!("+{:.2}% size", wet.linear_swelling * 100.0),
        ]
    })
}

fn humidity(s: &AppState) -> f64 {
    let block = s.v6_declarations().durability.as_ref();
    block
        .and_then(|b| b.rh_pct)
        .unwrap_or(MoistureSpec::default().rh_percent)
}

fn life_help(s: &AppState, report: &DurabilityReport) -> String {
    let mut help = format!(
        "Ten years at {:.0}% humidity, on the file's main material, {}",
        humidity(s),
        s.doc.material
    );
    if s.v6_declarations().durability.is_none() {
        help += &format!(". {NO_BLOCK}");
    }
    for note in &report.diagnostics {
        help += &format!(". {} {}", note.code, note.message);
    }
    help
}

/// The life facts, codes first. A layup nobody declared cannot delaminate, so its code only counts
/// where `layup` says that the laminate is made up.
fn life_facts(s: &AppState, report: &DurabilityReport, layup: bool) -> (bool, Vec<String>) {
    let declared = s.v6_declarations().durability.as_ref();
    let mut codes = codes(report.diagnostics.iter().map(|note| note.code.as_str()));
    if !layup && declared.is_none_or(|b| b.layup.is_none()) {
        codes.retain(|code| *code != "#DELAM!");
    }
    let mut fault = !codes.is_empty();
    let mut facts: Vec<String> = codes.iter().map(|code| code.to_string()).collect();
    match moisture_facts(report) {
        Some(wet) => facts.extend(wet),
        None => {
            fault = true;
            facts.push(format!("#APPROX! No moisture data for {}", s.doc.material));
        }
    }
    let years = report.fatigue.as_ref().map(|f| f.remaining_life_years);
    if let (true, Some(years)) = (declared.is_some(), years) {
        facts.push(match years {
            Some(years) if years < 100.0 => format!("fatigue {years:.0} yr"),
            _ => "fatigue over 100 yr".to_string(),
        });
    }
    (fault, facts)
}

fn life_readout(s: &AppState) -> Option<LabReadout> {
    let report = s.v6_durability_report.as_ref()?;
    let block = s.v6_declarations().durability.as_ref();
    let (fault, facts) = life_facts(s, report, true);
    let layup = report.laminate.is_some() && block.is_none_or(|b| b.layup.is_none());
    Some(LabReadout {
        severity: judge(
            fault,
            block.is_some() && !layup && report.moisture.is_some(),
        ),
        figures: facts.join(" · "),
        note: match (block.is_some(), layup) {
            (true, false) => None,
            (true, true) => Some("Assumed layup".to_string()),
            (false, true) => Some("Assumed load and layup".to_string()),
            (false, false) => Some("Assumed load".to_string()),
        },
        help: life_help(s, report),
    })
}

type Rgb = [u8; 3];

/// The colour key of a frontier lens. The swatches match `field_color` in the viewport shader; two
/// colours are a ramp. `None` where there is no result to explain.
pub(super) fn legend_entries(s: &AppState) -> Option<&'static [(&'static str, Rgb, Option<Rgb>)]> {
    Some(match s.render_mode() {
        RenderMode::EmField if s.v6_em_report.is_some() => &[
            ("Weak", [48, 18, 107], None),
            ("Mid", [5, 232, 255], None),
            ("Strong", [252, 15, 176], None),
            ("Peak", [255, 237, 255], None),
        ],
        RenderMode::MpmDamage if s.v6_mpm_report.is_some() => &[
            ("Intact", [99, 128, 153], None),
            ("Yielding", [255, 168, 20], None),
            ("Cracked", [245, 5, 41], None),
        ],
        RenderMode::MultiphaseSeal if s.v6_multiphase_report.is_some() => &[
            ("Wet", [5, 156, 92], None),
            ("Boiling", [5, 227, 245], None),
            ("Steam or leak", [255, 64, 51], None),
        ],
        RenderMode::BatteryThermal if s.v6_battery_report.is_some() => &[
            ("Low", [31, 59, 97], Some([98, 90, 71])),
            ("Raised", [255, 161, 10], None),
            ("High", [255, 18, 5], None),
            ("Peak risk", [255, 245, 212], None),
        ],
        RenderMode::CompressibleMach if s.v6_compressible_report.is_some() => &[
            ("Subsonic", [10, 26, 74], Some([3, 186, 150])),
            ("Mach 1", [84, 255, 242], None),
            ("Supersonic", [255, 199, 23], Some([247, 10, 150])),
        ],
        RenderMode::DurabilityRisk if s.v6_durability_report.is_some() => &[
            ("Low risk", [84, 130, 115], None),
            ("Raised", [214, 145, 51], None),
            ("High", [194, 8, 33], None),
        ],
        _ => return None,
    })
}

/// One line on the Try It bench.
pub(super) struct BenchLine {
    key: &'static str,
    label: &'static str,
    pub(super) severity: Option<Severity>,
    pub(super) facts: Vec<String>,
    help: String,
}

/// Only for a file that declares its battery.
pub(super) fn battery_line(s: &AppState) -> Option<BenchLine> {
    s.v6_declarations().battery.as_ref()?;
    let (severity, facts, help) = match s.v6_battery_bench() {
        Ok(report) => {
            let (fault, facts) = battery_facts(report);
            (judge(fault, true), facts, battery_help(s))
        }
        Err(why) => (
            Some(Severity::Warn),
            vec!["Not solved".to_string()],
            why.to_string(),
        ),
    };
    Some(BenchLine {
        key: "try_battery_line",
        label: "Battery",
        severity,
        facts,
        help,
    })
}

/// For a file that declares its service life, or is made of a nylon, which drinks water.
pub(super) fn life_line(s: &AppState) -> Option<BenchLine> {
    use MoistureMaterial::{Pa6, Pa12, Pa12Cf};
    let declared = s.v6_declarations().durability.is_some();
    let thirsty = matches!(
        MoistureMaterial::from_name(&s.doc.material),
        Some(Pa6 | Pa12 | Pa12Cf)
    );
    if !declared && !thirsty {
        return None;
    }
    let (severity, facts, help) = match s.v6_durability_bench() {
        Ok(report) => {
            let (fault, mut facts) = life_facts(s, report, false);
            facts.push(format!("{:.0}% RH", humidity(s)));
            (judge(fault, declared), facts, life_help(s, report))
        }
        Err(why) => (
            Some(Severity::Warn),
            vec!["Not solved".to_string()],
            why.to_string(),
        ),
    };
    Some(BenchLine {
        key: "try_life_line",
        label: "10 years",
        severity,
        facts,
        help,
    })
}

impl BenchLine {
    pub(super) fn view(self, p: &Palette, frame: Frame) -> El {
        let room = frame.bench_w() - 2.0 * frame.summary_pad();
        let budget = room - sans_width(self.label, META.size) - 12.0;
        let width = |facts: &[String]| {
            facts.join(" · ").chars().count() as f32 * MONO_SMALL.size * MONO_ADVANCE
        };
        let mut facts = self.facts;
        while facts.len() > 1 && width(&facts) > budget {
            facts.pop();
        }
        row()
            .key(self.key)
            .w_full()
            .gap(8.0)
            .items_baseline()
            .justify_between()
            .help(self.help)
            .child(text(self.label).font(META).color(p.text_dim))
            .child(
                text(facts.join(" · "))
                    .font(MONO_SMALL)
                    .color(match self.severity {
                        None => p.text_muted,
                        Some(Severity::Pass) => p.text,
                        Some(severity) => severity_color(severity, p),
                    }),
            )
    }
}

/// Where the learned preview stands, in the words its button wears.
pub(super) struct PreviewStatus {
    pub(super) words: String,
    /// Only ever a warning: an estimate has nothing to pass.
    pub(super) warns: bool,
    pub(super) on: bool,
    help: String,
}

/// Every variant is built and solved once, so the last rebuild says how long that takes.
fn training_wait(s: &AppState) -> Option<String> {
    let spec = SurrogateTrainSpec::default();
    let block = s.v6_declarations().surrogate.as_ref();
    let train = block.and_then(|b| b.samples).unwrap_or(spec.train_samples);
    let variants = train + spec.calibration_samples + spec.validation_samples;
    let seconds = f64::from(s.rebuild_ms) * variants as f64 / 1000.0;
    match seconds {
        s if s < 5.0 => None,
        s if s < 90.0 => Some(format!("~{:.0} s", (s / 5.0).ceil() * 5.0)),
        s => Some(format!("~{:.0} min", (s / 60.0).ceil())),
    }
}

pub(super) fn preview_status(s: &AppState) -> Option<PreviewStatus> {
    // Nothing to learn from without a parameter that moves.
    if !s.doc.params.iter().any(|spec| spec.max > spec.min) {
        return None;
    }
    let Some(model) = &s.v6_surrogate else {
        let wait = training_wait(s);
        return Some(PreviewStatus {
            words: wait.as_ref().map_or_else(
                || "Train preview".to_string(),
                |wait| format!("Train preview · {wait}"),
            ),
            warns: false,
            on: false,
            help: "Learn this model from its own variants, so dragging a parameter answers at \
                   once. It runs on this computer, and the window waits until it is done"
                .to_string(),
        });
    };
    if !s.v6_surrogate_enabled {
        return Some(PreviewStatus {
            words: "Fast preview · off".to_string(),
            warns: false,
            on: false,
            help: "Every parameter step is solved exactly. Press to preview while you drag"
                .to_string(),
        });
    }
    let pending = s.v6_drag_pending();
    let error = model.validation.globals;
    let help = format!(
        "An estimate while you drag a parameter in View, then the exact result when you stop. On \
         {} held-out variants it missed the safety factor by {:.1}% and the mass by {:.1}%. \
         Colours and checks keep the last exact result",
        model.validation.designs,
        error.safety_factor_xy.max(error.safety_factor_z) * 100.0,
        error.mass_g * 100.0
    );
    let prediction = s.v6_surrogate_pred.as_ref();
    let estimate = prediction.and_then(|pred| pred.globals);
    let out = prediction.is_some_and(|pred| pred.ood_triggered || pred.requires_exact_verify);
    let (words, warns) = match (out, pending, estimate) {
        (true, true, _) => (format!("{SURROGATE_OOD} · Verifying exact…"), true),
        (true, false, _) => (format!("{SURROGATE_OOD} · Exact result shown"), true),
        (false, true, Some(guess)) => {
            let factor = guess.safety_factor_xy.min(guess.safety_factor_z);
            let factor = if factor > 99.0 {
                "SF over 99".to_string()
            } else {
                format!("SF ≈ {factor:.1}")
            };
            (
                format!("Previewing… {factor} · ≈ {:.1} g", guess.mass_g),
                false,
            )
        }
        (false, true, None) => ("Previewing…".to_string(), false),
        (false, false, _) => {
            let micros = prediction.map_or(0, |pred| pred.latency_us);
            let took = if micros < 1000 {
                "<1 ms".to_string()
            } else {
                format!("{} ms", micros.div_ceil(1000))
            };
            (format!("Fast preview · {took}"), false)
        }
    };
    Some(PreviewStatus {
        words,
        warns,
        on: true,
        help: if out {
            format!(
                "These values lie outside what the preview learned, so it gives no estimate. {help}"
            )
        } else {
            help
        },
    })
}

/// Trains the preview the first time, then switches it on and off.
fn press_preview(s: &mut AppState) {
    if s.v6_surrogate.is_none() {
        s.status_toast = Some(match s.train_v6_surrogate() {
            Ok(()) => "Preview trained. Drag a parameter in View".to_string(),
            Err(why) => why,
        });
        return;
    }
    s.v6_surrogate_enabled = !s.v6_surrogate_enabled;
    // Also forgets the estimate when switched off. A drag in progress is still solved exactly.
    s.predict_v6_surrogate();
}

/// The switch for the learned preview, and everything it has to say.
pub(super) fn preview_pill(s: &AppState, p: &Palette) -> Option<El> {
    let status = preview_status(s)?;
    let mark = if status.warns {
        severity_glyph(Severity::Warn, 12.0, p)
    } else if s.v6_surrogate.is_none() {
        glyph(Glyph::Plus, 11.0, p.text_dim)
    } else {
        // A lamp, lit or not. A check mark here would read as a verdict.
        let lamp = el().size(6.0, 6.0).radius(3.0);
        if status.on {
            lamp.fill(p.accent)
        } else {
            lamp.border(1.0, p.text_dim)
        }
    };
    let ink = if status.on { p.text } else { p.text_muted };
    let button = quiet_button("btn_surrogate", p)
        .h(26.0)
        .px(9.0)
        .gap(7.0)
        .label(status.words.clone())
        .help(status.help)
        .on_press(press_preview)
        .child(mark)
        .child(
            text(status.words)
                .font(META_STRONG.features("'tnum' 1"))
                .color(ink),
        );
    let pill = row()
        .key("surrogate_pill")
        .h(30.0)
        .px(2.0)
        .items_center()
        .radius(p.rounded(1.4))
        .child(button);
    Some(floating_solid(pill, p))
}
