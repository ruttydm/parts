//! The continuum and aerospace screens: four lenses on the model and one quiet row in Try It.
//!
//! These solvers know little of the real duty: a file rarely names its orbit, its oil or its
//! current. What is filled in is named, a limit that is passed asks for a person, and a screen
//! without a fault only ever shows its figures. It never wears a pass.

use super::controls::{Glyph, glyph, sans_width, severity_glyph};
use super::lifecycle::{KeyEntry, not_assessed};
use super::overlays::LabReadout;
use super::viewport::{Group, Lens};
use super::words::{capitalised, plural, thousands, typographic};
use super::{Frame, META, META_NUM};
use crate::state::AppState;
use crate::theme::Palette;
use parts_geom::PartKind;
use parts_lang::{V8Declarations, V8MustRule, parse_v8_declarations};
use parts_proof::Severity;
use parts_sim::{
    dem::DemSpec, magneto::MagnetoSpec, stability::StabilitySpec, tribology::TribologySpec,
};
use parts_view::RenderMode;
use rune::{Color, El, col, row, text};

pub(super) fn supports(mode: RenderMode) -> bool {
    crate::state::continuum::supports(mode)
}

fn declared(s: &AppState) -> V8Declarations {
    parse_v8_declarations(&s.doc.source)
}

/// Whether the title, the file's name or a part's name has one of these words in it.
fn named(s: &AppState, words: &[&str]) -> bool {
    let has = |raw: &str| {
        raw.split(|c: char| !c.is_alphanumeric())
            .any(|word| words.iter().any(|w| word.eq_ignore_ascii_case(w)))
    };
    let stem = s.doc.source_path.as_ref().and_then(|path| path.file_stem());
    has(&s.doc.title)
        || stem.and_then(|stem| stem.to_str()).is_some_and(has)
        || s.mesh.parts.iter().any(|part| has(&part.name))
}

/// A gear or a bearing, by the names the solver finds its contacts with. Under any other name the
/// lens would open on nothing.
pub(super) fn has_contact(s: &AppState) -> bool {
    const GEARS: [&str; 4] = ["gear", "pinion", "planet", "sun"];
    s.mesh.parts.iter().any(|part| {
        let name = part.name.to_ascii_lowercase();
        let bought = matches!(&part.kind, PartKind::Bought { sku }
            if sku.contains("608-2rs") || sku.contains("61804-2rs"));
        bought
            || name
                .split(|c: char| !c.is_ascii_alphanumeric())
                .any(|word| GEARS.contains(&word))
            || matches!(name.as_str(), "drive_knob" | "bearing")
            || name.starts_with("bearing_6")
            || name.ends_with("_race")
    })
}

/// The part the magnetic solver would take, in its own order of preference.
fn magnetic_part(s: &AppState) -> Option<&'static str> {
    ["tf_pack", "rotor", "stator", "core", "keeper", "lid_magnet"]
        .into_iter()
        .find(|key| s.mesh.parts.iter().any(|part| part.name.starts_with(key)))
}

/// A part the solver can take, in a model that has magnetism in it. A `core_frame` of carbon is
/// not a motor.
pub(super) fn has_magnetics(s: &AppState) -> bool {
    const WORDS: [&str; 12] = [
        "motor", "motors", "rotor", "stator", "coil", "coils", "winding", "solenoid", "magnet",
        "magnets", "tokamak", "bldc",
    ];
    magnetic_part(s).is_some()
        && (!s.doc.magnets.is_empty() || !s.doc.motors.is_empty() || named(s, &WORDS))
}

pub(super) fn flies_in_vacuum(s: &AppState) -> bool {
    named(
        s,
        &[
            "cubesat",
            "satellite",
            "spacecraft",
            "orbiter",
            "orbital",
            "lander",
            "lunar",
            "rocket",
            "thruster",
            "aerospike",
            "vacuum",
        ],
    )
}

fn has_rotor(s: &AppState) -> bool {
    named(
        s,
        &[
            "rotor",
            "rotors",
            "propeller",
            "impeller",
            "turbine",
            "flywheel",
        ],
    )
}

/// Something long and thin that carries load, and that the solver found a way to load.
fn can_buckle(s: &AppState) -> bool {
    const SLENDER: [&str; 13] = [
        "shaft", "spindle", "strut", "struts", "spar", "boom", "mast", "column", "pillar", "rail",
        "rails", "rods", "hull",
    ];
    const FLYING: [&str; 5] = ["drone", "vtol", "uav", "wing", "fuselage"];
    (has_rotor(s) || flies_in_vacuum(s) || named(s, &SLENDER) || named(s, &FLYING))
        // A drag would solve this again at every step, for a menu that is closed.
        && !s.v6_drag_pending()
        && s.v8_stability_report()
            .is_ok_and(|r| !r.members.is_empty() || r.rotor.is_some())
}

/// The four lenses, each with whether this model gives a reason to open it.
pub(super) fn lenses(s: &AppState) -> [(bool, Lens); 4] {
    let decl = declared(s);
    let lens = |group, key, label, about, mode| Lens {
        group,
        key,
        label,
        about,
        mode,
        shortcut: None,
    };
    [
        (
            decl.stability.is_some() || can_buckle(s),
            lens(
                Group::Strength,
                "mode_buckle",
                "Buckling & whirl",
                "Thin parts and critical speeds",
                RenderMode::BuckleWhirl,
            ),
        ),
        (
            decl.tribology.is_some() || has_contact(s),
            lens(
                Group::InUse,
                "mode_tribology",
                "Tribology & wear",
                "Oil film, gear teeth and bearings",
                RenderMode::TribologyContact,
            ),
        ),
        (
            decl.radiation.is_some() || flies_in_vacuum(s),
            lens(
                Group::HeatAndFlow,
                "mode_radiation",
                "Orbital radiation",
                "Sun, shadow and deep space",
                RenderMode::OrbitalRadiation,
            ),
        ),
        (
            decl.magneto.is_some() || decl.plasma.is_some() || has_magnetics(s),
            lens(
                Group::Fields,
                "mode_magneto",
                "Magnetics & plasma",
                "Field, saturation and eddy heat",
                RenderMode::MagneticPlasma,
            ),
        ),
    ]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Engine {
    Tribology,
    Stability,
    Radiation,
    Magneto,
    Plasma,
    Vibro,
    Dem,
    Optics,
}

/// What one solver came to, and what it stands on.
struct Screen {
    /// Most telling first, because a narrow row drops them from the end.
    facts: Vec<String>,
    /// How many of them belong together: the first figure and every limit it passes.
    lead: usize,
    /// Inputs the file leaves out, as what they are and what stands in for them.
    assumed: Vec<(&'static str, String)>,
    severity: Option<Severity>,
    help: String,
}

/// A limit that is passed, in plain words. `None` for a code that says how sure the result is.
fn fault(code: &str) -> Option<&'static str> {
    Some(match code {
        "#BUCKLE!" => "buckles",
        "#WHIRL!" => "near a critical speed",
        "#SCUFF!" => "may scuff",
        "#PITTING!" => "gear teeth may pit",
        "#BEND!" => "gear teeth may bend",
        "#WEAR_LIFE!" => "wears out early",
        "#RAD_HOT!" => "too hot",
        "#RAD_COLD!" => "too cold",
        "#SATURATION!" => "core saturates",
        "#EDDY_HEAT!" => "eddy currents overheat it",
        "#SINKAGE!" => "sinks too deep",
        "#ARCHING!" => "grains may bridge",
        "#VIBE_PSD!" => "fatigues in vibration",
        "#SRS_EXCEED!" => "shock over its limit",
        "#DIFFRACTION!" => "blurred by diffraction",
        "#THERMAL_LENS!" => "laser heat shifts focus",
        "#SPUTTER_LIFE!" => "grid wears out early",
        "#KNUDSEN_HEAT!" => "hot in thin air",
        _ => return None,
    })
}

fn split(note: &str) -> (&str, &str) {
    note.split_once(' ').unwrap_or((note, ""))
}

fn watts(value: f64) -> String {
    match value {
        w if w >= 1.0 => format!("{w:.1} W"),
        w if w >= 1e-3 => format!("{:.1} mW", w * 1e3),
        w if w >= 1e-6 => format!("{:.0} µW", w * 1e6),
        _ => "under 1 µW".to_string(),
    }
}

/// Two figures for a small margin and one for a large one.
fn margin(value: f64) -> String {
    format!("{value:.*}×", if value < 10.0 { 2 } else { 0 })
}

fn count(value: f64) -> String {
    thousands(value as f32, 0)
}

/// A life or an impulse is never known to the last digit: `29201` is `29 200`.
fn rounded(value: f64) -> String {
    let step = 10_f64.powf((value.abs().max(1.0).log10().floor() - 2.0).max(0.0));
    count((value / step).round() * step)
}

/// Builds a screen from its figures and the solver's notes. `summary` is the engine's own line,
/// which also knows whether a `must` rule of the file is broken.
fn screen<'a>(
    summary: &str,
    mut facts: Vec<String>,
    notes: impl Iterator<Item = (&'a str, &'a str)>,
    assumed: Vec<(&'static str, String)>,
    about: &str,
) -> Screen {
    let review = summary.ends_with("review");
    let mut help = about.to_string();
    let mut faults: Vec<&str> = Vec::new();
    let mut told: Vec<&str> = Vec::new();
    let mut noted = false;
    for (code, message) in notes {
        noted = true;
        if let Some(words) = fault(code).filter(|words| !faults.contains(words)) {
            faults.push(words);
        }
        if !message.is_empty() && told.len() < 3 && !told.contains(&message) {
            told.push(message);
        }
    }
    let broken = !faults.is_empty() || review && !noted;
    if review && !noted {
        faults.push("misses a rule");
    }
    let at = facts.len().min(1);
    let lead = (at + faults.len()).max(1);
    facts.splice(at..at, faults.iter().map(|words| words.to_string()));
    if facts.is_empty() {
        facts.push("Nothing to assess".to_string());
    }
    for message in told {
        help += &format!(". {message}");
    }
    if !assumed.is_empty() {
        let values: Vec<&str> = assumed.iter().map(|(_, value)| value.as_str()).collect();
        help += &format!(". Assumed: {}", values.join(", "));
    }
    Screen {
        facts,
        lead,
        severity: match (review, broken && assumed.is_empty()) {
            (_, true) => Some(Severity::Fail),
            (true, false) => Some(Severity::Warn),
            (false, false) => None,
        },
        assumed,
        help: typographic(&help),
    }
}

fn unsolved(why: String) -> Screen {
    Screen {
        facts: vec!["Not solved".to_string()],
        lead: 1,
        assumed: Vec::new(),
        severity: Some(Severity::Warn),
        help: why,
    }
}

fn stability(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_stability_report()?;
    let block = d.stability.as_ref();
    let default = StabilitySpec::default();
    let mut facts = Vec::new();
    if let Some(sf) = r.buckle_sf {
        facts.push(format!("Buckling margin {}", margin(sf)));
    }
    if let Some(pct) = r.whirl_margin_pct {
        facts.push(format!("Whirl margin {pct:.0}%"));
    }
    let mut assumed = Vec::new();
    if block.is_none_or(|b| b.axial_load_n.is_none()) {
        assumed.push(("load", format!("{} N load", count(default.axial_load_n))));
    }
    if let Some(rotor) = &r.rotor_model {
        if block.is_none_or(|b| b.rpm.is_none()) {
            assumed.push(("speed", format!("{} rpm", count(rotor.rated_rpm))));
        }
        if r.shaft_part_id.is_none() {
            assumed.push(("shaft", format!("Ø{:.0} mm shaft", rotor.shaft_diameter_mm)));
        }
    }
    let notes = r.diagnostics.iter();
    let mut out = screen(
        &s.v8_stability_summary(),
        facts,
        notes.map(|n| (n.code.as_str(), n.message.as_str())),
        assumed,
        "Each slender part is pressed end to end on its own, in aluminium whatever it is made of, \
         and a rotor is checked against its critical speeds. A margin of 1× is the limit",
    );
    let weak = r.members.iter().filter(|m| m.load_factor <= 1.0).count();
    if let Some(words) = out.facts.iter_mut().find(|words| *words == "buckles") {
        let all = r.members.len();
        *words = format!(
            "{weak} of {all} thin {} buckle",
            plural(all, "part", "parts")
        );
    }
    Ok(out)
}

fn tribology(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_tribology_report()?;
    let block = d.tribology.as_ref();
    let default = TribologySpec::default();
    let mut facts = Vec::new();
    if let Some(bearing) = &r.bearing {
        facts.push(format!("Bearing life {} h", rounded(bearing.l10h)));
    }
    if let Some(gear) = &r.gear {
        facts.push(format!("Gear safety {}", margin(gear.s_h)));
    }
    let contacts = [&r.gear_contact, &r.bearing_contact].into_iter().flatten();
    if let Some(film) = contacts.map(|c| c.film.lambda).reduce(f64::min) {
        facts.push(format!("Oil film {film:.1}× roughness"));
    }
    let mut assumed = Vec::new();
    if block.is_none_or(|b| b.load_n.is_none()) {
        let (gear, bearing) = (
            default.gear.tangential_load_n,
            default.bearing.equivalent_load_n,
        );
        assumed.push((
            "load",
            match (&r.gear, &r.bearing) {
                (Some(_), Some(_)) => format!("{gear:.0} and {bearing:.0} N loads"),
                (Some(_), None) => format!("{gear:.0} N load"),
                _ => format!("{bearing:.0} N load"),
            },
        ));
    }
    if block.is_none_or(|b| b.rpm.is_none()) {
        assumed.push(("speed", format!("{} rpm", count(default.bearing.rpm))));
    }
    if block.is_none_or(|b| b.lubricant.is_none()) {
        assumed.push(("oil", "ISO VG 68 oil".to_string()));
    }
    if r.gear.is_some() && block.is_none_or(|b| b.teeth.is_none() || b.gear_module_mm.is_none()) {
        assumed.push((
            "teeth",
            format!(
                "{} teeth at module {:.0}",
                default.gear.pinion_teeth,
                default.gear.module_m * 1e3
            ),
        ));
    }
    let notes = r.diagnostics.iter();
    Ok(screen(
        &s.v8_tribology_summary(),
        facts,
        notes.map(|n| (n.code.as_str(), n.message.as_str())),
        assumed,
        "Steel on steel, with a 608 bearing's ratings: ISO 281 life, AGMA 2001 tooth strength, and \
         how thick the oil film is next to the roughness under it",
    ))
}

fn radiation(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_radiation_report()?;
    let block = d.radiation.as_ref();
    let solved = r.view_factors.is_some();
    let low = block.and_then(|b| b.min_temp_c).unwrap_or(0.0);
    let high = block.and_then(|b| b.max_temp_c).unwrap_or(60.0);
    let place = match block.and_then(|b| b.orbit.as_deref()) {
        Some("lunar_surface") => "on the Moon",
        Some("deep_space") => "in deep space",
        _ => "in orbit",
    };
    let facts = solved.then(|| format!("{:.0} to {:.0} °C {place}", r.t_min_c, r.t_max_c));
    let mut assumed = Vec::new();
    if block.is_none_or(|b| b.orbit.is_none()) {
        assumed.push(("orbit", "400 km orbit".to_string()));
    }
    if block.is_none_or(|b| b.coating.is_none()) {
        assumed.push(("coating", "white paint".to_string()));
    }
    let ruled = d.must_rules.iter().any(|rule| {
        use V8MustRule::{RadMax, RadMin, RadTemp};
        matches!(rule, RadTemp { .. } | RadMax { .. } | RadMin { .. })
    });
    if !ruled && block.is_none_or(|b| b.min_temp_c.is_none() || b.max_temp_c.is_none()) {
        assumed.push(("limits", format!("limits of {low:.0} and {high:.0} °C")));
    }
    let mut out = screen(
        &s.v8_radiation_summary(),
        facts.into_iter().collect(),
        r.diagnostics.iter().map(|note| split(note)),
        assumed,
        "The coldest and hottest part over the first orbit from 20 °C, every part on its own with \
         no heat passing through joints. Colours show the warmest each part gets",
    );
    for words in &mut out.facts {
        match words.as_str() {
            "too cold" => *words = format!("below the {low:.0} °C limit"),
            "too hot" => *words = format!("above the {high:.0} °C limit"),
            _ => *words = typographic(words),
        }
    }
    Ok(out)
}

fn magneto(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_magneto_report()?;
    let block = d.magneto.as_ref();
    let default = MagnetoSpec::default();
    let part = magnetic_part(s).filter(|_| !r.model.is_empty());
    let steel = part.is_some_and(|part| !matches!(part, "tf_pack" | "lid_magnet"));
    let mut facts = Vec::new();
    if part.is_some() {
        let peak = r.peak_b_t;
        let figure = format!("{peak:.*} T", if peak < 0.1 { 3 } else { 2 });
        facts.push(format!("Peak field {figure}"));
        facts.push(format!("Eddy loss {}", watts(r.eddy_power_w)));
    }
    let mut assumed = Vec::new();
    // A permanent magnet needs no current.
    if part != Some("lid_magnet") && block.is_none_or(|b| b.ampere_turns.is_none()) {
        assumed.push((
            "current",
            format!("{} A-turns", count(default.ampere_turns)),
        ));
    }
    if steel && block.is_none_or(|b| b.core.is_none()) {
        assumed.push(("core", "M19 steel".to_string()));
    } else if !steel && block.is_none_or(|b| b.coil_field_t.is_none()) {
        assumed.push(("limit", format!("{:.0} T limit", default.field_limit_t)));
    }
    let about = match part {
        Some("tf_pack") => {
            "The field inside the bore of the toroidal coils, and the heat its ripple leaves in \
             them. Only the coil packs are coloured, and plasma is not part of this field"
                .to_string()
        }
        Some("lid_magnet") => {
            "The field of an N52 magnet across its air gap, painted on the magnet".to_string()
        }
        Some(part) => format!(
            "A motor core with one air gap stands in for the parts named {part}. It is sized from \
             them, not traced along their steel"
        ),
        None => "No magnet, coil pack or motor core was found by name".to_string(),
    };
    Ok(screen(
        &s.v8_magneto_summary(),
        facts,
        r.diagnostics.iter().map(|note| split(note)),
        assumed,
        &about,
    ))
}

fn plasma(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_plasma_report()?;
    let block = d.plasma.as_ref();
    let (facts, about) = if let Some(t) = &r.thruster {
        (
            vec![
                format!("Ion thrust {:.1} mN", t.thrust_n * 1e3),
                format!("Isp {} s", rounded(t.isp_s)),
            ],
            "Thrust of a gridded ion engine, and how fast the grid wears away",
        )
    } else if let Some(t) = &r.tokamak {
        (
            vec![format!(
                "{:.0}% of test ions confined",
                t.contained_fraction * 100.0
            )],
            "A handful of ions followed through an ideal field. It says nothing about turbulence \
             or about a plasma that disrupts",
        )
    } else if let Some(f) = &r.flow {
        (
            vec![format!("Heat flux {:.1} kW/m²", f.sampled.heat_w_m2 / 1e3)],
            "Air too thin to flow as a gas, against a flat plate",
        )
    } else {
        (Vec::new(), "No plasma model fits this file")
    };
    let assumed = match block {
        Some(b) if b.mode.is_some() => Vec::new(),
        _ => vec![("plasma", "the solver's reference plasma".to_string())],
    };
    Ok(screen(
        &s.v8_plasma_summary(),
        facts,
        r.diagnostics.iter().map(|note| split(note)),
        assumed,
        about,
    ))
}

fn vibro(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_vibro_report()?;
    let facts = r.psd.as_ref().map(|psd| {
        let rms = psd.response_rms_g;
        format!("Vibration {rms:.1} g RMS")
    });
    let known = d.vibro.as_ref().is_some_and(|b| b.profile.is_some());
    let assumed = (!known).then(|| ("vibration", "NASA GEVS vibration".to_string()));
    Ok(screen(
        &s.v8_vibro_summary(),
        facts.into_iter().collect(),
        r.diagnostics.iter().map(|note| split(note)),
        assumed.into_iter().collect(),
        "The whole assembly shaken as one cantilever through a random vibration test",
    ))
}

fn dem(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_dem_report()?;
    let block = d.dem.as_ref();
    let mut facts = Vec::new();
    if let Some(wheel) = &r.wheel {
        facts.push(format!("Sinkage {:.0}%", wheel.sinkage_ratio * 100.0));
        let pull = typographic(&format!("{:.1} N", wheel.drawbar_pull_n));
        facts.push(format!("Drawbar pull {pull}"));
    }
    if let Some(hopper) = &r.hopper {
        facts.push(format!("Hopper flow {:.2} kg/s", hopper.beverloo_kg_s));
    }
    let mut assumed = Vec::new();
    if block.is_none_or(|b| b.soil.is_none()) {
        assumed.push(("soil", "reference soil".to_string()));
    }
    if r.wheel.is_some() && block.is_none_or(|b| b.wheel_load_n.is_none()) {
        let load = DemSpec::default().wheel.load_n;
        assumed.push(("load", format!("{load:.0} N wheel load")));
    }
    Ok(screen(
        &s.v8_dem_summary(),
        facts,
        r.diagnostics.iter().map(|note| split(note)),
        assumed,
        "How deep a wheel sinks into loose soil and what it can still pull, or how fast a hopper \
         empties",
    ))
}

fn optics(s: &AppState, d: &V8Declarations) -> Result<Screen, String> {
    let r = s.v8_wave_optics_report()?;
    let facts = r.diffraction.as_ref().map(|d| {
        let strehl = d.focal_plane.strehl;
        format!("Strehl ratio {strehl:.2}")
    });
    let known = d.wave_optics.as_ref().is_some_and(|b| {
        b.wavelength_nm.is_some() && b.aperture_mm.is_some() && b.focal_mm.is_some()
    });
    let assumed = (!known).then(|| ("optics", "a 550 nm reference lens".to_string()));
    Ok(screen(
        &s.v8_wave_optics_summary(),
        facts.into_iter().collect(),
        r.diagnostics.iter().map(|note| split(note)),
        assumed.into_iter().collect(),
        "How sharp the focus is next to a perfect lens, where 1.00 is perfect",
    ))
}

fn solve(s: &AppState, d: &V8Declarations, engine: Engine) -> Screen {
    match engine {
        Engine::Tribology => tribology(s, d),
        Engine::Stability => stability(s, d),
        Engine::Radiation => radiation(s, d),
        Engine::Magneto => magneto(s, d),
        Engine::Plasma => plasma(s, d),
        Engine::Vibro => vibro(s, d),
        Engine::Dem => dem(s, d),
        Engine::Optics => optics(s, d),
    }
    .unwrap_or_else(unsolved)
}

/// `Assumed 400 km orbit, white paint`, or only what they are where there are more than two.
fn assumption(assumed: &[(&'static str, String)]) -> String {
    match assumed {
        [] => "Screening estimate".to_string(),
        [(_, one)] => format!("Assumed {one}"),
        [(_, one), (_, two)] => format!("Assumed {one}, {two}"),
        [most @ .., (last, _)] => {
            let most: Vec<&str> = most.iter().map(|(what, _)| *what).collect();
            format!("Assumed {} and {last}", most.join(", "))
        }
    }
}

/// What the lens on screen came to, in one line.
pub(super) fn continuum_readout(s: &AppState) -> Option<LabReadout> {
    let mode = s.render_mode();
    let engine = match mode {
        RenderMode::BuckleWhirl => Engine::Stability,
        RenderMode::TribologyContact => Engine::Tribology,
        RenderMode::OrbitalRadiation => Engine::Radiation,
        RenderMode::MagneticPlasma => Engine::Magneto,
        _ => return None,
    };
    if let Some(err) = &s.preview_error {
        // The engine has one sentence for every empty field. Each lens knows what it looked for.
        let figures = if err.starts_with("No valid") {
            match engine {
                Engine::Stability => "No thin part or rotor to assess",
                Engine::Tribology => "No gear or bearing to assess",
                Engine::Magneto => "No magnet, coil pack or motor core to assess",
                _ => "No result for this mesh",
            }
            .to_string()
        } else {
            typographic(err.lines().next().unwrap_or(err))
        };
        return Some(LabReadout {
            severity: Some(Severity::Warn),
            figures,
            note: None,
            help: err.clone(),
        });
    }
    if s.v6_drag_pending() {
        return Some(LabReadout {
            severity: None,
            figures: "Updates after the drag".to_string(),
            note: None,
            help: "Colours still show the part before this drag".to_string(),
        });
    }
    let screen = solve(s, &declared(s), engine);
    Some(LabReadout {
        severity: screen.severity,
        figures: screen.facts.join(" · "),
        note: Some(assumption(&screen.assumed)),
        help: screen.help,
    })
}

/// The colour key of a lens. The swatches match `field_color` in the viewport shader. `None` where
/// there is no result to explain.
pub(super) fn continuum_keys(s: &AppState, p: &Palette) -> Option<Vec<KeyEntry>> {
    if s.preview_error.is_some() {
        return None;
    }
    let ink = Color::srgb_u8;
    let mut keys = match s.render_mode() {
        // The colour is the limit over the margin, so the middle of the scale is a margin of two.
        RenderMode::BuckleWhirl => vec![
            ("Ample margin", ink(56, 77, 148), None),
            ("2× margin", ink(255, 196, 15), None),
            ("At the limit", ink(255, 5, 117), None),
        ],
        RenderMode::TribologyContact => vec![
            ("Light duty", ink(3, 92, 82), None),
            ("Half the limit", ink(209, 128, 41), None),
            ("At the limit", ink(255, 31, 8), None),
        ],
        RenderMode::OrbitalRadiation => vec![
            ("120 K · Cold", ink(3, 110, 242), None),
            ("295 K · Mild", ink(5, 194, 135), None),
            ("420 K · Hot", ink(255, 122, 15), Some(ink(255, 224, 176))),
        ],
        RenderMode::MagneticPlasma => vec![
            ("Weak", ink(46, 15, 117), None),
            ("Medium", ink(5, 242, 255), None),
            ("Strong", ink(255, 20, 222), Some(ink(158, 46, 255))),
            ("At the limit", ink(255, 245, 194), None),
        ],
        _ => return None,
    };
    keys.push(not_assessed(p));
    Some(keys)
}

/// The screens with something to say on the bench: what the file declares, and what a rotor, a
/// bearing, a magnet or a spacecraft asks for by being there.
fn bench_engines(s: &AppState, d: &V8Declarations) -> Vec<Engine> {
    let space = flies_in_vacuum(s);
    [
        (
            Engine::Radiation,
            d.radiation.is_some(),
            space && !named(s, &["thruster", "aerospike", "rocket"]),
        ),
        (Engine::Tribology, d.tribology.is_some(), has_contact(s)),
        (Engine::Stability, d.stability.is_some(), has_rotor(s)),
        (Engine::Magneto, d.magneto.is_some(), has_magnetics(s)),
        (
            Engine::Plasma,
            d.plasma.is_some(),
            named(s, &["plasma", "tokamak"]),
        ),
        (
            Engine::Vibro,
            d.vibro.is_some(),
            named(s, &["cubesat", "satellite", "spacecraft"]),
        ),
        (Engine::Dem, d.dem.is_some(), false),
        (Engine::Optics, d.wave_optics.is_some(), false),
    ]
    .into_iter()
    .filter(|(_, declared, fits)| *declared || *fits)
    .map(|(engine, ..)| engine)
    .collect()
}

pub(super) fn has_continuum(s: &AppState) -> bool {
    !bench_engines(s, &declared(s)).is_empty()
}

/// What the row adds to the bench, its gap included.
pub(super) fn continuum_row_h(s: &AppState, frame: Frame) -> f32 {
    match (has_continuum(s), frame.short()) {
        (false, _) => 0.0,
        (true, true) => 27.0,
        (true, false) => 39.0,
    }
}

pub(super) struct BenchStatus {
    pub(super) severity: Option<Severity>,
    /// The first figure of every screen with the limits it passes, and only then the rest.
    pub(super) facts: Vec<String>,
    pub(super) assumed: bool,
    help: String,
}

pub(super) fn bench_status(s: &AppState) -> Option<BenchStatus> {
    let decl = declared(s);
    let engines = bench_engines(s, &decl);
    if engines.is_empty() {
        return None;
    }
    if s.v6_drag_pending() {
        return Some(BenchStatus {
            severity: None,
            facts: vec!["Updates after the drag".to_string()],
            assumed: false,
            help: "These screens run once the drag ends".to_string(),
        });
    }
    let screens: Vec<Screen> = engines.iter().map(|&e| solve(s, &decl, e)).collect();
    let rank = |severity: Option<Severity>| match severity {
        Some(Severity::Fail) => 2,
        Some(Severity::Warn) => 1,
        _ => 0,
    };
    let leads = screens.iter().flat_map(|sc| sc.facts.iter().take(sc.lead));
    let rest = screens.iter().flat_map(|sc| sc.facts.iter().skip(sc.lead));
    let help: Vec<&str> = screens.iter().map(|sc| sc.help.as_str()).collect();
    Some(BenchStatus {
        severity: screens
            .iter()
            .map(|sc| sc.severity)
            .max_by_key(|severity| rank(*severity))
            .flatten(),
        facts: leads.chain(rest).cloned().collect(),
        assumed: screens.iter().any(|sc| !sc.assumed.is_empty()),
        help: help.join(".\n"),
    })
}

/// The bench's row for these screens. They are solved the first time the bench is drawn, never for
/// another tab.
pub(super) fn continuum_row(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    const TITLE: &str = "Continuum & aerospace";
    let status = bench_status(s)?;
    let short = frame.short();
    let budget = frame.bench_w() - 2.0 * frame.summary_pad() - 13.0 - 8.0;
    // Where the heading has no room, the figures carry the caveat themselves.
    let lead = if short && status.assumed {
        "Assumed: "
    } else {
        ""
    };
    let line = |facts: &[String]| capitalised(&format!("{lead}{}", facts.join(" · ")));
    let mut facts = status.facts;
    while facts.len() > 1 && sans_width(&line(&facts), META.size) > budget {
        facts.pop();
    }
    let mut lines = col().w(0.0).grow(1.0).gap(1.0);
    if !short {
        let heading = if status.assumed {
            format!("{TITLE} · assumed inputs")
        } else {
            TITLE.to_string()
        };
        lines = lines.child(text(heading).font(META).color(p.text_dim));
    }
    Some(
        row()
            .key("try_continuum_row")
            .w_full()
            .gap(8.0)
            .items_center()
            .child(match status.severity {
                Some(severity) => severity_glyph(severity, 13.0, p),
                None => glyph(Glyph::Caliper, 13.0, p.text_dim),
            })
            .child(
                lines
                    .label(TITLE)
                    .help(status.help)
                    .child(text(line(&facts)).font(META_NUM).color(p.text)),
            ),
    )
}
