//! Turns what the engine says into what a person reads.

use super::MONO_ADVANCE;
use crate::state::AppState;
use parts_geom::{FaceMeta, SurfaceKind};
use parts_proof::{CheckItem, DiagnosticCode};

/// What a summary calls a face. Cuts and facets number the pieces of one face (`housing`,
/// `housing[1]` … `housing[774]`), which tells a reader nothing, so a piece goes by the name of
/// the whole. An index that tells equals apart (`boss[0]` of four, with no plain `boss`) stays.
pub(super) fn face_title<'a>(path: &'a str, s: &AppState) -> &'a str {
    let Some((whole, index)) = path
        .strip_suffix(']')
        .and_then(|open| open.rsplit_once('['))
    else {
        return path;
    };
    let numbered = !index.is_empty() && index.bytes().all(|b| b.is_ascii_digit());
    // `vent[2][0]` is a side of `vent[2]`.
    if numbered && (whole.ends_with(']') || s.mesh.face_by_path(whole).is_some()) {
        whole
    } else {
        path
    }
}

pub(super) fn selected_face(s: &AppState) -> Option<&FaceMeta> {
    s.selected_face.and_then(|id| s.mesh.face_by_id(id))
}

pub(super) fn surface_name(kind: SurfaceKind) -> (&'static str, Option<f32>) {
    match kind {
        SurfaceKind::Plane => ("Plane", None),
        SurfaceKind::Cylinder { radius, .. } => ("Cylinder", Some(radius * 2.0)),
        SurfaceKind::Cone => ("Cone", None),
        SurfaceKind::Sphere { radius } => ("Sphere", Some(radius * 2.0)),
        SurfaceKind::Torus { major_radius, .. } => ("Torus", Some(major_radius * 2.0)),
        SurfaceKind::Freeform => ("Freeform", None),
    }
}

fn check_name(code: DiagnosticCode) -> &'static str {
    match code {
        DiagnosticCode::Unit => "Units",
        DiagnosticCode::Ref => "References",
        DiagnosticCode::Solid => "Watertight",
        DiagnosticCode::Fit => "Fit",
        DiagnosticCode::Cal => "Calibration",
        DiagnosticCode::Clash => "Clearance",
        DiagnosticCode::Wall => "Wall",
        DiagnosticCode::Overhang => "Overhang",
        DiagnosticCode::Retain => "Retention",
        DiagnosticCode::Stale => "Freshness",
        DiagnosticCode::Approx => "Approximation",
        DiagnosticCode::Bend => "Bend radius",
        DiagnosticCode::Creepage => "Creepage",
        DiagnosticCode::SketchDof => "Sketch DOF",
        DiagnosticCode::Gouge => "CAM gouge",
        DiagnosticCode::Clamp => "Vise clearance",
        DiagnosticCode::Chatter => "Chatter",
        DiagnosticCode::Draft => "Mold draft",
        DiagnosticCode::Metrology => "Metrology",
        DiagnosticCode::Ampacity => "Ampacity",
        DiagnosticCode::RfBlocked => "RF clearance",
        DiagnosticCode::EmiLeak => "Radiated emissions above limit",
        DiagnosticCode::Vswr => "Antenna mismatch",
        DiagnosticCode::Shatter => "Impact fracture",
        DiagnosticCode::IpLeak => "Immersion seal breach",
        DiagnosticCode::Runaway => "Runaway propagation",
        DiagnosticCode::Swell => "Excessive cell swelling pressure",
        DiagnosticCode::Choked => "Sonic flow restriction",
        DiagnosticCode::Shock => "Shock pressure rise",
        DiagnosticCode::FatigueLife => "Insufficient fatigue life",
        DiagnosticCode::Delam => "Laminate failure",
        DiagnosticCode::Moisture => "Moisture conditioning limit",
        DiagnosticCode::SurrogateOod => "Prediction outside training domain",
        DiagnosticCode::FingerProbe => "IEC 62368 finger probe access",
        DiagnosticCode::Pinch => "Pinch / shear gap hazard",
        DiagnosticCode::Choke => "Small-part choke hazard",
        DiagnosticCode::BurnRisk => "Surface burn risk",
        DiagnosticCode::Compliance => "Regulatory BOM compliance",
        DiagnosticCode::Feel => "Tactile feel target",
        DiagnosticCode::WrenchSwing => "Allen-key swing clearance",
        DiagnosticCode::ToolAccess => "Tool / soldering access",
        DiagnosticCode::ErgoTorque => "Ergonomic wrist torque",
        DiagnosticCode::Galvanic => "Galvanic corrosion risk",
        DiagnosticCode::Chem => "Chemical compatibility",
        DiagnosticCode::UvDegrade => "Outdoor UV degradation",
        DiagnosticCode::PackShock => "Shipping drop shock",
        DiagnosticCode::Hotspot => "Casting solidification hotspot",
        DiagnosticCode::WeldWarp => "Weld sequence distortion",
        DiagnosticCode::Recoater => "LPBF recoater blade crash",
        DiagnosticCode::PowderTrap => "Trapped metal powder cavity",
        DiagnosticCode::Binding => "Linkage transmission binding",
        DiagnosticCode::RepairScore => "Repairability index",
        DiagnosticCode::Buckle => "Structural buckling margin",
        DiagnosticCode::Whirl => "Rotordynamic critical whirl",
        DiagnosticCode::Sinkage => "Terramechanics wheel sinkage",
        DiagnosticCode::Arching => "Granular hopper arching",
        DiagnosticCode::Scuff => "Tribology flash-temperature scuffing",
        DiagnosticCode::Pitting => "Gear/contact pitting fatigue",
        DiagnosticCode::WearLife => "Bearing/wear service life",
        DiagnosticCode::VibePsd => "Random vibration PSD fatigue",
        DiagnosticCode::SrsExceed => "Pyroshock SRS exceedance",
        DiagnosticCode::RadHot => "Radiative overheating limit",
        DiagnosticCode::RadCold => "Radiative cryogenic under-temp",
        DiagnosticCode::Saturation => "Magnetic core B-H saturation",
        DiagnosticCode::EddyHeat => "Eddy-current Joule heating",
        DiagnosticCode::Diffraction => "Optical diffraction / Strehl limit",
        DiagnosticCode::ThermalLens => "Laser thermal lensing shift",
        DiagnosticCode::SputterLife => "Ion-grid sputtering erosion life",
        DiagnosticCode::KnudsenHeat => "Rarefied hypersonic heating",
        DiagnosticCode::FovClip => "Field of view",
    }
}

/// Checks that a physics solver answers share the fit code, and go by what they simulate.
pub(super) fn physics_check(chk: &CheckItem) -> Option<&'static str> {
    if chk.code != DiagnosticCode::Fit {
        return None;
    }
    let about = |word: &str| chk.title.contains(word);
    if about("Monte Carlo") {
        Some("Monte Carlo")
    } else if about("thermal budget") {
        Some("SoC thermal")
    } else if about("latch pull") {
        Some("Magnet pull")
    } else {
        None
    }
}

/// The short name of a check. Machining checks share a diagnostic code with assembly retention
/// (and their walls and fits with printed ones), so those go by what their title says they measure.
fn check_kind(chk: &CheckItem) -> &'static str {
    if let Some(name) = physics_check(chk) {
        return name;
    }
    let Some(rest) = chk.title.strip_prefix("CNC ") else {
        return check_name(chk.code);
    };
    let about = |word: &str| rest.contains(word);
    if about("accessib") {
        if chk.calibration.starts_with("3+2") {
            "CNC 3+2 access"
        } else {
            "CNC tool access"
        }
    } else if about("pocket") {
        "CNC pocket L/D"
    } else if about("corner") {
        "CNC corner radius"
    } else if about("wall") {
        "CNC wall"
    } else if about("solid") {
        "CNC solid"
    } else {
        check_name(chk.code)
    }
}

/// Short name for a check, qualified by its face when the same kind of check appears twice.
pub(super) fn check_label(chk: &CheckItem, all: &[CheckItem]) -> String {
    let name = check_kind(chk);
    let repeated = all.iter().filter(|c| check_kind(c) == name).count() > 1;
    match (&chk.face, repeated) {
        (Some(face), true) => {
            // `mount[fl]` stands for all four mounts, unless another of them has its own row.
            let stem = |face: &str| face.split('[').next().unwrap_or(face).to_string();
            let alone = !all.iter().any(|other| {
                check_kind(other) == name
                    && other
                        .face
                        .as_ref()
                        .is_some_and(|f| f != face && stem(f) == stem(face))
            });
            let shown = if alone { stem(face) } else { face.clone() };
            let leaf = shown.rsplit('.').next().unwrap_or(&shown).replace('_', " ");
            let kind = if name.starts_with("CNC ") || physics_check(chk).is_some() {
                name.to_string()
            } else {
                name.to_lowercase()
            };
            format!("{} {kind}", capitalised(&leaf))
        }
        _ => name.to_string(),
    }
}

pub(super) fn capitalised(word: &str) -> String {
    let mut chars = word.chars();
    match chars.next() {
        Some(first) => first.to_uppercase().chain(chars).collect(),
        None => String::new(),
    }
}

pub(super) fn plural<'a>(count: usize, one: &'a str, many: &'a str) -> &'a str {
    if count == 1 { one } else { many }
}

/// Sets engine strings properly: real minus signs, ranges, dates, and one clash but two clashes.
pub(super) fn typographic(raw: &str) -> String {
    let mut count: Option<&str> = None;
    let mut words: Vec<String> = Vec::new();
    for word in raw.split(' ') {
        let bare = word.trim_end_matches([',', '.', ';', ')']);
        if is_iso_date(bare) {
            words.push(format!("{}{}", pretty_date(bare), &word[bare.len()..]));
            continue;
        }
        if !word.is_empty() && word.chars().all(|c| c.is_ascii_digit()) {
            count = Some(word);
        }
        if let Some((stem, ending)) = ["(es)", "(s)"]
            .iter()
            .find_map(|ending| Some((word.split_once(ending)?, *ending)))
        {
            let ending = if count == Some("1") {
                ""
            } else {
                ending.trim_matches(['(', ')'])
            };
            words.push(format!("{}{ending}{}", stem.0, stem.1));
            continue;
        }
        let ranged = match word.split_once("..") {
            // A dash between signed numbers would read as another sign, so those say "to".
            Some((from, to))
                if !from.is_empty() && to.starts_with(|c: char| c.is_ascii_digit()) =>
            {
                if from.starts_with(['+', '-']) {
                    format!("{from} to {to}")
                } else {
                    format!("{from}–{to}")
                }
            }
            Some((from, to)) if !from.is_empty() && !to.is_empty() => format!("{from} to {to}"),
            _ => word.to_string(),
        };
        let mut out = String::with_capacity(ranged.len() + 2);
        let chars: Vec<char> = ranged.chars().collect();
        for (i, ch) in chars.iter().enumerate() {
            let opens = i == 0 || matches!(chars[i - 1], '(' | '[' | ' ' | '±');
            let numeric = chars.get(i + 1).is_some_and(char::is_ascii_digit);
            out.push(if *ch == '-' && opens && numeric {
                '−'
            } else {
                *ch
            });
        }
        words.push(out);
    }
    words.join(" ")
}

/// A fit result taken apart: the bore a caliper would find, and the gap the limit is about.
#[derive(Debug, PartialEq, Eq)]
pub(super) struct Reading {
    pub(super) figure: String,
    pub(super) gap: Option<String>,
}

impl Reading {
    /// Reads `Ø21.80..21.83 mm ([-0.205, -0.166] mm)`; anything without a gap is all figure.
    pub(super) fn of(raw: &str) -> Self {
        let whole = || Self {
            figure: typographic(raw),
            gap: None,
        };
        // A stackup ends in the band of gaps it saw: `99.98% yield · Cpk 2.56 · [+0.2, +0.3] mm`.
        if let Some((figure, band)) = raw
            .strip_suffix("] mm")
            .and_then(|raw| raw.split_once(" · ["))
            && let Some((low, high)) = band.split_once(", ")
            && let (Ok(low), Ok(high)) = (low.parse(), high.parse())
        {
            return Self {
                figure: typographic(figure),
                gap: Some(format!("{} mm", signed_band(low, high))),
            };
        }
        let Some((figure, note)) = raw
            .strip_suffix(')')
            .and_then(|raw| raw.split_once(" mm ("))
        else {
            return whole();
        };
        let note = note.trim_end_matches(" gap").trim_end_matches(" mm");
        // ISO 286 fits are quoted in whole microns: `[+7, +41 µm]`.
        if let Some((low, high)) = note
            .strip_prefix('[')
            .and_then(|note| note.strip_suffix(" µm]"))
            .and_then(|bounds| bounds.split_once(", "))
        {
            return Self {
                figure: typographic(&format!("{figure} mm")),
                gap: Some(typographic(&format!("{low} to {high} µm"))),
            };
        }
        let bounds = note.trim_matches(['[', ']']).split(", ");
        let Ok(bounds) = bounds.map(str::parse::<f64>).collect::<Result<Vec<_>, _>>() else {
            return whole();
        };
        let gap = match bounds[..] {
            [gap] => signed(gap),
            [low, high] => signed_band(low, high),
            _ => return whole(),
        };
        Self {
            figure: typographic(&format!("{figure} mm")),
            gap: Some(format!("{gap} mm")),
        }
    }
}

/// Rounded outwards, so the range shown never looks safer than the one measured.
fn signed_band(low: f64, high: f64) -> String {
    format!(
        "{} to {}",
        signed((low * 100.0 + 1e-6).floor() / 100.0),
        signed((high * 100.0 - 1e-6).ceil() / 100.0)
    )
}

/// `-0.21` → `−0.21`, `0.05` → `+0.05`.
fn signed(value: f64) -> String {
    let sign = if value < -0.004 { '−' } else { '+' };
    format!("{sign}{:.2}", value.abs())
}

fn is_iso_date(word: &str) -> bool {
    let b = word.as_bytes();
    b.len() == 10
        && b.iter().enumerate().all(|(i, c)| {
            if i == 4 || i == 7 {
                *c == b'-'
            } else {
                c.is_ascii_digit()
            }
        })
}

/// `2026-12-20` → `20 Dec 2026`; anything else comes back unchanged.
pub(super) fn pretty_date(iso: &str) -> String {
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    if !is_iso_date(iso) {
        return iso.to_string();
    }
    let month = iso[5..7]
        .parse::<usize>()
        .ok()
        .and_then(|m| MONTHS.get(m.wrapping_sub(1)));
    match month {
        Some(month) => format!("{} {month} {}", iso[8..].trim_start_matches('0'), &iso[..4]),
        None => iso.to_string(),
    }
}

/// Everything up to and including the first number, or range of them, and its unit:
/// `Ø4.00 mm printed` → `Ø4.00 mm`, `+0.04 to +0.24 mm wide` → `+0.04 to +0.24 mm`.
pub(super) fn leading_quantity(measured: &str) -> String {
    let mut out: Vec<&str> = Vec::new();
    let mut seen_number = false;
    for word in measured.split(' ') {
        if word == "to" && seen_number {
            out.push(word);
            seen_number = false;
            continue;
        }
        if seen_number && (word.starts_with('(') || word == "·") {
            break;
        }
        out.push(word);
        if seen_number {
            break;
        }
        seen_number = word.chars().any(|c| c.is_ascii_digit());
        if seen_number && word.ends_with(['°', '×', '%']) {
            break;
        }
    }
    out.join(" ")
}

/// The fullest form of a measurement that fits `budget` points, dropping whole trailing facts
/// rather than cutting a number in half.
pub(super) fn fit_measure(raw: &str, size: f32, budget: f32) -> String {
    let full = typographic(raw).replace("([", "(").replace("])", ")");
    let fits = |s: &str| s.chars().count() as f32 * size * MONO_ADVANCE <= budget;
    let before_note = full.split(" (").next().unwrap_or(&full).to_string();
    let first_fact = before_note
        .split(" · ")
        .next()
        .unwrap_or(&before_note)
        .to_string();
    let quantity = leading_quantity(&first_fact);
    [full, before_note, first_fact]
        .into_iter()
        .find(|s| fits(s))
        .unwrap_or(quantity)
}

/// What a check that needs attention shows in a narrow row: the number its limit is about, so the
/// two lines can be compared. For a fit that is the gap, for a clash the count.
pub(super) fn failing_measure(chk: &CheckItem, size: f32, budget: f32) -> String {
    // A stackup is limited by its yield, which it states first.
    if physics_check(chk).is_none()
        && let Some(gap) = Reading::of(&chk.measured).gap
    {
        return gap;
    }
    let shown = fit_measure(&chk.measured, size, budget);
    let facts = typographic(&chk.measured);
    match facts.rsplit_once(" · ") {
        Some((_, clashes)) if chk.code == DiagnosticCode::Clash && !shown.contains(clashes) => {
            clashes.to_string()
        }
        _ => shown,
    }
}

/// `1234.5` → `1 234.5`, with a thin space so digits still align.
pub(super) fn thousands(value: f32, decimals: usize) -> String {
    let plain = format!("{value:.decimals$}");
    let (whole, rest) = match plain.find('.') {
        Some(dot) => plain.split_at(dot),
        None => (plain.as_str(), ""),
    };
    let digits: Vec<char> = whole.chars().collect();
    let mut out = String::new();
    for (i, ch) in digits.iter().enumerate() {
        let left = digits.len() - i;
        if i > 0 && left.is_multiple_of(3) && digits[i - 1].is_ascii_digit() {
            out.push('\u{202f}');
        }
        out.push(*ch);
    }
    out + rest
}
