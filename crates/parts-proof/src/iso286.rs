#![forbid(unsafe_code)]

//! Authoritative ISO 286-1 / ISO 286-2 metal hole & shaft tolerance tables and fit evaluation.
//!
//! Covers basic nominal diameters `> 1 mm` up to `500 mm` across all 13 standard diameter steps,
//! IT grades `IT5` through `IT11`, and fundamental deviations for:
//! - Holes: `E`, `F`, `G`, `H`, `JS`, `K`, `M`, `N`, `P`, `S`
//! - Shafts: `e`, `f`, `g`, `h`, `js`, `k`, `m`, `n`, `p`, `s`
//!
//! All deviations are computed directly from the tabulated ISO 286-1:2010 / ISO 286-2:2010
//! micrometer tables (including the exact `Δ = IT_n - IT_{n-1}` shift rules for `K/M/N/P/S` holes
//! and the ISO 286-1 diameter sub-steps for `s`/`S` above 50 mm).

use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use serde::{Deserialize, Serialize};
use std::fmt;

/// The 13 standard ISO 286-1 basic-size diameter upper bounds (mm):
/// `(1,3], (3,6], (6,10], (10,18], (18,30], (30,50], (50,80], (80,120],
///  (120,180], (180,250], (250,315], (315,400], (400,500]`.
pub const ISO286_DIAMETER_STEPS: [(f64, f64); 13] = [
    (1.0, 3.0),
    (3.0, 6.0),
    (6.0, 10.0),
    (10.0, 18.0),
    (18.0, 30.0),
    (30.0, 50.0),
    (50.0, 80.0),
    (80.0, 120.0),
    (120.0, 180.0),
    (180.0, 250.0),
    (250.0, 315.0),
    (315.0, 400.0),
    (400.0, 500.0),
];

/// ISO 286-1 Table 1: Standard tolerance grades `IT4..=IT11` in micrometers (`µm`)
/// across all 13 standard diameter steps. (`IT4` is included for exact `Δ_5 = IT5 - IT4`.)
const IT_TABLE_UM: [[f64; 8]; 13] = [
    // IT4, IT5, IT6, IT7, IT8, IT9, IT10, IT11
    [3.0, 4.0, 6.0, 10.0, 14.0, 25.0, 40.0, 60.0],       // (1, 3]
    [4.0, 5.0, 8.0, 12.0, 18.0, 30.0, 48.0, 75.0],       // (3, 6]
    [4.0, 6.0, 9.0, 15.0, 22.0, 36.0, 58.0, 90.0],       // (6, 10]
    [5.0, 8.0, 11.0, 18.0, 27.0, 43.0, 70.0, 110.0],     // (10, 18]
    [6.0, 9.0, 13.0, 21.0, 33.0, 52.0, 84.0, 130.0],     // (18, 30]
    [7.0, 11.0, 16.0, 25.0, 39.0, 62.0, 100.0, 160.0],   // (30, 50]
    [8.0, 13.0, 19.0, 30.0, 46.0, 74.0, 120.0, 190.0],   // (50, 80]
    [10.0, 15.0, 22.0, 35.0, 54.0, 87.0, 140.0, 220.0],  // (80, 120]
    [12.0, 18.0, 25.0, 40.0, 63.0, 100.0, 160.0, 250.0], // (120, 180]
    [14.0, 20.0, 29.0, 46.0, 72.0, 115.0, 185.0, 290.0], // (180, 250]
    [16.0, 23.0, 32.0, 52.0, 81.0, 130.0, 210.0, 320.0], // (250, 315]
    [18.0, 25.0, 36.0, 57.0, 89.0, 140.0, 230.0, 360.0], // (315, 400]
    [20.0, 27.0, 40.0, 63.0, 97.0, 155.0, 250.0, 400.0], // (400, 500]
];

/// ISO 286-1 Table 2: Upper fundamental deviations `es` (µm) for shafts `e`, `f`, `g`, `h`.
const SHAFT_ES_E: [f64; 13] = [
    -14.0, -20.0, -25.0, -32.0, -40.0, -50.0, -60.0, -72.0, -85.0, -100.0, -110.0, -125.0, -135.0,
];
const SHAFT_ES_F: [f64; 13] = [
    -6.0, -10.0, -13.0, -16.0, -20.0, -25.0, -30.0, -36.0, -43.0, -50.0, -56.0, -62.0, -68.0,
];
const SHAFT_ES_G: [f64; 13] = [
    -2.0, -4.0, -5.0, -6.0, -7.0, -9.0, -10.0, -12.0, -14.0, -15.0, -17.0, -18.0, -20.0,
];

/// ISO 286-1 Table 2: Lower fundamental deviations `ei` (µm) for shafts `k` (IT4..IT7), `m`, `n`, `p`.
const SHAFT_EI_K_4_TO_7: [f64; 13] = [
    0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0, 5.0,
];
const SHAFT_EI_M: [f64; 13] = [
    2.0, 4.0, 6.0, 7.0, 8.0, 9.0, 11.0, 13.0, 15.0, 17.0, 20.0, 21.0, 23.0,
];
const SHAFT_EI_N: [f64; 13] = [
    4.0, 8.0, 10.0, 12.0, 15.0, 17.0, 20.0, 23.0, 27.0, 31.0, 34.0, 37.0, 40.0,
];
const SHAFT_EI_P: [f64; 13] = [
    6.0, 12.0, 15.0, 18.0, 22.0, 26.0, 32.0, 37.0, 43.0, 50.0, 56.0, 62.0, 68.0,
];

/// ISO 286-1 Table 2: Lower fundamental deviations `ei` (µm) for shaft `s` including sub-steps above 50 mm.
const SHAFT_EI_S_SUBSTEPS: [(f64, f64); 22] = [
    (3.0, 14.0),
    (6.0, 19.0),
    (10.0, 23.0),
    (18.0, 28.0),
    (30.0, 35.0),
    (50.0, 43.0),
    (65.0, 53.0),
    (80.0, 59.0),
    (100.0, 71.0),
    (120.0, 79.0),
    (140.0, 92.0),
    (160.0, 100.0),
    (180.0, 108.0),
    (200.0, 122.0),
    (225.0, 130.0),
    (250.0, 140.0),
    (280.0, 158.0),
    (315.0, 170.0),
    (355.0, 190.0),
    (400.0, 208.0),
    (450.0, 232.0),
    (500.0, 252.0),
];

/// Supported ISO 286 fundamental deviation letters (case determines hole vs shaft).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Iso286Letter {
    E,
    F,
    G,
    H,
    Js,
    K,
    M,
    N,
    P,
    S,
}

impl Iso286Letter {
    pub fn as_str(self, is_hole: bool) -> &'static str {
        match (self, is_hole) {
            (Self::E, true) => "E",
            (Self::F, true) => "F",
            (Self::G, true) => "G",
            (Self::H, true) => "H",
            (Self::Js, true) => "JS",
            (Self::K, true) => "K",
            (Self::M, true) => "M",
            (Self::N, true) => "N",
            (Self::P, true) => "P",
            (Self::S, true) => "S",
            (Self::E, false) => "e",
            (Self::F, false) => "f",
            (Self::G, false) => "g",
            (Self::H, false) => "h",
            (Self::Js, false) => "js",
            (Self::K, false) => "k",
            (Self::M, false) => "m",
            (Self::N, false) => "n",
            (Self::P, false) => "p",
            (Self::S, false) => "s",
        }
    }
}

/// Parsed ISO 286 tolerance zone (e.g., `"H7"`, `"g6"`, `"js6"`, `"p6"`, `"K7"`).
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Iso286Zone {
    pub letter: Iso286Letter,
    pub grade: u8,
    pub is_hole: bool,
}

impl fmt::Display for Iso286Zone {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}{}", self.letter.as_str(self.is_hole), self.grade)
    }
}

/// Parsed ISO 286 hole/shaft mating fit specification (e.g., `"H7/g6"`, `"H7/p6"`, `"H7/js6"`).
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Iso286FitSpec {
    pub hole: Iso286Zone,
    pub shaft: Iso286Zone,
}

impl fmt::Display for Iso286FitSpec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}/{}", self.hole, self.shaft)
    }
}

/// Resulting upper/lower limit deviations (µm) and physical size limits (mm) for an ISO 286 zone.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Iso286Limits {
    pub nominal_mm: f64,
    pub upper_dev_um: f64,
    pub lower_dev_um: f64,
    pub min_mm: f64,
    pub max_mm: f64,
}

/// Classification of an ISO 286 mating fit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Iso286FitClass {
    Clearance,
    Transition,
    Interference,
}

impl Iso286FitClass {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Clearance => "Clearance",
            Self::Transition => "Transition",
            Self::Interference => "Interference",
        }
    }
}

impl fmt::Display for Iso286FitClass {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Complete ISO 286-2 mating fit evaluation for a hole/shaft pair at `nominal_mm`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Iso286FitResult {
    pub nominal_mm: f64,
    pub spec: Iso286FitSpec,
    pub hole: Iso286Limits,
    pub shaft: Iso286Limits,
    pub min_clearance_um: f64,
    pub max_clearance_um: f64,
    pub fit_class: Iso286FitClass,
    pub summary: String,
}

/// Look up the 0-based diameter step index in [`ISO286_DIAMETER_STEPS`] for `nominal_mm ∈ (1.0, 500.0]`.
pub fn diameter_step_index(nominal_mm: f64) -> Result<usize, String> {
    if !nominal_mm.is_finite() || nominal_mm <= 1.0 || nominal_mm > 500.0 {
        return Err(format!(
            "ISO 286 nominal diameter {nominal_mm:.3} mm is outside supported range (1.0, 500.0] mm"
        ));
    }
    for (idx, &(_, hi)) in ISO286_DIAMETER_STEPS.iter().enumerate() {
        if nominal_mm <= hi {
            return Ok(idx);
        }
    }
    Err(format!(
        "ISO 286 nominal diameter {nominal_mm:.3} mm exceeds 500.0 mm"
    ))
}

/// Look up standard tolerance grade width `IT_grade` in micrometers (`µm`) for `grade ∈ 5..=11`.
pub fn standard_tolerance_um(nominal_mm: f64, grade: u8) -> Result<f64, String> {
    if !(5..=11).contains(&grade) {
        return Err(format!(
            "Unsupported ISO 286 IT grade IT{grade} (supported: IT5..=IT11)"
        ));
    }
    let step = diameter_step_index(nominal_mm)?;
    Ok(IT_TABLE_UM[step][(grade - 4) as usize])
}

/// ISO 286-1 Table 3 delta increment `Δ = IT_n - IT_{n-1}` (µm) for grades `5..=8`.
fn iso286_delta_um(step: usize, grade: u8) -> f64 {
    let idx = (grade - 4) as usize;
    IT_TABLE_UM[step][idx] - IT_TABLE_UM[step][idx - 1]
}

fn shaft_ei_s(nominal_mm: f64) -> f64 {
    for &(hi, ei) in &SHAFT_EI_S_SUBSTEPS {
        if nominal_mm <= hi {
            return ei;
        }
    }
    SHAFT_EI_S_SUBSTEPS[SHAFT_EI_S_SUBSTEPS.len() - 1].1
}

/// Parse an ISO 286 tolerance zone string such as `"H7"`, `"g6"`, `"js6"`, `"JS7"`, `"p6"`, `"s6"`.
pub fn parse_iso286_zone(raw: &str) -> Result<Iso286Zone, String> {
    let s = raw.trim();
    if s.len() < 2 {
        return Err(format!("Invalid ISO 286 tolerance zone `{raw}`"));
    }
    let split_idx = s
        .find(|c: char| c.is_ascii_digit())
        .ok_or_else(|| format!("Missing IT grade digits in ISO 286 zone `{raw}`"))?;
    let letters = &s[..split_idx];
    let digits = &s[split_idx..];

    if letters.is_empty() || !digits.chars().all(|c| c.is_ascii_digit()) {
        return Err(format!("Malformed ISO 286 tolerance zone `{raw}`"));
    }

    let (letter, is_hole) = match letters {
        "E" => (Iso286Letter::E, true),
        "F" => (Iso286Letter::F, true),
        "G" => (Iso286Letter::G, true),
        "H" => (Iso286Letter::H, true),
        "JS" => (Iso286Letter::Js, true),
        "K" => (Iso286Letter::K, true),
        "M" => (Iso286Letter::M, true),
        "N" => (Iso286Letter::N, true),
        "P" => (Iso286Letter::P, true),
        "S" => (Iso286Letter::S, true),
        "e" => (Iso286Letter::E, false),
        "f" => (Iso286Letter::F, false),
        "g" => (Iso286Letter::G, false),
        "h" => (Iso286Letter::H, false),
        "js" => (Iso286Letter::Js, false),
        "k" => (Iso286Letter::K, false),
        "m" => (Iso286Letter::M, false),
        "n" => (Iso286Letter::N, false),
        "p" => (Iso286Letter::P, false),
        "s" => (Iso286Letter::S, false),
        _ => {
            return Err(format!(
                "Unsupported ISO 286 deviation letter `{letters}` in `{raw}` (supported holes: E,F,G,H,JS,K,M,N,P,S; shafts: e,f,g,h,js,k,m,n,p,s)"
            ));
        }
    };

    let grade: u8 = digits
        .parse()
        .map_err(|_| format!("Invalid IT grade `{digits}` in `{raw}`"))?;
    if !(5..=11).contains(&grade) {
        return Err(format!(
            "Unsupported ISO 286 grade IT{grade} in `{raw}` (supported: IT5..=IT11)"
        ));
    }

    Ok(Iso286Zone {
        letter,
        grade,
        is_hole,
    })
}

/// Parse an ISO 286 mating fit string such as `"H7/g6"`, `"H7/f7"`, `"H7/js6"`, `"H7/p6"`, `"H7/s6"`.
pub fn parse_iso286_fit(raw: &str) -> Result<Iso286FitSpec, String> {
    let s = raw.trim();
    let (lhs, rhs) = s.split_once('/').ok_or_else(|| {
        format!("Invalid ISO 286 fit `{raw}`: expected `<Hole>/<Shaft>` such as `H7/g6`")
    })?;
    if rhs.contains('/') {
        return Err(format!(
            "Invalid ISO 286 fit `{raw}`: multiple `/` separators"
        ));
    }
    let hole = parse_iso286_zone(lhs)?;
    let shaft = parse_iso286_zone(rhs)?;
    if !hole.is_hole {
        return Err(format!(
            "Invalid ISO 286 fit `{raw}`: left zone `{lhs}` must be an uppercase hole tolerance (e.g. `H7`)"
        ));
    }
    if shaft.is_hole {
        return Err(format!(
            "Invalid ISO 286 fit `{raw}`: right zone `{rhs}` must be a lowercase shaft tolerance (e.g. `g6`)"
        ));
    }
    Ok(Iso286FitSpec { hole, shaft })
}

/// Evaluate exact ISO 286-1/2 upper and lower limit deviations (`µm`) and size limits (`mm`)
/// for a single hole or shaft tolerance zone at `nominal_mm`.
pub fn evaluate_iso286_zone(nominal_mm: f64, zone: &Iso286Zone) -> Result<Iso286Limits, String> {
    let step = diameter_step_index(nominal_mm)?;
    let it = standard_tolerance_um(nominal_mm, zone.grade)?;

    let (upper_dev_um, lower_dev_um) = if !zone.is_hole {
        // Shafts (ISO 286-1 Table 2)
        match zone.letter {
            Iso286Letter::E => {
                let es = SHAFT_ES_E[step];
                (es, es - it)
            }
            Iso286Letter::F => {
                let es = SHAFT_ES_F[step];
                (es, es - it)
            }
            Iso286Letter::G => {
                let es = SHAFT_ES_G[step];
                (es, es - it)
            }
            Iso286Letter::H => (0.0, -it),
            Iso286Letter::Js => (0.5 * it, -0.5 * it),
            Iso286Letter::K => {
                let ei = if zone.grade <= 7 {
                    SHAFT_EI_K_4_TO_7[step]
                } else {
                    0.0
                };
                (ei + it, ei)
            }
            Iso286Letter::M => {
                let ei = SHAFT_EI_M[step];
                (ei + it, ei)
            }
            Iso286Letter::N => {
                let ei = SHAFT_EI_N[step];
                (ei + it, ei)
            }
            Iso286Letter::P => {
                let ei = SHAFT_EI_P[step];
                (ei + it, ei)
            }
            Iso286Letter::S => {
                let ei = shaft_ei_s(nominal_mm);
                (ei + it, ei)
            }
        }
    } else {
        // Holes (ISO 286-1 Table 3)
        match zone.letter {
            Iso286Letter::E => {
                let ei = -SHAFT_ES_E[step];
                (ei + it, ei)
            }
            Iso286Letter::F => {
                let ei = -SHAFT_ES_F[step];
                (ei + it, ei)
            }
            Iso286Letter::G => {
                let ei = -SHAFT_ES_G[step];
                (ei + it, ei)
            }
            Iso286Letter::H => (it, 0.0),
            Iso286Letter::Js => (0.5 * it, -0.5 * it),
            Iso286Letter::K => {
                let es = if zone.grade <= 8 {
                    if step == 0 {
                        0.0
                    } else {
                        -SHAFT_EI_K_4_TO_7[step] + iso286_delta_um(step, zone.grade)
                    }
                } else {
                    0.0
                };
                (es, es - it)
            }
            Iso286Letter::M => {
                let es = if zone.grade <= 8 {
                    -SHAFT_EI_M[step] + iso286_delta_um(step, zone.grade)
                } else {
                    -SHAFT_EI_M[step]
                };
                (es, es - it)
            }
            Iso286Letter::N => {
                let es = if step == 0 {
                    -SHAFT_EI_N[0]
                } else if zone.grade <= 8 {
                    -SHAFT_EI_N[step] + iso286_delta_um(step, zone.grade)
                } else {
                    0.0
                };
                (es, es - it)
            }
            Iso286Letter::P => {
                let es = if step == 0 || zone.grade > 7 {
                    -SHAFT_EI_P[step]
                } else {
                    -SHAFT_EI_P[step] + iso286_delta_um(step, zone.grade)
                };
                (es, es - it)
            }
            Iso286Letter::S => {
                let ei_s = shaft_ei_s(nominal_mm);
                let es = if step == 0 || zone.grade > 7 {
                    -ei_s
                } else {
                    -ei_s + iso286_delta_um(step, zone.grade)
                };
                (es, es - it)
            }
        }
    };

    Ok(Iso286Limits {
        nominal_mm,
        upper_dev_um,
        lower_dev_um,
        min_mm: nominal_mm + lower_dev_um * 1e-3,
        max_mm: nominal_mm + upper_dev_um * 1e-3,
    })
}

/// Evaluate an ISO 286-2 mating fit (`Hole/Shaft`) at `nominal_mm`.
pub fn evaluate_iso286_fit(
    nominal_mm: f64,
    spec: &Iso286FitSpec,
) -> Result<Iso286FitResult, String> {
    let hole = evaluate_iso286_zone(nominal_mm, &spec.hole)?;
    let shaft = evaluate_iso286_zone(nominal_mm, &spec.shaft)?;

    let min_clearance_um = hole.lower_dev_um - shaft.upper_dev_um;
    let max_clearance_um = hole.upper_dev_um - shaft.lower_dev_um;

    let fit_class = if min_clearance_um >= 0.0 {
        Iso286FitClass::Clearance
    } else if max_clearance_um <= 0.0 {
        Iso286FitClass::Interference
    } else {
        Iso286FitClass::Transition
    };

    let summary = format!(
        "Ø{nominal_mm:.3} {spec}: hole ({:+.1}/{:+.1} µm -> {:.4}..{:.4} mm), shaft ({:+.1}/{:+.1} µm -> {:.4}..{:.4} mm), {} [{:+.1}..{:+.1} µm]",
        hole.upper_dev_um,
        hole.lower_dev_um,
        hole.min_mm,
        hole.max_mm,
        shaft.upper_dev_um,
        shaft.lower_dev_um,
        shaft.min_mm,
        shaft.max_mm,
        fit_class,
        min_clearance_um,
        max_clearance_um
    );

    Ok(Iso286FitResult {
        nominal_mm,
        spec: spec.clone(),
        hole,
        shaft,
        min_clearance_um,
        max_clearance_um,
        fit_class,
        summary,
    })
}

/// Evaluate measured machined hole and shaft diameters against an ISO 286-2 fit specification,
/// emitting a [`DiagnosticCode::Fit`] [`CheckItem`] with exact micrometer clearance/interference.
pub fn check_machined_fit(
    nominal_mm: f64,
    fit_spec: &str,
    measured_hole_mm: f64,
    measured_shaft_mm: f64,
) -> CheckItem {
    let parsed = parse_iso286_fit(fit_spec).and_then(|spec| evaluate_iso286_fit(nominal_mm, &spec));
    let fit = match parsed {
        Ok(res) => res,
        Err(err) => {
            return CheckItem {
                code: DiagnosticCode::Fit,
                severity: Severity::Fail,
                title: format!("ISO 286 fit `{fit_spec}`"),
                face: None,
                detail: err,
                measured: format!("Ø{measured_hole_mm:.4} / Ø{measured_shaft_mm:.4} mm"),
                limit: format!("Valid ISO 286 fit ({fit_spec})"),
                evidence: EvidenceKind::Exact,
                calibration: "ISO 286-1/2".into(),
            };
        }
    };

    const EPS_MM: f64 = 1e-6;
    let hole_dev_um = (measured_hole_mm - nominal_mm) * 1000.0;
    let shaft_dev_um = (measured_shaft_mm - nominal_mm) * 1000.0;
    let actual_clearance_um = (measured_hole_mm - measured_shaft_mm) * 1000.0;

    let hole_ok = measured_hole_mm >= fit.hole.min_mm - EPS_MM
        && measured_hole_mm <= fit.hole.max_mm + EPS_MM;
    let shaft_ok = measured_shaft_mm >= fit.shaft.min_mm - EPS_MM
        && measured_shaft_mm <= fit.shaft.max_mm + EPS_MM;
    let clearance_ok = actual_clearance_um >= fit.min_clearance_um - 1e-3
        && actual_clearance_um <= fit.max_clearance_um + 1e-3;

    let passed = hole_ok && shaft_ok && clearance_ok;
    let severity = if passed {
        Severity::Pass
    } else {
        Severity::Fail
    };

    let mut issues = Vec::new();
    if !hole_ok {
        issues.push(format!(
            "hole Ø{measured_hole_mm:.4} mm ({hole_dev_um:+.1} µm) outside {} [{:+.1}, {:+.1} µm]",
            fit.spec.hole, fit.hole.lower_dev_um, fit.hole.upper_dev_um
        ));
    }
    if !shaft_ok {
        issues.push(format!(
            "shaft Ø{measured_shaft_mm:.4} mm ({shaft_dev_um:+.1} µm) outside {} [{:+.1}, {:+.1} µm]",
            fit.spec.shaft, fit.shaft.lower_dev_um, fit.shaft.upper_dev_um
        ));
    }

    let kind_word = if actual_clearance_um < 0.0 {
        "interference"
    } else {
        "clearance"
    };
    let detail = if passed {
        format!(
            "Ø{nominal_mm:.2} {} ({}) verified: hole Ø{measured_hole_mm:.4} mm ({hole_dev_um:+.1} µm), shaft Ø{measured_shaft_mm:.4} mm ({shaft_dev_um:+.1} µm) -> {kind_word} {actual_clearance_um:+.1} µm inside [{:+.1}, {:+.1} µm].",
            fit.spec, fit.fit_class, fit.min_clearance_um, fit.max_clearance_um
        )
    } else {
        format!(
            "Ø{nominal_mm:.2} {} ({}) out of tolerance: {} (measured {kind_word} {actual_clearance_um:+.1} µm vs allowed [{:+.1}, {:+.1} µm]).",
            fit.spec,
            fit.fit_class,
            issues.join("; "),
            fit.min_clearance_um,
            fit.max_clearance_um
        )
    };

    CheckItem {
        code: DiagnosticCode::Fit,
        severity,
        title: format!("ISO 286 Ø{nominal_mm:.2} {} fit", fit.spec),
        face: None,
        detail,
        measured: format!("{actual_clearance_um:+.1} µm ({kind_word})"),
        limit: format!(
            "[{:+.1}, {:+.1} µm] ({})",
            fit.min_clearance_um, fit.max_clearance_um, fit.fit_class
        ),
        evidence: EvidenceKind::Exact,
        calibration: "ISO 286-1/2".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn textbook_iso286_2_exact_values() {
        // Ø20 H7 = +21 / 0 µm; Ø20 g6 = -7 / -20 µm; H7/g6 = +7 .. +41 µm Clearance
        let f_g6 = evaluate_iso286_fit(20.0, &parse_iso286_fit("H7/g6").unwrap()).unwrap();
        assert_eq!(f_g6.hole.upper_dev_um, 21.0);
        assert_eq!(f_g6.hole.lower_dev_um, 0.0);
        assert_eq!(f_g6.shaft.upper_dev_um, -7.0);
        assert_eq!(f_g6.shaft.lower_dev_um, -20.0);
        assert_eq!(f_g6.min_clearance_um, 7.0);
        assert_eq!(f_g6.max_clearance_um, 41.0);
        assert_eq!(f_g6.fit_class, Iso286FitClass::Clearance);

        // Ø20 H7/p6: p6 = +35 / +22 µm; interference -35 .. -1 µm
        let f_p6 = evaluate_iso286_fit(20.0, &parse_iso286_fit("H7/p6").unwrap()).unwrap();
        assert_eq!(f_p6.shaft.upper_dev_um, 35.0);
        assert_eq!(f_p6.shaft.lower_dev_um, 22.0);
        assert_eq!(f_p6.min_clearance_um, -35.0);
        assert_eq!(f_p6.max_clearance_um, -1.0);
        assert_eq!(f_p6.fit_class, Iso286FitClass::Interference);

        // Ø20 H7/js6: js6 = +6.5 / -6.5 µm; transition -6.5 .. +27.5 µm
        let f_js6 = evaluate_iso286_fit(20.0, &parse_iso286_fit("H7/js6").unwrap()).unwrap();
        assert_eq!(f_js6.shaft.upper_dev_um, 6.5);
        assert_eq!(f_js6.shaft.lower_dev_um, -6.5);
        assert_eq!(f_js6.min_clearance_um, -6.5);
        assert_eq!(f_js6.max_clearance_um, 27.5);
        assert_eq!(f_js6.fit_class, Iso286FitClass::Transition);

        // Ø50 H7/f7: H7 (+25/0), f7 (-25/-50), clearance +25 .. +75 µm
        let f_f7 = evaluate_iso286_fit(50.0, &parse_iso286_fit("H7/f7").unwrap()).unwrap();
        assert_eq!(f_f7.hole.upper_dev_um, 25.0);
        assert_eq!(f_f7.hole.lower_dev_um, 0.0);
        assert_eq!(f_f7.shaft.upper_dev_um, -25.0);
        assert_eq!(f_f7.shaft.lower_dev_um, -50.0);
        assert_eq!(f_f7.min_clearance_um, 25.0);
        assert_eq!(f_f7.max_clearance_um, 75.0);
        assert_eq!(f_f7.fit_class, Iso286FitClass::Clearance);

        // Ø10 H7/h6: H7 (+15/0), h6 (0/-9), clearance 0 .. +24 µm
        let f_h6 = evaluate_iso286_fit(10.0, &parse_iso286_fit("H7/h6").unwrap()).unwrap();
        assert_eq!(f_h6.hole.upper_dev_um, 15.0);
        assert_eq!(f_h6.hole.lower_dev_um, 0.0);
        assert_eq!(f_h6.shaft.upper_dev_um, 0.0);
        assert_eq!(f_h6.shaft.lower_dev_um, -9.0);
        assert_eq!(f_h6.min_clearance_um, 0.0);
        assert_eq!(f_h6.max_clearance_um, 24.0);
        assert_eq!(f_h6.fit_class, Iso286FitClass::Clearance);
    }

    #[test]
    fn check_machined_fit_pass_and_fail_bounds() {
        let pass = check_machined_fit(20.0, "H7/g6", 20.010, 19.988);
        assert_eq!(pass.code, DiagnosticCode::Fit);
        assert_eq!(pass.severity, Severity::Pass);
        assert!(pass.measured.contains("+22.0 µm"));

        let fail_hole = check_machined_fit(20.0, "H7/g6", 20.035, 19.988);
        assert_eq!(fail_hole.code, DiagnosticCode::Fit);
        assert_eq!(fail_hole.severity, Severity::Fail);
        assert!(fail_hole.detail.contains("hole"));

        let fail_shaft = check_machined_fit(20.0, "H7/p6", 20.010, 20.010);
        assert_eq!(fail_shaft.code, DiagnosticCode::Fit);
        assert_eq!(fail_shaft.severity, Severity::Fail);
        assert!(fail_shaft.detail.contains("shaft"));
    }
}
