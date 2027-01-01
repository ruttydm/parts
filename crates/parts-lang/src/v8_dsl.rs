//! Additive v8 continuum, aerospace and tribology declarations. Lines are
//! one-based. Fields take bare numbers in the named units, rules spell units out.
#![forbid(unsafe_code)]

use crate::ast::{declaration_args, declaration_field, logical_statements};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StabilityDecl {
    pub line: usize,
    pub bc: Option<String>,
    pub axial_load_n: Option<f64>,
    pub shell_knockdown: Option<bool>,
    pub rpm: Option<f64>,
    pub balance_grade: Option<String>,
    pub min_separation_pct: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DemDecl {
    pub line: usize,
    pub soil: Option<String>,
    pub gravity_m_s2: Option<f64>,
    pub wheel_load_n: Option<f64>,
    pub slip_ratio: Option<f64>,
    pub hopper_orifice_mm: Option<f64>,
    pub particle_dia_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TribologyDecl {
    pub line: usize,
    pub lubricant: Option<String>,
    pub load_n: Option<f64>,
    pub rpm: Option<f64>,
    pub roughness_um: Option<f64>,
    pub target_hours: Option<f64>,
    pub gear_module_mm: Option<f64>,
    pub teeth: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VibroDecl {
    pub line: usize,
    pub profile: Option<String>,
    pub q_factor: Option<f64>,
    pub duration_s: Option<f64>,
    pub srs_peak_g: Option<f64>,
    pub srs_pulse_ms: Option<f64>,
    pub material: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadiationDecl {
    pub line: usize,
    pub orbit: Option<String>,
    pub beta_deg: Option<f64>,
    pub coating: Option<String>,
    pub mli_layers: Option<u32>,
    pub internal_w: Option<f64>,
    pub min_temp_c: Option<f64>,
    pub max_temp_c: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MagnetoDecl {
    pub line: usize,
    pub core: Option<String>,
    pub ampere_turns: Option<f64>,
    pub air_gap_mm: Option<f64>,
    pub rpm: Option<f64>,
    pub freq_hz: Option<f64>,
    pub coil_field_t: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WaveOpticsDecl {
    pub line: usize,
    pub wavelength_nm: Option<f64>,
    pub aperture_mm: Option<f64>,
    pub focal_mm: Option<f64>,
    pub coating: Option<String>,
    pub laser_w: Option<f64>,
    pub substrate: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlasmaDecl {
    pub line: usize,
    pub mode: Option<String>,
    pub propellant: Option<String>,
    pub accel_v: Option<f64>,
    pub grid: Option<String>,
    pub mission_hours: Option<f64>,
    pub altitude_km: Option<f64>,
    pub mirror_ratio: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum V8MustRule {
    BuckleSf { min_sf: f64 },
    WhirlMargin { min_pct: f64 },
    SinkageRatio { max_ratio: f64 },
    EhlLambda { min_lambda: f64 },
    BearingLife { min_hours: f64 },
    VibeDamage { max_damage: f64 },
    RadTemp { min_c: f64, max_c: f64 },
    RadMax { max_c: f64 },
    RadMin { min_c: f64 },
    BField { max_t: f64 },
    Strehl { min_ratio: f64 },
    SputterLife { min_hours: f64 },
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct V8Declarations {
    pub stability: Option<StabilityDecl>,
    pub dem: Option<DemDecl>,
    pub tribology: Option<TribologyDecl>,
    pub vibro: Option<VibroDecl>,
    pub radiation: Option<RadiationDecl>,
    pub magneto: Option<MagnetoDecl>,
    pub wave_optics: Option<WaveOpticsDecl>,
    pub plasma: Option<PlasmaDecl>,
    pub must_rules: Vec<V8MustRule>,
    pub errors: Vec<String>,
}

fn quoted(s: &str) -> Result<String, String> {
    let inner = s
        .strip_prefix('"')
        .and_then(|v| v.strip_suffix('"'))
        .ok_or_else(|| format!("expected quoted string, got '{s}'"))?;
    let mut out = String::new();
    let mut chars = inner.chars();
    while let Some(c) = chars.next() {
        match c {
            '\\' => match chars.next() {
                Some(escaped @ ('"' | '\\')) => out.push(escaped),
                _ => return Err("invalid escape".into()),
            },
            '"' => return Err("unexpected quote".into()),
            _ => out.push(c),
        }
    }
    if out.trim().is_empty() {
        return Err("empty string".into());
    }
    Ok(out)
}

fn choice(s: &str, values: &[&str]) -> Result<String, String> {
    let name = quoted(s)?;
    if values.contains(&name.as_str()) {
        Ok(name)
    } else {
        Err(format!(
            "expected one of {}, got '{name}'",
            values.join(", ")
        ))
    }
}

fn number(s: &str) -> Result<f64, String> {
    s.trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("#UNIT! expected finite number, got '{s}'"))
}

fn positive(s: &str) -> Result<f64, String> {
    let n = number(s)?;
    if n <= 0.0 {
        return Err("#UNIT! expected positive value".into());
    }
    Ok(n)
}

fn nonnegative(s: &str) -> Result<f64, String> {
    let n = number(s)?;
    if n < 0.0 {
        return Err("#UNIT! expected nonnegative value".into());
    }
    Ok(n)
}

fn bounded(s: &str, min: f64, max: f64) -> Result<f64, String> {
    let n = number(s)?;
    if !(min..=max).contains(&n) {
        return Err(format!("#UNIT! expected value in {min}..{max}, got '{s}'"));
    }
    Ok(n)
}

fn count(s: &str, min: u32) -> Result<u32, String> {
    s.parse::<u32>()
        .ok()
        .filter(|&n| n >= min)
        .ok_or_else(|| format!("#UNIT! expected integer >= {min}, got '{s}'"))
}

fn temperature(s: &str) -> Result<f64, String> {
    let c = number(s)?;
    if c < -273.15 {
        return Err("#UNIT! temperature below absolute zero".into());
    }
    Ok(c)
}

fn check_range(min_c: f64, max_c: f64) -> Result<(), String> {
    if min_c > max_c {
        return Err("#UNIT! minimum temperature exceeds maximum".into());
    }
    Ok(())
}

fn boolean(s: &str) -> Result<bool, String> {
    s.parse()
        .map_err(|_| format!("expected true or false, got '{s}'"))
}

fn magnitude<'a>(s: &'a str, unit: &str) -> Result<&'a str, String> {
    s.trim()
        .strip_suffix(unit)
        .map(str::trim)
        .ok_or_else(|| format!("#UNIT! expected {unit}, got '{s}'"))
}

struct Fields(BTreeMap<String, String>);

impl Fields {
    fn get<T>(
        &mut self,
        key: &str,
        parse: impl FnOnce(&str) -> Result<T, String>,
    ) -> Result<Option<T>, String> {
        self.0
            .remove(key)
            .as_deref()
            .map(parse)
            .transpose()
            .map_err(|e| format!("{key}: {e}"))
    }
}

// Commit only a fully validated block so extraction can recover at the next statement.
fn block<T>(
    slot: &mut Option<T>,
    kind: &str,
    body: &str,
    line: usize,
    parse: impl FnOnce(&mut Fields) -> Result<T, String>,
) -> Result<(), String> {
    if slot.is_some() {
        return Err(format!("duplicate {kind} declaration"));
    }
    let mut fields = Fields(BTreeMap::new());
    for arg in declaration_args(body, line)? {
        let (key, value) = declaration_field(&arg).ok_or("expected field: value")?;
        if fields.0.insert(key.into(), value.into()).is_some() {
            return Err(format!("duplicate field '{key}'"));
        }
    }
    let value = parse(&mut fields)?;
    if let Some(key) = fields.0.keys().next() {
        return Err(format!("unknown {kind} field '{key}'"));
    }
    *slot = Some(value);
    Ok(())
}

impl V8Declarations {
    /// Consume a logical statement. Rules are recorded but also passed on to the core parser.
    pub fn consume(&mut self, text: &str, line: usize) -> Result<bool, String> {
        self.statement(text.trim(), line)
            .map_err(|e| format!("line {line}: {e}"))
    }

    fn statement(&mut self, text: &str, line: usize) -> Result<bool, String> {
        if let Some(expr) = text.strip_prefix("must ") {
            if let Some(rule) = rule(expr.trim())? {
                self.must_rules.push(rule);
            }
            return Ok(false);
        }
        let kind = text
            .split([' ', '\t', '\n', '{', '('])
            .next()
            .unwrap_or_default();
        let body = || {
            let rest = text[kind.len()..].trim();
            rest.strip_prefix('{')
                .and_then(|s| s.strip_suffix('}'))
                .or_else(|| rest.strip_prefix('(')?.strip_suffix(')'))
                .ok_or_else(|| format!("expected {kind} {{ ... }} or {kind}(...)"))
        };
        match kind {
            "stability" => block(&mut self.stability, kind, body()?, line, |f| {
                Ok(StabilityDecl {
                    line,
                    bc: f.get("bc", |s| {
                        choice(
                            s,
                            &["pinned_pinned", "fixed_free", "fixed_pinned", "fixed_fixed"],
                        )
                    })?,
                    axial_load_n: f.get("axial_load_n", positive)?,
                    shell_knockdown: f.get("shell_knockdown", boolean)?,
                    rpm: f.get("rpm", nonnegative)?,
                    balance_grade: f
                        .get("balance_grade", |s| choice(s, &["G1.0", "G2.5", "G6.3"]))?,
                    min_separation_pct: f.get("min_separation_pct", |s| bounded(s, 0.0, 100.0))?,
                })
            })?,
            "dem" => block(&mut self.dem, kind, body()?, line, |f| {
                Ok(DemDecl {
                    line,
                    soil: f.get("soil", |s| {
                        choice(s, &["lunar_regolith", "dry_sand", "loose_clay", "wet_loam"])
                    })?,
                    gravity_m_s2: f.get("gravity_m_s2", positive)?,
                    wheel_load_n: f.get("wheel_load_n", positive)?,
                    slip_ratio: f.get("slip_ratio", |s| bounded(s, 0.0, 1.0))?,
                    hopper_orifice_mm: f.get("hopper_orifice_mm", positive)?,
                    particle_dia_mm: f.get("particle_dia_mm", positive)?,
                })
            })?,
            "tribology" => block(&mut self.tribology, kind, body()?, line, |f| {
                Ok(TribologyDecl {
                    line,
                    lubricant: f.get("lubricant", |s| {
                        choice(s, &["iso_vg32", "iso_vg68", "iso_vg220", "pao46", "dry"])
                    })?,
                    load_n: f.get("load_n", positive)?,
                    rpm: f.get("rpm", nonnegative)?,
                    roughness_um: f.get("roughness_um", positive)?,
                    target_hours: f.get("target_hours", positive)?,
                    gear_module_mm: f.get("gear_module_mm", positive)?,
                    teeth: f.get("teeth", |s| count(s, 1))?,
                })
            })?,
            "vibro" => block(&mut self.vibro, kind, body()?, line, |f| {
                Ok(VibroDecl {
                    line,
                    profile: f.get("profile", |s| {
                        choice(s, &["nasa_gevs", "falcon9", "mil810h_truck"])
                    })?,
                    q_factor: f.get("q_factor", positive)?,
                    duration_s: f.get("duration_s", positive)?,
                    srs_peak_g: f.get("srs_peak_g", positive)?,
                    srs_pulse_ms: f.get("srs_pulse_ms", positive)?,
                    material: f.get("material", quoted)?,
                })
            })?,
            "radiation" => block(&mut self.radiation, kind, body()?, line, |f| {
                let min_temp_c = f.get("min_temp_c", temperature)?;
                let max_temp_c = f.get("max_temp_c", temperature)?;
                if let (Some(min), Some(max)) = (min_temp_c, max_temp_c) {
                    check_range(min, max)?;
                }
                Ok(RadiationDecl {
                    line,
                    orbit: f.get("orbit", |s| {
                        choice(s, &["leo_400", "geo", "lunar_surface", "deep_space"])
                    })?,
                    beta_deg: f.get("beta_deg", |s| bounded(s, -90.0, 90.0))?,
                    coating: f.get("coating", |s| {
                        choice(
                            s,
                            &[
                                "black_anodize",
                                "white_paint",
                                "gold_mli",
                                "bare_aluminum",
                                "solar_cell",
                            ],
                        )
                    })?,
                    mli_layers: f.get("mli_layers", |s| count(s, 0))?,
                    internal_w: f.get("internal_w", nonnegative)?,
                    min_temp_c,
                    max_temp_c,
                })
            })?,
            "magneto" => block(&mut self.magneto, kind, body()?, line, |f| {
                Ok(MagnetoDecl {
                    line,
                    core: f.get("core", |s| {
                        choice(s, &["m19", "steel_1018", "permendur", "ferrite", "air"])
                    })?,
                    ampere_turns: f.get("ampere_turns", nonnegative)?,
                    air_gap_mm: f.get("air_gap_mm", nonnegative)?,
                    rpm: f.get("rpm", nonnegative)?,
                    freq_hz: f.get("freq_hz", nonnegative)?,
                    coil_field_t: f.get("coil_field_t", nonnegative)?,
                })
            })?,
            "wave_optics" => block(&mut self.wave_optics, kind, body()?, line, |f| {
                Ok(WaveOpticsDecl {
                    line,
                    wavelength_nm: f.get("wavelength_nm", positive)?,
                    aperture_mm: f.get("aperture_mm", positive)?,
                    focal_mm: f.get("focal_mm", positive)?,
                    coating: f.get("coating", |s| {
                        choice(s, &["bare", "ar_mgf2", "bragg_9pair"])
                    })?,
                    laser_w: f.get("laser_w", nonnegative)?,
                    substrate: f.get("substrate", |s| {
                        choice(s, &["fused_silica", "bk7", "znse", "sapphire"])
                    })?,
                })
            })?,
            "plasma" => block(&mut self.plasma, kind, body()?, line, |f| {
                Ok(PlasmaDecl {
                    line,
                    mode: f.get("mode", |s| choice(s, &["ion_thruster", "tokamak", "dsmc"]))?,
                    propellant: f.get("propellant", |s| choice(s, &["xe", "kr", "ar", "n2"]))?,
                    accel_v: f.get("accel_v", positive)?,
                    grid: f.get("grid", |s| choice(s, &["molybdenum", "carbon"]))?,
                    mission_hours: f.get("mission_hours", positive)?,
                    altitude_km: f.get("altitude_km", nonnegative)?,
                    mirror_ratio: f.get("mirror_ratio", |s| {
                        let ratio = number(s)?;
                        if ratio < 1.0 {
                            return Err("#UNIT! expected mirror ratio >= 1".into());
                        }
                        Ok(ratio)
                    })?,
                })
            })?,
            _ => return Ok(false),
        }
        Ok(true)
    }
}

/// Parse v8 statements independently of geometry. Inspect `errors` before using
/// partial results. Unrelated statements are left to their respective parsers.
pub fn parse_v8_declarations(source: &str) -> V8Declarations {
    let mut out = V8Declarations::default();
    match logical_statements(source) {
        Ok(statements) => {
            for (line, text) in statements {
                if let Err(e) = out.consume(&text, line) {
                    out.errors.push(e);
                }
            }
        }
        Err(e) => out.errors.push(e),
    }
    out
}

fn comparison<'a>(s: &'a str, operator: &str) -> Result<&'a str, String> {
    s.strip_prefix(operator)
        .map(str::trim)
        .ok_or_else(|| format!("expected {operator}, got '{s}'"))
}

// Keep the operator even when it immediately follows the metric name.
fn rule_head(s: &str) -> (&str, &str) {
    let end = s
        .find(|c: char| c.is_whitespace() || matches!(c, '<' | '>' | '='))
        .unwrap_or(s.len());
    (&s[..end], s[end..].trim())
}

fn rule(expr: &str) -> Result<Option<V8MustRule>, String> {
    let (name, rest) = rule_head(expr);
    let result = match name {
        "buckle_sf" => V8MustRule::BuckleSf {
            min_sf: positive(comparison(rest, ">=")?)?,
        },
        "whirl_margin" => V8MustRule::WhirlMargin {
            min_pct: bounded(magnitude(comparison(rest, ">=")?, "%")?, 0.0, 100.0)?,
        },
        "sinkage_ratio" => V8MustRule::SinkageRatio {
            max_ratio: bounded(comparison(rest, "<=")?, 0.0, 1.0)?,
        },
        "ehl_lambda" => V8MustRule::EhlLambda {
            min_lambda: positive(comparison(rest, ">=")?)?,
        },
        "bearing_life" => V8MustRule::BearingLife {
            min_hours: positive(magnitude(comparison(rest, ">=")?, "h")?)?,
        },
        "vibe_damage" => V8MustRule::VibeDamage {
            max_damage: nonnegative(comparison(rest, "<=")?)?,
        },
        "rad_temp" => {
            let range = rest
                .strip_prefix("in")
                .filter(|s| s.starts_with(char::is_whitespace))
                .ok_or("expected in followed by a temperature range")?;
            let (lo, hi) = range
                .split_once("..")
                .ok_or("expected temperature range in C .. C")?;
            let min_c = temperature(magnitude(lo, "C")?)?;
            let max_c = temperature(magnitude(hi, "C")?)?;
            check_range(min_c, max_c)?;
            V8MustRule::RadTemp { min_c, max_c }
        }
        "rad_max" => V8MustRule::RadMax {
            max_c: temperature(magnitude(comparison(rest, "<=")?, "C")?)?,
        },
        "rad_min" => V8MustRule::RadMin {
            min_c: temperature(magnitude(comparison(rest, ">=")?, "C")?)?,
        },
        "b_field" => V8MustRule::BField {
            max_t: nonnegative(magnitude(comparison(rest, "<=")?, "T")?)?,
        },
        "strehl" => V8MustRule::Strehl {
            min_ratio: bounded(comparison(rest, ">=")?, 0.0, 1.0)?,
        },
        "sputter_life" => V8MustRule::SputterLife {
            min_hours: positive(magnitude(comparison(rest, ">=")?, "h")?)?,
        },
        _ => return Ok(None),
    };
    Ok(Some(result))
}
