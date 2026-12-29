//! Additive v6 multi-physics declarations. Lines are one-based. Unit suffixes
//! on field names specify the unit of bare numbers. Other lengths require units.
#![forbid(unsafe_code)]

use crate::ast::{declaration_args, declaration_field, logical_statements};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EmDecl {
    pub line: usize,
    pub freq_ghz: Option<f64>,
    pub standard: Option<String>,
    pub seam_gap_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MpmDecl {
    pub line: usize,
    pub drop_height_m: Option<f64>,
    pub material: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MultiphaseDecl {
    pub line: usize,
    pub ip_rating: Option<String>,
    pub depth_m: Option<f64>,
    pub gasket: Option<String>,
    pub squeeze_pct: Option<f64>,
    pub heat_w: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BatteryDecl {
    pub line: usize,
    pub chemistry: Option<String>,
    pub cells: Option<usize>,
    pub barrier: Option<String>,
    pub barrier_mm: Option<f64>,
    pub cycles: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IgaDecl {
    pub line: usize,
    pub feature: Option<String>,
    pub load_n: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CompressibleDecl {
    pub line: usize,
    pub mach_inlet: Option<f64>,
    pub area_ratio: Option<f64>,
    pub chamber_bar: Option<f64>,
    pub gas: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DurabilityDecl {
    pub line: usize,
    pub years: Option<f64>,
    pub rh_pct: Option<f64>,
    pub temp_c: Option<f64>,
    pub cycles: Option<u64>,
    pub layup: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurrogateDecl {
    pub line: usize,
    pub samples: Option<usize>,
    pub max_ood_radius: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum V6MustRule {
    EmiBelow { standard: String, distance_m: f64 },
    ReturnLoss { max_db: f64, freq_ghz: f64 },
    SurviveImpact { height_m: f64 },
    SealIp { rating: String, face: String },
    ContainRunaway { cell: usize, minutes: f64 },
    SurviveSwelling { cycles: u32 },
    NozzleThrust { min_n: f64 },
    DurabilityYears { years: f64, rh_pct: f64 },
    FatigueLife { min_cycles: u64 },
    LaminateMargin { min_sf: f64 },
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct V6Declarations {
    pub em: Option<EmDecl>,
    pub mpm: Option<MpmDecl>,
    pub multiphase: Option<MultiphaseDecl>,
    pub battery: Option<BatteryDecl>,
    pub iga: Option<IgaDecl>,
    pub compressible: Option<CompressibleDecl>,
    pub durability: Option<DurabilityDecl>,
    pub surrogate: Option<SurrogateDecl>,
    pub must_rules: Vec<V6MustRule>,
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

fn percentage(s: &str) -> Result<f64, String> {
    let n = number(s)?;
    if !(0.0..=100.0).contains(&n) {
        return Err("#UNIT! percentage must be in 0..100".into());
    }
    Ok(n)
}

fn count<T: std::str::FromStr + PartialOrd + From<u8>>(s: &str) -> Result<T, String> {
    s.trim()
        .parse::<T>()
        .ok()
        .filter(|n| *n > T::from(0))
        .ok_or_else(|| format!("expected positive integer, got '{s}'"))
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

impl V6Declarations {
    pub(crate) fn consume(&mut self, text: &str, line: usize) -> Result<bool, String> {
        self.statement(text, line)
            .map_err(|e| format!("line {line}: {e}"))
    }

    fn statement(&mut self, text: &str, line: usize) -> Result<bool, String> {
        if let Some(expr) = text.strip_prefix("must ") {
            if let Some(rule) = rule(expr.trim())? {
                self.must_rules.push(rule);
            }
            // Keep the original must clause in PartsProgram as well.
            return Ok(false);
        }
        let kind = text
            .split([' ', '\t', '\n', '{'])
            .next()
            .unwrap_or_default();
        let body = || {
            text[kind.len()..]
                .trim()
                .strip_prefix('{')
                .and_then(|s| s.strip_suffix('}'))
                .ok_or_else(|| format!("expected {kind} {{ ... }}"))
        };
        match kind {
            "em" => block(&mut self.em, kind, body()?, line, |f| {
                Ok(EmDecl {
                    line,
                    freq_ghz: f.get("freq_ghz", positive)?,
                    standard: f.get("standard", quoted)?,
                    seam_gap_mm: f.get("seam_gap", |s| nonnegative(magnitude(s, "mm")?))?,
                })
            })?,
            "mpm" => block(&mut self.mpm, kind, body()?, line, |f| {
                Ok(MpmDecl {
                    line,
                    drop_height_m: f.get("drop_height", |s| positive(magnitude(s, "m")?))?,
                    material: f.get("material", |s| choice(s, &["pla_brittle", "tpu_95a"]))?,
                })
            })?,
            "multiphase" => block(&mut self.multiphase, kind, body()?, line, |f| {
                Ok(MultiphaseDecl {
                    line,
                    ip_rating: f.get("ip_rating", |s| choice(s, &["ip67", "ip68"]))?,
                    depth_m: f.get("depth_m", positive)?,
                    gasket: f.get("gasket", quoted)?,
                    squeeze_pct: f.get("squeeze_pct", percentage)?,
                    heat_w: f.get("heat_w", nonnegative)?,
                })
            })?,
            "battery" => block(&mut self.battery, kind, body()?, line, |f| {
                Ok(BatteryDecl {
                    line,
                    chemistry: f.get("chemistry", |s| {
                        choice(s, &["nmc811", "lfp", "nca", "lipo"])
                    })?,
                    cells: f.get("cells", count)?,
                    barrier: f.get("barrier", quoted)?,
                    barrier_mm: f.get("barrier_mm", nonnegative)?,
                    cycles: f.get("cycles", count)?,
                })
            })?,
            "iga" => block(&mut self.iga, kind, body()?, line, |f| {
                Ok(IgaDecl {
                    line,
                    feature: f.get("feature", |s| choice(s, &["fillet", "bore"]))?,
                    load_n: f.get("load_n", number)?,
                })
            })?,
            "compressible" => block(&mut self.compressible, kind, body()?, line, |f| {
                Ok(CompressibleDecl {
                    line,
                    mach_inlet: f.get("mach_inlet", nonnegative)?,
                    area_ratio: f.get("area_ratio", positive)?,
                    chamber_bar: f.get("chamber_bar", positive)?,
                    gas: f.get("gas", |s| choice(s, &["air", "methalox"]))?,
                })
            })?,
            "durability" => block(&mut self.durability, kind, body()?, line, |f| {
                Ok(DurabilityDecl {
                    line,
                    years: f.get("years", positive)?,
                    rh_pct: f.get("rh_pct", percentage)?,
                    temp_c: f.get("temp_c", number)?,
                    cycles: f.get("cycles", count)?,
                    layup: f.get("layup", quoted)?,
                })
            })?,
            "surrogate" => block(&mut self.surrogate, kind, body()?, line, |f| {
                Ok(SurrogateDecl {
                    line,
                    samples: f.get("samples", count)?,
                    max_ood_radius: f.get("max_ood_radius", positive)?,
                })
            })?,
            _ => return Ok(false),
        }
        Ok(true)
    }
}

/// Parse v6 statements independently of geometry. Inspect `errors` before using
/// partial results. Unrelated statements are left to their respective parsers.
pub fn parse_v6_declarations(source: &str) -> V6Declarations {
    let mut out = V6Declarations::default();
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

fn token(s: &str) -> Result<String, String> {
    let s = s.trim();
    if s.starts_with('"') {
        return quoted(s);
    }
    if s.is_empty()
        || !s
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || "_.[]#-".contains(c))
    {
        return Err(format!("invalid name '{s}'"));
    }
    Ok(s.into())
}

fn at(s: &str) -> Result<(&str, &str), String> {
    s.rsplit_once(" at ")
        .ok_or_else(|| format!("expected 'at' in '{s}'"))
}

fn minimum(s: &str) -> Result<&str, String> {
    s.strip_prefix(">=")
        .map(str::trim)
        .ok_or_else(|| format!("expected >=, got '{s}'"))
}

fn rule(expr: &str) -> Result<Option<V6MustRule>, String> {
    let (name, rest) = expr.split_once(char::is_whitespace).unwrap_or((expr, ""));
    let rest = rest.trim();
    let result = match name {
        "emi" => {
            let (standard, distance) = at(rest
                .strip_prefix("below ")
                .ok_or("expected emi below <standard> at <distance> m")?)?;
            V6MustRule::EmiBelow {
                standard: token(standard)?,
                distance_m: positive(magnitude(distance, "m")?)?,
            }
        }
        "return_loss" => {
            let (limit, frequency) = at(rest
                .strip_prefix("<=")
                .ok_or("expected return_loss <= <limit> dB at <frequency> GHz")?)?;
            V6MustRule::ReturnLoss {
                max_db: number(magnitude(limit, "dB")?)?,
                freq_ghz: positive(magnitude(frequency, "GHz")?)?,
            }
        }
        "survive" => {
            let (event, value) = rest.split_once(char::is_whitespace).unwrap_or((rest, ""));
            match event {
                "impact" => V6MustRule::SurviveImpact {
                    height_m: positive(magnitude(value, "m")?)?,
                },
                "swelling" => V6MustRule::SurviveSwelling {
                    cycles: count(magnitude(value, "cycles")?)?,
                },
                // Earlier versions own "survive drop" and other survival rules.
                _ => return Ok(None),
            }
        }
        "seal" => {
            let (rating, face) = rest
                .split_once(" on ")
                .ok_or("expected seal <rating> on <face>")?;
            let rating = token(rating)?.to_ascii_lowercase();
            if !matches!(rating.as_str(), "ip67" | "ip68") {
                return Err("expected ip67 or ip68".into());
            }
            V6MustRule::SealIp {
                rating,
                face: token(face)?,
            }
        }
        "contain" if rest == "runaway" || rest.starts_with("runaway ") => {
            let (cell, duration) = rest
                .strip_prefix("runaway cell ")
                .and_then(|s| s.split_once(" for "))
                .ok_or("expected contain runaway cell <index> for <duration> min")?;
            V6MustRule::ContainRunaway {
                cell: cell
                    .trim()
                    .parse()
                    .map_err(|_| "expected nonnegative cell index")?,
                minutes: positive(magnitude(duration, "min")?)?,
            }
        }
        "nozzle_thrust" => V6MustRule::NozzleThrust {
            min_n: positive(magnitude(minimum(rest)?, "N")?)?,
        },
        "durability" => {
            let (years, humidity) = at(minimum(rest)?)?;
            V6MustRule::DurabilityYears {
                years: positive(magnitude(years, "years")?)?,
                rh_pct: percentage(magnitude(magnitude(humidity, "RH")?, "%")?)?,
            }
        }
        "fatigue_life" => V6MustRule::FatigueLife {
            min_cycles: count(magnitude(minimum(rest)?, "cycles")?)?,
        },
        "laminate_margin" => V6MustRule::LaminateMargin {
            min_sf: positive(minimum(rest)?)?,
        },
        _ => return Ok(None),
    };
    Ok(Some(result))
}
