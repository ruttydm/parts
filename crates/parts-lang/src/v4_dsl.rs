//! Typed, additive declarations for the v4 compilers. Source line numbers are
//! one-based. Missing fields remain absent so engines can supply their own defaults.
#![forbid(unsafe_code)]
use crate::ast::{declaration_args, logical_statements};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoldDecl {
    pub line: usize,
    pub pull: Option<String>,
    pub min_draft_deg: Option<f64>,
    pub polymer: Option<String>,
    pub steel: Option<String>,
    pub cavities: Option<u32>,
    pub gate_mm: Option<[f64; 3]>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CircuitDecl {
    pub line: usize,
    pub battery: Option<String>,
    pub max_current_a: Option<f64>,
    pub mosfet_rds_mohm: Option<f64>,
    pub bus_v: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControllerDecl {
    pub line: usize,
    pub mode: Option<String>,
    pub kp: Option<f64>,
    pub ki: Option<f64>,
    pub kd: Option<f64>,
    pub dt_s: Option<f64>,
    pub duration_s: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpticsDecl {
    pub line: usize,
    pub name: String,
    pub kind: Option<String>,
    pub origin_mm: Option<[f64; 3]>,
    pub dir: Option<[f64; 3]>,
    pub fov_h_deg: Option<f64>,
    pub fov_v_deg: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RfDecl {
    pub line: usize,
    pub name: String,
    pub freq_ghz: Option<f64>,
    pub origin_mm: Option<[f64; 3]>,
    pub keepout_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FactoryDecl {
    pub line: usize,
    pub quantities: Option<Vec<u32>>,
    pub region: Option<String>,
    pub provider: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum V4MustRule {
    Draft { min_deg: f64 },
    KeepAmpacity,
    ClearFov { name: String },
    ClearRf { name: String },
    UnitCost { max_eur: f64, qty: u32 },
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct V4Declarations {
    pub mold: Option<MoldDecl>,
    pub circuit: Option<CircuitDecl>,
    pub controller: Option<ControllerDecl>,
    pub optics: Vec<OpticsDecl>,
    pub rf: Vec<RfDecl>,
    pub factory: Option<FactoryDecl>,
    pub must_rules: Vec<V4MustRule>,
    pub errors: Vec<String>,
}

fn quoted(s: &str) -> Result<String, String> {
    let inner = s
        .strip_prefix('"')
        .and_then(|v| v.strip_suffix('"'))
        .ok_or_else(|| format!("expected a quoted string, got '{s}'"))?;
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

fn identifier(s: &str) -> Result<String, String> {
    if !s.is_empty() && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        Ok(s.to_owned())
    } else {
        Err(format!("invalid identifier '{s}'"))
    }
}

fn number(s: &str) -> Result<f64, String> {
    s.trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("#UNIT! expected finite number, got '{s}'"))
}

fn amount(s: &str, unit: &str) -> Result<f64, String> {
    number(
        s.strip_suffix(unit)
            .ok_or_else(|| format!("#UNIT! expected {unit}, got '{s}'"))?,
    )
}

fn seconds(s: &str) -> Result<f64, String> {
    let v = if s.ends_with("ms") {
        amount(s, "ms")? / 1000.0
    } else {
        amount(s, "s")?
    };
    if v <= 0.0 {
        return Err("#UNIT! time must be positive".into());
    }
    Ok(v)
}

fn positive(s: &str) -> Result<u32, String> {
    s.trim()
        .parse::<u32>()
        .ok()
        .filter(|&v| v > 0)
        .ok_or_else(|| format!("expected positive integer, got '{s}'"))
}

fn vector(s: &str) -> Result<[f64; 3], String> {
    let values = s
        .strip_prefix('(')
        .and_then(|v| v.strip_suffix(')'))
        .ok_or("expected (x, y, z)")?
        .split(',')
        .map(number)
        .collect::<Result<Vec<_>, _>>()?;
    values
        .try_into()
        .map_err(|_| "expected three coordinates".into())
}

fn quantities(s: &str) -> Result<Vec<u32>, String> {
    let values = s
        .strip_prefix('[')
        .and_then(|v| v.strip_suffix(']'))
        .ok_or("expected [quantities]")?;
    values
        .split_terminator(',')
        .map(positive)
        .collect::<Result<Vec<_>, _>>()
        .and_then(|v| {
            if v.is_empty() {
                Err("empty quantity list".into())
            } else {
                Ok(v)
            }
        })
}

fn rule(text: &str) -> Result<Option<V4MustRule>, String> {
    let Some(rest) = text.strip_prefix("must ") else {
        return Ok(None);
    };
    let rest = rest.trim();
    Ok(Some(if let Some(rhs) = rest.strip_prefix("draft ") {
        V4MustRule::Draft {
            min_deg: amount(
                rhs.trim()
                    .strip_prefix(">=")
                    .ok_or("expected draft >= angle")?
                    .trim(),
                "deg",
            )?,
        }
    } else if rest == "keep ampacity" {
        V4MustRule::KeepAmpacity
    } else if let Some(name) = rest.strip_prefix("clear fov ") {
        V4MustRule::ClearFov {
            name: quoted(name.trim())?,
        }
    } else if let Some(name) = rest.strip_prefix("clear rf ") {
        V4MustRule::ClearRf {
            name: quoted(name.trim())?,
        }
    } else if let Some(rhs) = rest.strip_prefix("unit_cost ") {
        let (price, qty) = rhs
            .trim()
            .strip_prefix("<=")
            .and_then(|s| s.rsplit_once(" at "))
            .ok_or("expected unit_cost <= price EUR at quantity")?;
        let max_eur = amount(price.trim(), "EUR")?;
        if max_eur < 0.0 {
            return Err("negative cost limit".into());
        }
        V4MustRule::UnitCost {
            max_eur,
            qty: positive(qty)?,
        }
    } else {
        return Ok(None);
    }))
}

struct Fields(BTreeMap<String, String>);

impl Fields {
    fn parse(body: &str, line: usize) -> Result<Self, String> {
        let mut fields = BTreeMap::new();
        for arg in declaration_args(body, line)? {
            let (k, v) = arg.split_once(':').ok_or("expected field: value")?;
            let k = identifier(k.trim())?;
            if fields.insert(k.clone(), v.trim().to_owned()).is_some() {
                return Err(format!("duplicate field '{k}'"));
            }
        }
        Ok(Self(fields))
    }

    fn get<T>(
        &mut self,
        field: &str,
        parse: impl FnOnce(&str) -> Result<T, String>,
    ) -> Result<Option<T>, String> {
        self.0
            .remove(field)
            .as_deref()
            .map(parse)
            .transpose()
            .map_err(|e| format!("{field}: {e}"))
    }

    fn unit(&mut self, key: &str, unit: &str) -> Result<Option<f64>, String> {
        self.get(key, |s| amount(s, unit))
    }

    fn finish(&self) -> Result<(), String> {
        if let Some(key) = self.0.keys().next() {
            return Err(format!("unknown field '{key}'"));
        }
        Ok(())
    }
}

impl V4Declarations {
    // Only blocks are consumed. Leave all must clauses in the original AST too.
    pub(crate) fn consume(&mut self, text: &str, line: usize) -> Result<bool, String> {
        self.statement(text, line)
            .map_err(|e| format!("line {line}: {e}"))
    }

    fn statement(&mut self, text: &str, line: usize) -> Result<bool, String> {
        if let Some(r) = rule(text)? {
            self.must_rules.push(r);
            return Ok(false);
        }
        let kind = text
            .split([' ', '\t', '\n', '{'])
            .next()
            .unwrap_or_default();
        if !matches!(
            kind,
            "mold" | "circuit" | "controller" | "optics" | "rf" | "factory"
        ) {
            return Ok(false);
        }
        let (header, body) = text[kind.len()..]
            .trim()
            .strip_suffix('}')
            .and_then(|s| s.split_once('{'))
            .ok_or("expected { ... }")?;
        let name = match kind {
            "optics" | "rf" => quoted(header.trim())?,
            _ if !header.trim().is_empty() => return Err(format!("unexpected name on {kind}")),
            _ => String::new(),
        };
        let mut f = Fields::parse(body, line)?;
        match kind {
            "mold" if self.mold.is_none() => {
                let decl = MoldDecl {
                    line,
                    pull: f.get("pull", |s| match s {
                        "+X" | "-X" | "+Y" | "-Y" | "+Z" | "-Z" => Ok(s.into()),
                        _ => Err("expected signed axis".into()),
                    })?,
                    min_draft_deg: f.unit("min_draft", "deg")?,
                    polymer: f.get("polymer", quoted)?,
                    steel: f.get("steel", quoted)?,
                    cavities: f.get("cavities", positive)?,
                    gate_mm: f.get("gate", vector)?,
                };
                f.finish()?;
                self.mold = Some(decl);
            }
            "circuit" if self.circuit.is_none() => {
                let decl = CircuitDecl {
                    line,
                    battery: f.get("battery", quoted)?,
                    max_current_a: f.unit("max_current", "A")?,
                    mosfet_rds_mohm: f.unit("mosfet_rds", "mOhm")?,
                    bus_v: f.unit("bus_v", "V")?,
                };
                f.finish()?;
                self.circuit = Some(decl);
            }
            "controller" if self.controller.is_none() => {
                let decl = ControllerDecl {
                    line,
                    mode: f.get("mode", identifier)?,
                    kp: f.get("kp", number)?,
                    ki: f.get("ki", number)?,
                    kd: f.get("kd", number)?,
                    dt_s: f.get("dt", seconds)?,
                    duration_s: f.get("duration", seconds)?,
                };
                f.finish()?;
                self.controller = Some(decl);
            }
            "optics" if !self.optics.iter().any(|o| o.name == name) => {
                let decl = OpticsDecl {
                    line,
                    name,
                    kind: f.get("kind", identifier)?,
                    origin_mm: f.get("origin", vector)?,
                    dir: f.get("dir", vector)?,
                    fov_h_deg: f.unit("fov_h", "deg")?,
                    fov_v_deg: f.unit("fov_v", "deg")?,
                };
                f.finish()?;
                self.optics.push(decl);
            }
            "rf" if !self.rf.iter().any(|o| o.name == name) => {
                let decl = RfDecl {
                    line,
                    name,
                    freq_ghz: f.get("freq_ghz", number)?,
                    origin_mm: f.get("origin", vector)?,
                    keepout_mm: f.unit("keepout", "mm")?,
                };
                f.finish()?;
                self.rf.push(decl);
            }
            "factory" if self.factory.is_none() => {
                let decl = FactoryDecl {
                    line,
                    quantities: f.get("quantities", quantities)?,
                    region: f.get("region", quoted)?,
                    provider: f.get("provider", quoted)?,
                };
                f.finish()?;
                self.factory = Some(decl);
            }
            _ => return Err(format!("duplicate {kind} declaration {name}")),
        }
        Ok(true)
    }
}

/// Parse v4 declarations independently of geometry. Always inspect `errors`
/// before consuming a partial document.
pub fn parse_v4_declarations(source: &str) -> V4Declarations {
    let mut out = V4Declarations::default();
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
