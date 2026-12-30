//! Additive v7 craft, compliance and product lifecycle declarations. Lines are
//! one-based. Fields take bare numbers in the named units, rules spell units out.
#![forbid(unsafe_code)]

use crate::ast::{declaration_args, declaration_field, logical_statements};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComplyDecl {
    pub line: usize,
    pub standard: Option<String>,
    pub finger_probe: Option<String>,
    pub max_touch_temp_c: Option<f64>,
    pub flame_rating: Option<String>,
    pub rohs: Option<bool>,
    pub reach: Option<bool>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeelDecl {
    pub line: usize,
    pub mechanism: Option<String>,
    pub peak_force_n: Option<f64>,
    pub min_snap_ratio: Option<f64>,
    pub sound_material: Option<String>,
    pub target_t60_ms: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ErgoDecl {
    pub line: usize,
    pub percentile: Option<String>,
    pub min_wrench_swing_deg: Option<f64>,
    pub max_wrist_torque_nm: Option<f64>,
    pub tool: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EnvDecl {
    pub line: usize,
    pub environment: Option<String>,
    pub uv_hours: Option<f64>,
    pub exposure: Option<String>,
    pub max_galvanic_v: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PackDecl {
    pub line: usize,
    pub box_style: Option<String>,
    pub flute: Option<String>,
    pub drop_height_mm: Option<f64>,
    pub max_shock_g: Option<f64>,
    pub foam: Option<String>,
    pub pallet: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MetalFabDecl {
    pub line: usize,
    pub process: Option<String>,
    pub alloy: Option<String>,
    pub max_warp_mm: Option<f64>,
    pub min_powder_hole_mm: Option<f64>,
    pub riser_modulus_ratio: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkageDecl {
    pub line: usize,
    pub kind: Option<String>,
    pub min_transmission_deg: Option<f64>,
    pub target_stiffness_n_mm: Option<f64>,
    pub min_sf: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RepairDecl {
    pub line: usize,
    pub min_score: Option<f64>,
    pub max_teardown_s: Option<f64>,
    pub require_non_destructive: Option<bool>,
    pub target_part: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LcaDecl {
    pub line: usize,
    pub max_kg_co2e: Option<f64>,
    pub grid: Option<String>,
    pub recycled_pct: Option<f64>,
    pub freight: Option<String>,
    pub distance_km: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MetamaterialDecl {
    pub line: usize,
    pub kind: Option<String>,
    pub target_poisson: Option<f64>,
    pub stopband_hz: Option<f64>,
    pub anisotropy_ratio: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum V7MustRule {
    Comply { standard: String },
    FeelSnapRatio { min_ratio: f64 },
    FeelPeakForce { max_n: f64 },
    WrenchSwing { min_deg: f64 },
    Galvanic { max_v: f64 },
    PackShock { max_g: f64 },
    WeldWarp { max_mm: f64 },
    Transmission { min_deg: f64 },
    RepairScore { min_score: f64 },
    RepairTime { max_s: f64 },
    Carbon { max_kg_co2e: f64 },
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct V7Declarations {
    pub comply: Option<ComplyDecl>,
    pub feel: Option<FeelDecl>,
    pub ergo: Option<ErgoDecl>,
    pub env: Option<EnvDecl>,
    pub pack: Option<PackDecl>,
    pub metal_fab: Option<MetalFabDecl>,
    pub linkage: Option<LinkageDecl>,
    pub repair: Option<RepairDecl>,
    pub lca: Option<LcaDecl>,
    pub metamaterial: Option<MetamaterialDecl>,
    pub must_rules: Vec<V7MustRule>,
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

fn bounded(s: &str, max: f64) -> Result<f64, String> {
    let n = number(s)?;
    if !(0.0..=max).contains(&n) {
        return Err(format!("#UNIT! expected value in 0..{max}, got '{s}'"));
    }
    Ok(n)
}

fn standard(s: &str) -> Result<String, String> {
    choice(s, &["iec62368", "en71", "ce", "ul94"])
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

impl V7Declarations {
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
            "comply" => block(&mut self.comply, kind, body()?, line, |f| {
                Ok(ComplyDecl {
                    line,
                    standard: f.get("standard", standard)?,
                    finger_probe: f.get("finger_probe", |s| choice(s, &["adult", "child"]))?,
                    max_touch_temp_c: f.get("max_touch_temp_c", nonnegative)?,
                    flame_rating: f
                        .get("flame_rating", |s| choice(s, &["V-0", "V-1", "V-2", "HB"]))?,
                    rohs: f.get("rohs", boolean)?,
                    reach: f.get("reach", boolean)?,
                })
            })?,
            "feel" => block(&mut self.feel, kind, body()?, line, |f| {
                Ok(FeelDecl {
                    line,
                    mechanism: f.get("mechanism", |s| {
                        choice(s, &["snap_dome", "cantilever", "detent"])
                    })?,
                    peak_force_n: f.get("peak_force_n", positive)?,
                    min_snap_ratio: f.get("min_snap_ratio", |s| bounded(s, 1.0))?,
                    sound_material: f.get("sound_material", |s| {
                        choice(s, &["aluminum", "steel", "abs", "pc", "petg", "tpu"])
                    })?,
                    target_t60_ms: f.get("target_t60_ms", positive)?,
                })
            })?,
            "ergo" => block(&mut self.ergo, kind, body()?, line, |f| {
                Ok(ErgoDecl {
                    line,
                    percentile: f.get("percentile", |s| {
                        choice(s, &["p5_female", "p50_mixed", "p95_male"])
                    })?,
                    min_wrench_swing_deg: f.get("min_wrench_swing_deg", |s| bounded(s, 360.0))?,
                    max_wrist_torque_nm: f.get("max_wrist_torque_nm", nonnegative)?,
                    tool: f.get("tool", |s| {
                        choice(s, &["hex_key", "screwdriver", "solder_iron"])
                    })?,
                })
            })?,
            "env" => block(&mut self.env, kind, body()?, line, |f| {
                Ok(EnvDecl {
                    line,
                    environment: f.get("environment", |s| {
                        choice(s, &["indoor", "outdoor", "marine", "industrial"])
                    })?,
                    uv_hours: f.get("uv_hours", nonnegative)?,
                    exposure: f.get("exposure", |s| {
                        choice(s, &["acetone", "ipa", "fuel", "salt_spray", "oil", "none"])
                    })?,
                    max_galvanic_v: f.get("max_galvanic_v", nonnegative)?,
                })
            })?,
            "pack" => block(&mut self.pack, kind, body()?, line, |f| {
                Ok(PackDecl {
                    line,
                    box_style: f.get("box_style", |s| choice(s, &["fefco_0201", "fefco_0427"]))?,
                    flute: f.get("flute", |s| choice(s, &["B", "E"]))?,
                    drop_height_mm: f.get("drop_height_mm", positive)?,
                    max_shock_g: f.get("max_shock_g", positive)?,
                    foam: f.get("foam", |s| choice(s, &["eva_30", "eva_45", "pu_25"]))?,
                    pallet: f.get("pallet", |s| choice(s, &["euro", "us_gma"]))?,
                })
            })?,
            "metal_fab" => block(&mut self.metal_fab, kind, body()?, line, |f| {
                Ok(MetalFabDecl {
                    line,
                    process: f.get("process", |s| choice(s, &["casting", "welding", "lpbf"]))?,
                    alloy: f.get("alloy", quoted)?,
                    max_warp_mm: f.get("max_warp_mm", nonnegative)?,
                    min_powder_hole_mm: f.get("min_powder_hole_mm", positive)?,
                    riser_modulus_ratio: f.get("riser_modulus_ratio", positive)?,
                })
            })?,
            "linkage" => block(&mut self.linkage, kind, body()?, line, |f| {
                Ok(LinkageDecl {
                    line,
                    kind: f.get("kind", |s| {
                        choice(
                            s,
                            &[
                                "four_bar",
                                "six_bar",
                                "flexure_stage",
                                "flexure_notch",
                                "flexure_cross",
                            ],
                        )
                    })?,
                    min_transmission_deg: f.get("min_transmission_deg", |s| bounded(s, 90.0))?,
                    target_stiffness_n_mm: f.get("target_stiffness_n_mm", positive)?,
                    min_sf: f.get("min_sf", positive)?,
                })
            })?,
            "repair" => block(&mut self.repair, kind, body()?, line, |f| {
                Ok(RepairDecl {
                    line,
                    min_score: f.get("min_score", |s| bounded(s, 10.0))?,
                    max_teardown_s: f.get("max_teardown_s", nonnegative)?,
                    require_non_destructive: f.get("require_non_destructive", boolean)?,
                    target_part: f.get("target_part", quoted)?,
                })
            })?,
            "lca" => block(&mut self.lca, kind, body()?, line, |f| {
                Ok(LcaDecl {
                    line,
                    max_kg_co2e: f.get("max_kg_co2e", nonnegative)?,
                    grid: f.get("grid", |s| choice(s, &["eu", "us", "global", "renewable"]))?,
                    recycled_pct: f.get("recycled_pct", |s| bounded(s, 100.0))?,
                    freight: f.get("freight", |s| choice(s, &["ocean", "rail", "truck", "air"]))?,
                    distance_km: f.get("distance_km", nonnegative)?,
                })
            })?,
            "metamaterial" => block(&mut self.metamaterial, kind, body()?, line, |f| {
                Ok(MetamaterialDecl {
                    line,
                    kind: f.get("kind", |s| {
                        choice(
                            s,
                            &[
                                "auxetic_reentrant",
                                "auxetic_chiral",
                                "phononic_bragg",
                                "phononic_helmholtz",
                                "thermal_aniso",
                            ],
                        )
                    })?,
                    // Auxetic structures have a negative effective Poisson ratio.
                    target_poisson: f.get("target_poisson", number)?,
                    stopband_hz: f.get("stopband_hz", positive)?,
                    anisotropy_ratio: f.get("anisotropy_ratio", positive)?,
                })
            })?,
            _ => return Ok(false),
        }
        Ok(true)
    }
}

/// Parse v7 statements independently of geometry. Inspect `errors` before using
/// partial results. Unrelated statements are left to their respective parsers.
pub fn parse_v7_declarations(source: &str) -> V7Declarations {
    let mut out = V7Declarations::default();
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

fn rule(expr: &str) -> Result<Option<V7MustRule>, String> {
    let (name, rest) = rule_head(expr);
    let result = match name {
        "comply" => V7MustRule::Comply {
            standard: standard(rest)?,
        },
        "feel" => {
            let (metric, limit) = rule_head(rest);
            match metric {
                "snap_ratio" => V7MustRule::FeelSnapRatio {
                    min_ratio: bounded(comparison(limit, ">=")?, 1.0)?,
                },
                "peak_force" => V7MustRule::FeelPeakForce {
                    max_n: positive(magnitude(comparison(limit, "<=")?, "N")?)?,
                },
                _ => return Err("expected feel snap_ratio or feel peak_force".into()),
            }
        }
        "wrench_swing" => V7MustRule::WrenchSwing {
            min_deg: bounded(magnitude(comparison(rest, ">=")?, "deg")?, 360.0)?,
        },
        "galvanic" => V7MustRule::Galvanic {
            max_v: nonnegative(magnitude(comparison(rest, "<=")?, "V")?)?,
        },
        "pack_shock" => V7MustRule::PackShock {
            max_g: positive(magnitude(comparison(rest, "<=")?, "g")?)?,
        },
        "weld_warp" => V7MustRule::WeldWarp {
            max_mm: nonnegative(magnitude(comparison(rest, "<=")?, "mm")?)?,
        },
        "transmission" => V7MustRule::Transmission {
            min_deg: bounded(magnitude(comparison(rest, ">=")?, "deg")?, 90.0)?,
        },
        "repair_score" => V7MustRule::RepairScore {
            min_score: bounded(comparison(rest, ">=")?, 10.0)?,
        },
        "repair_time" => V7MustRule::RepairTime {
            max_s: nonnegative(magnitude(comparison(rest, "<=")?, "s")?)?,
        },
        "carbon" => V7MustRule::Carbon {
            max_kg_co2e: nonnegative(magnitude(comparison(rest, "<=")?, "kg_co2e")?)?,
        },
        _ => return Ok(None),
    };
    Ok(Some(result))
}
