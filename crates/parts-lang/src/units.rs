#![forbid(unsafe_code)]

use crate::hardware::lookup_sku;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::PI;

/// Physical dimension tag enforced by the `.parts 1` dimensional typechecker (`#UNIT!`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum UnitDim {
    Scalar,
    Length,
    Area,
    Angle,
    Force,
    Stress,
    Power,
    Flow,
    Torque,
    Temperature,
    Frequency,
}

impl UnitDim {
    pub fn name(self) -> &'static str {
        match self {
            Self::Scalar => "Scalar",
            Self::Length => "Length",
            Self::Area => "Area",
            Self::Angle => "Angle",
            Self::Force => "Force",
            Self::Stress => "Stress",
            Self::Power => "Power",
            Self::Flow => "Flow",
            Self::Torque => "Torque",
            Self::Temperature => "Temperature",
            Self::Frequency => "Frequency",
        }
    }

    pub fn unit_label(self) -> &'static str {
        match self {
            Self::Scalar => "scalar",
            Self::Length => "mm",
            Self::Area => "mm²",
            Self::Angle => "deg",
            Self::Force => "N",
            Self::Stress => "MPa",
            Self::Power => "W",
            Self::Flow => "cfm",
            Self::Torque => "N*m",
            Self::Temperature => "C",
            Self::Frequency => "Hz",
        }
    }
}

/// Dimensionally typed scalar value stored in canonical units:
/// - `Length` -> `mm`
/// - `Area` -> `mm²`
/// - `Angle` -> `deg`
/// - `Force` -> `N`
/// - `Stress` -> `MPa`
/// - `Scalar` -> dimensionless
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Quantity {
    pub value: f32,
    pub dim: UnitDim,
}

impl Quantity {
    pub const fn new(value: f32, dim: UnitDim) -> Self {
        Self { value, dim }
    }

    pub const fn scalar(value: f32) -> Self {
        Self {
            value,
            dim: UnitDim::Scalar,
        }
    }

    pub const fn mm(value: f32) -> Self {
        Self {
            value,
            dim: UnitDim::Length,
        }
    }

    pub const fn deg(value: f32) -> Self {
        Self {
            value,
            dim: UnitDim::Angle,
        }
    }

    pub const fn newtons(value: f32) -> Self {
        Self {
            value,
            dim: UnitDim::Force,
        }
    }

    pub const fn mpa(value: f32) -> Self {
        Self {
            value,
            dim: UnitDim::Stress,
        }
    }

    pub fn expect_length(self, line: usize, context: &str) -> Result<f32, String> {
        match self.dim {
            UnitDim::Length => Ok(self.value),
            UnitDim::Scalar => Err(format!(
                "#UNIT! line {line}: missing length unit for {context} (got bare scalar `{}`; append `mm`, `cm`, or `in`)",
                trim_num(self.value)
            )),
            other => Err(format!(
                "#UNIT! line {line}: expected Length (mm) for {context}, got {} ({})",
                other.name(),
                other.unit_label()
            )),
        }
    }

    pub fn expect_angle(self, line: usize, context: &str) -> Result<f32, String> {
        match self.dim {
            UnitDim::Angle => Ok(self.value),
            UnitDim::Scalar => Err(format!(
                "#UNIT! line {line}: missing angle unit for {context} (got bare scalar `{}`; append `deg` or `rad`)",
                trim_num(self.value)
            )),
            other => Err(format!(
                "#UNIT! line {line}: expected Angle (deg) for {context}, got {} ({})",
                other.name(),
                other.unit_label()
            )),
        }
    }

    pub fn expect_force(self, line: usize, context: &str) -> Result<f32, String> {
        match self.dim {
            UnitDim::Force => Ok(self.value),
            UnitDim::Scalar => Err(format!(
                "#UNIT! line {line}: missing force unit for {context} (got bare scalar `{}`; append `N` or `kgf`)",
                trim_num(self.value)
            )),
            other => Err(format!(
                "#UNIT! line {line}: expected Force (N) for {context}, got {} ({})",
                other.name(),
                other.unit_label()
            )),
        }
    }

    pub fn expect_scalar(self, line: usize, context: &str) -> Result<f32, String> {
        match self.dim {
            UnitDim::Scalar => Ok(self.value),
            other => Err(format!(
                "#UNIT! line {line}: expected dimensionless Scalar for {context}, got {} ({})",
                other.name(),
                other.unit_label()
            )),
        }
    }
}

/// Convert a unit token into `(UnitDim, scale_to_canonical)`.
pub fn parse_unit_token(unit: &str) -> Option<(UnitDim, f32)> {
    match unit {
        "mm" => Some((UnitDim::Length, 1.0)),
        "cm" => Some((UnitDim::Length, 10.0)),
        "m" => Some((UnitDim::Length, 1000.0)),
        "in" | "inch" | "inches" => Some((UnitDim::Length, 25.4)),
        "mm2" | "mm²" => Some((UnitDim::Area, 1.0)),
        "cm2" | "cm²" => Some((UnitDim::Area, 100.0)),
        "deg" | "°" => Some((UnitDim::Angle, 1.0)),
        "rad" => Some((UnitDim::Angle, 180.0 / PI)),
        "N" => Some((UnitDim::Force, 1.0)),
        "kN" => Some((UnitDim::Force, 1000.0)),
        "kgf" => Some((UnitDim::Force, 9.80665)),
        "MPa" => Some((UnitDim::Stress, 1.0)),
        "GPa" => Some((UnitDim::Stress, 1000.0)),
        "kPa" => Some((UnitDim::Stress, 0.001)),
        "W" => Some((UnitDim::Power, 1.0)),
        "mW" => Some((UnitDim::Power, 0.001)),
        "kW" => Some((UnitDim::Power, 1000.0)),
        "cfm" | "CFM" => Some((UnitDim::Flow, 1.0)),
        "Nm" | "N*m" | "N·m" => Some((UnitDim::Torque, 1.0)),
        "Nmm" | "N*mm" => Some((UnitDim::Torque, 0.001)),
        "C" | "°C" | "degC" => Some((UnitDim::Temperature, 1.0)),
        "K" => Some((UnitDim::Temperature, 1.0)),
        "Hz" => Some((UnitDim::Frequency, 1.0)),
        "kHz" => Some((UnitDim::Frequency, 1000.0)),
        "%" => Some((UnitDim::Scalar, 0.01)),
        "scalar" | "ul" | "t" | "count" | "teeth" | "fins" => Some((UnitDim::Scalar, 1.0)),
        _ => None,
    }
}

/// Compute Levenshtein edit distance between two strings (UTF-8 char-safe, O(N*M) time, O(M) space).
pub fn levenshtein(a: &str, b: &str) -> usize {
    let ac: Vec<char> = a.chars().collect();
    let bc: Vec<char> = b.chars().collect();
    let n = ac.len();
    let m = bc.len();
    if n == 0 {
        return m;
    }
    if m == 0 {
        return n;
    }
    let mut prev: Vec<usize> = (0..=m).collect();
    let mut curr = vec![0usize; m + 1];
    for i in 1..=n {
        curr[0] = i;
        for j in 1..=m {
            let cost = usize::from(ac[i - 1] != bc[j - 1]);
            curr[j] = (prev[j] + 1).min(curr[j - 1] + 1).min(prev[j - 1] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[m]
}

/// Find the closest matching candidate to `needle` using case-insensitive Levenshtein edit distance.
///
/// Returns `Some(best)` when edit distance is within threshold (`<= 3` and `<= needle.len() / 2`
/// for needles of length >= 2, or `<= 1` for 2–3 char identifiers), tie-breaking deterministically.
pub fn closest_match<'a>(
    needle: &str,
    candidates: impl IntoIterator<Item = &'a str>,
) -> Option<String> {
    let needle_trimmed = needle.trim();
    let needle_lower = needle_trimmed.to_ascii_lowercase();
    let needle_len = needle_lower.chars().count();
    if needle_len < 2 {
        return None;
    }
    let threshold = (needle_len / 2).clamp(1, 3);
    let mut best: Option<(usize, &str)> = None;
    for cand in candidates {
        let cand_trimmed = cand.trim();
        if cand_trimmed.is_empty() {
            continue;
        }
        let cand_lower = cand_trimmed.to_ascii_lowercase();
        let dist = levenshtein(&needle_lower, &cand_lower);
        if dist <= threshold {
            let replace = match best {
                None => true,
                Some((best_d, best_s)) => {
                    dist < best_d || (dist == best_d && cand_trimmed < best_s)
                }
            };
            if replace {
                best = Some((dist, cand_trimmed));
            }
        }
    }
    best.map(|(_, s)| s.to_string())
}

const KNOWN_UNITS: &[&str] = &[
    "mm", "cm", "m", "in", "mm2", "cm2", "deg", "rad", "N", "kN", "kgf", "MPa", "GPa", "kPa", "W",
    "mW", "kW", "cfm", "Nm", "N*m", "Nmm", "C", "K", "Hz", "kHz", "%", "scalar", "t", "count",
    "teeth", "fins",
];

const KNOWN_HARDWARE_FIELDS: &[&str] = &[
    "od",
    "outer_d",
    "id",
    "inner_d",
    "length",
    "len",
    "height",
    "width",
    "thickness",
    "pilot_d",
    "pilot",
    "bore",
    "clearance",
    "clearance_d",
    "head_d",
    "head_h",
    "cost",
    "unit_cost",
];

const KNOWN_MATH_FUNCS: &[&str] = &[
    "min", "max", "abs", "sqrt", "sin", "cos", "tan", "clamp", "floor", "ceil", "round", "hypot",
    "atan2",
];

/// Convert a raw value + unit token into a canonical `Quantity`.
pub fn quantity_from_unit(val: f32, unit: &str, line: usize) -> Result<Quantity, String> {
    let Some((dim, scale)) = parse_unit_token(unit) else {
        let hint = closest_match(unit, KNOWN_UNITS.iter().copied())
            .map(|s| format!(" — did you mean `{s}`?"))
            .unwrap_or_default();
        return Err(format!(
            "#UNIT! line {line}: unknown physical unit `{unit}`{hint} (supported: mm, cm, in, mm², deg, rad, N, kgf, MPa, %)"
        ));
    };
    Ok(Quantity::new(val * scale, dim))
}

/// Environment mapping variable/param names and bought hardware aliases (`buy_name.field`)
/// to dimensionally typed `Quantity` values.
#[derive(Debug, Clone, Default)]
pub struct UnitEnv {
    pub vars: BTreeMap<String, Quantity>,
    /// Maps bought alias name (e.g. `"bearing"`, `"insert"`) to its SKU string.
    pub bought_skus: BTreeMap<String, String>,
}

impl UnitEnv {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert_var(&mut self, name: impl Into<String>, q: Quantity) {
        self.vars.insert(name.into(), q);
    }

    pub fn insert_bought(&mut self, alias: impl Into<String>, sku: impl Into<String>) {
        self.bought_skus.insert(alias.into(), sku.into());
    }

    pub fn lookup_var(&self, name: &str, line: usize) -> Result<Quantity, String> {
        if let Some(&q) = self.vars.get(name) {
            return Ok(q);
        }
        if name.eq_ignore_ascii_case("pi") {
            return Ok(Quantity::scalar(PI));
        }
        let hint = closest_match(
            name,
            self.vars
                .keys()
                .map(String::as_str)
                .chain(std::iter::once("pi")),
        )
        .map(|s| format!(" — did you mean `{s}`?"))
        .unwrap_or_default();
        Err(format!("line {line}: unknown identifier `{name}`{hint}"))
    }

    pub fn lookup_field(&self, obj: &str, field: &str, line: usize) -> Result<Quantity, String> {
        let Some(sku) = self.bought_skus.get(obj) else {
            let hint = closest_match(obj, self.bought_skus.keys().map(String::as_str))
                .map(|s| format!(" — did you mean `{s}`?"))
                .unwrap_or_default();
            return Err(format!(
                "line {line}: unknown hardware/object `{obj}` in `{obj}.{field}`{hint}"
            ));
        };
        let Some(spec) = lookup_sku(sku) else {
            return Err(format!(
                "line {line}: SKU `{sku}` for `{obj}` is not in the Open Hardware Pack catalog"
            ));
        };
        match field {
            "od" | "outer_d" => Ok(Quantity::mm(spec.od_mm)),
            "id" | "inner_d" => Ok(Quantity::mm(spec.id_mm)),
            "length" | "len" | "height" | "width" | "thickness" => Ok(Quantity::mm(spec.length_mm)),
            "pilot_d" | "pilot" | "bore" => Ok(Quantity::mm(spec.pilot_d_mm)),
            "clearance" | "clearance_d" => Ok(Quantity::mm(spec.clearance_d_mm)),
            "head_d" => Ok(Quantity::mm(spec.head_d_mm)),
            "head_h" => Ok(Quantity::mm(spec.head_h_mm)),
            "cost" | "unit_cost" => Ok(Quantity::scalar(spec.unit_cost_eur)),
            _ => {
                let hint = closest_match(field, KNOWN_HARDWARE_FIELDS.iter().copied())
                    .map(|s| format!(" — did you mean `{obj}.{s}`?"))
                    .unwrap_or_default();
                Err(format!(
                    "line {line}: unknown hardware field `{field}` on `{obj}`{hint} (SKU `{sku}`; available: od, id, length, width, pilot_d, clearance, head_d, head_h, cost)"
                ))
            }
        }
    }
}

/// Evaluate a dimensional expression string into a canonical `Quantity`.
///
/// Supports:
/// - Numeric literals with attached or space-separated units (`20 mm`, `2.5cm`, `1 in`, `45 deg`, `0.5 rad`, `35 N`, `10 kgf`, `50%`)
/// - Operators: `+`, `-`, `*`, `/`, unary `+`/`-`, parentheses `(...)`
/// - Functions: `min(...)`, `max(...)`, `clamp(val, lo, hi)`, `abs(...)`, `sqrt(...)`, `floor(...)`, `ceil(...)`, `round(...)`, `hypot(a, b)`, `atan2(y, x)`, `sin(...)`, `cos(...)`, `tan(...)`
/// - Variable lookup (`wall`, `bore_d`) and hardware property lookup (`bearing.od`, `insert.pilot_d`, `screw.clearance`, etc.)
/// - Strict dimensional checking returning `#UNIT! line N: ...` on incompatible units.
pub fn eval_expr(expr: &str, env: &UnitEnv, line: usize) -> Result<Quantity, String> {
    let tokens = tokenize_expr(expr, line)?;
    let mut parser = ExprParser {
        tokens: &tokens,
        pos: 0,
        env,
        line,
    };
    let val = parser.parse_add_sub()?;
    if parser.pos < parser.tokens.len() {
        return Err(format!(
            "line {line}: unexpected token `{:?}` in expression `{expr}`",
            parser.tokens[parser.pos]
        ));
    }
    Ok(val)
}

/// Collect all variable identifiers referenced inside a scalar/unit expression string
/// (used by the incremental `FeatureGraph` to compute exact param/buy dependencies).
pub fn collect_expr_idents(expr: &str) -> Vec<String> {
    let Ok(tokens) = tokenize_expr(expr, 1) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut i = 0;
    while i < tokens.len() {
        if let Tok::Ident(ref id) = tokens[i] {
            let is_fn = matches!(tokens.get(i + 1), Some(Tok::LParen));
            let is_unit_after_num =
                i > 0 && matches!(tokens[i - 1], Tok::Number(_)) && parse_unit_token(id).is_some();
            let is_field = i > 0 && matches!(tokens[i - 1], Tok::Dot);
            if !is_fn && !is_unit_after_num && !is_field && !id.eq_ignore_ascii_case("pi") {
                out.push(id.clone());
            }
        }
        i += 1;
    }
    out
}

pub fn add_quantities(a: Quantity, b: Quantity, line: usize) -> Result<Quantity, String> {
    if a.dim != b.dim {
        return Err(format!(
            "#UNIT! line {line}: cannot add {} ({}) and {} ({}); use matching physical units",
            a.dim.name(),
            a.dim.unit_label(),
            b.dim.name(),
            b.dim.unit_label()
        ));
    }
    Ok(Quantity::new(a.value + b.value, a.dim))
}

pub fn sub_quantities(a: Quantity, b: Quantity, line: usize) -> Result<Quantity, String> {
    if a.dim != b.dim {
        return Err(format!(
            "#UNIT! line {line}: cannot subtract {} ({}) from {} ({}); use matching physical units",
            b.dim.name(),
            b.dim.unit_label(),
            a.dim.name(),
            a.dim.unit_label()
        ));
    }
    Ok(Quantity::new(a.value - b.value, a.dim))
}

pub fn mul_quantities(a: Quantity, b: Quantity, line: usize) -> Result<Quantity, String> {
    let dim = match (a.dim, b.dim) {
        (UnitDim::Scalar, d) | (d, UnitDim::Scalar) => d,
        (UnitDim::Length, UnitDim::Length) => UnitDim::Area,
        (UnitDim::Stress, UnitDim::Area) | (UnitDim::Area, UnitDim::Stress) => UnitDim::Force,
        (da, db) => {
            return Err(format!(
                "#UNIT! line {line}: cannot multiply {} ({}) by {} ({})",
                da.name(),
                da.unit_label(),
                db.name(),
                db.unit_label()
            ));
        }
    };
    Ok(Quantity::new(a.value * b.value, dim))
}

pub fn div_quantities(a: Quantity, b: Quantity, line: usize) -> Result<Quantity, String> {
    if b.value.abs() < 1e-12 {
        return Err(format!("line {line}: division by zero"));
    }
    let dim = match (a.dim, b.dim) {
        (d, UnitDim::Scalar) => d,
        (da, db) if da == db => UnitDim::Scalar,
        (UnitDim::Area, UnitDim::Length) => UnitDim::Length,
        (UnitDim::Force, UnitDim::Area) => UnitDim::Stress,
        (UnitDim::Force, UnitDim::Stress) => UnitDim::Area,
        (da, db) => {
            return Err(format!(
                "#UNIT! line {line}: cannot divide {} ({}) by {} ({})",
                da.name(),
                da.unit_label(),
                db.name(),
                db.unit_label()
            ));
        }
    };
    Ok(Quantity::new(a.value / b.value, dim))
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Number(f32),
    Ident(String),
    Percent,
    Degree,
    Plus,
    Minus,
    Star,
    Slash,
    LParen,
    RParen,
    Comma,
    Dot,
}

fn tokenize_expr(input: &str, line: usize) -> Result<Vec<Tok>, String> {
    let mut out = Vec::new();
    let chars: Vec<char> = input.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        let ch = chars[i];
        if ch.is_whitespace() {
            i += 1;
            continue;
        }
        if ch.is_ascii_digit() || (ch == '.' && chars.get(i + 1).is_some_and(char::is_ascii_digit))
        {
            let start = i;
            let mut saw_dot = false;
            while i < chars.len() {
                let c = chars[i];
                if c.is_ascii_digit() {
                    i += 1;
                } else if c == '.' && !saw_dot && chars.get(i + 1) != Some(&'.') {
                    saw_dot = true;
                    i += 1;
                } else {
                    break;
                }
            }
            let s: String = chars[start..i].iter().collect();
            let v: f32 = s
                .parse()
                .map_err(|_| format!("line {line}: invalid numeric literal `{s}`"))?;
            out.push(Tok::Number(v));
            continue;
        }
        if ch.is_ascii_alphabetic() || ch == '_' {
            let start = i;
            while i < chars.len()
                && (chars[i].is_ascii_alphanumeric() || chars[i] == '_' || chars[i] == '²')
            {
                i += 1;
            }
            let ident: String = chars[start..i].iter().collect();
            out.push(Tok::Ident(ident));
            continue;
        }
        match ch {
            '+' => out.push(Tok::Plus),
            '-' => out.push(Tok::Minus),
            '*' => out.push(Tok::Star),
            '/' => out.push(Tok::Slash),
            '(' => out.push(Tok::LParen),
            ')' => out.push(Tok::RParen),
            ',' => out.push(Tok::Comma),
            '.' => out.push(Tok::Dot),
            '%' => out.push(Tok::Percent),
            '°' => out.push(Tok::Degree),
            other => {
                return Err(format!(
                    "line {line}: unexpected character `{other}` in expression `{input}`"
                ));
            }
        }
        i += 1;
    }
    Ok(out)
}

struct ExprParser<'a> {
    tokens: &'a [Tok],
    pos: usize,
    env: &'a UnitEnv,
    line: usize,
}

impl<'a> ExprParser<'a> {
    fn peek(&self) -> Option<&Tok> {
        self.tokens.get(self.pos)
    }

    fn next(&mut self) -> Option<&Tok> {
        let t = self.tokens.get(self.pos);
        if t.is_some() {
            self.pos += 1;
        }
        t
    }

    fn parse_add_sub(&mut self) -> Result<Quantity, String> {
        let mut lhs = self.parse_mul_div()?;
        loop {
            match self.peek() {
                Some(Tok::Plus) => {
                    self.next();
                    let rhs = self.parse_mul_div()?;
                    lhs = add_quantities(lhs, rhs, self.line)?;
                }
                Some(Tok::Minus) => {
                    self.next();
                    let rhs = self.parse_mul_div()?;
                    lhs = sub_quantities(lhs, rhs, self.line)?;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_mul_div(&mut self) -> Result<Quantity, String> {
        let mut lhs = self.parse_unary()?;
        loop {
            match self.peek() {
                Some(Tok::Star) => {
                    self.next();
                    let rhs = self.parse_unary()?;
                    lhs = mul_quantities(lhs, rhs, self.line)?;
                }
                Some(Tok::Slash) => {
                    self.next();
                    let rhs = self.parse_unary()?;
                    lhs = div_quantities(lhs, rhs, self.line)?;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Quantity, String> {
        match self.peek() {
            Some(Tok::Plus) => {
                self.next();
                self.parse_unary()
            }
            Some(Tok::Minus) => {
                self.next();
                let v = self.parse_unary()?;
                Ok(Quantity::new(-v.value, v.dim))
            }
            _ => self.parse_primary(),
        }
    }

    fn parse_primary(&mut self) -> Result<Quantity, String> {
        match self.next().cloned() {
            Some(Tok::Number(n)) => {
                // Optional trailing unit token (e.g. `mm`, `cm`, `in`, `deg`, `rad`, `N`, `kgf`, `%`, `°`)
                match self.peek().cloned() {
                    Some(Tok::Percent) => {
                        self.next();
                        Ok(Quantity::scalar(n * 0.01))
                    }
                    Some(Tok::Degree) => {
                        self.next();
                        Ok(Quantity::deg(n))
                    }
                    Some(Tok::Ident(u)) => {
                        if let Some((dim, scale)) = parse_unit_token(&u) {
                            self.next();
                            Ok(Quantity::new(n * scale, dim))
                        } else {
                            let hint = closest_match(&u, KNOWN_UNITS.iter().copied())
                                .map(|s| format!(" — did you mean `{s}`?"))
                                .unwrap_or_default();
                            Err(format!(
                                "#UNIT! line {}: unknown unit `{u}` after numeric literal `{}`{hint}",
                                self.line,
                                trim_num(n)
                            ))
                        }
                    }
                    _ => Ok(Quantity::scalar(n)),
                }
            }
            Some(Tok::LParen) => {
                let inner = self.parse_add_sub()?;
                match self.next() {
                    Some(Tok::RParen) => Ok(inner),
                    _ => Err(format!("line {}: expected closing `)`", self.line)),
                }
            }
            Some(Tok::Ident(name)) => {
                if matches!(self.peek(), Some(Tok::LParen)) {
                    self.next(); // consume '('
                    let mut args = Vec::new();
                    if !matches!(self.peek(), Some(Tok::RParen)) {
                        loop {
                            args.push(self.parse_add_sub()?);
                            if matches!(self.peek(), Some(Tok::Comma)) {
                                self.next();
                            } else {
                                break;
                            }
                        }
                    }
                    match self.next() {
                        Some(Tok::RParen) => {}
                        _ => {
                            return Err(format!(
                                "line {}: expected closing `)` after `{name}(...`",
                                self.line
                            ));
                        }
                    }
                    self.eval_func(&name, &args)
                } else if matches!(self.peek(), Some(Tok::Dot)) {
                    self.next(); // consume '.'
                    match self.next().cloned() {
                        Some(Tok::Ident(field)) => self.env.lookup_field(&name, &field, self.line),
                        _ => Err(format!(
                            "line {}: expected field name after `{name}.`",
                            self.line
                        )),
                    }
                } else {
                    self.env.lookup_var(&name, self.line)
                }
            }
            other => Err(format!(
                "line {}: expected number, variable, or `(` in expression, found `{other:?}`",
                self.line
            )),
        }
    }

    fn eval_func(&self, name: &str, args: &[Quantity]) -> Result<Quantity, String> {
        match name {
            "min" => {
                if args.is_empty() {
                    return Err(format!(
                        "line {}: `min()` requires at least 1 argument",
                        self.line
                    ));
                }
                let dim = args[0].dim;
                let mut best = args[0].value;
                for &a in &args[1..] {
                    if a.dim != dim {
                        return Err(format!(
                            "#UNIT! line {}: `min()` arguments must have matching units, got {} ({}) and {} ({})",
                            self.line,
                            dim.name(),
                            dim.unit_label(),
                            a.dim.name(),
                            a.dim.unit_label()
                        ));
                    }
                    best = best.min(a.value);
                }
                Ok(Quantity::new(best, dim))
            }
            "max" => {
                if args.is_empty() {
                    return Err(format!(
                        "line {}: `max()` requires at least 1 argument",
                        self.line
                    ));
                }
                let dim = args[0].dim;
                let mut best = args[0].value;
                for &a in &args[1..] {
                    if a.dim != dim {
                        return Err(format!(
                            "#UNIT! line {}: `max()` arguments must have matching units, got {} ({}) and {} ({})",
                            self.line,
                            dim.name(),
                            dim.unit_label(),
                            a.dim.name(),
                            a.dim.unit_label()
                        ));
                    }
                    best = best.max(a.value);
                }
                Ok(Quantity::new(best, dim))
            }
            "abs" => {
                if args.len() != 1 {
                    return Err(format!("line {}: `abs()` expects 1 argument", self.line));
                }
                Ok(Quantity::new(args[0].value.abs(), args[0].dim))
            }
            "sqrt" => {
                if args.len() != 1 {
                    return Err(format!("line {}: `sqrt()` expects 1 argument", self.line));
                }
                if args[0].value < 0.0 {
                    return Err(format!("line {}: `sqrt()` of negative value", self.line));
                }
                match args[0].dim {
                    UnitDim::Scalar => Ok(Quantity::scalar(args[0].value.sqrt())),
                    UnitDim::Area => Ok(Quantity::mm(args[0].value.sqrt())),
                    other => Err(format!(
                        "#UNIT! line {}: cannot take `sqrt()` of {} ({})",
                        self.line,
                        other.name(),
                        other.unit_label()
                    )),
                }
            }
            "sin" | "cos" | "tan" => {
                if args.len() != 1 {
                    return Err(format!(
                        "line {}: `{name}()` expects 1 angle argument",
                        self.line
                    ));
                }
                let deg = args[0].expect_angle(self.line, &format!("`{name}()`"))?;
                let rad = deg.to_radians();
                let v = match name {
                    "sin" => rad.sin(),
                    "cos" => rad.cos(),
                    _ => rad.tan(),
                };
                Ok(Quantity::scalar(v))
            }
            "clamp" => {
                if args.len() != 3 {
                    return Err(format!(
                        "line {}: `clamp(val, lo, hi)` expects 3 arguments",
                        self.line
                    ));
                }
                let dim = args[0].dim;
                if args[1].dim != dim || args[2].dim != dim {
                    return Err(format!(
                        "#UNIT! line {}: `clamp()` arguments must have matching units, got {} ({}), {} ({}), {} ({})",
                        self.line,
                        dim.name(),
                        dim.unit_label(),
                        args[1].dim.name(),
                        args[1].dim.unit_label(),
                        args[2].dim.name(),
                        args[2].dim.unit_label()
                    ));
                }
                let lo = args[1].value.min(args[2].value);
                let hi = args[1].value.max(args[2].value);
                Ok(Quantity::new(args[0].value.clamp(lo, hi), dim))
            }
            "floor" | "ceil" | "round" => {
                if args.len() != 1 {
                    return Err(format!("line {}: `{name}()` expects 1 argument", self.line));
                }
                let v = match name {
                    "floor" => args[0].value.floor(),
                    "ceil" => args[0].value.ceil(),
                    _ => args[0].value.round(),
                };
                Ok(Quantity::new(v, args[0].dim))
            }
            "hypot" => {
                if args.len() != 2 {
                    return Err(format!(
                        "line {}: `hypot(a, b)` expects 2 arguments",
                        self.line
                    ));
                }
                if args[0].dim != args[1].dim {
                    return Err(format!(
                        "#UNIT! line {}: `hypot()` arguments must have matching units, got {} ({}) and {} ({})",
                        self.line,
                        args[0].dim.name(),
                        args[0].dim.unit_label(),
                        args[1].dim.name(),
                        args[1].dim.unit_label()
                    ));
                }
                match args[0].dim {
                    UnitDim::Length | UnitDim::Scalar => Ok(Quantity::new(
                        args[0].value.hypot(args[1].value),
                        args[0].dim,
                    )),
                    other => Err(format!(
                        "#UNIT! line {}: `hypot()` requires Length or Scalar arguments, got {} ({})",
                        self.line,
                        other.name(),
                        other.unit_label()
                    )),
                }
            }
            "atan2" => {
                if args.len() != 2 {
                    return Err(format!(
                        "line {}: `atan2(y, x)` expects 2 arguments",
                        self.line
                    ));
                }
                if args[0].dim != args[1].dim {
                    return Err(format!(
                        "#UNIT! line {}: `atan2()` arguments must have matching units, got {} ({}) and {} ({})",
                        self.line,
                        args[0].dim.name(),
                        args[0].dim.unit_label(),
                        args[1].dim.name(),
                        args[1].dim.unit_label()
                    ));
                }
                Ok(Quantity::deg(
                    args[0].value.atan2(args[1].value).to_degrees(),
                ))
            }
            _ => {
                let hint = closest_match(name, KNOWN_MATH_FUNCS.iter().copied())
                    .map(|s| format!(" — did you mean `{s}()`?"))
                    .unwrap_or_default();
                Err(format!(
                    "line {}: unknown math function `{name}()`{hint}",
                    self.line
                ))
            }
        }
    }
}

fn trim_num(v: f32) -> String {
    if (v - v.round()).abs() < 1e-6 {
        format!("{}", v.round() as i64)
    } else {
        format!("{v}")
    }
}
