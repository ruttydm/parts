//! Clean-room universal ISO-10303-21 STEP AP214/AP242 B-rep importer, multi-part assembly
//! transform resolver, presentation style (RGB) reader, and automatic mechanical feature recognizer.
//!
//! Supports real-world STEP exports from SolidWorks, Autodesk Fusion, OpenCASCADE / FreeCAD,
//! McMaster-Carr (inch & metric), KiCad, Siemens NX, Creo, Rhino, and `parts`'s own AP214/AP242
//! exporters with zero external crate dependencies.

use crate::brep::{adaptive_circle_segments, ortho_basis};
use crate::builder::{PosKey, SceneBuilder, quantize};
use crate::nurbs::{NurbsCurve, NurbsSurface, TrimLoop2D, TrimmedNurbsFace, Vec3d, expand_knots, ortho_basis_d};
use crate::profile2d::{Vec2, signed_area_2d, triangulate_polygon_with_holes};
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const IMPORT_PALETTE: [[f32; 3]; 8] = [
    [0.86, 0.50, 0.25],
    [0.30, 0.66, 0.72],
    [0.72, 0.76, 0.82],
    [0.78, 0.64, 0.34],
    [0.54, 0.68, 0.44],
    [0.68, 0.48, 0.68],
    [0.44, 0.60, 0.80],
    [0.80, 0.44, 0.44],
];

// ============================================================================
// Public Mechanical Feature Recognition Types
// ============================================================================

/// Semantic mechanical feature class recognized automatically on imported STEP geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FeatureKind {
    ThroughBore,
    BlindBore,
    Counterbore,
    BossOrShaft,
    DatumPlane,
    Pocket,
}

/// A single recognized mechanical feature on an imported STEP part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RecognizedFeature {
    pub kind: FeatureKind,
    pub path: String,
    pub part_id: u32,
    pub part_name: String,
    pub face_ids: Vec<u32>,
    pub centroid: Vec3,
    pub axis: Vec3,
    pub diameter_mm: Option<f32>,
    pub counterbore_diameter_mm: Option<f32>,
    pub depth_mm: Option<f32>,
    pub area_mm2: f32,
    pub metric_thread_hint: Option<String>,
}

/// Summary report emitted by automatic STEP mechanical feature recognition.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StepFeatureReport {
    pub features: Vec<RecognizedFeature>,
    pub bores: usize,
    pub counterbores: usize,
    pub bosses: usize,
    pub datums: usize,
    pub pockets: usize,
    pub renamed_faces: usize,
    pub preserved_faces: usize,
}

impl StepFeatureReport {
    /// Return all recognized features matching `kind`.
    pub fn by_kind(&self, kind: FeatureKind) -> Vec<&RecognizedFeature> {
        self.features.iter().filter(|f| f.kind == kind).collect()
    }
}

// ============================================================================
// STEP AST & Lexer (ISO-10303-21 Part 21)
// ============================================================================

#[derive(Debug, Clone)]
enum StepVal {
    Ref(usize),
    Int(i64),
    Float(f64),
    Str(String),
    Enum(String),
    Null,
    Derived,
    List(Vec<StepVal>),
    Typed(Vec<StepVal>),
}

impl StepVal {
    fn as_ref(&self) -> Option<usize> {
        match self {
            Self::Ref(id) => Some(*id),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(v) => Some(*v),
            Self::Int(v) => Some(*v as f64),
            Self::Typed(args) if args.len() == 1 => args[0].as_f64(),
            _ => None,
        }
    }

    fn as_usize(&self) -> Option<usize> {
        match self {
            Self::Int(v) if *v >= 0 => Some(*v as usize),
            Self::Float(v) if *v >= 0.0 && (v.round() - v).abs() < 1e-6 => Some(v.round() as usize),
            _ => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    fn as_enum(&self) -> Option<&str> {
        match self {
            Self::Enum(s) => Some(s.as_str()),
            _ => None,
        }
    }

    fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Enum(s) if s == "T" => Some(true),
            Self::Enum(s) if s == "F" => Some(false),
            _ => None,
        }
    }

    fn as_list(&self) -> Option<&[StepVal]> {
        match self {
            Self::List(v) => Some(v.as_slice()),
            _ => None,
        }
    }

    fn collect_refs(&self, out: &mut Vec<usize>) {
        match self {
            Self::Ref(id) => out.push(*id),
            Self::List(items) | Self::Typed(items) => {
                for it in items {
                    it.collect_refs(out);
                }
            }
            _ => {}
        }
    }
}

#[derive(Debug, Clone)]
enum StepEntity {
    Simple {
        kind: String,
        args: Vec<StepVal>,
    },
    Complex(Vec<(String, Vec<StepVal>)>),
}

impl StepEntity {
    fn kind(&self) -> Option<&str> {
        match self {
            Self::Simple { kind, .. } => Some(kind.as_str()),
            Self::Complex(_) => None,
        }
    }

    fn simple_args(&self) -> Option<&[StepVal]> {
        match self {
            Self::Simple { args, .. } => Some(args.as_slice()),
            Self::Complex(_) => None,
        }
    }

    fn has_sub(&self, name: &str) -> bool {
        match self {
            Self::Simple { kind, .. } => kind == name,
            Self::Complex(subs) => subs.iter().any(|(k, _)| k == name),
        }
    }

    fn sub_args(&self, name: &str) -> Option<&[StepVal]> {
        match self {
            Self::Simple { kind, args } if kind == name => Some(args.as_slice()),
            Self::Complex(subs) => subs.iter().find(|(k, _)| k == name).map(|(_, a)| a.as_slice()),
            _ => None,
        }
    }

    fn all_refs(&self) -> Vec<usize> {
        let mut out = Vec::new();
        match self {
            Self::Simple { args, .. } => {
                for a in args {
                    a.collect_refs(&mut out);
                }
            }
            Self::Complex(subs) => {
                for (_, args) in subs {
                    for a in args {
                        a.collect_refs(&mut out);
                    }
                }
            }
        }
        out
    }

    fn first_string(&self) -> Option<&str> {
        match self {
            Self::Simple { args, .. } => args.first().and_then(StepVal::as_str),
            Self::Complex(subs) => subs
                .iter()
                .find_map(|(_, args)| args.first().and_then(StepVal::as_str)),
        }
    }
}

/// Strip `/* ... */` comments (including multi-line) strictly outside STEP single-quoted strings.
fn strip_step_comments(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    let mut in_str = false;

    while i < bytes.len() {
        if !in_str && i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(bytes.len());
            out.push(' ');
            continue;
        }
        if bytes[i] == b'\'' {
            out.push('\'');
            if in_str && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                out.push('\'');
                i += 2;
                continue;
            }
            in_str = !in_str;
            i += 1;
            continue;
        }
        // Preserve UTF-8 characters safely
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Split DATA section into semicolon-terminated statements, joining multi-line entities cleanly.
fn split_step_statements(data: &str) -> Vec<String> {
    let mut stmts = Vec::new();
    let mut cur = String::new();
    let mut in_str = false;
    let mut chars = data.chars().peekable();

    while let Some(ch) = chars.next() {
        if ch == '\'' {
            cur.push(ch);
            if in_str && chars.peek() == Some(&'\'') {
                cur.push(chars.next().unwrap());
                continue;
            }
            in_str = !in_str;
            continue;
        }
        if ch == ';' && !in_str {
            let trimmed = cur.trim();
            if !trimmed.is_empty() {
                stmts.push(trimmed.to_string());
            }
            cur.clear();
        } else if ch == '\r' || ch == '\n' {
            if !in_str {
                cur.push(' ');
            }
        } else {
            cur.push(ch);
        }
    }
    stmts
}

struct StepParser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> StepParser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_ident(&mut self) -> Option<String> {
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.bytes.len()
            && (self.bytes[self.pos].is_ascii_alphanumeric() || self.bytes[self.pos] == b'_')
        {
            self.pos += 1;
        }
        if self.pos > start {
            Some(self.src[start..self.pos].to_ascii_uppercase())
        } else {
            None
        }
    }

    fn parse_entity(&mut self) -> Option<StepEntity> {
        self.skip_ws();
        if self.peek() == Some(b'(') {
            // Complex compound entity: ( SUB1(...) SUB2(...) ... )
            self.pos += 1;
            let mut subs = Vec::new();
            loop {
                self.skip_ws();
                match self.peek() {
                    None | Some(b')') => {
                        if self.peek() == Some(b')') {
                            self.pos += 1;
                        }
                        break;
                    }
                    _ => {
                        let name = self.parse_ident()?;
                        let args = self.parse_arg_list()?;
                        subs.push((name, args));
                    }
                }
            }
            if subs.is_empty() {
                None
            } else {
                Some(StepEntity::Complex(subs))
            }
        } else {
            let kind = self.parse_ident()?;
            let args = self.parse_arg_list()?;
            Some(StepEntity::Simple { kind, args })
        }
    }

    fn parse_arg_list(&mut self) -> Option<Vec<StepVal>> {
        self.skip_ws();
        if self.peek() != Some(b'(') {
            return None;
        }
        self.pos += 1;
        let mut out = Vec::new();
        loop {
            self.skip_ws();
            match self.peek() {
                None => return None,
                Some(b')') => {
                    self.pos += 1;
                    return Some(out);
                }
                _ => {
                    let v = self.parse_val()?;
                    out.push(v);
                    self.skip_ws();
                    if self.peek() == Some(b',') {
                        self.pos += 1;
                    } else if self.peek() == Some(b')') {
                        self.pos += 1;
                        return Some(out);
                    } else {
                        return None;
                    }
                }
            }
        }
    }

    fn parse_val(&mut self) -> Option<StepVal> {
        self.skip_ws();
        let b = self.peek()?;
        match b {
            b'$' => {
                self.pos += 1;
                Some(StepVal::Null)
            }
            b'*' => {
                self.pos += 1;
                Some(StepVal::Derived)
            }
            b'#' => {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                    self.pos += 1;
                }
                let id: usize = self.src[start..self.pos].parse().ok()?;
                Some(StepVal::Ref(id))
            }
            b'\'' => {
                self.pos += 1;
                let mut val = String::new();
                while self.pos < self.bytes.len() {
                    if self.bytes[self.pos] == b'\'' {
                        if self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1] == b'\'' {
                            val.push('\'');
                            self.pos += 2;
                            continue;
                        }
                        self.pos += 1;
                        break;
                    }
                    let ch = self.src[self.pos..].chars().next()?;
                    val.push(ch);
                    self.pos += ch.len_utf8();
                }
                Some(StepVal::Str(val))
            }
            b'(' => {
                let items = self.parse_arg_list()?;
                Some(StepVal::List(items))
            }
            b'.' => {
                // Distinguish float starting with '.' (e.g. `.5`) from enum `.T.` / `.MILLI.`
                if self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1].is_ascii_digit() {
                    self.parse_number()
                } else {
                    self.pos += 1;
                    let start = self.pos;
                    while self.pos < self.bytes.len() && self.bytes[self.pos] != b'.' {
                        self.pos += 1;
                    }
                    let name = self.src[start..self.pos].trim().to_ascii_uppercase();
                    if self.pos < self.bytes.len() && self.bytes[self.pos] == b'.' {
                        self.pos += 1;
                    }
                    Some(StepVal::Enum(name))
                }
            }
            b'+' | b'-' | b'0'..=b'9' => self.parse_number(),
            b'A'..=b'Z' | b'a'..=b'z' | b'_' => {
                let ident = self.parse_ident()?;
                self.skip_ws();
                if self.peek() == Some(b'(') {
                    let args = self.parse_arg_list()?;
                    Some(StepVal::Typed(args))
                } else {
                    Some(StepVal::Enum(ident))
                }
            }
            _ => None,
        }
    }

    fn parse_number(&mut self) -> Option<StepVal> {
        let start = self.pos;
        let mut is_float = false;
        if matches!(self.peek(), Some(b'+' | b'-')) {
            self.pos += 1;
        }
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        if self.peek() == Some(b'.') {
            is_float = true;
            self.pos += 1;
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            is_float = true;
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        let tok = &self.src[start..self.pos];
        if !is_float && let Ok(i) = tok.parse::<i64>() {
            return Some(StepVal::Int(i));
        }
        let f: f64 = tok.parse().ok()?;
        Some(StepVal::Float(f))
    }
}

fn find_section_case_insensitive(text: &str, keyword: &str, start_from: usize) -> Option<usize> {
    let bytes = text.as_bytes();
    let kw = keyword.as_bytes();
    if bytes.len() < kw.len() + start_from {
        return None;
    }
    let mut in_str = false;
    let mut i = start_from;
    while i + kw.len() <= bytes.len() {
        if bytes[i] == b'\'' {
            if in_str && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                i += 2;
                continue;
            }
            in_str = !in_str;
            i += 1;
            continue;
        }
        if !in_str
            && bytes[i..i + kw.len()].eq_ignore_ascii_case(kw)
            && (i == 0 || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_'))
        {
            return Some(i);
        }
        i += 1;
    }
    None
}

fn parse_step_entities(raw: &str) -> Result<(HashMap<usize, StepEntity>, Vec<usize>), String> {
    let cleaned = strip_step_comments(raw);
    let data_pos = find_section_case_insensitive(&cleaned, "DATA;", 0)
        .ok_or_else(|| "STEP file missing DATA; section".to_string())?;
    let data_start = data_pos + 5;
    let data_end =
        find_section_case_insensitive(&cleaned, "ENDSEC;", data_start).unwrap_or(cleaned.len());
    let data_sec = &cleaned[data_start..data_end];

    let mut entities: HashMap<usize, StepEntity> = HashMap::new();
    let mut ordered_ids: Vec<usize> = Vec::new();

    for stmt in split_step_statements(data_sec) {
        let s = stmt.trim();
        let Some(rest) = s.strip_prefix('#') else {
            continue;
        };
        let Some(eq_idx) = rest.find('=') else {
            continue;
        };
        let Ok(id) = rest[..eq_idx].trim().parse::<usize>() else {
            continue;
        };
        let rhs = rest[eq_idx + 1..].trim();
        let mut parser = StepParser::new(rhs);
        if let Some(ent) = parser.parse_entity() {
            if !entities.contains_key(&id) {
                ordered_ids.push(id);
            }
            entities.insert(id, ent);
        }
    }

    ordered_ids.sort_unstable();
    Ok((entities, ordered_ids))
}

// ============================================================================
// High-Precision Rigid / Affine Transform (`f64`)
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct Transform3d {
    /// 3x3 matrix rows `[row0, row1, row2]`.
    m: [[f64; 3]; 3],
    /// Translation vector in mm.
    t: [f64; 3],
}

impl Transform3d {
    const IDENTITY: Self = Self {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0, 0.0, 0.0],
    };

    fn from_axis2(origin: Vec3d, z_axis: Vec3d, x_axis: Vec3d) -> Self {
        let z = z_axis.normalize();
        let mut y = z.cross(x_axis);
        if y.len_sq() < 1e-12 {
            let (ox, oy) = ortho_basis_d(z);
            return Self {
                m: [
                    [ox.x, oy.x, z.x],
                    [ox.y, oy.y, z.y],
                    [ox.z, oy.z, z.z],
                ],
                t: origin.to_array(),
            };
        }
        y = y.normalize();
        let x = y.cross(z).normalize();
        Self {
            m: [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]],
            t: origin.to_array(),
        }
    }

    /// Exact rigid inverse (`R^T`, `-R^T * t`).
    fn inverse_rigid(&self) -> Self {
        let rt = [
            [self.m[0][0], self.m[1][0], self.m[2][0]],
            [self.m[0][1], self.m[1][1], self.m[2][1]],
            [self.m[0][2], self.m[1][2], self.m[2][2]],
        ];
        let mut inv_t = [0.0f64; 3];
        for r in 0..3 {
            inv_t[r] = -(rt[r][0] * self.t[0] + rt[r][1] * self.t[1] + rt[r][2] * self.t[2]);
        }
        Self { m: rt, t: inv_t }
    }

    /// Compose `self * rhs` (apply `rhs`, then `self`).
    fn mul(&self, rhs: &Self) -> Self {
        let mut m = [[0.0f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] = self.m[r][0] * rhs.m[0][c]
                    + self.m[r][1] * rhs.m[1][c]
                    + self.m[r][2] * rhs.m[2][c];
            }
        }
        let mut t = [0.0f64; 3];
        for r in 0..3 {
            t[r] = self.m[r][0] * rhs.t[0]
                + self.m[r][1] * rhs.t[1]
                + self.m[r][2] * rhs.t[2]
                + self.t[r];
        }
        Self { m, t }
    }

    #[inline]
    fn transform_point(&self, p: Vec3d) -> Vec3d {
        Vec3d::new(
            self.m[0][0] * p.x + self.m[0][1] * p.y + self.m[0][2] * p.z + self.t[0],
            self.m[1][0] * p.x + self.m[1][1] * p.y + self.m[1][2] * p.z + self.t[1],
            self.m[2][0] * p.x + self.m[2][1] * p.y + self.m[2][2] * p.z + self.t[2],
        )
    }

    #[inline]
    fn transform_dir(&self, d: Vec3d) -> Vec3d {
        Vec3d::new(
            self.m[0][0] * d.x + self.m[0][1] * d.y + self.m[0][2] * d.z,
            self.m[1][0] * d.x + self.m[1][1] * d.y + self.m[1][2] * d.z,
            self.m[2][0] * d.x + self.m[2][1] * d.y + self.m[2][2] * d.z,
        )
        .normalize()
    }

    fn determinant(&self) -> f64 {
        let a = self.m;
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    }
}

// ============================================================================
// Unit Auto-Detection (Linear mm Scaling + Angular Radian Scaling)
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct UnitScales {
    length_to_mm: f64,
    angle_to_rad: f64,
}

impl Default for UnitScales {
    fn default() -> Self {
        Self {
            length_to_mm: 1.0,
            angle_to_rad: 1.0,
        }
    }
}

fn si_prefix_to_mm(prefix: Option<&str>) -> f64 {
    match prefix {
        Some("MILLI") => 1.0,
        None => 1000.0, // SI_UNIT($, .METRE.) => metres -> 1000 mm
        Some("CENTI") => 10.0,
        Some("DECI") => 100.0,
        Some("MICRO") => 0.001,
        Some("NANO") => 1e-6,
        Some("KILO") => 1_000_000.0,
        _ => 1.0,
    }
}

fn resolve_length_unit_to_mm(
    id: usize,
    entities: &HashMap<usize, StepEntity>,
    depth: usize,
) -> Option<f64> {
    if depth > 8 {
        return None;
    }
    let ent = entities.get(&id)?;

    // 1. CONVERSION_BASED_UNIT('INCH', #measure_with_unit)
    if let Some(cbu_args) = ent.sub_args("CONVERSION_BASED_UNIT") {
        let is_length = ent.has_sub("LENGTH_UNIT") || {
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            matches!(
                uname.as_str(),
                "INCH" | "INCHES" | "IN" | "FOOT" | "FEET" | "FT" | "MIL" | "YARD" | "YD"
            )
        };
        if is_length {
            if let Some(meas_id) = cbu_args.get(1).and_then(StepVal::as_ref)
                && let Some(meas) = entities.get(&meas_id)
                && let Some(margs) = meas
                    .sub_args("LENGTH_MEASURE_WITH_UNIT")
                    .or_else(|| meas.sub_args("MEASURE_WITH_UNIT"))
            {
                let factor = margs.first().and_then(StepVal::as_f64);
                let base_mm = margs
                    .get(1)
                    .and_then(StepVal::as_ref)
                    .and_then(|bid| resolve_length_unit_to_mm(bid, entities, depth + 1))
                    .unwrap_or(1.0);
                if let Some(f) = factor
                    && f > 0.0
                {
                    return Some(f * base_mm);
                }
            }
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            return match uname.as_str() {
                "INCH" | "INCHES" | "IN" => Some(25.4),
                "FOOT" | "FEET" | "FT" => Some(304.8),
                "MIL" => Some(0.0254),
                "YARD" | "YD" => Some(914.4),
                _ => None,
            };
        }
    }

    // 2. SI_UNIT(prefix, .METRE.)
    if let Some(si_args) = ent.sub_args("SI_UNIT")
        && si_args.get(1).and_then(StepVal::as_enum) == Some("METRE")
    {
        let prefix = si_args.first().and_then(StepVal::as_enum);
        return Some(si_prefix_to_mm(prefix));
    }

    None
}

fn resolve_angle_unit_to_rad(
    id: usize,
    entities: &HashMap<usize, StepEntity>,
    depth: usize,
) -> Option<f64> {
    if depth > 8 {
        return None;
    }
    let ent = entities.get(&id)?;

    if let Some(cbu_args) = ent.sub_args("CONVERSION_BASED_UNIT") {
        let is_angle = ent.has_sub("PLANE_ANGLE_UNIT") || {
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            matches!(uname.as_str(), "DEGREE" | "DEGREES" | "DEG")
        };
        if is_angle {
            if let Some(meas_id) = cbu_args.get(1).and_then(StepVal::as_ref)
                && let Some(meas) = entities.get(&meas_id)
                && let Some(margs) = meas
                    .sub_args("PLANE_ANGLE_MEASURE_WITH_UNIT")
                    .or_else(|| meas.sub_args("MEASURE_WITH_UNIT"))
            {
                let factor = margs.first().and_then(StepVal::as_f64);
                let base_rad = margs
                    .get(1)
                    .and_then(StepVal::as_ref)
                    .and_then(|bid| resolve_angle_unit_to_rad(bid, entities, depth + 1))
                    .unwrap_or(1.0);
                if let Some(f) = factor
                    && f > 0.0
                {
                    return Some(f * base_rad);
                }
            }
            let uname = cbu_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            if matches!(uname.as_str(), "DEGREE" | "DEGREES" | "DEG") {
                return Some(PI / 180.0);
            }
        }
    }

    if let Some(si_args) = ent.sub_args("SI_UNIT")
        && si_args.get(1).and_then(StepVal::as_enum) == Some("RADIAN")
    {
        return Some(1.0);
    }

    None
}

fn detect_context_units(
    entities: &HashMap<usize, StepEntity>,
    ordered_ids: &[usize],
) -> (HashMap<usize, UnitScales>, UnitScales) {
    let mut ctx_scales: HashMap<usize, UnitScales> = HashMap::new();
    let mut default_scales: Option<UnitScales> = None;

    // 1. Inspect every GLOBAL_UNIT_ASSIGNED_CONTEXT
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some(guac) = ent.sub_args("GLOBAL_UNIT_ASSIGNED_CONTEXT") else {
            continue;
        };
        let mut unit_refs = Vec::new();
        for a in guac {
            a.collect_refs(&mut unit_refs);
        }
        let mut len_mm = None;
        let mut ang_rad = None;
        for uid in unit_refs {
            if let Some(s) = resolve_length_unit_to_mm(uid, entities, 0) {
                // Prefer CONVERSION_BASED_UNIT if multiple length units ever appear
                let is_cbu = entities
                    .get(&uid)
                    .is_some_and(|e| e.has_sub("CONVERSION_BASED_UNIT"));
                if len_mm.is_none() || is_cbu {
                    len_mm = Some(s);
                }
            }
            if let Some(a) = resolve_angle_unit_to_rad(uid, entities, 0) {
                let is_cbu = entities
                    .get(&uid)
                    .is_some_and(|e| e.has_sub("CONVERSION_BASED_UNIT"));
                if ang_rad.is_none() || is_cbu {
                    ang_rad = Some(a);
                }
            }
        }
        let sc = UnitScales {
            length_to_mm: len_mm.unwrap_or(1.0),
            angle_to_rad: ang_rad.unwrap_or(1.0),
        };
        ctx_scales.insert(id, sc);
        if default_scales.is_none() {
            default_scales = Some(sc);
        }
    }

    // 2. Fallback when no GLOBAL_UNIT_ASSIGNED_CONTEXT exists: prefer CONVERSION_BASED_UNIT over SI_UNIT
    if default_scales.is_none() {
        let mut conv_len = None;
        let mut si_len = None;
        let mut conv_ang = None;
        for &id in ordered_ids {
            let Some(ent) = entities.get(&id) else {
                continue;
            };
            if ent.has_sub("CONVERSION_BASED_UNIT") {
                if conv_len.is_none()
                    && let Some(s) = resolve_length_unit_to_mm(id, entities, 0)
                {
                    conv_len = Some(s);
                }
                if conv_ang.is_none()
                    && let Some(a) = resolve_angle_unit_to_rad(id, entities, 0)
                {
                    conv_ang = Some(a);
                }
            } else if si_len.is_none()
                && ent.has_sub("SI_UNIT")
                && let Some(s) = resolve_length_unit_to_mm(id, entities, 0)
            {
                si_len = Some(s);
            }
        }
        default_scales = Some(UnitScales {
            length_to_mm: conv_len.or(si_len).unwrap_or(1.0),
            angle_to_rad: conv_ang.unwrap_or(1.0),
        });
    }

    (ctx_scales, default_scales.unwrap_or_default())
}

// ============================================================================
// Presentation Style / COLOUR_RGB Resolution
// ============================================================================

fn parse_predefined_colour(name: &str) -> Option<[f32; 3]> {
    match name.trim().to_ascii_lowercase().as_str() {
        "red" => Some([0.85, 0.20, 0.20]),
        "green" => Some([0.20, 0.72, 0.30]),
        "blue" => Some([0.22, 0.45, 0.85]),
        "yellow" => Some([0.92, 0.82, 0.22]),
        "magenta" => Some([0.80, 0.28, 0.72]),
        "cyan" => Some([0.22, 0.78, 0.84]),
        "white" => Some([0.92, 0.92, 0.92]),
        "black" => Some([0.14, 0.14, 0.16]),
        _ => None,
    }
}

fn resolve_entity_colors(
    entities: &HashMap<usize, StepEntity>,
    ordered_ids: &[usize],
) -> HashMap<usize, [f32; 3]> {
    let mut colour_map: HashMap<usize, [f32; 3]> = HashMap::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        if let Some(args) = ent.sub_args("COLOUR_RGB")
            && args.len() >= 4
            && let (Some(r), Some(g), Some(b)) =
                (args[1].as_f64(), args[2].as_f64(), args[3].as_f64())
        {
            colour_map.insert(
                id,
                [
                    (r as f32).clamp(0.0, 1.0),
                    (g as f32).clamp(0.0, 1.0),
                    (b as f32).clamp(0.0, 1.0),
                ],
            );
        } else if let Some(args) = ent.sub_args("DRAUGHTING_PRE_DEFINED_COLOUR")
            && let Some(cname) = args.first().and_then(StepVal::as_str)
            && let Some(rgb) = parse_predefined_colour(cname)
        {
            colour_map.insert(id, rgb);
        }
    }

    let mut target_colors: HashMap<usize, [f32; 3]> = HashMap::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let styled_args = ent
            .sub_args("STYLED_ITEM")
            .or_else(|| ent.sub_args("OVER_RIDING_STYLED_ITEM"));
        let Some(args) = styled_args else {
            continue;
        };
        if args.len() < 3 {
            continue;
        }
        let Some(target_id) = args[2].as_ref() else {
            continue;
        };
        let mut queue = Vec::new();
        args[1].collect_refs(&mut queue);
        let mut visited: HashSet<usize> = HashSet::new();
        let mut found_rgb = None;
        while let Some(cur) = queue.pop() {
            if !visited.insert(cur) {
                continue;
            }
            if let Some(&rgb) = colour_map.get(&cur) {
                found_rgb = Some(rgb);
                break;
            }
            if let Some(cent) = entities.get(&cur) {
                for r in cent.all_refs() {
                    queue.push(r);
                }
            }
        }
        if let Some(rgb) = found_rgb {
            // OVER_RIDING_STYLED_ITEM overrides earlier STYLED_ITEM
            if ent.has_sub("OVER_RIDING_STYLED_ITEM") || !target_colors.contains_key(&target_id) {
                target_colors.insert(target_id, rgb);
            }
        }
    }

    target_colors
}

// ============================================================================
// Multi-Part Assembly & Transform Graph Resolver
// ============================================================================

#[derive(Debug, Clone)]
struct ShapeRepInfo {
    name: String,
    items: Vec<usize>,
    ctx_id: Option<usize>,
}

#[derive(Debug, Clone)]
struct AssemblyEdge {
    child_rep: usize,
    transform: Transform3d,
    occ_name: String,
    child_pd: Option<usize>,
    mapped_item_id: Option<usize>,
}

#[derive(Debug, Clone)]
struct ResolvedSolidInstance {
    part_name: String,
    solid_id: usize,
    rep_id: Option<usize>,
    mapped_item_id: Option<usize>,
    world_xform: Transform3d,
    units: UnitScales,
}

fn is_generic_solid_name(s: &str) -> bool {
    let t = s.trim();
    if t.is_empty() {
        return true;
    }
    let up = t.to_ascii_uppercase();
    if matches!(
        up.as_str(),
        "NONE" | "SOLID" | "BODY" | "BREP" | "MANIFOLD_SOLID_BREP" | "FACETED_BREP" | "SHAPE" | "PART" | "SHELL" | "DEFAULT"
    ) {
        return true;
    }
    up.starts_with("OPEN CASCADE")
        || up.starts_with("BOSS-EXTRUDE")
        || up.starts_with("CUT-EXTRUDE")
        || up.starts_with("EXTRUDE")
        || up.starts_with("REVOLVE")
        || up.starts_with("FILLET")
        || up.starts_with("CHAMFER")
        || (up.starts_with("BODY") && up[4..].chars().all(|c| c.is_ascii_digit()))
        || (up.starts_with("SOLID") && up[5..].chars().all(|c| c.is_ascii_digit()))
}

fn is_solid_container(ent: &StepEntity) -> bool {
    matches!(
        ent.kind(),
        Some(
            "MANIFOLD_SOLID_BREP"
                | "BREP_WITH_VOIDS"
                | "FACETED_BREP"
                | "SHELL_BASED_SURFACE_MODEL"
        )
    )
}

fn is_shape_rep_kind(kind: &str) -> bool {
    matches!(
        kind,
        "SHAPE_REPRESENTATION"
            | "ADVANCED_BREP_SHAPE_REPRESENTATION"
            | "FACETED_BREP_SHAPE_REPRESENTATION"
            | "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
            | "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION"
            | "NON_MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
    )
}

fn parse_raw_point_vec3d(ent: &StepEntity) -> Option<Vec3d> {
    let args = ent.simple_args()?;
    // CARTESIAN_POINT('name', (x, y, z)) or DIRECTION('name', (dx, dy, dz))
    let list = args.get(1)?.as_list()?;
    let x = list.first()?.as_f64()?;
    let y = list.get(1)?.as_f64()?;
    let z = list.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(Vec3d::new(x, y, z))
}

fn eval_axis2_placement(
    ax_id: usize,
    entities: &HashMap<usize, StepEntity>,
    raw_points: &HashMap<usize, Vec3d>,
    raw_dirs: &HashMap<usize, Vec3d>,
    length_scale: f64,
) -> Option<(Vec3d, Vec3d, Vec3d)> {
    let ent = entities.get(&ax_id)?;
    let args = ent
        .sub_args("AXIS2_PLACEMENT_3D")
        .or_else(|| ent.sub_args("AXIS1_PLACEMENT"))?;
    let loc_id = args.get(1)?.as_ref()?;
    let origin = raw_points.get(&loc_id)?.scale(length_scale);
    let z = args
        .get(2)
        .and_then(StepVal::as_ref)
        .and_then(|id| raw_dirs.get(&id).copied())
        .map(Vec3d::normalize)
        .unwrap_or(Vec3d::Z);
    let ref_x = args
        .get(3)
        .and_then(StepVal::as_ref)
        .and_then(|id| raw_dirs.get(&id).copied())
        .map(Vec3d::normalize)
        .unwrap_or_else(|| ortho_basis_d(z).0);
    let y_raw = z.cross(ref_x);
    let (x, _y) = if y_raw.len_sq() > 1e-12 {
        let y = y_raw.normalize();
        (y.cross(z).normalize(), y)
    } else {
        ortho_basis_d(z)
    };
    Some((origin, z, x))
}

fn resolve_assembly_instances(
    entities: &HashMap<usize, StepEntity>,
    ordered_ids: &[usize],
    raw_points: &HashMap<usize, Vec3d>,
    raw_dirs: &HashMap<usize, Vec3d>,
    ctx_scales: &HashMap<usize, UnitScales>,
    default_units: UnitScales,
    fallback_name: &str,
) -> Vec<ResolvedSolidInstance> {
    // 1. PRODUCT -> PDF -> PD -> name
    let mut product_name: HashMap<usize, String> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("PRODUCT")
        {
            let pid = args.first().and_then(StepVal::as_str).unwrap_or("").trim();
            let pname = args.get(1).and_then(StepVal::as_str).unwrap_or("").trim();
            let chosen = if !pname.is_empty() { pname } else { pid };
            if !chosen.is_empty() {
                product_name.insert(id, chosen.to_string());
            }
        }
    }

    let mut pdf_to_prod: HashMap<usize, usize> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent
                .sub_args("PRODUCT_DEFINITION_FORMATION")
                .or_else(|| ent.sub_args("PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"))
            && let Some(prod_id) = args.get(2).and_then(StepVal::as_ref)
        {
            pdf_to_prod.insert(id, prod_id);
        }
    }

    let mut pd_name: HashMap<usize, String> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("PRODUCT_DEFINITION")
            && let Some(pdf_id) = args.get(2).and_then(StepVal::as_ref)
            && let Some(&prod_id) = pdf_to_prod.get(&pdf_id)
            && let Some(nm) = product_name.get(&prod_id)
        {
            pd_name.insert(id, nm.clone());
        }
    }

    // 2. PRODUCT_DEFINITION_SHAPE -> definition ref (either PD or NAUO)
    let mut pds_to_def: HashMap<usize, usize> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("PRODUCT_DEFINITION_SHAPE")
            && let Some(def_id) = args.get(2).and_then(StepVal::as_ref)
        {
            pds_to_def.insert(id, def_id);
        }
    }

    // 3. SHAPE_REPRESENTATIONs (all subtypes)
    let mut reps: HashMap<usize, ShapeRepInfo> = HashMap::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some(kind) = ent.kind() else {
            continue;
        };
        if !is_shape_rep_kind(kind) {
            continue;
        }
        let Some(args) = ent.simple_args() else {
            continue;
        };
        let rname = args
            .first()
            .and_then(StepVal::as_str)
            .unwrap_or("")
            .trim()
            .to_string();
        let mut items = Vec::new();
        if let Some(item_val) = args.get(1) {
            item_val.collect_refs(&mut items);
        }
        let ctx_id = args.get(2).and_then(StepVal::as_ref);
        reps.insert(
            id,
            ShapeRepInfo {
                name: rname,
                items,
                ctx_id,
            },
        );
    }

    let rep_units = |rep_id: usize| -> UnitScales {
        reps.get(&rep_id)
            .and_then(|r| r.ctx_id)
            .and_then(|cid| ctx_scales.get(&cid).copied())
            .unwrap_or(default_units)
    };

    // 4. SHAPE_DEFINITION_REPRESENTATION(#pds, #rep) -> map PD <-> rep
    let mut pd_to_reps: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut rep_to_pd: HashMap<usize, usize> = HashMap::new();
    for &id in ordered_ids {
        if let Some(ent) = entities.get(&id)
            && let Some(args) = ent.sub_args("SHAPE_DEFINITION_REPRESENTATION")
            && let (Some(pds_id), Some(rep_id)) = (
                args.first().and_then(StepVal::as_ref),
                args.get(1).and_then(StepVal::as_ref),
            )
            && let Some(&pd_id) = pds_to_def.get(&pds_id)
        {
            pd_to_reps.entry(pd_id).or_default().push(rep_id);
            rep_to_pd.entry(rep_id).or_insert(pd_id);
        }
    }

    // 5. Non-transformed SHAPE_REPRESENTATION_RELATIONSHIP links (e.g. SHAPE_REP -> ADVANCED_BREP_SHAPE_REP)
    let mut plain_rep_links: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut linked_child_reps: HashSet<usize> = HashSet::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        if ent.has_sub("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
            continue;
        }
        if let Some(args) = ent.sub_args("SHAPE_REPRESENTATION_RELATIONSHIP")
            && args.len() >= 4
            && let (Some(r1), Some(r2)) = (args[2].as_ref(), args[3].as_ref())
            && reps.contains_key(&r1)
            && reps.contains_key(&r2)
        {
            plain_rep_links.entry(r1).or_default().push(r2);
            plain_rep_links.entry(r2).or_default().push(r1);
            // If r2 is an ADVANCED_BREP/MANIFOLD_SURFACE rep linked from a base SHAPE_REPRESENTATION r1,
            // mark r2 as attached so it isn't emitted twice as an independent root.
            let r1_has_pd = rep_to_pd.contains_key(&r1);
            let r2_has_pd = rep_to_pd.contains_key(&r2);
            if r1_has_pd && !r2_has_pd {
                linked_child_reps.insert(r2);
            } else if r2_has_pd && !r1_has_pd {
                linked_child_reps.insert(r1);
            } else if reps.get(&r1).is_some_and(|ri| {
                !ri.items.iter().any(|it| entities.get(it).is_some_and(is_solid_container))
            }) {
                linked_child_reps.insert(r2);
            }
        }
    }

    // Helper: parse ITEM_DEFINED_TRANSFORMATION(#ax_from, #ax_to) -> T_to * T_from^{-1}
    let compute_idt = |idt_id: usize,
                       from_scale: f64,
                       to_scale: f64,
                       swap_order: bool|
     -> Option<Transform3d> {
        let ent = entities.get(&idt_id)?;
        let args = ent.sub_args("ITEM_DEFINED_TRANSFORMATION")?;
        let ax1_id = args.get(2)?.as_ref()?;
        let ax2_id = args.get(3)?.as_ref()?;
        let (from_id, to_id) = if swap_order {
            (ax2_id, ax1_id)
        } else {
            (ax1_id, ax2_id)
        };
        let (o1, z1, x1) =
            eval_axis2_placement(from_id, entities, raw_points, raw_dirs, from_scale)?;
        let (o2, z2, x2) = eval_axis2_placement(to_id, entities, raw_points, raw_dirs, to_scale)?;
        let t_from = Transform3d::from_axis2(o1, z1, x1);
        let t_to = Transform3d::from_axis2(o2, z2, x2);
        Some(t_to.mul(&t_from.inverse_rigid()))
    };

    // 6. Assembly edges from CONTEXT_DEPENDENT_SHAPE_REPRESENTATION + NAUO + RRWT
    let mut assembly_edges: HashMap<usize, Vec<AssemblyEdge>> = HashMap::new();
    let mut child_reps_in_asm: HashSet<usize> = HashSet::new();
    let mut parent_reps_in_asm: HashSet<usize> = HashSet::new();
    let mut consumed_rrwt: HashSet<usize> = HashSet::new();

    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some(cdsr_args) = ent.sub_args("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") else {
            continue;
        };
        let Some(rr_id) = cdsr_args.first().and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(pds_id) = cdsr_args.get(1).and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(rr_ent) = entities.get(&rr_id) else {
            continue;
        };
        let Some((rep_1, rep_2, idt_id)) = extract_rrwt(rr_ent) else {
            continue;
        };
        consumed_rrwt.insert(rr_id);

        // Resolve NAUO (relating = parent_pd, related = child_pd)
        let mut parent_pd = None;
        let mut child_pd = None;
        let mut occ_name = String::new();
        if let Some(&nauo_id) = pds_to_def.get(&pds_id)
            && let Some(nauo_ent) = entities.get(&nauo_id)
            && let Some(nargs) = nauo_ent.sub_args("NEXT_ASSEMBLY_USAGE_OCCURRENCE")
        {
            let nid = nargs.first().and_then(StepVal::as_str).unwrap_or("").trim();
            let nname = nargs.get(1).and_then(StepVal::as_str).unwrap_or("").trim();
            let rdes = nargs.get(5).and_then(StepVal::as_str).unwrap_or("").trim();
            occ_name = if !nname.is_empty() {
                nname.to_string()
            } else if !rdes.is_empty() {
                rdes.to_string()
            } else {
                nid.to_string()
            };
            parent_pd = nargs.get(3).and_then(StepVal::as_ref);
            child_pd = nargs.get(4).and_then(StepVal::as_ref);
        }

        // Determine (parent_rep, child_rep) cleanly:
        // Standard ISO-10303-214/OCCT/Fusion/SolidWorks puts rep_1 = child, rep_2 = parent.
        let (parent_rep, child_rep, swap_axes) = if let (Some(ppd), Some(cpd)) = (parent_pd, child_pd)
        {
            let r1_is_parent = pd_to_reps.get(&ppd).is_some_and(|v| v.contains(&rep_1));
            let r2_is_child = pd_to_reps.get(&cpd).is_some_and(|v| v.contains(&rep_2));
            let r1_is_child = pd_to_reps.get(&cpd).is_some_and(|v| v.contains(&rep_1));
            let r2_is_parent = pd_to_reps.get(&ppd).is_some_and(|v| v.contains(&rep_2));
            if r1_is_parent && r2_is_child && !(r1_is_child && r2_is_parent) {
                // Reversed rep order: check whether ITEM_DEFINED_TRANSFORMATION axes were also reversed.
                let mut swap = false;
                if let Some(idt_ent) = entities.get(&idt_id)
                    && let Some(iargs) = idt_ent.sub_args("ITEM_DEFINED_TRANSFORMATION")
                    && let (Some(ax1), Some(ax2)) =
                        (iargs.get(2).and_then(StepVal::as_ref), iargs.get(3).and_then(StepVal::as_ref))
                {
                    let ax1_in_parent = reps.get(&rep_1).is_some_and(|r| r.items.contains(&ax1));
                    let ax1_in_child = reps.get(&rep_2).is_some_and(|r| r.items.contains(&ax1));
                    let ax2_in_child = reps.get(&rep_2).is_some_and(|r| r.items.contains(&ax2));
                    if ax1 != ax2 && ax1_in_parent && !ax1_in_child && ax2_in_child {
                        swap = true;
                    }
                }
                (rep_1, rep_2, swap)
            } else {
                (rep_2, rep_1, false)
            }
        } else {
            (rep_2, rep_1, false)
        };

        let c_scale = rep_units(child_rep).length_to_mm;
        let p_scale = rep_units(parent_rep).length_to_mm;
        let xform = compute_idt(idt_id, c_scale, p_scale, swap_axes).unwrap_or(Transform3d::IDENTITY);

        assembly_edges
            .entry(parent_rep)
            .or_default()
            .push(AssemblyEdge {
                child_rep,
                transform: xform,
                occ_name,
                child_pd,
                mapped_item_id: None,
            });
        parent_reps_in_asm.insert(parent_rep);
        child_reps_in_asm.insert(child_rep);
    }

    // 7. Standalone RRWT without CDSR (some lightweight STEP exporters)
    for &id in ordered_ids {
        if consumed_rrwt.contains(&id) {
            continue;
        }
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let Some((rep_1, rep_2, idt_id)) = extract_rrwt(ent) else {
            continue;
        };
        let c_scale = rep_units(rep_1).length_to_mm;
        let p_scale = rep_units(rep_2).length_to_mm;
        let xform = compute_idt(idt_id, c_scale, p_scale, false).unwrap_or(Transform3d::IDENTITY);
        assembly_edges
            .entry(rep_2)
            .or_default()
            .push(AssemblyEdge {
                child_rep: rep_1,
                transform: xform,
                occ_name: String::new(),
                child_pd: rep_to_pd.get(&rep_1).copied(),
                mapped_item_id: None,
            });
        parent_reps_in_asm.insert(rep_2);
        child_reps_in_asm.insert(rep_1);
    }

    // 8. MAPPED_ITEM / REPRESENTATION_MAP edges inside SHAPE_REPRESENTATIONs
    for (&rep_id, rinfo) in &reps {
        let p_scale = rep_units(rep_id).length_to_mm;
        for &item_id in &rinfo.items {
            let Some(item_ent) = entities.get(&item_id) else {
                continue;
            };
            let Some(mi_args) = item_ent.sub_args("MAPPED_ITEM") else {
                continue;
            };
            let mi_name = mi_args
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .trim()
                .to_string();
            let Some(rmap_id) = mi_args.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(target_ax_id) = mi_args.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rmap_ent) = entities.get(&rmap_id) else {
                continue;
            };
            let Some(rm_args) = rmap_ent.sub_args("REPRESENTATION_MAP") else {
                continue;
            };
            let Some(origin_ax_id) = rm_args.first().and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(mapped_rep_id) = rm_args.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            let c_scale = rep_units(mapped_rep_id).length_to_mm;
            let xform = if let (Some((o1, z1, x1)), Some((o2, z2, x2))) = (
                eval_axis2_placement(origin_ax_id, entities, raw_points, raw_dirs, c_scale),
                eval_axis2_placement(target_ax_id, entities, raw_points, raw_dirs, p_scale),
            ) {
                Transform3d::from_axis2(o2, z2, x2)
                    .mul(&Transform3d::from_axis2(o1, z1, x1).inverse_rigid())
            } else {
                Transform3d::IDENTITY
            };

            assembly_edges
                .entry(rep_id)
                .or_default()
                .push(AssemblyEdge {
                    child_rep: mapped_rep_id,
                    transform: xform,
                    occ_name: mi_name,
                    child_pd: rep_to_pd.get(&mapped_rep_id).copied(),
                    mapped_item_id: Some(item_id),
                });
            parent_reps_in_asm.insert(rep_id);
            child_reps_in_asm.insert(mapped_rep_id);
        }
    }

    // Also mark plain-linked reps of any child_rep as part of the assembly so they don't spawn as extra roots
    let mut child_or_linked = child_reps_in_asm.clone();
    {
        let mut q: VecDeque<usize> = child_reps_in_asm.iter().copied().collect();
        while let Some(r) = q.pop_front() {
            if let Some(nbrs) = plain_rep_links.get(&r) {
                for &nb in nbrs {
                    if child_or_linked.insert(nb) {
                        q.push_back(nb);
                    }
                }
            }
        }
    }

    // 9. Determine root representations
    let mut root_reps: Vec<usize> = Vec::new();
    for &rep_id in ordered_ids {
        if !reps.contains_key(&rep_id) {
            continue;
        }
        if child_or_linked.contains(&rep_id) {
            continue;
        }
        if parent_reps_in_asm.contains(&rep_id) {
            root_reps.push(rep_id);
            continue;
        }
        if linked_child_reps.contains(&rep_id) {
            continue;
        }
        // Check if rep (or plain-linked rep) directly holds solids
        let rinfo = &reps[&rep_id];
        let has_solids = rinfo
            .items
            .iter()
            .any(|it| entities.get(it).is_some_and(is_solid_container));
        let linked_has_solids = plain_rep_links.get(&rep_id).is_some_and(|links| {
            links.iter().any(|l| {
                reps.get(l).is_some_and(|ri| {
                    ri.items
                        .iter()
                        .any(|it| entities.get(it).is_some_and(is_solid_container))
                })
            })
        });
        if has_solids || linked_has_solids {
            root_reps.push(rep_id);
        }
    }

    // 10. Traverse assembly DAG from every root collecting world-transformed solid instances
    let mut instances: Vec<ResolvedSolidInstance> = Vec::new();

    #[allow(clippy::too_many_arguments)]
    fn walk_rep(
        rep_id: usize,
        world_xform: Transform3d,
        occ_hint: Option<&str>,
        pd_hint: Option<usize>,
        mapped_item_id: Option<usize>,
        path_visited: &mut HashSet<usize>,
        entities: &HashMap<usize, StepEntity>,
        reps: &HashMap<usize, ShapeRepInfo>,
        plain_rep_links: &HashMap<usize, Vec<usize>>,
        assembly_edges: &HashMap<usize, Vec<AssemblyEdge>>,
        rep_to_pd: &HashMap<usize, usize>,
        pd_name: &HashMap<usize, String>,
        ctx_scales: &HashMap<usize, UnitScales>,
        default_units: UnitScales,
        fallback_name: &str,
        out: &mut Vec<ResolvedSolidInstance>,
    ) {
        if !path_visited.insert(rep_id) {
            return;
        }
        let Some(rinfo) = reps.get(&rep_id) else {
            path_visited.remove(&rep_id);
            return;
        };

        let units = rinfo
            .ctx_id
            .and_then(|cid| ctx_scales.get(&cid).copied())
            .unwrap_or(default_units);
        let cur_pd = rep_to_pd.get(&rep_id).copied().or(pd_hint);
        let cur_prod_name = cur_pd.and_then(|pid| pd_name.get(&pid).map(String::as_str));

        // Direct solids inside this representation
        let direct_solids: Vec<usize> = rinfo
            .items
            .iter()
            .copied()
            .filter(|it| entities.get(it).is_some_and(is_solid_container))
            .collect();

        let multi_solid = direct_solids.len() > 1;
        for (sidx, solid_id) in direct_solids.into_iter().enumerate() {
            let solid_raw_name = entities
                .get(&solid_id)
                .and_then(StepEntity::first_string)
                .unwrap_or("")
                .trim();

            let chosen_name = choose_part_name(
                solid_raw_name,
                occ_hint,
                cur_prod_name,
                &rinfo.name,
                fallback_name,
                multi_solid,
                sidx,
            );

            out.push(ResolvedSolidInstance {
                part_name: chosen_name,
                solid_id,
                rep_id: Some(rep_id),
                mapped_item_id,
                world_xform,
                units,
            });
        }

        // Follow plain SHAPE_REPRESENTATION_RELATIONSHIP links (same world transform)
        if let Some(links) = plain_rep_links.get(&rep_id) {
            for &linked_id in links {
                walk_rep(
                    linked_id,
                    world_xform,
                    occ_hint,
                    cur_pd,
                    mapped_item_id,
                    path_visited,
                    entities,
                    reps,
                    plain_rep_links,
                    assembly_edges,
                    rep_to_pd,
                    pd_name,
                    ctx_scales,
                    default_units,
                    fallback_name,
                    out,
                );
            }
        }

        // Follow outgoing assembly / MAPPED_ITEM transforms
        if let Some(edges) = assembly_edges.get(&rep_id) {
            for edge in edges {
                let child_xform = world_xform.mul(&edge.transform);
                let next_occ = if !edge.occ_name.is_empty() {
                    Some(edge.occ_name.as_str())
                } else {
                    None
                };
                walk_rep(
                    edge.child_rep,
                    child_xform,
                    next_occ,
                    edge.child_pd,
                    edge.mapped_item_id.or(mapped_item_id),
                    path_visited,
                    entities,
                    reps,
                    plain_rep_links,
                    assembly_edges,
                    rep_to_pd,
                    pd_name,
                    ctx_scales,
                    default_units,
                    fallback_name,
                    out,
                );
            }
        }

        path_visited.remove(&rep_id);
    }

    let mut path_visited = HashSet::new();
    for root_id in root_reps {
        walk_rep(
            root_id,
            Transform3d::IDENTITY,
            None,
            None,
            None,
            &mut path_visited,
            entities,
            &reps,
            &plain_rep_links,
            &assembly_edges,
            &rep_to_pd,
            &pd_name,
            ctx_scales,
            default_units,
            fallback_name,
            &mut instances,
        );
    }

    // Fallback: STEP files with no SHAPE_REPRESENTATION (e.g. minimal standalone MANIFOLD_SOLID_BREP)
    if instances.is_empty() {
        let single_prod = if pd_name.len() == 1 {
            pd_name.values().next().map(String::as_str)
        } else {
            None
        };
        let direct: Vec<usize> = ordered_ids
            .iter()
            .copied()
            .filter(|id| entities.get(id).is_some_and(is_solid_container))
            .collect();
        let multi = direct.len() > 1;
        for (sidx, solid_id) in direct.into_iter().enumerate() {
            let sname = entities
                .get(&solid_id)
                .and_then(StepEntity::first_string)
                .unwrap_or("")
                .trim();
            let chosen = choose_part_name(sname, None, single_prod, "", fallback_name, multi, sidx);
            instances.push(ResolvedSolidInstance {
                part_name: chosen,
                solid_id,
                rep_id: None,
                mapped_item_id: None,
                world_xform: Transform3d::IDENTITY,
                units: default_units,
            });
        }
    }

    // Deduplicate identical (solid_id, quantized_transform) instances (e.g. KiCad/OCCT files where a solid
    // is listed in both an ADVANCED_BREP_SHAPE_REPRESENTATION and a parent SHAPE_REPRESENTATION at identity).
    let mut seen_placed: HashSet<(usize, [i64; 12])> = HashSet::new();
    instances.retain(|inst| {
        let q = |v: f64| -> i64 { (v * 10_000.0).round() as i64 };
        let m = inst.world_xform.m;
        let t = inst.world_xform.t;
        let key = [
            q(m[0][0]), q(m[0][1]), q(m[0][2]),
            q(m[1][0]), q(m[1][1]), q(m[1][2]),
            q(m[2][0]), q(m[2][1]), q(m[2][2]),
            q(t[0]),    q(t[1]),    q(t[2]),
        ];
        seen_placed.insert((inst.solid_id, key))
    });

    // Disambiguate duplicate part names cleanly (e.g. multiple instances of the same bolt/pin)
    let mut name_totals: HashMap<String, usize> = HashMap::new();
    for inst in &instances {
        *name_totals.entry(inst.part_name.clone()).or_insert(0) += 1;
    }
    let mut name_seen: HashMap<String, usize> = HashMap::new();
    for inst in &mut instances {
        if name_totals.get(&inst.part_name).copied().unwrap_or(0) > 1 {
            let c = name_seen.entry(inst.part_name.clone()).or_insert(0);
            *c += 1;
            inst.part_name = format!("{}_{}", inst.part_name, *c);
        }
    }

    instances
}

fn extract_rrwt(ent: &StepEntity) -> Option<(usize, usize, usize)> {
    let rrwt_args = ent.sub_args("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")?;
    if let Some(rr_args) = ent.sub_args("REPRESENTATION_RELATIONSHIP") {
        // Complex entity: REPRESENTATION_RELATIONSHIP(name, desc, rep_1, rep_2)
        //                 + REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#idt)
        let r1 = rr_args.get(2)?.as_ref()?;
        let r2 = rr_args.get(3)?.as_ref()?;
        let idt = rrwt_args.first()?.as_ref()?;
        Some((r1, r2, idt))
    } else if rrwt_args.len() >= 5 {
        // Simple entity: REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(name, desc, rep_1, rep_2, #idt)
        let r1 = rrwt_args[2].as_ref()?;
        let r2 = rrwt_args[3].as_ref()?;
        let idt = rrwt_args[4].as_ref()?;
        Some((r1, r2, idt))
    } else {
        None
    }
}

fn choose_part_name(
    solid_name: &str,
    occ_hint: Option<&str>,
    prod_name: Option<&str>,
    rep_name: &str,
    fallback_name: &str,
    multi_solid: bool,
    solid_idx: usize,
) -> String {
    let clean_occ = occ_hint.map(str::trim).filter(|s| !s.is_empty() && !is_generic_solid_name(s));
    let clean_prod = prod_name
        .map(str::trim)
        .filter(|s| !s.is_empty() && !is_generic_solid_name(s));
    let clean_solid = (!is_generic_solid_name(solid_name)).then_some(solid_name.trim());
    let clean_rep = (!is_generic_solid_name(rep_name)).then_some(rep_name.trim());

    if multi_solid {
        if let Some(s) = clean_solid {
            return s.to_string();
        }
        let base = clean_occ
            .or(clean_prod)
            .or(clean_rep)
            .unwrap_or(fallback_name);
        return format!("{base}_{}", solid_idx + 1);
    }

    // Single solid in representation:
    // Prefer occurrence name if distinct & meaningful, then solid name if meaningful, then product name, then rep name.
    if let Some(occ) = clean_occ {
        // If occ_name looks like a real component name (not a numeric ID or generic instance index)
        if !occ.chars().all(|c| c.is_ascii_digit()) {
            return occ.to_string();
        }
    }
    if let Some(p) = clean_prod {
        // If solid_name is meaningful and differs from generic boilerplate (e.g. our own export where PRODUCT is assembly title),
        // prefer solid_name only when it doesn't look like a SolidWorks feature name.
        if let Some(s) = clean_solid
            && s != p
            && !s.contains(' ')
        {
            return s.to_string();
        }
        return p.to_string();
    }
    if let Some(s) = clean_solid {
        return s.to_string();
    }
    if let Some(r) = clean_rep {
        return r.to_string();
    }
    fallback_name.to_string()
}

// ============================================================================
// B-Rep Face Tessellation (All 4 Curves, All 6 Surface Families, Exact Normals)
// ============================================================================

struct TessTri {
    pts: [Vec3d; 3],
    norms: [Vec3d; 3],
}

struct TessFace {
    raw_name: Option<String>,
    kind: SurfaceKind,
    color: [f32; 3],
    tris: Vec<TessTri>,
    /// True if `tris` carry exact analytical/NURBS vertex normals (skip faceted angle smoothing).
    exact_normals: bool,
    /// Hint from STEP `CYLINDRICAL_SURFACE` whether this face is inward (bore).
    cyl_inward_hint: Option<bool>,
    /// Cylinder axis origin in local mm (for split-cylinder merging).
    cyl_origin_local: Option<Vec3d>,
}

struct GeometryContext<'a> {
    entities: &'a HashMap<usize, StepEntity>,
    raw_points: &'a HashMap<usize, Vec3d>,
    units: UnitScales,
    vertex_pt: HashMap<usize, Vec3d>,
    axes: HashMap<usize, (Vec3d, Vec3d, Vec3d)>,
    ec_segs: HashMap<usize, usize>,
}

impl<'a> GeometryContext<'a> {
    fn new(
        entities: &'a HashMap<usize, StepEntity>,
        raw_points: &'a HashMap<usize, Vec3d>,
        raw_dirs: &'a HashMap<usize, Vec3d>,
        units: UnitScales,
    ) -> Self {
        let mut vertex_pt = HashMap::new();
        let mut axes = HashMap::new();

        for (&id, ent) in entities {
            if let Some(args) = ent.sub_args("VERTEX_POINT")
                && let Some(pid) = args.get(1).and_then(StepVal::as_ref)
                && let Some(&p) = raw_points.get(&pid)
            {
                vertex_pt.insert(id, p.scale(units.length_to_mm));
            } else if ent.has_sub("AXIS2_PLACEMENT_3D")
                && let Some(ax) = eval_axis2_placement(
                    id,
                    entities,
                    raw_points,
                    raw_dirs,
                    units.length_to_mm,
                )
            {
                axes.insert(id, ax);
            }
        }

        let mut ctx = Self {
            entities,
            raw_points,
            units,
            vertex_pt,
            axes,
            ec_segs: HashMap::new(),
        };
        ctx.precompute_curved_edge_segments();
        ctx
    }

    fn point(&self, cp_id: usize) -> Option<Vec3d> {
        self.raw_points
            .get(&cp_id)
            .map(|p| p.scale(self.units.length_to_mm))
    }

    /// Unwrap `SURFACE_CURVE` / `SEAM_CURVE` / `TRIMMED_CURVE` to its underlying 3D curve entity ID.
    fn unwrap_curve_id(&self, mut cid: usize) -> usize {
        for _ in 0..6 {
            let Some(ent) = self.entities.get(&cid) else {
                break;
            };
            if let Some(args) = ent
                .sub_args("SURFACE_CURVE")
                .or_else(|| ent.sub_args("SEAM_CURVE"))
                .or_else(|| ent.sub_args("INTERSECTION_CURVE"))
                .or_else(|| ent.sub_args("TRIMMED_CURVE"))
                && let Some(inner) = args.get(1).and_then(StepVal::as_ref)
            {
                cid = inner;
                continue;
            }
            break;
        }
        cid
    }

    fn precompute_curved_edge_segments(&mut self) {
        let scale = self.units.length_to_mm;

        for (&ec_id, ent) in self.entities {
            let Some(args) = ent.sub_args("EDGE_CURVE") else {
                continue;
            };
            if args.len() < 4 {
                continue;
            }
            let Some(v_start) = args[1].as_ref() else {
                continue;
            };
            let Some(v_end) = args[2].as_ref() else {
                continue;
            };
            let Some(raw_cid) = args[3].as_ref() else {
                continue;
            };
            let ec_same = args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
            let cid = self.unwrap_curve_id(raw_cid);
            let Some(curve) = self.entities.get(&cid) else {
                continue;
            };

            if let Some(cargs) = curve.sub_args("CIRCLE")
                && let (Some(ax_id), Some(raw_rad)) = (
                    cargs.get(1).and_then(StepVal::as_ref),
                    cargs.get(2).and_then(StepVal::as_f64),
                )
                && let Some(&(c, z_ax, x_ax)) = self.axes.get(&ax_id)
            {
                let rad = raw_rad * scale;
                let sweep = self.circle_sweep(v_start, v_end, c, z_ax, x_ax, ec_same, rad);
                let segs = adaptive_circle_segments(rad as f32, sweep as f32, 0.05);
                self.ec_segs.insert(ec_id, segs);
            } else if let Some(eargs) = curve.sub_args("ELLIPSE")
                && let (Some(ax_id), Some(ra), Some(rb)) = (
                    eargs.get(1).and_then(StepVal::as_ref),
                    eargs.get(2).and_then(StepVal::as_f64),
                    eargs.get(3).and_then(StepVal::as_f64),
                )
                && let Some(&(c, z_ax, x_ax)) = self.axes.get(&ax_id)
            {
                let a = (ra * scale).max(1e-6);
                let b = (rb * scale).max(1e-6);
                let sweep = self.ellipse_sweep(v_start, v_end, c, z_ax, x_ax, a, b, ec_same);
                let segs = adaptive_circle_segments(a.max(b) as f32, sweep as f32, 0.05);
                self.ec_segs.insert(ec_id, segs);
            }
        }

        // Synchronize segment counts across paired curved loops on Cylinder / Cone / Torus faces
        for _ in 0..32 {
            let mut changed = false;
            for ent in self.entities.values() {
                let Some(fargs) = ent
                    .sub_args("ADVANCED_FACE")
                    .or_else(|| ent.sub_args("FACE_SURFACE"))
                else {
                    continue;
                };
                if fargs.len() < 3 {
                    continue;
                }
                let Some(surf_id) = fargs[2].as_ref() else {
                    continue;
                };
                let Some(surf) = self.entities.get(&surf_id) else {
                    continue;
                };
                if !surf.has_sub("CYLINDRICAL_SURFACE")
                    && !surf.has_sub("CONICAL_SURFACE")
                    && !surf.has_sub("TOROIDAL_SURFACE")
                {
                    continue;
                }
                let mut bound_ids = Vec::new();
                fargs[1].collect_refs(&mut bound_ids);
                let mut curved_ecs = Vec::new();
                for bid in bound_ids {
                    if let Some(bent) = self.entities.get(&bid)
                        && let Some(bargs) = bent
                            .sub_args("FACE_OUTER_BOUND")
                            .or_else(|| bent.sub_args("FACE_BOUND"))
                        && let Some(lid) = bargs.get(1).and_then(StepVal::as_ref)
                        && let Some(lent) = self.entities.get(&lid)
                        && let Some(largs) = lent.sub_args("EDGE_LOOP")
                    {
                        let mut oe_ids = Vec::new();
                        if let Some(lv) = largs.get(1) {
                            lv.collect_refs(&mut oe_ids);
                        }
                        for oe_id in oe_ids {
                            if let Some(oe) = self.entities.get(&oe_id)
                                && let Some(oeargs) = oe.sub_args("ORIENTED_EDGE")
                                && let Some(ec_id) = oeargs.get(3).and_then(StepVal::as_ref)
                                && self.ec_segs.contains_key(&ec_id)
                            {
                                curved_ecs.push(ec_id);
                            }
                        }
                    }
                }
                if curved_ecs.len() >= 2 {
                    let mx = curved_ecs
                        .iter()
                        .filter_map(|id| self.ec_segs.get(id).copied())
                        .max()
                        .unwrap_or(24);
                    for id in curved_ecs {
                        if self.ec_segs.get(&id).copied() != Some(mx) {
                            self.ec_segs.insert(id, mx);
                            changed = true;
                        }
                    }
                }
            }
            if !changed {
                break;
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn circle_sweep(
        &self,
        v_start: usize,
        v_end: usize,
        c: Vec3d,
        z_ax: Vec3d,
        x_ax: Vec3d,
        ec_same: bool,
        rad: f64,
    ) -> f64 {
        if v_start == v_end {
            return TAU;
        }
        let (Some(&p0), Some(&p1)) = (self.vertex_pt.get(&v_start), self.vertex_pt.get(&v_end))
        else {
            return TAU;
        };
        if p0.dist(p1) <= 1e-6 * rad.max(1.0) {
            return TAU;
        }
        let y_ax = z_ax.cross(x_ax).normalize();
        let d0 = p0.sub(c);
        let d1 = p1.sub(c);
        let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
        let a1 = d1.dot(y_ax).atan2(d1.dot(x_ax));
        let mut da = if ec_same { a1 - a0 } else { a0 - a1 };
        while da <= 1e-5 {
            da += TAU;
        }
        while da > TAU + 1e-5 {
            da -= TAU;
        }
        da
    }

    #[allow(clippy::too_many_arguments)]
    fn ellipse_sweep(
        &self,
        v_start: usize,
        v_end: usize,
        c: Vec3d,
        z_ax: Vec3d,
        x_ax: Vec3d,
        a: f64,
        b: f64,
        ec_same: bool,
    ) -> f64 {
        if v_start == v_end {
            return TAU;
        }
        let (Some(&p0), Some(&p1)) = (self.vertex_pt.get(&v_start), self.vertex_pt.get(&v_end))
        else {
            return TAU;
        };
        if p0.dist(p1) <= 1e-6 * a.max(b).max(1.0) {
            return TAU;
        }
        let y_ax = z_ax.cross(x_ax).normalize();
        let d0 = p0.sub(c);
        let d1 = p1.sub(c);
        let t0 = (d0.dot(y_ax) / b).atan2(d0.dot(x_ax) / a);
        let t1 = (d1.dot(y_ax) / b).atan2(d1.dot(x_ax) / a);
        let mut dt = if ec_same { t1 - t0 } else { t0 - t1 };
        while dt <= 1e-5 {
            dt += TAU;
        }
        while dt > TAU + 1e-5 {
            dt -= TAU;
        }
        dt
    }

    fn parse_nurbs_curve(&self, ent: &StepEntity) -> Option<NurbsCurve> {
        let scale = self.units.length_to_mm;

        // 1. Simple B_SPLINE_CURVE_WITH_KNOTS('name', degree, (#p...), form, closed, self_int, (mults), (knots), spec)
        if let Some(args) = ent.sub_args("B_SPLINE_CURVE_WITH_KNOTS")
            && ent.kind() == Some("B_SPLINE_CURVE_WITH_KNOTS")
            && args.len() >= 8
        {
            let degree = args[1].as_usize()?;
            let mut cp_refs = Vec::new();
            args[2].collect_refs(&mut cp_refs);
            let cps: Option<Vec<[f64; 3]>> = cp_refs
                .into_iter()
                .map(|r| self.raw_points.get(&r).map(|p| p.scale(scale).to_array()))
                .collect();
            let cps = cps?;
            let mults = parse_usize_val_list(&args[6])?;
            let uniq = parse_f64_val_list(&args[7])?;
            let knots = expand_knots(&mults, &uniq);
            let weights = vec![1.0; cps.len()];
            return NurbsCurve::new(degree, knots, cps, weights).ok();
        }

        // 2. Complex B_SPLINE_CURVE + B_SPLINE_CURVE_WITH_KNOTS (+ optional RATIONAL_B_SPLINE_CURVE)
        if let Some(bsc_args) = ent.sub_args("B_SPLINE_CURVE") {
            let degree = bsc_args.first()?.as_usize()?;
            let mut cp_refs = Vec::new();
            bsc_args.get(1)?.collect_refs(&mut cp_refs);
            let cps: Option<Vec<[f64; 3]>> = cp_refs
                .into_iter()
                .map(|r| self.raw_points.get(&r).map(|p| p.scale(scale).to_array()))
                .collect();
            let cps = cps?;
            let n = cps.len();
            let knots = if let Some(kargs) = ent.sub_args("B_SPLINE_CURVE_WITH_KNOTS") {
                let mults = parse_usize_val_list(kargs.first()?)?;
                let uniq = parse_f64_val_list(kargs.get(1)?)?;
                expand_knots(&mults, &uniq)
            } else if ent.has_sub("BEZIER_CURVE") {
                bezier_knots(degree)
            } else {
                clamped_uniform_knots(n, degree)
            };
            let weights = if let Some(rargs) = ent.sub_args("RATIONAL_B_SPLINE_CURVE") {
                parse_f64_val_list(rargs.first()?)?
            } else {
                vec![1.0; n]
            };
            return NurbsCurve::new(degree, knots, cps, weights).ok();
        }

        // 3. Simple BEZIER_CURVE / QUASI_UNIFORM_CURVE / UNIFORM_CURVE
        if let Some(args) = ent
            .sub_args("BEZIER_CURVE")
            .or_else(|| ent.sub_args("QUASI_UNIFORM_CURVE"))
            .or_else(|| ent.sub_args("UNIFORM_CURVE"))
            && args.len() >= 3
        {
            let degree = args[1].as_usize()?;
            let mut cp_refs = Vec::new();
            args[2].collect_refs(&mut cp_refs);
            let cps: Option<Vec<[f64; 3]>> = cp_refs
                .into_iter()
                .map(|r| self.raw_points.get(&r).map(|p| p.scale(scale).to_array()))
                .collect();
            let cps = cps?;
            let knots = clamped_uniform_knots(cps.len(), degree);
            let weights = vec![1.0; cps.len()];
            return NurbsCurve::new(degree, knots, cps, weights).ok();
        }

        None
    }

    fn parse_nurbs_surface(&self, ent: &StepEntity) -> Option<NurbsSurface> {
        let scale = self.units.length_to_mm;

        // 1. Simple B_SPLINE_SURFACE_WITH_KNOTS
        if let Some(args) = ent.sub_args("B_SPLINE_SURFACE_WITH_KNOTS")
            && ent.kind() == Some("B_SPLINE_SURFACE_WITH_KNOTS")
            && args.len() >= 12
        {
            let deg_u = args[1].as_usize()?;
            let deg_v = args[2].as_usize()?;
            let (nu, nv, cps) = parse_cp_grid_val(&args[3], self.raw_points, scale)?;
            let u_mults = parse_usize_val_list(&args[8])?;
            let v_mults = parse_usize_val_list(&args[9])?;
            let u_uniq = parse_f64_val_list(&args[10])?;
            let v_uniq = parse_f64_val_list(&args[11])?;
            let knots_u = expand_knots(&u_mults, &u_uniq);
            let knots_v = expand_knots(&v_mults, &v_uniq);
            return NurbsSurface::new(
                deg_u,
                deg_v,
                knots_u,
                knots_v,
                nu,
                nv,
                cps,
                vec![1.0; nu * nv],
            )
            .ok();
        }

        // 2. Complex B_SPLINE_SURFACE + B_SPLINE_SURFACE_WITH_KNOTS (+ optional RATIONAL_B_SPLINE_SURFACE)
        if let Some(bss_args) = ent.sub_args("B_SPLINE_SURFACE") {
            let deg_u = bss_args.first()?.as_usize()?;
            let deg_v = bss_args.get(1)?.as_usize()?;
            let (nu, nv, cps) = parse_cp_grid_val(bss_args.get(2)?, self.raw_points, scale)?;
            let (knots_u, knots_v) = if let Some(kargs) = ent.sub_args("B_SPLINE_SURFACE_WITH_KNOTS")
            {
                let u_mults = parse_usize_val_list(kargs.first()?)?;
                let v_mults = parse_usize_val_list(kargs.get(1)?)?;
                let u_uniq = parse_f64_val_list(kargs.get(2)?)?;
                let v_uniq = parse_f64_val_list(kargs.get(3)?)?;
                (expand_knots(&u_mults, &u_uniq), expand_knots(&v_mults, &v_uniq))
            } else if ent.has_sub("BEZIER_SURFACE") {
                (bezier_knots(deg_u), bezier_knots(deg_v))
            } else {
                (
                    clamped_uniform_knots(nu, deg_u),
                    clamped_uniform_knots(nv, deg_v),
                )
            };
            let weights = if let Some(rargs) = ent.sub_args("RATIONAL_B_SPLINE_SURFACE") {
                parse_weight_grid_val(rargs.first()?, nu, nv)?
            } else {
                vec![1.0; nu * nv]
            };
            return NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, cps, weights).ok();
        }

        // 3. Simple BEZIER_SURFACE / QUASI_UNIFORM_SURFACE / UNIFORM_SURFACE
        if let Some(args) = ent
            .sub_args("BEZIER_SURFACE")
            .or_else(|| ent.sub_args("QUASI_UNIFORM_SURFACE"))
            .or_else(|| ent.sub_args("UNIFORM_SURFACE"))
            && args.len() >= 4
        {
            let deg_u = args[1].as_usize()?;
            let deg_v = args[2].as_usize()?;
            let (nu, nv, cps) = parse_cp_grid_val(&args[3], self.raw_points, scale)?;
            return NurbsSurface::new(
                deg_u,
                deg_v,
                clamped_uniform_knots(nu, deg_u),
                clamped_uniform_knots(nv, deg_v),
                nu,
                nv,
                cps,
                vec![1.0; nu * nv],
            )
            .ok();
        }

        None
    }

    /// Canonical edge curve sampling `[start ..= end]` honoring `EDGE_CURVE.same_sense` and
    /// `ORIENTED_EDGE.orientation`. Returns `(points, is_circle_or_ellipse)`.
    fn sample_edge_curve(&self, ec_id: usize, oe_same: bool) -> Option<(Vec<Vec3d>, bool)> {
        let ec = self.entities.get(&ec_id)?;
        let args = ec.sub_args("EDGE_CURVE")?;
        if args.len() < 4 {
            return None;
        }
        let v_start = args[1].as_ref()?;
        let v_end = args[2].as_ref()?;
        let raw_cid = args[3].as_ref()?;
        let ec_same = args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
        let p0 = *self.vertex_pt.get(&v_start)?;
        let p1 = *self.vertex_pt.get(&v_end)?;

        let cid = self.unwrap_curve_id(raw_cid);
        let curve = self.entities.get(&cid);
        let scale = self.units.length_to_mm;

        let (mut pts, is_conic) = if let Some(c) = curve
            && let Some(cargs) = c.sub_args("CIRCLE")
            && let (Some(ax_id), Some(raw_rad)) = (
                cargs.get(1).and_then(StepVal::as_ref),
                cargs.get(2).and_then(StepVal::as_f64),
            )
            && let Some(&(center, z_ax, x_ax)) = self.axes.get(&ax_id)
        {
            let rad = raw_rad * scale;
            let y_ax = z_ax.cross(x_ax).normalize();
            let segs = self.ec_segs.get(&ec_id).copied().unwrap_or(24).max(4);
            let mut out = Vec::with_capacity(segs + 1);
            let full = v_start == v_end || p0.dist(p1) <= 1e-6 * rad.max(1.0);
            let d0 = p0.sub(center);
            let a0 = d0.dot(y_ax).atan2(d0.dot(x_ax));
            let sign = if ec_same { 1.0 } else { -1.0 };
            if full {
                out.push(p0);
                for s in 1..segs {
                    let a = a0 + sign * TAU * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(rad * a.cos()))
                            .add(y_ax.scale(rad * a.sin())),
                    );
                }
                out.push(p0);
            } else {
                let da = self.circle_sweep(v_start, v_end, center, z_ax, x_ax, ec_same, rad);
                out.push(p0);
                for s in 1..segs {
                    let a = a0 + sign * da * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(rad * a.cos()))
                            .add(y_ax.scale(rad * a.sin())),
                    );
                }
                out.push(p1);
            }
            (out, true)
        } else if let Some(c) = curve
            && let Some(eargs) = c.sub_args("ELLIPSE")
            && let (Some(ax_id), Some(ra), Some(rb)) = (
                eargs.get(1).and_then(StepVal::as_ref),
                eargs.get(2).and_then(StepVal::as_f64),
                eargs.get(3).and_then(StepVal::as_f64),
            )
            && let Some(&(center, z_ax, x_ax)) = self.axes.get(&ax_id)
        {
            let a = (ra * scale).max(1e-6);
            let b = (rb * scale).max(1e-6);
            let y_ax = z_ax.cross(x_ax).normalize();
            let segs = self.ec_segs.get(&ec_id).copied().unwrap_or(28).max(8);
            let full = v_start == v_end || p0.dist(p1) <= 1e-6 * a.max(b).max(1.0);
            let d0 = p0.sub(center);
            let t0 = (d0.dot(y_ax) / b).atan2(d0.dot(x_ax) / a);
            let sign = if ec_same { 1.0 } else { -1.0 };
            let mut out = Vec::with_capacity(segs + 1);
            if full {
                out.push(p0);
                for s in 1..segs {
                    let t = t0 + sign * TAU * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(a * t.cos()))
                            .add(y_ax.scale(b * t.sin())),
                    );
                }
                out.push(p0);
            } else {
                let dt = self.ellipse_sweep(v_start, v_end, center, z_ax, x_ax, a, b, ec_same);
                out.push(p0);
                for s in 1..segs {
                    let t = t0 + sign * dt * (s as f64 / segs as f64);
                    out.push(
                        center
                            .add(x_ax.scale(a * t.cos()))
                            .add(y_ax.scale(b * t.sin())),
                    );
                }
                out.push(p1);
            }
            (out, true)
        } else if let Some(c) = curve
            && let Some(nurbs) = self.parse_nurbs_curve(c)
        {
            let (u_min, u_max) = nurbs.domain();
            let c_start = Vec3d::from_array(nurbs.eval(u_min));
            let c_end = Vec3d::from_array(nurbs.eval(u_max));
            let tol_ep = 1e-3 * c_start.dist(c_end).max(1.0);

            let (ua, ub) = if ec_same && c_start.dist(p0) <= tol_ep && c_end.dist(p1) <= tol_ep {
                (u_min, u_max)
            } else if !ec_same && c_end.dist(p0) <= tol_ep && c_start.dist(p1) <= tol_ep {
                (u_max, u_min)
            } else {
                let u0 = closest_param_on_curve(&nurbs, p0);
                let u1 = closest_param_on_curve(&nurbs, p1);
                if (u1 - u0).abs() < 1e-9 && v_start == v_end {
                    if ec_same { (u_min, u_max) } else { (u_max, u_min) }
                } else {
                    (u0, u1)
                }
            };

            let n_segs = (nurbs.control_points.len().saturating_mul(3)).clamp(12, 48);
            let mut out = Vec::with_capacity(n_segs + 1);
            out.push(p0);
            for s in 1..n_segs {
                let t = s as f64 / n_segs as f64;
                let u = ua + (ub - ua) * t;
                out.push(Vec3d::from_array(nurbs.eval(u)));
            }
            out.push(p1);
            (out, false)
        } else if let Some(c) = curve
            && let Some(pargs) = c.sub_args("POLYLINE")
            && let Some(plist) = pargs.get(1)
        {
            let mut refs = Vec::new();
            plist.collect_refs(&mut refs);
            let mut out: Vec<Vec3d> = refs.into_iter().filter_map(|r| self.point(r)).collect();
            if out.len() >= 2 {
                if !ec_same {
                    out.reverse();
                }
                out[0] = p0;
                *out.last_mut().unwrap() = p1;
                (out, false)
            } else {
                (vec![p0, p1], false)
            }
        } else {
            (vec![p0, p1], false)
        };

        if !oe_same {
            pts.reverse();
        }
        Some((pts, is_conic))
    }

    fn resolve_loop(&self, loop_id: usize, bound_orient: bool) -> (Vec<Vec3d>, Option<Vec3d>) {
        let Some(ent) = self.entities.get(&loop_id) else {
            return (Vec::new(), None);
        };

        // Degenerate 1-vertex pole/apex loop
        if let Some(vargs) = ent.sub_args("VERTEX_LOOP")
            && let Some(vid) = vargs.get(1).and_then(StepVal::as_ref)
            && let Some(&pt) = self.vertex_pt.get(&vid)
        {
            return (Vec::new(), Some(pt));
        }

        if let Some(pargs) = ent.sub_args("POLY_LOOP") {
            let mut refs = Vec::new();
            if let Some(lv) = pargs.get(1) {
                lv.collect_refs(&mut refs);
            }
            let mut pts: Vec<Vec3d> = refs.into_iter().filter_map(|r| self.point(r)).collect();
            if !bound_orient {
                pts.reverse();
            }
            return (pts, None);
        }

        if let Some(largs) = ent.sub_args("EDGE_LOOP") {
            let mut oe_ids = Vec::new();
            if let Some(lv) = largs.get(1) {
                lv.collect_refs(&mut oe_ids);
            }
            if !bound_orient {
                oe_ids.reverse();
            }
            let mut loop_pts = Vec::new();
            for oe_id in oe_ids {
                let Some(oe) = self.entities.get(&oe_id) else {
                    continue;
                };
                let Some(oeargs) = oe.sub_args("ORIENTED_EDGE") else {
                    continue;
                };
                let Some(ec_id) = oeargs.get(3).and_then(StepVal::as_ref) else {
                    continue;
                };
                let raw_oe_same = oeargs.get(4).and_then(StepVal::as_bool).unwrap_or(true);
                let eff_same = if bound_orient { raw_oe_same } else { !raw_oe_same };
                if let Some((pts, _)) = self.sample_edge_curve(ec_id, eff_same)
                    && pts.len() >= 2
                {
                    loop_pts.extend_from_slice(&pts[..pts.len() - 1]);
                }
            }
            return (loop_pts, None);
        }

        (Vec::new(), None)
    }

    fn loop_conic_arcs(&self, loop_id: usize, bound_orient: bool) -> Vec<Vec<Vec3d>> {
        let Some(ent) = self.entities.get(&loop_id) else {
            return Vec::new();
        };
        let Some(largs) = ent.sub_args("EDGE_LOOP") else {
            return Vec::new();
        };
        let mut oe_ids = Vec::new();
        if let Some(lv) = largs.get(1) {
            lv.collect_refs(&mut oe_ids);
        }
        if !bound_orient {
            oe_ids.reverse();
        }
        let mut arcs = Vec::new();
        for oe_id in oe_ids {
            if let Some(oe) = self.entities.get(&oe_id)
                && let Some(oeargs) = oe.sub_args("ORIENTED_EDGE")
                && let Some(ec_id) = oeargs.get(3).and_then(StepVal::as_ref)
            {
                let raw_oe_same = oeargs.get(4).and_then(StepVal::as_bool).unwrap_or(true);
                let eff_same = if bound_orient { raw_oe_same } else { !raw_oe_same };
                if let Some((pts, true)) = self.sample_edge_curve(ec_id, eff_same) {
                    arcs.push(pts);
                }
            }
        }
        arcs
    }

    fn tessellate_face(
        &self,
        fid: usize,
        flip_shell_sense: bool,
        fallback_color: [f32; 3],
        entity_colors: &HashMap<usize, [f32; 3]>,
    ) -> Option<TessFace> {
        let fent = self.entities.get(&fid)?;
        let fargs = fent
            .sub_args("ADVANCED_FACE")
            .or_else(|| fent.sub_args("FACE_SURFACE"))?;
        if fargs.len() < 3 {
            return None;
        }
        let raw_name = fargs
            .first()
            .and_then(StepVal::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(String::from);
        let raw_same_sense = fargs.get(3).and_then(StepVal::as_bool).unwrap_or(true);
        let same_sense = if flip_shell_sense {
            !raw_same_sense
        } else {
            raw_same_sense
        };
        let surf_id = fargs[2].as_ref()?;
        let surf = self.entities.get(&surf_id)?;
        let color = entity_colors.get(&fid).copied().unwrap_or(fallback_color);

        let mut bound_ids = Vec::new();
        fargs[1].collect_refs(&mut bound_ids);

        // Parse bounds: (is_outer, loop_id, bound_orientation)
        let mut bounds: Vec<(bool, usize, bool)> = Vec::new();
        for bid in bound_ids {
            let Some(bent) = self.entities.get(&bid) else {
                continue;
            };
            if let Some(bargs) = bent.sub_args("FACE_OUTER_BOUND") {
                if let Some(lid) = bargs.get(1).and_then(StepVal::as_ref) {
                    let orient = bargs.get(2).and_then(StepVal::as_bool).unwrap_or(true);
                    bounds.push((true, lid, orient));
                }
            } else if let Some(bargs) = bent.sub_args("FACE_BOUND")
                && let Some(lid) = bargs.get(1).and_then(StepVal::as_ref)
            {
                let orient = bargs.get(2).and_then(StepVal::as_bool).unwrap_or(true);
                bounds.push((false, lid, orient));
            }
        }

        let scale = self.units.length_to_mm;
        let ang_scale = self.units.angle_to_rad;

        // 1. CYLINDRICAL_SURFACE
        if let Some(sargs) = surf.sub_args("CYLINDRICAL_SURFACE")
            && let (Some(ax_id), Some(raw_r)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
            )
            && let Some(&(c_orig, c_ax, c_x)) = self.axes.get(&ax_id)
        {
            let radius = raw_r * scale;
            let tris = self.tessellate_cylinder(
                c_orig,
                c_ax,
                c_x,
                radius,
                same_sense,
                &bounds,
            );
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Cylinder {
                    radius: radius as f32,
                    axis: c_ax.to_vec3().normalize(),
                },
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: Some(!same_sense),
                cyl_origin_local: Some(c_orig),
            });
        }

        // 2. CONICAL_SURFACE
        if let Some(sargs) = surf.sub_args("CONICAL_SURFACE")
            && let (Some(ax_id), Some(raw_r), Some(raw_semi)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
                sargs.get(3).and_then(StepVal::as_f64),
            )
            && let Some(&(c_orig, c_ax, c_x)) = self.axes.get(&ax_id)
        {
            let r_ref = raw_r * scale;
            let semi = raw_semi * ang_scale;
            let tris = self.tessellate_cone(
                c_orig,
                c_ax,
                c_x,
                r_ref,
                semi,
                same_sense,
                &bounds,
            );
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Cone,
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 3. SPHERICAL_SURFACE
        if let Some(sargs) = surf.sub_args("SPHERICAL_SURFACE")
            && let (Some(ax_id), Some(raw_r)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
            )
            && let Some(&(center, z_ax, x_ax)) = self.axes.get(&ax_id)
        {
            let radius = raw_r * scale;
            let tris = self.tessellate_sphere(center, z_ax, x_ax, radius, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Sphere {
                    radius: radius as f32,
                },
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 4. TOROIDAL_SURFACE
        if let Some(sargs) = surf.sub_args("TOROIDAL_SURFACE")
            && let (Some(ax_id), Some(raw_maj), Some(raw_min)) = (
                sargs.get(1).and_then(StepVal::as_ref),
                sargs.get(2).and_then(StepVal::as_f64),
                sargs.get(3).and_then(StepVal::as_f64),
            )
            && let Some(&(center, t_ax, t_x)) = self.axes.get(&ax_id)
        {
            let major_r = raw_maj * scale;
            let minor_r = raw_min * scale;
            let tris = self.tessellate_torus(
                center,
                t_ax,
                t_x,
                major_r,
                minor_r,
                same_sense,
                &bounds,
            );
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Torus {
                    major_radius: major_r as f32,
                    minor_radius: minor_r as f32,
                    axis: t_ax.to_vec3().normalize(),
                },
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 5. B_SPLINE_SURFACE / RATIONAL_B_SPLINE_SURFACE (Trimmed NURBS!)
        if let Some(nurbs_surf) = self.parse_nurbs_surface(surf) {
            let tris = self.tessellate_nurbs(&nurbs_surf, same_sense, &bounds);
            return Some(TessFace {
                raw_name,
                kind: SurfaceKind::Freeform,
                color,
                tris,
                exact_normals: true,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            });
        }

        // 6. PLANE (and generic planar fallback)
        let plane_frame = surf
            .sub_args("PLANE")
            .and_then(|pargs| pargs.get(1).and_then(StepVal::as_ref))
            .and_then(|aid| self.axes.get(&aid).copied());
        let tris = self.tessellate_plane(plane_frame, same_sense, &bounds);
        Some(TessFace {
            raw_name,
            kind: SurfaceKind::Plane,
            color,
            tris,
            exact_normals: false,
            cyl_inward_hint: None,
            cyl_origin_local: None,
        })
    }

    fn tessellate_plane(
        &self,
        plane_frame: Option<(Vec3d, Vec3d, Vec3d)>,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let mut tagged_loops: Vec<(bool, Vec<Vec3d>)> = Vec::new();
        for &(is_outer, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                tagged_loops.push((is_outer, pts));
            }
        }
        if tagged_loops.is_empty() {
            return Vec::new();
        }

        let (origin, n_exp, u_ax) = if let Some((o, z, x)) = plane_frame {
            let n = if same_sense { z } else { z.scale(-1.0) }.normalize();
            (o, n, x.normalize())
        } else {
            let pts0 = &tagged_loops[0].1;
            let n = pts0[1]
                .sub(pts0[0])
                .cross(pts0[2].sub(pts0[0]))
                .normalize();
            let (u, _) = ortho_basis_d(n);
            (pts0[0], n, u)
        };

        let u_orth = u_ax.sub(n_exp.scale(u_ax.dot(n_exp)));
        let u = if u_orth.len_sq() > 1e-12 {
            u_orth.normalize()
        } else {
            ortho_basis_d(n_exp).0
        };
        let v = n_exp.cross(u).normalize();

        let to_2d = |p: Vec3d| -> Vec2 {
            let d = p.sub(origin);
            Vec2::new(d.dot(u) as f32, d.dot(v) as f32)
        };

        // Choose outer loop: explicit FACE_OUTER_BOUND if present, else loop with largest |area|!
        let outer_idx = tagged_loops
            .iter()
            .position(|(is_outer, _)| *is_outer)
            .unwrap_or_else(|| {
                tagged_loops
                    .iter()
                    .enumerate()
                    .max_by(|(_, (_, a)), (_, (_, b))| {
                        let pa: Vec<Vec2> = a.iter().map(|&p| to_2d(p)).collect();
                        let pb: Vec<Vec2> = b.iter().map(|&p| to_2d(p)).collect();
                        signed_area_2d(&pa)
                            .abs()
                            .total_cmp(&signed_area_2d(&pb).abs())
                    })
                    .map(|(i, _)| i)
                    .unwrap_or(0)
            });

        let mut outer_pts = Vec::new();
        let mut holes_pts = Vec::new();
        for (i, (_, pts)) in tagged_loops.into_iter().enumerate() {
            if i == outer_idx {
                outer_pts = pts;
            } else {
                holes_pts.push(pts);
            }
        }

        let q2 = |q: Vec2| -> (i64, i64) {
            (
                (q.x as f64 * 100_000.0).round() as i64,
                (q.y as f64 * 100_000.0).round() as i64,
            )
        };
        let mut lookup: HashMap<(i64, i64), Vec3d> = HashMap::new();
        let outer_2d: Vec<Vec2> = outer_pts
            .iter()
            .map(|&p| {
                let q = to_2d(p);
                lookup.entry(q2(q)).or_insert(p);
                q
            })
            .collect();
        let holes_2d: Vec<Vec<Vec2>> = holes_pts
            .iter()
            .map(|h| {
                h.iter()
                    .map(|&p| {
                        let q = to_2d(p);
                        lookup.entry(q2(q)).or_insert(p);
                        q
                    })
                    .collect()
            })
            .collect();

        let tris_2d = triangulate_polygon_with_holes(&outer_2d, &holes_2d);
        let mut out = Vec::with_capacity(tris_2d.len());
        for [a, b, c] in tris_2d {
            let p0 = lookup
                .get(&q2(a))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(a.x as f64)).add(v.scale(a.y as f64)));
            let p1 = lookup
                .get(&q2(b))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(b.x as f64)).add(v.scale(b.y as f64)));
            let p2 = lookup
                .get(&q2(c))
                .copied()
                .unwrap_or_else(|| origin.add(u.scale(c.x as f64)).add(v.scale(c.y as f64)));
            if p1.sub(p0).cross(p2.sub(p0)).dot(n_exp) >= 0.0 {
                out.push(TessTri {
                    pts: [p0, p1, p2],
                    norms: [n_exp, n_exp, n_exp],
                });
            } else {
                out.push(TessTri {
                    pts: [p0, p2, p1],
                    norms: [n_exp, n_exp, n_exp],
                });
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_cylinder(
        &self,
        c_orig: Vec3d,
        c_ax: Vec3d,
        c_x: Vec3d,
        radius: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let c_y = c_ax.cross(c_x).normalize();
        let rad_n = |p: Vec3d| -> Vec3d {
            let d = p.sub(c_orig);
            let r = d.sub(c_ax.scale(d.dot(c_ax))).normalize();
            if same_sense { r } else { r.scale(-1.0) }
        };

        let mut loops: Vec<(bool, Vec<Vec3d>)> = Vec::new();
        for &(is_outer, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                loops.push((is_outer, pts));
            }
        }

        // Case A: Exact 2-ring full cylinder (no inner side cutouts)
        if loops.len() == 2 && loops[0].1.len() == loops[1].1.len() && is_planar_ring(&loops[0].1, c_orig, c_ax, radius) && is_planar_ring(&loops[1].1, c_orig, c_ax, radius) {
            let mut r0 = loops[0].1.clone();
            let mut r1 = loops[1].1.clone();
            align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
            return stitch_ring_strip(&r0, &r1, &rad_n);
        }

        // Case B: Single outer loop with 2 conic arcs (partial arc strip OR SolidWorks 1-seam 360° cylinder!)
        if bounds.len() == 1 {
            let (_, lid, orient) = bounds[0];
            let arcs = self.loop_conic_arcs(lid, orient);
            if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let b = &arcs[1];
                let a_closed = a.len() >= 4 && a[0].dist(*a.last().unwrap()) < 1e-4 * radius.max(1.0);
                let b_closed = b.len() >= 4 && b[0].dist(*b.last().unwrap()) < 1e-4 * radius.max(1.0);
                if a_closed && b_closed {
                    // SolidWorks/OCCT 1-seam full 360° cylinder!
                    let mut r0 = a[..a.len() - 1].to_vec();
                    let mut r1 = b[..b.len() - 1].to_vec();
                    align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
                    return stitch_ring_strip(&r0, &r1, &rad_n);
                } else {
                    let mut b_ord = b.clone();
                    let direct_d = a[0].sub(b_ord[0]).len_sq()
                        + a.last().unwrap().sub(*b_ord.last().unwrap()).len_sq();
                    let rev_d = a[0].sub(*b_ord.last().unwrap()).len_sq()
                        + a.last().unwrap().sub(b_ord[0]).len_sq();
                    if direct_d > rev_d {
                        b_ord.reverse();
                    }
                    return stitch_arc_strip(a, &b_ord, &rad_n);
                }
            }
        }

        // Case C: General unwrapped (theta, z) cylinder with inner cutout holes or oblique cuts!
        self.tessellate_cylinder_general(c_orig, c_ax, c_x, c_y, radius, same_sense, &loops, &rad_n)
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_cylinder_general(
        &self,
        c_orig: Vec3d,
        c_ax: Vec3d,
        c_x: Vec3d,
        c_y: Vec3d,
        radius: f64,
        _same_sense: bool,
        loops: &[(bool, Vec<Vec3d>)],
        rad_n: &dyn Fn(Vec3d) -> Vec3d,
    ) -> Vec<TessTri> {
        if loops.is_empty() {
            return Vec::new();
        }
        let segs = adaptive_circle_segments(radius as f32, TAU as f32, 0.05).max(16);
        let max_dtheta = (TAU / segs as f64) as f32 * 1.35;

        let raw_tz = |p: Vec3d| -> (f64, f64) {
            let d = p.sub(c_orig);
            let z = d.dot(c_ax);
            let th = d.dot(c_y).atan2(d.dot(c_x));
            (th, z)
        };
        let from_tz = |th: f64, z: f64| -> Vec3d {
            c_orig
                .add(c_ax.scale(z))
                .add(c_x.scale(radius * th.cos()))
                .add(c_y.scale(radius * th.sin()))
        };

        // Identify full-wrap rings vs bounded hole/patch loops
        let mut full_rings: Vec<&Vec<Vec3d>> = Vec::new();
        let mut patches: Vec<(bool, &Vec<Vec3d>)> = Vec::new();
        for (is_outer, lp) in loops {
            let wind = unwrap_loop_winding(lp, &raw_tz);
            if wind.abs() > PI {
                full_rings.push(lp);
            } else {
                patches.push((*is_outer, lp));
            }
        }

        let mut lookup: HashMap<(i64, i64), Vec3d> = HashMap::new();
        let q2 = |q: Vec2| -> (i64, i64) {
            (
                (q.x as f64 * 100_000.0).round() as i64,
                (q.y as f64 * 100_000.0).round() as i64,
            )
        };

        let (outer_uv, holes_uv) = if full_rings.len() >= 2 {
            // Two full-wrap rings (top & bottom) plus optional side cutouts!
            // Pick a seam angle maximally separated from inner cutout centroids
            let mut hole_angles: Vec<f64> = patches
                .iter()
                .map(|(_, lp)| {
                    let sum = lp.iter().fold(Vec3d::ZERO, |acc, &p| acc.add(p));
                    let c = sum.scale(1.0 / lp.len() as f64);
                    raw_tz(c).0
                })
                .collect();
            hole_angles.sort_by(|a, b| a.total_cmp(b));
            let seam_th = if hole_angles.is_empty() {
                raw_tz(full_rings[0][0]).0
            } else {
                let mut best_gap = -1.0;
                let mut best_mid = 0.0;
                for i in 0..hole_angles.len() {
                    let a = hole_angles[i];
                    let b = if i + 1 < hole_angles.len() {
                        hole_angles[i + 1]
                    } else {
                        hole_angles[0] + TAU
                    };
                    if b - a > best_gap {
                        best_gap = b - a;
                        best_mid = 0.5 * (a + b);
                    }
                }
                best_mid
            };

            let ring_z = |r: &[Vec3d]| -> f64 {
                r.iter().map(|&p| raw_tz(p).1).sum::<f64>() / r.len().max(1) as f64
            };
            let (bot_ring, top_ring) = if ring_z(full_rings[0]) <= ring_z(full_rings[1]) {
                (full_rings[0], full_rings[1])
            } else {
                (full_rings[1], full_rings[0])
            };

            let sample_ring_sorted = |ring: &[Vec3d]| -> Vec<(f64, f64, Vec3d)> {
                let mut pts: Vec<(f64, f64, Vec3d)> = ring
                    .iter()
                    .map(|&p| {
                        let (mut th, z) = raw_tz(p);
                        while th < seam_th {
                            th += TAU;
                        }
                        while th >= seam_th + TAU {
                            th -= TAU;
                        }
                        (th, z, p)
                    })
                    .collect();
                pts.sort_by(|a, b| a.0.total_cmp(&b.0));
                if let Some(&(first_th, first_z, first_p)) = pts.first() {
                    pts.push((first_th + TAU, first_z, first_p));
                }
                pts
            };

            let bot_s = sample_ring_sorted(bot_ring);
            let top_s = sample_ring_sorted(top_ring);
            let mut outer = Vec::with_capacity(bot_s.len() + top_s.len());
            for &(th, z, p) in &bot_s {
                let v = Vec2::new(th as f32, z as f32);
                lookup.entry(q2(v)).or_insert(p);
                outer.push(v);
            }
            for &(th, z, p) in top_s.iter().rev() {
                let v = Vec2::new(th as f32, z as f32);
                lookup.entry(q2(v)).or_insert(p);
                outer.push(v);
            }

            let mut holes = Vec::with_capacity(patches.len());
            for (_, lp) in &patches {
                let mut h_uv = unwrap_continuous_loop(lp, &raw_tz);
                let mean_th: f64 =
                    h_uv.iter().map(|&(th, _, _)| th).sum::<f64>() / h_uv.len().max(1) as f64;
                let mut shift = 0.0;
                while mean_th + shift < seam_th {
                    shift += TAU;
                }
                while mean_th + shift >= seam_th + TAU {
                    shift -= TAU;
                }
                let mut poly = Vec::with_capacity(h_uv.len());
                for (th, z, p) in h_uv.drain(..) {
                    let v = Vec2::new((th + shift) as f32, z as f32);
                    lookup.entry(q2(v)).or_insert(p);
                    poly.push(v);
                }
                holes.push(poly);
            }
            (outer, holes)
        } else if !patches.is_empty() {
            // Bounded cylinder patch + optional inner holes
            let outer_idx = patches
                .iter()
                .position(|(is_outer, _)| *is_outer)
                .unwrap_or(0);
            let raw_outer = unwrap_continuous_loop(patches[outer_idx].1, &raw_tz);
            let outer_mid_th = raw_outer.iter().map(|&(th, _, _)| th).sum::<f64>()
                / raw_outer.len().max(1) as f64;
            let mut outer = Vec::with_capacity(raw_outer.len());
            for (th, z, p) in raw_outer {
                let v = Vec2::new(th as f32, z as f32);
                lookup.entry(q2(v)).or_insert(p);
                outer.push(v);
            }
            let mut holes = Vec::new();
            for (i, (_, lp)) in patches.iter().enumerate() {
                if i == outer_idx {
                    continue;
                }
                let raw_h = unwrap_continuous_loop(lp, &raw_tz);
                let mean_th =
                    raw_h.iter().map(|&(th, _, _)| th).sum::<f64>() / raw_h.len().max(1) as f64;
                let mut shift = 0.0;
                while mean_th + shift < outer_mid_th - PI {
                    shift += TAU;
                }
                while mean_th + shift > outer_mid_th + PI {
                    shift -= TAU;
                }
                let mut poly = Vec::with_capacity(raw_h.len());
                for (th, z, p) in raw_h {
                    let v = Vec2::new((th + shift) as f32, z as f32);
                    lookup.entry(q2(v)).or_insert(p);
                    poly.push(v);
                }
                holes.push(poly);
            }
            (outer, holes)
        } else {
            return Vec::new();
        };

        let mut bnd_edges = HashSet::new();
        collect_boundary_edge_keys(&outer_uv, &mut bnd_edges);
        for h in &holes_uv {
            collect_boundary_edge_keys(h, &mut bnd_edges);
        }

        let base_tris = triangulate_polygon_with_holes(&outer_uv, &holes_uv);
        let refined = refine_uv_tris_interior(base_tris, &bnd_edges, max_dtheta, f32::INFINITY, 5);

        let mut out = Vec::with_capacity(refined.len());
        for [a, b, c] in refined {
            let p0 = lookup
                .get(&q2(a))
                .copied()
                .unwrap_or_else(|| from_tz(a.x as f64, a.y as f64));
            let p1 = lookup
                .get(&q2(b))
                .copied()
                .unwrap_or_else(|| from_tz(b.x as f64, b.y as f64));
            let p2 = lookup
                .get(&q2(c))
                .copied()
                .unwrap_or_else(|| from_tz(c.x as f64, c.y as f64));
            let (n0, n1, n2) = (rad_n(p0), rad_n(p1), rad_n(p2));
            let exp_n = n0.add(n1).add(n2);
            if p1.sub(p0).cross(p2.sub(p0)).dot(exp_n) >= 0.0 {
                out.push(TessTri {
                    pts: [p0, p1, p2],
                    norms: [n0, n1, n2],
                });
            } else {
                out.push(TessTri {
                    pts: [p0, p2, p1],
                    norms: [n0, n2, n1],
                });
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_cone(
        &self,
        c_orig: Vec3d,
        c_ax: Vec3d,
        c_x: Vec3d,
        r_ref: f64,
        semi: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let c_y = c_ax.cross(c_x).normalize();
        let cone_n = |p: Vec3d| -> Vec3d {
            let d = p.sub(c_orig);
            let r_vec = d.sub(c_ax.scale(d.dot(c_ax)));
            let r_dir = if r_vec.len_sq() > 1e-12 {
                r_vec.normalize()
            } else {
                c_x
            };
            let raw = r_dir.scale(semi.cos()).sub(c_ax.scale(semi.sin())).normalize();
            if same_sense { raw } else { raw.scale(-1.0) }
        };
        let tan_semi = semi.tan();
        let apex_analytic = if tan_semi.abs() > 1e-7 {
            c_orig.sub(c_ax.scale(r_ref / tan_semi))
        } else {
            c_orig
        };

        let mut loops = Vec::new();
        let mut pole_pt: Option<Vec3d> = None;
        for &(_, lid, orient) in bounds {
            let (pts, vpt) = self.resolve_loop(lid, orient);
            if let Some(vp) = vpt {
                pole_pt = Some(vp);
            }
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }
        let apex = pole_pt.unwrap_or(apex_analytic);

        // 1. Two-ring frustum
        if loops.len() == 2 && loops[0].len() == loops[1].len() {
            let mut r0 = loops[0].clone();
            let mut r1 = loops[1].clone();
            align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
            return stitch_ring_strip(&r0, &r1, &cone_n);
        }

        // 2. Single ring pointed cone (1 circular edge loop + optional VERTEX_LOOP apex)
        if loops.len() == 1 {
            let (_, lid, orient) = bounds
                .iter()
                .copied()
                .find(|&(_, lid, _)| {
                    self.entities
                        .get(&lid)
                        .is_some_and(|e| e.has_sub("EDGE_LOOP") || e.has_sub("POLY_LOOP"))
                })
                .unwrap_or(bounds[0]);

            let arcs = self.loop_conic_arcs(lid, orient);
            if arcs.len() == 2 && arcs[0].len() == arcs[1].len() && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let b = &arcs[1];
                let a_closed = a.len() >= 4 && a[0].dist(*a.last().unwrap()) < 1e-4;
                let b_closed = b.len() >= 4 && b[0].dist(*b.last().unwrap()) < 1e-4;
                if a_closed && b_closed {
                    let mut r0 = a[..a.len() - 1].to_vec();
                    let mut r1 = b[..b.len() - 1].to_vec();
                    align_rings_d(&mut r0, &mut r1, c_orig, c_ax);
                    return stitch_ring_strip(&r0, &r1, &cone_n);
                } else {
                    let mut b_ord = b.clone();
                    let direct_d = a[0].sub(b_ord[0]).len_sq()
                        + a.last().unwrap().sub(*b_ord.last().unwrap()).len_sq();
                    let rev_d = a[0].sub(*b_ord.last().unwrap()).len_sq()
                        + a.last().unwrap().sub(b_ord[0]).len_sq();
                    if direct_d > rev_d {
                        b_ord.reverse();
                    }
                    return stitch_arc_strip(a, &b_ord, &cone_n);
                }
            }

            // Full pointed cone OR partial pointed cone
            if arcs.len() == 1 && arcs[0].len() >= 2 {
                let a = &arcs[0];
                let n = a.len() - 1;
                let mut tris = Vec::with_capacity(n);
                for i in 0..n {
                    let a0 = a[i];
                    let a1 = a[i + 1];
                    let (n0, n1) = (cone_n(a0), cone_n(a1));
                    let n_apex = n0.add(n1).normalize();
                    let exp_n = n0.add(n1);
                    if a1.sub(a0).cross(apex.sub(a0)).dot(exp_n) >= 0.0 {
                        tris.push(TessTri {
                            pts: [a0, a1, apex],
                            norms: [n0, n1, n_apex],
                        });
                    } else {
                        tris.push(TessTri {
                            pts: [a0, apex, a1],
                            norms: [n0, n_apex, n1],
                        });
                    }
                }
                return tris;
            }

            // Fallback full ring fan to apex
            let ring = &loops[0];
            let n = ring.len();
            let mut tris = Vec::with_capacity(n);
            for i in 0..n {
                let a0 = ring[i];
                let a1 = ring[(i + 1) % n];
                let (n0, n1) = (cone_n(a0), cone_n(a1));
                let n_apex = n0.add(n1).normalize();
                if a1.sub(a0).cross(apex.sub(a0)).dot(n0.add(n1)) >= 0.0 {
                    tris.push(TessTri {
                        pts: [a0, a1, apex],
                        norms: [n0, n1, n_apex],
                    });
                } else {
                    tris.push(TessTri {
                        pts: [a0, apex, a1],
                        norms: [n0, n_apex, n1],
                    });
                }
            }
            return tris;
        }

        // General trimmed cone fallback: unwrap (theta, s) for cones with side holes or oblique cuts
        if !loops.is_empty() {
            let raw_ts = |p: Vec3d| -> (f64, f64) {
                let d = p.sub(c_orig);
                let s = d.dot(c_ax);
                let th = d.dot(c_y).atan2(d.dot(c_x));
                (th, s)
            };
            let from_ts = |th: f64, s: f64| -> Vec3d {
                let r = (r_ref + s * tan_semi).max(0.0);
                c_orig
                    .add(c_ax.scale(s))
                    .add(c_x.scale(r * th.cos()))
                    .add(c_y.scale(r * th.sin()))
            };
            let unwrapped = unwrap_continuous_loop(&loops[0], &raw_ts);
            let outer_uv: Vec<Vec2> = unwrapped
                .iter()
                .map(|&(th, s, _)| Vec2::new(th as f32, s as f32))
                .collect();
            if signed_area_2d(&outer_uv).abs() > 1e-4 {
                let mut lookup = HashMap::new();
                for &(th, s, p) in &unwrapped {
                    lookup
                        .entry(quantize_uv(Vec2::new(th as f32, s as f32)))
                        .or_insert(p);
                }
                let mut bnd = HashSet::new();
                collect_boundary_edge_keys(&outer_uv, &mut bnd);
                let base_tris = triangulate_polygon_with_holes(&outer_uv, &[]);
                let max_dth = (TAU / 24.0) as f32;
                let refined = refine_uv_tris_interior(base_tris, &bnd, max_dth, f32::INFINITY, 4);
                let mut out = Vec::with_capacity(refined.len());
                for [a, b, c] in refined {
                    let p0 = lookup
                        .get(&quantize_uv(a))
                        .copied()
                        .unwrap_or_else(|| from_ts(a.x as f64, a.y as f64));
                    let p1 = lookup
                        .get(&quantize_uv(b))
                        .copied()
                        .unwrap_or_else(|| from_ts(b.x as f64, b.y as f64));
                    let p2 = lookup
                        .get(&quantize_uv(c))
                        .copied()
                        .unwrap_or_else(|| from_ts(c.x as f64, c.y as f64));
                    let (n0, n1, n2) = (cone_n(p0), cone_n(p1), cone_n(p2));
                    let exp = n0.add(n1).add(n2);
                    if p1.sub(p0).cross(p2.sub(p0)).dot(exp) >= 0.0 {
                        out.push(TessTri {
                            pts: [p0, p1, p2],
                            norms: [n0, n1, n2],
                        });
                    } else {
                        out.push(TessTri {
                            pts: [p0, p2, p1],
                            norms: [n0, n2, n1],
                        });
                    }
                }
                return out;
            }
        }
        Vec::new()
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_sphere(
        &self,
        center: Vec3d,
        z_ax: Vec3d,
        x_ax: Vec3d,
        radius: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let y_ax = z_ax.cross(x_ax).normalize();
        let sph_n = |p: Vec3d| -> Vec3d {
            let r = p.sub(center).normalize();
            if same_sense { r } else { r.scale(-1.0) }
        };

        let mut loops = Vec::new();
        for &(_, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }

        // Case A: 1 closed circle loop (hemisphere or spherical cap — preserves exact AP214 sphere watertightness!)
        if loops.len() == 1 {
            let eq = &loops[0];
            let n_lon = eq.len();
            let mean = eq.iter().fold(Vec3d::ZERO, |a, &p| a.add(p)).scale(1.0 / n_lon as f64);
            let mut sum_cross = Vec3d::ZERO;
            for i in 0..n_lon {
                let a = eq[i].sub(mean);
                let b = eq[(i + 1) % n_lon].sub(mean);
                sum_cross = sum_cross.add(a.cross(b));
            }
            let ring_is_degenerate_seam = sum_cross.len() < 1e-3 * radius * radius;

            if !ring_is_degenerate_seam {
                let pole_dir = sum_cross.normalize();
                // Compute latitude of the ring relative to pole_dir
                let z_ring = mean.sub(center).dot(pole_dir).clamp(-radius, radius);
                let phi_start = (z_ring / radius).asin();
                let pole = center.add(pole_dir.scale(radius));
                let n_lat = (n_lon / 4).clamp(4, 24);
                let mut rings: Vec<Vec<Vec3d>> = Vec::with_capacity(n_lat);
                rings.push(eq.clone());
                for lat in 1..n_lat {
                    let phi = phi_start + (FRAC_PI_2 - phi_start) * (lat as f64 / n_lat as f64);
                    let (sp, cp) = phi.sin_cos();
                    let r = rings[0]
                        .iter()
                        .map(|&ep| {
                            let d = ep.sub(center);
                            let rd = d.sub(pole_dir.scale(d.dot(pole_dir))).normalize();
                            center
                                .add(rd.scale(radius * cp))
                                .add(pole_dir.scale(radius * sp))
                        })
                        .collect();
                    rings.push(r);
                }
                let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
                for lat in 0..(n_lat - 1) {
                    for i in 0..n_lon {
                        let j = (i + 1) % n_lon;
                        let (p00, p01, p11, p10) = (
                            rings[lat][i],
                            rings[lat][j],
                            rings[lat + 1][j],
                            rings[lat + 1][i],
                        );
                        let (n00, n01, n11, n10) =
                            (sph_n(p00), sph_n(p01), sph_n(p11), sph_n(p10));
                        let exp = n00.add(n11);
                        if p01.sub(p00).cross(p11.sub(p00)).dot(exp) >= 0.0 {
                            tris.push(TessTri {
                                pts: [p00, p01, p11],
                                norms: [n00, n01, n11],
                            });
                            tris.push(TessTri {
                                pts: [p00, p11, p10],
                                norms: [n00, n11, n10],
                            });
                        } else {
                            tris.push(TessTri {
                                pts: [p00, p11, p01],
                                norms: [n00, n11, n01],
                            });
                            tris.push(TessTri {
                                pts: [p00, p10, p11],
                                norms: [n00, n10, n11],
                            });
                        }
                    }
                }
                let top_r = rings.last().unwrap();
                let npole = sph_n(pole);
                for i in 0..n_lon {
                    let j = (i + 1) % n_lon;
                    let (p0, p1) = (top_r[i], top_r[j]);
                    let (n0, n1) = (sph_n(p0), sph_n(p1));
                    if p1.sub(p0).cross(pole.sub(p0)).dot(npole) >= 0.0 {
                        tris.push(TessTri {
                            pts: [p0, p1, pole],
                            norms: [n0, n1, npole],
                        });
                    } else {
                        tris.push(TessTri {
                            pts: [p0, pole, p1],
                            norms: [n0, npole, n1],
                        });
                    }
                }
                return tris;
            }
        }

        // Case B: Two latitude circle rings (spherical zone / band)
        if loops.len() == 2 && loops[0].len() == loops[1].len() {
            let mut r0 = loops[0].clone();
            let mut r1 = loops[1].clone();
            align_rings_d(&mut r0, &mut r1, center, z_ax);
            let n_lon = r0.len();
            let n_lat = (n_lon / 4).clamp(4, 16);
            let mut rings: Vec<Vec<Vec3d>> = Vec::with_capacity(n_lat + 1);
            for k in 0..=n_lat {
                let t = k as f64 / n_lat as f64;
                if k == 0 {
                    rings.push(r0.clone());
                } else if k == n_lat {
                    rings.push(r1.clone());
                } else {
                    let ring = (0..n_lon)
                        .map(|i| {
                            let d = r0[i].sub(center).lerp(r1[i].sub(center), t).normalize();
                            center.add(d.scale(radius))
                        })
                        .collect();
                    rings.push(ring);
                }
            }
            let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
            for lat in 0..n_lat {
                tris.extend(stitch_ring_strip(&rings[lat], &rings[lat + 1], &sph_n));
            }
            return tris;
        }

        // Case C: Full 360°×180° UV sphere (unbounded or meridian-seam SolidWorks/OCCT full sphere)
        let n_lon = adaptive_circle_segments(radius as f32, TAU as f32, 0.05).clamp(16, 48);
        let n_lat = (n_lon / 2).clamp(8, 24);
        let south = center.sub(z_ax.scale(radius));
        let north = center.add(z_ax.scale(radius));
        let mut rings: Vec<Vec<Vec3d>> = Vec::with_capacity(n_lat - 1);
        for lat in 1..n_lat {
            let phi = -FRAC_PI_2 + PI * (lat as f64 / n_lat as f64);
            let (sp, cp) = phi.sin_cos();
            let mut ring = Vec::with_capacity(n_lon);
            for lon in 0..n_lon {
                let th = TAU * (lon as f64 / n_lon as f64);
                let rd = x_ax.scale(th.cos()).add(y_ax.scale(th.sin()));
                ring.push(center.add(rd.scale(radius * cp)).add(z_ax.scale(radius * sp)));
            }
            rings.push(ring);
        }

        let mut tris = Vec::with_capacity(n_lon * n_lat * 2);
        // South cap
        let ns = sph_n(south);
        for i in 0..n_lon {
            let j = (i + 1) % n_lon;
            let (p0, p1) = (rings[0][i], rings[0][j]);
            let (n0, n1) = (sph_n(p0), sph_n(p1));
            if p1.sub(p0).cross(south.sub(p0)).dot(ns) >= 0.0 {
                tris.push(TessTri {
                    pts: [p0, p1, south],
                    norms: [n0, n1, ns],
                });
            } else {
                tris.push(TessTri {
                    pts: [p0, south, p1],
                    norms: [n0, ns, n1],
                });
            }
        }
        // Middle latitude bands
        for lat in 0..(rings.len() - 1) {
            tris.extend(stitch_ring_strip(&rings[lat], &rings[lat + 1], &sph_n));
        }
        // North cap
        let top = rings.last().unwrap();
        let nn = sph_n(north);
        for i in 0..n_lon {
            let j = (i + 1) % n_lon;
            let (p0, p1) = (top[i], top[j]);
            let (n0, n1) = (sph_n(p0), sph_n(p1));
            if p1.sub(p0).cross(north.sub(p0)).dot(nn) >= 0.0 {
                tris.push(TessTri {
                    pts: [p0, p1, north],
                    norms: [n0, n1, nn],
                });
            } else {
                tris.push(TessTri {
                    pts: [p0, north, p1],
                    norms: [n0, nn, n1],
                });
            }
        }
        tris
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_torus(
        &self,
        center: Vec3d,
        t_ax: Vec3d,
        t_x: Vec3d,
        major_r: f64,
        minor_r: f64,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let t_y = t_ax.cross(t_x).normalize();
        let tor_n = |rd: Vec3d, v_ang: f64| -> Vec3d {
            let n = rd.scale(v_ang.cos()).add(t_ax.scale(v_ang.sin())).normalize();
            if same_sense { n } else { n.scale(-1.0) }
        };

        let mut loops = Vec::new();
        for &(_, lid, orient) in bounds {
            let (pts, _) = self.resolve_loop(lid, orient);
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }

        // Case A: Two full circular rings (upper/lower half-torus OR toroidal fillet band v0..v1!)
        if loops.len() == 2 && loops[0].len() == loops[1].len() {
            let mut r0 = loops[0].clone();
            let mut r1 = loops[1].clone();
            let minor_angle = |p: Vec3d| -> f64 {
                let d = p.sub(center);
                let z = d.dot(t_ax);
                let rho = d.sub(t_ax.scale(z)).len();
                z.atan2(rho - major_r)
            };
            let v0 = minor_angle(r0[0]);
            let v1 = minor_angle(r1[0]);

            // Special exact path for our half-torus (outer equator v≈0 and inner equator v≈±π)
            let is_half_torus = (v0.abs() < 0.05 && (v1.abs() - PI).abs() < 0.05)
                || (v1.abs() < 0.05 && (v0.abs() - PI).abs() < 0.05);

            if is_half_torus {
                let rad0 = r0[0].sub(center).len();
                let (mut outer_r, mut inner_r) = if rad0 > major_r {
                    (r0, r1)
                } else {
                    (r1, r0)
                };
                let w = outer_r[0]
                    .sub(center)
                    .cross(outer_r[1].sub(center))
                    .dot(t_ax);
                let sign = if w >= 0.0 { 1.0f64 } else { -1.0f64 };
                align_rings_d(&mut outer_r, &mut inner_r, center, t_ax);
                let n_maj = outer_r.len();
                let n_min = (n_maj / 2).clamp(8, 32);
                let mut rows: Vec<Vec<(Vec3d, Vec3d)>> = Vec::with_capacity(n_min + 1);
                for k in 0..=n_min {
                    let phi = sign * PI * (k as f64 / n_min as f64);
                    let (sp, cp) = phi.sin_cos();
                    let mut row = Vec::with_capacity(n_maj);
                    for i in 0..n_maj {
                        let d = outer_r[i].sub(center);
                        let rd = d.sub(t_ax.scale(d.dot(t_ax))).normalize();
                        let nrm = tor_n(rd, phi);
                        let pos = if k == 0 {
                            outer_r[i]
                        } else if k == n_min {
                            inner_r[i]
                        } else {
                            center
                                .add(rd.scale(major_r + minor_r * cp))
                                .add(t_ax.scale(minor_r * sp))
                        };
                        row.push((pos, nrm));
                    }
                    rows.push(row);
                }
                return stitch_torus_rows(&rows, true);
            } else {
                // General 2-ring toroidal fillet band between arbitrary minor angles v0 and v1!
                align_rings_d(&mut r0, &mut r1, center, t_ax);
                let mut dv = v1 - v0;
                while dv > PI {
                    dv -= TAU;
                }
                while dv < -PI {
                    dv += TAU;
                }
                let n_maj = r0.len();
                let n_min = adaptive_circle_segments(minor_r as f32, dv.abs() as f32, 0.05)
                    .clamp(4, 24);
                let mut rows: Vec<Vec<(Vec3d, Vec3d)>> = Vec::with_capacity(n_min + 1);
                for k in 0..=n_min {
                    let phi = v0 + dv * (k as f64 / n_min as f64);
                    let (sp, cp) = phi.sin_cos();
                    let mut row = Vec::with_capacity(n_maj);
                    for i in 0..n_maj {
                        let d = r0[i].sub(center);
                        let rd = d.sub(t_ax.scale(d.dot(t_ax))).normalize();
                        let nrm = tor_n(rd, phi);
                        let pos = if k == 0 {
                            r0[i]
                        } else if k == n_min {
                            r1[i]
                        } else {
                            center
                                .add(rd.scale(major_r + minor_r * cp))
                                .add(t_ax.scale(minor_r * sp))
                        };
                        row.push((pos, nrm));
                    }
                    rows.push(row);
                }
                return stitch_torus_rows(&rows, true);
            }
        }

        // Case B: Bounded toroidal fillet patch (1 outer loop, e.g. 90° corner fillet / elbow)
        if !loops.is_empty() {
            let raw_uv = |p: Vec3d| -> (f64, f64) {
                let d = p.sub(center);
                let z = d.dot(t_ax);
                let u = d.dot(t_y).atan2(d.dot(t_x));
                let rho = d.sub(t_ax.scale(z)).len();
                let v = z.atan2(rho - major_r);
                (u, v)
            };
            let from_uv = |u: f64, v: f64| -> (Vec3d, Vec3d) {
                let rd = t_x.scale(u.cos()).add(t_y.scale(u.sin()));
                let pos = center
                    .add(rd.scale(major_r + minor_r * v.cos()))
                    .add(t_ax.scale(minor_r * v.sin()));
                (pos, tor_n(rd, v))
            };
            let unwrapped = unwrap_continuous_torus_loop(&loops[0], &raw_uv);
            let outer_uv: Vec<Vec2> = unwrapped
                .iter()
                .map(|&(u, v, _)| Vec2::new(u as f32, v as f32))
                .collect();
            let area = signed_area_2d(&outer_uv).abs();
            if area > 1e-4 {
                let mut lookup = HashMap::new();
                let q2 = |q: Vec2| -> (i64, i64) {
                    (
                        (q.x as f64 * 100_000.0).round() as i64,
                        (q.y as f64 * 100_000.0).round() as i64,
                    )
                };
                for &(u, v, p) in &unwrapped {
                    lookup.entry(q2(Vec2::new(u as f32, v as f32))).or_insert(p);
                }
                let mut bnd = HashSet::new();
                collect_boundary_edge_keys(&outer_uv, &mut bnd);
                let base_tris = triangulate_polygon_with_holes(&outer_uv, &[]);
                let max_du = (TAU / adaptive_circle_segments((major_r + minor_r) as f32, TAU as f32, 0.05).max(16) as f64) as f32 * 1.4;
                let max_dv = (TAU / adaptive_circle_segments(minor_r as f32, TAU as f32, 0.05).max(12) as f64) as f32 * 1.4;
                let refined = refine_uv_tris_interior(base_tris, &bnd, max_du, max_dv, 4);
                let mut out = Vec::with_capacity(refined.len());
                for [a, b, c] in refined {
                    let (pa_eval, n0) = from_uv(a.x as f64, a.y as f64);
                    let (pb_eval, n1) = from_uv(b.x as f64, b.y as f64);
                    let (pc_eval, n2) = from_uv(c.x as f64, c.y as f64);
                    let p0 = lookup.get(&q2(a)).copied().unwrap_or(pa_eval);
                    let p1 = lookup.get(&q2(b)).copied().unwrap_or(pb_eval);
                    let p2 = lookup.get(&q2(c)).copied().unwrap_or(pc_eval);
                    let exp = n0.add(n1).add(n2);
                    if p1.sub(p0).cross(p2.sub(p0)).dot(exp) >= 0.0 {
                        out.push(TessTri {
                            pts: [p0, p1, p2],
                            norms: [n0, n1, n2],
                        });
                    } else {
                        out.push(TessTri {
                            pts: [p0, p2, p1],
                            norms: [n0, n2, n1],
                        });
                    }
                }
                return out;
            }
        }

        // Case C: Full 360°×360° torus (unbounded or seam-only loop)
        let n_maj = adaptive_circle_segments((major_r + minor_r) as f32, TAU as f32, 0.05).clamp(20, 48);
        let n_min = adaptive_circle_segments(minor_r as f32, TAU as f32, 0.05).clamp(12, 32);
        let mut rows: Vec<Vec<(Vec3d, Vec3d)>> = Vec::with_capacity(n_min + 1);
        for k in 0..=n_min {
            let phi = TAU * (k as f64 / n_min as f64);
            let (sp, cp) = phi.sin_cos();
            let mut row = Vec::with_capacity(n_maj);
            for i in 0..n_maj {
                let u = TAU * (i as f64 / n_maj as f64);
                let rd = t_x.scale(u.cos()).add(t_y.scale(u.sin()));
                let pos = center
                    .add(rd.scale(major_r + minor_r * cp))
                    .add(t_ax.scale(minor_r * sp));
                row.push((pos, tor_n(rd, phi)));
            }
            rows.push(row);
        }
        stitch_torus_rows(&rows, true)
    }

    fn tessellate_nurbs(
        &self,
        surf: &NurbsSurface,
        same_sense: bool,
        bounds: &[(bool, usize, bool)],
    ) -> Vec<TessTri> {
        let (u0, u1) = surf.domain_u();
        let (v0, v1) = surf.domain_v();
        let du = (u1 - u0).max(1e-9);
        let dv = (v1 - v0).max(1e-9);

        let project_loop = |pts_3d: &[Vec3d], is_outer: bool| -> Option<TrimLoop2D> {
            if pts_3d.len() < 3 {
                return None;
            }
            let mut uv_pts: Vec<[f64; 2]> = Vec::with_capacity(pts_3d.len());
            let mut seed: Option<[f64; 2]> = None;
            for &p in pts_3d {
                let (uv, _, _) = surf.closest_point(p.to_array(), seed);
                seed = Some(uv);
                let keep = uv_pts.last().is_none_or(|prev| {
                    ((uv[0] - prev[0]) / du).hypot((uv[1] - prev[1]) / dv) > 1e-4
                });
                if keep {
                    uv_pts.push(uv);
                }
            }
            if uv_pts.len() >= 2 {
                let f = uv_pts[0];
                let l = *uv_pts.last().unwrap();
                if ((f[0] - l[0]) / du).hypot((f[1] - l[1]) / dv) <= 1e-4 {
                    uv_pts.pop();
                }
            }
            if uv_pts.len() < 3 {
                return None;
            }
            // Verify non-degenerate UV polygon area
            let poly2: Vec<Vec2> = uv_pts
                .iter()
                .map(|&[u, v]| Vec2::new(((u - u0) / du) as f32, ((v - v0) / dv) as f32))
                .collect();
            if signed_area_2d(&poly2).abs() < 1e-5 {
                return None;
            }
            Some(TrimLoop2D::polygon(uv_pts, is_outer))
        };

        let mut outer_loop: Option<TrimLoop2D> = None;
        let mut inner_loops: Vec<TrimLoop2D> = Vec::new();
        for &(is_outer, lid, orient) in bounds {
            let (pts_3d, _) = self.resolve_loop(lid, orient);
            if is_outer && outer_loop.is_none() {
                if let Some(lp) = project_loop(&pts_3d, true) {
                    outer_loop = Some(lp);
                }
            } else if let Some(lp) = project_loop(&pts_3d, false) {
                inner_loops.push(lp);
            }
        }

        let outer = outer_loop.unwrap_or_else(|| TrimLoop2D::rect(u0, u1, v0, v1, true));
        let face = TrimmedNurbsFace {
            face_path: String::new(),
            surface: surf.clone(),
            outer_loop: outer,
            inner_loops,
            color_rgb: [0.7, 0.7, 0.7],
            is_inward: !same_sense,
        };
        let (verts, norms, tris) = face.tessellate(0.08);
        let mut out = Vec::with_capacity(tris.len());
        for [a, b, c] in tris {
            let p0 = Vec3d::from_vec3(verts[a as usize]);
            let p1 = Vec3d::from_vec3(verts[b as usize]);
            let p2 = Vec3d::from_vec3(verts[c as usize]);
            let n0 = Vec3d::from_vec3(norms[a as usize]).normalize();
            let n1 = Vec3d::from_vec3(norms[b as usize]).normalize();
            let n2 = Vec3d::from_vec3(norms[c as usize]).normalize();
            out.push(TessTri {
                pts: [p0, p1, p2],
                norms: [n0, n1, n2],
            });
        }
        out
    }
}

// ============================================================================
// Geometry Stitching & Parametric Refinement Helpers
// ============================================================================

fn parse_usize_val_list(val: &StepVal) -> Option<Vec<usize>> {
    let list = val.as_list()?;
    list.iter().map(StepVal::as_usize).collect()
}

fn parse_f64_val_list(val: &StepVal) -> Option<Vec<f64>> {
    let list = val.as_list()?;
    list.iter().map(StepVal::as_f64).collect()
}

fn parse_cp_grid_val(
    val: &StepVal,
    raw_points: &HashMap<usize, Vec3d>,
    scale: f64,
) -> Option<(usize, usize, Vec<[f64; 3]>)> {
    let rows = val.as_list()?;
    if rows.is_empty() {
        return None;
    }
    let nu = rows.len();
    let mut nv = 0usize;
    let mut cps = Vec::new();
    for row in rows {
        let items = row.as_list()?;
        if nv == 0 {
            nv = items.len();
        } else if items.len() != nv {
            return None;
        }
        for it in items {
            let pid = it.as_ref()?;
            let pt = raw_points.get(&pid)?.scale(scale);
            cps.push(pt.to_array());
        }
    }
    if nu == 0 || nv == 0 {
        None
    } else {
        Some((nu, nv, cps))
    }
}

fn parse_weight_grid_val(val: &StepVal, nu: usize, nv: usize) -> Option<Vec<f64>> {
    let rows = val.as_list()?;
    if rows.len() != nu {
        return None;
    }
    let mut out = Vec::with_capacity(nu * nv);
    for row in rows {
        let vals = parse_f64_val_list(row)?;
        if vals.len() != nv {
            return None;
        }
        out.extend(vals);
    }
    Some(out)
}

fn bezier_knots(degree: usize) -> Vec<f64> {
    let mut k = vec![0.0; degree + 1];
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    k
}

fn clamped_uniform_knots(n_ctrl: usize, degree: usize) -> Vec<f64> {
    let m = n_ctrl + degree + 1;
    let mut k = vec![0.0; m];
    let interior = n_ctrl.saturating_sub(degree + 1);
    let denom = (interior + 1) as f64;
    for i in 0..interior {
        k[degree + 1 + i] = (i + 1) as f64 / denom;
    }
    for slot in k.iter_mut().skip(n_ctrl) {
        *slot = 1.0;
    }
    k
}

fn closest_param_on_curve(curve: &NurbsCurve, target: Vec3d) -> f64 {
    let (u0, u1) = curve.domain();
    let samples = 40usize;
    let mut best_u = u0;
    let mut best_d2 = f64::INFINITY;
    for i in 0..=samples {
        let u = u0 + (u1 - u0) * (i as f64 / samples as f64);
        let p = Vec3d::from_array(curve.eval(u));
        let d2 = p.sub(target).len_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_u = u;
        }
    }
    // Local golden-section refinement around best_u
    let span = (u1 - u0) / samples as f64;
    let mut lo = (best_u - span).max(u0);
    let mut hi = (best_u + span).min(u1);
    for _ in 0..16 {
        let m1 = lo + (hi - lo) * 0.381_966;
        let m2 = lo + (hi - lo) * 0.618_034;
        let d1 = Vec3d::from_array(curve.eval(m1)).sub(target).len_sq();
        let d2 = Vec3d::from_array(curve.eval(m2)).sub(target).len_sq();
        if d1 < d2 {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    0.5 * (lo + hi)
}

fn is_planar_ring(pts: &[Vec3d], origin: Vec3d, axis: Vec3d, radius: f64) -> bool {
    if pts.len() < 3 {
        return false;
    }
    let z0 = pts[0].sub(origin).dot(axis);
    let tol = (0.01 * radius).max(1e-3);
    pts.iter().all(|&p| (p.sub(origin).dot(axis) - z0).abs() <= tol)
}

fn align_rings_d(r0: &mut [Vec3d], r1: &mut [Vec3d], origin: Vec3d, axis: Vec3d) {
    let n = r0.len();
    if n < 3 || r1.len() != n {
        return;
    }
    let (u, v) = ortho_basis_d(axis);
    let ang = |p: Vec3d| -> f64 {
        let d = p.sub(origin);
        d.dot(v).atan2(d.dot(u))
    };
    let step = |ring: &[Vec3d]| -> f64 {
        let mut da = ang(ring[1]) - ang(ring[0]);
        while da > PI {
            da -= TAU;
        }
        while da < -PI {
            da += TAU;
        }
        da
    };
    if step(r0) * step(r1) < 0.0 {
        r1.reverse();
    }
    let a0 = ang(r0[0]);
    let mut best_shift = 0usize;
    let mut best_err = f64::INFINITY;
    for (idx, &p) in r1.iter().enumerate() {
        let mut da = (ang(p) - a0).abs();
        if da > PI {
            da = TAU - da;
        }
        if da < best_err {
            best_err = da;
            best_shift = idx;
        }
    }
    r1.rotate_left(best_shift);
}

fn stitch_ring_strip(r0: &[Vec3d], r1: &[Vec3d], norm_fn: &dyn Fn(Vec3d) -> Vec3d) -> Vec<TessTri> {
    let n = r0.len();
    let mut tris = Vec::with_capacity(n * 2);
    for i in 0..n {
        let j = (i + 1) % n;
        let (a0, a1, b1, b0) = (r0[i], r0[j], r1[j], r1[i]);
        let (na0, na1, nb1, nb0) = (norm_fn(a0), norm_fn(a1), norm_fn(b1), norm_fn(b0));
        let exp_n = na0.add(na1);
        let tri_n = a1.sub(a0).cross(b1.sub(a0));
        if tri_n.dot(exp_n) >= 0.0 {
            tris.push(TessTri {
                pts: [a0, a1, b1],
                norms: [na0, na1, nb1],
            });
            tris.push(TessTri {
                pts: [a0, b1, b0],
                norms: [na0, nb1, nb0],
            });
        } else {
            tris.push(TessTri {
                pts: [a0, b1, a1],
                norms: [na0, nb1, na1],
            });
            tris.push(TessTri {
                pts: [a0, b0, b1],
                norms: [na0, nb0, nb1],
            });
        }
    }
    tris
}

fn stitch_arc_strip(a: &[Vec3d], b: &[Vec3d], norm_fn: &dyn Fn(Vec3d) -> Vec3d) -> Vec<TessTri> {
    let n = a.len().min(b.len());
    if n < 2 {
        return Vec::new();
    }
    let mut tris = Vec::with_capacity((n - 1) * 2);
    for i in 0..(n - 1) {
        let (a0, a1, b1, b0) = (a[i], a[i + 1], b[i + 1], b[i]);
        let (na0, na1, nb1, nb0) = (norm_fn(a0), norm_fn(a1), norm_fn(b1), norm_fn(b0));
        let exp_n = na0.add(na1);
        let tri_n = a1.sub(a0).cross(b1.sub(a0));
        if tri_n.dot(exp_n) >= 0.0 {
            tris.push(TessTri {
                pts: [a0, a1, b1],
                norms: [na0, na1, nb1],
            });
            tris.push(TessTri {
                pts: [a0, b1, b0],
                norms: [na0, nb1, nb0],
            });
        } else {
            tris.push(TessTri {
                pts: [a0, b1, a1],
                norms: [na0, nb1, na1],
            });
            tris.push(TessTri {
                pts: [a0, b0, b1],
                norms: [na0, nb0, nb1],
            });
        }
    }
    tris
}

fn stitch_torus_rows(rows: &[Vec<(Vec3d, Vec3d)>], wrap_major: bool) -> Vec<TessTri> {
    if rows.len() < 2 || rows[0].len() < 3 {
        return Vec::new();
    }
    let n_min = rows.len() - 1;
    let n_maj = rows[0].len();
    let count_i = if wrap_major { n_maj } else { n_maj - 1 };
    let mut tris = Vec::with_capacity(n_min * count_i * 2);
    for k in 0..n_min {
        for i in 0..count_i {
            let j = (i + 1) % n_maj;
            let (p00, n00) = rows[k][i];
            let (p01, n01) = rows[k][j];
            let (p11, n11) = rows[k + 1][j];
            let (p10, n10) = rows[k + 1][i];
            let exp = n00.add(n11);
            if p01.sub(p00).cross(p11.sub(p00)).dot(exp) >= 0.0 {
                tris.push(TessTri {
                    pts: [p00, p01, p11],
                    norms: [n00, n01, n11],
                });
                tris.push(TessTri {
                    pts: [p00, p11, p10],
                    norms: [n00, n11, n10],
                });
            } else {
                tris.push(TessTri {
                    pts: [p00, p11, p01],
                    norms: [n00, n11, n01],
                });
                tris.push(TessTri {
                    pts: [p00, p10, p11],
                    norms: [n00, n10, n11],
                });
            }
        }
    }
    tris
}

fn unwrap_loop_winding(lp: &[Vec3d], raw_tz: &dyn Fn(Vec3d) -> (f64, f64)) -> f64 {
    if lp.len() < 2 {
        return 0.0;
    }
    let mut total = 0.0;
    let mut prev = raw_tz(lp[0]).0;
    for i in 1..=lp.len() {
        let cur = raw_tz(lp[i % lp.len()]).0;
        let mut d = cur - prev;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        total += d;
        prev = cur;
    }
    total
}

fn unwrap_continuous_loop(
    lp: &[Vec3d],
    raw_tz: &dyn Fn(Vec3d) -> (f64, f64),
) -> Vec<(f64, f64, Vec3d)> {
    let mut out = Vec::with_capacity(lp.len());
    if lp.is_empty() {
        return out;
    }
    let (mut cur_th, z0) = raw_tz(lp[0]);
    out.push((cur_th, z0, lp[0]));
    for &p in &lp[1..] {
        let (raw_th, z) = raw_tz(p);
        let mut d = raw_th - cur_th;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        cur_th += d;
        out.push((cur_th, z, p));
    }
    out
}

fn unwrap_continuous_torus_loop(
    lp: &[Vec3d],
    raw_uv: &dyn Fn(Vec3d) -> (f64, f64),
) -> Vec<(f64, f64, Vec3d)> {
    let mut out = Vec::with_capacity(lp.len());
    if lp.is_empty() {
        return out;
    }
    let (mut cu, mut cv) = raw_uv(lp[0]);
    out.push((cu, cv, lp[0]));
    for &p in &lp[1..] {
        let (ru, rv) = raw_uv(p);
        let mut du = ru - cu;
        while du > PI {
            du -= TAU;
        }
        while du < -PI {
            du += TAU;
        }
        let mut dv = rv - cv;
        while dv > PI {
            dv -= TAU;
        }
        while dv < -PI {
            dv += TAU;
        }
        cu += du;
        cv += dv;
        out.push((cu, cv, p));
    }
    out
}

type UvEdgeKey = ((i64, i64), (i64, i64));

fn quantize_uv(p: Vec2) -> (i64, i64) {
    (
        (p.x as f64 * 100_000.0).round() as i64,
        (p.y as f64 * 100_000.0).round() as i64,
    )
}

fn uv_edge_key(a: Vec2, b: Vec2) -> UvEdgeKey {
    let ka = quantize_uv(a);
    let kb = quantize_uv(b);
    if ka < kb { (ka, kb) } else { (kb, ka) }
}

fn collect_boundary_edge_keys(poly: &[Vec2], out: &mut HashSet<UvEdgeKey>) {
    if poly.len() < 2 {
        return;
    }
    for i in 0..poly.len() {
        out.insert(uv_edge_key(poly[i], poly[(i + 1) % poly.len()]));
    }
}

/// Conformal interior-edge midpoint bisection (zero T-junctions, preserves exact boundary vertices).
fn refine_uv_tris_interior(
    mut tris: Vec<[Vec2; 3]>,
    boundary_edges: &HashSet<UvEdgeKey>,
    max_du: f32,
    max_dv: f32,
    max_iters: usize,
) -> Vec<[Vec2; 3]> {
    for _ in 0..max_iters {
        let mut split_mids: HashMap<UvEdgeKey, Vec2> = HashMap::new();
        for &[a, b, c] in &tris {
            for (p, q) in [(a, b), (b, c), (c, a)] {
                let ek = uv_edge_key(p, q);
                if boundary_edges.contains(&ek) {
                    continue;
                }
                if (p.x - q.x).abs() > max_du || (p.y - q.y).abs() > max_dv {
                    split_mids
                        .entry(ek)
                        .or_insert_with(|| Vec2::new(0.5 * (p.x + q.x), 0.5 * (p.y + q.y)));
                }
            }
        }
        if split_mids.is_empty() {
            break;
        }
        let mut next = Vec::with_capacity(tris.len() * 2);
        for [p0, p1, p2] in tris {
            let m01 = split_mids.get(&uv_edge_key(p0, p1)).copied();
            let m12 = split_mids.get(&uv_edge_key(p1, p2)).copied();
            let m20 = split_mids.get(&uv_edge_key(p2, p0)).copied();
            match (m01, m12, m20) {
                (None, None, None) => next.push([p0, p1, p2]),
                (Some(a), Some(b), Some(c)) => {
                    next.push([p0, a, c]);
                    next.push([a, p1, b]);
                    next.push([c, b, p2]);
                    next.push([a, b, c]);
                }
                (Some(a), None, None) => {
                    next.push([p0, a, p2]);
                    next.push([a, p1, p2]);
                }
                (None, Some(b), None) => {
                    next.push([p0, p1, b]);
                    next.push([p0, b, p2]);
                }
                (None, None, Some(c)) => {
                    next.push([p0, p1, c]);
                    next.push([c, p1, p2]);
                }
                (Some(a), Some(b), None) => {
                    next.push([a, p1, b]);
                    next.push([p0, a, b]);
                    next.push([p0, b, p2]);
                }
                (None, Some(b), Some(c)) => {
                    next.push([c, b, p2]);
                    next.push([p0, p1, b]);
                    next.push([p0, b, c]);
                }
                (Some(a), None, Some(c)) => {
                    next.push([p0, a, c]);
                    next.push([a, p1, p2]);
                    next.push([a, p2, c]);
                }
            }
        }
        tris = next;
    }
    tris
}

// ============================================================================
// Faceted Cylinder Upgrade & Split-Cylinder Pre-Merging
// ============================================================================

/// Detect if a multi-triangle planar face group (e.g. from faceted `export_scene_step` of
/// `bearing_block`) actually lies on an exact cylinder (or coaxial counterbored cylinder + annular
/// shelf), upgrading its `SurfaceKind` cleanly!
fn try_upgrade_faceted_cylinder(tris: &[TessTri]) -> Option<(f32, Vec3)> {
    if tris.len() < 16 {
        return None;
    }

    // Collect triangle normals
    let mut tri_normals: Vec<(usize, Vec3d)> = Vec::with_capacity(tris.len());
    for (ti, t) in tris.iter().enumerate() {
        let n = t.pts[1].sub(t.pts[0]).cross(t.pts[2].sub(t.pts[0]));
        if n.len_sq() > 1e-12 {
            tri_normals.push((ti, n.normalize()));
        }
    }
    if tri_normals.len() < 16 {
        return None;
    }

    // Estimate dominant cylinder axis from cross products of pairs of triangle normals
    let mut axis_votes: Vec<(Vec3d, usize)> = Vec::new();
    let step = (tri_normals.len() / 24).max(1);
    for a in (0..tri_normals.len()).step_by(step) {
        let na = tri_normals[a].1;
        for b in ((a + 1)..tri_normals.len()).step_by(step) {
            let cr = na.cross(tri_normals[b].1);
            if cr.len() > 0.25 {
                let d = canonical_axis_d(cr.normalize());
                if let Some(slot) = axis_votes.iter_mut().find(|(ax, _)| ax.dot(d).abs() > 0.995) {
                    slot.1 += 1;
                } else {
                    axis_votes.push((d, 1));
                }
            }
        }
    }
    let axis = axis_votes
        .into_iter()
        .max_by_key(|&(_, cnt)| cnt)
        .filter(|&(_, cnt)| cnt >= 3)
        .map(|(ax, _)| ax)?;

    // Separate radial cylinder triangles (|n · axis| < 0.03) from optional perpendicular shelf triangles (|n · axis| > 0.95)
    let mut radial_tris: Vec<usize> = Vec::new();
    let mut shelf_tris = 0usize;
    for &(ti, n) in &tri_normals {
        let d = n.dot(axis).abs();
        if d < 0.03 {
            radial_tris.push(ti);
        } else if d > 0.95 {
            shelf_tris += 1;
        } else {
            // Sloped / oblique triangles -> not a pure cylinder or counterbore
            return None;
        }
    }
    if radial_tris.len() < 16 || radial_tris.len() * 2 < tri_normals.len() {
        return None;
    }

    let (u, v) = ortho_basis_d(axis);

    // Helper: check if a subset of radial triangles lies on a clean single cylinder around (cx, cy, r)
    let check_cyl_subset = |subset: &[usize]| -> Option<(f64, f64, f64)> {
        if subset.len() < 16 {
            return None;
        }
        let mut pts_2d: Vec<(f64, f64)> = Vec::with_capacity(subset.len() * 3);
        for &ti in subset {
            for &p in &tris[ti].pts {
                pts_2d.push((p.dot(u), p.dot(v)));
            }
        }
        let (cx, cy, r) = fit_circle_2d(&pts_2d)?;
        if r < 0.25 || !r.is_finite() {
            return None;
        }
        let tol = (0.012 * r).max(0.025);
        if !pts_2d
            .iter()
            .all(|&(px, py)| ((px - cx).hypot(py - cy) - r).abs() <= tol)
        {
            return None;
        }
        let mut min_dot = 1.0f64;
        let mut sign_sum = 0.0f64;
        let mut angles = Vec::with_capacity(subset.len());
        for &ti in subset {
            let t = &tris[ti];
            let cen = t.pts[0].add(t.pts[1]).add(t.pts[2]).scale(1.0 / 3.0);
            let n = t.pts[1].sub(t.pts[0]).cross(t.pts[2].sub(t.pts[0])).normalize();
            let rx = cen.dot(u) - cx;
            let ry = cen.dot(v) - cy;
            let rl = rx.hypot(ry);
            if rl < 1e-6 {
                return None;
            }
            let rad_vec = u.scale(rx / rl).add(v.scale(ry / rl));
            let d = n.dot(rad_vec);
            min_dot = min_dot.min(d.abs());
            sign_sum += d;
            angles.push(ry.atan2(rx));
        }
        if min_dot < 0.96 || sign_sum.abs() < 0.9 * subset.len() as f64 {
            return None;
        }
        angles.sort_by(|a, b| a.total_cmp(b));
        let mut max_gap = 0.0f64;
        for i in 0..angles.len() {
            let g = if i + 1 < angles.len() {
                angles[i + 1] - angles[i]
            } else {
                angles[0] + TAU - angles[i]
            };
            max_gap = max_gap.max(g);
        }
        if TAU - max_gap < 1.4 {
            return None;
        }
        Some((cx, cy, r))
    };

    // Fast path: all radial triangles form one exact cylinder
    if let Some((_, _, r)) = check_cyl_subset(&radial_tris) {
        return Some((r as f32, axis.to_vec3().normalize()));
    }

    // Coaxial stepped / counterbored face (e.g. bearing_block housing.mounts[left] with through-bore + cbore + shelf):
    // Group radial triangles by axial Z-band (split by shelf) and check coaxiality!
    if shelf_tris > 0 {
        let mut bands: Vec<(f64, Vec<usize>)> = Vec::new();
        for &ti in &radial_tris {
            let t = &tris[ti];
            let s_mid = (t.pts[0].dot(axis) + t.pts[1].dot(axis) + t.pts[2].dot(axis)) / 3.0;
            if let Some(b) = bands.iter_mut().find(|(bs, _)| (*bs - s_mid).abs() < 0.5) {
                b.1.push(ti);
            } else {
                bands.push((s_mid, vec![ti]));
            }
        }
        let mut fitted: Vec<(f64, f64, f64)> = Vec::new();
        for (_, sub) in bands {
            if let Some(f) = check_cyl_subset(&sub) {
                fitted.push(f);
            }
        }
        if !fitted.is_empty() {
            // Pick smallest coaxial cylinder (the main fastener bore radius)
            let best = fitted
                .iter()
                .min_by(|a, b| a.2.total_cmp(&b.2))
                .copied()
                .unwrap();
            let all_coaxial = fitted
                .iter()
                .all(|&(cx, cy, _)| (cx - best.0).hypot(cy - best.1) < 0.15);
            if all_coaxial {
                return Some((best.2 as f32, axis.to_vec3().normalize()));
            }
        }
    }

    None
}

fn fit_circle_2d(pts: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    let n = pts.len() as f64;
    if pts.len() < 3 {
        return None;
    }
    let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
    let my = pts.iter().map(|p| p.1).sum::<f64>() / n;
    let mut suu = 0.0;
    let mut suv = 0.0;
    let mut svv = 0.0;
    let mut suuu = 0.0;
    let mut svvv = 0.0;
    let mut suvv = 0.0;
    let mut svuu = 0.0;
    for &(x, y) in pts {
        let u = x - mx;
        let v = y - my;
        let u2 = u * u;
        let v2 = v * v;
        suu += u2;
        suv += u * v;
        svv += v2;
        suuu += u2 * u;
        svvv += v2 * v;
        suvv += u * v2;
        svuu += v * u2;
    }
    let det = suu * svv - suv * suv;
    if det.abs() < 1e-12 {
        return None;
    }
    let rhs1 = 0.5 * (suuu + suvv);
    let rhs2 = 0.5 * (svvv + svuu);
    let uc = (rhs1 * svv - rhs2 * suv) / det;
    let vc = (suu * rhs2 - suv * rhs1) / det;
    let r = (uc * uc + vc * vc + (suu + svv) / n).sqrt();
    Some((mx + uc, my + vc, r))
}

fn canonical_axis_d(ax: Vec3d) -> Vec3d {
    let a = ax.normalize();
    if a.z < -1e-4
        || (a.z.abs() <= 1e-4 && (a.y < -1e-4 || (a.y.abs() <= 1e-4 && a.x < 0.0)))
    {
        a.scale(-1.0)
    } else {
        a
    }
}

fn canonical_axis_f32(ax: Vec3) -> Vec3 {
    let a = ax.normalize();
    if a.z < -1e-4
        || (a.z.abs() <= 1e-4 && (a.y < -1e-4 || (a.y.abs() <= 1e-4 && a.x < 0.0)))
    {
        a.scale(-1.0)
    } else {
        a
    }
}

fn is_unnamed_or_generic_face(raw: Option<&str>) -> bool {
    let Some(s) = raw else {
        return true;
    };
    let t = s.trim();
    if t.is_empty() {
        return true;
    }
    let up = t.to_ascii_uppercase();
    if matches!(
        up.as_str(),
        "NONE"
            | "FACE"
            | "ADVANCED_FACE"
            | "FACE_SURFACE"
            | "SURFACE"
            | "NULL"
            | "UNNAMED"
            | "DEFAULT"
            | "NO_NAME"
    ) {
        return true;
    }
    if t.chars().all(|c| c.is_ascii_digit()) || t.starts_with('#') {
        return true;
    }
    if up.starts_with("OPEN CASCADE") || up.starts_with("SW_") {
        return true;
    }
    let tail = t.rsplit('.').next().unwrap_or(t);
    let tail_up = tail.to_ascii_uppercase();
    if let Some(rest) = tail_up
        .strip_prefix("FACE_")
        .or_else(|| tail_up.strip_prefix("FACE#"))
        .or_else(|| tail_up.strip_prefix("FACE "))
        .or_else(|| tail_up.strip_prefix("FACE"))
        .or_else(|| tail_up.strip_prefix("ID_"))
        .or_else(|| tail_up.strip_prefix("SURF_"))
        && !rest.is_empty()
        && rest.chars().all(|c| c.is_ascii_digit())
    {
        return true;
    }
    false
}

/// Merge unnamed coaxial split-cylinder halves (e.g. SolidWorks/OCCT 180° + 180° split bores/bosses)
/// sharing identical axis, radius, inward/outward orientation, axial span, and color.
fn merge_split_unnamed_cylinders(faces: Vec<TessFace>) -> Vec<TessFace> {
    let mut out: Vec<TessFace> = Vec::with_capacity(faces.len());
    for face in faces {
        let is_unnamed = is_unnamed_or_generic_face(face.raw_name.as_deref());
        if is_unnamed
            && let SurfaceKind::Cylinder { radius, axis } = face.kind
            && let (Some(inward), Some(orig)) = (face.cyl_inward_hint, face.cyl_origin_local)
            && !face.tris.is_empty()
        {
            let ax_d = canonical_axis_d(Vec3d::from_vec3(axis));
            let (s_min, s_max) = tris_axial_span(&face.tris, ax_d);
            let mut merged_into = None;
            for (idx, prev) in out.iter().enumerate() {
                if !is_unnamed_or_generic_face(prev.raw_name.as_deref()) {
                    continue;
                }
                if let SurfaceKind::Cylinder {
                    radius: pr,
                    axis: pax,
                } = prev.kind
                    && prev.cyl_inward_hint == Some(inward)
                    && let Some(porig) = prev.cyl_origin_local
                {
                    let pax_d = canonical_axis_d(Vec3d::from_vec3(pax));
                    if ax_d.dot(pax_d).abs() < 0.998 {
                        continue;
                    }
                    if (radius - pr).abs() > (0.01 * radius).max(0.03) {
                        continue;
                    }
                    let d = orig.sub(porig);
                    let perp = d.sub(pax_d.scale(d.dot(pax_d))).len();
                    if perp > (0.02 * radius as f64).max(0.05) {
                        continue;
                    }
                    let (ps_min, ps_max) = tris_axial_span(&prev.tris, pax_d);
                    if s_max < ps_min - 0.1 || ps_max < s_min - 0.1 {
                        continue;
                    }
                    let col_diff = (face.color[0] - prev.color[0]).abs()
                        + (face.color[1] - prev.color[1]).abs()
                        + (face.color[2] - prev.color[2]).abs();
                    if col_diff > 0.05 {
                        continue;
                    }
                    merged_into = Some(idx);
                    break;
                }
            }
            if let Some(idx) = merged_into {
                out[idx].tris.extend(face.tris);
                continue;
            }
        }
        out.push(face);
    }
    out
}

fn tris_axial_span(tris: &[TessTri], axis: Vec3d) -> (f64, f64) {
    let mut mn = f64::INFINITY;
    let mut mx = f64::NEG_INFINITY;
    for t in tris {
        for &p in &t.pts {
            let s = p.dot(axis);
            mn = mn.min(s);
            mx = mx.max(s);
        }
    }
    (mn, mx)
}

// ============================================================================
// Main Universal STEP Entry Point
// ============================================================================

/// Universal ISO-10303-21 STEP AP214/AP242 importer supporting real-world SolidWorks, Fusion,
/// OCCT, McMaster-Carr (inch/meter/cm/mm), KiCad, and `parts` exports with full assembly
/// transforms, RGB styles, all 6 analytic/NURBS surface families, and automatic mechanical
/// feature recognition.
pub fn load_universal_step_bytes(bytes: &[u8], name: &str) -> Result<SceneMesh, String> {
    let raw = std::str::from_utf8(bytes)
        .map_err(|_| "STEP file is not valid UTF-8 text".to_string())?;
    let (entities, ordered_ids) = parse_step_entities(raw)?;
    if entities.is_empty() {
        return Err("STEP file DATA section contained zero parseable entities".into());
    }

    // 1. Parse raw points & directions once in f64
    let mut raw_points: HashMap<usize, Vec3d> = HashMap::new();
    let mut raw_dirs: HashMap<usize, Vec3d> = HashMap::new();
    for &id in &ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        match ent.kind() {
            Some("CARTESIAN_POINT") => {
                if let Some(v) = parse_raw_point_vec3d(ent) {
                    raw_points.insert(id, v);
                }
            }
            Some("DIRECTION") => {
                if let Some(v) = parse_raw_point_vec3d(ent) {
                    raw_dirs.insert(id, v.normalize());
                }
            }
            _ => {}
        }
    }

    // 2. Auto-detect units (mm, m, cm, inch, radian/degree) & presentation RGB styles
    let (ctx_scales, default_units) = detect_context_units(&entities, &ordered_ids);
    let entity_colors = resolve_entity_colors(&entities, &ordered_ids);

    // 3. Resolve multi-part assembly graph & rigid 4x4 transforms
    let instances = resolve_assembly_instances(
        &entities,
        &ordered_ids,
        &raw_points,
        &raw_dirs,
        &ctx_scales,
        default_units,
        name,
    );

    // Cache GeometryContext by quantized unit scale key to avoid redundant recomputation
    let mut gctx_cache: HashMap<(i64, i64), GeometryContext<'_>> = HashMap::new();
    let unit_key = |u: UnitScales| -> (i64, i64) {
        (
            (u.length_to_mm * 1_000_000.0).round() as i64,
            (u.angle_to_rad * 1_000_000.0).round() as i64,
        )
    };

    let mut scene = SceneBuilder::new(name);
    let smooth_cos = 28.0_f32.to_radians().cos();
    let mut built_part_count = 0usize;

    if !instances.is_empty() {
        for (inst_idx, inst) in instances.iter().enumerate() {
            let uk = unit_key(inst.units);
            let gctx = gctx_cache.entry(uk).or_insert_with(|| {
                GeometryContext::new(&entities, &raw_points, &raw_dirs, inst.units)
            });

            let default_part_color = entity_colors
                .get(&inst.solid_id)
                .or_else(|| inst.mapped_item_id.and_then(|mid| entity_colors.get(&mid)))
                .or_else(|| inst.rep_id.and_then(|rid| entity_colors.get(&rid)))
                .copied()
                .unwrap_or(IMPORT_PALETTE[inst_idx % IMPORT_PALETTE.len()]);

            let shells = collect_solid_shells(inst.solid_id, &entities);
            let mut local_faces: Vec<TessFace> = Vec::new();
            for (shell_id, flip_shell) in shells {
                let shell_color = entity_colors
                    .get(&shell_id)
                    .copied()
                    .unwrap_or(default_part_color);
                for fid in collect_shell_faces(shell_id, &entities) {
                    if let Some(tf) =
                        gctx.tessellate_face(fid, flip_shell, shell_color, &entity_colors)
                        && !tf.tris.is_empty()
                    {
                        local_faces.push(tf);
                    }
                }
            }

            if local_faces.is_empty() {
                continue;
            }

            // Merge unnamed split-cylinder halves (e.g. SolidWorks 180° + 180° bores)
            local_faces = merge_split_unnamed_cylinders(local_faces);

            // Derive part display color: explicit solid style, else dominant face style if uniform, else palette
            let part_color = if entity_colors.contains_key(&inst.solid_id)
                || inst
                    .mapped_item_id
                    .is_some_and(|mid| entity_colors.contains_key(&mid))
            {
                default_part_color
            } else {
                local_faces
                    .first()
                    .map(|f| f.color)
                    .unwrap_or(default_part_color)
            };

            emit_step_part_to_scene(
                &mut scene,
                &inst.part_name,
                part_color,
                built_part_count,
                local_faces,
                &inst.world_xform,
                smooth_cos,
            );
            built_part_count += 1;
        }
    }

    // Fallback 1: standalone CLOSED_SHELL / OPEN_SHELL / ADVANCED_FACE / FACE_SURFACE without solid wrapper
    if built_part_count == 0 {
        let gctx = gctx_cache
            .entry(unit_key(default_units))
            .or_insert_with(|| {
                GeometryContext::new(&entities, &raw_points, &raw_dirs, default_units)
            });
        let color = IMPORT_PALETTE[0];
        let mut local_faces = Vec::new();
        for &fid in &ordered_ids {
            if let Some(ent) = entities.get(&fid)
                && (ent.has_sub("ADVANCED_FACE") || ent.has_sub("FACE_SURFACE"))
                && let Some(tf) = gctx.tessellate_face(fid, false, color, &entity_colors)
                && !tf.tris.is_empty()
            {
                local_faces.push(tf);
            }
        }
        if !local_faces.is_empty() {
            local_faces = merge_split_unnamed_cylinders(local_faces);
            emit_step_part_to_scene(
                &mut scene,
                name,
                color,
                0,
                local_faces,
                &Transform3d::IDENTITY,
                smooth_cos,
            );
            built_part_count += 1;
        }
    }

    // Fallback 2: standalone POLY_LOOP entities
    if built_part_count == 0 {
        let gctx = gctx_cache
            .entry(unit_key(default_units))
            .or_insert_with(|| {
                GeometryContext::new(&entities, &raw_points, &raw_dirs, default_units)
            });
        let mut tris = Vec::new();
        for &lid in &ordered_ids {
            if let Some(ent) = entities.get(&lid)
                && ent.has_sub("POLY_LOOP")
            {
                let (pts, _) = gctx.resolve_loop(lid, true);
                if pts.len() >= 3 {
                    let n = pts[1].sub(pts[0]).cross(pts[2].sub(pts[0])).normalize();
                    for k in 1..(pts.len() - 1) {
                        tris.push(TessTri {
                            pts: [pts[0], pts[k], pts[k + 1]],
                            norms: [n, n, n],
                        });
                    }
                }
            }
        }
        if !tris.is_empty() {
            let color = IMPORT_PALETTE[0];
            let face = TessFace {
                raw_name: None,
                kind: SurfaceKind::Plane,
                color,
                tris,
                exact_normals: false,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            };
            emit_step_part_to_scene(
                &mut scene,
                name,
                color,
                0,
                vec![face],
                &Transform3d::IDENTITY,
                smooth_cos,
            );
            built_part_count += 1;
        }
    }

    if built_part_count == 0 {
        return Err("STEP file contained no readable faceted, analytic, or NURBS faces".into());
    }

    let mut mesh = scene.finish();

    // Run automatic mechanical feature recognition (preserves meaningful semantic face paths verbatim
    // while automatically classifying & naming unnamed SolidWorks/Fusion/McMaster/KiCad faces!).
    let _report = recognize_step_features(&mut mesh);

    Ok(mesh)
}

fn collect_solid_shells(solid_id: usize, entities: &HashMap<usize, StepEntity>) -> Vec<(usize, bool)> {
    let mut out = Vec::new();
    let Some(ent) = entities.get(&solid_id) else {
        return out;
    };
    let Some(args) = ent.simple_args() else {
        return out;
    };
    match ent.kind() {
        Some("MANIFOLD_SOLID_BREP" | "FACETED_BREP") => {
            if let Some(sid) = args.get(1).and_then(StepVal::as_ref) {
                push_shell_ref(sid, entities, &mut out);
            }
        }
        Some("BREP_WITH_VOIDS") => {
            if let Some(outer_sid) = args.get(1).and_then(StepVal::as_ref) {
                push_shell_ref(outer_sid, entities, &mut out);
            }
            if let Some(voids) = args.get(2) {
                let mut vrefs = Vec::new();
                voids.collect_refs(&mut vrefs);
                for vsid in vrefs {
                    push_shell_ref(vsid, entities, &mut out);
                }
            }
        }
        Some("SHELL_BASED_SURFACE_MODEL") => {
            if let Some(shells) = args.get(1) {
                let mut srefs = Vec::new();
                shells.collect_refs(&mut srefs);
                for sid in srefs {
                    push_shell_ref(sid, entities, &mut out);
                }
            }
        }
        _ => {}
    }
    out
}

fn push_shell_ref(
    sid: usize,
    entities: &HashMap<usize, StepEntity>,
    out: &mut Vec<(usize, bool)>,
) {
    let Some(ent) = entities.get(&sid) else {
        return;
    };
    if let Some(oargs) = ent
        .sub_args("ORIENTED_CLOSED_SHELL")
        .or_else(|| ent.sub_args("ORIENTED_OPEN_SHELL"))
    {
        if let Some(inner_sid) = oargs.get(2).and_then(StepVal::as_ref) {
            let orient = oargs.get(3).and_then(StepVal::as_bool).unwrap_or(true);
            out.push((inner_sid, !orient));
        }
    } else {
        out.push((sid, false));
    }
}

fn collect_shell_faces(shell_id: usize, entities: &HashMap<usize, StepEntity>) -> Vec<usize> {
    let Some(ent) = entities.get(&shell_id) else {
        return Vec::new();
    };
    let Some(args) = ent
        .sub_args("CLOSED_SHELL")
        .or_else(|| ent.sub_args("OPEN_SHELL"))
    else {
        return Vec::new();
    };
    let mut fids = Vec::new();
    if let Some(flist) = args.get(1) {
        flist.collect_refs(&mut fids);
    }
    fids
}

fn transform_surface_kind(kind: SurfaceKind, xform: &Transform3d) -> SurfaceKind {
    match kind {
        SurfaceKind::Cylinder { radius, axis } => SurfaceKind::Cylinder {
            radius,
            axis: xform.transform_dir(Vec3d::from_vec3(axis)).to_vec3().normalize(),
        },
        SurfaceKind::Torus {
            major_radius,
            minor_radius,
            axis,
        } => SurfaceKind::Torus {
            major_radius,
            minor_radius,
            axis: xform.transform_dir(Vec3d::from_vec3(axis)).to_vec3().normalize(),
        },
        other => other,
    }
}

fn emit_step_part_to_scene(
    scene: &mut SceneBuilder,
    part_name: &str,
    part_color: [f32; 3],
    part_idx: usize,
    faces: Vec<TessFace>,
    world_xform: &Transform3d,
    smooth_cos: f32,
) {
    let flip_winding = world_xform.determinant() < 0.0;
    let mut pb = scene.start_part(
        part_name.to_string(),
        part_name.to_string(),
        "STEP B-Rep",
        PartKind::Printed,
        part_color,
        Vec3::new(0.0, 0.0, (part_idx as f32) * 18.0),
        1.27,
    );

    // Group faces that carry identical meaningful semantic names (e.g. faceted export_scene_step)
    struct MergedFace {
        path: String,
        kind: SurfaceKind,
        color: [f32; 3],
        exact_normals: bool,
        tris: Vec<TessTri>,
    }

    let mut merged: Vec<MergedFace> = Vec::with_capacity(faces.len());
    let mut named_map: HashMap<String, usize> = HashMap::new();
    let mut anon_counter = 0usize;

    for mut f in faces {
        // Apply world rigid transform to triangles & surface kind
        let kind = transform_surface_kind(f.kind, world_xform);
        for t in &mut f.tris {
            for k in 0..3 {
                t.pts[k] = world_xform.transform_point(t.pts[k]);
                t.norms[k] = world_xform.transform_dir(t.norms[k]);
            }
            if flip_winding {
                t.pts.swap(1, 2);
                t.norms.swap(1, 2);
            }
        }

        if !is_unnamed_or_generic_face(f.raw_name.as_deref()) {
            let fpath = f.raw_name.unwrap();
            if let Some(&idx) = named_map.get(&fpath) {
                merged[idx].tris.extend(f.tris);
                if merged[idx].kind == SurfaceKind::Plane && kind != SurfaceKind::Plane {
                    merged[idx].kind = kind;
                }
            } else {
                let idx = merged.len();
                named_map.insert(fpath.clone(), idx);
                merged.push(MergedFace {
                    path: fpath,
                    kind,
                    color: f.color,
                    exact_normals: f.exact_normals,
                    tris: f.tris,
                });
            }
        } else {
            anon_counter += 1;
            let fpath = format!("{part_name}.face_{anon_counter}");
            merged.push(MergedFace {
                path: fpath,
                kind,
                color: f.color,
                exact_normals: f.exact_normals,
                tris: f.tris,
            });
        }
    }

    // Upgrade multi-triangle faceted planar groups that form exact cylinders (e.g. bearing_block export_step)
    for mf in &mut merged {
        if mf.kind == SurfaceKind::Plane
            && !mf.exact_normals
            && let Some((rad, ax)) = try_upgrade_faceted_cylinder(&mf.tris)
        {
            mf.kind = SurfaceKind::Cylinder {
                radius: rad,
                axis: ax,
            };
        }
    }

    struct PendingTri {
        face_id: u32,
        exact_normals: bool,
        pts: [Vec3; 3],
        norms: [Vec3; 3],
        geo_n: Vec3,
    }

    // Build vertex normal smoothing index for planar/faceted faces
    let mut all_tris: Vec<PendingTri> = Vec::new();
    let mut vert_tris: HashMap<PosKey, Vec<usize>> = HashMap::new();

    for mf in merged {
        let fid = pb.add_face(mf.path, mf.kind, mf.color, None, DiffTag::Unchanged);
        for t in mf.tris {
            let p0 = t.pts[0].to_vec3();
            let p1 = t.pts[1].to_vec3();
            let p2 = t.pts[2].to_vec3();
            let geo_n = p1.sub(p0).cross(p2.sub(p0));
            if geo_n.len_sq() < 1e-12 {
                continue;
            }
            let geo_n = geo_n.normalize();
            let norms = [t.norms[0].to_vec3(), t.norms[1].to_vec3(), t.norms[2].to_vec3()];
            let ti = all_tris.len();
            all_tris.push(PendingTri {
                face_id: fid,
                exact_normals: mf.exact_normals,
                pts: [p0, p1, p2],
                norms,
                geo_n,
            });
            if !mf.exact_normals {
                vert_tris.entry(quantize(p0)).or_default().push(ti);
                vert_tris.entry(quantize(p1)).or_default().push(ti);
                vert_tris.entry(quantize(p2)).or_default().push(ti);
            }
        }
    }

    for pt in &all_tris {
        let [p0, p1, p2] = pt.pts;
        let [n0, n1, n2] = pt.norms;
        let geo_n = pt.geo_n;
        if pt.exact_normals {
            pb.push_tri(pt.face_id, p0, p1, p2, n0, n1, n2);
        } else {
            let smooth_n = |p: Vec3| -> Vec3 {
                let mut acc = Vec3::ZERO;
                if let Some(list) = vert_tris.get(&quantize(p)) {
                    for &oti in list {
                        let on = all_tris[oti].geo_n;
                        if geo_n.dot(on) >= smooth_cos {
                            acc = acc.add(on);
                        }
                    }
                }
                if acc.len_sq() > 1e-6 {
                    acc.normalize()
                } else {
                    geo_n
                }
            };
            pb.push_tri(pt.face_id, p0, p1, p2, smooth_n(p0), smooth_n(p1), smooth_n(p2));
        }
    }

    pb.finish(scene);
}

// ============================================================================
// Automatic Mechanical Feature Recognition (`recognize_step_features` & `inspect_step_features`)
// ============================================================================

#[derive(Debug, Clone)]
struct CylFaceGeom {
    face_idx: usize,
    face_id: u32,
    part_id: u32,
    radius: f32,
    axis: Vec3,
    axis_center: Vec3,
    s_min: f32,
    s_max: f32,
    is_inward: bool,
    angular_span_rad: f32,
    area_mm2: f32,
}

#[derive(Debug, Clone)]
struct CylCluster {
    part_id: u32,
    face_indices: Vec<usize>,
    face_ids: Vec<u32>,
    radius: f32,
    axis: Vec3,
    axis_center: Vec3,
    s_min: f32,
    s_max: f32,
    is_inward: bool,
    total_angle_rad: f32,
    area_mm2: f32,
}

impl CylCluster {
    fn mid_point(&self) -> Vec3 {
        let s_mid = 0.5 * (self.s_min + self.s_max);
        let cur_s = self.axis_center.dot(self.axis);
        self.axis_center.add(self.axis.scale(s_mid - cur_s))
    }

    fn length(&self) -> f32 {
        (self.s_max - self.s_min).max(0.0)
    }
}

/// Inspect a `SceneMesh` and classify its mechanical features (through bores, blind bores,
/// counterbores, bosses/shafts, planar datums, and recessed pockets) without mutating `mesh`.
pub fn inspect_step_features(mesh: &SceneMesh) -> StepFeatureReport {
    run_feature_recognition(mesh, None)
}

/// Automatically recognize mechanical features on `mesh` and assign crisp deterministic semantic
/// paths to all unnamed/generic faces while preserving meaningful existing semantic face names
/// verbatim!
pub fn recognize_step_features(mesh: &mut SceneMesh) -> StepFeatureReport {
    let mut renames: HashMap<usize, String> = HashMap::new();
    let mut report = run_feature_recognition(mesh, Some(&mut renames));

    let mut renamed = 0usize;
    let mut preserved = 0usize;
    for (idx, face) in mesh.faces.iter_mut().enumerate() {
        if !is_unnamed_or_generic_face(Some(&face.path)) {
            preserved += 1;
        } else if let Some(new_path) = renames.get(&idx) {
            face.path = new_path.clone();
            renamed += 1;
        }
    }
    report.renamed_faces = renamed;
    report.preserved_faces = preserved;
    report
}

fn run_feature_recognition(
    mesh: &SceneMesh,
    mut renames_out: Option<&mut HashMap<usize, String>>,
) -> StepFeatureReport {
    let mut report = StepFeatureReport::default();
    if mesh.parts.is_empty() || mesh.faces.is_empty() {
        return report;
    }

    // Index triangles per face_id
    let mut face_tris: HashMap<u32, Vec<[Vec3; 3]>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        face_tris.entry(v0.face_id).or_default().push([
            Vec3::from_array(v0.pos),
            Vec3::from_array(v1.pos),
            Vec3::from_array(v2.pos),
        ]);
    }

    // Build edge -> adjacent face_ids per part for recessed pocket wall adjacency
    let mut part_edge_faces: HashMap<u32, HashMap<(PosKey, PosKey), Vec<u32>>> = HashMap::new();
    let mut face_z_range: HashMap<u32, (f32, f32)> = HashMap::new();
    for (&fid, tris) in &face_tris {
        let mut zmin = f32::INFINITY;
        let mut zmax = f32::NEG_INFINITY;
        for &[p0, p1, p2] in tris {
            for p in [p0, p1, p2] {
                zmin = zmin.min(p.z);
                zmax = zmax.max(p.z);
            }
        }
        face_z_range.insert(fid, (zmin, zmax));
    }
    for f in &mesh.faces {
        if let Some(tris) = face_tris.get(&f.face_id) {
            let emap = part_edge_faces.entry(f.part_id).or_default();
            for &[p0, p1, p2] in tris {
                let k0 = quantize(p0);
                let k1 = quantize(p1);
                let k2 = quantize(p2);
                for (a, b) in [(k0, k1), (k1, k2), (k2, k0)] {
                    let ek = if a < b { (a, b) } else { (b, a) };
                    let list = emap.entry(ek).or_default();
                    if !list.contains(&f.face_id) {
                        list.push(f.face_id);
                    }
                }
            }
        }
    }

    // Process each part independently
    for part in &mesh.parts {
        let part_face_indices: Vec<usize> = mesh
            .faces
            .iter()
            .enumerate()
            .filter(|(_, f)| f.part_id == part.part_id)
            .map(|(i, _)| i)
            .collect();
        if part_face_indices.is_empty() {
            continue;
        }

        // 1. Analyze every cylindrical face on this part
        let mut cyl_geoms: Vec<CylFaceGeom> = Vec::new();
        for &fidx in &part_face_indices {
            let f = &mesh.faces[fidx];
            if let SurfaceKind::Cylinder { radius, axis } = f.kind
                && let Some(tris) = face_tris.get(&f.face_id)
                && let Some(cg) = analyze_cylindrical_face(fidx, f.face_id, part.part_id, radius, axis, f.area_mm2, tris)
            {
                cyl_geoms.push(cg);
            }
        }

        // 2. Merge coaxial split cylinder halves (same part, same inwardness, same radius, overlapping axial span)
        let clusters = cluster_split_cylinders(cyl_geoms);

        // Separate inward bore clusters vs outward boss/shaft clusters (filter out small < 220° corner fillets!)
        let mut inward_clusters: Vec<CylCluster> = Vec::new();
        let mut outward_clusters: Vec<CylCluster> = Vec::new();
        for cl in clusters {
            if cl.total_angle_rad < 3.8 {
                // Reject 90°/180° corner fillets & half-round slots
                continue;
            }
            if cl.is_inward {
                inward_clusters.push(cl);
            } else {
                outward_clusters.push(cl);
            }
        }

        struct PendingPartFeature {
            base_key: String,
            always_index: bool,
            feature: RecognizedFeature,
            sub_renames: Vec<(usize, String)>,
        }

        // 3. Detect Counterbores (coaxial inward cylinder pairs meeting at an annular step)
        let mut used_inward = vec![false; inward_clusters.len()];
        let mut claimed_planar_faces: HashSet<usize> = HashSet::new();
        let mut part_features: Vec<PendingPartFeature> = Vec::new();

        for i in 0..inward_clusters.len() {
            if used_inward[i] {
                continue;
            }
            let mut best_partner: Option<(usize, Option<usize>)> = None;
            for j in (i + 1)..inward_clusters.len() {
                if used_inward[j] {
                    continue;
                }
                let ci = &inward_clusters[i];
                let cj = &inward_clusters[j];
                if ci.axis.dot(cj.axis).abs() < 0.998 {
                    continue;
                }
                let (small, large) = if ci.radius < cj.radius {
                    (ci, cj)
                } else {
                    (cj, ci)
                };
                if large.radius < small.radius * 1.12 {
                    continue;
                }
                let d_vec = large.axis_center.sub(small.axis_center);
                let perp = d_vec.sub(small.axis.scale(d_vec.dot(small.axis))).len();
                if perp > (0.04 * large.radius).max(0.08) {
                    continue;
                }
                // Check axial adjacency (touching ends within 1.5 mm)
                let gap_a = (large.s_min - small.s_max).abs();
                let gap_b = (small.s_min - large.s_max).abs();
                let (gap, step_s) = if gap_a <= gap_b {
                    (gap_a, 0.5 * (large.s_min + small.s_max))
                } else {
                    (gap_b, 0.5 * (small.s_min + large.s_max))
                };
                if gap > 1.5 {
                    continue;
                }

                // Look for an annular planar step face at step_s perpendicular to the bore axis
                let step_face = find_annular_step_face(
                    mesh,
                    &part_face_indices,
                    small.axis,
                    small.axis_center,
                    step_s,
                    small.radius,
                    large.radius,
                );
                if step_face.is_some() || gap < 0.2 {
                    best_partner = Some((j, step_face));
                    break;
                }
            }

            if let Some((j, step_face_idx)) = best_partner {
                used_inward[i] = true;
                used_inward[j] = true;
                let (small, large) = if inward_clusters[i].radius < inward_clusters[j].radius {
                    (&inward_clusters[i], &inward_clusters[j])
                } else {
                    (&inward_clusters[j], &inward_clusters[i])
                };

                let mut fids = small.face_ids.clone();
                fids.extend_from_slice(&large.face_ids);
                if let Some(sfi) = step_face_idx {
                    fids.push(mesh.faces[sfi].face_id);
                    claimed_planar_faces.insert(sfi);
                }
                let s_min = small.s_min.min(large.s_min);
                let s_max = small.s_max.max(large.s_max);
                let dia = 2.0 * small.radius;
                let cb_dia = 2.0 * large.radius;
                let metric = metric_fastener_label(dia);
                let base_key = if let Some(ref m) = metric {
                    format!("cbore_{}", m.to_ascii_lowercase())
                } else {
                    format!("cbore_{}", fmt_mm_tag(dia))
                };

                let mut sub_renames = Vec::new();
                for &fi in &small.face_indices {
                    sub_renames.push((fi, String::new())); // primary path
                }
                for &fi in &large.face_indices {
                    sub_renames.push((fi, "_head".into()));
                }
                if let Some(sfi) = step_face_idx {
                    sub_renames.push((sfi, "_seat".into()));
                }

                let feat = RecognizedFeature {
                    kind: FeatureKind::Counterbore,
                    path: String::new(),
                    part_id: part.part_id,
                    part_name: part.name.clone(),
                    face_ids: fids,
                    centroid: small.mid_point(),
                    axis: small.axis,
                    diameter_mm: Some(dia),
                    counterbore_diameter_mm: Some(cb_dia),
                    depth_mm: Some((s_max - s_min).max(0.0)),
                    area_mm2: small.area_mm2 + large.area_mm2,
                    metric_thread_hint: metric,
                };
                part_features.push(PendingPartFeature {
                    base_key,
                    always_index: true,
                    feature: feat,
                    sub_renames,
                });
            }
        }

        // 4. Remaining inward bores: ThroughBore vs BlindBore
        for (i, cl) in inward_clusters.iter().enumerate() {
            if used_inward[i] {
                continue;
            }
            let floor_cap = find_blind_bore_cap_face(
                mesh,
                &part_face_indices,
                cl.axis,
                cl.axis_center,
                cl.s_min,
                cl.s_max,
                cl.radius,
            );
            let kind = if let Some(cap_idx) = floor_cap {
                claimed_planar_faces.insert(cap_idx);
                FeatureKind::BlindBore
            } else {
                FeatureKind::ThroughBore
            };

            let dia = 2.0 * cl.radius;
            let metric = metric_fastener_label(dia);
            let (base_key, always_index) = if let Some(ref m) = metric {
                (format!("bore_{}", m.to_ascii_lowercase()), true)
            } else {
                (format!("bore_{}", fmt_mm_tag(dia)), false)
            };

            let mut sub_renames: Vec<(usize, String)> = cl
                .face_indices
                .iter()
                .map(|&fi| (fi, String::new()))
                .collect();
            if let Some(cap_idx) = floor_cap {
                sub_renames.push((cap_idx, "_floor".into()));
            }
            let mut fids = cl.face_ids.clone();
            if let Some(cap_idx) = floor_cap {
                fids.push(mesh.faces[cap_idx].face_id);
            }

            let feat = RecognizedFeature {
                kind,
                path: String::new(),
                part_id: part.part_id,
                part_name: part.name.clone(),
                face_ids: fids,
                centroid: cl.mid_point(),
                axis: cl.axis,
                diameter_mm: Some(dia),
                counterbore_diameter_mm: None,
                depth_mm: Some(cl.length()),
                area_mm2: cl.area_mm2,
                metric_thread_hint: metric,
            };
            part_features.push(PendingPartFeature {
                base_key,
                always_index,
                feature: feat,
                sub_renames,
            });
        }

        // 5. Outward Bosses & Shafts
        for cl in &outward_clusters {
            let dia = 2.0 * cl.radius;
            let aspect = cl.length() / dia.max(1e-3);
            let prefix = if aspect >= 1.5 { "shaft" } else { "boss" };
            let base_key = format!("{prefix}_{}", fmt_mm_tag(dia));
            let sub_renames: Vec<(usize, String)> = cl
                .face_indices
                .iter()
                .map(|&fi| (fi, String::new()))
                .collect();
            let feat = RecognizedFeature {
                kind: FeatureKind::BossOrShaft,
                path: String::new(),
                part_id: part.part_id,
                part_name: part.name.clone(),
                face_ids: cl.face_ids.clone(),
                centroid: cl.mid_point(),
                axis: cl.axis,
                diameter_mm: Some(dia),
                counterbore_diameter_mm: None,
                depth_mm: Some(cl.length()),
                area_mm2: cl.area_mm2,
                metric_thread_hint: None,
            };
            part_features.push(PendingPartFeature {
                base_key,
                always_index: false,
                feature: feat,
                sub_renames,
            });
        }

        struct DatumSpec {
            name: &'static str,
            normal: Vec3,
            extreme: f32,
            axis_coord: fn(Vec3) -> f32,
        }

        // 6. Planar Datums (`top`, `bottom`, `right`, `left`, `back`, `front`)
        let b = part.bounds;
        let datum_specs = [
            DatumSpec { name: "top", normal: Vec3::Z, extreme: b.max.z, axis_coord: |p| p.z },
            DatumSpec { name: "bottom", normal: Vec3::new(0.0, 0.0, -1.0), extreme: b.min.z, axis_coord: |p| p.z },
            DatumSpec { name: "right", normal: Vec3::X, extreme: b.max.x, axis_coord: |p| p.x },
            DatumSpec { name: "left", normal: Vec3::new(-1.0, 0.0, 0.0), extreme: b.min.x, axis_coord: |p| p.x },
            DatumSpec { name: "back", normal: Vec3::Y, extreme: b.max.y, axis_coord: |p| p.y },
            DatumSpec { name: "front", normal: Vec3::new(0.0, -1.0, 0.0), extreme: b.min.y, axis_coord: |p| p.y },
        ];
        for ds in datum_specs {
            let mut best: Option<(usize, f32)> = None;
            for &fidx in &part_face_indices {
                if claimed_planar_faces.contains(&fidx) {
                    continue;
                }
                let f = &mesh.faces[fidx];
                if f.kind != SurfaceKind::Plane || f.area_mm2 < 1e-2 {
                    continue;
                }
                if f.normal.dot(ds.normal) < 0.98 {
                    continue;
                }
                if ((ds.axis_coord)(f.centroid) - ds.extreme).abs() > 0.15 {
                    continue;
                }
                if best.is_none_or(|(_, area)| f.area_mm2 > area) {
                    best = Some((fidx, f.area_mm2));
                }
            }
            if let Some((fidx, _)) = best {
                claimed_planar_faces.insert(fidx);
                let f = &mesh.faces[fidx];
                let feat = RecognizedFeature {
                    kind: FeatureKind::DatumPlane,
                    path: String::new(),
                    part_id: part.part_id,
                    part_name: part.name.clone(),
                    face_ids: vec![f.face_id],
                    centroid: f.centroid,
                    axis: ds.normal,
                    diameter_mm: None,
                    counterbore_diameter_mm: None,
                    depth_mm: None,
                    area_mm2: f.area_mm2,
                    metric_thread_hint: None,
                };
                part_features.push(PendingPartFeature {
                    base_key: ds.name.to_string(),
                    always_index: false,
                    feature: feat,
                    sub_renames: vec![(fidx, String::new())],
                });
            }
        }

        // 7. Recessed Pockets (+Z planar floors strictly below max_z surrounded by upward walls)
        let emap = part_edge_faces.get(&part.part_id);
        for &fidx in &part_face_indices {
            if claimed_planar_faces.contains(&fidx) {
                continue;
            }
            let f = &mesh.faces[fidx];
            if f.kind != SurfaceKind::Plane || f.area_mm2 < 0.25 {
                continue;
            }
            if f.normal.z < 0.98 {
                continue;
            }
            let z_floor = f.centroid.z;
            if z_floor >= b.max.z - 0.25 || z_floor <= b.min.z + 0.05 {
                continue;
            }
            // Check boundary adjacency: at least 60% of boundary perimeter adjoins faces extending ABOVE z_floor!
            let is_recessed = if let (Some(tris), Some(emap)) = (face_tris.get(&f.face_id), emap) {
                let mut face_edge_counts: HashMap<(PosKey, PosKey), (u32, f32)> = HashMap::new();
                for &[p0, p1, p2] in tris {
                    for (pa, pb) in [(p0, p1), (p1, p2), (p2, p0)] {
                        let ka = quantize(pa);
                        let kb = quantize(pb);
                        let ek = if ka < kb { (ka, kb) } else { (kb, ka) };
                        let len = pb.sub(pa).len();
                        let e = face_edge_counts.entry(ek).or_insert((0, len));
                        e.0 += 1;
                    }
                }
                let mut total_bnd_len = 0.0f32;
                let mut up_wall_len = 0.0f32;
                for (ek, (cnt, len)) in face_edge_counts {
                    if cnt != 1 {
                        continue; // internal diagonal of this planar face
                    }
                    total_bnd_len += len;
                    if let Some(adj_fids) = emap.get(&ek) {
                        let has_up_wall = adj_fids.iter().any(|&afid| {
                            afid != f.face_id
                                && face_z_range
                                    .get(&afid)
                                    .is_some_and(|&(_, zmax)| zmax > z_floor + 0.25)
                        });
                        if has_up_wall {
                            up_wall_len += len;
                        }
                    }
                }
                total_bnd_len > 1e-3 && (up_wall_len / total_bnd_len) >= 0.60
            } else {
                false
            };

            if is_recessed {
                claimed_planar_faces.insert(fidx);
                let feat = RecognizedFeature {
                    kind: FeatureKind::Pocket,
                    path: String::new(),
                    part_id: part.part_id,
                    part_name: part.name.clone(),
                    face_ids: vec![f.face_id],
                    centroid: f.centroid,
                    axis: Vec3::Z,
                    diameter_mm: None,
                    counterbore_diameter_mm: None,
                    depth_mm: Some((b.max.z - z_floor).max(0.0)),
                    area_mm2: f.area_mm2,
                    metric_thread_hint: None,
                };
                part_features.push(PendingPartFeature {
                    base_key: "pocket".into(),
                    always_index: true,
                    feature: feat,
                    sub_renames: vec![(fidx, String::new())],
                });
            }
        }

        // 8. Deterministic sorting & semantic path assignment per base_key within this part
        let mut grouped: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (idx, pf) in part_features.iter().enumerate() {
            grouped.entry(pf.base_key.clone()).or_default().push(idx);
        }

        for (base_key, mut indices) in grouped {
            indices.sort_by(|&a, &b| {
                let ca = part_features[a].feature.centroid;
                let cb = part_features[b].feature.centroid;
                let qa = (
                    (ca.x * 10.0).round() as i64,
                    (ca.y * 10.0).round() as i64,
                    (ca.z * 10.0).round() as i64,
                );
                let qb = (
                    (cb.x * 10.0).round() as i64,
                    (cb.y * 10.0).round() as i64,
                    (cb.z * 10.0).round() as i64,
                );
                qa.cmp(&qb)
            });

            let count = indices.len();
            for (slot, fi) in indices.into_iter().enumerate() {
                let always_idx = part_features[fi].always_index;
                let auto_path = if count > 1 || always_idx {
                    format!("{}.{base_key}[{slot}]", part.name)
                } else {
                    format!("{}.{base_key}", part.name)
                };

                // If primary face already carries a meaningful semantic path, preserve it in the feature report!
                let existing_meaningful = part_features[fi]
                    .sub_renames
                    .first()
                    .map(|&(fidx, _)| mesh.faces[fidx].path.as_str())
                    .filter(|p| !is_unnamed_or_generic_face(Some(p)))
                    .map(String::from);

                let final_path = existing_meaningful.unwrap_or_else(|| auto_path.clone());
                part_features[fi].feature.path = final_path;

                if let Some(ref mut rmap) = renames_out {
                    for &(fidx, ref suffix) in &part_features[fi].sub_renames {
                        if is_unnamed_or_generic_face(Some(&mesh.faces[fidx].path)) {
                            let target_path = if suffix.is_empty() {
                                auto_path.clone()
                            } else {
                                format!("{auto_path}{suffix}")
                            };
                            rmap.entry(fidx).or_insert(target_path);
                        }
                    }
                }
            }
        }

        // Accumulate into report
        for pf in part_features {
            let feat = pf.feature;
            match feat.kind {
                FeatureKind::ThroughBore | FeatureKind::BlindBore => report.bores += 1,
                FeatureKind::Counterbore => {
                    report.bores += 1;
                    report.counterbores += 1;
                }
                FeatureKind::BossOrShaft => report.bosses += 1,
                FeatureKind::DatumPlane => report.datums += 1,
                FeatureKind::Pocket => report.pockets += 1,
            }
            report.features.push(feat);
        }
    }

    report.preserved_faces = mesh
        .faces
        .iter()
        .filter(|f| !is_unnamed_or_generic_face(Some(&f.path)))
        .count();
    report
}

/// Recover exact 3D cylinder axis center, inward/outward orientation, axial span, and angular sweep
/// for ANY cylindrical face (full 360°, 180° SolidWorks split half, or partial arc!).
fn analyze_cylindrical_face(
    face_idx: usize,
    face_id: u32,
    part_id: u32,
    radius: f32,
    axis: Vec3,
    area_mm2: f32,
    tris: &[[Vec3; 3]],
) -> Option<CylFaceGeom> {
    if tris.is_empty() || radius <= 1e-4 {
        return None;
    }
    let ax = canonical_axis_f32(axis);
    let (u, v) = ortho_basis(ax);
    let r = radius as f64;

    let mut votes_in: Vec<(f64, f64, f64)> = Vec::with_capacity(tris.len());
    let mut votes_out: Vec<(f64, f64, f64)> = Vec::with_capacity(tris.len());
    let mut s_min = f32::INFINITY;
    let mut s_max = f32::NEG_INFINITY;

    for &[p0, p1, p2] in tris {
        for p in [p0, p1, p2] {
            let s = p.dot(ax);
            s_min = s_min.min(s);
            s_max = s_max.max(s);
        }
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let area2 = cross.len();
        if area2 < 1e-8 {
            continue;
        }
        let n_geo = cross.scale(1.0 / area2);
        let n_rad_raw = n_geo.sub(ax.scale(n_geo.dot(ax)));
        if n_rad_raw.len_sq() < 1e-6 {
            continue;
        }
        let n_rad = n_rad_raw.normalize();
        let w = area2 as f64;
        // Pick midpoint of the triangle projected onto the cylinder chord, or vertex p0
        let pm = p0.add(p1).add(p2).scale(1.0 / 3.0);
        let pu = pm.dot(u) as f64;
        let pv = pm.dot(v) as f64;
        let nu = n_rad.dot(u) as f64;
        let nv = n_rad.dot(v) as f64;
        votes_in.push((pu + r * nu, pv + r * nv, w));
        votes_out.push((pu - r * nu, pv - r * nv, w));
    }

    if votes_in.is_empty() {
        return None;
    }

    let mean_and_spread = |votes: &[(f64, f64, f64)]| -> (f64, f64, f64) {
        let mut sw = 0.0;
        let mut sx = 0.0;
        let mut sy = 0.0;
        for &(x, y, w) in votes {
            sx += x * w;
            sy += y * w;
            sw += w;
        }
        let mx = sx / sw.max(1e-12);
        let my = sy / sw.max(1e-12);
        let mut var = 0.0;
        for &(x, y, w) in votes {
            let dx = x - mx;
            let dy = y - my;
            var += (dx * dx + dy * dy) * w;
        }
        (mx, my, var / sw.max(1e-12))
    };

    let (ix, iy, var_in) = mean_and_spread(&votes_in);
    let (ox, oy, var_out) = mean_and_spread(&votes_out);

    let (cx, cy, is_inward) = if var_in < var_out {
        (ix, iy, true)
    } else {
        (ox, oy, false)
    };

    // Compute exact angular coverage around (cx, cy)
    let mut angles: Vec<f64> = Vec::with_capacity(tris.len());
    for &[p0, p1, p2] in tris {
        let pm = p0.add(p1).add(p2).scale(1.0 / 3.0);
        let dx = pm.dot(u) as f64 - cx;
        let dy = pm.dot(v) as f64 - cy;
        angles.push(dy.atan2(dx));
    }
    angles.sort_by(|a, b| a.total_cmp(b));
    let mut max_gap = 0.0f64;
    for i in 0..angles.len() {
        let g = if i + 1 < angles.len() {
            angles[i + 1] - angles[i]
        } else {
            angles[0] + TAU - angles[i]
        };
        max_gap = max_gap.max(g);
    }
    let angular_span_rad = (TAU - max_gap).clamp(0.0, TAU) as f32;

    let s_mid = 0.5 * (s_min + s_max);
    let axis_center = u
        .scale(cx as f32)
        .add(v.scale(cy as f32))
        .add(ax.scale(s_mid));

    Some(CylFaceGeom {
        face_idx,
        face_id,
        part_id,
        radius,
        axis: ax,
        axis_center,
        s_min,
        s_max,
        is_inward,
        angular_span_rad,
        area_mm2,
    })
}

fn cluster_split_cylinders(geoms: Vec<CylFaceGeom>) -> Vec<CylCluster> {
    let mut clusters: Vec<CylCluster> = Vec::new();
    for g in geoms {
        let mut matched = None;
        for (ci, cl) in clusters.iter().enumerate() {
            if cl.part_id != g.part_id || cl.is_inward != g.is_inward {
                continue;
            }
            if cl.axis.dot(g.axis).abs() < 0.998 {
                continue;
            }
            if (cl.radius - g.radius).abs() > (0.015 * cl.radius).max(0.04) {
                continue;
            }
            let d = g.axis_center.sub(cl.axis_center);
            let perp = d.sub(cl.axis.scale(d.dot(cl.axis))).len();
            if perp > (0.03 * cl.radius).max(0.06) {
                continue;
            }
            if g.s_max < cl.s_min - 0.1 || cl.s_max < g.s_min - 0.1 {
                continue;
            }
            matched = Some(ci);
            break;
        }
        if let Some(ci) = matched {
            let cl = &mut clusters[ci];
            cl.face_indices.push(g.face_idx);
            cl.face_ids.push(g.face_id);
            cl.s_min = cl.s_min.min(g.s_min);
            cl.s_max = cl.s_max.max(g.s_max);
            cl.total_angle_rad = (cl.total_angle_rad + g.angular_span_rad).min(TAU as f32);
            cl.area_mm2 += g.area_mm2;
        } else {
            clusters.push(CylCluster {
                part_id: g.part_id,
                face_indices: vec![g.face_idx],
                face_ids: vec![g.face_id],
                radius: g.radius,
                axis: g.axis,
                axis_center: g.axis_center,
                s_min: g.s_min,
                s_max: g.s_max,
                is_inward: g.is_inward,
                total_angle_rad: g.angular_span_rad,
                area_mm2: g.area_mm2,
            });
        }
    }
    clusters
}

#[allow(clippy::too_many_arguments)]
fn find_annular_step_face(
    mesh: &SceneMesh,
    part_face_indices: &[usize],
    axis: Vec3,
    axis_center: Vec3,
    step_s: f32,
    r_small: f32,
    r_large: f32,
) -> Option<usize> {
    let expected_area = std::f32::consts::PI * (r_large * r_large - r_small * r_small);
    let mut best: Option<(usize, f32)> = None;
    for &fidx in part_face_indices {
        let f = &mesh.faces[fidx];
        if f.kind != SurfaceKind::Plane {
            continue;
        }
        if f.normal.dot(axis).abs() < 0.98 {
            continue;
        }
        let fs = f.centroid.dot(axis);
        if (fs - step_s).abs() > 0.35 {
            continue;
        }
        let d = f.centroid.sub(axis_center);
        let perp = d.sub(axis.scale(d.dot(axis))).len();
        if perp > r_large * 0.6 {
            continue;
        }
        if f.area_mm2 < expected_area * 0.35 || f.area_mm2 > expected_area * 2.2 {
            continue;
        }
        let err = (f.area_mm2 - expected_area).abs();
        if best.is_none_or(|(_, e)| err < e) {
            best = Some((fidx, err));
        }
    }
    best.map(|(i, _)| i)
}

#[allow(clippy::too_many_arguments)]
fn find_blind_bore_cap_face(
    mesh: &SceneMesh,
    part_face_indices: &[usize],
    axis: Vec3,
    axis_center: Vec3,
    s_min: f32,
    s_max: f32,
    radius: f32,
) -> Option<usize> {
    let disk_area = std::f32::consts::PI * radius * radius;
    for &fidx in part_face_indices {
        let f = &mesh.faces[fidx];
        if f.kind != SurfaceKind::Plane {
            continue;
        }
        let nd = f.normal.dot(axis);
        if nd.abs() < 0.98 {
            continue;
        }
        let fs = f.centroid.dot(axis);
        let at_min = (fs - s_min).abs() < 0.2 && nd > 0.98;
        let at_max = (fs - s_max).abs() < 0.2 && nd < -0.98;
        if !at_min && !at_max {
            continue;
        }
        let d = f.centroid.sub(axis_center);
        let perp = d.sub(axis.scale(d.dot(axis))).len();
        if perp > radius * 0.45 {
            continue;
        }
        if f.area_mm2 >= disk_area * 0.60 && f.area_mm2 <= disk_area * 1.45 {
            return Some(fidx);
        }
    }
    None
}

fn metric_fastener_label(diameter_mm: f32) -> Option<String> {
    let d = diameter_mm;
    let label = if (2.00..=2.45).contains(&d) {
        "M2"
    } else if (2.50..=2.90).contains(&d) {
        "M2.5"
    } else if (2.95..=3.65).contains(&d) {
        "M3"
    } else if (3.95..=4.85).contains(&d) {
        "M4"
    } else if (4.95..=5.85).contains(&d) {
        "M5"
    } else if (5.95..=7.05).contains(&d) {
        "M6"
    } else if (7.95..=9.25).contains(&d) {
        "M8"
    } else if (9.95..=11.25).contains(&d) {
        "M10"
    } else if (11.95..=14.05).contains(&d) {
        "M12"
    } else {
        return None;
    };
    Some(label.to_string())
}

fn fmt_mm_tag(diameter_mm: f32) -> String {
    let rounded = diameter_mm.round();
    if diameter_mm >= 10.0 || (diameter_mm - rounded).abs() < 0.22 {
        format!("{}mm", rounded as i32)
    } else {
        format!("{:.1}mm", diameter_mm).replace('.', "_")
    }
}
