//! v3 declarations, hierarchical project assembly and offline pack resolution.
#![forbid(unsafe_code)]
use crate::{
    BoughtSku, PartDoc, UnitDim, UnitEnv, ast, dag::FnvHasher, eval, eval_expr, parse_parts,
    resolve_std_part,
};
use parts_geom::{
    Aabb, BoardSide, HarnessReport, KicadBoard, MeshBvh, PartKind, Profile2D, SceneMesh, Sketch2D,
    SketchConstraint as GeomSketchConstraint, SketchSolveReport, StressFieldSample, SurfaceKind,
    ThermalSourceSite, TpmsKind, TpmsSpec, Vec3, WireGauge, WireSpec, build_kicad_board_scene,
    generate_tpms_lattice_mesh, harness_to_scene_mesh, parse_kicad_pcb, route_wire_harness,
    sample_foc_controller_kicad_pcb,
};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};
use toml_edit::{DocumentMut, Item};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum UseTarget {
    Std(String),
    File(PathBuf),
    Pack(String),
    PackItem(String),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UseDecl {
    pub target: UseTarget,
    pub alias: String,
    /// Numeric values in canonical units, converted back to the imported parameter's unit at binding.
    pub overrides: BTreeMap<String, f32>,
    #[serde(default)]
    pub override_dims: BTreeMap<String, UnitDim>,
    pub at_mm: [f32; 3],
    pub rotate_deg: [f32; 3],
    pub line: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoardDecl {
    pub path: PathBuf,
    pub alias: String,
    pub at_mm: [f32; 3],
    pub heat_w: f32,
    pub auto_cutouts: bool,
    pub line: usize,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WireRouteDecl {
    pub name: String,
    pub from: String,
    pub to: String,
    pub gauge_awg: u8,
    pub min_bend_mm: f32,
    pub color: String,
    pub line: usize,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LatticeDecl {
    pub kind: String,
    pub target: String,
    pub cell_mm: f32,
    pub density_min: f32,
    pub density_max: f32,
    pub stress_graded: bool,
    pub skin_mm: f32,
    pub line: usize,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SketchEntity {
    pub kind: String,
    pub name: String,
    pub args: Vec<String>,
    pub line: usize,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SketchConstraint {
    pub kind: String,
    pub args: Vec<String>,
    pub line: usize,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SketchDecl {
    pub name: String,
    pub entities: Vec<SketchEntity>,
    pub constraints: Vec<SketchConstraint>,
    pub line: usize,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CamDecl {
    pub post: String,
    pub stock_margin_mm: f32,
    pub vise_jaw_mm: f32,
    pub line: usize,
}

#[derive(Default)]
pub(crate) struct Declarations {
    pub uses: Vec<UseDecl>,
    pub boards: Vec<BoardDecl>,
    pub wires: Vec<WireRouteDecl>,
    pub lattices: Vec<LatticeDecl>,
    pub sketches: Vec<SketchDecl>,
    pub cam_setup: Option<CamDecl>,
}

impl Declarations {
    pub fn any(&self) -> bool {
        !(self.uses.is_empty()
            && self.boards.is_empty()
            && self.wires.is_empty()
            && self.lattices.is_empty()
            && self.sketches.is_empty()
            && self.cam_setup.is_none())
    }
}

// Preserve newlines and offsets for the original parser, including nested blocks,
// quoted colors and semicolon-separated statements.
fn split<'a>(s: &'a str, separators: &str) -> Result<Vec<&'a str>, String> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut stack = Vec::new();
    let mut quotes = false;
    let mut escaped = false;
    for (i, c) in s.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        if quotes && c == '\\' {
            escaped = true;
            continue;
        }
        if c == '"' {
            quotes = !quotes;
            continue;
        }
        if quotes {
            continue;
        }
        match c {
            '(' => stack.push(')'),
            '{' => stack.push('}'),
            '[' => stack.push(']'),
            ')' | '}' | ']' => {
                if stack.pop() != Some(c) {
                    return Err(format!("unexpected '{c}'"));
                }
            }
            _ if stack.is_empty() && separators.contains(c) => {
                out.push(&s[start..i]);
                start = i + c.len_utf8();
            }
            _ => {}
        }
    }
    if quotes || !stack.is_empty() {
        return Err("unterminated quoted string or block".into());
    }
    out.push(&s[start..]);
    Ok(out)
}
fn quoted(s: &str) -> Result<(&str, &str), String> {
    let (value, tail) = s
        .trim()
        .strip_prefix('"')
        .and_then(|s| s.split_once('"'))
        .ok_or("expected a quoted name")?;
    if value.is_empty() {
        return Err("empty name".into());
    }
    Ok((value, tail.trim()))
}
fn alias(s: &str) -> Result<String, String> {
    let name = s.strip_prefix("as ").ok_or("expected 'as <alias>'")?.trim();
    if name.is_empty() || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return Err("invalid alias".into());
    }
    Ok(name.into())
}
fn block(s: &str) -> Result<(&str, &str), String> {
    s.strip_suffix('}')
        .and_then(|s| s.split_once('{'))
        .ok_or_else(|| "expected { ... }".into())
}
type Fields<'a> = BTreeMap<&'a str, &'a str>;
fn fields<'a>(entries: &[&'a str]) -> Result<Fields<'a>, String> {
    let mut map = Fields::new();
    for entry in entries.iter().filter(|s| !s.trim().is_empty()) {
        let (key, value) = entry.split_once(':').ok_or("expected key: value")?;
        if map.insert(key.trim(), value.trim()).is_some() {
            return Err(format!("duplicate field '{key}'"));
        }
    }
    Ok(map)
}
fn take<'a>(map: &mut Fields<'a>, key: &str) -> Result<&'a str, String> {
    map.remove(key).ok_or_else(|| format!("missing '{key}'"))
}
fn flag(map: &mut Fields<'_>, key: &str) -> Result<bool, String> {
    map.remove(key)
        .unwrap_or("false")
        .parse()
        .map_err(|_| format!("expected boolean for {key}"))
}

fn number(
    value: &str,
    dim: UnitDim,
    env: &UnitEnv,
    line: usize,
    bare: bool,
) -> Result<f32, String> {
    let q = eval_expr(value, env, line)?;
    if (q.dim == dim || (bare && q.dim == UnitDim::Scalar)) && q.value.is_finite() {
        Ok(q.value)
    } else {
        Err(format!("#UNIT! expected {} in '{value}'", dim.name()))
    }
}
fn vector(
    value: Option<&str>,
    dim: UnitDim,
    env: &UnitEnv,
    line: usize,
) -> Result<[f32; 3], String> {
    let Some(value) = value else {
        return Ok([0.; 3]);
    };
    let inner = value
        .strip_prefix('(')
        .and_then(|s| s.strip_suffix(')'))
        .ok_or("expected (x,y,z)")?;
    let mut result = [0.; 3];
    let components = split(inner, ",")?;
    if components.len() != 3 {
        return Err("expected three coordinates".into());
    }
    for (n, v) in result.iter_mut().zip(components) {
        *n = number(v.trim(), dim, env, line, true)?;
    }
    Ok(result)
}

fn sketch(s: &str, line: usize) -> Result<SketchDecl, String> {
    let (name, tail) = quoted(s)?;
    let (header, body) = block(tail)?;
    if !header.trim().is_empty() {
        return Err("unexpected sketch header".into());
    }
    let mut sketch = SketchDecl {
        name: name.into(),
        entities: vec![],
        constraints: vec![],
        line,
    };
    let mut row = line;
    let mut offset = 0;
    for clause in split(body, ";\n")? {
        let text = clause.trim();
        let loc = row;
        offset += clause.len();
        row +=
            clause.matches('\n').count() + usize::from(body.as_bytes().get(offset) == Some(&b'\n'));
        offset += 1;
        if text.is_empty() {
            continue;
        }
        let text = text.strip_prefix("constraint ").unwrap_or(text);
        let (binding, text) = match text.split_once('=') {
            Some((lhs, rhs)) if !lhs.trim().contains([' ', '(']) => (Some(lhs.trim()), rhs.trim()),
            _ => (None, text),
        };
        let k = text.find([' ', '(', '\t']).unwrap_or(text.len());
        let kind = &text[..k];
        let tail = text[k..].trim();
        let entity = matches!(kind, "point" | "line" | "circle" | "arc");
        let (id, tail) = if entity && binding.is_none() {
            let end = tail
                .find([' ', ':', '(', '=', '\t', ','])
                .unwrap_or(tail.len());
            (
                &tail[..end],
                tail[end..].trim_start_matches([' ', ':', '=', ',', '\t']),
            )
        } else {
            (binding.unwrap_or(""), tail)
        };
        let body = tail
            .strip_prefix('(')
            .and_then(|v| v.strip_suffix(')'))
            .filter(|_| split(tail, ",").is_ok_and(|v| v.len() == 1))
            .unwrap_or(tail);
        let args: Vec<String> = split(body, ",")?
            .into_iter()
            .map(|a| a.trim().to_string())
            .collect();
        if args.iter().any(String::is_empty) {
            return Err(format!("missing arguments for {kind}"));
        }
        if entity {
            if id.is_empty() || sketch.entities.iter().any(|e| e.name == id) {
                return Err(format!("missing or duplicate sketch entity '{id}'"));
            }
            sketch.entities.push(SketchEntity {
                kind: kind.into(),
                name: id.into(),
                args,
                line: loc,
            });
        } else if matches!(
            kind,
            "tangent"
                | "concentric"
                | "parallel"
                | "perpendicular"
                | "equal"
                | "symmetric"
                | "distance"
                | "radius"
                | "angle"
                | "fixed"
                | "horizontal"
                | "vertical"
                | "coincident"
                | "point_on_line"
        ) {
            sketch.constraints.push(SketchConstraint {
                kind: kind.into(),
                args,
                line: loc,
            });
        } else {
            return Err(format!("unknown sketch clause '{kind}'"));
        }
    }
    Ok(sketch)
}

fn declaration(s: &str, line: usize, env: &UnitEnv, out: &mut Declarations) -> Result<(), String> {
    let length = |v: &str| number(v, UnitDim::Length, env, line, false);
    if let Some(rest) = s.strip_prefix("sketch ") {
        out.sketches.push(sketch(rest, line)?);
        return Ok(());
    }
    if let Some(rest) = s.strip_prefix("use pack ") {
        let (id, tail) = quoted(rest)?;
        if !tail.is_empty() {
            return Err("unexpected pack arguments".into());
        }
        out.uses.push(UseDecl {
            target: UseTarget::Pack(id.into()),
            alias: String::new(),
            at_mm: [0.; 3],
            rotate_deg: [0.; 3],
            overrides: BTreeMap::new(),
            override_dims: BTreeMap::new(),
            line,
        });
        return Ok(());
    }
    let entries = split(s, ",")?;
    let head = entries[0].trim();
    let mut args = fields(&entries[1..])?;
    if let Some(v) = head.strip_prefix("use ") {
        let (path, tail) = quoted(v)?;
        let target = if path.starts_with("std/") {
            UseTarget::Std(path.into())
        } else if path.ends_with(".parts") {
            UseTarget::File(path.into())
        } else {
            UseTarget::PackItem(path.into())
        };
        let at_mm = vector(args.remove("at"), UnitDim::Length, env, line)?;
        let rotate_deg = vector(args.remove("rotate"), UnitDim::Angle, env, line)?;
        let mut overrides = BTreeMap::new();
        let mut override_dims = BTreeMap::new();
        for (k, v) in args {
            let val = if matches!(target, UseTarget::File(_)) {
                let q = eval_expr(v, env, line)?;
                if !q.value.is_finite() {
                    return Err(format!("#UNIT! invalid override {k}"));
                }
                override_dims.insert(k.to_owned(), q.dim);
                q.value
            } else if k == "size" {
                number(
                    v.trim_matches('"').trim_start_matches('M'),
                    UnitDim::Scalar,
                    env,
                    line,
                    false,
                )?
            } else {
                length(v)?
            };
            overrides.insert(k.to_string(), val);
        }
        out.uses.push(UseDecl {
            target,
            alias: alias(tail)?,
            overrides,
            override_dims,
            at_mm,
            rotate_deg,
            line,
        });
        return Ok(());
    } else if let Some(v) = head.strip_prefix("board ") {
        let (path, tail) = quoted(v)?;
        let heat_w = number(
            args.remove("heat").unwrap_or("0 W"),
            UnitDim::Power,
            env,
            line,
            false,
        )?;
        if heat_w < 0. {
            return Err("negative board heat".into());
        }
        out.boards.push(BoardDecl {
            path: path.into(),
            alias: alias(tail)?,
            at_mm: vector(args.remove("at"), UnitDim::Length, env, line)?,
            heat_w,
            auto_cutouts: flag(&mut args, "auto_cutouts")?,
            line,
        });
    } else if let Some(v) = head.strip_prefix("route wire ") {
        let (name, tail) = quoted(v)?;
        let (from, to) = tail
            .strip_prefix("from ")
            .and_then(|v| v.split_once(" to "))
            .ok_or("expected from ... to ...")?;
        let gauge_awg = take(&mut args, "gauge")?
            .strip_suffix("AWG")
            .ok_or("#UNIT! expected AWG")?
            .trim()
            .parse::<u8>()
            .map_err(|_| "invalid AWG")?;
        let min_bend_mm = length(take(&mut args, "min_bend")?)?;
        let color = ast::parse_quoted_or_raw(args.remove("color").unwrap_or("#333333"));
        if from.trim().is_empty()
            || to.trim().is_empty()
            || min_bend_mm <= 0.
            || gauge_awg > 40
            || !color
                .strip_prefix('#')
                .is_some_and(|s| s.len() == 6 && s.chars().all(|c| c.is_ascii_hexdigit()))
        {
            return Err("invalid wire route".into());
        }
        out.wires.push(WireRouteDecl {
            name: name.into(),
            from: from.trim().into(),
            to: to.trim().into(),
            gauge_awg,
            min_bend_mm,
            color,
            line,
        });
    } else if let Some(v) = head.strip_prefix("lattice ") {
        let (kind, target) = v
            .split_once(" in ")
            .ok_or("expected lattice <kind> in <part>")?;
        if !matches!(kind, "gyroid" | "schwarz_p" | "diamond") || target.trim().is_empty() {
            return Err("invalid lattice kind or target".into());
        }
        let density = take(&mut args, "density")?;
        let (lo, hi) = density.split_once("..").unwrap_or((density, density));
        let density_min = number(lo, UnitDim::Scalar, env, line, false)?;
        let density_max = number(hi, UnitDim::Scalar, env, line, false)?;
        let cell_mm = length(take(&mut args, "cell")?)?;
        let skin_mm = length(args.remove("skin").unwrap_or("0 mm"))?;
        if !(0.0..=1.).contains(&density_min)
            || !(density_min..=1.).contains(&density_max)
            || cell_mm <= 0.
            || skin_mm < 0.
        {
            return Err("invalid lattice dimensions or density".into());
        }
        out.lattices.push(LatticeDecl {
            kind: kind.into(),
            target: target.trim().into(),
            cell_mm,
            density_min,
            density_max,
            stress_graded: flag(&mut args, "stress_graded")?,
            skin_mm,
            line,
        });
    } else if let Some(v) = head.strip_prefix("cam") {
        let (header, body) = block(v)?;
        if !header.trim().is_empty() || out.cam_setup.is_some() {
            return Err("unexpected or duplicate cam header".into());
        }
        args = fields(&split(body, ",;\n")?)?;
        let post = ast::parse_quoted_or_raw(take(&mut args, "post")?);
        if !matches!(post.as_str(), "grbl" | "linuxcnc" | "haas" | "fanuc") {
            return Err("unknown CAM post".into());
        }
        let stock_margin_mm = length(args.remove("stock_margin").unwrap_or("0 mm"))?;
        let vise_jaw_mm = length(args.remove("vise_jaw").unwrap_or("0 mm"))?;
        if stock_margin_mm < 0. || vise_jaw_mm < 0. {
            return Err("negative CAM dimension".into());
        }
        out.cam_setup = Some(CamDecl {
            post,
            stock_margin_mm,
            vise_jaw_mm,
            line,
        });
    }
    if let Some(k) = args.keys().next() {
        return Err(format!("unknown field '{k}'"));
    }
    Ok(())
}

pub(crate) fn parse(
    source: &str,
    pd: bool,
    overrides: &BTreeMap<String, f32>,
) -> Result<(ast::PartsProgram, Declarations), String> {
    let mut decls = Declarations::default();
    let keywords = [
        "use \"",
        "use pack ",
        "board ",
        "route wire ",
        "lattice ",
        "cam ",
        "cam{",
        "must keep bend_radius ",
        "must keep creepage ",
        "must pass cam",
        "must avoid gouge",
        "sketch ",
        "part \"",
    ];
    if !keywords.iter().any(|k| source.contains(k)) {
        return Ok((ast::parse_program(source, pd)?, decls));
    }
    let clean = source
        .lines()
        .map(ast::strip_line_comment)
        .collect::<Vec<_>>()
        .join("\n");
    let mut core = String::new();
    let mut extra = Vec::new();
    let mut offset = 0;
    let mut line = 1;
    for span in split(&clean, ";\n")? {
        let text = span.trim();
        if let Some(title) = text.strip_prefix("part \"").filter(|_| !text.contains('{')) {
            core.push_str(&format!("name = \"{title}"));
        } else if keywords.iter().any(|k| text.starts_with(k))
            && !text.starts_with("part ")
            && !text.starts_with("must ")
        {
            extra.push((text, line));
            core.push_str(&"\n".repeat(span.matches('\n').count()));
        } else {
            core.push_str(span);
        }
        offset += span.len();
        line += span.matches('\n').count();
        if let Some(&sep) = clean.as_bytes().get(offset) {
            core.push(sep as char);
            line += usize::from(sep == b'\n');
            offset += 1;
        }
    }
    let mut prog = ast::parse_program(&core, pd)?;
    let env = eval::build_unit_env(&prog, overrides)?;
    let mut names: BTreeSet<_> = prog
        .parts
        .iter()
        .map(|p| p.name.clone())
        .chain(prog.imports.iter().map(|i| i.name.clone()))
        .chain(prog.bought.iter().map(|b| b.name.clone()))
        .collect();
    for (s, line) in extra {
        declaration(s, line, &env, &mut decls).map_err(|e| format!("line {line}: {e}"))?;
    }
    for (name, line) in decls
        .uses
        .iter()
        .map(|u| (&u.alias, u.line))
        .chain(decls.boards.iter().map(|b| (&b.alias, b.line)))
    {
        if !name.is_empty() && !names.insert(name.clone()) {
            return Err(format!("#REF! line {line}: duplicate alias '{name}'"));
        }
    }
    for rule in &mut prog.must_rules {
        if let Some(value) = rule
            .raw
            .strip_prefix("must keep bend_radius above ")
            .or_else(|| rule.raw.strip_prefix("must keep creepage above "))
        {
            if let Err(e) = number(value, UnitDim::Length, &env, rule.line, false) {
                prog.unit_errors.push(format!("line {}: {e}", rule.line));
            }
            rule.summary = rule.raw[5..].into();
        } else if matches!(rule.raw.as_str(), "must pass cam" | "must avoid gouge") {
            rule.summary = rule.raw[5..].into();
        }
    }
    Ok((prog, decls))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HardwarePackManifest {
    pub name: String,
    pub version: String,
    pub items: Vec<HardwarePackItem>,
    pub content_fnv64: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HardwarePackItem {
    pub name: String,
    pub sku: String,
    pub model: Option<String>,
    pub unit_cost_eur: Option<f32>,
}
#[derive(Debug, Clone)]
pub struct ResolvedProject {
    pub doc: PartDoc,
    pub mesh: SceneMesh,
    pub packs: Vec<HardwarePackManifest>,
    /// Retain the original metadata and source coordinates at every module boundary.
    pub modules: BTreeMap<String, PartDoc>,
}

fn read_toml(src: &str) -> Result<DocumentMut, String> {
    src.parse::<DocumentMut>()
        .map_err(|e| format!("invalid TOML: {e}"))
}
fn string<'a>(table: &'a dyn toml_edit::TableLike, key: &str) -> Option<&'a str> {
    table
        .get(key)
        .and_then(Item::as_str)
        .filter(|s| !s.trim().is_empty())
}

/// Accept `[pack]` or top-level identity and `[[items]]` entries. The content digest
/// covers the original manifest bytes, including whitespace, like `parts.lock/v1`.
/// Add `[packs]` with `"vendor/name@version" = "<content_fnv64>"` in the
/// project lockfile to require a matching digest for every imported pack.
pub fn parse_pack_toml(src: &str) -> Result<HardwarePackManifest, String> {
    let doc = read_toml(src)?;
    let pack = doc
        .get("pack")
        .and_then(Item::as_table)
        .unwrap_or(doc.as_table());
    let name = string(pack, "name")
        .or_else(|| string(pack, "id"))
        .ok_or("missing pack name")?;
    let version = string(pack, "version").ok_or("missing pack version")?;
    let mut items = Vec::new();
    let mut names = BTreeSet::new();
    if let Some(entries) = doc
        .get("items")
        .or_else(|| doc.get("hardware"))
        .or_else(|| doc.get("parts"))
    {
        for t in entries.as_array_of_tables().ok_or("expected [[items]]")? {
            let sku = string(t, "sku")
                .or_else(|| string(t, "name"))
                .ok_or("missing item sku")?;
            let label = string(t, "name").or_else(|| string(t, "id")).unwrap_or(sku);
            if !names.insert(label) {
                return Err(format!("duplicate pack item {label}"));
            }
            let model = string(t, "model")
                .or_else(|| string(t, "std"))
                .or_else(|| string(t, "spec"))
                .or_else(|| sku.starts_with("std/").then_some(sku))
                .map(str::to_string);
            let unit_cost_eur = t
                .get("unit_cost_eur")
                .map(|v| {
                    v.as_float()
                        .or_else(|| v.as_integer().map(|n| n as f64))
                        .map(|n| n as f32)
                        .filter(|n| n.is_finite() && *n >= 0.)
                        .ok_or("invalid unit_cost_eur")
                })
                .transpose()?;
            items.push(HardwarePackItem {
                name: label.into(),
                sku: sku.into(),
                model,
                unit_cost_eur,
            });
        }
    }
    let mut h = FnvHasher::new();
    h.write_bytes(src.as_bytes());
    Ok(HardwarePackManifest {
        name: name.into(),
        version: version.into(),
        items,
        content_fnv64: format!("{:016x}", h.finish()),
    })
}
fn read(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn load_pack(id: &str, dir: &Path, project: &Path) -> Result<HardwarePackManifest, String> {
    let (name, version) = id.rsplit_once('@').ok_or("expected pack name@version")?;
    let valid = |s: &str| {
        !s.is_empty()
            && s != "."
            && s != ".."
            && s.chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_'))
    };
    if !valid(version) || !name.split('/').all(valid) {
        return Err(format!("invalid pack id '{id}'"));
    }
    let mut roots = vec![dir.to_owned(), dir.join("packs"), project.join("packs")];
    if let Some(home) = std::env::var_os("HOME") {
        roots.push(PathBuf::from(home).join(".parts/packs"));
    }
    let mut paths = Vec::new();
    for root in roots {
        for stem in [id.into(), format!("{name}/{version}"), name.to_owned()] {
            paths.push(root.join(format!("{stem}.pack.toml")));
            paths.push(root.join(&stem).join(".pack.toml"));
            paths.push(root.join(stem).join("pack.toml"));
        }
    }
    paths.push(dir.join(".pack.toml"));
    let path = paths
        .iter()
        .find(|p| p.is_file())
        .ok_or_else(|| format!("#REF! offline pack '{id}' not found"))?;
    let pack = parse_pack_toml(&read(path)?)?;
    if pack.name != name || pack.version != version {
        return Err(format!("#STALE! {} does not match {id}", path.display()));
    }
    let lock = project.join("parts.lock");
    if lock.is_file() {
        let doc = read_toml(&read(&lock)?)?;
        if let Some(pins) = doc.get("packs") {
            let digest = if let Some(t) = pins.as_table() {
                string(t, id)
            } else if let Some(array) = pins.as_array_of_tables() {
                array
                    .iter()
                    .find(|t| {
                        string(*t, "id") == Some(id)
                            || (string(*t, "name") == Some(name)
                                && string(*t, "version") == Some(version))
                    })
                    .and_then(|t| string(t, "content_fnv64").or_else(|| string(t, "fnv64")))
            } else {
                None
            };
            if digest != Some(&pack.content_fnv64) {
                return Err(format!(
                    "#STALE! missing or mismatched parts.lock digest for {id}"
                ));
            }
        }
    }
    Ok(pack)
}

fn place(mesh: &mut SceneMesh, u: &UseDecl) {
    let [rx, ry, rz] = u.rotate_deg.map(|a| a.to_radians().sin_cos());
    let rotate = |p: Vec3| {
        let y = rx.1 * p.y - rx.0 * p.z;
        let z = rx.0 * p.y + rx.1 * p.z;
        let x = ry.1 * p.x + ry.0 * z;
        Vec3::new(
            rz.1 * x - rz.0 * y,
            rz.0 * x + rz.1 * y,
            ry.1 * z - ry.0 * p.x,
        )
    };
    let point = |p: Vec3| rotate(p).add(Vec3::from_array(u.at_mm));
    let overhang = |n: Vec3, p: Vec3| {
        if n.z < -0.01 && p.z > 0.25 {
            (-n.z).min(1.).asin().to_degrees()
        } else {
            0.
        }
    };
    let mut bounds = BTreeMap::<u32, Aabb>::new();
    mesh.bounds = Aabb::EMPTY;
    for v in &mut mesh.vertices {
        let p = point(Vec3::from_array(v.pos));
        let n = rotate(Vec3::from_array(v.normal));
        v.pos = p.to_array();
        v.normal = n.to_array();
        v.overhang_deg = overhang(n, p);
        bounds
            .entry(v.part_id)
            .or_insert(Aabb::EMPTY)
            .include_point(p);
        mesh.bounds.include_point(p);
    }
    for p in &mut mesh.parts {
        p.name = format!("{}.{}", u.alias, p.name);
        p.explode_dir = rotate(p.explode_dir);
        if let Some(b) = bounds.get(&p.part_id) {
            p.bounds = *b;
        }
    }
    for f in &mut mesh.faces {
        f.part_name = format!("{}.{}", u.alias, f.part_name);
        f.path = format!("{}.{}", u.alias, f.path);
        f.centroid = point(f.centroid);
        f.normal = rotate(f.normal);
        f.overhang_deg = overhang(f.normal, f.centroid);
        if let SurfaceKind::Cylinder { axis, .. } | SurfaceKind::Torus { axis, .. } = &mut f.kind {
            *axis = rotate(*axis);
        }
    }
    for e in &mut mesh.edges {
        e.a = point(Vec3::from_array(e.a)).to_array();
        e.b = point(Vec3::from_array(e.b)).to_array();
    }
}

pub fn resolve_project_imports(root_path: &Path, doc: &PartDoc) -> Result<ResolvedProject, String> {
    resolve(root_path, doc, &doc.current_params(), 0.)
}
pub(crate) fn resolve(
    path: &Path,
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    angle: f32,
) -> Result<ResolvedProject, String> {
    let mut params = doc.current_params();
    params.extend(overrides.clone());
    let mut root = doc.clone();
    root.source_path = Some(path.into());
    let base = path.parent().unwrap_or(Path::new("."));
    assemble(root, base, &params, angle, &mut Vec::new())
}

fn assemble(
    mut doc: PartDoc,
    project: &Path,
    params: &BTreeMap<String, f32>,
    angle: f32,
    stack: &mut Vec<PathBuf>,
) -> Result<ResolvedProject, String> {
    let path = doc.source_path.clone().ok_or("missing source path")?;
    let id = path.canonicalize().unwrap_or_else(|_| path.clone());
    if stack.contains(&id) {
        return Err(format!(
            "#CYCLE! recursive use of {} via {:?}",
            path.display(),
            stack
        ));
    }
    if stack.len() >= 128 {
        return Err("module nesting exceeds 128".into());
    }
    stack.push(id);
    let dir = path.parent().unwrap_or(Path::new("."));
    for p in &mut doc.params {
        if let Some(&v) = params.get(&p.name) {
            p.value = v;
        }
    }
    let mut meshes = vec![crate::build_local_scene(&doc, params, angle)?];
    let mut modules = BTreeMap::new();
    let mut packs = Vec::new();
    let pd = crate::is_partdown_source(&doc.source, Some(&path));
    let (_, decls) = parse(&doc.source, pd, params)?;
    doc.uses = decls.uses;
    doc.boards = decls.boards;
    doc.wires = decls.wires;
    doc.lattices = decls.lattices;
    doc.sketches = decls.sketches;
    doc.cam_setup = decls.cam_setup;
    // Refresh generated metadata on a rebuild, including when given a previously resolved document.
    for u in &doc.uses {
        if u.alias.is_empty() {
            continue;
        }
        let prefix = format!("{}.", u.alias);
        doc.bought
            .retain(|b| b.name != u.alias && !b.name.starts_with(&prefix));
        doc.params.retain(|p| !p.name.starts_with(&prefix));
        doc.face_source_lines.retain(|k, _| !k.starts_with(&prefix));
    }
    for u in &doc.uses {
        if let UseTarget::Pack(id) = &u.target {
            packs.push(load_pack(id, dir, project)?);
        }
    }
    let local_count = packs.len();
    for u in &doc.uses {
        let prefix = format!("{}.", u.alias);
        let mut values = u.overrides.clone();
        for (key, v) in params {
            if let Some(local) = key.strip_prefix(&prefix) {
                values.insert(local.to_owned(), *v);
            }
        }
        let mut item = None;
        let name = match &u.target {
            UseTarget::Pack(_) => continue,
            UseTarget::Std(s) => s,
            UseTarget::PackItem(key) => {
                let mut candidates = packs[..local_count].iter().flat_map(|p| {
                    p.items
                        .iter()
                        .filter(move |i| i.sku == *key || format!("{}/{}", p.name, i.name) == *key)
                });
                let found = candidates
                    .next()
                    .ok_or_else(|| format!("#REF! unknown pack item {key}"))?;
                if candidates.next().is_some() {
                    return Err(format!("#REF! ambiguous pack item {key}"));
                }
                item = Some(found);
                found
                    .model
                    .as_ref()
                    .ok_or_else(|| format!("#SOLID! missing standard model for {key}"))?
            }
            UseTarget::File(file) => {
                let subpath = dir.join(file);
                let child = parse_parts(&read(&subpath)?, Some(&subpath))?;
                for (k, v) in &u.overrides {
                    let p = child
                        .params
                        .iter()
                        .find(|p| p.name == *k)
                        .ok_or_else(|| format!("#REF! unknown parameter {prefix}{k}"))?;
                    let (dim, factor) = crate::units::parse_unit_token(&p.unit)
                        .ok_or_else(|| format!("#UNIT! unknown unit {}", p.unit))?;
                    if u.override_dims.get(k) != Some(&dim) {
                        return Err(format!("#UNIT! expected {} for {prefix}{k}", dim.name()));
                    }
                    if !params.contains_key(&format!("{prefix}{k}")) {
                        values.insert(k.clone(), *v / factor);
                    }
                }
                let mut sub = assemble(child, project, &values, angle, stack)?;
                place(&mut sub.mesh, u);
                meshes.push(sub.mesh);
                packs.extend(sub.packs);
                modules.extend(
                    sub.modules
                        .into_iter()
                        .map(|(key, v)| (format!("{prefix}{key}"), v)),
                );
                doc.params
                    .extend(sub.doc.params.iter().cloned().map(|mut p| {
                        p.name.insert_str(0, &prefix);
                        p
                    }));
                doc.bought
                    .extend(sub.doc.bought.iter().cloned().map(|mut b| {
                        b.name.insert_str(0, &prefix);
                        b
                    }));
                doc.face_source_lines.extend(
                    sub.doc
                        .face_source_lines
                        .iter()
                        .map(|(key, line)| (format!("{prefix}{key}"), *line)),
                );
                doc.unit_errors.extend(
                    sub.doc
                        .unit_errors
                        .iter()
                        .map(|e| format!("{}: {e}", u.alias)),
                );
                doc.ref_errors.extend(
                    sub.doc
                        .ref_errors
                        .iter()
                        .map(|e| format!("{}: {e}", u.alias)),
                );
                modules.insert(u.alias.clone(), sub.doc);
                continue;
            }
        };
        let (mut solid, spec) =
            resolve_std_part(name, &values).map_err(|e| format!("line {}: {e}", u.line))?;
        let sku = item.map(|i| i.sku.clone()).unwrap_or(spec.sku);
        solid.kind = parts_geom::PartKind::Bought { sku: sku.clone() };
        solid.name = u.alias.clone();
        for f in &mut solid.faces {
            f.path = f.path.replacen(name, &u.alias, 1);
            doc.face_source_lines.insert(f.path.clone(), u.line);
        }
        let [rx, ry, rz] = u.rotate_deg;
        let [x, y, z] = u.at_mm;
        let mut mesh = solid
            .rotate_xyz(rx, ry, rz)
            .translate(x, y, z)
            .tessellate(0.03);
        mesh.parts[0].mass_g = spec.mass_g;
        mesh.total_mass_g = spec.mass_g;
        meshes.push(mesh);
        doc.bought.push(BoughtSku {
            name: u.alias.clone(),
            sku,
            label: name.into(),
            qty: 1,
            unit_cost_eur: item
                .and_then(|i| i.unit_cost_eur)
                .unwrap_or(spec.unit_cost_eur),
            line: u.line,
        });
    }
    stack.pop();
    for b in &doc.boards {
        register_board_face_source_lines(&mut doc.face_source_lines, &b.alias, b.line);
    }
    let merged = eval::merge_scene_meshes(&doc.title, &meshes);
    let mesh = augment_scene_with_v3_decls(&doc, Some(dir), merged);
    Ok(ResolvedProject {
        doc,
        mesh,
        packs,
        modules,
    })
}

// ============================================================================
// v3.0 Wave 2A Engine Wiring: KiCad ECAD, Wire Harness, TPMS Lattices & 2D Sketches
// ============================================================================

pub(crate) fn register_board_face_source_lines(
    map: &mut BTreeMap<String, usize>,
    alias: &str,
    line: usize,
) {
    for suffix in [
        "top", "bottom", "edge", "soc", "usb_c", "vin", "jst", "mount[0]", "mount[1]", "mount[2]",
        "mount[3]",
    ] {
        map.entry(format!("{alias}.{suffix}")).or_insert(line);
    }
}

/// Load and parse every `board "..." as <alias>` declaration in `doc`.
///
/// Resolves `.kicad_pcb` files relative to `base_dir` (or `doc.source_path`'s parent directory),
/// falling back cleanly to the built-in FOC controller KiCad 8 PCB when the path starts with
/// `builtin:`, ends with `foc-controller.kicad_pcb`, or the referenced file is absent in
/// string-only `build_scene` calls.
pub fn load_doc_boards(doc: &PartDoc, base_dir: Option<&Path>) -> Vec<(String, KicadBoard, Vec3)> {
    let eff_base = base_dir.or_else(|| doc.source_path.as_deref().and_then(Path::parent));
    let mut out = Vec::with_capacity(doc.boards.len());

    for decl in &doc.boards {
        let path_str = decl.path.to_string_lossy();
        let raw_pcb: String = if path_str.starts_with("builtin:") {
            sample_foc_controller_kicad_pcb()
        } else {
            let candidate = if decl.path.is_absolute() && decl.path.is_file() {
                Some(decl.path.clone())
            } else if let Some(dir) = eff_base {
                let joined = dir.join(&decl.path);
                if joined.is_file() {
                    Some(joined)
                } else if decl.path.is_file() {
                    Some(decl.path.clone())
                } else {
                    None
                }
            } else if decl.path.is_file() {
                Some(decl.path.clone())
            } else {
                None
            };

            match candidate.and_then(|p| fs::read_to_string(p).ok()) {
                Some(contents) => contents,
                None => sample_foc_controller_kicad_pcb(),
            }
        };

        let mut board = match parse_kicad_pcb(&raw_pcb) {
            Ok(b) => b,
            Err(_) => {
                if path_str.ends_with("foc-controller.kicad_pcb")
                    || path_str.starts_with("builtin:")
                {
                    match parse_kicad_pcb(&sample_foc_controller_kicad_pcb()) {
                        Ok(b) => b,
                        Err(_) => continue,
                    }
                } else {
                    continue;
                }
            }
        };

        if decl.heat_w > 0.0 && board.thermal_sources.is_empty() {
            board.thermal_sources.push(ThermalSourceSite {
                refdes: decl.alias.to_ascii_uppercase(),
                value: "Board Thermal Load".into(),
                position: Vec3::new(0.0, 0.0, board.thickness_mm + 1.0),
                footprint_area_mm2: (board.width_mm * board.height_mm * 0.15).max(16.0),
                power_watts: decl.heat_w,
                side: BoardSide::Front,
            });
        }

        out.push((decl.alias.clone(), board, Vec3::from_array(decl.at_mm)));
    }

    out
}

fn build_board_mesh_for_alias(alias: &str, board: &KicadBoard, origin: Vec3) -> SceneMesh {
    let mut mesh = build_kicad_board_scene(board, origin);
    if alias == "pcb" {
        return mesh;
    }

    let remap_part = |name: &str| -> String {
        if name == "pcb" {
            alias.to_string()
        } else if let Some(rest) = name.strip_prefix("pcb_") {
            format!("{alias}_{rest}")
        } else {
            format!("{alias}.{name}")
        }
    };

    let remap_face = |path: &str| -> String {
        if path == "pcb" {
            alias.to_string()
        } else if let Some(rest) = path.strip_prefix("pcb.") {
            format!("{alias}.{rest}")
        } else if let Some(rest) = path.strip_prefix("pcb_") {
            format!("{alias}_{rest}")
        } else if path.starts_with(&format!("{alias}.")) {
            path.to_string()
        } else {
            format!("{alias}.{path}")
        }
    };

    for p in &mut mesh.parts {
        p.name = remap_part(&p.name);
    }
    for f in &mut mesh.faces {
        f.part_name = remap_part(&f.part_name);
        f.path = remap_face(&f.path);
    }
    mesh
}

fn is_wire_part(p: &parts_geom::PartInstance) -> bool {
    if p.name.starts_with("wire_") {
        return true;
    }
    matches!(
        &p.kind,
        PartKind::Bought { sku } if sku.starts_with("WIRE-AWG")
    )
}

fn filter_scene_parts(
    mesh: &SceneMesh,
    keep: impl Fn(&parts_geom::PartInstance) -> bool,
) -> SceneMesh {
    let kept_ids: BTreeSet<u32> = mesh
        .parts
        .iter()
        .filter(|p| keep(p))
        .map(|p| p.part_id)
        .collect();

    if kept_ids.len() == mesh.parts.len() {
        return mesh.clone();
    }

    let mut out = SceneMesh {
        name: mesh.name.clone(),
        parts: Vec::new(),
        faces: Vec::new(),
        vertices: Vec::new(),
        indices: Vec::new(),
        edges: Vec::new(),
        bounds: Aabb::EMPTY,
        total_mass_g: 0.0,
        watertight: true,
    };

    let mut part_map = BTreeMap::<u32, u32>::new();
    let mut face_map = BTreeMap::<u32, u32>::new();
    let mut next_pid = 0u32;
    let mut next_fid = 0u32;

    for p in &mesh.parts {
        if !kept_ids.contains(&p.part_id) {
            continue;
        }
        let np = next_pid;
        next_pid += 1;
        part_map.insert(p.part_id, np);
        let mut pc = p.clone();
        pc.part_id = np;
        out.bounds.include_aabb(pc.bounds);
        out.total_mass_g += pc.mass_g;
        out.watertight &= pc.watertight;
        out.parts.push(pc);
    }

    for f in &mesh.faces {
        let Some(&np) = part_map.get(&f.part_id) else {
            continue;
        };
        let nf = next_fid;
        next_fid += 1;
        face_map.insert(f.face_id, nf);
        let mut fc = f.clone();
        fc.face_id = nf;
        fc.part_id = np;
        out.faces.push(fc);
    }

    let mut vert_remap = vec![u32::MAX; mesh.vertices.len()];
    for tri in mesh.indices.as_chunks::<3>().0 {
        let i0 = tri[0] as usize;
        if i0 >= mesh.vertices.len() {
            continue;
        }
        let pid = mesh.vertices[i0].part_id;
        let Some(&np) = part_map.get(&pid) else {
            continue;
        };
        for &orig_idx in tri {
            let u = orig_idx as usize;
            let mapped = if vert_remap[u] != u32::MAX {
                vert_remap[u]
            } else {
                let mut v = mesh.vertices[u];
                v.part_id = np;
                if let Some(&nf) = face_map.get(&v.face_id) {
                    v.face_id = nf;
                }
                let nv = out.vertices.len() as u32;
                out.vertices.push(v);
                vert_remap[u] = nv;
                nv
            };
            out.indices.push(mapped);
        }
    }

    for e in &mesh.edges {
        let Some(&np) = part_map.get(&e.part_id) else {
            continue;
        };
        let mut ec = *e;
        ec.part_id = np;
        if let Some(&nf) = face_map.get(&e.face_id) {
            ec.face_id = nf;
        }
        out.edges.push(ec);
    }

    if out.parts.is_empty() {
        out.watertight = false;
    }
    out
}

fn parse_wire_hex_color(hex: &str) -> [f32; 3] {
    let h = hex.trim().trim_start_matches('#');
    if h.len() == 6
        && let (Ok(r), Ok(g), Ok(b)) = (
            u8::from_str_radix(&h[0..2], 16),
            u8::from_str_radix(&h[2..4], 16),
            u8::from_str_radix(&h[4..6], 16),
        )
    {
        return [r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0];
    }
    [0.24, 0.26, 0.30]
}

fn normalize_or(v: Vec3, fallback: Vec3) -> Vec3 {
    if v.len_sq() > 1e-8 {
        v.normalize()
    } else {
        fallback
    }
}

fn resolve_pcb_edge_port_anchor(
    face: &parts_geom::FaceMeta,
    mesh: &SceneMesh,
) -> Option<(Vec3, Vec3)> {
    let fl = face.path.to_ascii_lowercase();
    let is_edge_port = fl.ends_with(".vin")
        || fl.ends_with(".xt30")
        || fl.ends_with(".xt60")
        || fl.ends_with(".jst")
        || fl.ends_with(".usb_c")
        || fl.ends_with(".usbc")
        || fl.ends_with(".can");
    if !is_edge_port {
        return None;
    }

    let conn_part = mesh.parts.iter().find(|p| p.part_id == face.part_id)?;
    let cb = conn_part.bounds;
    if !cb.is_valid() {
        return None;
    }
    let cc = cb.center();

    // Locate the parent FR4 PCB substrate for this alias (e.g. "ctrl" for "ctrl.vin")
    let prefix = fl.split('.').next().unwrap_or("");
    let pcb_bounds = mesh
        .parts
        .iter()
        .find(|p| {
            p.name.eq_ignore_ascii_case(prefix)
                || (p.material.eq_ignore_ascii_case("FR4")
                    && p.bounds.is_valid()
                    && cc.x >= p.bounds.min.x - 5.0
                    && cc.x <= p.bounds.max.x + 5.0
                    && cc.y >= p.bounds.min.y - 5.0
                    && cc.y <= p.bounds.max.y + 5.0)
        })
        .map(|p| p.bounds)
        .filter(Aabb::is_valid)?;

    // Determine nearest perimeter edge of the PCB for horizontal right-angle port exit
    let d_neg_x = (cc.x - pcb_bounds.min.x).abs();
    let d_pos_x = (pcb_bounds.max.x - cc.x).abs();
    let d_neg_y = (cc.y - pcb_bounds.min.y).abs();
    let d_pos_y = (pcb_bounds.max.y - cc.y).abs();

    if d_neg_x <= d_pos_x && d_neg_x <= d_neg_y && d_neg_x <= d_pos_y {
        Some((
            Vec3::new(cb.min.x.min(pcb_bounds.min.x), cc.y, cc.z),
            Vec3::new(-1.0, 0.0, 0.0),
        ))
    } else if d_pos_x <= d_neg_y && d_pos_x <= d_pos_y {
        Some((
            Vec3::new(cb.max.x.max(pcb_bounds.max.x), cc.y, cc.z),
            Vec3::X,
        ))
    } else if d_neg_y <= d_pos_y {
        Some((
            Vec3::new(cc.x, cb.min.y.min(pcb_bounds.min.y), cc.z),
            Vec3::new(0.0, -1.0, 0.0),
        ))
    } else {
        Some((
            Vec3::new(cc.x, cb.max.y.max(pcb_bounds.max.y), cc.z),
            Vec3::Y,
        ))
    }
}

fn resolve_scene_anchor(
    label: &str,
    mesh: &SceneMesh,
    peer_hint: Option<Vec3>,
) -> Option<(Vec3, Vec3)> {
    // 1. Exact face path match (preferring true horizontal mating exit for PCB edge connectors)
    if let Some(face) = mesh.face_by_path(label) {
        if let Some(edge_anchor) = resolve_pcb_edge_port_anchor(face, mesh) {
            return Some(edge_anchor);
        }
        let normal = normalize_or(face.normal, Vec3::Z);
        return Some((face.centroid, normal));
    }

    let lower = label.to_ascii_lowercase();
    let (prefix, suffix) = lower.split_once('.').unwrap_or((&lower, ""));

    // 2. Case-insensitive exact or prefix+suffix face match
    if let Some(face) = mesh
        .faces
        .iter()
        .find(|f| f.path.eq_ignore_ascii_case(label))
    {
        if let Some(edge_anchor) = resolve_pcb_edge_port_anchor(face, mesh) {
            return Some(edge_anchor);
        }
        return Some((face.centroid, normalize_or(face.normal, Vec3::Z)));
    }

    if !suffix.is_empty() {
        let alias_tokens: &[&str] = match suffix {
            "vin" | "xt30" | "xt60" | "power" | "pwr" => &["vin", "xt30", "xt60", "j2"],
            "jst" | "can" | "can_bus" | "signal" => &["jst", "j3", "can"],
            "usb" | "usbc" | "usb_c" => &["usb_c", "usbc", "j1"],
            "soc" | "mcu" | "die" => &["soc", "u1", "die"],
            _ => &[suffix],
        };
        if let Some(face) = mesh.faces.iter().find(|f| {
            let fl = f.path.to_ascii_lowercase();
            let pn = f.part_name.to_ascii_lowercase();
            let matches_prefix = pn == prefix
                || pn.starts_with(&format!("{prefix}_"))
                || pn.starts_with(&format!("{prefix}."))
                || fl.starts_with(&format!("{prefix}."));
            matches_prefix
                && alias_tokens
                    .iter()
                    .any(|tok| fl.ends_with(&format!(".{tok}")))
        }) {
            if let Some(edge_anchor) = resolve_pcb_edge_port_anchor(face, mesh) {
                return Some(edge_anchor);
            }
            return Some((face.centroid, normalize_or(face.normal, Vec3::Z)));
        }
    }

    // 3. Part-level match -> pick an intelligent AABB surface anchor guided by suffix + peer direction
    let mut part_aabb = Aabb::EMPTY;
    let mut matched_part = false;
    for p in &mesh.parts {
        let pn = p.name.to_ascii_lowercase();
        if pn == prefix
            || pn.starts_with(&format!("{prefix}."))
            || pn.starts_with(&format!("{prefix}_"))
        {
            part_aabb.include_aabb(p.bounds);
            matched_part = true;
        }
    }
    if matched_part && part_aabb.is_valid() {
        let c = part_aabb.center();
        let (pt, n) = match suffix {
            "top" | "up" | "shaft" => (Vec3::new(c.x, c.y, part_aabb.max.z), Vec3::Z),
            "bottom" | "base" => (
                Vec3::new(c.x, c.y, part_aabb.min.z),
                Vec3::new(0.0, 0.0, -1.0),
            ),
            "front" | "usb" | "usb_c" | "usbc" => (
                Vec3::new(c.x, part_aabb.min.y, c.z),
                Vec3::new(0.0, -1.0, 0.0),
            ),
            "back" => (Vec3::new(c.x, part_aabb.max.y, c.z), Vec3::Y),
            "left" | "vin" | "xt30" | "xt60" | "in" | "power" => (
                Vec3::new(part_aabb.min.x, c.y, c.z),
                Vec3::new(-1.0, 0.0, 0.0),
            ),
            "right" | "jst" | "can" | "out" => (Vec3::new(part_aabb.max.x, c.y, c.z), Vec3::X),
            _ => {
                // Connector / rear / generic part anchor: face toward peer horizontally so harness
                // exits cleanly without unnecessary >90° hairpins around the component body.
                let anchor_z = if let Some(peer) = peer_hint {
                    let lo = part_aabb.min.z + 3.0_f32.min(part_aabb.size().z * 0.25);
                    let hi = (part_aabb.max.z - 3.0_f32.min(part_aabb.size().z * 0.25)).max(lo);
                    peer.z.clamp(lo, hi)
                } else {
                    part_aabb.min.z + (part_aabb.size().z * 0.25).min(10.0)
                };
                if let Some(peer) = peer_hint {
                    let dx = peer.x - c.x;
                    let dy = peer.y - c.y;
                    if dx.abs() >= dy.abs() {
                        if dx >= 0.0 {
                            (Vec3::new(part_aabb.max.x, c.y, anchor_z), Vec3::X)
                        } else {
                            (
                                Vec3::new(part_aabb.min.x, c.y, anchor_z),
                                Vec3::new(-1.0, 0.0, 0.0),
                            )
                        }
                    } else if dy >= 0.0 {
                        (Vec3::new(c.x, part_aabb.max.y, anchor_z), Vec3::Y)
                    } else {
                        (
                            Vec3::new(c.x, part_aabb.min.y, anchor_z),
                            Vec3::new(0.0, -1.0, 0.0),
                        )
                    }
                } else {
                    (
                        Vec3::new(part_aabb.min.x, c.y, anchor_z),
                        Vec3::new(-1.0, 0.0, 0.0),
                    )
                }
            }
        };
        return Some((pt, n));
    }

    None
}

fn anchor_is_clear(p: Vec3, bvh: &MeshBvh, req_pad: f32) -> bool {
    if bvh.is_empty() {
        return true;
    }
    if bvh.point_inside(p) {
        return false;
    }
    let dirs = [
        Vec3::X,
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::Y,
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::Z,
        Vec3::new(0.0, 0.0, -1.0),
    ];
    for d in dirs {
        if let Some(hit) = bvh.ray_cast(p, d, 1e-4, req_pad)
            && hit.t < req_pad
        {
            return false;
        }
    }
    true
}

fn lift_anchor_to_clear_air(
    raw_pt: Vec3,
    raw_outward: Vec3,
    scene_bounds: Aabb,
    bvh: Option<&MeshBvh>,
    wire_r: f32,
) -> (Vec3, Vec3) {
    let min_pad = wire_r + 1.1;
    let scene_center = if scene_bounds.is_valid() {
        scene_bounds.center()
    } else {
        Vec3::ZERO
    };
    let radial_xy = Vec3::new(raw_pt.x - scene_center.x, raw_pt.y - scene_center.y, 0.0);
    let radial_dir = if radial_xy.len_sq() > 1e-4 {
        radial_xy.normalize()
    } else {
        Vec3::X
    };

    let Some(bvh) = bvh.filter(|b| !b.is_empty()) else {
        let dir = normalize_or(raw_outward, Vec3::Z);
        return (raw_pt.add(dir.scale(min_pad)), dir);
    };

    // Try candidate exit directions (preferring declared face normal, then radial exterior)
    let candidates = [
        normalize_or(raw_outward, Vec3::Z),
        radial_dir,
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::X,
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::Y,
        Vec3::Z,
    ];

    let clear_tol = wire_r + 0.85;
    for dir in candidates {
        for step in [0.0f32, 1.5, 3.5, 6.0, 9.0, 12.0] {
            let cand = raw_pt.add(dir.scale(min_pad + step));
            if anchor_is_clear(cand, bvh, clear_tol) {
                return (cand, dir);
            }
        }
    }

    // Fallback: project outside the scene XY perimeter along radial_dir at the anchor's Z
    let edge_pt = if radial_dir.x.abs() >= radial_dir.y.abs() {
        let x = if radial_dir.x >= 0.0 {
            scene_bounds.max.x + min_pad + 2.0
        } else {
            scene_bounds.min.x - min_pad - 2.0
        };
        Vec3::new(x, raw_pt.y, raw_pt.z)
    } else {
        let y = if radial_dir.y >= 0.0 {
            scene_bounds.max.y + min_pad + 2.0
        } else {
            scene_bounds.min.y - min_pad - 2.0
        };
        Vec3::new(raw_pt.x, y, raw_pt.z)
    };
    (edge_pt, radial_dir)
}

fn fallback_external_anchor(
    wire_index: usize,
    is_from: bool,
    peer: Option<(Vec3, Vec3)>,
    scene_bounds: Aabb,
    min_bend: f32,
) -> (Vec3, Vec3) {
    let b = if scene_bounds.is_valid() {
        scene_bounds
    } else {
        Aabb {
            min: Vec3::new(-25.0, -25.0, 0.0),
            max: Vec3::new(25.0, 25.0, 25.0),
        }
    };
    let span_offset = (min_bend * 2.4).clamp(20.0, 38.0);
    let y_stagger = (wire_index as f32) * 5.0;

    if let Some((peer_pt, peer_n)) = peer {
        let dir_n = normalize_or(peer_n, Vec3::new(-1.0, 0.0, 0.0));
        // If peer exits horizontally, place external whip anchor cleanly along its mating axis
        if dir_n.z.abs() < 0.5 {
            let ext_pt = Vec3::new(
                peer_pt.x + dir_n.x * span_offset,
                peer_pt.y + dir_n.y * span_offset,
                peer_pt
                    .z
                    .clamp(b.min.z + 2.0, (b.max.z - 2.0).max(b.min.z + 2.0)),
            );
            return (ext_pt, dir_n.scale(-1.0));
        }
        let center = b.center();
        let z = peer_pt
            .z
            .clamp(b.min.z + 2.0, (b.max.z - 2.0).max(b.min.z + 2.0));
        let side_x = if peer_pt.x <= center.x { -1.0 } else { 1.0 };
        let x = if side_x < 0.0 {
            b.min.x - span_offset
        } else {
            b.max.x + span_offset
        };
        let pt = Vec3::new(x, peer_pt.y + y_stagger, z);
        let dir = Vec3::new(-side_x, 0.0, 0.0);
        return (pt, dir);
    }

    let z = b.center().z;
    if is_from {
        (
            Vec3::new(b.min.x - span_offset, b.center().y + y_stagger, z),
            Vec3::X,
        )
    } else {
        (
            Vec3::new(b.max.x + span_offset, b.center().y + y_stagger, z),
            Vec3::new(-1.0, 0.0, 0.0),
        )
    }
}

/// Evaluate all `route wire ...` declarations in `doc` against solid obstacles in `mesh`,
/// returning exact wire cut-lists, bend radii, clearance checks, and `#BEND!` / `#CLASH!` diagnostics.
pub fn evaluate_doc_harness(doc: &PartDoc, mesh: &SceneMesh) -> Option<HarnessReport> {
    if doc.wires.is_empty() {
        return None;
    }

    // Exclude already-merged swept wire parts so repeated evaluation (e.g. from parts-proof/CLI)
    // never collides a wire against its own swept tube mesh.
    let obstacle_mesh = filter_scene_parts(mesh, |p| !is_wire_part(p));
    let obstacle_bvh = if obstacle_mesh.indices.is_empty() {
        None
    } else {
        Some(MeshBvh::from_scene(&obstacle_mesh))
    };
    let scene_bounds = obstacle_mesh.bounds;

    let mut specs = Vec::with_capacity(doc.wires.len());
    for (idx, w) in doc.wires.iter().enumerate() {
        let gauge = WireGauge::lookup_or_nearest(w.gauge_awg);
        let wire_r = gauge.outer_diameter_mm * 0.5;
        let resolved_from_raw = resolve_scene_anchor(&w.from, &obstacle_mesh, None);
        let resolved_to =
            resolve_scene_anchor(&w.to, &obstacle_mesh, resolved_from_raw.map(|(pt, _)| pt));
        let resolved_from =
            resolve_scene_anchor(&w.from, &obstacle_mesh, resolved_to.map(|(pt, _)| pt))
                .or(resolved_from_raw);

        let (start, start_out) = match resolved_from {
            Some((pt, n)) => {
                lift_anchor_to_clear_air(pt, n, scene_bounds, obstacle_bvh.as_ref(), wire_r)
            }
            None => fallback_external_anchor(idx, true, resolved_to, scene_bounds, w.min_bend_mm),
        };
        let (end, end_out) = match resolved_to {
            Some((pt, n)) => {
                lift_anchor_to_clear_air(pt, n, scene_bounds, obstacle_bvh.as_ref(), wire_r)
            }
            None => fallback_external_anchor(
                idx,
                false,
                Some((start, start_out)),
                scene_bounds,
                w.min_bend_mm,
            ),
        };

        // Ensure start and end are never coincident
        let (end, end_out) = if start.sub(end).len() < 2.0 {
            (
                end.add(Vec3::new(18.0, 0.0, 0.0)),
                Vec3::new(-1.0, 0.0, 0.0),
            )
        } else {
            (end, end_out)
        };

        specs.push(WireSpec {
            name: w.name.clone(),
            from_label: w.from.clone(),
            to_label: w.to.clone(),
            start,
            start_tangent: normalize_or(start_out, Vec3::Z),
            end,
            // `parts_geom::harness` convention: `end_tangent` points ARRIVING at `end`
            end_tangent: normalize_or(end_out, Vec3::Z).scale(-1.0),
            awg: w.gauge_awg,
            min_bend_radius_mm: w.min_bend_mm,
            color_rgb: parse_wire_hex_color(&w.color),
            connector_start: Some(w.from.clone()),
            connector_end: Some(w.to.clone()),
        });
    }

    Some(route_wire_harness(&specs, obstacle_bvh.as_ref(), 2.0, 0.85))
}

fn build_lattice_for_decl(decl: &LatticeDecl, mesh: &SceneMesh) -> (SceneMesh, bool) {
    let mut target_bounds = Aabb::EMPTY;
    let mut matched_part = false;
    let mut target_material = "PETG-CF".to_string();
    let mut target_color = [0.76f32, 0.79, 0.84];
    let mut matched_part_ids = BTreeSet::new();

    for p in &mesh.parts {
        if p.name == decl.target || p.name.starts_with(&format!("{}.", decl.target)) {
            if !matched_part {
                target_material = p.material.clone();
                target_color = p.color;
            }
            target_bounds.include_aabb(p.bounds);
            matched_part_ids.insert(p.part_id);
            matched_part = true;
        }
    }

    if !matched_part || !target_bounds.is_valid() {
        target_bounds = Aabb {
            min: Vec3::new(-18.0, -18.0, 0.0),
            max: Vec3::new(18.0, 18.0, 18.0),
        };
    }

    let sz = target_bounds.size();
    let vol_est = ((sz.x + 4.0) * (sz.y + 4.0) * (sz.z + 4.0)).max(1.0);
    // Keep resolution in ~1.5..2.2 mm for crisp TPMS geometry with fast < 80 ms rebuilds
    let mut resolution_mm = (vol_est / 16_000.0).cbrt().clamp(1.5, 2.2);
    if vol_est / (resolution_mm * resolution_mm * resolution_mm) > 28_000.0 {
        resolution_mm = (vol_est / 24_000.0).cbrt().max(2.2);
    }

    let kind = match decl.kind.as_str() {
        "schwarz_p" => TpmsKind::SchwarzP,
        "diamond" => TpmsKind::Diamond,
        _ => TpmsKind::Gyroid,
    };

    let spec = TpmsSpec {
        kind,
        cell_size_mm: decl.cell_mm.max(1.0),
        min_density: decl.density_min.clamp(0.08, 0.90),
        max_density: decl.density_max.clamp(decl.density_min.max(0.08), 0.92),
        skin_thickness_mm: decl.skin_mm.max(0.0),
        resolution_mm,
    };

    let mut stress_samples = Vec::new();
    if decl.stress_graded {
        let c = target_bounds.center();
        let b = target_bounds;
        // Low stress in core center
        stress_samples.push(StressFieldSample {
            pos: c,
            normalized_stress: 0.10,
        });
        // High stress along mounting perimeter corners / load edges
        for x in [b.min.x, b.max.x] {
            for y in [b.min.y, b.max.y] {
                stress_samples.push(StressFieldSample {
                    pos: Vec3::new(x, y, c.z),
                    normalized_stress: 0.92,
                });
            }
        }
        // Reinforce around any cylindrical mounting bores / bosses on the target part
        for f in &mesh.faces {
            if matched_part_ids.contains(&f.part_id)
                && matches!(f.kind, SurfaceKind::Cylinder { .. })
            {
                stress_samples.push(StressFieldSample {
                    pos: f.centroid,
                    normalized_stress: 1.0,
                });
            }
        }
    }

    let (mut lat_mesh, _report) =
        generate_tpms_lattice_mesh(target_bounds, &spec, &stress_samples, None, &decl.target);

    for p in &mut lat_mesh.parts {
        p.kind = PartKind::Printed;
        p.material = target_material.clone();
        p.color = target_color;
    }
    for f in &mut lat_mesh.faces {
        f.color = target_color;
        f.is_bought = false;
    }
    for v in &mut lat_mesh.vertices {
        v.color = target_color;
    }

    (lat_mesh, matched_part)
}

pub(crate) fn augment_scene_with_v3_decls(
    doc: &PartDoc,
    base_dir: Option<&Path>,
    mut mesh: SceneMesh,
) -> SceneMesh {
    if doc.boards.is_empty() && doc.lattices.is_empty() && doc.wires.is_empty() {
        return mesh;
    }

    let scene_name = if mesh.name.is_empty() {
        doc.title.clone()
    } else {
        mesh.name.clone()
    };

    // 1. Merge KiCad 3D PCB assemblies (`doc.boards`)
    if !doc.boards.is_empty() {
        let mut to_merge = Vec::with_capacity(doc.boards.len() + 1);
        if !mesh.parts.is_empty() {
            to_merge.push(mesh);
        }
        for (alias, board, origin) in load_doc_boards(doc, base_dir) {
            let board_mesh = build_board_mesh_for_alias(&alias, &board, origin);
            if !board_mesh.parts.is_empty() {
                to_merge.push(board_mesh);
            }
        }
        mesh = eval::merge_scene_meshes(&scene_name, &to_merge);
    }

    // 2. Generate & replace/attach stress-graded TPMS lattices (`doc.lattices`)
    for lat in &doc.lattices {
        let (lat_mesh, matched_existing) = build_lattice_for_decl(lat, &mesh);
        if lat_mesh.indices.is_empty() || !lat_mesh.watertight {
            continue;
        }
        let base_mesh = if matched_existing {
            filter_scene_parts(&mesh, |p| {
                p.name != lat.target && !p.name.starts_with(&format!("{}.", lat.target))
            })
        } else {
            mesh
        };
        let mut to_merge = Vec::with_capacity(2);
        if !base_mesh.parts.is_empty() {
            to_merge.push(base_mesh);
        }
        to_merge.push(lat_mesh);
        mesh = eval::merge_scene_meshes(&scene_name, &to_merge);
    }

    // 3. Route obstacle-avoiding 3D wire harnesses & sweep Bishop-frame tubes (`doc.wires`)
    if let Some(report) = evaluate_doc_harness(doc, &mesh)
        && !report.wires.is_empty()
    {
        let harness_mesh = harness_to_scene_mesh(&report, "wire_harness");
        if !harness_mesh.parts.is_empty() {
            let mut to_merge = Vec::with_capacity(2);
            if !mesh.parts.is_empty() {
                to_merge.push(mesh);
            }
            to_merge.push(harness_mesh);
            mesh = eval::merge_scene_meshes(&scene_name, &to_merge);
        }
    }

    mesh
}

fn eval_sketch_num(expr: &str, env: &UnitEnv, line: usize) -> Option<f64> {
    let trimmed = expr.trim();
    if let Ok(q) = eval_expr(trimmed, env, line)
        && q.value.is_finite()
    {
        return Some(f64::from(q.value));
    }
    trimmed.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Convert every `sketch "<name>" { ... }` block in `doc` into a `parts_geom::Sketch2D`,
/// solve its geometric & dimensional constraints via Levenberg–Marquardt + Jacobi SVD, and
/// extract a closed [`Profile2D`] whenever the solved sketch forms closed contours.
pub fn evaluate_doc_sketches(doc: &PartDoc) -> Vec<(String, SketchSolveReport, Option<Profile2D>)> {
    let mut env = UnitEnv::new();
    for p in &doc.params {
        if let Some((dim, factor)) = crate::units::parse_unit_token(&p.unit) {
            env.insert_var(p.name.clone(), crate::Quantity::new(p.value * factor, dim));
        } else {
            env.insert_var(
                p.name.clone(),
                crate::Quantity::new(p.value, UnitDim::Scalar),
            );
        }
    }

    let mut results = Vec::with_capacity(doc.sketches.len());

    for decl in &doc.sketches {
        let mut sk = Sketch2D::new();
        let mut points = BTreeMap::<String, u32>::new();
        let mut lines = BTreeMap::<String, (u32, u32, u32)>::new(); // name -> (line_id, p_start, p_end)
        let mut circles = BTreeMap::<String, u32>::new();

        for ent in &decl.entities {
            match ent.kind.as_str() {
                "point" => {
                    let x = ent
                        .args
                        .first()
                        .and_then(|a| eval_sketch_num(a, &env, ent.line))
                        .unwrap_or(0.0);
                    let y = ent
                        .args
                        .get(1)
                        .and_then(|a| eval_sketch_num(a, &env, ent.line))
                        .unwrap_or(0.0);
                    let id = sk.add_point(x, y);
                    points.insert(ent.name.clone(), id);
                    if ent
                        .args
                        .get(2)
                        .is_some_and(|a| a.eq_ignore_ascii_case("fixed"))
                    {
                        sk.add_named_constraint(
                            format!("fixed({})", ent.name),
                            GeomSketchConstraint::FixedPoint { point: id, x, y },
                        );
                    }
                }
                "line" => {
                    if let (Some(&p1), Some(&p2)) = (
                        ent.args.first().and_then(|a| points.get(a)),
                        ent.args.get(1).and_then(|a| points.get(a)),
                    ) {
                        let lid = sk.add_line(p1, p2);
                        lines.insert(ent.name.clone(), (lid, p1, p2));
                    }
                }
                "circle" => {
                    if ent.args.len() >= 3
                        && !points.contains_key(&ent.args[0])
                        && let (Some(cx), Some(cy), Some(r)) = (
                            eval_sketch_num(&ent.args[0], &env, ent.line),
                            eval_sketch_num(&ent.args[1], &env, ent.line),
                            eval_sketch_num(&ent.args[2], &env, ent.line),
                        )
                    {
                        let cid_pt = sk.add_construction_point(cx, cy);
                        let cid = sk.add_circle(cid_pt, r.abs().max(1e-3));
                        circles.insert(ent.name.clone(), cid);
                    } else if let (Some(&center), Some(r)) = (
                        ent.args.first().and_then(|a| points.get(a)),
                        ent.args
                            .get(1)
                            .and_then(|a| eval_sketch_num(a, &env, ent.line)),
                    ) {
                        let cid = sk.add_circle(center, r.abs().max(1e-3));
                        circles.insert(ent.name.clone(), cid);
                    }
                }
                "arc" => {
                    if let (Some(&center), Some(&start)) = (
                        ent.args.first().and_then(|a| points.get(a)),
                        ent.args.get(1).and_then(|a| points.get(a)),
                    ) {
                        let (cx, cy) = sk.point(center).map(|p| (p.x, p.y)).unwrap_or((0.0, 0.0));
                        let (sx, sy) = sk.point(start).map(|p| (p.x, p.y)).unwrap_or((1.0, 0.0));
                        let default_r = ((sx - cx).powi(2) + (sy - cy).powi(2)).sqrt().max(1e-3);

                        if ent.args.len() >= 4
                            && let Some(&end) = points.get(&ent.args[2])
                        {
                            let r = eval_sketch_num(&ent.args[3], &env, ent.line)
                                .unwrap_or(default_r)
                                .abs()
                                .max(1e-3);
                            let ccw = !ent
                                .args
                                .get(4)
                                .is_some_and(|a| a.eq_ignore_ascii_case("cw"));
                            let aid = sk.add_arc(center, start, end, r, ccw);
                            circles.insert(ent.name.clone(), aid);
                        } else if let Some(&end) = ent.args.get(2).and_then(|a| points.get(a)) {
                            let aid = sk.add_arc(center, start, end, default_r, true);
                            circles.insert(ent.name.clone(), aid);
                        } else if let Some(sweep_deg) = ent
                            .args
                            .get(2)
                            .and_then(|a| eval_sketch_num(a, &env, ent.line))
                        {
                            let ang = sweep_deg.to_radians();
                            let dx = sx - cx;
                            let dy = sy - cy;
                            let ex = cx + dx * ang.cos() - dy * ang.sin();
                            let ey = cy + dx * ang.sin() + dy * ang.cos();
                            let end_pt = sk.add_point(ex, ey);
                            let aid =
                                sk.add_arc(center, start, end_pt, default_r, sweep_deg >= 0.0);
                            circles.insert(ent.name.clone(), aid);
                        }
                    }
                }
                _ => {}
            }
        }

        for c in &decl.constraints {
            let lbl = format!("{}({})", c.kind, c.args.join(", "));
            match c.kind.as_str() {
                "fixed" => {
                    if let Some(&pid) = c.args.first().and_then(|a| points.get(a)) {
                        let (def_x, def_y) =
                            sk.point(pid).map(|p| (p.x, p.y)).unwrap_or((0.0, 0.0));
                        let x = c
                            .args
                            .get(1)
                            .and_then(|a| eval_sketch_num(a, &env, c.line))
                            .unwrap_or(def_x);
                        let y = c
                            .args
                            .get(2)
                            .and_then(|a| eval_sketch_num(a, &env, c.line))
                            .unwrap_or(def_y);
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::FixedPoint { point: pid, x, y },
                        );
                    }
                }
                "horizontal" => {
                    if let (Some(&p1), Some(&p2)) = (
                        c.args.first().and_then(|a| points.get(a)),
                        c.args.get(1).and_then(|a| points.get(a)),
                    ) {
                        sk.add_named_constraint(lbl, GeomSketchConstraint::Horizontal { p1, p2 });
                    } else if let Some(&(_, p1, p2)) = c.args.first().and_then(|a| lines.get(a)) {
                        sk.add_named_constraint(lbl, GeomSketchConstraint::Horizontal { p1, p2 });
                    }
                }
                "vertical" => {
                    if let (Some(&p1), Some(&p2)) = (
                        c.args.first().and_then(|a| points.get(a)),
                        c.args.get(1).and_then(|a| points.get(a)),
                    ) {
                        sk.add_named_constraint(lbl, GeomSketchConstraint::Vertical { p1, p2 });
                    } else if let Some(&(_, p1, p2)) = c.args.first().and_then(|a| lines.get(a)) {
                        sk.add_named_constraint(lbl, GeomSketchConstraint::Vertical { p1, p2 });
                    }
                }
                "coincident" => {
                    if let (Some(&p1), Some(&p2)) = (
                        c.args.first().and_then(|a| points.get(a)),
                        c.args.get(1).and_then(|a| points.get(a)),
                    ) {
                        sk.add_named_constraint(lbl, GeomSketchConstraint::Coincident { p1, p2 });
                    }
                }
                "point_on_line" => {
                    if let (Some(&point), Some(&(line, _, _))) = (
                        c.args.first().and_then(|a| points.get(a)),
                        c.args.get(1).and_then(|a| lines.get(a)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::PointOnLine { point, line },
                        );
                    }
                }
                "distance" => {
                    if c.args.len() >= 3
                        && let (Some(&p1), Some(&p2), Some(dist)) = (
                            points.get(&c.args[0]),
                            points.get(&c.args[1]),
                            eval_sketch_num(&c.args[2], &env, c.line),
                        )
                    {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::Distance {
                                p1,
                                p2,
                                dist: dist.abs(),
                            },
                        );
                    } else if c.args.len() >= 2
                        && let (Some(&(_, p1, p2)), Some(dist)) = (
                            lines.get(&c.args[0]),
                            eval_sketch_num(&c.args[1], &env, c.line),
                        )
                    {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::Distance {
                                p1,
                                p2,
                                dist: dist.abs(),
                            },
                        );
                    }
                }
                "parallel" => {
                    if let (Some(&(line1, _, _)), Some(&(line2, _, _))) = (
                        c.args.first().and_then(|a| lines.get(a)),
                        c.args.get(1).and_then(|a| lines.get(a)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::Parallel { line1, line2 },
                        );
                    }
                }
                "perpendicular" => {
                    if let (Some(&(line1, _, _)), Some(&(line2, _, _))) = (
                        c.args.first().and_then(|a| lines.get(a)),
                        c.args.get(1).and_then(|a| lines.get(a)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::Perpendicular { line1, line2 },
                        );
                    }
                }
                "equal" => {
                    if let (Some(&(line1, _, _)), Some(&(line2, _, _))) = (
                        c.args.first().and_then(|a| lines.get(a)),
                        c.args.get(1).and_then(|a| lines.get(a)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::EqualLength { line1, line2 },
                        );
                    }
                }
                "tangent" => {
                    let pair = c.args.first().and_then(|a| {
                        c.args.get(1).and_then(|b| {
                            lines
                                .get(a)
                                .and_then(|&(l, _, _)| circles.get(b).map(|&circ| (l, circ)))
                                .or_else(|| {
                                    lines.get(b).and_then(|&(l, _, _)| {
                                        circles.get(a).map(|&circ| (l, circ))
                                    })
                                })
                        })
                    });
                    if let Some((line, circle)) = pair {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::TangentLineCircle { line, circle },
                        );
                    }
                }
                "concentric" => {
                    if let (Some(&circle1), Some(&circle2)) = (
                        c.args.first().and_then(|a| circles.get(a)),
                        c.args.get(1).and_then(|a| circles.get(a)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::Concentric { circle1, circle2 },
                        );
                    }
                }
                "radius" => {
                    if let (Some(&circle), Some(radius)) = (
                        c.args.first().and_then(|a| circles.get(a)),
                        c.args.get(1).and_then(|a| eval_sketch_num(a, &env, c.line)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::Radius {
                                circle,
                                radius: radius.abs().max(1e-3),
                            },
                        );
                    }
                }
                "angle" => {
                    if let (Some(&(line1, _, _)), Some(&(line2, _, _)), Some(angle_deg)) = (
                        c.args.first().and_then(|a| lines.get(a)),
                        c.args.get(1).and_then(|a| lines.get(a)),
                        c.args.get(2).and_then(|a| eval_sketch_num(a, &env, c.line)),
                    ) {
                        sk.add_named_constraint(
                            lbl,
                            GeomSketchConstraint::AngleDeg {
                                line1,
                                line2,
                                angle_deg,
                            },
                        );
                    }
                }
                "symmetric" => {
                    if let (Some(&p1), Some(&p2), Some(axis_arg)) = (
                        c.args.first().and_then(|a| points.get(a)),
                        c.args.get(1).and_then(|a| points.get(a)),
                        c.args.get(2),
                    ) {
                        if axis_arg.eq_ignore_ascii_case("x") {
                            sk.add_named_constraint(
                                lbl,
                                GeomSketchConstraint::SymmetricY {
                                    p1,
                                    p2,
                                    axis_y: 0.0,
                                },
                            );
                        } else if axis_arg.eq_ignore_ascii_case("y") {
                            sk.add_named_constraint(
                                lbl,
                                GeomSketchConstraint::SymmetricX {
                                    p1,
                                    p2,
                                    axis_x: 0.0,
                                },
                            );
                        } else if let Some(&(_, a1, a2)) = lines.get(axis_arg)
                            && let (Some(pa), Some(pb)) = (sk.point(a1), sk.point(a2))
                        {
                            if (pa.x - pb.x).abs() <= (pa.y - pb.y).abs() {
                                sk.add_named_constraint(
                                    lbl,
                                    GeomSketchConstraint::SymmetricX {
                                        p1,
                                        p2,
                                        axis_x: 0.5 * (pa.x + pb.x),
                                    },
                                );
                            } else {
                                sk.add_named_constraint(
                                    lbl,
                                    GeomSketchConstraint::SymmetricY {
                                        p1,
                                        p2,
                                        axis_y: 0.5 * (pa.y + pb.y),
                                    },
                                );
                            }
                        }
                    }
                }
                _ => {}
            }
        }

        let report = sk.solve();
        let profile = sk.to_profile2d(24).ok();
        results.push((decl.name.clone(), report, profile));
    }

    results
}
