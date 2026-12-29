//! Pure-Rust native KiCad (`.kicad_pcb`) S-expression importer and ECAD↔MCAD geometry engine.
//!
//! Supports KiCad 6/7/8/9 S-expression board files without external parser dependencies:
//! - Parses board thickness, `Edge.Cuts` outlines (`gr_rect`, `gr_line` loops, `gr_poly`,
//!   `gr_circle`, `gr_arc`), mounting holes, components/footprints with courtyards & package
//!   height heuristics, external port cutout/plug-clearance envelopes, thermal heat sources,
//!   and high-voltage creepage/clearance verification (`#CREEPAGE!`).
//! - Builds watertight 3D `SceneMesh` PCB assemblies with semantic named faces (`pcb.top`,
//!   `pcb.bottom`, `pcb.mount[i]`, `pcb.usb_c`, `pcb.soc`, `pcb.vin`, etc.).

use crate::ops;
use crate::profile2d::{Contour2D, Profile2D, Vec2};
use crate::{Aabb, BRepSolid, PartKind, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::TAU;

// ============================================================================
// Zero-Dependency S-Expression Tokenizer & AST Parser
// ============================================================================

/// Generic S-expression node parsed from KiCad `.kicad_pcb` files.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SExpr {
    Atom(String),
    List(Vec<SExpr>),
}

impl SExpr {
    /// Return the atom text if this node is an `Atom`.
    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Self::Atom(s) => Some(s.as_str()),
            Self::List(_) => None,
        }
    }

    /// Return the slice of children if this node is a `List`.
    pub fn as_list(&self) -> Option<&[SExpr]> {
        match self {
            Self::List(items) => Some(items.as_slice()),
            Self::Atom(_) => None,
        }
    }

    /// Return the head tag if this node is a non-empty list whose first item is an `Atom`.
    pub fn head(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }

    /// Find the first direct child list with head `tag`.
    pub fn find_child(&self, tag: &str) -> Option<&[SExpr]> {
        let items = self.as_list()?;
        for item in items.iter().skip(1) {
            if item.head() == Some(tag) {
                return item.as_list();
            }
        }
        None
    }

    /// Iterate all direct child lists with head `tag`.
    pub fn children_with_tag<'a>(&'a self, tag: &'a str) -> impl Iterator<Item = &'a [SExpr]> {
        self.as_list()
            .into_iter()
            .flat_map(|items| items.iter().skip(1))
            .filter_map(move |item| {
                if item.head() == Some(tag) {
                    item.as_list()
                } else {
                    None
                }
            })
    }

    /// Parse child `idx` as `f32`.
    pub fn child_f32(&self, idx: usize) -> Option<f32> {
        self.as_list()?.get(idx)?.as_atom()?.parse::<f32>().ok()
    }

    /// Parse child `idx` as string slice.
    pub fn child_str(&self, idx: usize) -> Option<&str> {
        self.as_list()?.get(idx)?.as_atom()
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    LParen,
    RParen,
    Atom(String),
}

fn tokenize_sexpr(src: &str) -> Result<Vec<Token>, String> {
    let mut tokens = Vec::new();
    let mut chars = src.chars().peekable();
    while let Some(&ch) = chars.peek() {
        match ch {
            c if c.is_whitespace() => {
                chars.next();
            }
            ';' | '#' => {
                // Skip line comments if present
                for c in chars.by_ref() {
                    if c == '\n' {
                        break;
                    }
                }
            }
            '(' => {
                chars.next();
                tokens.push(Token::LParen);
            }
            ')' => {
                chars.next();
                tokens.push(Token::RParen);
            }
            '"' => {
                chars.next();
                let mut s = String::new();
                let mut closed = false;
                while let Some(c) = chars.next() {
                    if c == '\\' {
                        if let Some(esc) = chars.next() {
                            match esc {
                                'n' => s.push('\n'),
                                'r' => s.push('\r'),
                                't' => s.push('\t'),
                                '"' => s.push('"'),
                                '\\' => s.push('\\'),
                                other => s.push(other),
                            }
                        } else {
                            return Err(
                                "unterminated escape sequence in S-expression string".into()
                            );
                        }
                    } else if c == '"' {
                        closed = true;
                        break;
                    } else {
                        s.push(c);
                    }
                }
                if !closed {
                    return Err("unterminated quoted string in S-expression".into());
                }
                tokens.push(Token::Atom(s));
            }
            _ => {
                let mut s = String::new();
                while let Some(&c) = chars.peek() {
                    if c.is_whitespace() || c == '(' || c == ')' || c == '"' {
                        break;
                    }
                    s.push(c);
                    chars.next();
                }
                tokens.push(Token::Atom(s));
            }
        }
    }
    Ok(tokens)
}

/// Parse a KiCad S-expression document into an [`SExpr`] AST.
pub fn parse_sexpr(src: &str) -> Result<SExpr, String> {
    let tokens = tokenize_sexpr(src)?;
    if tokens.is_empty() {
        return Err("empty S-expression input".into());
    }
    let mut stack: Vec<Vec<SExpr>> = Vec::new();
    let mut root: Option<SExpr> = None;

    for tok in tokens {
        match tok {
            Token::LParen => {
                stack.push(Vec::new());
            }
            Token::RParen => {
                let list = stack
                    .pop()
                    .ok_or_else(|| "unexpected closing ')' in S-expression".to_string())?;
                let node = SExpr::List(list);
                if let Some(parent) = stack.last_mut() {
                    parent.push(node);
                } else if root.is_none() {
                    root = Some(node);
                } else {
                    return Err("multiple top-level S-expression roots".into());
                }
            }
            Token::Atom(s) => {
                let node = SExpr::Atom(s);
                if let Some(parent) = stack.last_mut() {
                    parent.push(node);
                } else if root.is_none() {
                    root = Some(node);
                } else {
                    return Err("unexpected top-level atom after root S-expression".into());
                }
            }
        }
    }

    if !stack.is_empty() {
        return Err(format!(
            "unclosed '(' in S-expression ({} level(s) open)",
            stack.len()
        ));
    }
    root.ok_or_else(|| "no root S-expression found".into())
}

// ============================================================================
// KiCad Domain Types
// ============================================================================

/// Side of the PCB on which a component or pad is mounted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoardSide {
    Front,
    Back,
}

/// Board perimeter edge classification in board-local CAD XY.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoardEdge {
    PosX,
    NegX,
    PosY,
    NegY,
}

impl BoardEdge {
    pub fn outward_dir(self) -> Vec3 {
        match self {
            Self::PosX => Vec3::X,
            Self::NegX => Vec3::new(-1.0, 0.0, 0.0),
            Self::PosY => Vec3::Y,
            Self::NegY => Vec3::new(0.0, -1.0, 0.0),
        }
    }
}

/// Electronic component functional category inferred from footprint/value/refdes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ComponentKind {
    Ic,
    Connector,
    Capacitor,
    Inductor,
    Switch,
    Led,
    Passive,
    Other,
}

/// Recognized external connector / user-interface port type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PortKind {
    UsbC,
    Jst,
    Xt30,
    Xt60,
    Rj45,
    Hdmi,
    Switch,
    Led,
}

impl PortKind {
    pub fn slug(self) -> &'static str {
        match self {
            Self::UsbC => "usb_c",
            Self::Jst => "jst",
            Self::Xt30 => "xt30",
            Self::Xt60 => "xt60",
            Self::Rj45 => "rj45",
            Self::Hdmi => "hdmi",
            Self::Switch => "sw",
            Self::Led => "led",
        }
    }
}

/// Mechanical mounting hole parsed from `MountingHole` footprints or large drills (`>= 2.0 mm`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KicadMountingHole {
    pub name: String,
    pub center_xy: Vec2,
    pub drill_diameter_mm: f32,
    pub pad_diameter_mm: f32,
    pub plated: bool,
}

/// Copper pad in board-centered CAD XY coordinates for electrical creepage/clearance checks.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KicadPad {
    pub refdes: String,
    pub pad_number: String,
    pub center_xy: Vec2,
    pub size_xy: Vec2,
    pub angle_deg: f32,
    pub drill_mm: f32,
    pub is_thru_hole: bool,
    pub layers: Vec<String>,
    pub net_id: u32,
    pub net_name: String,
}

/// Electronic component placed on a KiCad PCB.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KicadComponent {
    pub refdes: String,
    pub value: String,
    pub footprint: String,
    pub center_xy: Vec2,
    pub angle_deg: f32,
    pub side: BoardSide,
    pub size_xy: Vec2,
    pub height_mm: f32,
    pub kind: ComponentKind,
    pub port_kind: Option<PortKind>,
    pub power_watts: Option<f32>,
}

/// Enclosure panel cutout and outward plug-body insertion clearance prism for an external port.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PortCutoutEnvelope {
    pub refdes: String,
    pub value: String,
    pub port_kind: PortKind,
    pub edge: BoardEdge,
    pub outward_dir: Vec3,
    pub center_3d: Vec3,
    pub cutout_width_mm: f32,
    pub cutout_height_mm: f32,
    pub plug_overmold_width_mm: f32,
    pub plug_overmold_height_mm: f32,
    pub plug_clearance_depth_mm: f32,
    pub cutout_aabb: Aabb,
    pub plug_clearance_aabb: Aabb,
}

/// Heat-dissipating IC / power component site for CHT/thermal coupling.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalSourceSite {
    pub refdes: String,
    pub value: String,
    pub position: Vec3,
    pub footprint_area_mm2: f32,
    pub power_watts: f32,
    pub side: BoardSide,
}

/// Complete parsed KiCad board representation in right-handed board-centered CAD coordinates
/// (`X` right, `Y` up = `-Y_kicad`, board bottom on `Z = 0`, top copper on `Z = thickness_mm`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KicadBoard {
    pub version: String,
    pub thickness_mm: f32,
    pub width_mm: f32,
    pub height_mm: f32,
    pub raw_origin_mm: Vec2,
    pub outline_xy: Vec<Vec2>,
    pub nets: BTreeMap<u32, String>,
    pub mounting_holes: Vec<KicadMountingHole>,
    pub components: Vec<KicadComponent>,
    pub pads: Vec<KicadPad>,
    pub ports: Vec<PortCutoutEnvelope>,
    pub thermal_sources: Vec<ThermalSourceSite>,
}

/// Single high-voltage creepage/clearance violation between two copper pads.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CreepageViolation {
    pub hv_refdes: String,
    pub hv_pad: String,
    pub hv_net: String,
    pub other_refdes: String,
    pub other_pad: String,
    pub other_net: String,
    pub edge_spacing_mm: f32,
    pub required_mm: f32,
    pub midpoint_xy: Vec2,
}

/// Result of [`check_pcb_creepage`] high-voltage creepage/clearance verification.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CreepageReport {
    pub min_required_mm: f32,
    pub min_measured_mm: f32,
    pub checked_pairs: usize,
    pub passed: bool,
    pub violations: Vec<CreepageViolation>,
    pub diagnostic: Option<String>,
}

// ============================================================================
// KiCad PCB Parser Implementation
// ============================================================================

#[derive(Clone, Copy)]
enum OutlinePrimitive {
    Line(Vec2, Vec2),
    Arc(Vec2, Vec2, Vec2),
}

/// Parse a KiCad 6/7/8/9 `.kicad_pcb` S-expression string into a [`KicadBoard`].
pub fn parse_kicad_pcb(src: &str) -> Result<KicadBoard, String> {
    let root = parse_sexpr(src)?;
    if root.head() != Some("kicad_pcb") {
        return Err(format!(
            "expected top-level '(kicad_pcb ...)', got {:?}",
            root.head()
        ));
    }

    let version = root
        .find_child("version")
        .and_then(|c| c.get(1))
        .and_then(SExpr::as_atom)
        .unwrap_or("unknown")
        .to_string();

    // 1. Board thickness from `(general (thickness 1.6))`
    let thickness_mm = root
        .find_child("general")
        .and_then(|gen_list| {
            gen_list.iter().skip(1).find_map(|item| {
                if item.head() == Some("thickness") {
                    item.child_f32(1)
                } else {
                    None
                }
            })
        })
        .filter(|&t| t > 0.05 && t.is_finite())
        .unwrap_or(1.6);

    // 2. Net table `(net <id> "<name>")`
    let mut nets: BTreeMap<u32, String> = BTreeMap::new();
    for net_list in root.children_with_tag("net") {
        if let Some(id) = net_list
            .get(1)
            .and_then(SExpr::as_atom)
            .and_then(|s| s.parse::<u32>().ok())
        {
            let name = net_list
                .get(2)
                .and_then(SExpr::as_atom)
                .unwrap_or("")
                .to_string();
            nets.insert(id, name);
        }
    }

    // 3. Parse Edge.Cuts outline geometry in raw KiCad coordinates
    let raw_outline = parse_edge_cuts_outline(&root)?;
    if raw_outline.len() < 3 {
        return Err("KiCad PCB Edge.Cuts outline must produce at least 3 vertices".into());
    }

    let mut min_k = Vec2::new(f32::INFINITY, f32::INFINITY);
    let mut max_k = Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
    for &p in &raw_outline {
        min_k = min_k.min(p);
        max_k = max_k.max(p);
    }
    let raw_origin_mm = Vec2::new(0.5 * (min_k.x + max_k.x), 0.5 * (min_k.y + max_k.y));
    let width_mm = (max_k.x - min_k.x).max(1.0);
    let height_mm = (max_k.y - min_k.y).max(1.0);

    // Convert KiCad (X right, Y down) to right-handed board-centered CAD (X right, Y up)
    let to_cad_xy =
        |k: Vec2| -> Vec2 { Vec2::new(k.x - raw_origin_mm.x, -(k.y - raw_origin_mm.y)) };

    let outline_cad: Vec<Vec2> = raw_outline.into_iter().map(to_cad_xy).collect();
    let outline_xy = Contour2D::polygon(&outline_cad).ensure_ccw().points;

    // 4. Parse footprints / legacy modules
    let mut mounting_holes = Vec::new();
    let mut components = Vec::new();
    let mut pads = Vec::new();

    let items = root.as_list().unwrap_or(&[]);
    for node in items.iter().skip(1) {
        let head = node.head();
        if head != Some("footprint") && head != Some("module") {
            continue;
        }
        parse_footprint_node(
            node,
            &nets,
            to_cad_xy,
            &mut mounting_holes,
            &mut components,
            &mut pads,
        );
    }

    // 5. Extract external port cutout & plug-overmold clearance envelopes
    let ports = extract_port_envelopes(&components, width_mm, height_mm, thickness_mm);

    // 6. Extract heat-dissipating thermal sources
    let thermal_sources = extract_thermal_sources(&components, thickness_mm);

    Ok(KicadBoard {
        version,
        thickness_mm,
        width_mm,
        height_mm,
        raw_origin_mm,
        outline_xy,
        nets,
        mounting_holes,
        components,
        pads,
        ports,
        thermal_sources,
    })
}

fn node_is_edge_cuts(node: &SExpr) -> bool {
    node.find_child("layer")
        .and_then(|l| l.get(1))
        .and_then(SExpr::as_atom)
        == Some("Edge.Cuts")
}

fn parse_xy_pair(list: &[SExpr], idx: usize) -> Option<Vec2> {
    let x = list.get(idx)?.as_atom()?.parse::<f32>().ok()?;
    let y = list.get(idx + 1)?.as_atom()?.parse::<f32>().ok()?;
    Some(Vec2::new(x, y))
}

fn parse_edge_cuts_outline(root: &SExpr) -> Result<Vec<Vec2>, String> {
    let items = root
        .as_list()
        .ok_or_else(|| "invalid kicad_pcb root".to_string())?;
    let mut primitives: Vec<OutlinePrimitive> = Vec::new();

    for node in items.iter().skip(1) {
        if !node_is_edge_cuts(node) {
            continue;
        }
        match node.head() {
            Some("gr_rect") => {
                let start = node.find_child("start").and_then(|s| parse_xy_pair(s, 1));
                let end = node.find_child("end").and_then(|e| parse_xy_pair(e, 1));
                if let (Some(a), Some(b)) = (start, end) {
                    let x0 = a.x.min(b.x);
                    let x1 = a.x.max(b.x);
                    let y0 = a.y.min(b.y);
                    let y1 = a.y.max(b.y);
                    return Ok(vec![
                        Vec2::new(x0, y0),
                        Vec2::new(x1, y0),
                        Vec2::new(x1, y1),
                        Vec2::new(x0, y1),
                    ]);
                }
            }
            Some("gr_poly") => {
                if let Some(pts_node) = node.find_child("pts") {
                    let mut poly = Vec::new();
                    for child in pts_node.iter().skip(1) {
                        if child.head() == Some("xy")
                            && let Some(p) = child.as_list().and_then(|l| parse_xy_pair(l, 1))
                        {
                            poly.push(p);
                        }
                    }
                    if poly.len() >= 3 {
                        return Ok(poly);
                    }
                }
            }
            Some("gr_circle") => {
                let center = node.find_child("center").and_then(|c| parse_xy_pair(c, 1));
                let end = node.find_child("end").and_then(|e| parse_xy_pair(e, 1));
                if let (Some(c), Some(e)) = (center, end) {
                    let r = c.dist(e);
                    if r > 0.5 {
                        let segs = 48usize;
                        let pts = (0..segs)
                            .map(|i| {
                                let a = (i as f32 / segs as f32) * TAU;
                                Vec2::new(c.x + r * a.cos(), c.y + r * a.sin())
                            })
                            .collect();
                        return Ok(pts);
                    }
                }
            }
            Some("gr_line") => {
                let start = node.find_child("start").and_then(|s| parse_xy_pair(s, 1));
                let end = node.find_child("end").and_then(|e| parse_xy_pair(e, 1));
                if let (Some(a), Some(b)) = (start, end)
                    && a.dist(b) > 1e-4
                {
                    primitives.push(OutlinePrimitive::Line(a, b));
                }
            }
            Some("gr_arc") => {
                let start = node.find_child("start").and_then(|s| parse_xy_pair(s, 1));
                let mid = node.find_child("mid").and_then(|m| parse_xy_pair(m, 1));
                let end = node.find_child("end").and_then(|e| parse_xy_pair(e, 1));
                if let (Some(a), Some(m), Some(b)) = (start, mid, end) {
                    primitives.push(OutlinePrimitive::Arc(a, m, b));
                }
            }
            _ => {}
        }
    }

    if !primitives.is_empty() {
        return stitch_outline_primitives(&primitives);
    }

    Err("no Edge.Cuts board outline found in .kicad_pcb".into())
}

fn stitch_outline_primitives(prims: &[OutlinePrimitive]) -> Result<Vec<Vec2>, String> {
    // Expand each primitive into an ordered point chain [start, ..., end]
    let mut chains: Vec<Vec<Vec2>> = prims
        .iter()
        .map(|p| match *p {
            OutlinePrimitive::Line(a, b) => vec![a, b],
            OutlinePrimitive::Arc(a, m, b) => sample_three_point_arc(a, m, b, 12),
        })
        .collect();

    if chains.is_empty() {
        return Err("empty Edge.Cuts chain list".into());
    }

    let mut used = vec![false; chains.len()];
    let mut loop_pts = std::mem::take(&mut chains[0]);
    used[0] = true;

    let tol = 0.05f32;
    for _ in 1..chains.len() {
        let cur_end = *loop_pts.last().unwrap();
        let mut best: Option<(usize, bool, f32)> = None;
        for (i, ch) in chains.iter().enumerate() {
            if used[i] || ch.len() < 2 {
                continue;
            }
            let d_start = cur_end.dist(ch[0]);
            let d_end = cur_end.dist(*ch.last().unwrap());
            if d_start <= tol && best.is_none_or(|(_, _, bd)| d_start < bd) {
                best = Some((i, false, d_start));
            }
            if d_end <= tol && best.is_none_or(|(_, _, bd)| d_end < bd) {
                best = Some((i, true, d_end));
            }
        }
        let Some((idx, rev, _)) = best else {
            break;
        };
        used[idx] = true;
        if rev {
            for &p in chains[idx].iter().rev().skip(1) {
                loop_pts.push(p);
            }
        } else {
            for &p in chains[idx].iter().skip(1) {
                loop_pts.push(p);
            }
        }
    }

    if loop_pts.len() >= 2 && loop_pts.first().unwrap().dist(*loop_pts.last().unwrap()) <= tol {
        loop_pts.pop();
    }

    if loop_pts.len() < 3 {
        return Err("Edge.Cuts gr_line/gr_arc segments did not form a closed polygon".into());
    }
    Ok(loop_pts)
}

fn sample_three_point_arc(a: Vec2, m: Vec2, b: Vec2, segs: usize) -> Vec<Vec2> {
    let ax = a.x as f64;
    let ay = a.y as f64;
    let bx = m.x as f64;
    let by = m.y as f64;
    let cx = b.x as f64;
    let cy = b.y as f64;

    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if d.abs() < 1e-9 {
        return vec![a, m, b];
    }

    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    let r = (ax - ux).hypot(ay - uy);

    let ang_a = (ay - uy).atan2(ax - ux);
    let ang_m = (by - uy).atan2(bx - ux);
    let ang_b = (cy - uy).atan2(cx - ux);

    let norm_pos = |ang: f64| ang.rem_euclid(std::f64::consts::TAU);
    let ccw_ab = norm_pos(ang_b - ang_a);
    let ccw_am = norm_pos(ang_m - ang_a);
    let sweep = if ccw_am <= ccw_ab {
        ccw_ab
    } else {
        ccw_ab - std::f64::consts::TAU
    };

    let n = segs.max(4);
    (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let ang = ang_a + sweep * t;
            Vec2::new((ux + r * ang.cos()) as f32, (uy + r * ang.sin()) as f32)
        })
        .collect()
}

fn parse_footprint_node(
    node: &SExpr,
    nets: &BTreeMap<u32, String>,
    to_cad_xy: impl Fn(Vec2) -> Vec2,
    mounting_holes: &mut Vec<KicadMountingHole>,
    components: &mut Vec<KicadComponent>,
    pads: &mut Vec<KicadPad>,
) {
    let footprint_name = node.child_str(1).unwrap_or("").to_string();

    // Footprint placement in KiCad coordinates: `(at x y [angle])`
    let (fp_k_pos, fp_angle_deg) = node
        .find_child("at")
        .and_then(|at| {
            let x = at.get(1)?.as_atom()?.parse::<f32>().ok()?;
            let y = at.get(2)?.as_atom()?.parse::<f32>().ok()?;
            let ang = at
                .get(3)
                .and_then(SExpr::as_atom)
                .and_then(|s| s.parse::<f32>().ok())
                .unwrap_or(0.0);
            Some((Vec2::new(x, y), ang))
        })
        .unwrap_or((Vec2::ZERO, 0.0));

    let side = match node
        .find_child("layer")
        .and_then(|l| l.get(1))
        .and_then(SExpr::as_atom)
    {
        Some(l) if l.starts_with("B.") => BoardSide::Back,
        _ => BoardSide::Front,
    };

    // Extract Reference, Value, Height, Power_W from KiCad 6/7 `fp_text` and KiCad 8/9 `property`
    let mut refdes = String::new();
    let mut value = String::new();
    let mut custom_height: Option<f32> = None;
    let mut custom_power_w: Option<f32> = None;

    for prop in node.children_with_tag("property") {
        let key = prop.get(1).and_then(SExpr::as_atom).unwrap_or("");
        let val = prop.get(2).and_then(SExpr::as_atom).unwrap_or("");
        match key {
            "Reference" => refdes = val.to_string(),
            "Value" => value = val.to_string(),
            "Height" | "Height_mm" | "Package_Height" => {
                if let Ok(h) = val.trim_end_matches("mm").trim().parse::<f32>()
                    && h > 0.05
                {
                    custom_height = Some(h);
                }
            }
            "Power_W" | "Thermal_W" | "Power" => {
                if let Ok(w) = val.trim_end_matches('W').trim().parse::<f32>()
                    && w >= 0.0
                {
                    custom_power_w = Some(w);
                }
            }
            _ => {}
        }
    }
    for fpt in node.children_with_tag("fp_text") {
        let kind = fpt.get(1).and_then(SExpr::as_atom).unwrap_or("");
        let val = fpt.get(2).and_then(SExpr::as_atom).unwrap_or("");
        if kind == "reference" && refdes.is_empty() {
            refdes = val.to_string();
        } else if kind == "value" && value.is_empty() {
            value = val.to_string();
        }
    }

    if refdes.is_empty() {
        refdes = format!("FP{}", components.len() + mounting_holes.len() + 1);
    }

    // Transform local KiCad footprint point `(lx, ly)` to board-centered CAD XY.
    // In KiCad 6/7/8, footprint local coords follow standard board orientation rotated CCW by
    // `fp_angle_deg` in CAD space (which corresponds to `(lx, -ly)` rotated by `fp_angle_deg`).
    let fp_cad_center = to_cad_xy(fp_k_pos);
    let ang_rad = fp_angle_deg.to_radians();
    let local_to_cad = |lx: f32, ly: f32| -> Vec2 {
        let v_cad = Vec2::new(lx, -ly).rotate(ang_rad);
        fp_cad_center.add(v_cad)
    };

    // Parse courtyard bounds in local footprint frame (F.CrtYd / B.CrtYd), fallback to Fab / pads
    let mut crtyd_min = Vec2::new(f32::INFINITY, f32::INFINITY);
    let mut crtyd_max = Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
    let mut pad_min = Vec2::new(f32::INFINITY, f32::INFINITY);
    let mut pad_max = Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);

    let mut include_crtyd = |p: Vec2| {
        crtyd_min = crtyd_min.min(p);
        crtyd_max = crtyd_max.max(p);
    };

    let items = node.as_list().unwrap_or(&[]);
    for child in items.iter().skip(1) {
        let is_crtyd = child
            .find_child("layer")
            .and_then(|l| l.get(1))
            .and_then(SExpr::as_atom)
            .is_some_and(|l| l == "F.CrtYd" || l == "B.CrtYd");
        if !is_crtyd {
            continue;
        }
        match child.head() {
            Some("fp_rect") | Some("fp_line") => {
                if let Some(a) = child.find_child("start").and_then(|s| parse_xy_pair(s, 1)) {
                    include_crtyd(a);
                }
                if let Some(b) = child.find_child("end").and_then(|e| parse_xy_pair(e, 1)) {
                    include_crtyd(b);
                }
            }
            Some("fp_poly") => {
                if let Some(pts_node) = child.find_child("pts") {
                    for xy in pts_node.iter().skip(1) {
                        if xy.head() == Some("xy")
                            && let Some(p) = xy.as_list().and_then(|l| parse_xy_pair(l, 1))
                        {
                            include_crtyd(p);
                        }
                    }
                }
            }
            Some("fp_circle") => {
                let c = child.find_child("center").and_then(|s| parse_xy_pair(s, 1));
                let e = child.find_child("end").and_then(|s| parse_xy_pair(s, 1));
                if let (Some(c), Some(e)) = (c, e) {
                    let r = c.dist(e);
                    include_crtyd(Vec2::new(c.x - r, c.y - r));
                    include_crtyd(Vec2::new(c.x + r, c.y + r));
                }
            }
            _ => {}
        }
    }

    let fp_is_mounting_hole = footprint_name.to_ascii_lowercase().contains("mountinghole")
        || value.to_ascii_lowercase().contains("mountinghole")
        || refdes.to_ascii_uppercase().starts_with("MH")
        || refdes.to_ascii_uppercase().starts_with('H');

    let mut found_mounting_pad = false;

    for pad_list in node.children_with_tag("pad") {
        let pad_num = pad_list
            .get(1)
            .and_then(SExpr::as_atom)
            .unwrap_or("")
            .to_string();
        let pad_type = pad_list.get(2).and_then(SExpr::as_atom).unwrap_or("smd");
        let pad_node = SExpr::List(pad_list.to_vec());

        let (pad_local, pad_rot) = pad_node
            .find_child("at")
            .and_then(|at| {
                let x = at.get(1)?.as_atom()?.parse::<f32>().ok()?;
                let y = at.get(2)?.as_atom()?.parse::<f32>().ok()?;
                let r = at
                    .get(3)
                    .and_then(SExpr::as_atom)
                    .and_then(|s| s.parse::<f32>().ok())
                    .unwrap_or(0.0);
                Some((Vec2::new(x, y), r))
            })
            .unwrap_or((Vec2::ZERO, 0.0));

        let pad_size = pad_node
            .find_child("size")
            .and_then(|sz| parse_xy_pair(sz, 1))
            .unwrap_or(Vec2::new(1.0, 1.0));

        let drill_mm = pad_node
            .find_child("drill")
            .and_then(|dr| {
                // `(drill 3.2)` or `(drill oval 3.2 4.0)`
                dr.iter()
                    .skip(1)
                    .find_map(|tok| tok.as_atom()?.parse::<f32>().ok())
            })
            .unwrap_or(0.0);

        pad_min = pad_min.min(Vec2::new(
            pad_local.x - pad_size.x * 0.5,
            pad_local.y - pad_size.y * 0.5,
        ));
        pad_max = pad_max.max(Vec2::new(
            pad_local.x + pad_size.x * 0.5,
            pad_local.y + pad_size.y * 0.5,
        ));

        let is_thru = pad_type == "thru_hole" || pad_type == "np_thru_hole";
        let pad_cad_xy = local_to_cad(pad_local.x, pad_local.y);

        // Record mounting hole if MountingHole footprint or large drill (>= 2.0 mm)
        if is_thru && (drill_mm >= 2.0 || (fp_is_mounting_hole && drill_mm > 0.5)) {
            found_mounting_pad = true;
            mounting_holes.push(KicadMountingHole {
                name: refdes.clone(),
                center_xy: pad_cad_xy,
                drill_diameter_mm: drill_mm,
                pad_diameter_mm: pad_size.x.max(pad_size.y).max(drill_mm),
                plated: pad_type == "thru_hole",
            });
        }

        // Parse pad layers and net for electrical creepage analysis
        let layers: Vec<String> = pad_node
            .find_child("layers")
            .map(|l| {
                l.iter()
                    .skip(1)
                    .filter_map(|x| x.as_atom().map(str::to_string))
                    .collect()
            })
            .unwrap_or_else(|| {
                vec![match side {
                    BoardSide::Front => "F.Cu".to_string(),
                    BoardSide::Back => "B.Cu".to_string(),
                }]
            });

        let (net_id, net_name) = pad_node
            .find_child("net")
            .map(|n| {
                let id = n
                    .get(1)
                    .and_then(SExpr::as_atom)
                    .and_then(|s| s.parse::<u32>().ok())
                    .unwrap_or(0);
                let name = n
                    .get(2)
                    .and_then(SExpr::as_atom)
                    .map(str::to_string)
                    .or_else(|| nets.get(&id).cloned())
                    .unwrap_or_default();
                (id, name)
            })
            .unwrap_or((0, String::new()));

        if pad_type != "np_thru_hole" && !net_name.is_empty() {
            pads.push(KicadPad {
                refdes: refdes.clone(),
                pad_number: pad_num,
                center_xy: pad_cad_xy,
                size_xy: pad_size,
                angle_deg: pad_rot,
                drill_mm,
                is_thru_hole: is_thru,
                layers,
                net_id,
                net_name,
            });
        }
    }

    // If this footprint is solely a mounting hole (and we recorded its hole or can infer drill from name)
    if fp_is_mounting_hole {
        if !found_mounting_pad {
            let inferred_drill = infer_mounting_hole_drill(&footprint_name, &value);
            mounting_holes.push(KicadMountingHole {
                name: refdes,
                center_xy: fp_cad_center,
                drill_diameter_mm: inferred_drill,
                pad_diameter_mm: inferred_drill + 2.4,
                plated: false,
            });
        }
        return;
    }

    // Compute component bounding box in CAD coordinates (using courtyard if present, else pads)
    let (local_center, local_size) = if crtyd_min.x.is_finite() && crtyd_max.x > crtyd_min.x {
        (
            Vec2::new(
                0.5 * (crtyd_min.x + crtyd_max.x),
                0.5 * (crtyd_min.y + crtyd_max.y),
            ),
            Vec2::new(
                (crtyd_max.x - crtyd_min.x).max(1.0),
                (crtyd_max.y - crtyd_min.y).max(1.0),
            ),
        )
    } else if pad_min.x.is_finite() && pad_max.x > pad_min.x {
        (
            Vec2::new(0.5 * (pad_min.x + pad_max.x), 0.5 * (pad_min.y + pad_max.y)),
            Vec2::new(
                (pad_max.x - pad_min.x).max(1.2),
                (pad_max.y - pad_min.y).max(1.2),
            ),
        )
    } else {
        (Vec2::ZERO, Vec2::new(3.0, 3.0))
    };

    // Rotate footprint bounding box dimensions into board-aligned XY if rotated ~90°/270°
    let rot_norm = fp_angle_deg.rem_euclid(180.0);
    let size_xy = if (rot_norm - 90.0).abs() < 45.0 {
        Vec2::new(local_size.y, local_size.x)
    } else {
        local_size
    };
    let comp_center = local_to_cad(local_center.x, local_center.y);

    let (kind, port_kind, heuristic_height) = classify_component(&refdes, &value, &footprint_name);
    let height_mm = custom_height.unwrap_or(heuristic_height);

    components.push(KicadComponent {
        refdes,
        value,
        footprint: footprint_name,
        center_xy: comp_center,
        angle_deg: fp_angle_deg,
        side,
        size_xy,
        height_mm,
        kind,
        port_kind,
        power_watts: custom_power_w,
    });
}

fn infer_mounting_hole_drill(fp: &str, val: &str) -> f32 {
    let combined = format!("{fp} {val}").to_ascii_lowercase();
    if combined.contains("m4") || combined.contains("4.3mm") || combined.contains("4.2mm") {
        4.3
    } else if combined.contains("m2.5") || combined.contains("2.7mm") {
        2.7
    } else if combined.contains("m2") || combined.contains("2.2mm") {
        2.2
    } else {
        3.2 // Standard M3 clearance
    }
}

fn classify_component(
    refdes: &str,
    value: &str,
    footprint: &str,
) -> (ComponentKind, Option<PortKind>, f32) {
    let combined = format!("{refdes} {value} {footprint}").to_ascii_uppercase();
    let ref_upper = refdes.to_ascii_uppercase();

    if combined.contains("USB-C") || combined.contains("USB_C") || combined.contains("USBC") {
        return (ComponentKind::Connector, Some(PortKind::UsbC), 3.2);
    }
    if combined.contains("XT60") {
        return (ComponentKind::Connector, Some(PortKind::Xt60), 8.2);
    }
    if combined.contains("XT30") {
        return (ComponentKind::Connector, Some(PortKind::Xt30), 5.5);
    }
    if combined.contains("JST") {
        return (ComponentKind::Connector, Some(PortKind::Jst), 5.8);
    }
    if combined.contains("RJ45") {
        return (ComponentKind::Connector, Some(PortKind::Rj45), 13.5);
    }
    if combined.contains("HDMI") {
        return (ComponentKind::Connector, Some(PortKind::Hdmi), 6.5);
    }
    if combined.contains("SW_")
        || combined.contains("BUTTON")
        || combined.contains("TACTILE")
        || ref_upper.starts_with("SW")
    {
        return (ComponentKind::Switch, Some(PortKind::Switch), 3.8);
    }
    if combined.contains("LED") {
        return (ComponentKind::Led, Some(PortKind::Led), 1.6);
    }
    if combined.contains("CP_")
        || combined.contains("ELECT")
        || combined.contains("RADIAL")
        || combined.contains("UF_63V")
        || combined.contains("UF_50V")
    {
        return (ComponentKind::Capacitor, None, 8.0);
    }
    if combined.contains("INDUCTOR")
        || combined.contains("CHOKE")
        || combined.contains("L_10")
        || combined.contains("L_12")
        || ref_upper.starts_with('L')
    {
        return (ComponentKind::Inductor, None, 4.5);
    }
    if combined.contains("QFN")
        || combined.contains("LQFP")
        || combined.contains("BGA")
        || combined.contains("STM32")
        || combined.contains("DRV")
        || combined.contains("SOC")
        || combined.contains("MCU")
        || combined.contains("SOIC")
        || combined.contains("TSSOP")
        || combined.contains("MOSFET")
        || ref_upper.starts_with('U')
        || ref_upper.starts_with('Q')
    {
        return (ComponentKind::Ic, None, 1.2);
    }
    if ref_upper.starts_with('J') || ref_upper.starts_with("CON") {
        return (ComponentKind::Connector, None, 5.5);
    }
    if ref_upper.starts_with('R') || ref_upper.starts_with('C') {
        return (ComponentKind::Passive, None, 0.8);
    }

    (ComponentKind::Other, None, 2.0)
}

fn extract_port_envelopes(
    components: &[KicadComponent],
    board_w: f32,
    board_h: f32,
    board_t: f32,
) -> Vec<PortCutoutEnvelope> {
    let hw = board_w * 0.5;
    let hh = board_h * 0.5;
    let mut out = Vec::new();

    for c in components {
        let Some(port_kind) = c.port_kind else {
            continue;
        };

        // Determine nearest perimeter edge
        let d_pos_x = (hw - c.center_xy.x).abs();
        let d_neg_x = (hw + c.center_xy.x).abs();
        let d_pos_y = (hh - c.center_xy.y).abs();
        let d_neg_y = (hh + c.center_xy.y).abs();

        let edge = if d_neg_y <= d_pos_y && d_neg_y <= d_pos_x && d_neg_y <= d_neg_x {
            BoardEdge::NegY
        } else if d_pos_y <= d_pos_x && d_pos_y <= d_neg_x {
            BoardEdge::PosY
        } else if d_neg_x <= d_pos_x {
            BoardEdge::NegX
        } else {
            BoardEdge::PosX
        };

        let outward = edge.outward_dir();

        // Standard connector cutout & plug-overmold clearance dimensions (mm)
        let (cut_w, cut_h, over_w, over_h, plug_depth) = match port_kind {
            PortKind::UsbC => (10.2, 4.4, 13.0, 7.2, 18.0),
            PortKind::Jst => (
                c.size_xy.x.max(c.size_xy.y).max(7.0) + 1.4,
                6.4,
                c.size_xy.x.max(c.size_xy.y).max(7.0) + 3.0,
                8.2,
                16.0,
            ),
            PortKind::Xt30 => (11.5, 6.2, 13.5, 8.0, 20.0),
            PortKind::Xt60 => (16.8, 9.2, 19.0, 11.2, 24.0),
            PortKind::Rj45 => (16.5, 14.2, 18.0, 16.0, 25.0),
            PortKind::Hdmi => (16.0, 6.8, 20.0, 11.0, 22.0),
            PortKind::Switch => (6.0, 4.5, 8.0, 6.0, 10.0),
            PortKind::Led => (3.6, 3.0, 4.5, 4.0, 6.0),
        };

        let z_base = match c.side {
            BoardSide::Front => board_t,
            BoardSide::Back => -c.height_mm,
        };
        let z_center = z_base + c.height_mm * 0.5;

        let edge_pt = match edge {
            BoardEdge::PosX => Vec3::new(hw, c.center_xy.y, z_center),
            BoardEdge::NegX => Vec3::new(-hw, c.center_xy.y, z_center),
            BoardEdge::PosY => Vec3::new(c.center_xy.x, hh, z_center),
            BoardEdge::NegY => Vec3::new(c.center_xy.x, -hh, z_center),
        };

        let wall_span = 3.0f32;
        let cutout_aabb = oriented_port_prism(edge_pt, edge, cut_w, cut_h, -1.0, wall_span);
        let plug_clearance_aabb =
            oriented_port_prism(edge_pt, edge, over_w, over_h, 0.0, plug_depth);

        out.push(PortCutoutEnvelope {
            refdes: c.refdes.clone(),
            value: c.value.clone(),
            port_kind,
            edge,
            outward_dir: outward,
            center_3d: edge_pt,
            cutout_width_mm: cut_w,
            cutout_height_mm: cut_h,
            plug_overmold_width_mm: over_w,
            plug_overmold_height_mm: over_h,
            plug_clearance_depth_mm: plug_depth,
            cutout_aabb,
            plug_clearance_aabb,
        });
    }

    out
}

fn oriented_port_prism(
    edge_pt: Vec3,
    edge: BoardEdge,
    width: f32,
    height: f32,
    start_out: f32,
    end_out: f32,
) -> Aabb {
    let hw = width * 0.5;
    let hh = height * 0.5;
    match edge {
        BoardEdge::PosX => Aabb {
            min: Vec3::new(edge_pt.x + start_out, edge_pt.y - hw, edge_pt.z - hh),
            max: Vec3::new(edge_pt.x + end_out, edge_pt.y + hw, edge_pt.z + hh),
        },
        BoardEdge::NegX => Aabb {
            min: Vec3::new(edge_pt.x - end_out, edge_pt.y - hw, edge_pt.z - hh),
            max: Vec3::new(edge_pt.x - start_out, edge_pt.y + hw, edge_pt.z + hh),
        },
        BoardEdge::PosY => Aabb {
            min: Vec3::new(edge_pt.x - hw, edge_pt.y + start_out, edge_pt.z - hh),
            max: Vec3::new(edge_pt.x + hw, edge_pt.y + end_out, edge_pt.z + hh),
        },
        BoardEdge::NegY => Aabb {
            min: Vec3::new(edge_pt.x - hw, edge_pt.y - end_out, edge_pt.z - hh),
            max: Vec3::new(edge_pt.x + hw, edge_pt.y - start_out, edge_pt.z + hh),
        },
    }
}

fn extract_thermal_sources(components: &[KicadComponent], board_t: f32) -> Vec<ThermalSourceSite> {
    let mut out = Vec::new();
    for c in components {
        let watts = if let Some(w) = c.power_watts {
            if w <= 1e-4 {
                continue;
            }
            w
        } else if c.kind == ComponentKind::Ic {
            let up = format!("{} {}", c.value, c.footprint).to_ascii_uppercase();
            if up.contains("DRV") || up.contains("MOSFET") || up.contains("FET") {
                3.5
            } else if up.contains("STM32")
                || up.contains("MCU")
                || up.contains("SOC")
                || up.contains("ESP32")
            {
                1.2
            } else {
                0.6
            }
        } else {
            continue;
        };

        let z = match c.side {
            BoardSide::Front => board_t + c.height_mm,
            BoardSide::Back => -c.height_mm,
        };
        out.push(ThermalSourceSite {
            refdes: c.refdes.clone(),
            value: c.value.clone(),
            position: Vec3::new(c.center_xy.x, c.center_xy.y, z),
            footprint_area_mm2: (c.size_xy.x * c.size_xy.y).max(1.0),
            power_watts: watts,
            side: c.side,
        });
    }
    out
}

// ============================================================================
// High-Voltage Creepage & Clearance Verification (`#CREEPAGE!`)
// ============================================================================

fn is_high_voltage_net(net_name: &str) -> bool {
    let up = net_name.to_ascii_uppercase();
    if up.is_empty() || is_gnd_or_lv_net(&up) {
        return false;
    }
    for kw in [
        "HV", "48V", "36V", "60V", "72V", "24V", "VBAT", "VBUS", "VIN", "DC_BUS", "MAINS", "AC_L",
        "AC_N", "PHASE",
    ] {
        if up.contains(kw) {
            return true;
        }
    }
    // Parse numeric voltage like "+48V", "54V_IN"
    let bytes = up.as_bytes();
    for i in 0..bytes.len() {
        if bytes[i] == b'V' && i > 0 && bytes[i - 1].is_ascii_digit() {
            let mut start = i;
            while start > 0 && bytes[start - 1].is_ascii_digit() {
                start -= 1;
            }
            if let Ok(v) = up[start..i].parse::<u32>()
                && v >= 24
            {
                return true;
            }
        }
    }
    false
}

fn is_gnd_or_lv_net(net_name: &str) -> bool {
    let up = net_name.to_ascii_uppercase();
    matches!(
        up.as_str(),
        "GND"
            | "AGND"
            | "DGND"
            | "PGND"
            | "VSS"
            | "0V"
            | "PE"
            | "EARTH"
            | "3V3"
            | "+3V3"
            | "3.3V"
            | "5V"
            | "+5V"
    ) || up.contains("GND")
}

fn pads_share_copper_layer(a: &KicadPad, b: &KicadPad) -> bool {
    if a.is_thru_hole || b.is_thru_hole {
        return true;
    }
    let has_wild = |p: &KicadPad| p.layers.iter().any(|l| l == "*.Cu");
    if has_wild(a) || has_wild(b) {
        return true;
    }
    a.layers
        .iter()
        .any(|la| la.ends_with(".Cu") && b.layers.iter().any(|lb| lb == la))
}

fn pad_edge_to_edge_distance(a: &KicadPad, b: &KicadPad) -> f32 {
    // Axis-aligned / rotated pad outer extents conservatively represented as OBB half-extents
    let half_a = rotated_aabb_half(a.size_xy, a.angle_deg);
    let half_b = rotated_aabb_half(b.size_xy, b.angle_deg);
    let dx = ((a.center_xy.x - b.center_xy.x).abs() - half_a.x - half_b.x).max(0.0);
    let dy = ((a.center_xy.y - b.center_xy.y).abs() - half_a.y - half_b.y).max(0.0);
    dx.hypot(dy)
}

fn rotated_aabb_half(size: Vec2, angle_deg: f32) -> Vec2 {
    let (s, c) = angle_deg.to_radians().sin_cos();
    let hx = size.x * 0.5;
    let hy = size.y * 0.5;
    Vec2::new(hx * c.abs() + hy * s.abs(), hx * s.abs() + hy * c.abs())
}

/// Verify pad-edge-to-pad-edge creepage/clearance between high-voltage/power nets and GND/LV nets.
/// Flags `#CREEPAGE!` in `diagnostic` whenever any HV-to-GND/LV pad edge spacing is strictly below
/// `min_creepage_mm`.
pub fn check_pcb_creepage(board: &KicadBoard, min_creepage_mm: f32) -> CreepageReport {
    let hv_pads: Vec<&KicadPad> = board
        .pads
        .iter()
        .filter(|p| is_high_voltage_net(&p.net_name))
        .collect();
    let ref_pads: Vec<&KicadPad> = board
        .pads
        .iter()
        .filter(|p| is_gnd_or_lv_net(&p.net_name))
        .collect();

    let mut min_measured = f32::INFINITY;
    let mut checked_pairs = 0usize;
    let mut violations = Vec::new();

    for &hv in &hv_pads {
        for &lv in &ref_pads {
            if hv.net_name == lv.net_name || !pads_share_copper_layer(hv, lv) {
                continue;
            }
            checked_pairs += 1;
            let spacing = pad_edge_to_edge_distance(hv, lv);
            if spacing < min_measured {
                min_measured = spacing;
            }
            if spacing + 1e-4 < min_creepage_mm {
                violations.push(CreepageViolation {
                    hv_refdes: hv.refdes.clone(),
                    hv_pad: hv.pad_number.clone(),
                    hv_net: hv.net_name.clone(),
                    other_refdes: lv.refdes.clone(),
                    other_pad: lv.pad_number.clone(),
                    other_net: lv.net_name.clone(),
                    edge_spacing_mm: spacing,
                    required_mm: min_creepage_mm,
                    midpoint_xy: hv.center_xy.add(lv.center_xy).scale(0.5),
                });
            }
        }
    }

    let min_measured_mm = if min_measured.is_finite() {
        min_measured
    } else {
        999.0
    };
    let passed = violations.is_empty();
    let diagnostic = if passed {
        None
    } else {
        let worst = &violations[0];
        Some(format!(
            "#CREEPAGE! {} violation(s): {}.{} ({}) to {}.{} ({}) spacing {:.2} mm < {:.2} mm required",
            violations.len(),
            worst.hv_refdes,
            worst.hv_pad,
            worst.hv_net,
            worst.other_refdes,
            worst.other_pad,
            worst.other_net,
            worst.edge_spacing_mm,
            min_creepage_mm,
        ))
    };

    CreepageReport {
        min_required_mm: min_creepage_mm,
        min_measured_mm,
        checked_pairs,
        passed,
        violations,
        diagnostic,
    }
}

// ============================================================================
// 3D B-Rep & SceneMesh Builder
// ============================================================================

/// Build a watertight 3D [`SceneMesh`] for a parsed [`KicadBoard`] positioned with board bottom
/// center at `origin`.
///
/// Emits:
/// - Solder-mask-green FR4 substrate with exact `Edge.Cuts` outline and mounting holes
///   (`pcb.top`, `pcb.bottom`, `pcb.mount[0]`, `pcb.mount[1]`, ...)
/// - Dark IC packages with metallic perimeter pin rows (`pcb.soc`, `pcb.<refdes>`)
/// - Silver USB-C (`pcb.usb_c`), yellow XT30/XT60 (`pcb.vin`), white JST (`pcb.jst`) connectors,
///   electrolytic capacitors, and power inductors.
pub fn build_kicad_board_scene(board: &KicadBoard, origin: Vec3) -> SceneMesh {
    let mut solids: Vec<BRepSolid> = Vec::new();

    // 1. FR4 PCB substrate with exact outline and mounting holes
    let mut outer = Contour2D::polygon(&board.outline_xy).ensure_ccw();
    outer.name = Some("edge".into());
    let mut holes = Vec::with_capacity(board.mounting_holes.len());
    for (i, mh) in board.mounting_holes.iter().enumerate() {
        let r = (mh.drill_diameter_mm * 0.5).max(0.4);
        let hole = Contour2D::circle(mh.center_xy, r)
            .ensure_cw()
            .with_name(format!("mount[{i}]"));
        holes.push(hole);
    }
    let board_profile = Profile2D { outer, holes };

    if let Ok(fr4) = ops::extrude(&board_profile, board.thickness_mm, "pcb") {
        let fr4 = ops::translate(&fr4, origin.x, origin.y, origin.z).with_meta(
            "FR4 PCB Substrate",
            "FR4",
            PartKind::Bought {
                sku: format!(
                    "PCB-{:.0}x{:.0}x{:.1}",
                    board.width_mm, board.height_mm, board.thickness_mm
                ),
            },
            [0.09, 0.42, 0.18], // Solder-mask green
            Vec3::ZERO,
            1.85,
        );
        solids.push(fr4);
    }

    // Track semantic alias faces already assigned so primary ports/ICs get crisp canonical names
    let mut assigned_soc = false;
    let mut assigned_usb_c = false;
    let mut assigned_vin = false;
    let mut assigned_jst = false;

    // 2. 3D Component solids
    for comp in &board.components {
        let ref_lower = comp.refdes.to_ascii_lowercase();
        let part_name = format!("pcb_{ref_lower}");
        let z_base = match comp.side {
            BoardSide::Front => origin.z + board.thickness_mm,
            BoardSide::Back => origin.z - comp.height_mm,
        };
        let cx = origin.x + comp.center_xy.x;
        let cy = origin.y + comp.center_xy.y;

        let (color, mat_name) = match (comp.kind, comp.port_kind) {
            (_, Some(PortKind::UsbC)) => ([0.76, 0.78, 0.82], "Stainless Steel"),
            (_, Some(PortKind::Xt30 | PortKind::Xt60)) => ([0.92, 0.76, 0.12], "Nylon PA66"),
            (_, Some(PortKind::Jst)) => ([0.93, 0.92, 0.89], "PBT Polymer"),
            (_, Some(PortKind::Rj45 | PortKind::Hdmi)) => {
                ([0.74, 0.76, 0.80], "Nickel-Plated Brass")
            }
            (ComponentKind::Ic, _) => ([0.14, 0.15, 0.17], "Epoxy Mold Compound"),
            (ComponentKind::Capacitor, _) => ([0.16, 0.24, 0.38], "Aluminum Electrolytic"),
            (ComponentKind::Inductor, _) => ([0.24, 0.24, 0.26], "Ferrite Core"),
            (ComponentKind::Switch, _) => ([0.35, 0.36, 0.38], "LCP/Stainless"),
            (ComponentKind::Led, _) => ([0.95, 0.88, 0.40], "Silicone Lens"),
            _ => ([0.28, 0.26, 0.24], "Ceramic SMD"),
        };

        let semantic_face = match (comp.kind, comp.port_kind) {
            (_, Some(PortKind::UsbC)) if !assigned_usb_c => {
                assigned_usb_c = true;
                Some("pcb.usb_c".to_string())
            }
            (_, Some(PortKind::Xt30 | PortKind::Xt60)) if !assigned_vin => {
                assigned_vin = true;
                Some("pcb.vin".to_string())
            }
            (_, Some(PortKind::Jst)) if !assigned_jst => {
                assigned_jst = true;
                Some("pcb.jst".to_string())
            }
            (ComponentKind::Ic, _) if !assigned_soc => {
                assigned_soc = true;
                Some("pcb.soc".to_string())
            }
            _ => None,
        };

        let w = comp.size_xy.x.max(1.0);
        let d = comp.size_xy.y.max(1.0);
        let h = comp.height_mm.max(0.4);

        let body_res = if comp.kind == ComponentKind::Capacitor && w >= 4.0 && (w - d).abs() < 2.0 {
            ops::cylinder_solid(w.min(d), h, &part_name)
        } else {
            ops::box_solid(w, d, h, &part_name)
        };

        if let Ok(body) = body_res {
            let mut body = ops::translate(&body, cx, cy, z_base).with_meta(
                format!("{} ({})", comp.refdes, comp.value),
                mat_name,
                PartKind::Bought {
                    sku: comp.value.clone(),
                },
                color,
                Vec3::new(
                    0.0,
                    0.0,
                    if comp.side == BoardSide::Front {
                        1.0
                    } else {
                        -1.0
                    },
                ),
                2.2,
            );

            // Rename primary top/front face with semantic PCB path (`pcb.usb_c`, `pcb.soc`, `pcb.vin`, etc.)
            let alias = semantic_face.unwrap_or_else(|| format!("pcb.{ref_lower}"));
            if let Some(top_face) = body.faces.iter_mut().find(|f| f.path.ends_with(".top")) {
                top_face.path = alias;
            }
            solids.push(body);

            // Add metallic perimeter pin strips on ICs for visual & geometric realism
            if comp.kind == ComponentKind::Ic && w >= 4.0 && d >= 4.0 {
                let pin_h = (h * 0.45).clamp(0.25, 0.6);
                let pin_w = 0.55f32;
                let pin_len = (w * 0.72).max(2.0);
                for (side_idx, dy) in [-(d * 0.5 + pin_w * 0.5), d * 0.5 + pin_w * 0.5]
                    .into_iter()
                    .enumerate()
                {
                    if let Ok(pin_bar) = ops::box_solid(
                        pin_len,
                        pin_w,
                        pin_h,
                        &format!("{part_name}_pins_{side_idx}"),
                    ) {
                        let pin_bar = ops::translate(&pin_bar, cx, cy + dy, z_base).with_meta(
                            format!("{} Pins", comp.refdes),
                            "Tin-Plated Copper",
                            PartKind::Bought {
                                sku: format!("{}-PINS", comp.refdes),
                            },
                            [0.78, 0.80, 0.84],
                            Vec3::new(0.0, 0.0, 1.0),
                            8.9,
                        );
                        solids.push(pin_bar);
                    }
                }
            }
        }
    }

    ops::combine_solids("kicad_pcb", &solids, 0.08)
}

// ============================================================================
// Sample KiCad 8 FOC Robotic Actuator Controller PCB
// ============================================================================

/// Authentic KiCad 8 `.kicad_pcb` S-expression file for a 52×38 mm FOC Robotic Actuator Controller
/// board featuring:
/// - 52.0 × 38.0 mm `Edge.Cuts` outline, `1.6 mm` FR4 thickness
/// - 4× M3 (`3.2 mm` drill) corner mounting holes
/// - `U1` (`STM32G474RET6` MCU/SoC, `1.4 W`) & `U2` (`DRV8316C` 3-phase FOC driver, `4.8 W`)
/// - `J1` (`USB-C` receptacle on `-Y` edge), `J2` (`XT30` 48 V power input on `-X` edge),
///   `J3` (`JST-GH` CAN bus header on `+X` edge)
/// - `C1` (`220uF_63V` bulk cap), `L1` (`22uH` buck inductor), and 48 V HV bus pads with safe
///   creepage spacing (`>= 3.0 mm` to GND).
pub fn sample_foc_controller_kicad_pcb() -> String {
    r#"(kicad_pcb
  (version 20240108)
  (generator "pcbnew")
  (generator_version "8.0")
  (general
    (thickness 1.6)
    (legacy_teardrops no)
  )
  (paper "A4")
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
    (38 "B.CrtYd" user)
    (39 "F.CrtYd" user)
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "+48V_BUS")
  (net 3 "+3V3")
  (net 4 "CAN_H")
  (net 5 "CAN_L")
  (net 6 "USB_DP")
  (net 7 "USB_DM")
  (net 8 "PHASE_A")
  (net 9 "PHASE_B")
  (net 10 "PHASE_C")

  (gr_rect
    (start 100.0 100.0)
    (end 152.0 138.0)
    (stroke (width 0.15) (type solid))
    (fill none)
    (layer "Edge.Cuts")
  )

  (footprint "MountingHole:MountingHole_3.2mm_M3"
    (layer "F.Cu")
    (at 103.5 103.5)
    (property "Reference" "H1" (at 0 -3.5 0) (layer "F.SilkS"))
    (property "Value" "MountingHole_M3" (at 0 3.5 0) (layer "F.Fab"))
    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
  )
  (footprint "MountingHole:MountingHole_3.2mm_M3"
    (layer "F.Cu")
    (at 148.5 103.5)
    (property "Reference" "H2" (at 0 -3.5 0) (layer "F.SilkS"))
    (property "Value" "MountingHole_M3" (at 0 3.5 0) (layer "F.Fab"))
    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
  )
  (footprint "MountingHole:MountingHole_3.2mm_M3"
    (layer "F.Cu")
    (at 148.5 134.5)
    (property "Reference" "H3" (at 0 -3.5 0) (layer "F.SilkS"))
    (property "Value" "MountingHole_M3" (at 0 3.5 0) (layer "F.Fab"))
    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
  )
  (footprint "MountingHole:MountingHole_3.2mm_M3"
    (layer "F.Cu")
    (at 103.5 134.5)
    (property "Reference" "H4" (at 0 -3.5 0) (layer "F.SilkS"))
    (property "Value" "MountingHole_M3" (at 0 3.5 0) (layer "F.Fab"))
    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
  )

  (footprint "Package_QFP:LQFP-64_10x10mm_P0.5mm"
    (layer "F.Cu")
    (at 126.0 116.0 0)
    (property "Reference" "U1" (at 0 -7.0 0) (layer "F.SilkS"))
    (property "Value" "STM32G474RET6" (at 0 7.0 0) (layer "F.Fab"))
    (property "Power_W" "1.4" (at 0 0 0) (layer "F.Fab"))
    (fp_rect (start -5.5 -5.5) (end 5.5 5.5) (layer "F.CrtYd"))
    (pad "1" smd rect (at -5.0 -2.0) (size 1.2 0.3) (layers "F.Cu") (net 3 "+3V3"))
    (pad "2" smd rect (at -5.0 -1.0) (size 1.2 0.3) (layers "F.Cu") (net 1 "GND"))
    (pad "3" smd rect (at 5.0 1.0) (size 1.2 0.3) (layers "F.Cu") (net 6 "USB_DP"))
    (pad "4" smd rect (at 5.0 2.0) (size 1.2 0.3) (layers "F.Cu") (net 7 "USB_DM"))
  )

  (footprint "Package_DFN_QFN:QFN-40-1EP_5x7mm_P0.5mm"
    (layer "F.Cu")
    (at 126.0 106.0 0)
    (property "Reference" "U2" (at 0 -5.0 0) (layer "F.SilkS"))
    (property "Value" "DRV8316C" (at 0 5.0 0) (layer "F.Fab"))
    (property "Power_W" "4.8" (at 0 0 0) (layer "F.Fab"))
    (fp_rect (start -3.8 -2.8) (end 3.8 2.8) (layer "F.CrtYd"))
    (pad "1" smd rect (at -3.0 -2.0) (size 0.8 0.4) (layers "F.Cu") (net 2 "+48V_BUS"))
    (pad "2" smd rect (at 3.0 2.0) (size 0.8 0.4) (layers "F.Cu") (net 1 "GND"))
    (pad "3" smd rect (at 0.0 -2.2) (size 0.8 0.4) (layers "F.Cu") (net 8 "PHASE_A"))
    (pad "4" smd rect (at 1.2 -2.2) (size 0.8 0.4) (layers "F.Cu") (net 9 "PHASE_B"))
    (pad "5" smd rect (at 2.4 -2.2) (size 0.8 0.4) (layers "F.Cu") (net 10 "PHASE_C"))
  )

  (footprint "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"
    (layer "F.Cu")
    (at 126.0 135.2 0)
    (property "Reference" "J1" (at 0 -4.5 0) (layer "F.SilkS"))
    (property "Value" "USB-C" (at 0 4.5 0) (layer "F.Fab"))
    (fp_rect (start -4.6 -3.8) (end 4.6 3.8) (layer "F.CrtYd"))
    (pad "A1" smd rect (at -3.2 -2.5) (size 0.6 1.2) (layers "F.Cu") (net 1 "GND"))
    (pad "A6" smd rect (at 0.25 -2.5) (size 0.3 1.2) (layers "F.Cu") (net 6 "USB_DP"))
    (pad "A7" smd rect (at -0.25 -2.5) (size 0.3 1.2) (layers "F.Cu") (net 7 "USB_DM"))
  )

  (footprint "Connector_AMASS:AMASS_XT30PW-M_1x02_P5.0mm_Horizontal"
    (layer "F.Cu")
    (at 104.8 119.0 90)
    (property "Reference" "J2" (at 0 -5.5 0) (layer "F.SilkS"))
    (property "Value" "XT30_48V_IN" (at 0 5.5 0) (layer "F.Fab"))
    (fp_rect (start -5.2 -5.0) (end 5.2 5.0) (layer "F.CrtYd"))
    (pad "1" thru_hole circle (at -2.5 0.0) (size 2.0 2.0) (drill 1.4) (layers "*.Cu" "*.Mask") (net 2 "+48V_BUS"))
    (pad "2" thru_hole circle (at 2.5 0.0) (size 2.0 2.0) (drill 1.4) (layers "*.Cu" "*.Mask") (net 1 "GND"))
  )

  (footprint "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Horizontal"
    (layer "F.Cu")
    (at 147.8 119.0 90)
    (property "Reference" "J3" (at 0 -4.0 0) (layer "F.SilkS"))
    (property "Value" "JST-GH_CAN" (at 0 4.0 0) (layer "F.Fab"))
    (fp_rect (start -3.6 -2.4) (end 3.6 2.4) (layer "F.CrtYd"))
    (pad "1" smd rect (at -1.875 0.0) (size 0.7 1.4) (layers "F.Cu") (net 3 "+3V3"))
    (pad "2" smd rect (at -0.625 0.0) (size 0.7 1.4) (layers "F.Cu") (net 4 "CAN_H"))
    (pad "3" smd rect (at 0.625 0.0) (size 0.7 1.4) (layers "F.Cu") (net 5 "CAN_L"))
    (pad "4" smd rect (at 1.875 0.0) (size 0.7 1.4) (layers "F.Cu") (net 1 "GND"))
  )

  (footprint "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm"
    (layer "F.Cu")
    (at 114.0 118.0 0)
    (property "Reference" "C1" (at 0 -4.5 0) (layer "F.SilkS"))
    (property "Value" "220uF_63V" (at 0 4.5 0) (layer "F.Fab"))
    (fp_circle (center 0 0) (end 4.1 0) (layer "F.CrtYd"))
    (pad "1" thru_hole circle (at -2.0 0.0) (size 1.6 1.6) (drill 0.9) (layers "*.Cu" "*.Mask") (net 2 "+48V_BUS"))
    (pad "2" thru_hole circle (at 2.0 0.0) (size 1.6 1.6) (drill 0.9) (layers "*.Cu" "*.Mask") (net 1 "GND"))
  )

  (footprint "Inductor_SMD:L_10x10mm_H4.5mm"
    (layer "F.Cu")
    (at 138.0 125.0 0)
    (property "Reference" "L1" (at 0 -5.5 0) (layer "F.SilkS"))
    (property "Value" "22uH_Buck" (at 0 5.5 0) (layer "F.Fab"))
    (fp_rect (start -5.0 -5.0) (end 5.0 5.0) (layer "F.CrtYd"))
    (pad "1" smd rect (at -4.2 0.0) (size 1.8 3.2) (layers "F.Cu") (net 3 "+3V3"))
    (pad "2" smd rect (at 4.2 0.0) (size 1.8 3.2) (layers "F.Cu") (net 3 "+3V3"))
  )
)
"#
    .to_string()
}
