#![forbid(unsafe_code)]

use crate::hardware::lookup_sku;
use crate::units::{
    UnitDim, UnitEnv, closest_match, collect_expr_idents, eval_expr, parse_unit_token,
    quantity_from_unit,
};
use crate::{BoughtSku, MustRule, ParamSpec};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Parsed top-level `.parts 1` / Partdown 2 program AST.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartsProgram {
    pub version: String,
    pub is_partdown: bool,
    pub title: Option<String>,
    pub model_name: Option<String>,
    pub printer_profile: Option<String>,
    pub material: Option<String>,
    pub nozzle_mm: Option<f32>,
    pub layer_mm: Option<f32>,
    pub params: Vec<ParamSpec>,
    pub lets: Vec<LetBinding>,
    pub bought: Vec<BoughtSku>,
    pub imports: Vec<UseImport>,
    pub parts: Vec<PartDecl>,
    pub assembly: Option<AssemblyBlock>,
    pub build: Option<BuildBlock>,
    pub must_rules: Vec<MustRule>,
    pub unit_errors: Vec<String>,
    #[serde(default)]
    pub heat_sources: Vec<HeatDecl>,
    #[serde(default)]
    pub fans: Vec<FanDecl>,
    #[serde(default)]
    pub magnets: Vec<MagnetDecl>,
    #[serde(default)]
    pub motors: Vec<MotorDecl>,
    #[serde(default)]
    pub joints: Vec<JointDecl>,
}

/// Declared kinematic joint connecting `parent -> child` for URDF export & interactive motion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointDecl {
    pub name: String,
    /// `"revolute"`, `"prismatic"`, `"helical"`, or `"fixed"`.
    pub kind: String,
    pub parent: String,
    pub child: String,
    pub axis: [f32; 3],
    pub origin_mm: [f32; 3],
    pub range_min: f32,
    pub range_max: f32,
    #[serde(default)]
    pub line: usize,
}

/// Declared parametric sheet-metal bracket/flange specification for exact flat-pattern unfolding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SheetDecl {
    pub part_name: String,
    pub width_mm: f32,
    pub base_length_mm: f32,
    pub flange_height_mm: f32,
    pub thickness_mm: f32,
    pub bend_radius_mm: f32,
    pub bend_angle_deg: f32,
    pub k_factor: f32,
    pub material: String,
    #[serde(default)]
    pub u_channel: bool,
    #[serde(default)]
    pub line: usize,
}

/// Alias for [`SheetDecl`].
pub type SheetFlangeDecl = SheetDecl;

/// v2.0 thermal heat-source declaration (`heat 15 W on pcb_soc.die`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeatDecl {
    pub power_w: f32,
    pub target_face: String,
    pub raw: String,
    #[serde(default)]
    pub line: usize,
}

/// v2.0 forced-air cooling fan declaration (`fan 4010 on pod_housing.intake, flow: 6.5 cfm`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FanDecl {
    pub spec: String,
    pub target_face: String,
    pub flow_cfm: f32,
    pub raw: String,
    #[serde(default)]
    pub line: usize,
}

/// v2.0 permanent magnet declaration (`magnet "N52 6x3" in mag_lid.magnet`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MagnetDecl {
    pub spec: String,
    pub target_face: String,
    pub raw: String,
    #[serde(default)]
    pub line: usize,
}

/// v2.0 actuator / motor declaration (`motor "NEMA17-42mm" on pod_housing.flange, torque: 0.45 N*m`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorDecl {
    pub spec: String,
    pub target_face: String,
    pub torque_nm: f32,
    pub raw: String,
    #[serde(default)]
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LetBinding {
    pub name: String,
    pub expr: String,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UseImport {
    pub name: String,
    pub path: String,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartDecl {
    pub name: String,
    pub line: usize,
    pub material: Option<String>,
    #[serde(default)]
    pub process: Option<String>,
    pub color_hex: Option<String>,
    pub explode: Option<(String, String, String)>,
    pub made_by: Option<String>,
    pub stmts: Vec<PartStmt>,
    pub slicer_intents: Vec<SlicerIntent>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SlicerIntent {
    BedOn { face: String, line: usize },
    SeamAwayFrom { face: String, line: usize },
    ReinforceAround { face: String, walls: u32, line: usize },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum PartStmt {
    LetVar {
        name: String,
        expr: String,
        line: usize,
    },
    ProfileBinding {
        name: String,
        expr: ProfileExpr,
        line: usize,
    },
    Solid {
        binding: Option<String>,
        expr: SolidExpr,
        line: usize,
    },
    PipeOnCurrent {
        op: SolidPipeOp,
        line: usize,
    },
    FeatureBore {
        name: String,
        spec: BoreDecl,
        line: usize,
    },
    FeaturePocket {
        name: String,
        spec: PocketDecl,
        line: usize,
    },
    FeatureBoss {
        name: String,
        spec: BossDecl,
        line: usize,
    },
    SeatHardware {
        buy_ref: String,
        face: String,
        at_x: String,
        at_y: String,
        depth: Option<String>,
        line: usize,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum ProfileExpr {
    Rect { w: String, h: String, line: usize },
    RoundedRect { w: String, h: String, r: String, line: usize },
    Circle { d: String, is_radius: bool, line: usize },
    Slot { len: String, w: String, line: usize },
    CJaw { opening: String, depth: String, wall: String, line: usize },
    ArchProfile { w: String, h: String, r: String, line: usize },
    Polygon { pts: Vec<(String, String)>, line: usize },
    Gear {
        teeth: String,
        module: String,
        bore: String,
        pressure_angle: Option<String>,
        line: usize,
    },
    Var { name: String, line: usize },
    Union(Box<ProfileExpr>, Box<ProfileExpr>),
    Subtract(Box<ProfileExpr>, Box<ProfileExpr>),
    Intersect(Box<ProfileExpr>, Box<ProfileExpr>),
    Pipe {
        base: Box<ProfileExpr>,
        op: ProfilePipeOp,
        line: usize,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum ProfilePipeOp {
    Round(String),
    Chamfer(String),
    Offset(String),
    Translate(String, String),
    Rotate(String),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoftSectionDecl {
    pub profile: ProfileExpr,
    pub z: String,
    pub rot: Option<String>,
    pub scale: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SolidExpr {
    Extrude {
        profile: ProfileExpr,
        height: String,
        line: usize,
    },
    Draft {
        profile: ProfileExpr,
        height: String,
        angle: String,
        line: usize,
    },
    Thread {
        major_d: String,
        pitch: String,
        length: String,
        internal: bool,
        line: usize,
    },
    Loft {
        sections: Vec<LoftSectionDecl>,
        line: usize,
    },
    Revolve {
        points: Vec<(String, String)>,
        angle: String,
        line: usize,
    },
    Box {
        w: String,
        d: String,
        h: String,
        line: usize,
    },
    Cylinder {
        d: String,
        is_radius: bool,
        h: String,
        line: usize,
    },
    Cone {
        d_bot: String,
        d_top: String,
        h: String,
        line: usize,
    },
    Sphere {
        d: String,
        line: usize,
    },
    Torus {
        major_d: String,
        minor_d: String,
        line: usize,
    },
    SweepHelix {
        radius: String,
        pitch: String,
        turns: String,
        wire_d: String,
        left_hand: bool,
        segments_per_turn: Option<String>,
        line: usize,
    },
    NurbsCanopy {
        w: String,
        d: String,
        crown_h: String,
        thickness: String,
        port_d: Option<String>,
        port_u: Option<String>,
        port_v: Option<String>,
        line: usize,
    },
    SheetBracket {
        w: String,
        base_l: String,
        flange_h: String,
        thickness: String,
        bend_r: String,
        angle: Option<String>,
        k_factor: Option<String>,
        material: Option<String>,
        u_channel: bool,
        line: usize,
    },
    Rib {
        w: String,
        d: String,
        h: String,
        r_start: String,
        r_end: String,
        line: usize,
    },
    Import {
        path: String,
        line: usize,
    },
    Var {
        name: String,
        line: usize,
    },
    Union {
        a: Box<SolidExpr>,
        b: Box<SolidExpr>,
        line: usize,
    },
    Subtract {
        base: Box<SolidExpr>,
        tool: Box<SolidExpr>,
        line: usize,
    },
    Intersect {
        a: Box<SolidExpr>,
        b: Box<SolidExpr>,
        line: usize,
    },
    Pipe {
        base: Box<SolidExpr>,
        op: SolidPipeOp,
        line: usize,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SolidPipeOp {
    Translate(String, String, String),
    Rotate(String, String, String),
    Mirror(String),
    Shell { wall: String, floor: Option<String> },
    Chamfer(String),
    Fillet(String),
    VariableFillet {
        r_top: String,
        r_bottom: String,
        #[serde(default)]
        vary_perimeter: bool,
    },
    TrimHole {
        u: String,
        v: String,
        diameter: String,
        is_radius: bool,
    },
    PatternLinear {
        count: String,
        dx: String,
        dy: String,
        dz: String,
    },
    PatternRadial {
        count: String,
        radius: String,
        axis: String,
    },
    Split {
        face: String,
        axis: String,
        offset: String,
    },
    Bore {
        name: Option<String>,
        spec: BoreDecl,
    },
    Pocket {
        name: Option<String>,
        spec: PocketDecl,
    },
    Boss {
        name: Option<String>,
        spec: BossDecl,
    },
    Union(Box<SolidExpr>),
    Subtract(Box<SolidExpr>),
    Intersect(Box<SolidExpr>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoreDecl {
    pub diameter: String,
    pub at_x: String,
    pub at_y: String,
    pub depth: Option<String>, // None = through
    pub counterbore: Option<(String, String)>,
    pub chamfer: Option<String>,
    pub axis: String,
    pub fit_hint: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PocketDecl {
    pub profile: ProfileExpr,
    pub depth: String,
    pub on_face: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BossDecl {
    pub at_x: String,
    pub at_y: String,
    pub od: String,
    pub bore: String,
    pub height: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct AssemblyBlock {
    pub line: usize,
    pub placements: Vec<AssemblyPlacement>,
    pub mates: Vec<AssemblyMate>,
    #[serde(default)]
    pub joints: Vec<JointDecl>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyPlacement {
    pub target: String,
    pub alias: Option<String>,
    pub translate: Option<(String, String, String)>,
    pub rotate: Option<(String, String, String)>,
    pub explode: Option<(String, String, String)>,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyMate {
    pub face_a: String,
    pub face_b: String,
    #[serde(default)]
    pub gap: Option<String>,
    pub line: usize,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BuildBlock {
    pub line: usize,
    pub printer: Option<String>,
    pub material: Option<String>,
    pub nozzle_mm: Option<f32>,
    pub layer_mm: Option<f32>,
    pub slicer_intents: Vec<SlicerIntent>,
}

impl PartDecl {
    /// Collect every identifier referenced inside this part's expressions (for DAG dependency tracking).
    pub fn referenced_idents(&self) -> BTreeSet<String> {
        let mut idents = BTreeSet::new();
        if let Some((x, y, z)) = &self.explode {
            for e in [x, y, z] {
                idents.extend(collect_expr_idents(e));
            }
        }
        for stmt in &self.stmts {
            collect_stmt_idents(stmt, &mut idents);
        }
        idents
    }
}

fn collect_stmt_idents(stmt: &PartStmt, out: &mut BTreeSet<String>) {
    match stmt {
        PartStmt::LetVar { expr, .. } => out.extend(collect_expr_idents(expr)),
        PartStmt::ProfileBinding { expr, .. } => collect_profile_idents(expr, out),
        PartStmt::Solid { expr, .. } => collect_solid_idents(expr, out),
        PartStmt::PipeOnCurrent { op, .. } => collect_pipe_idents(op, out),
        PartStmt::FeatureBore { spec, .. } => collect_bore_idents(spec, out),
        PartStmt::FeaturePocket { spec, .. } => collect_pocket_idents(spec, out),
        PartStmt::FeatureBoss { spec, .. } => collect_boss_idents(spec, out),
        PartStmt::SeatHardware {
            buy_ref,
            at_x,
            at_y,
            depth,
            ..
        } => {
            out.insert(buy_ref.clone());
            out.extend(collect_expr_idents(at_x));
            out.extend(collect_expr_idents(at_y));
            if let Some(d) = depth {
                out.extend(collect_expr_idents(d));
            }
        }
    }
}

fn collect_profile_idents(p: &ProfileExpr, out: &mut BTreeSet<String>) {
    match p {
        ProfileExpr::Rect { w, h, .. } | ProfileExpr::Slot { len: w, w: h, .. } => {
            out.extend(collect_expr_idents(w));
            out.extend(collect_expr_idents(h));
        }
        ProfileExpr::RoundedRect { w, h, r, .. }
        | ProfileExpr::ArchProfile { w, h, r, .. } => {
            out.extend(collect_expr_idents(w));
            out.extend(collect_expr_idents(h));
            out.extend(collect_expr_idents(r));
        }
        ProfileExpr::Circle { d, .. } => out.extend(collect_expr_idents(d)),
        ProfileExpr::CJaw {
            opening,
            depth,
            wall,
            ..
        } => {
            out.extend(collect_expr_idents(opening));
            out.extend(collect_expr_idents(depth));
            out.extend(collect_expr_idents(wall));
        }
        ProfileExpr::Polygon { pts, .. } => {
            for (x, y) in pts {
                out.extend(collect_expr_idents(x));
                out.extend(collect_expr_idents(y));
            }
        }
        ProfileExpr::Gear {
            teeth,
            module,
            bore,
            pressure_angle,
            ..
        } => {
            out.extend(collect_expr_idents(teeth));
            out.extend(collect_expr_idents(module));
            out.extend(collect_expr_idents(bore));
            if let Some(pa) = pressure_angle {
                out.extend(collect_expr_idents(pa));
            }
        }
        ProfileExpr::Var { name, .. } => {
            out.insert(name.clone());
        }
        ProfileExpr::Union(a, b) | ProfileExpr::Subtract(a, b) | ProfileExpr::Intersect(a, b) => {
            collect_profile_idents(a, out);
            collect_profile_idents(b, out);
        }
        ProfileExpr::Pipe { base, op, .. } => {
            collect_profile_idents(base, out);
            match op {
                ProfilePipeOp::Round(e)
                | ProfilePipeOp::Chamfer(e)
                | ProfilePipeOp::Offset(e)
                | ProfilePipeOp::Rotate(e) => out.extend(collect_expr_idents(e)),
                ProfilePipeOp::Translate(x, y) => {
                    out.extend(collect_expr_idents(x));
                    out.extend(collect_expr_idents(y));
                }
            }
        }
    }
}

fn collect_solid_idents(s: &SolidExpr, out: &mut BTreeSet<String>) {
    match s {
        SolidExpr::Extrude {
            profile, height, ..
        } => {
            collect_profile_idents(profile, out);
            out.extend(collect_expr_idents(height));
        }
        SolidExpr::Draft {
            profile,
            height,
            angle,
            ..
        } => {
            collect_profile_idents(profile, out);
            out.extend(collect_expr_idents(height));
            out.extend(collect_expr_idents(angle));
        }
        SolidExpr::Thread {
            major_d,
            pitch,
            length,
            ..
        } => {
            out.extend(collect_expr_idents(major_d));
            out.extend(collect_expr_idents(pitch));
            out.extend(collect_expr_idents(length));
        }
        SolidExpr::Loft { sections, .. } => {
            for sec in sections {
                collect_profile_idents(&sec.profile, out);
                out.extend(collect_expr_idents(&sec.z));
                if let Some(r) = &sec.rot {
                    out.extend(collect_expr_idents(r));
                }
                if let Some(sc) = &sec.scale {
                    out.extend(collect_expr_idents(sc));
                }
            }
        }
        SolidExpr::Revolve { points, angle, .. } => {
            for (r, z) in points {
                out.extend(collect_expr_idents(r));
                out.extend(collect_expr_idents(z));
            }
            out.extend(collect_expr_idents(angle));
        }
        SolidExpr::Box { w, d, h, .. } => {
            out.extend(collect_expr_idents(w));
            out.extend(collect_expr_idents(d));
            out.extend(collect_expr_idents(h));
        }
        SolidExpr::Cylinder { d, h, .. } => {
            out.extend(collect_expr_idents(d));
            out.extend(collect_expr_idents(h));
        }
        SolidExpr::Cone {
            d_bot, d_top, h, ..
        } => {
            out.extend(collect_expr_idents(d_bot));
            out.extend(collect_expr_idents(d_top));
            out.extend(collect_expr_idents(h));
        }
        SolidExpr::Sphere { d, .. } => out.extend(collect_expr_idents(d)),
        SolidExpr::Torus {
            major_d, minor_d, ..
        } => {
            out.extend(collect_expr_idents(major_d));
            out.extend(collect_expr_idents(minor_d));
        }
        SolidExpr::SweepHelix {
            radius,
            pitch,
            turns,
            wire_d,
            segments_per_turn,
            ..
        } => {
            out.extend(collect_expr_idents(radius));
            out.extend(collect_expr_idents(pitch));
            out.extend(collect_expr_idents(turns));
            out.extend(collect_expr_idents(wire_d));
            if let Some(segs) = segments_per_turn {
                out.extend(collect_expr_idents(segs));
            }
        }
        SolidExpr::NurbsCanopy {
            w,
            d,
            crown_h,
            thickness,
            port_d,
            port_u,
            port_v,
            ..
        } => {
            out.extend(collect_expr_idents(w));
            out.extend(collect_expr_idents(d));
            out.extend(collect_expr_idents(crown_h));
            out.extend(collect_expr_idents(thickness));
            if let Some(pd) = port_d {
                out.extend(collect_expr_idents(pd));
            }
            if let Some(pu) = port_u {
                out.extend(collect_expr_idents(pu));
            }
            if let Some(pv) = port_v {
                out.extend(collect_expr_idents(pv));
            }
        }
        SolidExpr::SheetBracket {
            w,
            base_l,
            flange_h,
            thickness,
            bend_r,
            angle,
            k_factor,
            ..
        } => {
            out.extend(collect_expr_idents(w));
            out.extend(collect_expr_idents(base_l));
            out.extend(collect_expr_idents(flange_h));
            out.extend(collect_expr_idents(thickness));
            out.extend(collect_expr_idents(bend_r));
            if let Some(a) = angle {
                out.extend(collect_expr_idents(a));
            }
            if let Some(k) = k_factor {
                out.extend(collect_expr_idents(k));
            }
        }
        SolidExpr::Rib {
            w,
            d,
            h,
            r_start,
            r_end,
            ..
        } => {
            out.extend(collect_expr_idents(w));
            out.extend(collect_expr_idents(d));
            out.extend(collect_expr_idents(h));
            out.extend(collect_expr_idents(r_start));
            out.extend(collect_expr_idents(r_end));
        }
        SolidExpr::Import { .. } => {}
        SolidExpr::Var { name, .. } => {
            out.insert(name.clone());
        }
        SolidExpr::Union { a, b, .. } | SolidExpr::Intersect { a, b, .. } => {
            collect_solid_idents(a, out);
            collect_solid_idents(b, out);
        }
        SolidExpr::Subtract { base, tool, .. } => {
            collect_solid_idents(base, out);
            collect_solid_idents(tool, out);
        }
        SolidExpr::Pipe { base, op, .. } => {
            collect_solid_idents(base, out);
            collect_pipe_idents(op, out);
        }
    }
}

fn collect_pipe_idents(op: &SolidPipeOp, out: &mut BTreeSet<String>) {
    match op {
        SolidPipeOp::Translate(x, y, z) | SolidPipeOp::Rotate(x, y, z) => {
            out.extend(collect_expr_idents(x));
            out.extend(collect_expr_idents(y));
            out.extend(collect_expr_idents(z));
        }
        SolidPipeOp::Mirror(_) => {}
        SolidPipeOp::Shell { wall, floor } => {
            out.extend(collect_expr_idents(wall));
            if let Some(f) = floor {
                out.extend(collect_expr_idents(f));
            }
        }
        SolidPipeOp::Chamfer(e) | SolidPipeOp::Fillet(e) => {
            out.extend(collect_expr_idents(e));
        }
        SolidPipeOp::VariableFillet {
            r_top, r_bottom, ..
        } => {
            out.extend(collect_expr_idents(r_top));
            out.extend(collect_expr_idents(r_bottom));
        }
        SolidPipeOp::TrimHole {
            u, v, diameter, ..
        } => {
            out.extend(collect_expr_idents(u));
            out.extend(collect_expr_idents(v));
            out.extend(collect_expr_idents(diameter));
        }
        SolidPipeOp::PatternLinear { count, dx, dy, dz } => {
            for e in [count, dx, dy, dz] {
                out.extend(collect_expr_idents(e));
            }
        }
        SolidPipeOp::PatternRadial { count, radius, .. } => {
            out.extend(collect_expr_idents(count));
            out.extend(collect_expr_idents(radius));
        }
        SolidPipeOp::Split { offset, .. } => {
            out.extend(collect_expr_idents(offset));
        }
        SolidPipeOp::Bore { spec, .. } => collect_bore_idents(spec, out),
        SolidPipeOp::Pocket { spec, .. } => collect_pocket_idents(spec, out),
        SolidPipeOp::Boss { spec, .. } => collect_boss_idents(spec, out),
        SolidPipeOp::Union(other)
        | SolidPipeOp::Subtract(other)
        | SolidPipeOp::Intersect(other) => collect_solid_idents(other, out),
    }
}

fn collect_bore_idents(spec: &BoreDecl, out: &mut BTreeSet<String>) {
    out.extend(collect_expr_idents(&spec.diameter));
    out.extend(collect_expr_idents(&spec.at_x));
    out.extend(collect_expr_idents(&spec.at_y));
    if let Some(d) = &spec.depth {
        out.extend(collect_expr_idents(d));
    }
    if let Some((cd, ch)) = &spec.counterbore {
        out.extend(collect_expr_idents(cd));
        out.extend(collect_expr_idents(ch));
    }
    if let Some(c) = &spec.chamfer {
        out.extend(collect_expr_idents(c));
    }
}

fn collect_pocket_idents(spec: &PocketDecl, out: &mut BTreeSet<String>) {
    collect_profile_idents(&spec.profile, out);
    out.extend(collect_expr_idents(&spec.depth));
}

fn collect_boss_idents(spec: &BossDecl, out: &mut BTreeSet<String>) {
    out.extend(collect_expr_idents(&spec.at_x));
    out.extend(collect_expr_idents(&spec.at_y));
    out.extend(collect_expr_idents(&spec.od));
    out.extend(collect_expr_idents(&spec.bore));
    out.extend(collect_expr_idents(&spec.height));
}

// ============================================================================
// Source Scanner & Recursive-Descent Parser
// ============================================================================

/// Strip `#` or `//` comments outside quotes while preserving split-face selectors like `plate.top#0`.
pub fn strip_line_comment(line: &str) -> &str {
    let bytes = line.as_bytes();
    let mut in_quotes = false;
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_quotes = !in_quotes;
        } else if !in_quotes {
            if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
                return &line[..i];
            }
            if b == b'#' {
                let prev_is_ident = i > 0
                    && (bytes[i - 1].is_ascii_alphanumeric()
                        || bytes[i - 1] == b'_'
                        || bytes[i - 1] == b']');
                if !prev_is_ident {
                    return &line[..i];
                }
            }
        }
        i += 1;
    }
    line
}

#[derive(Debug, Clone)]
struct StmtSpan {
    text: String,
    line: usize,
}

/// Split source or block text into logical statements separated by `;` or newlines,
/// keeping `{ ... }`, `(...)`, `[...]` balanced and joining continuation lines starting with `|>`.
fn split_statements(source: &str, start_line: usize) -> Result<Vec<StmtSpan>, String> {
    let mut raw_stmts: Vec<StmtSpan> = Vec::new();
    let mut cur = String::new();
    let mut cur_line = start_line;
    let mut brace_depth = 0i32;
    let mut paren_depth = 0i32;
    let mut bracket_depth = 0i32;
    let mut in_quotes = false;

    for (offset, raw_line) in source.lines().enumerate() {
        let line_no = start_line + offset;
        let clean = strip_line_comment(raw_line);
        let trimmed = clean.trim();
        if trimmed.is_empty() && brace_depth == 0 && paren_depth == 0 && bracket_depth == 0 {
            if !cur.trim().is_empty() {
                raw_stmts.push(StmtSpan {
                    text: cur.trim().to_string(),
                    line: cur_line,
                });
                cur.clear();
            }
            continue;
        }

        // If at top of statement and next line begins with `|>`, append to previous statement!
        if brace_depth == 0
            && paren_depth == 0
            && bracket_depth == 0
            && cur.trim().is_empty()
            && trimmed.starts_with("|>")
            && let Some(prev) = raw_stmts.last_mut()
        {
            prev.text.push(' ');
            prev.text.push_str(trimmed);
            continue;
        }

        let chars: Vec<char> = clean.chars().collect();
        let mut i = 0;
        while i < chars.len() {
            let ch = chars[i];
            if ch == '"' && (i == 0 || chars[i - 1] != '\\') {
                in_quotes = !in_quotes;
                if cur.trim().is_empty() {
                    cur_line = line_no;
                }
                cur.push(ch);
                i += 1;
                continue;
            }
            if !in_quotes {
                match ch {
                    '{' => brace_depth += 1,
                    '}' => {
                        brace_depth -= 1;
                        if brace_depth < 0 {
                            return Err(format!("line {line_no}: unexpected closing `}}`"));
                        }
                    }
                    '(' => paren_depth += 1,
                    ')' => {
                        paren_depth -= 1;
                        if paren_depth < 0 {
                            return Err(format!("line {line_no}: unexpected closing `)`"));
                        }
                    }
                    '[' => bracket_depth += 1,
                    ']' => {
                        bracket_depth -= 1;
                        if bracket_depth < 0 {
                            return Err(format!("line {line_no}: unexpected closing `]`"));
                        }
                    }
                    ';' if brace_depth == 0 && paren_depth == 0 && bracket_depth == 0 => {
                        if !cur.trim().is_empty() {
                            raw_stmts.push(StmtSpan {
                                text: cur.trim().to_string(),
                                line: cur_line,
                            });
                            cur.clear();
                        }
                        i += 1;
                        continue;
                    }
                    _ => {}
                }
            }
            if cur.trim().is_empty() && !ch.is_whitespace() {
                cur_line = line_no;
            }
            cur.push(ch);
            if !in_quotes && ch == '}' && brace_depth == 0 && paren_depth == 0 && bracket_depth == 0
            {
                raw_stmts.push(StmtSpan {
                    text: cur.trim().to_string(),
                    line: cur_line,
                });
                cur.clear();
            }
            i += 1;
        }

        if brace_depth == 0 && paren_depth == 0 && bracket_depth == 0 {
            if !cur.trim().is_empty() {
                raw_stmts.push(StmtSpan {
                    text: cur.trim().to_string(),
                    line: cur_line,
                });
                cur.clear();
            }
        } else {
            cur.push('\n');
        }
    }

    if brace_depth != 0 || paren_depth != 0 || bracket_depth != 0 {
        return Err(format!(
            "line {cur_line}: unclosed delimiter in statement starting here"
        ));
    }
    if !cur.trim().is_empty() {
        raw_stmts.push(StmtSpan {
            text: cur.trim().to_string(),
            line: cur_line,
        });
    }

    Ok(raw_stmts)
}

/// Parse a `.parts 0.1` / `.parts 1` / Partdown 2 source string into a `PartsProgram`.
pub fn parse_program(source: &str, allow_partdown: bool) -> Result<PartsProgram, String> {
    let stmts = split_statements(source, 1)?;
    if stmts.is_empty() {
        return Err("empty `.parts` source (missing `parts 1` header)".into());
    }

    let mut idx = 0usize;
    let first = &stmts[0];
    let (version, is_partdown) = if let Some(ver) = first.text.strip_prefix("parts ") {
        let v = ver.trim();
        if v.is_empty() {
            return Err(format!(
                "line {}: expected version after `parts`",
                first.line
            ));
        }
        idx = 1;
        (v.to_string(), false)
    } else if let Some(ver) = first.text.strip_prefix("partdown") {
        let v = ver.trim();
        idx = 1;
        (if v.is_empty() { "2".into() } else { v.to_string() }, true)
    } else if allow_partdown {
        ("2".to_string(), true)
    } else {
        return Err(format!(
            "line {}: expected `parts 0.1` or `parts 1` header, found `{}`",
            first.line, first.text
        ));
    };

    let mut prog = PartsProgram {
        version,
        is_partdown,
        title: None,
        model_name: None,
        printer_profile: None,
        material: None,
        nozzle_mm: None,
        layer_mm: None,
        params: Vec::new(),
        lets: Vec::new(),
        bought: Vec::new(),
        imports: Vec::new(),
        parts: Vec::new(),
        assembly: None,
        build: None,
        must_rules: Vec::new(),
        unit_errors: Vec::new(),
        heat_sources: Vec::new(),
        fans: Vec::new(),
        magnets: Vec::new(),
        motors: Vec::new(),
        joints: Vec::new(),
    };

    let mut check_env = UnitEnv::new();

    for stmt in &stmts[idx..] {
        let text = stmt.text.trim();
        let line = stmt.line;
        if text.is_empty() {
            continue;
        }

        if let Some(rest) = text.strip_prefix("param ") {
            let spec = parse_param_stmt(rest.trim(), line, &check_env)?;
            if let Ok(q) = quantity_from_unit(spec.value, &spec.unit, line) {
                check_env.insert_var(&spec.name, q);
            }
            prog.params.push(spec);
        } else if let Some(rest) = text.strip_prefix("let ") {
            let (name, rhs) = split_assign(rest.trim(), line, "let")?;
            let q = eval_expr(rhs, &check_env, line)?;
            check_env.insert_var(name, q);
            prog.lets.push(LetBinding {
                name: name.to_string(),
                expr: rhs.to_string(),
                line,
            });
        } else if let Some(rest) = text.strip_prefix("buy ") {
            let buy = parse_buy_stmt(rest.trim(), line)?;
            check_env.insert_bought(&buy.name, &buy.sku);
            prog.bought.push(buy);
        } else if let Some(rest) = text.strip_prefix("use ") {
            let imp = parse_use_import(rest.trim(), line)?;
            prog.imports.push(imp);
        } else if let Some(rest) = text.strip_prefix("part ") {
            let part = parse_part_block(rest.trim(), line)?;
            prog.parts.push(part);
        } else if let Some(rest) = text.strip_prefix("assembly")
            && (rest.is_empty()
                || rest.starts_with(char::is_whitespace)
                || rest.starts_with('{'))
        {
            let asm = parse_assembly_block(rest.trim(), line, &check_env)?;
            prog.assembly = Some(asm);
        } else if let Some(rest) = text.strip_prefix("joint ") {
            let joint = parse_joint_stmt(rest.trim(), line, &check_env)?;
            prog.joints.push(joint);
        } else if let Some(rest) = text.strip_prefix("build")
            && (rest.is_empty()
                || rest.starts_with(char::is_whitespace)
                || rest.starts_with('{'))
        {
            let bld = parse_build_block(rest.trim(), line, &check_env)?;
            if let Some(ref p) = bld.printer {
                prog.printer_profile = Some(p.clone());
            }
            if let Some(ref m) = bld.material {
                prog.material = Some(m.clone());
            }
            if let Some(n) = bld.nozzle_mm {
                prog.nozzle_mm = Some(n);
            }
            if let Some(l) = bld.layer_mm {
                prog.layer_mm = Some(l);
            }
            prog.build = Some(bld);
        } else if let Some(rest) = text.strip_prefix("heat ") {
            let decl = parse_heat_decl(rest.trim(), text, line)?;
            prog.heat_sources.push(decl);
        } else if let Some(rest) = text.strip_prefix("fan ") {
            let decl = parse_fan_decl(rest.trim(), text, line, &check_env)?;
            prog.fans.push(decl);
        } else if let Some(rest) = text.strip_prefix("magnet ") {
            let decl = parse_magnet_decl(rest.trim(), text, line)?;
            prog.magnets.push(decl);
        } else if let Some(rest) = text.strip_prefix("motor ") {
            let decl = parse_motor_decl(rest.trim(), text, line, &check_env)?;
            prog.motors.push(decl);
        } else if let Some(rest) = text.strip_prefix("must ") {
            let expr = rest.trim();
            if let Err(uerr) = validate_must_units(expr, line, &check_env) {
                prog.unit_errors.push(uerr);
            }
            prog.must_rules.push(MustRule {
                raw: text.to_string(),
                line,
                summary: summarize_must(expr),
            });
        } else if let Some((k, v)) = split_top_level_once(text, '=') {
            let key = k.trim();
            let val = v.trim();
            match key {
                "name" | "title" => prog.title = Some(parse_quoted_or_raw(val)),
                "model" => prog.model_name = Some(parse_quoted_or_raw(val)),
                "printer" => prog.printer_profile = Some(parse_quoted_or_raw(val)),
                "material" => prog.material = Some(parse_quoted_or_raw(val)),
                "nozzle" => {
                    let q = eval_expr(val, &check_env, line)?;
                    prog.nozzle_mm = Some(q.expect_length(line, "`nozzle`")?);
                }
                "layer" => {
                    let q = eval_expr(val, &check_env, line)?;
                    prog.layer_mm = Some(q.expect_length(line, "`layer`")?);
                }
                _ => {
                    let hint = closest_match(
                        key,
                        ["name", "title", "model", "printer", "material", "nozzle", "layer"],
                    )
                    .map(|s| format!(" — did you mean `{s}`?"))
                    .unwrap_or_default();
                    return Err(format!("line {line}: unknown metadata key `{key}`{hint}"));
                }
            }
        } else {
            let first_word = text.split_whitespace().next().unwrap_or(text);
            let hint = closest_match(
                first_word,
                [
                    "param", "let", "buy", "use", "part", "assembly", "joint", "build", "must",
                    "heat", "fan", "magnet", "motor", "name", "model", "printer", "material",
                    "nozzle", "layer",
                ],
            )
            .map(|s| format!(" — did you mean `{s}`?"))
            .unwrap_or_default();
            return Err(format!("line {line}: unrecognized statement `{text}`{hint}"));
        }
    }

    Ok(prog)
}

fn parse_param_stmt(rest: &str, line_no: usize, env: &UnitEnv) -> Result<ParamSpec, String> {
    let (lhs, rhs) = split_assign(rest, line_no, "param")?;
    let name = lhs.trim().to_string();
    if name.is_empty() {
        return Err(format!("line {line_no}: empty parameter name"));
    }

    let (body, label_opt) = extract_trailing_label(rhs.trim());

    // Locate range clause ` in <min>..<max>` (distinguishing unit `in` from range keyword `in`!)
    let (val_part, range_part) = split_param_range(body);
    let val_tokens: Vec<&str> = val_part.split_whitespace().collect();
    if val_tokens.is_empty() {
        return Err(format!(
            "#UNIT! line {line_no}: missing value and physical unit on `param {name}`"
        ));
    }

    // Parse value + explicit unit (either `<num> <unit>`, `<num><unit>`, or dimensional expression)
    let (value, unit) = if let Ok(num) = val_tokens[0].parse::<f32>() {
        if val_tokens.len() == 1 {
            return Err(format!(
                "#UNIT! line {line_no}: missing physical unit on `param {name}` (got bare `{num}`; append `mm`, `cm`, `in`, `deg`, or `N`)"
            ));
        } else if val_tokens.len() == 2 {
            let u = val_tokens[1];
            if parse_unit_token(u).is_none() {
                return Err(format!(
                    "#UNIT! line {line_no}: unknown physical unit `{u}` on `param {name}`"
                ));
            }
            (num, u.to_string())
        } else {
            // Compound expression like `22.0 mm + 0.2 mm`
            let q = eval_expr(val_part, env, line_no)?;
            if q.dim == crate::units::UnitDim::Scalar {
                return Err(format!(
                    "#UNIT! line {line_no}: missing physical unit on `param {name}`"
                ));
            }
            (q.value, q.dim.unit_label().to_string())
        }
    } else {
        // Attached unit like `40mm` or expression like `w / 2`
        let q = eval_expr(val_part, env, line_no)?;
        if q.dim == crate::units::UnitDim::Scalar {
            return Err(format!(
                "#UNIT! line {line_no}: missing physical unit on `param {name}` (add `mm`, `deg`, etc.)"
            ));
        }
        (q.value, q.dim.unit_label().to_string())
    };

    let (min, max, step) = if let Some(rp) = range_part {
        let r_tokens: Vec<&str> = rp.split_whitespace().collect();
        let range_tok = r_tokens
            .first()
            .ok_or_else(|| format!("line {line_no}: missing `<min>..<max>` range in `param {name}`"))?;
        let (min_s, max_s) = range_tok
            .split_once("..")
            .ok_or_else(|| format!("line {line_no}: invalid range `{range_tok}` (expected min..max)"))?;
        let min: f32 = min_s
            .parse()
            .map_err(|_| format!("line {line_no}: invalid range min `{min_s}`"))?;
        let max: f32 = max_s
            .parse()
            .map_err(|_| format!("line {line_no}: invalid range max `{max_s}`"))?;
        if min > max {
            return Err(format!(
                "line {line_no}: invalid range {min}..{max} (min > max)"
            ));
        }
        let mut step = if (max - min) <= 2.0 { 0.05 } else { 0.5 };
        if let Some(pos) = r_tokens.iter().position(|&t| t == "step") {
            let s_tok = r_tokens
                .get(pos + 1)
                .ok_or_else(|| format!("line {line_no}: missing value after `step`"))?;
            step = s_tok
                .parse()
                .map_err(|_| format!("line {line_no}: invalid step `{s_tok}`"))?;
            if step <= 0.0 {
                return Err(format!("line {line_no}: step must be > 0"));
            }
        }
        (min, max, step)
    } else {
        // Rangeless parameter (e.g. Partdown 2 `param w = 40 mm`)
        let min = (value * 0.25).min(value - 1.0).max(0.1);
        let max = (value * 3.0).max(value + 20.0);
        let step = if value.abs() <= 5.0 { 0.1 } else { 0.5 };
        (min, max, step)
    };

    let label = label_opt.unwrap_or_else(|| name.replace('_', " "));
    Ok(ParamSpec {
        name,
        value,
        default: value,
        min,
        max,
        step,
        unit,
        label,
        line: line_no,
    })
}

/// Split `body` at the ` in <min>..<max>` range keyword, carefully ignoring a length unit `in`
/// when it is NOT immediately followed by `<num>..<num>`.
fn split_param_range(body: &str) -> (&str, Option<&str>) {
    let bytes = body.as_bytes();
    let mut i = 0;
    while i + 3 < bytes.len() {
        if bytes[i].is_ascii_whitespace()
            && &body[i + 1..i + 3] == "in"
            && (i + 3 == bytes.len() || bytes[i + 3].is_ascii_whitespace())
        {
            let after = body[i + 3..].trim_start();
            let first_tok = after.split_whitespace().next().unwrap_or("");
            if first_tok.contains("..") {
                return (body[..i].trim(), Some(after));
            }
        }
        i += 1;
    }
    (body.trim(), None)
}

fn parse_buy_stmt(rest: &str, line_no: usize) -> Result<BoughtSku, String> {
    let (lhs, rhs) = split_assign(rest, line_no, "buy")?;
    let name = lhs.trim().to_string();
    let rhs = rhs.trim();

    let Some(after_q) = rhs.strip_prefix('"') else {
        return Err(format!("line {line_no}: expected quoted SKU in `buy {name}`"));
    };
    let Some(end_q) = after_q.find('"') else {
        return Err(format!("line {line_no}: unterminated SKU string in `buy {name}`"));
    };
    let sku = after_q[..end_q].to_string();
    let tail = after_q[end_q + 1..].trim();

    let (meta_part, label_opt) = extract_trailing_label(tail);
    let tokens: Vec<&str> = meta_part.split_whitespace().collect();
    let mut qty = 1u32;
    let mut unit_cost_eur = lookup_sku(&sku).map(|s| s.unit_cost_eur).unwrap_or(0.0);
    let mut i = 0usize;
    while i < tokens.len() {
        match tokens[i] {
            "x" | "X" => {
                if let Some(q) = tokens.get(i + 1) {
                    qty = q
                        .parse()
                        .map_err(|_| format!("line {line_no}: invalid buy qty `{q}`"))?;
                    i += 2;
                    continue;
                }
            }
            "@" => {
                if let Some(p) = tokens.get(i + 1) {
                    let clean_p = p.trim_start_matches('€');
                    unit_cost_eur = clean_p
                        .parse()
                        .map_err(|_| format!("line {line_no}: invalid buy price `{p}`"))?;
                    i += 2;
                    continue;
                }
            }
            _ => {}
        }
        i += 1;
    }

    let label = label_opt
        .or_else(|| lookup_sku(&sku).map(|s| s.label.to_string()))
        .unwrap_or_else(|| sku.clone());
    Ok(BoughtSku {
        name,
        sku,
        label,
        qty,
        unit_cost_eur,
        line: line_no,
    })
}

fn parse_use_import(rest: &str, line: usize) -> Result<UseImport, String> {
    let (name, rhs) = split_assign(rest, line, "use")?;
    let rhs = rhs.trim();
    let Some(inner) = strip_call(rhs, "import") else {
        return Err(format!(
            "line {line}: expected `use <name> = import(\"path.step\")`, found `{rhs}`"
        ));
    };
    let path = parse_quoted_or_raw(inner.trim());
    if path.is_empty() {
        return Err(format!("line {line}: empty path in `import(...)`"));
    }
    Ok(UseImport {
        name: name.to_string(),
        path,
        line,
    })
}

fn extract_block<'a>(text: &'a str, line: usize, kind: &str) -> Result<(&'a str, &'a str), String> {
    let Some(open) = text.find('{') else {
        return Err(format!("line {line}: expected `{{` to open `{kind}` block"));
    };
    let Some(close) = text.rfind('}') else {
        return Err(format!("line {line}: expected `}}` to close `{kind}` block"));
    };
    if close < open {
        return Err(format!("line {line}: malformed braces in `{kind}` block"));
    }
    Ok((text[..open].trim(), &text[open + 1..close]))
}

fn parse_part_block(rest: &str, line: usize) -> Result<PartDecl, String> {
    let (header, body) = extract_block(rest, line, "part")?;
    let name = header.split_whitespace().next().unwrap_or("").trim();
    if name.is_empty() {
        return Err(format!("line {line}: missing part name after `part`"));
    }

    let mut decl = PartDecl {
        name: name.to_string(),
        line,
        material: None,
        process: None,
        color_hex: None,
        explode: None,
        made_by: None,
        stmts: Vec::new(),
        slicer_intents: Vec::new(),
    };

    let mut known_profiles: BTreeSet<String> = BTreeSet::new();
    let mut known_solids: BTreeSet<String> = BTreeSet::new();

    let inner_stmts = split_statements(body, line)?;
    for st in inner_stmts {
        let s = st.text.trim();
        let l = st.line;
        if s.is_empty() {
            continue;
        }
        if let Some(m) = s.strip_prefix("material")
            && (m.starts_with(char::is_whitespace) || m.starts_with('=') || m.starts_with(':'))
        {
            let val = m.trim().trim_start_matches(['=', ':']).trim();
            decl.material = Some(parse_quoted_or_raw(val));
        } else if let Some(p) = s.strip_prefix("process")
            && (p.starts_with(char::is_whitespace) || p.starts_with('=') || p.starts_with(':'))
        {
            let val = p.trim().trim_start_matches(['=', ':']).trim();
            decl.process = Some(normalize_process_tag(&parse_quoted_or_raw(val)));
        } else if let Some(mb) = s.strip_prefix("made_by")
            && (mb.starts_with(char::is_whitespace) || mb.starts_with('=') || mb.starts_with(':'))
        {
            let val = mb.trim().trim_start_matches(['=', ':']).trim();
            let raw = parse_quoted_or_raw(val);
            decl.made_by = Some(raw.clone());
            if decl.process.is_none() {
                decl.process = Some(normalize_process_tag(&raw));
            }
        } else if let Some(c) = s.strip_prefix("color")
            && (c.starts_with(char::is_whitespace) || c.starts_with('=') || c.starts_with(':'))
        {
            let val = c.trim().trim_start_matches(['=', ':']).trim();
            decl.color_hex = Some(parse_quoted_or_raw(val));
        } else if let Some(e) = s.strip_prefix("explode")
            && (e.starts_with(char::is_whitespace) || e.starts_with('('))
        {
            let (x, y, z) = parse_vec3_tuple(e.trim(), l, "explode")?;
            decl.explode = Some((x, y, z));
        } else if let Some(mb) = s.strip_prefix("made by ") {
            let raw = mb.trim().to_string();
            if decl.process.is_none() {
                let tag = normalize_process_tag(&raw);
                if !tag.is_empty() {
                    decl.process = Some(tag);
                }
            }
            decl.made_by = Some(raw);
        } else if let Some(face) = s.strip_prefix("bed on ") {
            decl.slicer_intents.push(SlicerIntent::BedOn {
                face: parse_quoted_or_raw(face.trim()),
                line: l,
            });
        } else if let Some(face) = s.strip_prefix("seam away from ") {
            decl.slicer_intents.push(SlicerIntent::SeamAwayFrom {
                face: parse_quoted_or_raw(face.trim()),
                line: l,
            });
        } else if let Some(rest_r) = s.strip_prefix("reinforce around ") {
            let (face_part, walls_part) = rest_r.split_once(',').unwrap_or((rest_r, ""));
            let walls = walls_part
                .split(':')
                .nth(1)
                .and_then(|w| w.trim().parse::<u32>().ok())
                .unwrap_or(4);
            decl.slicer_intents.push(SlicerIntent::ReinforceAround {
                face: parse_quoted_or_raw(face_part.trim()),
                walls,
                line: l,
            });
        } else if let Some(rest_seat) = s.strip_prefix("seat ")
            && !rest_seat.trim_start().starts_with('=')
        {
            decl.stmts.push(parse_seat_stmt(rest_seat.trim(), l)?);
        } else if let Some(rest_pipe) = s.strip_prefix("|>") {
            let op = parse_solid_pipe_op(rest_pipe.trim(), l)?;
            decl.stmts.push(PartStmt::PipeOnCurrent { op, line: l });
        } else if let Some(rest_let) = s.strip_prefix("let ") {
            let (var, rhs) = split_assign(rest_let.trim(), l, "let")?;
            push_binding_stmt(
                &mut decl.stmts,
                var,
                rhs,
                l,
                &mut known_profiles,
                &mut known_solids,
            )?;
        } else if let Some((lhs, rhs)) = split_top_level_once(s, '=') {
            let lhs = lhs.trim();
            let rhs = rhs.trim();
            if is_ident(lhs) {
                push_binding_stmt(
                    &mut decl.stmts,
                    lhs,
                    rhs,
                    l,
                    &mut known_profiles,
                    &mut known_solids,
                )?;
            } else {
                return Err(format!("line {l}: invalid assignment target `{lhs}`"));
            }
        } else if let Some(inner) = strip_call(s, "bore") {
            let spec = parse_bore_args(inner, l)?;
            let idx = decl.stmts.len();
            decl.stmts.push(PartStmt::FeatureBore {
                name: format!("bore_{idx}"),
                spec,
                line: l,
            });
        } else if let Some(inner) = strip_call(s, "pocket") {
            let spec = parse_pocket_args(inner, l)?;
            let idx = decl.stmts.len();
            decl.stmts.push(PartStmt::FeaturePocket {
                name: format!("pocket_{idx}"),
                spec,
                line: l,
            });
        } else if let Some(inner) = strip_call(s, "boss") {
            let spec = parse_boss_args(inner, l)?;
            let idx = decl.stmts.len();
            decl.stmts.push(PartStmt::FeatureBoss {
                name: format!("boss_{idx}"),
                spec,
                line: l,
            });
        } else {
            let solid = parse_solid_expr(s, l)?;
            decl.stmts.push(PartStmt::Solid {
                binding: None,
                expr: solid,
                line: l,
            });
        }
    }

    Ok(decl)
}

fn push_binding_stmt(
    stmts: &mut Vec<PartStmt>,
    var: &str,
    rhs: &str,
    line: usize,
    known_profiles: &mut BTreeSet<String>,
    known_solids: &mut BTreeSet<String>,
) -> Result<(), String> {
    if let Some(inner) = strip_call(rhs, "bore") {
        let spec = parse_bore_args(inner, line)?;
        stmts.push(PartStmt::FeatureBore {
            name: var.to_string(),
            spec,
            line,
        });
    } else if let Some(inner) = strip_call(rhs, "pocket") {
        let spec = parse_pocket_args(inner, line)?;
        stmts.push(PartStmt::FeaturePocket {
            name: var.to_string(),
            spec,
            line,
        });
    } else if let Some(inner) = strip_call(rhs, "boss") {
        let spec = parse_boss_args(inner, line)?;
        stmts.push(PartStmt::FeatureBoss {
            name: var.to_string(),
            spec,
            line,
        });
    } else if looks_like_solid_expr(rhs, known_solids) {
        let expr = parse_solid_expr(rhs, line)?;
        known_solids.insert(var.to_string());
        stmts.push(PartStmt::Solid {
            binding: Some(var.to_string()),
            expr,
            line,
        });
    } else if looks_like_profile_expr(rhs, known_profiles) {
        let expr = parse_profile_expr(rhs, line)?;
        known_profiles.insert(var.to_string());
        stmts.push(PartStmt::ProfileBinding {
            name: var.to_string(),
            expr,
            line,
        });
    } else {
        stmts.push(PartStmt::LetVar {
            name: var.to_string(),
            expr: rhs.to_string(),
            line,
        });
    }
    Ok(())
}

fn parse_seat_stmt(rest: &str, line: usize) -> Result<PartStmt, String> {
    // Forms:
    //   seat <buy_ref> in <face> at(x, y)
    //   seat <buy_ref> in <face> at: (x, y)
    //   seat <buy_ref> in <face> at (x, y), depth: 6 mm
    let Some((buy_part, after_in)) = rest.split_once(" in ") else {
        return Err(format!(
            "line {line}: expected `seat <buy_ref> in <face> at(x, y)`"
        ));
    };
    let buy_ref = buy_part.trim().to_string();

    let (face_part, at_part) = if let Some(idx) = after_in.find(" at") {
        (&after_in[..idx], after_in[idx + 3..].trim())
    } else {
        (after_in.trim(), "(0 mm, 0 mm)")
    };
    let face = parse_quoted_or_raw(face_part.trim());

    let at_clean = at_part.trim_start_matches(':').trim();
    let (tuple_str, tail) = extract_leading_parens(at_clean, line, "seat at(...)")?;
    let (at_x, at_y) = parse_vec2_tuple(&format!("({tuple_str})"), line, "seat at")?;
    let mut depth = None;
    let tail = tail.trim().trim_start_matches(',').trim();
    if let Some(d) = tail.strip_prefix("depth:") {
        let dv = d.trim();
        if dv != "through" {
            depth = Some(dv.to_string());
        }
    }

    Ok(PartStmt::SeatHardware {
        buy_ref,
        face,
        at_x,
        at_y,
        depth,
        line,
    })
}

fn normalize_process_tag(raw: &str) -> String {
    let lead = raw
        .trim()
        .split(|c: char| c.is_whitespace() || c == '(' || c == ',')
        .next()
        .unwrap_or("")
        .trim_matches('"')
        .to_ascii_lowercase();
    match lead.as_str() {
        "cnc" | "mill" | "milled" | "machined" | "lathe" | "turned" => "cnc".into(),
        "sheet" | "sheet_metal" | "sheetmetal" | "laser" | "bent" => "sheet".into(),
        "pcb" | "pcba" | "fr4" | "fr-4" => "pcb".into(),
        "print" | "fdm" | "sla" | "sls" | "3dp" => "print".into(),
        other => other.to_string(),
    }
}

fn parse_assembly_block(
    rest: &str,
    line: usize,
    env: &UnitEnv,
) -> Result<AssemblyBlock, String> {
    let (_, body) = extract_block(rest, line, "assembly")?;
    let mut asm = AssemblyBlock {
        line,
        placements: Vec::new(),
        mates: Vec::new(),
        joints: Vec::new(),
    };
    let stmts = split_statements(body, line)?;
    for st in stmts {
        let s = st.text.trim();
        let l = st.line;
        if s.is_empty() {
            continue;
        }
        if let Some(m) = s.strip_prefix("mate ") {
            let Some((a, b_raw)) = m.split_once(" to ") else {
                return Err(format!(
                    "line {l}: expected `mate <part_a>.<face_a> to <part_b>.<face_b> [gap: <L>]`, found `{s}`"
                ));
            };
            let (face_b_part, gap) = if let Some(gi) = b_raw.find("gap:") {
                let before = b_raw[..gi].trim().trim_end_matches(',').trim();
                let after = b_raw[gi + 4..].trim();
                let g = if after.is_empty() {
                    None
                } else {
                    Some(after.to_string())
                };
                (before, g)
            } else {
                (b_raw.trim(), None)
            };
            asm.mates.push(AssemblyMate {
                face_a: parse_quoted_or_raw(a.trim()),
                face_b: parse_quoted_or_raw(face_b_part),
                gap,
                line: l,
            });
            continue;
        }
        if let Some(j) = s.strip_prefix("joint ") {
            asm.joints.push(parse_joint_stmt(j.trim(), l, env)?);
            continue;
        }
        if let Some(exp) = s.strip_prefix("explode ") {
            let mut parts_iter = exp.trim().splitn(2, char::is_whitespace);
            let target = parts_iter.next().unwrap_or("").trim().to_string();
            let vec_str = parts_iter.next().unwrap_or("(0 mm, 0 mm, 0 mm)").trim();
            let explode = parse_vec3_tuple(vec_str, l, "assembly explode")?;
            asm.placements.push(AssemblyPlacement {
                target,
                alias: None,
                translate: None,
                rotate: None,
                explode: Some(explode),
                line: l,
            });
            continue;
        }
        let body_p = s
            .strip_prefix("place ")
            .or_else(|| s.strip_prefix("include "))
            .unwrap_or(s)
            .trim();
        let placement = parse_placement(body_p, l)?;
        asm.placements.push(placement);
    }
    Ok(asm)
}

fn parse_joint_stmt(rest: &str, line: usize, env: &UnitEnv) -> Result<JointDecl, String> {
    // Syntax:
    //   joint <name> = revolute|prismatic|helical|fixed(<parent>, <child>, axis: x|y|z, origin: (x, y, z), range: <lo>..<hi>)
    let (name_raw, rhs) = split_assign(rest, line, "joint")?;
    let name = name_raw.trim().to_string();
    if name.is_empty() || !is_ident(&name) {
        return Err(format!("line {line}: invalid joint name `{name_raw}`"));
    }

    let rhs = rhs.trim();
    let Some(open) = rhs.find('(') else {
        return Err(format!(
            "line {line}: expected `revolute|prismatic|helical|fixed(...)` in `joint {name}`, found `{rhs}`"
        ));
    };
    if !rhs.ends_with(')') {
        return Err(format!(
            "line {line}: expected closing `)` in `joint {name}`"
        ));
    }
    let kind = rhs[..open].trim().to_ascii_lowercase();
    const JOINT_KINDS: &[&str] = &["revolute", "prismatic", "helical", "fixed"];
    if !JOINT_KINDS.contains(&kind.as_str()) {
        let hint = closest_match(&kind, JOINT_KINDS.iter().copied())
            .map(|s| format!(" — did you mean `{s}`?"))
            .unwrap_or_default();
        return Err(format!(
            "line {line}: unknown joint type `{kind}` in `joint {name}`{hint} (expected: revolute, prismatic, helical, fixed)"
        ));
    }

    let inner = &rhs[open + 1..rhs.len() - 1];
    let args = split_args(inner, line)?;
    let mut parent: Option<String> = None;
    let mut child: Option<String> = None;
    let mut axis = [0.0f32, 0.0, 1.0];
    let mut origin_mm = [0.0f32, 0.0, 0.0];
    let mut range_min = 0.0f32;
    let mut range_max = 0.0f32;
    let mut pos_idx = 0usize;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "parent" => parent = Some(parse_quoted_or_raw(v)),
                "child" => child = Some(parse_quoted_or_raw(v)),
                "axis" => axis = parse_joint_axis(v, env, line)?,
                "origin" | "at" | "pivot" => {
                    let (xs, ys, zs) = parse_vec3_tuple(v, line, "joint `origin`")?;
                    origin_mm = [
                        eval_expr(&xs, env, line)?.expect_length(line, "joint `origin.x`")?,
                        eval_expr(&ys, env, line)?.expect_length(line, "joint `origin.y`")?,
                        eval_expr(&zs, env, line)?.expect_length(line, "joint `origin.z`")?,
                    ];
                }
                "range" | "limits" | "limit" => {
                    let (lo, hi) = parse_joint_range(v, &kind, env, line)?;
                    range_min = lo;
                    range_max = hi;
                }
                _ => {
                    let hint = closest_match(
                        k,
                        ["parent", "child", "axis", "origin", "pivot", "range", "limits"],
                    )
                    .map(|s| format!(" — did you mean `{s}`?"))
                    .unwrap_or_default();
                    return Err(format!(
                        "line {line}: unknown `joint` keyword `{k}`{hint}"
                    ));
                }
            }
        } else {
            match pos_idx {
                0 => parent = Some(parse_quoted_or_raw(arg)),
                1 => child = Some(parse_quoted_or_raw(arg)),
                _ => {
                    return Err(format!(
                        "line {line}: unexpected positional argument `{arg}` in `joint {name}`"
                    ));
                }
            }
            pos_idx += 1;
        }
    }

    let parent = parent
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("line {line}: missing parent part in `joint {name}`"))?;
    let child = child
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("line {line}: missing child part in `joint {name}`"))?;

    Ok(JointDecl {
        name,
        kind,
        parent,
        child,
        axis,
        origin_mm,
        range_min,
        range_max,
        line,
    })
}

fn parse_joint_axis(v: &str, env: &UnitEnv, line: usize) -> Result<[f32; 3], String> {
    let t = parse_quoted_or_raw(v);
    let lower = t.trim().to_ascii_lowercase();
    match lower.as_str() {
        "x" | "+x" => return Ok([1.0, 0.0, 0.0]),
        "-x" => return Ok([-1.0, 0.0, 0.0]),
        "y" | "+y" => return Ok([0.0, 1.0, 0.0]),
        "-y" => return Ok([0.0, -1.0, 0.0]),
        "z" | "+z" => return Ok([0.0, 0.0, 1.0]),
        "-z" => return Ok([0.0, 0.0, -1.0]),
        _ => {}
    }
    if t.trim().starts_with('(') {
        let (xs, ys, zs) = parse_vec3_tuple(&t, line, "joint `axis`")?;
        let x = eval_expr(&xs, env, line)?.value;
        let y = eval_expr(&ys, env, line)?.value;
        let z = eval_expr(&zs, env, line)?.value;
        let len = (x * x + y * y + z * z).sqrt();
        if len <= 1e-6 {
            return Err(format!("line {line}: joint `axis` vector cannot be zero"));
        }
        return Ok([x / len, y / len, z / len]);
    }
    Err(format!(
        "line {line}: invalid joint `axis` `{t}` (expected x, y, z, -x, -y, -z, or (ax, ay, az))"
    ))
}

fn parse_joint_range(
    v: &str,
    kind: &str,
    env: &UnitEnv,
    line: usize,
) -> Result<(f32, f32), String> {
    let (lo_raw, hi_raw) = v.split_once("..").ok_or_else(|| {
        format!("line {line}: expected `<lo>..<hi>` range in joint, got `{v}`")
    })?;
    let hi_q = eval_expr(hi_raw.trim(), env, line)?;
    let mut lo_q = eval_expr(lo_raw.trim(), env, line)?;
    if lo_q.dim == UnitDim::Scalar && hi_q.dim != UnitDim::Scalar {
        // Handle shorthand like `0..110 deg` or `10..50 mm` where the unit appears on the upper bound
        let scale = hi_raw
            .split_whitespace()
            .last()
            .and_then(parse_unit_token)
            .filter(|(d, _)| *d == hi_q.dim)
            .map(|(_, s)| s)
            .unwrap_or(1.0);
        lo_q = crate::units::Quantity::new(lo_q.value * scale, hi_q.dim);
    }
    if lo_q.dim != hi_q.dim {
        return Err(format!(
            "#UNIT! line {line}: joint range bounds must have matching units, got {} ({}) and {} ({})",
            lo_q.dim.name(),
            lo_q.dim.unit_label(),
            hi_q.dim.name(),
            hi_q.dim.unit_label()
        ));
    }
    match kind {
        "revolute" | "helical"
            if lo_q.dim != UnitDim::Angle && lo_q.dim != UnitDim::Scalar =>
        {
            return Err(format!(
                "#UNIT! line {line}: `{kind}` joint range expects Angle (deg/rad), got {} ({})",
                lo_q.dim.name(),
                lo_q.dim.unit_label()
            ));
        }
        "prismatic" if lo_q.dim != UnitDim::Length && lo_q.dim != UnitDim::Scalar => {
            return Err(format!(
                "#UNIT! line {line}: `prismatic` joint range expects Length (mm), got {} ({})",
                lo_q.dim.name(),
                lo_q.dim.unit_label()
            ));
        }
        _ => {}
    }
    if lo_q.value > hi_q.value {
        return Err(format!(
            "line {line}: invalid joint range {}..{} (min > max)",
            lo_q.value, hi_q.value
        ));
    }
    Ok((lo_q.value, hi_q.value))
}

fn parse_placement(s: &str, line: usize) -> Result<AssemblyPlacement, String> {
    // e.g. `plate at (10 mm, 0 mm, 0 mm) rotate (0 deg, 0 deg, 90 deg) as plate_2`
    let mut target = String::new();
    let mut alias = None;
    let mut translate = None;
    let mut rotate = None;

    let mut rem = s.trim();
    // Extract first identifier as target
    let end_id = rem
        .find(|c: char| !c.is_ascii_alphanumeric() && c != '_' && c != '-')
        .unwrap_or(rem.len());
    target.push_str(&rem[..end_id]);
    rem = rem[end_id..].trim();

    while !rem.is_empty() {
        if let Some(after) = rem.strip_prefix("at")
            && (after.starts_with(char::is_whitespace) || after.starts_with('('))
        {
            let (tup, tail) = extract_leading_parens(after.trim(), line, "place at")?;
            translate = Some(parse_vec3_tuple(&format!("({tup})"), line, "place at")?);
            rem = tail.trim();
        } else if let Some(after) = rem.strip_prefix("rotate")
            && (after.starts_with(char::is_whitespace) || after.starts_with('('))
        {
            let (tup, tail) = extract_leading_parens(after.trim(), line, "place rotate")?;
            rotate = Some(parse_vec3_tuple(&format!("({tup})"), line, "place rotate")?);
            rem = tail.trim();
        } else if let Some(after) = rem.strip_prefix("as ") {
            let after = after.trim();
            let end = after
                .find(char::is_whitespace)
                .unwrap_or(after.len());
            alias = Some(after[..end].to_string());
            rem = after[end..].trim();
        } else {
            return Err(format!(
                "line {line}: unexpected clause `{rem}` in assembly placement `{s}`"
            ));
        }
    }

    if target.is_empty() {
        return Err(format!("line {line}: missing part name in assembly placement"));
    }
    Ok(AssemblyPlacement {
        target,
        alias,
        translate,
        rotate,
        explode: None,
        line,
    })
}

fn parse_build_block(rest: &str, line: usize, env: &UnitEnv) -> Result<BuildBlock, String> {
    let (_, body) = extract_block(rest, line, "build")?;
    let mut bld = BuildBlock {
        line,
        ..BuildBlock::default()
    };
    let stmts = split_statements(body, line)?;
    for st in stmts {
        let s = st.text.trim();
        let l = st.line;
        if let Some(face) = s.strip_prefix("bed on ") {
            bld.slicer_intents.push(SlicerIntent::BedOn {
                face: parse_quoted_or_raw(face.trim()),
                line: l,
            });
        } else if let Some(face) = s.strip_prefix("seam away from ") {
            bld.slicer_intents.push(SlicerIntent::SeamAwayFrom {
                face: parse_quoted_or_raw(face.trim()),
                line: l,
            });
        } else if let Some(rest_r) = s.strip_prefix("reinforce around ") {
            let (face_part, walls_part) = rest_r.split_once(',').unwrap_or((rest_r, ""));
            let walls = walls_part
                .split(':')
                .nth(1)
                .and_then(|w| w.trim().parse::<u32>().ok())
                .unwrap_or(4);
            bld.slicer_intents.push(SlicerIntent::ReinforceAround {
                face: parse_quoted_or_raw(face_part.trim()),
                walls,
                line: l,
            });
        } else if let Some((k, v)) = split_top_level_once(s, '=') {
            match k.trim() {
                "printer" => bld.printer = Some(parse_quoted_or_raw(v.trim())),
                "material" => bld.material = Some(parse_quoted_or_raw(v.trim())),
                "nozzle" => {
                    let q = eval_expr(v.trim(), env, l)?;
                    bld.nozzle_mm = Some(q.expect_length(l, "build `nozzle`")?);
                }
                "layer" => {
                    let q = eval_expr(v.trim(), env, l)?;
                    bld.layer_mm = Some(q.expect_length(l, "build `layer`")?);
                }
                _ => {}
            }
        }
    }
    Ok(bld)
}

// ============================================================================
// 2D Profile & 3D Solid Expression Parsers
// ============================================================================

fn looks_like_profile_expr(s: &str, known_profiles: &BTreeSet<String>) -> bool {
    let t = s.trim();
    if looks_like_solid_inside_call(t) {
        return false;
    }
    let profile_calls = [
        "rect(",
        "rounded_rect(",
        "circle(",
        "slot(",
        "c_jaw(",
        "arch_profile(",
        "polygon(",
        "gear(",
        "union(",
        "intersect(",
        "subtract(",
    ];
    if profile_calls.iter().any(|h| t.contains(h)) {
        return true;
    }
    let first_ident = leading_ident(t);
    if let Some(id) = first_ident
        && known_profiles.contains(id)
    {
        return true;
    }
    if t.starts_with('(') {
        let inner = strip_outer_parens(t);
        if inner != t {
            return looks_like_profile_expr(inner, known_profiles);
        }
    }
    false
}

fn leading_ident(s: &str) -> Option<&str> {
    let t = s.trim();
    let end = t
        .find(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .unwrap_or(t.len());
    if end > 0 && is_ident(&t[..end]) {
        Some(&t[..end])
    } else {
        None
    }
}

fn looks_like_solid_inside_call(s: &str) -> bool {
    let solid_keywords = [
        "extrude(",
        "draft(",
        "draft_extrude(",
        "thread(",
        "helical_thread(",
        "loft(",
        "revolve(",
        "box(",
        "cylinder(",
        "cone(",
        "sphere(",
        "torus(",
        "sweep_helix(",
        "nurbs_canopy(",
        "nurbs_loft(",
        "sheet_bracket(",
        "sheet_flange(",
        "rib(",
        "import(",
    ];
    solid_keywords.iter().any(|k| s.contains(k))
}

fn references_known_solid(s: &str, known_solids: &BTreeSet<String>) -> bool {
    if known_solids.is_empty() {
        return false;
    }
    let bytes = s.as_bytes();
    let mut i = 0;
    let mut in_q = false;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
            i += 1;
            continue;
        }
        if !in_q && (b.is_ascii_alphabetic() || b == b'_') {
            let start = i;
            while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            if known_solids.contains(&s[start..i]) {
                return true;
            }
            continue;
        }
        i += 1;
    }
    false
}

fn looks_like_solid_expr(s: &str, known_solids: &BTreeSet<String>) -> bool {
    let t = s.trim();
    let heads = [
        "extrude(",
        "draft(",
        "draft_extrude(",
        "thread(",
        "helical_thread(",
        "loft(",
        "revolve(",
        "box(",
        "cylinder(",
        "cone(",
        "sphere(",
        "torus(",
        "sweep_helix(",
        "nurbs_canopy(",
        "nurbs_loft(",
        "sheet_bracket(",
        "sheet_flange(",
        "rib(",
        "import(",
    ];
    if heads.iter().any(|h| t.starts_with(h)) {
        return true;
    }
    if let Some(id) = leading_ident(t)
        && known_solids.contains(id)
    {
        return true;
    }
    if (t.starts_with("union(")
        || t.starts_with("subtract(")
        || t.starts_with("intersect(")
        || t.starts_with("translate(")
        || t.starts_with("rotate("))
        && (looks_like_solid_inside_call(t) || references_known_solid(t, known_solids))
    {
        return true;
    }
    if t.contains("|>")
        && (looks_like_solid_inside_call(t) || references_known_solid(t, known_solids))
    {
        return true;
    }
    false
}

pub fn parse_profile_expr(input: &str, line: usize) -> Result<ProfileExpr, String> {
    let s = strip_outer_parens(input.trim());

    // First split top-level binary `+`, `-`, `&` (lowest precedence, left-associative).
    // Note: binary `+`/`-`/`&` bind looser than `|>` when outside parens ONLY if we split `+`/`-`/`&` first!
    // E.g. `rect(40 mm, 20 mm) - (circle(8 mm) |> translate(5 mm, 0 mm))` OR
    // `rect(40 mm, 20 mm) - circle(8 mm) |> round(2 mm)`.
    // Wait: if the rightmost top-level operator is `|>`, let's check!
    // For `(rect(40 mm, 20 mm) + rect(10 mm, 30 mm)) |> round(2 mm)`, outer parens group the union,
    // while for `rect(40 mm, 20 mm) - circle(8 mm) |> translate(5 mm, 0 mm)` users expect `|>` on `circle`
    // OR on the whole profile! If we split `+`/`-`/`&` BEFORE `|>`, then:
    //   - `rect(40 mm, 20 mm) - circle(8 mm) |> translate(5 mm, 0 mm)` parses as `rect - (circle |> translate)`!
    //   - `(rect(40 mm, 20 mm) - circle(8 mm)) |> round(2 mm)` parses as `(rect - circle) |> round`!
    //   - `rect(40 mm, 20 mm) |> round(2 mm) |> translate(5 mm, 0 mm)` has no `+`/`-`/`&`, so splits `|>` cleanly!
    if let Some((lhs, op, rhs)) = split_last_top_level_binop(s, &['+', '-', '&']) {
        let a = Box::new(parse_profile_expr(lhs, line)?);
        let b = Box::new(parse_profile_expr(rhs, line)?);
        return Ok(match op {
            '+' => ProfileExpr::Union(a, b),
            '-' => ProfileExpr::Subtract(a, b),
            '&' => ProfileExpr::Intersect(a, b),
            _ => unreachable!(),
        });
    }

    // Next split `|>` pipe chain left-to-right
    let pipe_segs = split_top_level_pipes(s);
    if pipe_segs.len() > 1 {
        let mut expr = parse_profile_atom(pipe_segs[0], line)?;
        for seg in &pipe_segs[1..] {
            let op = parse_profile_pipe_op(seg, line)?;
            expr = ProfileExpr::Pipe {
                base: Box::new(expr),
                op,
                line,
            };
        }
        return Ok(expr);
    }

    parse_profile_atom(s, line)
}

fn parse_profile_atom(input: &str, line: usize) -> Result<ProfileExpr, String> {
    let s = strip_outer_parens(input.trim());
    if let Some(inner) = strip_call(s, "rect") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!("line {line}: `rect(w, h)` expects 2 arguments"));
        }
        return Ok(ProfileExpr::Rect {
            w: strip_kw(&args[0]),
            h: strip_kw(&args[1]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "rounded_rect") {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `rounded_rect(w, h, r)` expects 3 arguments"
            ));
        }
        return Ok(ProfileExpr::RoundedRect {
            w: strip_kw(&args[0]),
            h: strip_kw(&args[1]),
            r: strip_kw(&args[2]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "circle") {
        let args = split_args(inner, line)?;
        if args.len() != 1 {
            return Err(format!("line {line}: `circle(d)` expects 1 argument"));
        }
        let a = args[0].trim();
        if let Some(rv) = a.strip_prefix("r:").or_else(|| a.strip_prefix("radius:")) {
            return Ok(ProfileExpr::Circle {
                d: rv.trim().to_string(),
                is_radius: true,
                line,
            });
        }
        return Ok(ProfileExpr::Circle {
            d: strip_kw(a),
            is_radius: false,
            line,
        });
    }
    if let Some(inner) = strip_call(s, "slot") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!("line {line}: `slot(len, w)` expects 2 arguments"));
        }
        return Ok(ProfileExpr::Slot {
            len: strip_kw(&args[0]),
            w: strip_kw(&args[1]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "c_jaw") {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `c_jaw(opening, depth, wall)` expects 3 arguments"
            ));
        }
        return Ok(ProfileExpr::CJaw {
            opening: strip_kw(&args[0]),
            depth: strip_kw(&args[1]),
            wall: strip_kw(&args[2]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "arch_profile") {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `arch_profile(w, h, r)` expects 3 arguments"
            ));
        }
        return Ok(ProfileExpr::ArchProfile {
            w: strip_kw(&args[0]),
            h: strip_kw(&args[1]),
            r: strip_kw(&args[2]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "polygon") {
        let pts = parse_point2_list(inner.trim(), line, "polygon")?;
        return Ok(ProfileExpr::Polygon { pts, line });
    }
    if let Some(inner) = strip_call(s, "gear") {
        let args = split_args(inner, line)?;
        if args.len() < 2 || args.len() > 4 {
            return Err(format!(
                "line {line}: `gear(teeth, module[, bore[, pressure_angle]])` expects 2 to 4 arguments"
            ));
        }
        let mut teeth = None;
        let mut module = None;
        let mut bore = None;
        let mut pressure_angle = None;
        let mut pos_idx = 0usize;
        for arg in &args {
            if let Some((k, v)) = split_kw(arg) {
                match k {
                    "teeth" | "z" => teeth = Some(v.to_string()),
                    "module" | "m" => module = Some(v.to_string()),
                    "bore" | "bore_d" => bore = Some(v.to_string()),
                    "pressure_angle" | "pa" | "alpha" => pressure_angle = Some(v.to_string()),
                    _ => return Err(format!("line {line}: unknown `gear` keyword `{k}`")),
                }
            } else {
                match pos_idx {
                    0 => teeth = Some(arg.trim().to_string()),
                    1 => module = Some(arg.trim().to_string()),
                    2 => bore = Some(arg.trim().to_string()),
                    3 => pressure_angle = Some(arg.trim().to_string()),
                    _ => {}
                }
                pos_idx += 1;
            }
        }
        return Ok(ProfileExpr::Gear {
            teeth: teeth.ok_or_else(|| format!("line {line}: missing `teeth` in `gear(...)`"))?,
            module: module
                .ok_or_else(|| format!("line {line}: missing `module` in `gear(...)`"))?,
            bore: bore.unwrap_or_else(|| "0 mm".to_string()),
            pressure_angle,
            line,
        });
    }
    if let Some(inner) = strip_call(s, "union") {
        let args = split_args(inner, line)?;
        if args.len() < 2 {
            return Err(format!("line {line}: `union(a, b)` expects at least 2 profiles"));
        }
        let mut acc = parse_profile_expr(&args[0], line)?;
        for a in &args[1..] {
            acc = ProfileExpr::Union(Box::new(acc), Box::new(parse_profile_expr(a, line)?));
        }
        return Ok(acc);
    }
    if let Some(inner) = strip_call(s, "subtract") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!("line {line}: `subtract(a, b)` expects 2 profiles"));
        }
        return Ok(ProfileExpr::Subtract(
            Box::new(parse_profile_expr(&args[0], line)?),
            Box::new(parse_profile_expr(&args[1], line)?),
        ));
    }
    if let Some(inner) = strip_call(s, "intersect") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!("line {line}: `intersect(a, b)` expects 2 profiles"));
        }
        return Ok(ProfileExpr::Intersect(
            Box::new(parse_profile_expr(&args[0], line)?),
            Box::new(parse_profile_expr(&args[1], line)?),
        ));
    }
    if is_ident(s) {
        return Ok(ProfileExpr::Var {
            name: s.to_string(),
            line,
        });
    }
    let head = s.split('(').next().unwrap_or(s).trim();
    let hint = closest_match(
        head,
        [
            "rect",
            "rounded_rect",
            "circle",
            "slot",
            "c_jaw",
            "arch_profile",
            "polygon",
            "gear",
            "union",
            "subtract",
            "intersect",
        ],
    )
    .map(|m| format!(" — did you mean `{m}(...)`?"))
    .unwrap_or_default();
    Err(format!(
        "line {line}: unrecognized 2D profile expression `{s}`{hint}"
    ))
}

fn parse_profile_pipe_op(seg: &str, line: usize) -> Result<ProfilePipeOp, String> {
    let s = seg.trim();
    if let Some(inner) = strip_call(s, "round").or_else(|| strip_call(s, "fillet")) {
        return Ok(ProfilePipeOp::Round(strip_kw(inner.trim())));
    }
    if let Some(inner) = strip_call(s, "chamfer") {
        return Ok(ProfilePipeOp::Chamfer(strip_kw(inner.trim())));
    }
    if let Some(inner) = strip_call(s, "offset") {
        return Ok(ProfilePipeOp::Offset(strip_kw(inner.trim())));
    }
    if let Some(inner) = strip_call(s, "translate") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!(
                "line {line}: 2D `translate(x, y)` expects 2 arguments"
            ));
        }
        return Ok(ProfilePipeOp::Translate(
            strip_kw(&args[0]),
            strip_kw(&args[1]),
        ));
    }
    if let Some(inner) = strip_call(s, "rotate") {
        return Ok(ProfilePipeOp::Rotate(strip_kw(inner.trim())));
    }
    let head = s.split('(').next().unwrap_or(s).trim();
    let hint = closest_match(
        head,
        ["round", "fillet", "chamfer", "offset", "translate", "rotate"],
    )
    .map(|m| format!(" — did you mean `{m}(...)`?"))
    .unwrap_or_default();
    Err(format!(
        "line {line}: unknown 2D profile pipe modifier `{s}`{hint}"
    ))
}

pub fn parse_solid_expr(input: &str, line: usize) -> Result<SolidExpr, String> {
    let s = strip_outer_parens(input.trim());
    let pipe_segs = split_top_level_pipes(s);
    let mut expr = parse_solid_atom(pipe_segs[0], line)?;
    for seg in &pipe_segs[1..] {
        let op = parse_solid_pipe_op(seg, line)?;
        expr = SolidExpr::Pipe {
            base: Box::new(expr),
            op,
            line,
        };
    }
    Ok(expr)
}

fn parse_solid_atom(input: &str, line: usize) -> Result<SolidExpr, String> {
    let s = strip_outer_parens(input.trim());
    if let Some(inner) = strip_call(s, "extrude") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!(
                "line {line}: `extrude(profile, h)` expects 2 arguments"
            ));
        }
        let profile = parse_profile_expr(&args[0], line)?;
        return Ok(SolidExpr::Extrude {
            profile,
            height: strip_kw(&args[1]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "draft").or_else(|| strip_call(s, "draft_extrude")) {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `draft(profile, height, angle_deg)` expects 3 arguments"
            ));
        }
        let profile = parse_profile_expr(&strip_kw(&args[0]), line)?;
        return Ok(SolidExpr::Draft {
            profile,
            height: strip_kw(&args[1]),
            angle: strip_kw(&args[2]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "thread").or_else(|| strip_call(s, "helical_thread")) {
        let args = split_args(inner, line)?;
        if args.len() < 3 || args.len() > 4 {
            return Err(format!(
                "line {line}: `thread(major_d, pitch, length[, internal: true|false])` expects 3 or 4 arguments"
            ));
        }
        let mut major_d = None;
        let mut pitch = None;
        let mut length = None;
        let mut internal = false;
        let mut pos_idx = 0usize;
        for arg in &args {
            if let Some((k, v)) = split_kw(arg) {
                match k {
                    "major_d" | "d" | "diameter" => major_d = Some(v.to_string()),
                    "pitch" | "p" => pitch = Some(v.to_string()),
                    "length" | "len" | "h" => length = Some(v.to_string()),
                    "internal" => internal = v.eq_ignore_ascii_case("true"),
                    "external" => internal = !v.eq_ignore_ascii_case("true"),
                    _ => return Err(format!("line {line}: unknown `thread` keyword `{k}`")),
                }
            } else {
                match pos_idx {
                    0 => major_d = Some(arg.trim().to_string()),
                    1 => pitch = Some(arg.trim().to_string()),
                    2 => length = Some(arg.trim().to_string()),
                    3 => internal = arg.trim().eq_ignore_ascii_case("internal") || arg.trim().eq_ignore_ascii_case("true"),
                    _ => {}
                }
                pos_idx += 1;
            }
        }
        return Ok(SolidExpr::Thread {
            major_d: major_d
                .ok_or_else(|| format!("line {line}: missing `major_d` in `thread(...)`"))?,
            pitch: pitch.ok_or_else(|| format!("line {line}: missing `pitch` in `thread(...)`"))?,
            length: length
                .ok_or_else(|| format!("line {line}: missing `length` in `thread(...)`"))?,
            internal,
            line,
        });
    }
    if let Some(inner) = strip_call(s, "loft") {
        let sections = parse_loft_args(inner, line)?;
        return Ok(SolidExpr::Loft { sections, line });
    }
    if let Some(inner) = strip_call(s, "revolve") {
        let args = split_args(inner, line)?;
        if args.is_empty() || args.len() > 2 {
            return Err(format!(
                "line {line}: `revolve([(r, z), ...], angle)` expects 1 or 2 arguments"
            ));
        }
        let points = parse_point2_list(&args[0], line, "revolve")?;
        let angle = args
            .get(1)
            .map(|a| strip_kw(a))
            .unwrap_or_else(|| "360 deg".to_string());
        return Ok(SolidExpr::Revolve {
            points,
            angle,
            line,
        });
    }
    if let Some(inner) = strip_call(s, "box") {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!("line {line}: `box(w, d, h)` expects 3 arguments"));
        }
        return Ok(SolidExpr::Box {
            w: strip_kw(&args[0]),
            d: strip_kw(&args[1]),
            h: strip_kw(&args[2]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "cylinder") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!(
                "line {line}: `cylinder(d, h)` expects 2 arguments"
            ));
        }
        let a0 = args[0].trim();
        let (d, is_radius) = if let Some(r) = a0.strip_prefix("r:").or_else(|| a0.strip_prefix("radius:")) {
            (r.trim().to_string(), true)
        } else {
            (strip_kw(a0), false)
        };
        return Ok(SolidExpr::Cylinder {
            d,
            is_radius,
            h: strip_kw(&args[1]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "cone") {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `cone(d_bot, d_top, h)` expects 3 arguments"
            ));
        }
        return Ok(SolidExpr::Cone {
            d_bot: strip_kw(&args[0]),
            d_top: strip_kw(&args[1]),
            h: strip_kw(&args[2]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "sphere") {
        let args = split_args(inner, line)?;
        if args.len() != 1 {
            return Err(format!("line {line}: `sphere(d)` expects 1 argument"));
        }
        return Ok(SolidExpr::Sphere {
            d: strip_kw(&args[0]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "torus") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!(
                "line {line}: `torus(major_d, minor_d)` expects 2 arguments"
            ));
        }
        return Ok(SolidExpr::Torus {
            major_d: strip_kw(&args[0]),
            minor_d: strip_kw(&args[1]),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "sweep_helix") {
        return parse_sweep_helix_args(inner, line);
    }
    if let Some(inner) = strip_call(s, "nurbs_canopy").or_else(|| strip_call(s, "nurbs_loft")) {
        return parse_nurbs_canopy_args(inner, line);
    }
    if let Some(inner) = strip_call(s, "sheet_bracket").or_else(|| strip_call(s, "sheet_flange")) {
        return parse_sheet_bracket_args(inner, line);
    }
    if let Some(inner) = strip_call(s, "rib") {
        return parse_rib_args(inner, line);
    }
    if let Some(inner) = strip_call(s, "import") {
        let path = parse_quoted_or_raw(inner.trim());
        return Ok(SolidExpr::Import { path, line });
    }
    if let Some(inner) = strip_call(s, "union") {
        let args = split_args(inner, line)?;
        if args.len() < 2 {
            return Err(format!(
                "line {line}: `union(a, b)` expects at least 2 solid arguments"
            ));
        }
        let mut acc = parse_solid_expr(&args[0], line)?;
        for a in &args[1..] {
            acc = SolidExpr::Union {
                a: Box::new(acc),
                b: Box::new(parse_solid_expr(a, line)?),
                line,
            };
        }
        return Ok(acc);
    }
    if let Some(inner) = strip_call(s, "subtract") {
        let args = split_args(inner, line)?;
        if args.len() != 2 {
            return Err(format!(
                "line {line}: `subtract(base, tool)` expects 2 solid arguments"
            ));
        }
        return Ok(SolidExpr::Subtract {
            base: Box::new(parse_solid_expr(&args[0], line)?),
            tool: Box::new(parse_solid_expr(&args[1], line)?),
            line,
        });
    }
    if let Some(inner) = strip_call(s, "intersect") {
        let args = split_args(inner, line)?;
        if args.len() < 2 {
            return Err(format!(
                "line {line}: `intersect(a, b)` expects at least 2 solid arguments"
            ));
        }
        let mut acc = parse_solid_expr(&args[0], line)?;
        for a in &args[1..] {
            acc = SolidExpr::Intersect {
                a: Box::new(acc),
                b: Box::new(parse_solid_expr(a, line)?),
                line,
            };
        }
        return Ok(acc);
    }
    if let Some(inner) = strip_call(s, "translate") {
        let args = split_args(inner, line)?;
        if args.len() == 2 && args[0].trim().starts_with('(') {
            let (x, y, z) = parse_vec3_tuple(&args[0], line, "translate")?;
            let base = parse_solid_expr(&args[1], line)?;
            return Ok(SolidExpr::Pipe {
                base: Box::new(base),
                op: SolidPipeOp::Translate(x, y, z),
                line,
            });
        } else if args.len() == 4 {
            let base = parse_solid_expr(&args[0], line)?;
            return Ok(SolidExpr::Pipe {
                base: Box::new(base),
                op: SolidPipeOp::Translate(
                    strip_kw(&args[1]),
                    strip_kw(&args[2]),
                    strip_kw(&args[3]),
                ),
                line,
            });
        }
    }
    if let Some(inner) = strip_call(s, "rotate") {
        let args = split_args(inner, line)?;
        if args.len() == 2 && args[0].trim().starts_with('(') {
            let (rx, ry, rz) = parse_vec3_tuple(&args[0], line, "rotate")?;
            let base = parse_solid_expr(&args[1], line)?;
            return Ok(SolidExpr::Pipe {
                base: Box::new(base),
                op: SolidPipeOp::Rotate(rx, ry, rz),
                line,
            });
        } else if args.len() == 4 {
            let base = parse_solid_expr(&args[0], line)?;
            return Ok(SolidExpr::Pipe {
                base: Box::new(base),
                op: SolidPipeOp::Rotate(
                    strip_kw(&args[1]),
                    strip_kw(&args[2]),
                    strip_kw(&args[3]),
                ),
                line,
            });
        }
    }
    if is_ident(s) {
        return Ok(SolidExpr::Var {
            name: s.to_string(),
            line,
        });
    }
    let head = s.split('(').next().unwrap_or(s).trim();
    let hint = closest_match(
        head,
        [
            "extrude",
            "draft",
            "draft_extrude",
            "thread",
            "helical_thread",
            "loft",
            "revolve",
            "box",
            "cylinder",
            "cone",
            "sphere",
            "torus",
            "sweep_helix",
            "nurbs_canopy",
            "nurbs_loft",
            "sheet_bracket",
            "sheet_flange",
            "rib",
            "import",
            "union",
            "subtract",
            "intersect",
            "translate",
            "rotate",
        ],
    )
    .map(|m| format!(" — did you mean `{m}(...)`?"))
    .unwrap_or_default();
    Err(format!(
        "line {line}: unrecognized 3D solid expression `{s}`{hint}"
    ))
}

fn parse_sweep_helix_args(inner: &str, line: usize) -> Result<SolidExpr, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!(
            "line {line}: `sweep_helix(radius:, pitch:, turns:, wire_d:)` requires arguments"
        ));
    }
    let mut radius: Option<String> = None;
    let mut pitch: Option<String> = None;
    let mut turns: Option<String> = None;
    let mut wire_d: Option<String> = None;
    let mut left_hand = false;
    let mut segments_per_turn: Option<String> = None;
    let mut pos_idx = 0usize;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "radius" | "r" => radius = Some(v.to_string()),
                "pitch" | "p" => pitch = Some(v.to_string()),
                "turns" | "n" => turns = Some(v.to_string()),
                "wire_d" | "wire" | "d" | "diameter" => wire_d = Some(v.to_string()),
                "left_hand" | "lh" => left_hand = v.eq_ignore_ascii_case("true"),
                "segments_per_turn" | "segments" | "segs" => {
                    segments_per_turn = Some(v.to_string())
                }
                _ => {
                    let hint = closest_match(
                        k,
                        [
                            "radius",
                            "pitch",
                            "turns",
                            "wire_d",
                            "left_hand",
                            "segments_per_turn",
                        ],
                    )
                    .map(|m| format!(" — did you mean `{m}`?"))
                    .unwrap_or_default();
                    return Err(format!(
                        "line {line}: unknown `sweep_helix` keyword `{k}`{hint}"
                    ));
                }
            }
        } else {
            match pos_idx {
                0 => radius = Some(arg.trim().to_string()),
                1 => pitch = Some(arg.trim().to_string()),
                2 => turns = Some(arg.trim().to_string()),
                3 => wire_d = Some(arg.trim().to_string()),
                _ => {
                    return Err(format!(
                        "line {line}: unexpected positional arg `{arg}` in `sweep_helix`"
                    ));
                }
            }
            pos_idx += 1;
        }
    }

    Ok(SolidExpr::SweepHelix {
        radius: radius.ok_or_else(|| format!("line {line}: missing `radius` in `sweep_helix(...)`"))?,
        pitch: pitch.ok_or_else(|| format!("line {line}: missing `pitch` in `sweep_helix(...)`"))?,
        turns: turns.ok_or_else(|| format!("line {line}: missing `turns` in `sweep_helix(...)`"))?,
        wire_d: wire_d.ok_or_else(|| format!("line {line}: missing `wire_d` in `sweep_helix(...)`"))?,
        left_hand,
        segments_per_turn,
        line,
    })
}

fn parse_nurbs_canopy_args(inner: &str, line: usize) -> Result<SolidExpr, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!(
            "line {line}: `nurbs_canopy(w:, d:, crown_h:, thickness:[, port_d:])` requires arguments"
        ));
    }
    let mut w: Option<String> = None;
    let mut d: Option<String> = None;
    let mut crown_h: Option<String> = None;
    let mut thickness: Option<String> = None;
    let mut port_d: Option<String> = None;
    let mut port_u: Option<String> = None;
    let mut port_v: Option<String> = None;
    let mut pos_idx = 0usize;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "w" | "width" => w = Some(v.to_string()),
                "d" | "depth" | "l" | "length" => d = Some(v.to_string()),
                "crown_h" | "crown" | "h" | "height" => crown_h = Some(v.to_string()),
                "thickness" | "t" | "wall" => thickness = Some(v.to_string()),
                "port_d" | "hole_d" | "port" => port_d = Some(v.to_string()),
                "port_u" | "u" => port_u = Some(v.to_string()),
                "port_v" | "v" => port_v = Some(v.to_string()),
                _ => {
                    let hint = closest_match(
                        k,
                        [
                            "w", "width", "d", "depth", "crown_h", "thickness", "port_d", "port_u",
                            "port_v",
                        ],
                    )
                    .map(|m| format!(" — did you mean `{m}`?"))
                    .unwrap_or_default();
                    return Err(format!(
                        "line {line}: unknown `nurbs_canopy` keyword `{k}`{hint}"
                    ));
                }
            }
        } else {
            match pos_idx {
                0 => w = Some(arg.trim().to_string()),
                1 => d = Some(arg.trim().to_string()),
                2 => crown_h = Some(arg.trim().to_string()),
                3 => thickness = Some(arg.trim().to_string()),
                4 => port_d = Some(arg.trim().to_string()),
                _ => {
                    return Err(format!(
                        "line {line}: unexpected positional arg `{arg}` in `nurbs_canopy`"
                    ));
                }
            }
            pos_idx += 1;
        }
    }

    Ok(SolidExpr::NurbsCanopy {
        w: w.ok_or_else(|| format!("line {line}: missing `w` in `nurbs_canopy(...)`"))?,
        d: d.ok_or_else(|| format!("line {line}: missing `d` in `nurbs_canopy(...)`"))?,
        crown_h: crown_h
            .ok_or_else(|| format!("line {line}: missing `crown_h` in `nurbs_canopy(...)`"))?,
        thickness: thickness.unwrap_or_else(|| "2.4 mm".to_string()),
        port_d,
        port_u,
        port_v,
        line,
    })
}

fn parse_sheet_bracket_args(inner: &str, line: usize) -> Result<SolidExpr, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!(
            "line {line}: `sheet_bracket(w:, base_l:, flange_h:, thickness:, bend_r:)` requires arguments"
        ));
    }
    let mut w: Option<String> = None;
    let mut base_l: Option<String> = None;
    let mut flange_h: Option<String> = None;
    let mut thickness: Option<String> = None;
    let mut bend_r: Option<String> = None;
    let mut angle: Option<String> = None;
    let mut k_factor: Option<String> = None;
    let mut material: Option<String> = None;
    let mut u_channel = false;
    let mut pos_idx = 0usize;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "w" | "width" => w = Some(v.to_string()),
                "base_l" | "base" | "base_length" | "l" | "length" => base_l = Some(v.to_string()),
                "flange_h" | "flange" | "flange_height" | "h" | "height" => {
                    flange_h = Some(v.to_string())
                }
                "thickness" | "t" | "sheet_t" => thickness = Some(v.to_string()),
                "bend_r" | "r" | "radius" | "bend_radius" => bend_r = Some(v.to_string()),
                "angle" | "bend_angle" => angle = Some(v.to_string()),
                "k_factor" | "k" => k_factor = Some(v.to_string()),
                "material" | "mat" => material = Some(parse_quoted_or_raw(v)),
                "u_channel" | "channel" => u_channel = v.eq_ignore_ascii_case("true"),
                _ => {
                    let hint = closest_match(
                        k,
                        [
                            "w",
                            "base_l",
                            "flange_h",
                            "thickness",
                            "bend_r",
                            "angle",
                            "k_factor",
                            "material",
                            "u_channel",
                        ],
                    )
                    .map(|m| format!(" — did you mean `{m}`?"))
                    .unwrap_or_default();
                    return Err(format!(
                        "line {line}: unknown `sheet_bracket` keyword `{k}`{hint}"
                    ));
                }
            }
        } else {
            match pos_idx {
                0 => w = Some(arg.trim().to_string()),
                1 => base_l = Some(arg.trim().to_string()),
                2 => flange_h = Some(arg.trim().to_string()),
                3 => thickness = Some(arg.trim().to_string()),
                4 => bend_r = Some(arg.trim().to_string()),
                5 => angle = Some(arg.trim().to_string()),
                6 => k_factor = Some(arg.trim().to_string()),
                _ => {
                    return Err(format!(
                        "line {line}: unexpected positional arg `{arg}` in `sheet_bracket`"
                    ));
                }
            }
            pos_idx += 1;
        }
    }

    Ok(SolidExpr::SheetBracket {
        w: w.ok_or_else(|| format!("line {line}: missing `w` in `sheet_bracket(...)`"))?,
        base_l: base_l
            .ok_or_else(|| format!("line {line}: missing `base_l` in `sheet_bracket(...)`"))?,
        flange_h: flange_h
            .ok_or_else(|| format!("line {line}: missing `flange_h` in `sheet_bracket(...)`"))?,
        thickness: thickness.unwrap_or_else(|| "2.0 mm".to_string()),
        bend_r: bend_r.unwrap_or_else(|| "2.5 mm".to_string()),
        angle,
        k_factor,
        material,
        u_channel,
        line,
    })
}

fn parse_rib_args(inner: &str, line: usize) -> Result<SolidExpr, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!(
            "line {line}: `rib(w:, d:, h:, r_start:, r_end:)` requires arguments"
        ));
    }
    let mut w: Option<String> = None;
    let mut d: Option<String> = None;
    let mut h: Option<String> = None;
    let mut r_start: Option<String> = None;
    let mut r_end: Option<String> = None;
    let mut pos_idx = 0usize;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "w" | "width" | "l" | "length" => w = Some(v.to_string()),
                "d" | "depth" | "t" | "thickness" => d = Some(v.to_string()),
                "h" | "height" => h = Some(v.to_string()),
                "r_start" | "r0" | "r_a" | "r" | "fillet" => r_start = Some(v.to_string()),
                "r_end" | "r1" | "r_b" => r_end = Some(v.to_string()),
                _ => {
                    let hint = closest_match(k, ["w", "d", "h", "r_start", "r_end"])
                        .map(|m| format!(" — did you mean `{m}`?"))
                        .unwrap_or_default();
                    return Err(format!("line {line}: unknown `rib` keyword `{k}`{hint}"));
                }
            }
        } else {
            match pos_idx {
                0 => w = Some(arg.trim().to_string()),
                1 => d = Some(arg.trim().to_string()),
                2 => h = Some(arg.trim().to_string()),
                3 => r_start = Some(arg.trim().to_string()),
                4 => r_end = Some(arg.trim().to_string()),
                _ => {
                    return Err(format!(
                        "line {line}: unexpected positional arg `{arg}` in `rib`"
                    ));
                }
            }
            pos_idx += 1;
        }
    }

    let r0 = r_start.unwrap_or_else(|| "1.5 mm".to_string());
    let r1 = r_end.unwrap_or_else(|| r0.clone());
    Ok(SolidExpr::Rib {
        w: w.ok_or_else(|| format!("line {line}: missing `w` in `rib(...)`"))?,
        d: d.ok_or_else(|| format!("line {line}: missing `d` in `rib(...)`"))?,
        h: h.ok_or_else(|| format!("line {line}: missing `h` in `rib(...)`"))?,
        r_start: r0,
        r_end: r1,
        line,
    })
}

fn parse_solid_pipe_op(seg: &str, line: usize) -> Result<SolidPipeOp, String> {
    let s = seg.trim();
    if let Some(inner) = strip_call(s, "translate") {
        let args = split_args(inner, line)?;
        if args.len() == 1 && args[0].trim().starts_with('(') {
            let (x, y, z) = parse_vec3_tuple(&args[0], line, "translate")?;
            return Ok(SolidPipeOp::Translate(x, y, z));
        }
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `translate(x, y, z)` expects 3 arguments"
            ));
        }
        return Ok(SolidPipeOp::Translate(
            strip_kw(&args[0]),
            strip_kw(&args[1]),
            strip_kw(&args[2]),
        ));
    }
    if let Some(inner) = strip_call(s, "rotate") {
        let args = split_args(inner, line)?;
        if args.len() == 1 && args[0].trim().starts_with('(') {
            let (rx, ry, rz) = parse_vec3_tuple(&args[0], line, "rotate")?;
            return Ok(SolidPipeOp::Rotate(rx, ry, rz));
        }
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `rotate(rx, ry, rz)` expects 3 arguments"
            ));
        }
        return Ok(SolidPipeOp::Rotate(
            strip_kw(&args[0]),
            strip_kw(&args[1]),
            strip_kw(&args[2]),
        ));
    }
    if let Some(inner) = strip_call(s, "mirror") {
        let ax = parse_quoted_or_raw(inner.trim()).to_ascii_lowercase();
        if !matches!(ax.as_str(), "x" | "y" | "z") {
            return Err(format!(
                "line {line}: `mirror(axis)` expects `x`, `y`, or `z`, got `{ax}`"
            ));
        }
        return Ok(SolidPipeOp::Mirror(ax));
    }
    if let Some(inner) = strip_call(s, "shell") {
        let args = split_args(inner, line)?;
        if args.is_empty() || args.len() > 2 {
            return Err(format!(
                "line {line}: `shell(wall[, floor])` expects 1 or 2 arguments"
            ));
        }
        let wall = strip_kw(&args[0]);
        let floor = args.get(1).map(|a| strip_kw(a));
        return Ok(SolidPipeOp::Shell { wall, floor });
    }
    if let Some(inner) = strip_call(s, "chamfer") {
        return Ok(SolidPipeOp::Chamfer(strip_kw(inner.trim())));
    }
    if let Some(inner) = strip_call(s, "variable_fillet") {
        let args = split_args(inner, line)?;
        if args.len() == 1 {
            let r = strip_kw(&args[0]);
            return Ok(SolidPipeOp::VariableFillet {
                r_top: r.clone(),
                r_bottom: r,
                vary_perimeter: false,
            });
        }
        if args.len() != 2 {
            return Err(format!(
                "line {line}: `variable_fillet(r_top, r_bottom)` expects 2 arguments"
            ));
        }
        let vary_perimeter = args.iter().any(|a| {
            split_kw(a).is_some_and(|(k, _)| matches!(k, "r_start" | "r_end" | "r0" | "r1"))
        });
        return Ok(SolidPipeOp::VariableFillet {
            r_top: strip_kw(&args[0]),
            r_bottom: strip_kw(&args[1]),
            vary_perimeter,
        });
    }
    if let Some(inner) = strip_call(s, "trim_hole") {
        let args = split_args(inner, line)?;
        if args.is_empty() {
            return Err(format!(
                "line {line}: `trim_hole(u:, v:, d:)` requires at least a diameter argument"
            ));
        }
        let mut u = "0.5".to_string();
        let mut v = "0.5".to_string();
        let mut diameter: Option<String> = None;
        let mut is_radius = false;
        let mut pos_vals: Vec<String> = Vec::new();
        for arg in &args {
            if let Some((k, val)) = split_kw(arg) {
                match k {
                    "u" => u = val.to_string(),
                    "v" => v = val.to_string(),
                    "d" | "diameter" | "port_d" => {
                        diameter = Some(val.to_string());
                        is_radius = false;
                    }
                    "r" | "radius" => {
                        diameter = Some(val.to_string());
                        is_radius = true;
                    }
                    _ => {
                        let hint = closest_match(k, ["u", "v", "d", "diameter", "r", "radius"])
                            .map(|m| format!(" — did you mean `{m}`?"))
                            .unwrap_or_default();
                        return Err(format!(
                            "line {line}: unknown `trim_hole` keyword `{k}`{hint}"
                        ));
                    }
                }
            } else {
                pos_vals.push(arg.trim().to_string());
            }
        }
        if pos_vals.len() == 1 && diameter.is_none() {
            diameter = Some(pos_vals[0].clone());
        } else if pos_vals.len() == 3 && diameter.is_none() {
            u = pos_vals[0].clone();
            v = pos_vals[1].clone();
            diameter = Some(pos_vals[2].clone());
        } else if !pos_vals.is_empty() && diameter.is_some() {
            return Err(format!(
                "line {line}: unexpected positional arguments in `trim_hole(...)`"
            ));
        }
        let diameter = diameter
            .ok_or_else(|| format!("line {line}: missing diameter `d` in `trim_hole(...)`"))?;
        return Ok(SolidPipeOp::TrimHole {
            u,
            v,
            diameter,
            is_radius,
        });
    }
    if let Some(inner) = strip_call(s, "fillet").or_else(|| strip_call(s, "round")) {
        return Ok(SolidPipeOp::Fillet(strip_kw(inner.trim())));
    }
    if let Some(inner) = strip_call(s, "pattern_linear") {
        let args = split_args(inner, line)?;
        if args.len() != 4 {
            return Err(format!(
                "line {line}: `pattern_linear(count, dx, dy, dz)` expects 4 arguments"
            ));
        }
        return Ok(SolidPipeOp::PatternLinear {
            count: strip_kw(&args[0]),
            dx: strip_kw(&args[1]),
            dy: strip_kw(&args[2]),
            dz: strip_kw(&args[3]),
        });
    }
    if let Some(inner) = strip_call(s, "pattern_radial") {
        let args = split_args(inner, line)?;
        if args.len() < 2 || args.len() > 3 {
            return Err(format!(
                "line {line}: `pattern_radial(count, r[, axis])` expects 2 or 3 arguments"
            ));
        }
        let axis = args
            .get(2)
            .map(|a| parse_quoted_or_raw(&strip_kw(a)).to_ascii_lowercase())
            .unwrap_or_else(|| "z".to_string());
        return Ok(SolidPipeOp::PatternRadial {
            count: strip_kw(&args[0]),
            radius: strip_kw(&args[1]),
            axis,
        });
    }
    if let Some(inner) = strip_call(s, "split") {
        let args = split_args(inner, line)?;
        if args.len() != 3 {
            return Err(format!(
                "line {line}: `split(face, axis, offset)` expects 3 arguments"
            ));
        }
        return Ok(SolidPipeOp::Split {
            face: parse_quoted_or_raw(&strip_kw(&args[0])),
            axis: parse_quoted_or_raw(&strip_kw(&args[1])).to_ascii_lowercase(),
            offset: strip_kw(&args[2]),
        });
    }
    if let Some(inner) = strip_call(s, "bore") {
        let spec = parse_bore_args(inner, line)?;
        return Ok(SolidPipeOp::Bore { name: None, spec });
    }
    if let Some(inner) = strip_call(s, "pocket") {
        let spec = parse_pocket_args(inner, line)?;
        return Ok(SolidPipeOp::Pocket { name: None, spec });
    }
    if let Some(inner) = strip_call(s, "boss") {
        let spec = parse_boss_args(inner, line)?;
        return Ok(SolidPipeOp::Boss { name: None, spec });
    }
    if let Some(inner) = strip_call(s, "union") {
        let other = parse_solid_expr(inner.trim(), line)?;
        return Ok(SolidPipeOp::Union(Box::new(other)));
    }
    if let Some(inner) = strip_call(s, "subtract") {
        let tool = parse_solid_expr(inner.trim(), line)?;
        return Ok(SolidPipeOp::Subtract(Box::new(tool)));
    }
    if let Some(inner) = strip_call(s, "intersect") {
        let other = parse_solid_expr(inner.trim(), line)?;
        return Ok(SolidPipeOp::Intersect(Box::new(other)));
    }
    let head = s.split('(').next().unwrap_or(s).trim();
    let hint = closest_match(
        head,
        [
            "translate",
            "rotate",
            "mirror",
            "shell",
            "chamfer",
            "fillet",
            "round",
            "variable_fillet",
            "trim_hole",
            "pattern_linear",
            "pattern_radial",
            "split",
            "bore",
            "pocket",
            "boss",
            "union",
            "subtract",
            "intersect",
        ],
    )
    .map(|m| format!(" — did you mean `{m}(...)`?"))
    .unwrap_or_default();
    Err(format!(
        "line {line}: unknown 3D solid pipe modifier `{s}`{hint}"
    ))
}

fn parse_loft_args(inner: &str, line: usize) -> Result<Vec<LoftSectionDecl>, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!(
            "line {line}: `loft(...)` requires at least 2 cross-sections"
        ));
    }

    // Form 1: `loft([(profile0, z0), (profile1, z1), ...])`
    let raw_items: Vec<String> = if args.len() == 1 {
        let t = args[0].trim();
        let list_body = t
            .strip_prefix('[')
            .and_then(|x| x.strip_suffix(']'))
            .ok_or_else(|| {
                format!(
                    "line {line}: `loft(...)` expects 2+ `(profile, z)` sections or `[(profile, z), ...]`"
                )
            })?;
        split_args(list_body, line)?
    } else if args.len() == 3
        && !args[0].trim().starts_with('(')
        && !args[0].trim().starts_with("section(")
        && !args[1].trim().starts_with('(')
        && !args[1].trim().starts_with("section(")
    {
        // Form 3: shorthand `loft(bottom_profile, top_profile, height)`
        let p0 = parse_profile_expr(&strip_kw(&args[0]), line)?;
        let p1 = parse_profile_expr(&strip_kw(&args[1]), line)?;
        return Ok(vec![
            LoftSectionDecl {
                profile: p0,
                z: "0 mm".to_string(),
                rot: None,
                scale: None,
            },
            LoftSectionDecl {
                profile: p1,
                z: strip_kw(&args[2]),
                rot: None,
                scale: None,
            },
        ]);
    } else {
        // Form 2: `loft((profile0, z0), (profile1, z1), ...)` or `loft(section(...), section(...))`
        args
    };

    if raw_items.len() < 2 {
        return Err(format!(
            "line {line}: `loft(...)` requires at least 2 sections, got {}",
            raw_items.len()
        ));
    }

    let mut sections = Vec::with_capacity(raw_items.len());
    for item in &raw_items {
        let t = item.trim();
        let body = if let Some(sec_inner) = strip_call(t, "section") {
            sec_inner
        } else {
            strip_outer_parens(t)
        };
        let parts = split_args(body, line)?;
        if parts.len() < 2 || parts.len() > 4 {
            return Err(format!(
                "line {line}: loft section `{item}` must be `(profile, z[, rot[, scale]])`"
            ));
        }
        let mut profile = None;
        let mut z = None;
        let mut rot = None;
        let mut scale = None;
        let mut pos_idx = 0usize;
        for p in &parts {
            if let Some((k, v)) = split_kw(p) {
                match k {
                    "profile" | "p" => profile = Some(parse_profile_expr(v, line)?),
                    "z" | "height" => z = Some(v.to_string()),
                    "rot" | "rotate" | "angle" => rot = Some(v.to_string()),
                    "scale" => scale = Some(v.to_string()),
                    _ => return Err(format!("line {line}: unknown loft section keyword `{k}`")),
                }
            } else {
                match pos_idx {
                    0 => profile = Some(parse_profile_expr(p, line)?),
                    1 => z = Some(p.trim().to_string()),
                    2 => rot = Some(p.trim().to_string()),
                    3 => scale = Some(p.trim().to_string()),
                    _ => {}
                }
                pos_idx += 1;
            }
        }
        sections.push(LoftSectionDecl {
            profile: profile
                .ok_or_else(|| format!("line {line}: missing profile in loft section `{item}`"))?,
            z: z.ok_or_else(|| format!("line {line}: missing `z` in loft section `{item}`"))?,
            rot,
            scale,
        });
    }

    Ok(sections)
}

fn parse_bore_args(inner: &str, line: usize) -> Result<BoreDecl, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!("line {line}: `bore(...)` requires a diameter argument"));
    }
    let mut diameter: Option<String> = None;
    let mut at_x = "0 mm".to_string();
    let mut at_y = "0 mm".to_string();
    let mut depth: Option<String> = None;
    let mut counterbore: Option<(String, String)> = None;
    let mut chamfer: Option<String> = None;
    let mut axis = "z".to_string();
    let mut fit_hint: Option<String> = None;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "d" | "diameter" | "dia" => diameter = Some(v.to_string()),
                "at" => {
                    let (x, y) = parse_vec2_tuple(v, line, "bore `at`")?;
                    at_x = x;
                    at_y = y;
                }
                "depth" => {
                    if !v.eq_ignore_ascii_case("through") {
                        depth = Some(v.to_string());
                    }
                }
                "counterbore" | "cbore" => {
                    let (cd, ch) = parse_vec2_tuple(v, line, "bore `counterbore`")?;
                    counterbore = Some((cd, ch));
                }
                "chamfer" => chamfer = Some(v.to_string()),
                "axis" => axis = parse_quoted_or_raw(v).to_ascii_lowercase(),
                "fit" => fit_hint = Some(v.to_string()),
                _ => {
                    let hint = closest_match(
                        k,
                        [
                            "d",
                            "diameter",
                            "at",
                            "depth",
                            "counterbore",
                            "chamfer",
                            "axis",
                            "fit",
                        ],
                    )
                    .map(|m| format!(" — did you mean `{m}`?"))
                    .unwrap_or_default();
                    return Err(format!("line {line}: unknown `bore` keyword `{k}`{hint}"));
                }
            }
        } else if diameter.is_none() {
            diameter = Some(arg.trim().to_string());
        } else {
            return Err(format!("line {line}: unexpected positional arg `{arg}` in `bore`"));
        }
    }

    let diameter =
        diameter.ok_or_else(|| format!("line {line}: missing diameter in `bore(...)`"))?;
    Ok(BoreDecl {
        diameter,
        at_x,
        at_y,
        depth,
        counterbore,
        chamfer,
        axis,
        fit_hint,
    })
}

fn parse_pocket_args(inner: &str, line: usize) -> Result<PocketDecl, String> {
    let args = split_args(inner, line)?;
    if args.len() < 2 {
        return Err(format!(
            "line {line}: `pocket(profile, depth[, on: face])` expects at least 2 arguments"
        ));
    }
    let mut profile: Option<ProfileExpr> = None;
    let mut depth: Option<String> = None;
    let mut on_face: Option<String> = None;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "profile" => profile = Some(parse_profile_expr(v, line)?),
                "depth" => depth = Some(v.to_string()),
                "on" | "face" => on_face = Some(parse_quoted_or_raw(v)),
                _ => {
                    let hint = closest_match(k, ["profile", "depth", "on", "face"])
                        .map(|m| format!(" — did you mean `{m}`?"))
                        .unwrap_or_default();
                    return Err(format!("line {line}: unknown `pocket` keyword `{k}`{hint}"));
                }
            }
        } else if profile.is_none() {
            profile = Some(parse_profile_expr(arg, line)?);
        } else if depth.is_none() {
            depth = Some(arg.trim().to_string());
        } else {
            return Err(format!(
                "line {line}: unexpected positional arg `{arg}` in `pocket`"
            ));
        }
    }

    Ok(PocketDecl {
        profile: profile.ok_or_else(|| format!("line {line}: missing profile in `pocket`"))?,
        depth: depth.ok_or_else(|| format!("line {line}: missing depth in `pocket`"))?,
        on_face,
    })
}

fn parse_boss_args(inner: &str, line: usize) -> Result<BossDecl, String> {
    let args = split_args(inner, line)?;
    let mut at_x = "0 mm".to_string();
    let mut at_y = "0 mm".to_string();
    let mut od: Option<String> = None;
    let mut bore = "0 mm".to_string();
    let mut height: Option<String> = None;
    let mut pos_idx = 0usize;

    for arg in &args {
        if let Some((k, v)) = split_kw(arg) {
            match k {
                "at" => {
                    let (x, y) = parse_vec2_tuple(v, line, "boss `at`")?;
                    at_x = x;
                    at_y = y;
                }
                "od" | "outer_d" => od = Some(v.to_string()),
                "bore" | "id" | "bore_d" => bore = v.to_string(),
                "h" | "height" => height = Some(v.to_string()),
                _ => {
                    let hint = closest_match(k, ["at", "od", "bore", "h", "height"])
                        .map(|m| format!(" — did you mean `{m}`?"))
                        .unwrap_or_default();
                    return Err(format!("line {line}: unknown `boss` keyword `{k}`{hint}"));
                }
            }
        } else {
            match pos_idx {
                0 => od = Some(arg.trim().to_string()),
                1 => bore = arg.trim().to_string(),
                2 => height = Some(arg.trim().to_string()),
                _ => return Err(format!("line {line}: unexpected positional arg `{arg}` in `boss`")),
            }
            pos_idx += 1;
        }
    }

    Ok(BossDecl {
        at_x,
        at_y,
        od: od.ok_or_else(|| format!("line {line}: missing `od` in `boss(...)`"))?,
        bore,
        height: height.ok_or_else(|| format!("line {line}: missing `h` in `boss(...)`"))?,
    })
}

// ============================================================================
// `must` Unit Validation
// ============================================================================

fn validate_must_units(expr: &str, line: usize, env: &UnitEnv) -> Result<(), String> {
    let t = expr.trim();
    // `wall >= <val>` or `wall_around(face) >= <val>`
    if (t.starts_with("wall ") || t.starts_with("wall>") || t.starts_with("wall_around("))
        && let Some((_, rhs)) = t.split_once(">=")
    {
        let q = eval_expr(rhs.trim(), env, line)?;
        q.expect_length(line, "`must wall >= ...`")?;
    }
    // `printable(overhang <= <val>)`
    if let Some(inner) = strip_call(t, "printable")
        && let Some((_, rhs)) = inner.split_once("<=")
    {
        let q = eval_expr(rhs.trim(), env, line)?;
        q.expect_angle(line, "`must printable(overhang <= ...)`")?;
    }
    // `hold <force> ...`
    if let Some(rest) = t.strip_prefix("hold ") {
        let toks: Vec<&str> = rest.split_whitespace().collect();
        if toks.len() >= 2 && toks[0].parse::<f32>().is_ok() {
            let candidate = format!("{} {}", toks[0], toks[1]);
            let q = eval_expr(&candidate, env, line)?;
            q.expect_force(line, "`must hold ...`")?;
        }
    }
    // `fit(..., gap: a..b unit)`
    if let Some(inner) = strip_call(t, "fit")
        && let Some(idx) = inner.find("gap:")
    {
        let after = inner[idx + 4..].trim();
        let toks: Vec<&str> = after.split_whitespace().collect();
        if let Some(unit) = toks.get(1) {
            let u = unit.trim_end_matches([',', ')']);
            let q = quantity_from_unit(1.0, u, line)?;
            q.expect_length(line, "`must fit(..., gap: ...)`")?;
        } else {
            return Err(format!(
                "#UNIT! line {line}: missing length unit on `gap:` in `must fit(...)`"
            ));
        }
    }
    // v2.0 multi-physics clauses:
    // - `must keep <face> below <temp> C` / `must keep warp below <val> mm`
    if let Some(rest) = t.strip_prefix("keep ")
        && let Some((lhs, rhs)) = rest.split_once(" below ")
    {
        let toks: Vec<&str> = rhs.split_whitespace().collect();
        if toks.len() >= 2 && toks[0].parse::<f32>().is_ok() {
            let u = toks[1].trim_end_matches([',', ')']);
            let q = quantity_from_unit(toks[0].parse::<f32>().unwrap_or(1.0), u, line)?;
            if lhs.trim().eq_ignore_ascii_case("warp") {
                q.expect_length(line, "`must keep warp below ...`")?;
            }
        }
    }
    // - `must resonate above <freq> Hz`
    if let Some(rest) = t.strip_prefix("resonate above ") {
        let toks: Vec<&str> = rest.split_whitespace().collect();
        if toks.len() >= 2 && toks[0].parse::<f32>().is_ok() {
            let u = toks[1].trim_end_matches([',', ')']);
            let _ = quantity_from_unit(toks[0].parse::<f32>().unwrap_or(1.0), u, line)?;
        }
    }
    // - `must survive drop <h> m ...`
    if let Some(rest) = t.strip_prefix("survive drop ") {
        let toks: Vec<&str> = rest.split_whitespace().collect();
        if toks.len() >= 2 && toks[0].parse::<f32>().is_ok() {
            let u = toks[1].trim_end_matches([',', ')']);
            let q = quantity_from_unit(toks[0].parse::<f32>().unwrap_or(1.0), u, line)?;
            q.expect_length(line, "`must survive drop ...`")?;
        }
    }
    // - `must pull <force> N on <face>`
    if let Some(rest) = t.strip_prefix("pull ") {
        let toks: Vec<&str> = rest.split_whitespace().collect();
        if toks.len() >= 2 && toks[0].parse::<f32>().is_ok() {
            let candidate = format!("{} {}", toks[0], toks[1]);
            let q = eval_expr(&candidate, env, line)?;
            q.expect_force(line, "`must pull ...`")?;
        }
    }
    // - `must assemble <pct>% ...`
    if let Some(rest) = t.strip_prefix("assemble ") {
        let first = rest.split_whitespace().next().unwrap_or("");
        let clean = first.trim_end_matches('%');
        if !clean.is_empty() && clean.parse::<f32>().is_err() {
            return Err(format!(
                "#UNIT! line {line}: expected yield percentage in `must assemble ...`, found `{first}`"
            ));
        }
    }
    Ok(())
}

// ============================================================================
// v2.0 Multi-Physics Declaration Parsers (`heat`, `fan`, `magnet`, `motor`)
// ============================================================================

fn parse_heat_decl(rest: &str, raw: &str, line: usize) -> Result<HeatDecl, String> {
    // Form: `heat 15 W on pcb_soc.die` (also accepts `mW`, `kW`, `at`, `in`)
    let (power_part, target_part) = rest
        .split_once(" on ")
        .or_else(|| rest.split_once(" in "))
        .or_else(|| rest.split_once(" at "))
        .ok_or_else(|| {
            format!("line {line}: expected `heat <power> W on <face>`, found `{raw}`")
        })?;
    let toks: Vec<&str> = power_part.split_whitespace().collect();
    if toks.is_empty() {
        return Err(format!("line {line}: missing power in `{raw}`"));
    }
    let (num_s, unit_s) = if toks.len() >= 2 {
        (toks[0], toks[1])
    } else if let Some(n) = toks[0].strip_suffix("mW") {
        (n, "mW")
    } else if let Some(n) = toks[0].strip_suffix("kW") {
        (n, "kW")
    } else if let Some(n) = toks[0].strip_suffix('W') {
        (n, "W")
    } else {
        return Err(format!(
            "#UNIT! line {line}: missing power unit (`W`) in `{raw}`"
        ));
    };
    let val: f32 = num_s
        .parse()
        .map_err(|_| format!("line {line}: invalid power `{num_s}` in `{raw}`"))?;
    let scale = match unit_s {
        "W" => 1.0,
        "mW" => 0.001,
        "kW" => 1000.0,
        other => {
            return Err(format!(
                "#UNIT! line {line}: unsupported heat power unit `{other}` in `{raw}` (use W, mW, kW)"
            ));
        }
    };
    let target_face = parse_quoted_or_raw(
        target_part
            .split(',')
            .next()
            .unwrap_or("")
            .trim(),
    );
    if target_face.is_empty() {
        return Err(format!("line {line}: missing target face in `{raw}`"));
    }
    Ok(HeatDecl {
        power_w: val * scale,
        target_face,
        raw: raw.to_string(),
        line,
    })
}

fn parse_fan_decl(
    rest: &str,
    raw: &str,
    line: usize,
    env: &UnitEnv,
) -> Result<FanDecl, String> {
    // Form: `fan 4010 on pod_housing.intake, flow: 6.5 cfm`
    let (spec_part, after_on) = rest
        .split_once(" on ")
        .or_else(|| rest.split_once(" in "))
        .ok_or_else(|| {
            format!("line {line}: expected `fan <spec> on <face>, flow: <val> cfm`, found `{raw}`")
        })?;
    let spec = parse_quoted_or_raw(spec_part.trim());
    let (face_part, meta_part) = after_on.split_once(',').unwrap_or((after_on, ""));
    let target_face = parse_quoted_or_raw(face_part.trim());
    let mut flow_cfm = 6.5_f32;
    if !meta_part.trim().is_empty() {
        for clause in meta_part.split(',') {
            let c = clause.trim();
            if let Some(val_str) = c
                .strip_prefix("flow:")
                .or_else(|| c.strip_prefix("airflow:"))
            {
                let v = val_str.trim();
                let toks: Vec<&str> = v.split_whitespace().collect();
                if let Some(first) = toks.first() {
                    if let Ok(n) = first.parse::<f32>() {
                        flow_cfm = n;
                    } else if let Ok(q) = env.lookup_var(first, line) {
                        flow_cfm = q.value;
                    } else {
                        return Err(format!(
                            "line {line}: invalid fan flow `{v}` in `{raw}`"
                        ));
                    }
                }
            }
        }
    }
    Ok(FanDecl {
        spec,
        target_face,
        flow_cfm,
        raw: raw.to_string(),
        line,
    })
}

fn parse_magnet_decl(rest: &str, raw: &str, line: usize) -> Result<MagnetDecl, String> {
    // Form: `magnet "N52 6x3" in mag_lid.magnet`
    let (spec_part, target_part) = rest
        .split_once(" in ")
        .or_else(|| rest.split_once(" on "))
        .ok_or_else(|| {
            format!("line {line}: expected `magnet \"<spec>\" in <face>`, found `{raw}`")
        })?;
    let spec = parse_quoted_or_raw(spec_part.trim());
    let target_face = parse_quoted_or_raw(target_part.split(',').next().unwrap_or("").trim());
    if spec.is_empty() || target_face.is_empty() {
        return Err(format!("line {line}: incomplete magnet declaration `{raw}`"));
    }
    Ok(MagnetDecl {
        spec,
        target_face,
        raw: raw.to_string(),
        line,
    })
}

fn parse_motor_decl(
    rest: &str,
    raw: &str,
    line: usize,
    env: &UnitEnv,
) -> Result<MotorDecl, String> {
    // Form: `motor "NEMA17-42mm" on pod_housing.flange, torque: 0.45 N*m`
    let (spec_part, after_on) = rest
        .split_once(" on ")
        .or_else(|| rest.split_once(" in "))
        .ok_or_else(|| {
            format!(
                "line {line}: expected `motor \"<spec>\" on <face>, torque: <val> N*m`, found `{raw}`"
            )
        })?;
    let spec = parse_quoted_or_raw(spec_part.trim());
    let (face_part, meta_part) = after_on.split_once(',').unwrap_or((after_on, ""));
    let target_face = parse_quoted_or_raw(face_part.trim());
    let mut torque_nm = 0.45_f32;
    if !meta_part.trim().is_empty() {
        for clause in meta_part.split(',') {
            let c = clause.trim();
            if let Some(val_str) = c.strip_prefix("torque:") {
                let v = val_str.trim();
                let toks: Vec<&str> = v.split_whitespace().collect();
                if let Some(first) = toks.first() {
                    if let Ok(n) = first.parse::<f32>() {
                        let unit = toks.get(1).copied().unwrap_or("N*m");
                        let scale = if unit.eq_ignore_ascii_case("Nmm")
                            || unit.eq_ignore_ascii_case("N*mm")
                        {
                            0.001
                        } else {
                            1.0
                        };
                        torque_nm = n * scale;
                    } else if let Ok(q) = env.lookup_var(first, line) {
                        torque_nm = q.value;
                    } else {
                        return Err(format!(
                            "line {line}: invalid motor torque `{v}` in `{raw}`"
                        ));
                    }
                }
            }
        }
    }
    Ok(MotorDecl {
        spec,
        target_face,
        torque_nm,
        raw: raw.to_string(),
        line,
    })
}

// ============================================================================
// Low-Level Syntax Helpers
// ============================================================================

pub fn parse_quoted_or_raw(s: &str) -> String {
    let t = s.trim();
    if t.starts_with('"') && t.ends_with('"') && t.len() >= 2 {
        t[1..t.len() - 1].to_string()
    } else {
        t.to_string()
    }
}

pub fn extract_trailing_label(s: &str) -> (&str, Option<String>) {
    let t = s.trim_end();
    if let Some(stripped) = t.strip_suffix('"')
        && let Some(open) = stripped.rfind('"')
    {
        let label = stripped[open + 1..].to_string();
        let before = stripped[..open].trim_end();
        return (before, Some(label));
    }
    (t, None)
}

fn split_assign<'a>(s: &'a str, line: usize, kw: &str) -> Result<(&'a str, &'a str), String> {
    split_top_level_once(s, '=')
        .map(|(l, r)| (l.trim(), r.trim()))
        .ok_or_else(|| format!("line {line}: expected `=` in `{kw}` declaration"))
}

fn is_ident(s: &str) -> bool {
    !s.is_empty()
        && s.bytes()
            .enumerate()
            .all(|(i, b)| {
                if i == 0 {
                    b.is_ascii_alphabetic() || b == b'_'
                } else {
                    b.is_ascii_alphanumeric() || b == b'_'
                }
            })
}

fn strip_call<'a>(s: &'a str, fn_name: &str) -> Option<&'a str> {
    let t = s.trim();
    let rest = t.strip_prefix(fn_name)?;
    let rest = rest.trim_start();
    if !rest.starts_with('(') || !rest.ends_with(')') {
        return None;
    }
    // Verify the opening '(' matches the very last ')'
    let bytes = rest.as_bytes();
    let mut depth = 0i32;
    let mut in_q = false;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
        } else if !in_q {
            if b == b'(' {
                depth += 1;
            } else if b == b')' {
                depth -= 1;
                if depth == 0 && i + 1 < bytes.len() {
                    return None;
                }
            }
        }
    }
    if depth == 0 {
        Some(&rest[1..rest.len() - 1])
    } else {
        None
    }
}

fn strip_outer_parens(s: &str) -> &str {
    let mut t = s.trim();
    loop {
        if !(t.starts_with('(') && t.ends_with(')')) {
            return t;
        }
        let bytes = t.as_bytes();
        let mut depth = 0i32;
        let mut in_q = false;
        let mut wraps_all = true;
        for (i, &b) in bytes.iter().enumerate() {
            if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
                in_q = !in_q;
            } else if !in_q {
                if b == b'(' {
                    depth += 1;
                } else if b == b')' {
                    depth -= 1;
                    if depth == 0 && i + 1 < bytes.len() {
                        wraps_all = false;
                        break;
                    }
                }
            }
        }
        if wraps_all && depth == 0 {
            t = t[1..t.len() - 1].trim();
        } else {
            return t;
        }
    }
}

fn split_top_level_once(s: &str, needle: char) -> Option<(&str, &str)> {
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let chars: Vec<(usize, char)> = s.char_indices().collect();
    for (idx, &(byte_i, ch)) in chars.iter().enumerate() {
        if ch == '"' && (idx == 0 || chars[idx - 1].1 != '\\') {
            in_q = !in_q;
            continue;
        }
        if !in_q {
            match ch {
                '(' => p += 1,
                ')' => p -= 1,
                '[' => b += 1,
                ']' => b -= 1,
                '{' => c += 1,
                '}' => c -= 1,
                _ => {}
            }
            if ch == needle && p == 0 && b == 0 && c == 0 {
                // Skip `==`, `>=`, `<=`, `!=`
                let prev = idx.checked_sub(1).map(|k| chars[k].1);
                let next = chars.get(idx + 1).map(|k| k.1);
                if needle == '='
                    && (matches!(prev, Some('!' | '<' | '>' | '=')) || next == Some('='))
                {
                    continue;
                }
                return Some((&s[..byte_i], &s[byte_i + ch.len_utf8()..]));
            }
        }
    }
    None
}

fn split_top_level_pipes(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let mut start = 0usize;
    let mut i = 0usize;
    while i < bytes.len() {
        let ch = bytes[i];
        if ch == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
            i += 1;
            continue;
        }
        if !in_q {
            match ch {
                b'(' => p += 1,
                b')' => p -= 1,
                b'[' => b += 1,
                b']' => b -= 1,
                b'{' => c += 1,
                b'}' => c -= 1,
                b'|' if p == 0 && b == 0 && c == 0 && i + 1 < bytes.len() && bytes[i + 1] == b'>' =>
                {
                    out.push(s[start..i].trim());
                    i += 2;
                    start = i;
                    continue;
                }
                _ => {}
            }
        }
        i += 1;
    }
    out.push(s[start..].trim());
    out
}

fn split_last_top_level_binop<'a>(s: &'a str, ops: &[char]) -> Option<(&'a str, char, &'a str)> {
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let mut last: Option<(usize, char)> = None;
    let chars: Vec<(usize, char)> = s.char_indices().collect();
    for (idx, &(byte_i, ch)) in chars.iter().enumerate() {
        if ch == '"' && (idx == 0 || chars[idx - 1].1 != '\\') {
            in_q = !in_q;
            continue;
        }
        if !in_q {
            match ch {
                '(' => p += 1,
                ')' => p -= 1,
                '[' => b += 1,
                ']' => b -= 1,
                '{' => c += 1,
                '}' => c -= 1,
                _ if p == 0 && b == 0 && c == 0 && ops.contains(&ch) => {
                    // Require non-empty LHS so leading unary `-` is not mistaken for binary `-`
                    if !s[..byte_i].trim().is_empty() {
                        last = Some((byte_i, ch));
                    }
                }
                _ => {}
            }
        }
    }
    last.map(|(bi, op)| (s[..bi].trim(), op, s[bi + op.len_utf8()..].trim()))
}

fn split_args(s: &str, line: usize) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut p = 0i32;
    let mut b = 0i32;
    let mut c = 0i32;
    let mut in_q = false;
    let chars: Vec<char> = s.chars().collect();
    for (i, &ch) in chars.iter().enumerate() {
        if ch == '"' && (i == 0 || chars[i - 1] != '\\') {
            in_q = !in_q;
            cur.push(ch);
            continue;
        }
        if !in_q {
            match ch {
                '(' => p += 1,
                ')' => p -= 1,
                '[' => b += 1,
                ']' => b -= 1,
                '{' => c += 1,
                '}' => c -= 1,
                ',' if p == 0 && b == 0 && c == 0 => {
                    out.push(cur.trim().to_string());
                    cur.clear();
                    continue;
                }
                _ => {}
            }
        }
        cur.push(ch);
    }
    if p != 0 || b != 0 || c != 0 {
        return Err(format!("line {line}: unbalanced delimiters in argument list `{s}`"));
    }
    if !cur.trim().is_empty() {
        out.push(cur.trim().to_string());
    }
    Ok(out)
}

fn split_kw(arg: &str) -> Option<(&str, &str)> {
    let (k, v) = split_top_level_once(arg, ':')?;
    let k = k.trim();
    if is_ident(k) {
        Some((k, v.trim()))
    } else {
        None
    }
}

fn strip_kw(arg: &str) -> String {
    if let Some((_, v)) = split_kw(arg) {
        v.to_string()
    } else {
        arg.trim().to_string()
    }
}

fn extract_leading_parens<'a>(
    s: &'a str,
    line: usize,
    ctx: &str,
) -> Result<(&'a str, &'a str), String> {
    let t = s.trim();
    if !t.starts_with('(') {
        return Err(format!("line {line}: expected `(...)` in `{ctx}`, found `{t}`"));
    }
    let bytes = t.as_bytes();
    let mut depth = 0i32;
    let mut in_q = false;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'"' && (i == 0 || bytes[i - 1] != b'\\') {
            in_q = !in_q;
        } else if !in_q {
            if b == b'(' {
                depth += 1;
            } else if b == b')' {
                depth -= 1;
                if depth == 0 {
                    return Ok((&t[1..i], &t[i + 1..]));
                }
            }
        }
    }
    Err(format!("line {line}: unclosed `(` in `{ctx}`"))
}

fn parse_vec2_tuple(s: &str, line: usize, ctx: &str) -> Result<(String, String), String> {
    let inner = strip_outer_parens(s.trim());
    let args = split_args(inner, line)?;
    if args.len() != 2 {
        return Err(format!(
            "line {line}: expected 2D tuple `(x, y)` in `{ctx}`, got `{s}`"
        ));
    }
    Ok((args[0].clone(), args[1].clone()))
}

fn parse_vec3_tuple(s: &str, line: usize, ctx: &str) -> Result<(String, String, String), String> {
    let inner = strip_outer_parens(s.trim());
    let args = split_args(inner, line)?;
    if args.len() != 3 {
        return Err(format!(
            "line {line}: expected 3D tuple `(x, y, z)` in `{ctx}`, got `{s}`"
        ));
    }
    Ok((args[0].clone(), args[1].clone(), args[2].clone()))
}

fn parse_point2_list(s: &str, line: usize, ctx: &str) -> Result<Vec<(String, String)>, String> {
    let t = s.trim();
    let inner = t
        .strip_prefix('[')
        .and_then(|x| x.strip_suffix(']'))
        .ok_or_else(|| format!("line {line}: expected `[(x, y), ...]` list in `{ctx}`"))?;
    let items = split_args(inner, line)?;
    let mut out = Vec::with_capacity(items.len());
    for it in items {
        out.push(parse_vec2_tuple(&it, line, ctx)?);
    }
    Ok(out)
}

pub fn summarize_must(expr: &str) -> String {
    if expr.starts_with("watertight") {
        "Solid manifold topology".into()
    } else if expr.starts_with("fit(") {
        format!("Calibrated bore fit: {expr}")
    } else if expr.starts_with("no_clash") {
        format!("Zero interference: {expr}")
    } else if expr.starts_with("swing_clear") {
        format!("Kinematic sweep: {expr}")
    } else if expr.starts_with("wall") {
        format!("Minimum wall: {expr}")
    } else if expr.starts_with("printable") {
        format!("Printability check: {expr}")
    } else if expr.starts_with("hold ") {
        format!("Load strength: {expr}")
    } else if expr.starts_with("keep warp ") {
        format!("Print warpage guard: {expr}")
    } else if expr.starts_with("keep ") {
        format!("Thermal guard: {expr}")
    } else if expr.starts_with("resonate ") {
        format!("Modal resonance guard: {expr}")
    } else if expr.starts_with("survive drop ") {
        format!("Drop impact survival: {expr}")
    } else if expr.starts_with("pull ") {
        format!("Magnetic pull force: {expr}")
    } else if expr.starts_with("assemble ") {
        format!("Monte Carlo assembly yield: {expr}")
    } else {
        expr.to_string()
    }
}
