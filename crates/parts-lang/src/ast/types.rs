//! Program declarations, shape expressions and traversal of part dependencies.

use crate::units::collect_expr_idents;
use crate::{BoughtSku, MustRule, ParamSpec};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Top-level declarations of a `.parts` or Partdown program.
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
    BedOn {
        face: String,
        line: usize,
    },
    SeamAwayFrom {
        face: String,
        line: usize,
    },
    ReinforceAround {
        face: String,
        walls: u32,
        line: usize,
    },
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
    Rect {
        w: String,
        h: String,
        line: usize,
    },
    RoundedRect {
        w: String,
        h: String,
        r: String,
        line: usize,
    },
    Circle {
        d: String,
        is_radius: bool,
        line: usize,
    },
    Slot {
        len: String,
        w: String,
        line: usize,
    },
    CJaw {
        opening: String,
        depth: String,
        wall: String,
        line: usize,
    },
    ArchProfile {
        w: String,
        h: String,
        r: String,
        line: usize,
    },
    Polygon {
        pts: Vec<(String, String)>,
        line: usize,
    },
    Gear {
        teeth: String,
        module: String,
        bore: String,
        pressure_angle: Option<String>,
        line: usize,
    },
    Var {
        name: String,
        line: usize,
    },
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
    Shell {
        wall: String,
        floor: Option<String>,
    },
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
        ProfileExpr::RoundedRect { w, h, r, .. } | ProfileExpr::ArchProfile { w, h, r, .. } => {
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
        SolidPipeOp::TrimHole { u, v, diameter, .. } => {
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
