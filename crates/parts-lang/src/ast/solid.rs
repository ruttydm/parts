//! Parse solid expressions, feature arguments and solid pipelines.

use super::profile::parse_profile_expr;
use super::syntax::{
    is_ident, parse_point2_list, parse_quoted_or_raw, parse_vec2_tuple, parse_vec3_tuple,
    split_args, split_kw, split_top_level_pipes, strip_call, strip_kw, strip_outer_parens,
};
use super::types::{
    BoreDecl, BossDecl, LoftSectionDecl, PocketDecl, ProfileExpr, SolidExpr, SolidPipeOp,
};
use crate::units::closest_match;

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
                    3 => {
                        internal = arg.trim().eq_ignore_ascii_case("internal")
                            || arg.trim().eq_ignore_ascii_case("true")
                    }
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
            return Err(format!("line {line}: `cylinder(d, h)` expects 2 arguments"));
        }
        let a0 = args[0].trim();
        let (d, is_radius) =
            if let Some(r) = a0.strip_prefix("r:").or_else(|| a0.strip_prefix("radius:")) {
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
                op: SolidPipeOp::Rotate(strip_kw(&args[1]), strip_kw(&args[2]), strip_kw(&args[3])),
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
        radius: radius
            .ok_or_else(|| format!("line {line}: missing `radius` in `sweep_helix(...)`"))?,
        pitch: pitch
            .ok_or_else(|| format!("line {line}: missing `pitch` in `sweep_helix(...)`"))?,
        turns: turns
            .ok_or_else(|| format!("line {line}: missing `turns` in `sweep_helix(...)`"))?,
        wire_d: wire_d
            .ok_or_else(|| format!("line {line}: missing `wire_d` in `sweep_helix(...)`"))?,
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
                            "w",
                            "width",
                            "d",
                            "depth",
                            "crown_h",
                            "thickness",
                            "port_d",
                            "port_u",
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

pub(super) fn parse_solid_pipe_op(seg: &str, line: usize) -> Result<SolidPipeOp, String> {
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

pub(super) fn parse_bore_args(inner: &str, line: usize) -> Result<BoreDecl, String> {
    let args = split_args(inner, line)?;
    if args.is_empty() {
        return Err(format!(
            "line {line}: `bore(...)` requires a diameter argument"
        ));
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
            return Err(format!(
                "line {line}: unexpected positional arg `{arg}` in `bore`"
            ));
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

pub(super) fn parse_pocket_args(inner: &str, line: usize) -> Result<PocketDecl, String> {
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

pub(super) fn parse_boss_args(inner: &str, line: usize) -> Result<BossDecl, String> {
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
                _ => {
                    return Err(format!(
                        "line {line}: unexpected positional arg `{arg}` in `boss`"
                    ));
                }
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
