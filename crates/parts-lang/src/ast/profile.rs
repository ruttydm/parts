//! Parse planar profiles, boolean operations and profile pipelines.

use super::syntax::{
    is_ident, parse_point2_list, split_args, split_kw, split_last_top_level_binop,
    split_top_level_pipes, strip_call, strip_kw, strip_outer_parens,
};
use super::types::{ProfileExpr, ProfilePipeOp};
use crate::units::closest_match;

pub fn parse_profile_expr(input: &str, line: usize) -> Result<ProfileExpr, String> {
    let s = strip_outer_parens(input.trim());

    // Split at the last top-level boolean operator for left associativity.
    // Pipelines bind more tightly, so `a - b |> op` means `a - (b |> op)`.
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
            return Err(format!(
                "line {line}: `union(a, b)` expects at least 2 profiles"
            ));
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
        [
            "round",
            "fillet",
            "chamfer",
            "offset",
            "translate",
            "rotate",
        ],
    )
    .map(|m| format!(" — did you mean `{m}(...)`?"))
    .unwrap_or_default();
    Err(format!(
        "line {line}: unknown 2D profile pipe modifier `{s}`{hint}"
    ))
}
