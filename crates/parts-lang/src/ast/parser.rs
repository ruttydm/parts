//! Parse program headers, declarations, part blocks, assemblies and build rules.

use super::physics::{parse_fan_decl, parse_heat_decl, parse_magnet_decl, parse_motor_decl};
use super::profile::parse_profile_expr;
use super::solid::{
    parse_bore_args, parse_boss_args, parse_pocket_args, parse_solid_expr, parse_solid_pipe_op,
};
use super::syntax::{
    extract_leading_parens, extract_trailing_label, is_ident, parse_quoted_or_raw,
    parse_vec2_tuple, parse_vec3_tuple, split_args, split_assign, split_kw, split_statements,
    split_top_level_once, strip_call, strip_outer_parens,
};
use super::types::{
    AssemblyBlock, AssemblyMate, AssemblyPlacement, BuildBlock, JointDecl, LetBinding, PartDecl,
    PartStmt, PartsProgram, SlicerIntent, UseImport,
};
use crate::hardware::lookup_sku;
use crate::units::{
    UnitDim, UnitEnv, closest_match, eval_expr, parse_unit_token, quantity_from_unit,
};
use crate::{BoughtSku, MustRule, ParamSpec};
use std::collections::BTreeSet;

/// Parse core declarations after project-specific syntax has been resolved.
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
        (
            if v.is_empty() {
                "2".into()
            } else {
                v.to_string()
            },
            true,
        )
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
    let mut v4 = crate::v4_dsl::V4Declarations::default();
    let mut v6 = crate::v6_dsl::V6Declarations::default();
    let mut v7 = crate::v7_dsl::V7Declarations::default();
    let mut v8 = crate::v8_dsl::V8Declarations::default();

    for stmt in &stmts[idx..] {
        let text = stmt.text.trim();
        let line = stmt.line;
        if text.is_empty() {
            continue;
        }

        if v4.consume(text, line)?
            || v6.consume(text, line)?
            || v7.consume(text, line)?
            || v8.consume(text, line)?
        {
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
            && (rest.is_empty() || rest.starts_with(char::is_whitespace) || rest.starts_with('{'))
        {
            let asm = parse_assembly_block(rest.trim(), line, &check_env)?;
            prog.assembly = Some(asm);
        } else if let Some(rest) = text.strip_prefix("joint ") {
            let joint = parse_joint_stmt(rest.trim(), line, &check_env)?;
            prog.joints.push(joint);
        } else if let Some(rest) = text.strip_prefix("build")
            && (rest.is_empty() || rest.starts_with(char::is_whitespace) || rest.starts_with('{'))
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
                        [
                            "name", "title", "model", "printer", "material", "nozzle", "layer",
                        ],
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
            return Err(format!(
                "line {line}: unrecognized statement `{text}`{hint}"
            ));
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
        let range_tok = r_tokens.first().ok_or_else(|| {
            format!("line {line_no}: missing `<min>..<max>` range in `param {name}`")
        })?;
        let (min_s, max_s) = range_tok.split_once("..").ok_or_else(|| {
            format!("line {line_no}: invalid range `{range_tok}` (expected min..max)")
        })?;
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
        return Err(format!(
            "line {line_no}: expected quoted SKU in `buy {name}`"
        ));
    };
    let Some(end_q) = after_q.find('"') else {
        return Err(format!(
            "line {line_no}: unterminated SKU string in `buy {name}`"
        ));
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
        return Err(format!(
            "line {line}: expected `}}` to close `{kind}` block"
        ));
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

fn parse_assembly_block(rest: &str, line: usize, env: &UnitEnv) -> Result<AssemblyBlock, String> {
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
                        [
                            "parent", "child", "axis", "origin", "pivot", "range", "limits",
                        ],
                    )
                    .map(|s| format!(" — did you mean `{s}`?"))
                    .unwrap_or_default();
                    return Err(format!("line {line}: unknown `joint` keyword `{k}`{hint}"));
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
    let (lo_raw, hi_raw) = v
        .split_once("..")
        .ok_or_else(|| format!("line {line}: expected `<lo>..<hi>` range in joint, got `{v}`"))?;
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
        "revolute" | "helical" if lo_q.dim != UnitDim::Angle && lo_q.dim != UnitDim::Scalar => {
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
            let end = after.find(char::is_whitespace).unwrap_or(after.len());
            alias = Some(after[..end].to_string());
            rem = after[end..].trim();
        } else {
            return Err(format!(
                "line {line}: unexpected clause `{rem}` in assembly placement `{s}`"
            ));
        }
    }

    if target.is_empty() {
        return Err(format!(
            "line {line}: missing part name in assembly placement"
        ));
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

const SOLID_CALLS: &[&str] = &[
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

fn looks_like_solid_inside_call(s: &str) -> bool {
    SOLID_CALLS.iter().any(|k| s.contains(k))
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
    if SOLID_CALLS.iter().any(|h| t.starts_with(h)) {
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
            quantity_from_unit(toks[0].parse::<f32>().unwrap_or(1.0), u, line)?;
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
