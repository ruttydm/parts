//! Evaluate profiles, solids, pipeline operations and named part features.

use super::assembly::translate_scene_mesh;
use super::geometry::{
    build_nurbs_canopy_solid, build_rib_solid, build_sheet_bracket_solid, build_sweep_helix_solid,
    parse_nurbs_holes_meta,
};
use super::material::preserve_solid_metadata;
use super::{format_ref_error, rename_imported_mesh, resolve_import_path};
use crate::ast::{
    BoreDecl, BossDecl, PartsProgram, PocketDecl, ProfileExpr, ProfilePipeOp, SheetDecl, SolidExpr,
    SolidPipeOp,
};
use crate::units::{UnitEnv, closest_match, eval_expr};
use parts_geom::{
    BRepSolid, BoreSpec, LoftSection, MirrorAxis, Profile2D, SceneMesh, ThreadSpec, Vec2, Vec3,
    boolean_intersect, boolean_subtract, boolean_union, draft_extrude, fillet_edges,
    fillet_top_bottom_edges, helical_thread, involute_gear_2d, loft, ops, shell_solid,
    variable_fillet,
};
use std::collections::BTreeMap;
use std::path::Path;

pub(super) fn eval_profile_expr(
    expr: &ProfileExpr,
    env: &UnitEnv,
    profiles: &BTreeMap<String, Profile2D>,
) -> Result<Profile2D, String> {
    match expr {
        ProfileExpr::Rect { w, h, line } => {
            let w = eval_expr(w, env, *line)?.expect_length(*line, "`rect` width")?;
            let h = eval_expr(h, env, *line)?.expect_length(*line, "`rect` height")?;
            Ok(Profile2D::rect(w, h))
        }
        ProfileExpr::RoundedRect { w, h, r, line } => {
            let w = eval_expr(w, env, *line)?.expect_length(*line, "`rounded_rect` width")?;
            let h = eval_expr(h, env, *line)?.expect_length(*line, "`rounded_rect` height")?;
            let r = eval_expr(r, env, *line)?.expect_length(*line, "`rounded_rect` radius")?;
            Ok(Profile2D::rounded_rect(w, h, r))
        }
        ProfileExpr::Circle { d, is_radius, line } => {
            let v = eval_expr(d, env, *line)?.expect_length(*line, "`circle` diameter")?;
            let dia = if *is_radius { v * 2.0 } else { v };
            Ok(Profile2D::circle(dia))
        }
        ProfileExpr::Slot { len, w, line } => {
            let len = eval_expr(len, env, *line)?.expect_length(*line, "`slot` length")?;
            let w = eval_expr(w, env, *line)?.expect_length(*line, "`slot` width")?;
            Ok(Profile2D::slot(len, w))
        }
        ProfileExpr::CJaw {
            opening,
            depth,
            wall,
            line,
        } => {
            let opening =
                eval_expr(opening, env, *line)?.expect_length(*line, "`c_jaw` opening")?;
            let depth = eval_expr(depth, env, *line)?.expect_length(*line, "`c_jaw` depth")?;
            let wall = eval_expr(wall, env, *line)?.expect_length(*line, "`c_jaw` wall")?;
            Ok(Profile2D::c_jaw(opening, depth, wall))
        }
        ProfileExpr::ArchProfile { w, h, r, line } => {
            let w = eval_expr(w, env, *line)?.expect_length(*line, "`arch_profile` width")?;
            let h = eval_expr(h, env, *line)?.expect_length(*line, "`arch_profile` height")?;
            let r = eval_expr(r, env, *line)?.expect_length(*line, "`arch_profile` radius")?;
            Ok(Profile2D::arch_profile(w, h, r))
        }
        ProfileExpr::Polygon { pts, line } => {
            let mut v = Vec::with_capacity(pts.len());
            for (xs, ys) in pts {
                let x = eval_expr(xs, env, *line)?.expect_length(*line, "`polygon` x")?;
                let y = eval_expr(ys, env, *line)?.expect_length(*line, "`polygon` y")?;
                v.push(Vec2::new(x, y));
            }
            Ok(Profile2D::polygon(&v))
        }
        ProfileExpr::Gear {
            teeth,
            module,
            bore,
            pressure_angle,
            line,
        } => {
            let z = eval_expr(teeth, env, *line)?
                .expect_scalar(*line, "`gear` teeth")?
                .round()
                .max(6.0) as u32;
            let m = eval_expr(module, env, *line)?.expect_length(*line, "`gear` module")?;
            let bore_d = eval_expr(bore, env, *line)?.expect_length(*line, "`gear` bore")?;
            let pa = match pressure_angle {
                Some(pa_s) => {
                    eval_expr(pa_s, env, *line)?.expect_angle(*line, "`gear` pressure_angle")?
                }
                None => 20.0,
            };
            Ok(involute_gear_2d(z, m, pa, bore_d))
        }
        ProfileExpr::Var { name, line } => profiles.get(name).cloned().ok_or_else(|| {
            let hint = closest_match(name, profiles.keys().map(String::as_str))
                .map(|s| format!(" — did you mean `{s}`?"))
                .unwrap_or_default();
            format!("line {line}: unknown 2D profile variable `{name}`{hint}")
        }),
        ProfileExpr::Union(a, b) => {
            let pa = eval_profile_expr(a, env, profiles)?;
            let pb = eval_profile_expr(b, env, profiles)?;
            Ok(parts_geom::union_2d(&pa, &pb))
        }
        ProfileExpr::Subtract(a, b) => {
            let pa = eval_profile_expr(a, env, profiles)?;
            let pb = eval_profile_expr(b, env, profiles)?;
            Ok(parts_geom::subtract_2d(&pa, &pb))
        }
        ProfileExpr::Intersect(a, b) => {
            let pa = eval_profile_expr(a, env, profiles)?;
            let pb = eval_profile_expr(b, env, profiles)?;
            Ok(parts_geom::intersect_2d(&pa, &pb))
        }
        ProfileExpr::Pipe { base, op, line } => {
            let p = eval_profile_expr(base, env, profiles)?;
            match op {
                ProfilePipeOp::Round(r_s) => {
                    let r = eval_expr(r_s, env, *line)?.expect_length(*line, "2D `round`")?;
                    Ok(p.round_corners(r))
                }
                ProfilePipeOp::Chamfer(d_s) => {
                    let d = eval_expr(d_s, env, *line)?.expect_length(*line, "2D `chamfer`")?;
                    Ok(p.chamfer_corners(d))
                }
                ProfilePipeOp::Offset(d_s) => {
                    let d = eval_expr(d_s, env, *line)?.expect_length(*line, "2D `offset`")?;
                    Ok(p.offset(d))
                }
                ProfilePipeOp::Translate(xs, ys) => {
                    let dx = eval_expr(xs, env, *line)?.expect_length(*line, "2D `translate` x")?;
                    let dy = eval_expr(ys, env, *line)?.expect_length(*line, "2D `translate` y")?;
                    Ok(p.translate(dx, dy))
                }
                ProfilePipeOp::Rotate(deg_s) => {
                    let deg =
                        eval_expr(deg_s, env, *line)?.expect_angle(*line, "2D `rotate` angle")?;
                    Ok(p.rotate(deg))
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn eval_solid_expr(
    expr: &SolidExpr,
    part_name: &str,
    prog: &PartsProgram,
    env: &UnitEnv,
    profiles: &BTreeMap<String, Profile2D>,
    solid_vars: &BTreeMap<String, Vec<BRepSolid>>,
    source_path: Option<&Path>,
    ref_errors: &mut Vec<String>,
    feature_lines: &mut Vec<(String, usize)>,
    sheet_decls: &mut Vec<SheetDecl>,
    _line: usize,
) -> Result<(Vec<BRepSolid>, Vec<SceneMesh>), String> {
    match expr {
        SolidExpr::Extrude {
            profile,
            height,
            line,
        } => {
            let prof = eval_profile_expr(profile, env, profiles)?;
            let h = eval_expr(height, env, *line)?.expect_length(*line, "`extrude` height")?;
            let solid = ops::extrude(&prof, h, part_name)?;
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Draft {
            profile,
            height,
            angle,
            line,
        } => {
            let prof = eval_profile_expr(profile, env, profiles)?;
            let h = eval_expr(height, env, *line)?.expect_length(*line, "`draft` height")?;
            let deg = eval_expr(angle, env, *line)?.expect_angle(*line, "`draft` angle")?;
            let solid = draft_extrude(&prof, h, deg, part_name)?;
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Thread {
            major_d,
            pitch,
            length,
            internal,
            line,
        } => {
            let d = eval_expr(major_d, env, *line)?.expect_length(*line, "`thread` major_d")?;
            let p = eval_expr(pitch, env, *line)?.expect_length(*line, "`thread` pitch")?;
            let len = eval_expr(length, env, *line)?.expect_length(*line, "`thread` length")?;
            let spec = if *internal {
                ThreadSpec::internal_metric(d, p, len)
            } else {
                ThreadSpec::external_metric(d, p, len)
            };
            let solid = helical_thread(&spec, part_name)?;
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Loft { sections, line } => {
            let mut loft_secs = Vec::with_capacity(sections.len());
            for sec in sections {
                let prof = eval_profile_expr(&sec.profile, env, profiles)?;
                let z = eval_expr(&sec.z, env, *line)?.expect_length(*line, "`loft` section z")?;
                let mut ls = LoftSection::new(prof, z);
                if let Some(rot_s) = &sec.rot {
                    ls.rot_deg =
                        eval_expr(rot_s, env, *line)?.expect_angle(*line, "`loft` section rot")?;
                }
                if let Some(sc_s) = &sec.scale {
                    ls.scale = eval_expr(sc_s, env, *line)?
                        .expect_scalar(*line, "`loft` section scale")?;
                }
                loft_secs.push(ls);
            }
            let solid = loft(&loft_secs, part_name)?;
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Revolve {
            points,
            angle,
            line,
        } => {
            let mut rz = Vec::with_capacity(points.len());
            for (rs, zs) in points {
                let r = eval_expr(rs, env, *line)?.expect_length(*line, "`revolve` r")?;
                let z = eval_expr(zs, env, *line)?.expect_length(*line, "`revolve` z")?;
                rz.push((r, z));
            }
            let deg = eval_expr(angle, env, *line)?.expect_angle(*line, "`revolve` angle")?;
            let solid = ops::revolve(&rz, deg, part_name)?;
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Box { w, d, h, line } => {
            let w = eval_expr(w, env, *line)?.expect_length(*line, "`box` width")?;
            let d = eval_expr(d, env, *line)?.expect_length(*line, "`box` depth")?;
            let h = eval_expr(h, env, *line)?.expect_length(*line, "`box` height")?;
            Ok((vec![ops::box_solid(w, d, h, part_name)?], Vec::new()))
        }
        SolidExpr::Cylinder {
            d,
            is_radius,
            h,
            line,
        } => {
            let v = eval_expr(d, env, *line)?.expect_length(*line, "`cylinder` diameter")?;
            let dia = if *is_radius { v * 2.0 } else { v };
            let h = eval_expr(h, env, *line)?.expect_length(*line, "`cylinder` height")?;
            Ok((vec![ops::cylinder_solid(dia, h, part_name)?], Vec::new()))
        }
        SolidExpr::Cone {
            d_bot,
            d_top,
            h,
            line,
        } => {
            let db = eval_expr(d_bot, env, *line)?.expect_length(*line, "`cone` d_bot")?;
            let dt = eval_expr(d_top, env, *line)?.expect_length(*line, "`cone` d_top")?;
            let h = eval_expr(h, env, *line)?.expect_length(*line, "`cone` height")?;
            Ok((vec![ops::cone_solid(db, dt, h, part_name)?], Vec::new()))
        }
        SolidExpr::Sphere { d, line } => {
            let d = eval_expr(d, env, *line)?.expect_length(*line, "`sphere` diameter")?;
            Ok((vec![ops::sphere_solid(d, part_name)?], Vec::new()))
        }
        SolidExpr::Torus {
            major_d,
            minor_d,
            line,
        } => {
            let maj = eval_expr(major_d, env, *line)?.expect_length(*line, "`torus` major_d")?;
            let min = eval_expr(minor_d, env, *line)?.expect_length(*line, "`torus` minor_d")?;
            Ok((vec![ops::torus_solid(maj, min, part_name)?], Vec::new()))
        }
        SolidExpr::SweepHelix {
            radius,
            pitch,
            turns,
            wire_d,
            left_hand,
            segments_per_turn,
            line,
        } => {
            let r = eval_expr(radius, env, *line)?.expect_length(*line, "`sweep_helix` radius")?;
            let p = eval_expr(pitch, env, *line)?.expect_length(*line, "`sweep_helix` pitch")?;
            let t = eval_expr(turns, env, *line)?.expect_scalar(*line, "`sweep_helix` turns")?;
            let wd = eval_expr(wire_d, env, *line)?.expect_length(*line, "`sweep_helix` wire_d")?;
            let segs = match segments_per_turn {
                Some(s) => eval_expr(s, env, *line)?
                    .expect_scalar(*line, "`sweep_helix` segments_per_turn")?
                    .round()
                    .clamp(8.0, 64.0) as usize,
                None => 24,
            };
            let solid = build_sweep_helix_solid(r, p, t, wd, *left_hand, segs, part_name, *line)?;
            feature_lines.push(("helix".into(), *line));
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::NurbsCanopy {
            w,
            d,
            crown_h,
            thickness,
            port_d,
            port_u,
            port_v,
            line,
        } => {
            let w_mm = eval_expr(w, env, *line)?.expect_length(*line, "`nurbs_canopy` w")?;
            let d_mm = eval_expr(d, env, *line)?.expect_length(*line, "`nurbs_canopy` d")?;
            let ch_mm =
                eval_expr(crown_h, env, *line)?.expect_length(*line, "`nurbs_canopy` crown_h")?;
            let th_mm = eval_expr(thickness, env, *line)?
                .expect_length(*line, "`nurbs_canopy` thickness")?;
            let mut holes = Vec::new();
            if let Some(pd_s) = port_d {
                let pd_mm =
                    eval_expr(pd_s, env, *line)?.expect_length(*line, "`nurbs_canopy` port_d")?;
                let pu = match port_u {
                    Some(us) => eval_expr(us, env, *line)?
                        .expect_scalar(*line, "`nurbs_canopy` port_u")?
                        .clamp(0.1, 0.9),
                    None => 0.5,
                };
                let pv = match port_v {
                    Some(vs) => eval_expr(vs, env, *line)?
                        .expect_scalar(*line, "`nurbs_canopy` port_v")?
                        .clamp(0.1, 0.9),
                    None => 0.5,
                };
                if pd_mm > 0.1 {
                    holes.push((f64::from(pu), f64::from(pv), f64::from(pd_mm)));
                }
            }
            let solid =
                build_nurbs_canopy_solid(w_mm, d_mm, ch_mm, th_mm, &holes, part_name, *line)?;
            feature_lines.push(("skin".into(), *line));
            feature_lines.push(("inner_skin".into(), *line));
            if !holes.is_empty() {
                feature_lines.push(("port".into(), *line));
            }
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::SheetBracket {
            w,
            base_l,
            flange_h,
            thickness,
            bend_r,
            angle,
            k_factor,
            material,
            u_channel,
            line,
        } => {
            let w_mm = eval_expr(w, env, *line)?.expect_length(*line, "`sheet_bracket` w")?;
            let bl_mm =
                eval_expr(base_l, env, *line)?.expect_length(*line, "`sheet_bracket` base_l")?;
            let fh_mm = eval_expr(flange_h, env, *line)?
                .expect_length(*line, "`sheet_bracket` flange_h")?;
            let t_mm = eval_expr(thickness, env, *line)?
                .expect_length(*line, "`sheet_bracket` thickness")?;
            let br_mm =
                eval_expr(bend_r, env, *line)?.expect_length(*line, "`sheet_bracket` bend_r")?;
            let ang_deg = match angle {
                Some(a) => {
                    eval_expr(a, env, *line)?.expect_angle(*line, "`sheet_bracket` angle")?
                }
                None => 90.0,
            };
            let kf = match k_factor {
                Some(k) => {
                    eval_expr(k, env, *line)?.expect_scalar(*line, "`sheet_bracket` k_factor")?
                }
                None => 0.40,
            };
            let mat_raw = material.as_deref().unwrap_or("5052-H32");
            let (solid, decl) = build_sheet_bracket_solid(
                w_mm, bl_mm, fh_mm, t_mm, br_mm, ang_deg, kf, mat_raw, *u_channel, part_name, *line,
            )?;
            sheet_decls.push(decl);
            feature_lines.push(("base".into(), *line));
            feature_lines.push(("flange".into(), *line));
            feature_lines.push(("bend_line".into(), *line));
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Rib {
            w,
            d,
            h,
            r_start,
            r_end,
            line,
        } => {
            let w_mm = eval_expr(w, env, *line)?.expect_length(*line, "`rib` w")?;
            let d_mm = eval_expr(d, env, *line)?.expect_length(*line, "`rib` d")?;
            let h_mm = eval_expr(h, env, *line)?.expect_length(*line, "`rib` h")?;
            let r0 = eval_expr(r_start, env, *line)?.expect_length(*line, "`rib` r_start")?;
            let r1 = eval_expr(r_end, env, *line)?.expect_length(*line, "`rib` r_end")?;
            let solid = build_rib_solid(w_mm, d_mm, h_mm, r0, r1, part_name, *line)?;
            feature_lines.push(("rib_fillet".into(), *line));
            Ok((vec![solid], Vec::new()))
        }
        SolidExpr::Import { path, line } => {
            let resolved = resolve_import_path(path, source_path);
            let mut mesh = parts_geom::load_external_cad(&resolved).map_err(|e| {
                format!(
                    "line {line}: failed to import `{path}` ({}): {e}",
                    resolved.display()
                )
            })?;
            rename_imported_mesh(&mut mesh, part_name);
            Ok((Vec::new(), vec![mesh]))
        }
        SolidExpr::Var { name, line } => {
            if let Some(sv) = solid_vars.get(name) {
                Ok((sv.clone(), Vec::new()))
            } else if let Some(imp) = prog.imports.iter().find(|u| u.name == *name) {
                let resolved = resolve_import_path(&imp.path, source_path);
                let mut mesh = parts_geom::load_external_cad(&resolved).map_err(|e| {
                    format!(
                        "line {line}: failed to import `{}`: {e}",
                        resolved.display()
                    )
                })?;
                rename_imported_mesh(&mut mesh, part_name);
                Ok((Vec::new(), vec![mesh]))
            } else {
                let hint = closest_match(
                    name,
                    solid_vars
                        .keys()
                        .map(String::as_str)
                        .chain(prog.imports.iter().map(|u| u.name.as_str())),
                )
                .map(|s| format!(" — did you mean `{s}`?"))
                .unwrap_or_default();
                Err(format!(
                    "line {line}: unknown solid identifier `{name}`{hint}"
                ))
            }
        }
        SolidExpr::Union { a, b, line } => {
            let (base_solids, mut imports) = eval_solid_expr(
                a,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            let (other_solids, other_imports) = eval_solid_expr(
                b,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            imports.extend(other_imports);
            let next = apply_boolean_union(base_solids, other_solids, part_name, *line)?;
            Ok((next, imports))
        }
        SolidExpr::Subtract { base, tool, line } => {
            let (base_solids, mut imports) = eval_solid_expr(
                base,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            let (tool_solids, tool_imports) = eval_solid_expr(
                tool,
                "cut_bore",
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            imports.extend(tool_imports);
            let next = apply_boolean_subtract(base_solids, &tool_solids, *line)?;
            Ok((next, imports))
        }
        SolidExpr::Intersect { a, b, line } => {
            let (base_solids, mut imports) = eval_solid_expr(
                a,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            let (other_solids, other_imports) = eval_solid_expr(
                b,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            imports.extend(other_imports);
            let next = apply_boolean_intersect(base_solids, &other_solids, *line)?;
            Ok((next, imports))
        }
        SolidExpr::Pipe { base, op, line } => {
            let (solids, mut imports) = eval_solid_expr(
                base,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            if solids.is_empty() && !imports.is_empty() {
                if let SolidPipeOp::Translate(xs, ys, zs) = op {
                    let dx = eval_expr(xs, env, *line)?.expect_length(*line, "translate x")?;
                    let dy = eval_expr(ys, env, *line)?.expect_length(*line, "translate y")?;
                    let dz = eval_expr(zs, env, *line)?.expect_length(*line, "translate z")?;
                    for m in &mut imports {
                        translate_scene_mesh(m, Vec3::new(dx, dy, dz));
                    }
                }
                return Ok((solids, imports));
            }
            let next = apply_solid_pipe_op(
                solids,
                op,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                *line,
            )?;
            Ok((next, imports))
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn apply_solid_pipe_op(
    solids: Vec<BRepSolid>,
    op: &SolidPipeOp,
    part_name: &str,
    prog: &PartsProgram,
    env: &UnitEnv,
    profiles: &BTreeMap<String, Profile2D>,
    solid_vars: &BTreeMap<String, Vec<BRepSolid>>,
    source_path: Option<&Path>,
    ref_errors: &mut Vec<String>,
    feature_lines: &mut Vec<(String, usize)>,
    sheet_decls: &mut Vec<SheetDecl>,
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    match op {
        SolidPipeOp::Translate(xs, ys, zs) => {
            let dx = eval_expr(xs, env, line)?.expect_length(line, "`translate` x")?;
            let dy = eval_expr(ys, env, line)?.expect_length(line, "`translate` y")?;
            let dz = eval_expr(zs, env, line)?.expect_length(line, "`translate` z")?;
            Ok(solids
                .iter()
                .map(|s| {
                    let mut out = ops::translate(s, dx, dy, dz);
                    if out.metadata.get("nurbs_kind").map(String::as_str) == Some("canopy") {
                        let tx = out
                            .metadata
                            .get("nurbs_tx")
                            .and_then(|v| v.parse::<f32>().ok())
                            .unwrap_or(0.0)
                            + dx;
                        let ty = out
                            .metadata
                            .get("nurbs_ty")
                            .and_then(|v| v.parse::<f32>().ok())
                            .unwrap_or(0.0)
                            + dy;
                        let tz = out
                            .metadata
                            .get("nurbs_tz")
                            .and_then(|v| v.parse::<f32>().ok())
                            .unwrap_or(0.0)
                            + dz;
                        out.metadata.insert("nurbs_tx".into(), format!("{tx}"));
                        out.metadata.insert("nurbs_ty".into(), format!("{ty}"));
                        out.metadata.insert("nurbs_tz".into(), format!("{tz}"));
                    }
                    out
                })
                .collect())
        }
        SolidPipeOp::Rotate(rxs, rys, rzs) => {
            let rx = eval_expr(rxs, env, line)?.expect_angle(line, "`rotate` rx")?;
            let ry = eval_expr(rys, env, line)?.expect_angle(line, "`rotate` ry")?;
            let rz = eval_expr(rzs, env, line)?.expect_angle(line, "`rotate` rz")?;
            Ok(solids
                .iter()
                .map(|s| ops::rotate_xyz(s, rx, ry, rz))
                .collect())
        }
        SolidPipeOp::Mirror(ax) => {
            let axis = match ax.as_str() {
                "x" => MirrorAxis::X,
                "y" => MirrorAxis::Y,
                _ => MirrorAxis::Z,
            };
            Ok(solids.iter().map(|s| ops::mirror(s, axis)).collect())
        }
        SolidPipeOp::Shell { wall, floor } => {
            let w = eval_expr(wall, env, line)?.expect_length(line, "`shell` wall")?;
            let f = match floor {
                Some(fs) => eval_expr(fs, env, line)?.expect_length(line, "`shell` floor")?,
                None => w,
            };
            solids
                .iter()
                .map(|s| {
                    let mut out = ops::shell_open_top(s, w, f)
                        .or_else(|_| shell_solid(s, w, &["top"], &s.name))?;
                    preserve_solid_metadata(s, &mut out);
                    Ok(out)
                })
                .collect()
        }
        SolidPipeOp::Chamfer(ds) => {
            let d = eval_expr(ds, env, line)?.expect_length(line, "`chamfer` distance")?;
            solids
                .iter()
                .map(|s| {
                    let mut out = ops::chamfer_top_bottom(s, d)?;
                    preserve_solid_metadata(s, &mut out);
                    Ok(out)
                })
                .collect()
        }
        SolidPipeOp::Fillet(rs) => {
            let r = eval_expr(rs, env, line)?.expect_length(line, "`fillet` radius")?;
            solids
                .iter()
                .map(|s| {
                    let mut out = ops::fillet_vertical_corners(s, r)
                        .or_else(|_| fillet_edges(s, r, &s.name))?;
                    preserve_solid_metadata(s, &mut out);
                    Ok(out)
                })
                .collect()
        }
        SolidPipeOp::VariableFillet {
            r_top,
            r_bottom,
            vary_perimeter,
        } => {
            let rt = eval_expr(r_top, env, line)?.expect_length(line, "`variable_fillet` r_top")?;
            let rb = eval_expr(r_bottom, env, line)?
                .expect_length(line, "`variable_fillet` r_bottom")?;
            solids
                .iter()
                .map(|s| {
                    let mut out = if *vary_perimeter {
                        variable_fillet(s, rt, rb, &s.name)?
                    } else {
                        fillet_top_bottom_edges(s, rt, rb, &s.name)?
                    };
                    preserve_solid_metadata(s, &mut out);
                    Ok(out)
                })
                .collect()
        }
        SolidPipeOp::TrimHole {
            u,
            v,
            diameter,
            is_radius,
        } => {
            let u_val = eval_expr(u, env, line)?
                .expect_scalar(line, "`trim_hole` u")?
                .clamp(0.08, 0.92);
            let v_val = eval_expr(v, env, line)?
                .expect_scalar(line, "`trim_hole` v")?
                .clamp(0.08, 0.92);
            let d_raw =
                eval_expr(diameter, env, line)?.expect_length(line, "`trim_hole` diameter")?;
            let d_mm = if *is_radius { d_raw * 2.0 } else { d_raw };
            if d_mm <= 0.1 || !d_mm.is_finite() {
                return Err(format!(
                    "line {line}: `trim_hole` diameter must be > 0.1 mm, got {d_mm}"
                ));
            }
            feature_lines.push(("port".into(), line));
            let mut out = Vec::with_capacity(solids.len());
            for s in solids {
                if s.metadata.get("nurbs_kind").map(String::as_str) == Some("canopy") {
                    let w_mm = s
                        .metadata
                        .get("nurbs_w")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(44.0);
                    let d_can = s
                        .metadata
                        .get("nurbs_d")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(30.0);
                    let ch_mm = s
                        .metadata
                        .get("nurbs_crown_h")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(12.0);
                    let th_mm = s
                        .metadata
                        .get("nurbs_thickness")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(2.4);
                    let mut holes = parse_nurbs_holes_meta(s.metadata.get("nurbs_holes"));
                    holes.push((f64::from(u_val), f64::from(v_val), f64::from(d_mm)));
                    let mut rebuilt =
                        build_nurbs_canopy_solid(w_mm, d_can, ch_mm, th_mm, &holes, &s.name, line)?;
                    let tx = s
                        .metadata
                        .get("nurbs_tx")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(0.0);
                    let ty = s
                        .metadata
                        .get("nurbs_ty")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(0.0);
                    let tz = s
                        .metadata
                        .get("nurbs_tz")
                        .and_then(|x| x.parse::<f32>().ok())
                        .unwrap_or(0.0);
                    if tx.abs() > 1e-6 || ty.abs() > 1e-6 || tz.abs() > 1e-6 {
                        rebuilt = ops::translate(&rebuilt, tx, ty, tz);
                        rebuilt.metadata.insert("nurbs_tx".into(), format!("{tx}"));
                        rebuilt.metadata.insert("nurbs_ty".into(), format!("{ty}"));
                        rebuilt.metadata.insert("nurbs_tz".into(), format!("{tz}"));
                    }
                    if let Some(proc_tag) = s.metadata.get("process") {
                        rebuilt.metadata.insert("process".into(), proc_tag.clone());
                    }
                    rebuilt.material = s.material.clone();
                    rebuilt.color = s.color;
                    rebuilt.explode_dir = s.explode_dir;
                    rebuilt.density_g_cm3 = s.density_g_cm3;
                    for f in &mut rebuilt.faces {
                        f.color = s.color;
                    }
                    out.push(rebuilt);
                } else {
                    let b = s.bounds();
                    let cx = b.min.x + u_val * (b.max.x - b.min.x);
                    let cy = b.min.y + v_val * (b.max.y - b.min.y);
                    let mut bored = ops::add_bore(&s, BoreSpec::through("port", [cx, cy], d_mm))?;
                    preserve_solid_metadata(&s, &mut bored);
                    out.push(bored);
                }
            }
            Ok(out)
        }
        SolidPipeOp::PatternLinear { count, dx, dy, dz } => {
            let cnt = eval_expr(count, env, line)?
                .expect_scalar(line, "`pattern_linear` count")?
                .round()
                .max(1.0) as usize;
            let dx = eval_expr(dx, env, line)?.expect_length(line, "`pattern_linear` dx")?;
            let dy = eval_expr(dy, env, line)?.expect_length(line, "`pattern_linear` dy")?;
            let dz = eval_expr(dz, env, line)?.expect_length(line, "`pattern_linear` dz")?;
            let step = Vec3::new(dx, dy, dz);
            let mut out = Vec::new();
            for s in &solids {
                out.extend(ops::pattern_linear(s, cnt, step));
            }
            Ok(out)
        }
        SolidPipeOp::PatternRadial {
            count,
            radius,
            axis,
        } => {
            let cnt = eval_expr(count, env, line)?
                .expect_scalar(line, "`pattern_radial` count")?
                .round()
                .max(1.0) as usize;
            let r = eval_expr(radius, env, line)?.expect_length(line, "`pattern_radial` radius")?;
            let ax = parse_axis_vec(axis);
            let mut out = Vec::new();
            for s in &solids {
                out.extend(ops::pattern_radial(s, cnt, r, ax));
            }
            Ok(out)
        }
        SolidPipeOp::Split { face, axis, offset } => {
            let off = eval_expr(offset, env, line)?.expect_length(line, "`split` offset")?;
            let normal = parse_axis_vec(axis);
            let origin = normal.scale(off);
            let mut out = Vec::with_capacity(solids.len());
            for s in solids {
                if let Err(re) = s.resolve_face(face) {
                    ref_errors.push(format_ref_error(line, &re));
                    out.push(s);
                    continue;
                }
                match ops::split_face_by_plane(&s, face, origin, normal) {
                    Ok(split_s) => out.push(split_s),
                    Err(e) => {
                        if e.contains("#REF!") {
                            ref_errors.push(format!("line {line}: {e}"));
                            out.push(s);
                        } else {
                            return Err(format!("line {line}: {e}"));
                        }
                    }
                }
            }
            Ok(out)
        }
        SolidPipeOp::Bore { name, spec } => {
            let feat_name = name
                .clone()
                .unwrap_or_else(|| format!("bore_{}", feature_lines.len()));
            let bspec = eval_bore_spec(&feat_name, spec, env, line)?;
            feature_lines.push((feat_name, line));
            solids
                .iter()
                .map(|s| add_bore_robust(s, bspec.clone(), line))
                .collect()
        }
        SolidPipeOp::Pocket { name, spec } => {
            let feat_name = name
                .clone()
                .unwrap_or_else(|| format!("pocket_{}", feature_lines.len()));
            feature_lines.push((feat_name.clone(), line));
            apply_pocket_op(solids, &feat_name, spec, env, profiles, ref_errors, line)
        }
        SolidPipeOp::Boss { name, spec } => {
            let feat_name = name
                .clone()
                .unwrap_or_else(|| format!("boss_{}", feature_lines.len()));
            feature_lines.push((feat_name.clone(), line));
            apply_boss_op(solids, &feat_name, spec, env, line)
        }
        SolidPipeOp::Union(other) => {
            let (other_solids, _) = eval_solid_expr(
                other,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                line,
            )?;
            apply_boolean_union(solids, other_solids, part_name, line)
        }
        SolidPipeOp::Subtract(tool) => {
            let (tool_solids, _) = eval_solid_expr(
                tool,
                "cut_bore",
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                line,
            )?;
            apply_boolean_subtract(solids, &tool_solids, line)
        }
        SolidPipeOp::Intersect(other) => {
            let (other_solids, _) = eval_solid_expr(
                other,
                part_name,
                prog,
                env,
                profiles,
                solid_vars,
                source_path,
                ref_errors,
                feature_lines,
                sheet_decls,
                line,
            )?;
            apply_boolean_intersect(solids, &other_solids, line)
        }
    }
}

fn apply_boolean_union(
    base_solids: Vec<BRepSolid>,
    other_solids: Vec<BRepSolid>,
    part_name: &str,
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    let mut all = base_solids;
    all.extend(other_solids);
    let mut iter = all.into_iter();
    let Some(mut acc) = iter.next() else {
        return Err(format!("line {line}: `union(...)` has no input solids"));
    };
    for next in iter {
        acc = boolean_union(&acc, &next, part_name)
            .map_err(|e| format!("line {line}: `union(...)` failed: {e}"))?;
    }
    Ok(vec![acc])
}

fn apply_boolean_subtract(
    base_solids: Vec<BRepSolid>,
    tool_solids: &[BRepSolid],
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    if tool_solids.is_empty() {
        return Ok(base_solids);
    }
    let mut out = Vec::with_capacity(base_solids.len());
    for mut acc in base_solids {
        let name = acc.name.clone();
        for tool in tool_solids {
            acc = boolean_subtract(&acc, tool, &name)
                .map_err(|e| format!("line {line}: `subtract(...)` failed: {e}"))?;
        }
        out.push(acc);
    }
    Ok(out)
}

fn apply_boolean_intersect(
    base_solids: Vec<BRepSolid>,
    other_solids: &[BRepSolid],
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    if other_solids.is_empty() {
        return Ok(base_solids);
    }
    let mut out = Vec::with_capacity(base_solids.len());
    for mut acc in base_solids {
        let name = acc.name.clone();
        for other in other_solids {
            acc = boolean_intersect(&acc, other, &name)
                .map_err(|e| format!("line {line}: `intersect(...)` failed: {e}"))?;
        }
        out.push(acc);
    }
    Ok(out)
}

/// Apply `ops::add_bore` on analytic B-rep solids, falling back cleanly to 3D boolean
/// cylinder subtraction on triangulated/post-boolean solids where inserting a hole loop
/// into a single faceted triangle would break watertightness.
pub(super) fn add_bore_robust(
    solid: &BRepSolid,
    spec: BoreSpec,
    line: usize,
) -> Result<BRepSolid, String> {
    let is_faceted = solid
        .faces
        .iter()
        .any(|f| f.lineage.creator_node == "boolean3d");
    if !is_faceted && let Ok(mut bored) = ops::add_bore(solid, spec.clone()) {
        preserve_solid_metadata(solid, &mut bored);
        return Ok(bored);
    }

    let b = solid.bounds();
    let ax = if spec.axis.len() > 1e-5 {
        spec.axis.normalize()
    } else {
        Vec3::Z
    };
    let (u_ax, v_ax) = axis_frame(ax);
    let center_perp = u_ax
        .scale(spec.center_xy[0])
        .add(v_ax.scale(spec.center_xy[1]));

    let (min_proj, max_proj) = if ax.z.abs() > 0.99 {
        (b.min.z, b.max.z)
    } else if ax.y.abs() > 0.99 {
        (b.min.y, b.max.y)
    } else if ax.x.abs() > 0.99 {
        (b.min.x, b.max.x)
    } else {
        let c = b.center().dot(ax);
        let r = b.size().len() * 0.5;
        (c - r, c + r)
    };

    let (start_p, span) = match spec.depth {
        Some(d) => {
            let z0 = max_proj - d.max(0.1);
            (z0, d.max(0.1) + 1.0)
        }
        None => (min_proj - 1.0, (max_proj - min_proj).max(0.2) + 2.0),
    };

    let build_oriented_cyl = |dia: f32, start: f32, h: f32| -> Result<BRepSolid, String> {
        let raw = ops::cylinder_solid(dia, h, &spec.name)?;
        let oriented = if ax.z.abs() > 0.99 {
            ops::translate(&raw, center_perp.x, center_perp.y, start)
        } else if ax.y.abs() > 0.99 {
            let rot = ops::rotate_xyz(&raw, -90.0, 0.0, 0.0);
            ops::translate(&rot, center_perp.x, start, center_perp.z)
        } else {
            let rot = ops::rotate_xyz(&raw, 0.0, 90.0, 0.0);
            ops::translate(&rot, start, center_perp.y, center_perp.z)
        };
        Ok(oriented)
    };

    let cyl = build_oriented_cyl(spec.diameter, start_p, span)?;
    let mut out = boolean_subtract(solid, &cyl, &solid.name).map_err(|e| {
        format!(
            "line {line}: bore `{}` boolean fallback failed: {e}",
            spec.name
        )
    })?;

    if let Some((cb_d, cb_h)) = spec.counterbore {
        let cb = build_oriented_cyl(cb_d, max_proj - cb_h.max(0.1), cb_h.max(0.1) + 1.0)?;
        out = boolean_subtract(&out, &cb, &solid.name).map_err(|e| {
            format!(
                "line {line}: bore `{}` counterbore boolean fallback failed: {e}",
                spec.name
            )
        })?;
    }

    preserve_solid_metadata(solid, &mut out);
    Ok(out)
}

pub(super) fn eval_bore_spec(
    name: &str,
    decl: &BoreDecl,
    env: &UnitEnv,
    line: usize,
) -> Result<BoreSpec, String> {
    let diameter = eval_expr(&decl.diameter, env, line)?.expect_length(line, "`bore` diameter")?;
    let x = eval_expr(&decl.at_x, env, line)?.expect_length(line, "`bore` at.x")?;
    let y = eval_expr(&decl.at_y, env, line)?.expect_length(line, "`bore` at.y")?;
    let depth = match &decl.depth {
        Some(ds) => Some(eval_expr(ds, env, line)?.expect_length(line, "`bore` depth")?),
        None => None,
    };
    let counterbore = match &decl.counterbore {
        Some((cds, chs)) => Some((
            eval_expr(cds, env, line)?.expect_length(line, "`bore` counterbore diameter")?,
            eval_expr(chs, env, line)?.expect_length(line, "`bore` counterbore depth")?,
        )),
        None => None,
    };
    let chamfer = match &decl.chamfer {
        Some(cs) => Some(eval_expr(cs, env, line)?.expect_length(line, "`bore` chamfer")?),
        None => None,
    };
    let axis = parse_axis_vec(&decl.axis);

    Ok(BoreSpec {
        name: name.to_string(),
        center_xy: [x, y],
        axis,
        diameter,
        depth,
        counterbore,
        chamfer,
        fit_hint: decl.fit_hint.clone(),
    })
}

pub(super) fn apply_pocket_op(
    solids: Vec<BRepSolid>,
    name: &str,
    spec: &PocketDecl,
    env: &UnitEnv,
    profiles: &BTreeMap<String, Profile2D>,
    ref_errors: &mut Vec<String>,
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    let prof = eval_profile_expr(&spec.profile, env, profiles)?;
    let depth = eval_expr(&spec.depth, env, line)?.expect_length(line, "`pocket` depth")?;
    let mut out = Vec::with_capacity(solids.len());
    for s in solids {
        if let Some(face_sel) = &spec.on_face
            && let Err(re) = s.resolve_face(face_sel)
        {
            ref_errors.push(format_ref_error(line, &re));
            out.push(s);
            continue;
        }
        let res = if let Some(face_sel) = &spec.on_face {
            ops::cut_pocket_on_face(&s, face_sel, name, &prof, depth)
        } else {
            ops::cut_pocket(&s, name, &prof, depth)
        };
        match res {
            Ok(cut) => out.push(cut),
            Err(e) => {
                if e.contains("#REF!") {
                    ref_errors.push(format!("line {line}: {e}"));
                    out.push(s);
                } else {
                    return Err(format!("line {line}: {e}"));
                }
            }
        }
    }
    Ok(out)
}

pub(super) fn apply_boss_op(
    solids: Vec<BRepSolid>,
    name: &str,
    spec: &BossDecl,
    env: &UnitEnv,
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    let x = eval_expr(&spec.at_x, env, line)?.expect_length(line, "`boss` at.x")?;
    let y = eval_expr(&spec.at_y, env, line)?.expect_length(line, "`boss` at.y")?;
    let od = eval_expr(&spec.od, env, line)?.expect_length(line, "`boss` od")?;
    let bore = eval_expr(&spec.bore, env, line)?.expect_length(line, "`boss` bore")?;
    let h = eval_expr(&spec.height, env, line)?.expect_length(line, "`boss` height")?;
    solids
        .iter()
        .map(|s| ops::add_boss(s, name, [x, y], od, bore, h))
        .collect()
}

fn parse_axis_vec(axis: &str) -> Vec3 {
    match axis.trim().to_ascii_lowercase().as_str() {
        "x" | "+x" => Vec3::X,
        "-x" => Vec3::new(-1.0, 0.0, 0.0),
        "y" | "+y" => Vec3::Y,
        "-y" => Vec3::new(0.0, -1.0, 0.0),
        "-z" => Vec3::new(0.0, 0.0, -1.0),
        _ => Vec3::Z,
    }
}

pub(super) fn axis_frame(ax: Vec3) -> (Vec3, Vec3) {
    let a = ax.normalize();
    let u = if a.z.abs() > 0.99 || a.y.abs() > 0.99 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let v = a.cross(u).normalize();
    (u, v)
}
