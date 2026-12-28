#![forbid(unsafe_code)]

use crate::ast::{
    BoreDecl, BossDecl, PartDecl, PartStmt, PartsProgram, PocketDecl, ProfileExpr, ProfilePipeOp,
    SlicerIntent, SolidExpr, SolidPipeOp,
};
use crate::hardware::lookup_sku;
use crate::units::{UnitEnv, eval_expr, quantity_from_unit};
use parts_geom::{
    Aabb, AnalyticSurface, BRepAssembly, BRepSolid, BoreSpec, LoftSection, MirrorAxis, Profile2D,
    SceneMesh, ThreadSpec, Vec2, Vec3, boolean_intersect, boolean_subtract, boolean_union,
    draft_extrude, fillet_top_bottom_edges, helical_thread, involute_gear_2d, loft, ops,
};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};

const DENSITY_PETG: f32 = 1.27;
const DENSITY_PLA: f32 = 1.24;
const DENSITY_ABS: f32 = 1.04;
const DENSITY_NYLON: f32 = 1.14;
const DENSITY_ALUMINUM: f32 = 2.70;
const DENSITY_STEEL: f32 = 7.85;

/// Output of evaluating a single `part <name> { ... }` block.
#[derive(Debug, Clone)]
pub struct EvaluatedPart {
    pub name: String,
    pub solids: Vec<BRepSolid>,
    pub imported_meshes: Vec<SceneMesh>,
    pub hardware_solids: Vec<BRepSolid>,
    pub face_source_lines: BTreeMap<String, usize>,
    pub ref_errors: Vec<String>,
}

/// Output of evaluating an entire declarative `PartsProgram`.
#[derive(Debug, Clone)]
pub struct EvaluatedProgram {
    pub mesh: SceneMesh,
    pub solids: Vec<BRepSolid>,
    pub face_source_lines: BTreeMap<String, usize>,
    pub ref_errors: Vec<String>,
}

/// Build the base dimensional `UnitEnv` from a program's params, overrides, top-level lets, and bought SKUs.
pub fn build_unit_env(
    prog: &PartsProgram,
    overrides: &BTreeMap<String, f32>,
) -> Result<UnitEnv, String> {
    let mut env = UnitEnv::new();
    for b in &prog.bought {
        env.insert_bought(&b.name, &b.sku);
    }
    for p in &prog.params {
        let val = overrides.get(&p.name).copied().unwrap_or(p.value);
        let q = quantity_from_unit(val, &p.unit, p.line)?;
        env.insert_var(&p.name, q);
    }
    for l in &prog.lets {
        let q = eval_expr(&l.expr, &env, l.line)?;
        env.insert_var(&l.name, q);
    }
    Ok(env)
}

/// Evaluate a single `PartDecl` into exact analytic `BRepSolid`s, any seated bought hardware,
/// any imported CAD meshes, face->source line mappings, and `#REF!` diagnostics.
pub fn eval_part_decl(
    prog: &PartsProgram,
    part: &PartDecl,
    base_env: &UnitEnv,
    source_path: Option<&Path>,
    part_index: usize,
) -> Result<EvaluatedPart, String> {
    let mut env = base_env.clone();
    let mut profiles: BTreeMap<String, Profile2D> = BTreeMap::new();
    let mut solid_vars: BTreeMap<String, Vec<BRepSolid>> = BTreeMap::new();
    let mut imported_meshes: Vec<SceneMesh> = Vec::new();
    let mut hardware_solids: Vec<BRepSolid> = Vec::new();
    let mut current: Option<Vec<BRepSolid>> = None;
    let mut face_source_lines: BTreeMap<String, usize> = BTreeMap::new();
    let mut feature_lines: Vec<(String, usize)> = Vec::new();
    let mut ref_errors: Vec<String> = Vec::new();

    let material = part
        .material
        .clone()
        .or_else(|| prog.material.clone())
        .unwrap_or_else(|| "PETG".into());
    let color = part
        .color_hex
        .as_deref()
        .and_then(parse_hex_color)
        .unwrap_or_else(|| default_part_color(part_index));
    let density = density_for_material(&material);
    let explode_dir = if let Some((ref ex, ref ey, ref ez)) = part.explode {
        Vec3::new(
            eval_length_or_scalar(ex, &env, part.line)?,
            eval_length_or_scalar(ey, &env, part.line)?,
            eval_length_or_scalar(ez, &env, part.line)?,
        )
    } else {
        Vec3::ZERO
    };

    face_source_lines.insert(part.name.clone(), part.line);

    for stmt in &part.stmts {
        match stmt {
            PartStmt::LetVar { name, expr, line } => {
                let q = eval_expr(expr, &env, *line)?;
                env.insert_var(name, q);
            }
            PartStmt::ProfileBinding { name, expr, .. } => {
                let prof = eval_profile_expr(expr, &env, &profiles)?;
                profiles.insert(name.clone(), prof);
            }
            PartStmt::Solid {
                binding,
                expr,
                line,
            } => {
                let (mut solids, imports) = eval_solid_expr(
                    expr,
                    &part.name,
                    prog,
                    &env,
                    &profiles,
                    &solid_vars,
                    source_path,
                    &mut ref_errors,
                    &mut feature_lines,
                    *line,
                )?;
                imported_meshes.extend(imports);
                if !solids.is_empty() {
                    for s in &mut solids {
                        apply_part_meta(s, &material, color, explode_dir, density);
                    }
                    if let Some(b) = binding {
                        solid_vars.insert(b.clone(), solids.clone());
                    }
                    current = Some(solids);
                }
            }
            PartStmt::PipeOnCurrent { op, line } => {
                let cur = current.take().ok_or_else(|| {
                    format!(
                        "line {line}: pipe modifier `|>` in `part {}` has no preceding solid",
                        part.name
                    )
                })?;
                let next = apply_solid_pipe_op(
                    cur,
                    op,
                    &part.name,
                    prog,
                    &env,
                    &profiles,
                    &solid_vars,
                    source_path,
                    &mut ref_errors,
                    &mut feature_lines,
                    *line,
                )?;
                current = Some(next);
            }
            PartStmt::FeatureBore { name, spec, line } => {
                let cur = current.take().ok_or_else(|| {
                    format!(
                        "line {line}: bore `{name}` in `part {}` has no base solid yet",
                        part.name
                    )
                })?;
                let bspec = eval_bore_spec(name, spec, &env, *line)?;
                let mut next = Vec::with_capacity(cur.len());
                for s in cur {
                    next.push(ops::add_bore(&s, bspec.clone())?);
                }
                feature_lines.push((name.clone(), *line));
                current = Some(next);
            }
            PartStmt::FeaturePocket { name, spec, line } => {
                let cur = current.take().ok_or_else(|| {
                    format!(
                        "line {line}: pocket `{name}` in `part {}` has no base solid yet",
                        part.name
                    )
                })?;
                let next = apply_pocket_op(cur, name, spec, &env, &profiles, &mut ref_errors, *line)?;
                feature_lines.push((name.clone(), *line));
                current = Some(next);
            }
            PartStmt::FeatureBoss { name, spec, line } => {
                let cur = current.take().ok_or_else(|| {
                    format!(
                        "line {line}: boss `{name}` in `part {}` has no base solid yet",
                        part.name
                    )
                })?;
                let next = apply_boss_op(cur, name, spec, &env, *line)?;
                feature_lines.push((name.clone(), *line));
                current = Some(next);
            }
            PartStmt::SeatHardware {
                buy_ref,
                face,
                at_x,
                at_y,
                depth,
                line,
            } => {
                let cur = current.take().ok_or_else(|| {
                    format!(
                        "line {line}: `seat {buy_ref}` in `part {}` has no base solid yet",
                        part.name
                    )
                })?;
                let buy = prog
                    .bought
                    .iter()
                    .find(|b| b.name == *buy_ref)
                    .ok_or_else(|| {
                        format!(
                            "line {line}: `seat {buy_ref}` references undeclared `buy {buy_ref}`"
                        )
                    })?;
                let spec = lookup_sku(&buy.sku).ok_or_else(|| {
                    format!(
                        "line {line}: SKU `{}` for `buy {buy_ref}` is not in the Open Hardware Pack catalog",
                        buy.sku
                    )
                })?;

                let x = eval_expr(at_x, &env, *line)?.expect_length(*line, "seat `x`")?;
                let y = eval_expr(at_y, &env, *line)?.expect_length(*line, "seat `y`")?;
                let explicit_depth = match depth {
                    Some(d_str) => {
                        Some(eval_expr(d_str, &env, *line)?.expect_length(*line, "seat `depth`")?)
                    }
                    None => None,
                };

                let mut next = Vec::with_capacity(cur.len());
                for (si, s) in cur.into_iter().enumerate() {
                    match s.resolve_face(face) {
                        Ok(fid) => {
                            let (entry_origin, entry_normal) = match s.face_by_id(fid).map(|f| &f.surface) {
                                Some(AnalyticSurface::Plane { origin, normal, .. }) => {
                                    (*origin, normal.normalize())
                                }
                                _ => (Vec3::new(0.0, 0.0, s.bounds().max.z), Vec3::Z),
                            };
                            let bore_d = if spec.is_screw() {
                                spec.clearance_d_mm
                            } else {
                                spec.pilot_d_mm
                            };
                            let bore_name = format!("seat_{buy_ref}_{}", hardware_solids.len());
                            let bounds = s.bounds();
                            let solid_thick = (bounds.max.z - bounds.min.z).max(1.0);
                            let bore_depth = explicit_depth.or_else(|| {
                                if spec.is_screw() {
                                    None // through clearance hole for screw
                                } else if spec.length_mm + 0.6 < solid_thick {
                                    Some(spec.length_mm + 0.6)
                                } else {
                                    None // through hole if solid thinner than hardware
                                }
                            });

                            let mut bspec = BoreSpec {
                                name: bore_name.clone(),
                                center_xy: [x, y],
                                axis: entry_normal,
                                diameter: bore_d,
                                depth: bore_depth,
                                counterbore: None,
                                chamfer: Some(0.3_f32.min(bore_d * 0.1)),
                                fit_hint: Some(spec.sku.to_string()),
                            };
                            if spec.is_screw() && solid_thick > spec.head_h_mm + 2.0 {
                                // Optional shallow seat clearance; keep screw head resting on top face
                                bspec.chamfer = Some(0.25);
                            }

                            let bored = ops::add_bore(&s, bspec)?;
                            feature_lines.push((bore_name, *line));

                            let hw_pos = if entry_normal.z.abs() > 0.99 {
                                Vec3::new(x, y, entry_origin.z)
                            } else {
                                let (u, v) = axis_frame(entry_normal);
                                u.scale(x)
                                    .add(v.scale(y))
                                    .add(entry_normal.scale(entry_origin.dot(entry_normal)))
                            };
                            let hw_name = format!("{buy_ref}_{}_{si}", hardware_solids.len());
                            let hw_solid = spec.build_brep_solid(&hw_name, hw_pos, entry_normal);
                            face_source_lines.insert(hw_name.clone(), *line);
                            for f in &hw_solid.faces {
                                face_source_lines.insert(f.path.clone(), *line);
                            }
                            hardware_solids.push(hw_solid);
                            next.push(bored);
                        }
                        Err(re) => {
                            ref_errors.push(format!("line {line}: {re}"));
                            next.push(s);
                        }
                    }
                }
                current = Some(next);
            }
        }
    }

    let mut solids = current.unwrap_or_default();
    for s in &mut solids {
        apply_part_meta(s, &material, color, explode_dir, density);
    }

    // Validate slicer intent face references against compiled solids (emitting #REF! if broken/ambiguous)
    for intent in &part.slicer_intents {
        let (face_sel, line) = match intent {
            SlicerIntent::BedOn { face, line }
            | SlicerIntent::SeamAwayFrom { face, line }
            | SlicerIntent::ReinforceAround { face, line, .. } => (face.as_str(), *line),
        };
        if !solids.is_empty() {
            let mut matched = false;
            let mut first_err = None;
            for s in &solids {
                match s.resolve_face(face_sel) {
                    Ok(_) => {
                        matched = true;
                        break;
                    }
                    Err(e) => {
                        if first_err.is_none() {
                            first_err = Some(e);
                        }
                    }
                }
            }
            if !matched && let Some(err) = first_err {
                ref_errors.push(format!("line {line}: {err}"));
            }
        }
    }

    // Populate `face_source_lines` for EVERY generated face on this part's solids!
    for s in &solids {
        face_source_lines.insert(s.name.clone(), part.line);
        for f in &s.faces {
            let mut assigned = part.line;
            for (feat_name, feat_line) in &feature_lines {
                let exact = format!("{}.{feat_name}", s.name);
                let prefix = format!("{}.{feat_name}_", s.name);
                let bracket = format!("{}.{feat_name}[", s.name);
                if f.path == exact
                    || f.path.starts_with(&prefix)
                    || f.path.starts_with(&bracket)
                    || f.lineage.role == *feat_name
                    || f.lineage.role.starts_with(&format!("{feat_name}_"))
                {
                    assigned = *feat_line;
                }
            }
            face_source_lines.insert(f.path.clone(), assigned);
        }
    }

    Ok(EvaluatedPart {
        name: part.name.clone(),
        solids,
        imported_meshes,
        hardware_solids,
        face_source_lines,
        ref_errors,
    })
}

/// Evaluate an entire declarative `PartsProgram` into a combined `SceneMesh`.
pub fn eval_program(
    prog: &PartsProgram,
    overrides: &BTreeMap<String, f32>,
    source_path: Option<&Path>,
) -> Result<EvaluatedProgram, String> {
    let env = build_unit_env(prog, overrides)?;
    let mut evaluated_parts: BTreeMap<String, EvaluatedPart> = BTreeMap::new();
    let mut part_order: Vec<String> = Vec::new();
    let mut imported_uses: BTreeMap<String, SceneMesh> = BTreeMap::new();
    let mut face_source_lines = BTreeMap::new();
    let mut ref_errors = Vec::new();

    for imp in &prog.imports {
        let resolved = resolve_import_path(&imp.path, source_path);
        let mut mesh = parts_geom::load_external_cad(&resolved).map_err(|e| {
            format!(
                "line {}: failed to import `{}` ({}): {e}",
                imp.line,
                imp.path,
                resolved.display()
            )
        })?;
        rename_imported_mesh(&mut mesh, &imp.name);
        face_source_lines.insert(imp.name.clone(), imp.line);
        for f in &mesh.faces {
            face_source_lines.insert(f.path.clone(), imp.line);
        }
        imported_uses.insert(imp.name.clone(), mesh);
    }

    for (idx, p) in prog.parts.iter().enumerate() {
        let ep = eval_part_decl(prog, p, &env, source_path, idx)?;
        face_source_lines.extend(ep.face_source_lines.clone());
        ref_errors.extend(ep.ref_errors.clone());
        part_order.push(p.name.clone());
        evaluated_parts.insert(p.name.clone(), ep);
    }

    let (all_solids, all_meshes) = assemble_evaluated(
        prog,
        &env,
        &part_order,
        &evaluated_parts,
        &imported_uses,
        &mut ref_errors,
    )?;

    let title = prog.title.as_deref().unwrap_or("Declarative Assembly");
    let mesh = combine_solids_and_meshes(title, &all_solids, &all_meshes);

    Ok(EvaluatedProgram {
        mesh,
        solids: all_solids,
        face_source_lines,
        ref_errors,
    })
}

pub(crate) fn assemble_evaluated(
    prog: &PartsProgram,
    env: &UnitEnv,
    part_order: &[String],
    evaluated_parts: &BTreeMap<String, EvaluatedPart>,
    imported_uses: &BTreeMap<String, SceneMesh>,
    ref_errors: &mut Vec<String>,
) -> Result<(Vec<BRepSolid>, Vec<SceneMesh>), String> {
    let mut out_solids: Vec<BRepSolid> = Vec::new();
    let mut out_meshes: Vec<SceneMesh> = Vec::new();

    if let Some(asm) = &prog.assembly {
        // Track which parts/imports were explicitly placed in assembly
        let mut placed_targets = std::collections::BTreeSet::new();
        let mut explode_overrides: BTreeMap<String, Vec3> = BTreeMap::new();

        for pl in &asm.placements {
            if let Some((ref ex, ref ey, ref ez)) = pl.explode
                && pl.translate.is_none()
                && pl.rotate.is_none()
            {
                explode_overrides.insert(
                    pl.target.clone(),
                    Vec3::new(
                        eval_length_or_scalar(ex, env, pl.line)?,
                        eval_length_or_scalar(ey, env, pl.line)?,
                        eval_length_or_scalar(ez, env, pl.line)?,
                    ),
                );
                continue;
            }

            placed_targets.insert(pl.target.clone());
            let rot = match &pl.rotate {
                Some((rx, ry, rz)) => Some((
                    eval_expr(rx, env, pl.line)?.expect_angle(pl.line, "assembly rotate rx")?,
                    eval_expr(ry, env, pl.line)?.expect_angle(pl.line, "assembly rotate ry")?,
                    eval_expr(rz, env, pl.line)?.expect_angle(pl.line, "assembly rotate rz")?,
                )),
                None => None,
            };
            let tr = match &pl.translate {
                Some((tx, ty, tz)) => Some((
                    eval_expr(tx, env, pl.line)?.expect_length(pl.line, "assembly at x")?,
                    eval_expr(ty, env, pl.line)?.expect_length(pl.line, "assembly at y")?,
                    eval_expr(tz, env, pl.line)?.expect_length(pl.line, "assembly at z")?,
                )),
                None => None,
            };

            if let Some(ep) = evaluated_parts.get(&pl.target) {
                for s in ep.solids.iter().chain(ep.hardware_solids.iter()) {
                    let mut xform = s.clone();
                    if let Some((rx, ry, rz)) = rot {
                        xform = ops::rotate_xyz(&xform, rx, ry, rz);
                    }
                    if let Some((tx, ty, tz)) = tr {
                        xform = ops::translate(&xform, tx, ty, tz);
                    }
                    if let Some(alias) = &pl.alias {
                        rename_solid(&mut xform, alias);
                    }
                    out_solids.push(xform);
                }
                for m in &ep.imported_meshes {
                    let mut mc = m.clone();
                    if let Some((tx, ty, tz)) = tr {
                        translate_scene_mesh(&mut mc, Vec3::new(tx, ty, tz));
                    }
                    if let Some(alias) = &pl.alias {
                        rename_imported_mesh(&mut mc, alias);
                    }
                    out_meshes.push(mc);
                }
            } else if let Some(imp) = imported_uses.get(&pl.target) {
                let mut mc = imp.clone();
                if let Some((tx, ty, tz)) = tr {
                    translate_scene_mesh(&mut mc, Vec3::new(tx, ty, tz));
                }
                if let Some(alias) = &pl.alias {
                    rename_imported_mesh(&mut mc, alias);
                }
                out_meshes.push(mc);
            } else if let Some(buy) = prog.bought.iter().find(|b| b.name == pl.target)
                && let Some(spec) = lookup_sku(&buy.sku)
            {
                let pos = tr.map(|(x, y, z)| Vec3::new(x, y, z)).unwrap_or(Vec3::ZERO);
                let nm = pl.alias.as_deref().unwrap_or(&pl.target);
                let mut s = spec.build_brep_solid(nm, pos, Vec3::Z);
                if let Some((rx, ry, rz)) = rot {
                    s = ops::rotate_xyz(&s, rx, ry, rz);
                }
                out_solids.push(s);
            } else {
                return Err(format!(
                    "line {}: assembly references unknown part or import `{}`",
                    pl.line, pl.target
                ));
            }
        }

        // Include any unplaced parts/imports once at their native position
        for pname in part_order {
            if !placed_targets.contains(pname)
                && let Some(ep) = evaluated_parts.get(pname)
            {
                out_solids.extend(ep.solids.clone());
                out_solids.extend(ep.hardware_solids.clone());
                out_meshes.extend(ep.imported_meshes.clone());
            }
        }
        for (uname, mesh) in imported_uses {
            if !placed_targets.contains(uname) {
                out_meshes.push(mesh.clone());
            }
        }
        for s in &mut out_solids {
            if let Some(&exp) = explode_overrides.get(&s.name) {
                s.explode_dir = exp;
            }
        }

        // Validate mate face selectors
        for mate in &asm.mates {
            for sel in [&mate.face_a, &mate.face_b] {
                let found = out_solids.iter().any(|s| s.resolve_face(sel).is_ok())
                    || out_meshes.iter().any(|m| m.face_by_path(sel).is_some());
                if !found {
                    ref_errors.push(format!(
                        "line {}: #REF! Assembly mate face `{sel}` not found in any placed part.",
                        mate.line
                    ));
                }
            }
        }
    } else {
        for pname in part_order {
            if let Some(ep) = evaluated_parts.get(pname) {
                out_solids.extend(ep.solids.clone());
                out_solids.extend(ep.hardware_solids.clone());
                out_meshes.extend(ep.imported_meshes.clone());
            }
        }
        for mesh in imported_uses.values() {
            out_meshes.push(mesh.clone());
        }
    }

    Ok((out_solids, out_meshes))
}

fn eval_profile_expr(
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
        ProfileExpr::Var { name, line } => profiles
            .get(name)
            .cloned()
            .ok_or_else(|| format!("line {line}: unknown 2D profile variable `{name}`")),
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
fn eval_solid_expr(
    expr: &SolidExpr,
    part_name: &str,
    prog: &PartsProgram,
    env: &UnitEnv,
    profiles: &BTreeMap<String, Profile2D>,
    solid_vars: &BTreeMap<String, Vec<BRepSolid>>,
    source_path: Option<&Path>,
    ref_errors: &mut Vec<String>,
    feature_lines: &mut Vec<(String, usize)>,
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
                Err(format!("line {line}: unknown solid identifier `{name}`"))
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
                *line,
            )?;
            Ok((next, imports))
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_solid_pipe_op(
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
    line: usize,
) -> Result<Vec<BRepSolid>, String> {
    match op {
        SolidPipeOp::Translate(xs, ys, zs) => {
            let dx = eval_expr(xs, env, line)?.expect_length(line, "`translate` x")?;
            let dy = eval_expr(ys, env, line)?.expect_length(line, "`translate` y")?;
            let dz = eval_expr(zs, env, line)?.expect_length(line, "`translate` z")?;
            Ok(solids
                .iter()
                .map(|s| ops::translate(s, dx, dy, dz))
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
                .map(|s| ops::shell_open_top(s, w, f))
                .collect()
        }
        SolidPipeOp::Chamfer(ds) => {
            let d = eval_expr(ds, env, line)?.expect_length(line, "`chamfer` distance")?;
            solids
                .iter()
                .map(|s| ops::chamfer_top_bottom(s, d))
                .collect()
        }
        SolidPipeOp::Fillet(rs) => {
            let r = eval_expr(rs, env, line)?.expect_length(line, "`fillet` radius")?;
            solids
                .iter()
                .map(|s| ops::fillet_vertical_corners(s, r))
                .collect()
        }
        SolidPipeOp::VariableFillet { r_top, r_bottom } => {
            let rt = eval_expr(r_top, env, line)?.expect_length(line, "`variable_fillet` r_top")?;
            let rb =
                eval_expr(r_bottom, env, line)?.expect_length(line, "`variable_fillet` r_bottom")?;
            solids
                .iter()
                .map(|s| fillet_top_bottom_edges(s, rt, rb, &s.name))
                .collect()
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
        SolidPipeOp::Split {
            face,
            axis,
            offset,
        } => {
            let off = eval_expr(offset, env, line)?.expect_length(line, "`split` offset")?;
            let normal = parse_axis_vec(axis);
            let origin = normal.scale(off);
            let mut out = Vec::with_capacity(solids.len());
            for s in solids {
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
                .map(|s| ops::add_bore(s, bspec.clone()))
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

fn eval_bore_spec(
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

fn apply_pocket_op(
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

fn apply_boss_op(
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

fn axis_frame(ax: Vec3) -> (Vec3, Vec3) {
    let a = ax.normalize();
    let u = if a.z.abs() > 0.99 || a.y.abs() > 0.99 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let v = a.cross(u).normalize();
    (u, v)
}

fn eval_length_or_scalar(expr: &str, env: &UnitEnv, line: usize) -> Result<f32, String> {
    let q = eval_expr(expr, env, line)?;
    match q.dim {
        crate::units::UnitDim::Length | crate::units::UnitDim::Scalar => Ok(q.value),
        other => Err(format!(
            "#UNIT! line {line}: expected Length or Scalar in explode vector, got {} ({})",
            other.name(),
            other.unit_label()
        )),
    }
}

fn resolve_import_path(raw: &str, source_path: Option<&Path>) -> PathBuf {
    let pb = PathBuf::from(raw);
    if pb.is_relative()
        && let Some(dir) = source_path.and_then(Path::parent)
    {
        dir.join(pb)
    } else {
        pb
    }
}

fn apply_part_meta(
    solid: &mut BRepSolid,
    material: &str,
    color: [f32; 3],
    explode_dir: Vec3,
    density: f32,
) {
    solid.material = material.to_string();
    solid.color = color;
    solid.explode_dir = explode_dir;
    solid.density_g_cm3 = density;
    for f in &mut solid.faces {
        f.color = color;
    }
}

fn rename_solid(solid: &mut BRepSolid, new_name: &str) {
    let old = solid.name.clone();
    solid.name = new_name.to_string();
    solid.label = new_name.to_string();
    for f in &mut solid.faces {
        if let Some(rest) = f.path.strip_prefix(&old) {
            f.path = format!("{new_name}{rest}");
        }
    }
}

fn rename_imported_mesh(mesh: &mut SceneMesh, prefix: &str) {
    let single = mesh.parts.len() == 1;
    for (idx, p) in mesh.parts.iter_mut().enumerate() {
        let new_name = if single {
            prefix.to_string()
        } else {
            format!("{prefix}_{idx}")
        };
        let old = p.name.clone();
        p.name = new_name.clone();
        for f in &mut mesh.faces {
            if f.part_id == p.part_id {
                f.part_name = new_name.clone();
                if let Some(rest) = f.path.strip_prefix(&old) {
                    f.path = format!("{new_name}{rest}");
                } else if !f.path.starts_with(&format!("{new_name}.")) {
                    f.path = format!("{new_name}.{}", f.path);
                }
            }
        }
    }
}

fn translate_scene_mesh(mesh: &mut SceneMesh, delta: Vec3) {
    if delta.len_sq() < 1e-10 {
        return;
    }
    for v in &mut mesh.vertices {
        v.pos[0] += delta.x;
        v.pos[1] += delta.y;
        v.pos[2] += delta.z;
    }
    for e in &mut mesh.edges {
        e.a[0] += delta.x;
        e.a[1] += delta.y;
        e.a[2] += delta.z;
        e.b[0] += delta.x;
        e.b[1] += delta.y;
        e.b[2] += delta.z;
    }
    for f in &mut mesh.faces {
        f.centroid = f.centroid.add(delta);
    }
    for p in &mut mesh.parts {
        p.bounds.min = p.bounds.min.add(delta);
        p.bounds.max = p.bounds.max.add(delta);
    }
    if mesh.bounds.is_valid() {
        mesh.bounds.min = mesh.bounds.min.add(delta);
        mesh.bounds.max = mesh.bounds.max.add(delta);
    }
}

/// Tessellate `solids` and merge them cleanly with any external `SceneMesh`es into one assembly `SceneMesh`.
pub fn combine_solids_and_meshes(
    name: &str,
    solids: &[BRepSolid],
    meshes: &[SceneMesh],
) -> SceneMesh {
    let mut all = Vec::with_capacity(meshes.len() + 1);
    if !solids.is_empty() {
        all.push(BRepAssembly::to_scene_mesh(name, solids, 0.06));
    }
    all.extend(meshes.iter().cloned());
    merge_scene_meshes(name, &all)
}

/// Merge multiple independent `SceneMesh`es into a single scene, remapping part & face IDs cleanly.
pub fn merge_scene_meshes(name: &str, meshes: &[SceneMesh]) -> SceneMesh {
    let mut out = SceneMesh {
        name: name.to_string(),
        parts: Vec::new(),
        faces: Vec::new(),
        vertices: Vec::new(),
        indices: Vec::new(),
        edges: Vec::new(),
        bounds: Aabb::EMPTY,
        total_mass_g: 0.0,
        watertight: true,
    };

    let mut next_part_id = 0u32;
    let mut next_face_id = 0u32;

    for m in meshes {
        let mut part_map: HashMap<u32, u32> = HashMap::with_capacity(m.parts.len());
        let mut face_map: HashMap<u32, u32> = HashMap::with_capacity(m.faces.len());

        for p in &m.parts {
            let new_pid = next_part_id;
            next_part_id += 1;
            part_map.insert(p.part_id, new_pid);
            let mut pc = p.clone();
            pc.part_id = new_pid;
            out.bounds.include_aabb(pc.bounds);
            out.total_mass_g += pc.mass_g;
            out.watertight &= pc.watertight;
            out.parts.push(pc);
        }

        for f in &m.faces {
            let new_fid = next_face_id;
            next_face_id += 1;
            face_map.insert(f.face_id, new_fid);
            let mut fc = f.clone();
            fc.face_id = new_fid;
            if let Some(&np) = part_map.get(&f.part_id) {
                fc.part_id = np;
            }
            out.faces.push(fc);
        }

        let base_v = out.vertices.len() as u32;
        for v in &m.vertices {
            let mut vc = *v;
            if let Some(&np) = part_map.get(&v.part_id) {
                vc.part_id = np;
            }
            if let Some(&nf) = face_map.get(&v.face_id) {
                vc.face_id = nf;
            }
            out.vertices.push(vc);
        }

        for &idx in &m.indices {
            out.indices.push(base_v + idx);
        }

        for e in &m.edges {
            let mut ec = *e;
            if let Some(&np) = part_map.get(&e.part_id) {
                ec.part_id = np;
            }
            if let Some(&nf) = face_map.get(&e.face_id) {
                ec.face_id = nf;
            }
            out.edges.push(ec);
        }
    }

    if out.parts.is_empty() {
        out.watertight = false;
    }
    out
}

fn parse_hex_color(hex: &str) -> Option<[f32; 3]> {
    let h = hex.trim().trim_start_matches('#');
    if h.len() != 6 {
        return None;
    }
    let r = u8::from_str_radix(&h[0..2], 16).ok()?;
    let g = u8::from_str_radix(&h[2..4], 16).ok()?;
    let b = u8::from_str_radix(&h[4..6], 16).ok()?;
    Some([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0])
}

fn default_part_color(index: usize) -> [f32; 3] {
    const PALETTE: &[[f32; 3]] = &[
        [0.88, 0.46, 0.24], // warm terracotta PETG
        [0.29, 0.56, 0.78], // slate blue PETG
        [0.36, 0.68, 0.52], // sage green
        [0.78, 0.62, 0.30], // amber ochre
        [0.58, 0.48, 0.72], // muted violet
    ];
    PALETTE[index % PALETTE.len()]
}

fn density_for_material(mat: &str) -> f32 {
    let m = mat.to_ascii_lowercase();
    if m.contains("pla") {
        DENSITY_PLA
    } else if m.contains("abs") || m.contains("asa") {
        DENSITY_ABS
    } else if m.contains("nylon") || m.contains("pa") {
        DENSITY_NYLON
    } else if m.contains("alum") || m.contains("6061") {
        DENSITY_ALUMINUM
    } else if m.contains("steel") {
        DENSITY_STEEL
    } else {
        DENSITY_PETG
    }
}
