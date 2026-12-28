#![forbid(unsafe_code)]

use crate::ast::{
    BoreDecl, BossDecl, PartDecl, PartStmt, PartsProgram, PocketDecl, ProfileExpr, ProfilePipeOp,
    SheetDecl, SlicerIntent, SolidExpr, SolidPipeOp,
};
use crate::hardware::lookup_sku;
use crate::units::{UnitEnv, closest_match, eval_expr, quantity_from_unit};
use parts_geom::{
    Aabb, AnalyticSurface, BRepAssembly, BRepSolid, BoreSpec, CoEdge, DiffTag, EdgeCurve,
    FaceLineage, FaceLoop, LoftSection, MirrorAxis, NurbsCurve, NurbsSurface, Profile2D, RefError,
    SceneMesh, ThreadSpec, TrimLoop2D, TrimmedNurbsFace, Vec2, Vec3, Vec3d, boolean_intersect,
    boolean_subtract, boolean_union, draft_extrude, fillet_edges, fillet_top_bottom_edges,
    helical_thread, involute_gear_2d, loft, ops, shell_solid, sweep_helix, variable_fillet,
};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::{Path, PathBuf};

const DENSITY_PETG: f32 = 1.27;
const DENSITY_PLA: f32 = 1.24;
const DENSITY_ABS: f32 = 1.04;
const DENSITY_NYLON: f32 = 1.14;
const DENSITY_PA12_CF: f32 = 1.18;
const DENSITY_TPU: f32 = 1.21;
const DENSITY_ALUMINUM: f32 = 2.70;
const DENSITY_ALUMINUM_5052: f32 = 2.68;
const DENSITY_ALUMINUM_7075: f32 = 2.81;
const DENSITY_STEEL: f32 = 7.85;
const DENSITY_BRASS: f32 = 8.47;
const DENSITY_COPPER: f32 = 8.96;
const DENSITY_TITANIUM: f32 = 4.43;
const DENSITY_PCB_FR4: f32 = 1.85;

/// Output of evaluating a single `part <name> { ... }` block.
#[derive(Debug, Clone)]
pub struct EvaluatedPart {
    pub name: String,
    pub solids: Vec<BRepSolid>,
    pub imported_meshes: Vec<SceneMesh>,
    pub hardware_solids: Vec<BRepSolid>,
    pub face_source_lines: BTreeMap<String, usize>,
    pub ref_errors: Vec<String>,
    pub sheet_decls: Vec<SheetDecl>,
}

/// Output of evaluating an entire declarative `PartsProgram`.
#[derive(Debug, Clone)]
pub struct EvaluatedProgram {
    pub mesh: SceneMesh,
    pub solids: Vec<BRepSolid>,
    pub face_source_lines: BTreeMap<String, usize>,
    pub ref_errors: Vec<String>,
    pub sheet_decls: Vec<SheetDecl>,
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
    let mut sheet_decls: Vec<SheetDecl> = Vec::new();

    let (base_material, base_density) = resolve_part_material_and_density(part, prog, None);
    let color = part
        .color_hex
        .as_deref()
        .and_then(parse_hex_color)
        .unwrap_or_else(|| default_part_color_for_process(part.process.as_deref(), part_index));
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
                    &mut sheet_decls,
                    *line,
                )?;
                imported_meshes.extend(imports);
                if !solids.is_empty() {
                    for s in &mut solids {
                        apply_resolved_part_meta(
                            s,
                            part,
                            prog,
                            &base_material,
                            base_density,
                            color,
                            explode_dir,
                            part_index,
                        );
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
                    &mut sheet_decls,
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
                    next.push(add_bore_robust(&s, bspec.clone(), *line)?);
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
                            ref_errors.push(format_ref_error(*line, &re));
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
        apply_resolved_part_meta(
            s,
            part,
            prog,
            &base_material,
            base_density,
            color,
            explode_dir,
            part_index,
        );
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
            let mut first_err: Option<RefError> = None;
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
                ref_errors.push(format_ref_error(line, &err));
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
        sheet_decls,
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
    let mut sheet_decls = Vec::new();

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
        sheet_decls.extend(ep.sheet_decls.clone());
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
        sheet_decls,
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

        // Execute every 3D assembly mate (`mate <part_a>.<face_a> to <part_b>.<face_b> [gap: <L>]`)
        for mate in &asm.mates {
            let gap_mm = match &mate.gap {
                Some(g) => {
                    eval_expr(g, env, mate.line)?.expect_length(mate.line, "assembly mate `gap`")?
                }
                None => 0.0,
            };

            let res_a = resolve_assembly_face(&mate.face_a, &out_solids, &out_meshes, mate.line);
            let res_b = resolve_assembly_face(&mate.face_b, &out_solids, &out_meshes, mate.line);

            let target_a = match res_a {
                Ok(t) => Some(t),
                Err(msg) => {
                    ref_errors.push(msg);
                    None
                }
            };
            let target_b = match res_b {
                Ok(t) => Some(t),
                Err(msg) => {
                    ref_errors.push(msg);
                    None
                }
            };

            if let (Some(ta), Some(tb)) = (target_a, target_b) {
                if ta.same_owner(&tb) {
                    continue;
                }
                let frame_a = ta.face_frame(&out_solids, &out_meshes);
                let frame_b = tb.face_frame(&out_solids, &out_meshes);
                let delta = if frame_a.is_cylinder && frame_b.is_cylinder {
                    // Coaxial bore/boss mate: align axes laterally (+ optional axial gap along axis)
                    let ax = frame_b.axis.normalize();
                    let diff = frame_b.centroid.sub(frame_a.centroid);
                    let lateral = diff.sub(ax.scale(diff.dot(ax)));
                    if mate.gap.is_some() {
                        lateral.add(ax.scale(gap_mm))
                    } else {
                        lateral
                    }
                } else {
                    // Planar face mate: snap `face_a` flush onto `face_b` + `gap_mm` along `face_b`'s outward normal
                    let n_b = frame_b.normal.normalize();
                    let cur_d = frame_a.centroid.sub(frame_b.centroid).dot(n_b);
                    let shift = gap_mm - cur_d;
                    n_b.scale(shift)
                };

                if delta.len_sq() > 1e-12 {
                    match ta {
                        MateFaceTarget::Solid { solid_idx, .. } => {
                            out_solids[solid_idx] =
                                ops::translate(&out_solids[solid_idx], delta.x, delta.y, delta.z);
                        }
                        MateFaceTarget::Mesh { mesh_idx, .. } => {
                            translate_scene_mesh(&mut out_meshes[mesh_idx], delta);
                        }
                    }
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
            let solid =
                build_sweep_helix_solid(r, p, t, wd, *left_hand, segs, part_name, *line)?;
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
            let solid = build_nurbs_canopy_solid(
                w_mm, d_mm, ch_mm, th_mm, &holes, part_name, *line,
            )?;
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
                Some(a) => eval_expr(a, env, *line)?.expect_angle(*line, "`sheet_bracket` angle")?,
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
                w_mm, bl_mm, fh_mm, t_mm, br_mm, ang_deg, kf, mat_raw, *u_channel, part_name,
                *line,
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
                Err(format!("line {line}: unknown solid identifier `{name}`{hint}"))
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
            let rb =
                eval_expr(r_bottom, env, line)?.expect_length(line, "`variable_fillet` r_bottom")?;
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
                    let mut rebuilt = build_nurbs_canopy_solid(
                        w_mm, d_can, ch_mm, th_mm, &holes, &s.name, line,
                    )?;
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
                        rebuilt
                            .metadata
                            .insert("process".into(), proc_tag.clone());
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
fn add_bore_robust(solid: &BRepSolid, spec: BoreSpec, line: usize) -> Result<BRepSolid, String> {
    let is_faceted = solid
        .faces
        .iter()
        .any(|f| f.lineage.creator_node == "boolean3d");
    if !is_faceted
        && let Ok(mut bored) = ops::add_bore(solid, spec.clone())
    {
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
    let mut out = boolean_subtract(solid, &cyl, &solid.name)
        .map_err(|e| format!("line {line}: bore `{}` boolean fallback failed: {e}", spec.name))?;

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

fn default_part_color_for_process(process: Option<&str>, index: usize) -> [f32; 3] {
    match process {
        Some("cnc") => [0.76, 0.79, 0.83],
        Some("sheet") => [0.72, 0.76, 0.80],
        Some("pcb") => [0.13, 0.44, 0.25],
        _ => default_part_color(index),
    }
}

fn resolve_part_material_and_density(
    part: &PartDecl,
    prog: &PartsProgram,
    inferred_process: Option<&str>,
) -> (String, f32) {
    if let Some(ref explicit_mat) = part.material {
        return (explicit_mat.clone(), density_for_material(explicit_mat));
    }
    let effective_proc = part.process.as_deref().or(inferred_process);
    match effective_proc {
        Some("cnc") => ("6061-T6 Aluminum".to_string(), DENSITY_ALUMINUM),
        Some("sheet") => ("5052-H32 Aluminum Sheet".to_string(), DENSITY_ALUMINUM_5052),
        Some("pcb") => ("FR4 PCB".to_string(), DENSITY_PCB_FR4),
        _ => {
            let mat = prog.material.clone().unwrap_or_else(|| "PETG".into());
            let d = density_for_material(&mat);
            (mat, d)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_resolved_part_meta(
    solid: &mut BRepSolid,
    part: &PartDecl,
    prog: &PartsProgram,
    base_material: &str,
    base_density: f32,
    base_color: [f32; 3],
    explode_dir: Vec3,
    part_index: usize,
) {
    let inferred_proc = solid.metadata.get("process").cloned();
    let effective_proc = part
        .process
        .as_deref()
        .or(inferred_proc.as_deref());

    let (mat, density) = if part.material.is_some() {
        (base_material.to_string(), base_density)
    } else if let Some(sheet_mat) = solid.metadata.get("sheet_material").cloned() {
        let d = density_for_material(&sheet_mat);
        (sheet_mat, d)
    } else if part.process.is_none() && inferred_proc.is_some() {
        resolve_part_material_and_density(part, prog, inferred_proc.as_deref())
    } else {
        (base_material.to_string(), base_density)
    };

    let color = if part.color_hex.is_some() {
        base_color
    } else {
        default_part_color_for_process(effective_proc, part_index)
    };

    apply_part_meta(solid, &mat, color, explode_dir, density);
    if let Some(proc_tag) = effective_proc {
        solid
            .metadata
            .insert("process".to_string(), proc_tag.to_string());
    }
}

fn preserve_solid_metadata(src: &BRepSolid, dst: &mut BRepSolid) {
    for (k, v) in &src.metadata {
        dst.metadata.entry(k.clone()).or_insert_with(|| v.clone());
    }
}

fn density_for_material(mat: &str) -> f32 {
    let m = mat.to_ascii_lowercase();
    if m.contains("fr4") || m.contains("fr-4") || m.contains("pcb") {
        DENSITY_PCB_FR4
    } else if m.contains("5052") {
        DENSITY_ALUMINUM_5052
    } else if m.contains("7075") {
        DENSITY_ALUMINUM_7075
    } else if m.contains("alum") || m.contains("6061") {
        DENSITY_ALUMINUM
    } else if m.contains("titanium") || m.contains("ti-6al") {
        DENSITY_TITANIUM
    } else if m.contains("copper") {
        DENSITY_COPPER
    } else if m.contains("brass") {
        DENSITY_BRASS
    } else if m.contains("steel") {
        DENSITY_STEEL
    } else if m.contains("pa12") || m.contains("cf") {
        DENSITY_PA12_CF
    } else if m.contains("nylon") || m.contains("pa6") || m.contains("pa") {
        DENSITY_NYLON
    } else if m.contains("tpu") {
        DENSITY_TPU
    } else if m.contains("pla") {
        DENSITY_PLA
    } else if m.contains("abs") || m.contains("asa") {
        DENSITY_ABS
    } else {
        DENSITY_PETG
    }
}

// ============================================================================
// Self-Teaching `#REF!` Diagnostics with Levenshtein Suggestions
// ============================================================================

fn format_ref_not_found(line: usize, selector: &str, available: &[String]) -> String {
    let hint = closest_match(selector, available.iter().map(String::as_str))
        .map(|s| format!(" — did you mean '{s}'?"))
        .unwrap_or_default();
    let preview: Vec<&str> = available.iter().take(10).map(String::as_str).collect();
    let suffix = if available.len() > 10 { ", ..." } else { "" };
    format!(
        "#REF! line {line}: unknown face '{selector}'{hint} (available: {}{suffix})",
        preview.join(", ")
    )
}

fn format_ref_error(line: usize, err: &RefError) -> String {
    match err {
        RefError::NotFound {
            selector,
            available,
        } => format_ref_not_found(line, selector, available),
        RefError::Ambiguous {
            selector,
            candidates,
        } => {
            let example = candidates
                .first()
                .map(String::as_str)
                .unwrap_or(selector.as_str());
            format!(
                "#REF! line {line}: face selector '{selector}' is ambiguous (matched {} faces: [{}]). Use an explicit path such as '{example}'.",
                candidates.len(),
                candidates.join(", ")
            )
        }
    }
}

// ============================================================================
// Real 3D Assembly Mate Resolution & Analytic Face Frame Extraction
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct FaceFrame {
    centroid: Vec3,
    normal: Vec3,
    is_cylinder: bool,
    axis: Vec3,
}

#[derive(Debug, Clone, Copy)]
enum MateFaceTarget {
    Solid { solid_idx: usize, face_id: u32 },
    Mesh { mesh_idx: usize, face_idx: usize },
}

impl MateFaceTarget {
    fn same_owner(&self, other: &Self) -> bool {
        match (*self, *other) {
            (Self::Solid { solid_idx: a, .. }, Self::Solid { solid_idx: b, .. }) => a == b,
            (Self::Mesh { mesh_idx: a, .. }, Self::Mesh { mesh_idx: b, .. }) => a == b,
            _ => false,
        }
    }

    fn face_frame(&self, solids: &[BRepSolid], meshes: &[SceneMesh]) -> FaceFrame {
        match *self {
            Self::Solid { solid_idx, face_id } => brep_face_frame(&solids[solid_idx], face_id),
            Self::Mesh { mesh_idx, face_idx } => {
                let fm = &meshes[mesh_idx].faces[face_idx];
                match fm.kind {
                    parts_geom::SurfaceKind::Cylinder { axis, .. } => FaceFrame {
                        centroid: fm.centroid,
                        normal: fm.normal.normalize(),
                        is_cylinder: true,
                        axis: axis.normalize(),
                    },
                    _ => FaceFrame {
                        centroid: fm.centroid,
                        normal: fm.normal.normalize(),
                        is_cylinder: false,
                        axis: fm.normal.normalize(),
                    },
                }
            }
        }
    }
}

fn resolve_assembly_face(
    selector: &str,
    solids: &[BRepSolid],
    meshes: &[SceneMesh],
    line: usize,
) -> Result<MateFaceTarget, String> {
    let sel = selector.trim();

    // 1. If `<part>.<face>` is specified, check matching solid first (supporting both exact path & suffix!)
    if let Some((part_prefix, suffix)) = sel.split_once('.') {
        for (si, s) in solids.iter().enumerate() {
            if s.name == part_prefix {
                match s.resolve_face(sel) {
                    Ok(fid) => {
                        return Ok(MateFaceTarget::Solid {
                            solid_idx: si,
                            face_id: fid,
                        });
                    }
                    Err(RefError::Ambiguous {
                        selector,
                        candidates,
                    }) => {
                        return Err(format_ref_error(
                            line,
                            &RefError::Ambiguous {
                                selector,
                                candidates,
                            },
                        ));
                    }
                    Err(RefError::NotFound { .. }) => {
                        if let Ok(fid) = s.resolve_face(suffix) {
                            return Ok(MateFaceTarget::Solid {
                                solid_idx: si,
                                face_id: fid,
                            });
                        }
                    }
                }
            }
        }
    }

    // 2. General search across all solids
    let mut matches = Vec::new();
    for (si, s) in solids.iter().enumerate() {
        match s.resolve_face(sel) {
            Ok(fid) => matches.push(MateFaceTarget::Solid {
                solid_idx: si,
                face_id: fid,
            }),
            Err(RefError::Ambiguous {
                selector,
                candidates,
            }) => {
                return Err(format_ref_error(
                    line,
                    &RefError::Ambiguous {
                        selector,
                        candidates,
                    },
                ));
            }
            Err(RefError::NotFound { .. }) => {}
        }
    }
    if matches.len() == 1 {
        return Ok(matches[0]);
    }

    // 3. Fallback search across imported `SceneMesh`es
    for (mi, m) in meshes.iter().enumerate() {
        if let Some(fi) = m.faces.iter().position(|f| {
            f.path == sel || f.path.ends_with(&format!(".{sel}"))
        }) {
            return Ok(MateFaceTarget::Mesh {
                mesh_idx: mi,
                face_idx: fi,
            });
        }
    }

    // 4. Not found -> emit `#REF!` with Levenshtein suggestion over all available faces
    let mut available: Vec<String> = Vec::new();
    for s in solids {
        for f in &s.faces {
            available.push(f.path.clone());
        }
    }
    for m in meshes {
        for f in &m.faces {
            available.push(f.path.clone());
        }
    }
    Err(format_ref_not_found(line, sel, &available))
}

fn brep_face_frame(solid: &BRepSolid, face_id: u32) -> FaceFrame {
    let Some(face) = solid.face_by_id(face_id) else {
        return FaceFrame {
            centroid: solid.bounds().center(),
            normal: Vec3::Z,
            is_cylinder: false,
            axis: Vec3::Z,
        };
    };

    match face.surface {
        AnalyticSurface::Plane { origin, normal, .. } => {
            let n = normal.normalize();
            let mut sum = Vec3::ZERO;
            let mut count = 0usize;
            let outer_loops: Vec<&FaceLoop> = face.loops.iter().filter(|l| l.is_outer).collect();
            let loops = if outer_loops.is_empty() {
                face.loops.iter().collect()
            } else {
                outer_loops
            };
            for lp in loops {
                for ce in &lp.coedges {
                    if let Some(edge) = solid.edges.get(ce.edge_id as usize) {
                        match edge.curve {
                            EdgeCurve::Circle {
                                center,
                                full_circle: true,
                                ..
                            } => {
                                sum = sum.add(center);
                                count += 1;
                            }
                            EdgeCurve::Circle {
                                center,
                                axis,
                                u_axis,
                                radius,
                                sweep_rad,
                                full_circle: false,
                            } => {
                                let v_axis = axis.normalize().cross(u_axis.normalize()).normalize();
                                let mid_a = sweep_rad * 0.5;
                                let mid_pt = center
                                    .add(u_axis.normalize().scale(radius * mid_a.cos()))
                                    .add(v_axis.scale(radius * mid_a.sin()));
                                sum = sum.add(mid_pt);
                                count += 1;
                            }
                            EdgeCurve::Line => {
                                let v_idx = if ce.reversed { edge.end } else { edge.start };
                                if let Some(v) = solid.vertices.get(v_idx as usize) {
                                    sum = sum.add(v.pos);
                                    count += 1;
                                }
                            }
                        }
                    }
                }
            }
            let raw_c = if count > 0 {
                sum.scale(1.0 / count as f32)
            } else {
                origin
            };
            // Project onto exact plane
            let signed_dist = raw_c.sub(origin).dot(n);
            let centroid = raw_c.sub(n.scale(signed_dist));
            FaceFrame {
                centroid,
                normal: n,
                is_cylinder: false,
                axis: n,
            }
        }
        AnalyticSurface::Cylinder {
            origin,
            axis,
            inward,
            ..
        } => {
            let ax = axis.normalize();
            let mut t_min = f32::INFINITY;
            let mut t_max = f32::NEG_INFINITY;
            for lp in &face.loops {
                for ce in &lp.coedges {
                    if let Some(edge) = solid.edges.get(ce.edge_id as usize) {
                        if let EdgeCurve::Circle { center, .. } = edge.curve {
                            let t = center.sub(origin).dot(ax);
                            t_min = t_min.min(t);
                            t_max = t_max.max(t);
                        }
                        if let Some(v) = solid.vertices.get(edge.start as usize) {
                            let t = v.pos.sub(origin).dot(ax);
                            t_min = t_min.min(t);
                            t_max = t_max.max(t);
                        }
                        if let Some(v) = solid.vertices.get(edge.end as usize) {
                            let t = v.pos.sub(origin).dot(ax);
                            t_min = t_min.min(t);
                            t_max = t_max.max(t);
                        }
                    }
                }
            }
            let t_mid = if t_min.is_finite() && t_max.is_finite() {
                0.5 * (t_min + t_max)
            } else {
                0.0
            };
            let centroid = origin.add(ax.scale(t_mid));
            FaceFrame {
                centroid,
                normal: if inward { ax.scale(-1.0) } else { ax },
                is_cylinder: true,
                axis: ax,
            }
        }
        AnalyticSurface::Cone {
            origin,
            axis,
            height,
            inward,
            ..
        } => {
            let ax = axis.normalize();
            FaceFrame {
                centroid: origin.add(ax.scale(height * 0.5)),
                normal: if inward { ax.scale(-1.0) } else { ax },
                is_cylinder: true,
                axis: ax,
            }
        }
        AnalyticSurface::Sphere { center, .. } => FaceFrame {
            centroid: center,
            normal: Vec3::Z,
            is_cylinder: false,
            axis: Vec3::Z,
        },
        AnalyticSurface::Torus { center, axis, .. } => {
            let ax = axis.normalize();
            FaceFrame {
                centroid: center,
                normal: ax,
                is_cylinder: true,
                axis: ax,
            }
        }
    }
}

// ============================================================================
// v2.1 Kernel Builders: Helical Sweep, Trimmed-NURBS Canopy, Sheet Bracket, Rib
// ============================================================================

fn intern_line_coedge(
    solid: &mut BRepSolid,
    edge_map: &mut HashMap<(u32, u32), u32>,
    a: u32,
    b: u32,
) -> CoEdge {
    let (key, reversed) = if a < b { ((a, b), false) } else { ((b, a), true) };
    let edge_id = *edge_map
        .entry(key)
        .or_insert_with(|| solid.add_edge(key.0, key.1, EdgeCurve::Line));
    CoEdge { edge_id, reversed }
}

fn emit_tagged_faceted_tris(
    solid: &mut BRepSolid,
    edge_map: &mut HashMap<(u32, u32), u32>,
    tris: &[(u32, u32, u32, &'static str)],
    solid_name: &str,
    creator: &str,
) {
    let color = solid.color;
    let mut role_counts: HashMap<&'static str, usize> = HashMap::new();
    for &(v0, v1, v2, role) in tris {
        let p0 = solid.vertices[v0 as usize].pos;
        let p1 = solid.vertices[v1 as usize].pos;
        let p2 = solid.vertices[v2 as usize].pos;
        let e1 = p1.sub(p0);
        let e2 = p2.sub(p0);
        let raw_n = e1.cross(e2);
        let n = if raw_n.len() > 1e-9 {
            raw_n.normalize()
        } else {
            Vec3::Z
        };
        let u = if e1.len() > 1e-9 {
            e1.normalize()
        } else {
            Vec3::X
        };
        let ce0 = intern_line_coedge(solid, edge_map, v0, v1);
        let ce1 = intern_line_coedge(solid, edge_map, v1, v2);
        let ce2 = intern_line_coedge(solid, edge_map, v2, v0);
        let cnt = role_counts.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        let path = if idx == 0 {
            format!("{solid_name}.{role}")
        } else {
            format!("{solid_name}.{role}[{idx}]")
        };
        let lin_role = if idx == 0 {
            role.to_string()
        } else {
            format!("{role}_facet")
        };
        solid.add_face(
            path,
            FaceLineage {
                creator_node: creator.into(),
                role: lin_role,
                split_index: idx as u32,
                history: Vec::new(),
            },
            AnalyticSurface::Plane {
                origin: p0,
                normal: n,
                u_axis: u,
            },
            vec![FaceLoop {
                coedges: vec![ce0, ce1, ce2],
                is_outer: true,
            }],
            color,
            None,
            DiffTag::Unchanged,
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn build_sweep_helix_solid(
    radius: f32,
    pitch: f32,
    turns: f32,
    wire_d: f32,
    left_hand: bool,
    segments_per_turn: usize,
    part_name: &str,
    line: usize,
) -> Result<BRepSolid, String> {
    if radius <= 0.1 || !radius.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` radius must be > 0.1 mm, got {radius}"
        ));
    }
    if wire_d <= 0.1 || !wire_d.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` wire_d must be > 0.1 mm, got {wire_d}"
        ));
    }
    let r_wire = wire_d * 0.5;
    if r_wire >= radius - 0.05 {
        return Err(format!(
            "line {line}: `sweep_helix` wire radius ({r_wire:.2} mm) must be smaller than helix radius ({radius:.2} mm)"
        ));
    }
    if pitch.abs() < 0.05 || !pitch.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` pitch must be non-zero, got {pitch}"
        ));
    }
    if turns <= 0.05 || !turns.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` turns must be > 0.05, got {turns}"
        ));
    }

    let n_prof = 12usize;
    let section_rz: Vec<(f32, f32)> = (0..n_prof)
        .map(|k| {
            let a = (k as f32 / n_prof as f32) * TAU;
            (r_wire * a.cos(), r_wire * a.sin())
        })
        .collect();

    let mut solid = if segments_per_turn == 24 {
        sweep_helix(&section_rz, radius, pitch, turns, part_name)
            .map_err(|e| format!("line {line}: {e}"))?
    } else {
        let n_steps = ((turns * segments_per_turn as f32).ceil() as usize).clamp(12, 480);
        let m = section_rz.len();
        let mut s = BRepSolid::new(part_name);
        let mut rings: Vec<Vec<u32>> = Vec::with_capacity(n_steps + 1);
        for st in 0..=n_steps {
            let frac = st as f32 / n_steps as f32;
            let th = frac * turns * TAU;
            let (sin_t, cos_t) = th.sin_cos();
            let zc = frac * turns * pitch;
            let mut ring = Vec::with_capacity(m);
            for &(dr, dz) in &section_rz {
                let rr = radius + dr;
                ring.push(s.add_vertex(Vec3::new(rr * cos_t, rr * sin_t, zc + dz)));
            }
            rings.push(ring);
        }
        let mut tris: Vec<(u32, u32, u32, &'static str)> = Vec::with_capacity(n_steps * m * 2);
        for st in 0..n_steps {
            for i in 0..m {
                let j = (i + 1) % m;
                let a = rings[st][i];
                let b = rings[st + 1][i];
                let c = rings[st + 1][j];
                let d = rings[st][j];
                tris.push((a, b, c, "helix"));
                tris.push((a, c, d, "helix"));
            }
        }
        let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
        emit_tagged_faceted_tris(&mut s, &mut edge_map, &tris, part_name, "sweep_helix");

        let start_ces: Vec<CoEdge> = (0..m)
            .map(|i| intern_line_coedge(&mut s, &mut edge_map, rings[0][i], rings[0][(i + 1) % m]))
            .collect();
        s.add_face(
            format!("{part_name}.cap_start"),
            FaceLineage::new("sweep_helix", "cap_start"),
            AnalyticSurface::Plane {
                origin: Vec3::new(radius, 0.0, 0.0),
                normal: Vec3::new(0.0, -1.0, 0.0),
                u_axis: Vec3::X,
            },
            vec![FaceLoop {
                coedges: start_ces,
                is_outer: true,
            }],
            s.color,
            None,
            DiffTag::Unchanged,
        );

        let end_th = turns * TAU;
        let (se, ce) = end_th.sin_cos();
        let end_ring = &rings[n_steps];
        let end_ces: Vec<CoEdge> = (0..m)
            .rev()
            .map(|i| {
                intern_line_coedge(
                    &mut s,
                    &mut edge_map,
                    end_ring[(i + 1) % m],
                    end_ring[i],
                )
            })
            .collect();
        s.add_face(
            format!("{part_name}.cap_end"),
            FaceLineage::new("sweep_helix", "cap_end"),
            AnalyticSurface::Plane {
                origin: Vec3::new(radius * ce, radius * se, turns * pitch),
                normal: Vec3::new(-se, ce, 0.0),
                u_axis: Vec3::new(ce, se, 0.0),
            },
            vec![FaceLoop {
                coedges: end_ces,
                is_outer: true,
            }],
            s.color,
            None,
            DiffTag::Unchanged,
        );
        s
    };

    if left_hand {
        solid = ops::mirror(&solid, MirrorAxis::X);
    }
    let z_shift = r_wire - (turns * pitch).min(0.0);
    solid = ops::translate(&solid, 0.0, 0.0, z_shift);
    Ok(solid)
}

fn parse_nurbs_holes_meta(val: Option<&String>) -> Vec<(f64, f64, f64)> {
    let Some(raw) = val else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for entry in raw.split(';') {
        let parts: Vec<&str> = entry.split(',').collect();
        if parts.len() == 3
            && let (Ok(u), Ok(v), Ok(d)) = (
                parts[0].parse::<f64>(),
                parts[1].parse::<f64>(),
                parts[2].parse::<f64>(),
            )
        {
            out.push((u, v, d));
        }
    }
    out
}

fn encode_nurbs_holes_meta(holes: &[(f64, f64, f64)]) -> String {
    holes
        .iter()
        .map(|(u, v, d)| format!("{u:.6},{v:.6},{d:.6}"))
        .collect::<Vec<_>>()
        .join(";")
}

#[allow(clippy::too_many_arguments)]
fn build_nurbs_canopy_solid(
    w_mm: f32,
    d_mm: f32,
    crown_h_mm: f32,
    thickness_mm: f32,
    holes: &[(f64, f64, f64)],
    part_name: &str,
    line: usize,
) -> Result<BRepSolid, String> {
    if w_mm <= 2.0 || d_mm <= 2.0 || crown_h_mm <= 1.0 || thickness_mm <= 0.2 {
        return Err(format!(
            "line {line}: `nurbs_canopy` requires positive dimensions (w={w_mm}, d={d_mm}, crown_h={crown_h_mm}, thickness={thickness_mm})"
        ));
    }

    let w = f64::from(w_mm);
    let d = f64::from(d_mm);
    let crown_h = f64::from(crown_h_mm);
    let wall_t = f64::from(thickness_mm).clamp(0.4, (crown_h * 0.6).min(w * 0.2).max(0.5));
    let z_foot = wall_t;

    // 4 smooth ergonomic arch section curves swept along Y in [-d/2, +d/2]
    const TAPER_X: [f64; 4] = [0.94, 1.0, 1.0, 0.92];
    const TAPER_H: [f64; 4] = [0.80, 0.98, 1.0, 0.84];

    let mut outer_curves = Vec::with_capacity(4);
    let mut inner_curves = Vec::with_capacity(4);
    for j in 0..4 {
        let frac = j as f64 / 3.0;
        let y = -0.5 * d + d * frac;
        let half_x = 0.5 * w * TAPER_X[j];
        let st_crown = crown_h * TAPER_H[j];

        let arch_pts: Vec<[f64; 3]> = (0..7)
            .map(|k| {
                let s = -1.0 + 2.0 * (k as f64 / 6.0);
                let x = half_x * s;
                let profile = (1.0 - s * s).max(0.0).powf(0.82);
                let z = z_foot + st_crown * profile;
                [x, y, z]
            })
            .collect();
        let inner_pts: Vec<[f64; 3]> = (0..7)
            .map(|k| {
                let s = -1.0 + 2.0 * (k as f64 / 6.0);
                let dx = half_x;
                let dz_ds = if s.abs() < 1e-6 {
                    0.0
                } else {
                    -2.0 * s * 0.82 * st_crown * (1.0 - s * s).max(1e-4).powf(-0.18)
                };
                let n = Vec3d::new(-dz_ds, 0.0, dx).normalize();
                let o = Vec3d::from_array(arch_pts[k]);
                let mut inp = o.sub(n.scale(wall_t));
                if k == 0 || k == 6 {
                    inp = Vec3d::new(
                        o.x - o.x.signum() * wall_t * 0.65,
                        y,
                        (o.z - wall_t * 0.75).max(0.0),
                    );
                }
                inp.to_array()
            })
            .collect();

        outer_curves.push(
            NurbsCurve::interpolate_points(&arch_pts, 3)
                .map_err(|e| format!("line {line}: nurbs_canopy outer curve failed: {e}"))?,
        );
        inner_curves.push(
            NurbsCurve::interpolate_points(&inner_pts, 3)
                .map_err(|e| format!("line {line}: nurbs_canopy inner curve failed: {e}"))?,
        );
    }

    let outer_surf = NurbsSurface::loft_curves(&outer_curves)
        .map_err(|e| format!("line {line}: nurbs_canopy outer loft failed: {e}"))?;
    let inner_surf = NurbsSurface::loft_curves(&inner_curves)
        .map_err(|e| format!("line {line}: nurbs_canopy inner loft failed: {e}"))?;

    let rect_loop = TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true);
    let mut inner_loops = Vec::with_capacity(holes.len());
    for &(u_c, v_c, port_d) in holes {
        let uc = u_c.clamp(0.12, 0.88);
        let vc = v_c.clamp(0.12, 0.88);
        let du = 0.02;
        let dv = 0.02;
        let p_u0 = Vec3d::from_array(outer_surf.eval((uc - du).max(0.0), vc));
        let p_u1 = Vec3d::from_array(outer_surf.eval((uc + du).min(1.0), vc));
        let u_span = p_u1.dist(p_u0) / ((uc + du).min(1.0) - (uc - du).max(0.0)).max(1e-6);
        let p_v0 = Vec3d::from_array(outer_surf.eval(uc, (vc - dv).max(0.0)));
        let p_v1 = Vec3d::from_array(outer_surf.eval(uc, (vc + dv).min(1.0)));
        let v_span = p_v1.dist(p_v0) / ((vc + dv).min(1.0) - (vc - dv).max(0.0)).max(1e-6);

        let max_ru = uc.min(1.0 - uc) - 0.05;
        let max_rv = vc.min(1.0 - vc) - 0.05;
        let r_u = ((port_d * 0.5) / u_span.max(1.0)).clamp(0.04, max_ru.max(0.05));
        let r_v = ((port_d * 0.5) / v_span.max(1.0)).clamp(0.04, max_rv.max(0.05));
        inner_loops.push(TrimLoop2D::circle(uc, vc, r_u, r_v, 28, false));
    }

    let outer_face = TrimmedNurbsFace {
        face_path: format!("{part_name}.skin"),
        surface: outer_surf,
        outer_loop: rect_loop,
        inner_loops,
        color_rgb: [0.36, 0.68, 0.52],
        is_inward: false,
    };

    let tess = outer_face.tessellate_detailed(0.15);
    if tess.positions.is_empty() || tess.triangles.is_empty() {
        return Err(format!(
            "line {line}: `nurbs_canopy` tessellation produced empty surface"
        ));
    }

    let mut solid = BRepSolid::new(part_name);
    let n = tess.positions.len();
    let mut outer_vid = Vec::with_capacity(n);
    let mut inner_vid = Vec::with_capacity(n);
    for (idx, &pos) in tess.positions.iter().enumerate() {
        outer_vid.push(solid.add_vertex(pos));
        let [u, v] = tess.uvs[idx];
        let ip = Vec3d::from_array(inner_surf.eval(u, v)).to_vec3();
        inner_vid.push(solid.add_vertex(ip));
    }

    let mut dir_edges: HashSet<(u32, u32)> = HashSet::with_capacity(tess.triangles.len() * 3);
    let mut all_tris: Vec<(u32, u32, u32, &'static str)> =
        Vec::with_capacity(tess.triangles.len() * 2 + tess.outer_ring.len() * 2 + 128);

    for &[a, b, c] in &tess.triangles {
        dir_edges.insert((a, b));
        dir_edges.insert((b, c));
        dir_edges.insert((c, a));
        all_tris.push((outer_vid[a as usize], outer_vid[b as usize], outer_vid[c as usize], "skin"));
        all_tris.push((
            inner_vid[a as usize],
            inner_vid[c as usize],
            inner_vid[b as usize],
            "inner_skin",
        ));
    }

    let mut inner_ring_verts: HashSet<u32> = HashSet::new();
    for ring in &tess.inner_rings {
        for &vid in ring {
            inner_ring_verts.insert(vid);
        }
    }

    // Collect boundary edges deterministically and stitch outer <-> inner watertightly!
    let mut boundary_edges: Vec<(u32, u32)> = dir_edges
        .iter()
        .copied()
        .filter(|&(u, v)| !dir_edges.contains(&(v, u)))
        .collect();
    boundary_edges.sort_unstable();

    for (u, v) in boundary_edges {
        let role = if inner_ring_verts.contains(&u) && inner_ring_verts.contains(&v) {
            "port"
        } else {
            "rim"
        };
        let ou = outer_vid[u as usize];
        let ov = outer_vid[v as usize];
        let iu = inner_vid[u as usize];
        let iv = inner_vid[v as usize];
        all_tris.push((ov, ou, iu, role));
        all_tris.push((ov, iu, iv, role));
    }

    // Ensure strictly positive enclosed volume
    let mut signed_vol6 = 0.0f64;
    for &(a, b, c, _) in &all_tris {
        let pa = Vec3d::from_vec3(solid.vertices[a as usize].pos);
        let pb = Vec3d::from_vec3(solid.vertices[b as usize].pos);
        let pc = Vec3d::from_vec3(solid.vertices[c as usize].pos);
        signed_vol6 += pa.dot(pb.cross(pc));
    }
    if signed_vol6 < 0.0 {
        for t in &mut all_tris {
            std::mem::swap(&mut t.1, &mut t.2);
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(all_tris.len() * 2);
    emit_tagged_faceted_tris(&mut solid, &mut edge_map, &all_tris, part_name, "nurbs_canopy");

    solid
        .metadata
        .insert("nurbs_kind".into(), "canopy".into());
    solid.metadata.insert("nurbs_w".into(), format!("{w_mm}"));
    solid.metadata.insert("nurbs_d".into(), format!("{d_mm}"));
    solid
        .metadata
        .insert("nurbs_crown_h".into(), format!("{crown_h_mm}"));
    solid
        .metadata
        .insert("nurbs_thickness".into(), format!("{thickness_mm}"));
    if !holes.is_empty() {
        solid
            .metadata
            .insert("nurbs_holes".into(), encode_nurbs_holes_meta(holes));
    }

    Ok(solid)
}

#[allow(clippy::too_many_arguments)]
fn build_sheet_bracket_solid(
    w_mm: f32,
    base_l_mm: f32,
    flange_h_mm: f32,
    thickness_mm: f32,
    bend_r_mm: f32,
    angle_deg: f32,
    k_factor: f32,
    material_raw: &str,
    u_channel: bool,
    part_name: &str,
    line: usize,
) -> Result<(BRepSolid, SheetDecl), String> {
    if w_mm <= 1.0 || base_l_mm <= 2.0 || flange_h_mm <= 2.0 || thickness_mm < 0.2 || bend_r_mm < 0.1
    {
        return Err(format!(
            "line {line}: `sheet_bracket` requires positive dimensions (w={w_mm}, base_l={base_l_mm}, flange_h={flange_h_mm}, t={thickness_mm}, bend_r={bend_r_mm})"
        ));
    }
    if !(10.0..=170.0).contains(&angle_deg) {
        return Err(format!(
            "line {line}: `sheet_bracket` bend angle must be in 10..170 deg, got {angle_deg}"
        ));
    }
    let kf = k_factor.clamp(0.10, 0.80);
    let t = thickness_mm;
    let r_in = bend_r_mm;
    let r_out = r_in + t;
    let theta = angle_deg.to_radians();
    let dir_y = theta.cos();
    let dir_z = theta.sin();
    let n_arc = 10usize;
    let setback = r_out * (theta * 0.5).tan().clamp(0.2, 2.0);
    let straight_flange = (flange_h_mm - setback).max(t);

    let mut poly_yz: Vec<Vec2> = Vec::with_capacity(64);
    let bend_center_yz: Vec2;
    let y_tan_pos: f32;
    let y_flat_min: f32;

    if u_channel {
        // Symmetric U-channel centered around Y = 0 with flanges on both -Y and +Y ends
        let half_flat = ((base_l_mm * 0.5) - setback).max(t * 2.0);
        y_tan_pos = half_flat;
        y_flat_min = -half_flat;
        let cy_r = half_flat;
        let cy_l = -half_flat;
        let cz = t + r_in;
        bend_center_yz = Vec2::new(cy_r, cz);

        // Bottom flat left->right
        poly_yz.push(Vec2::new(cy_l, 0.0));
        poly_yz.push(Vec2::new(cy_r, 0.0));
        // Right outer arc (-pi/2 -> -pi/2 + theta)
        for k in 1..=n_arc {
            let a = -FRAC_PI_2 + theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_r + r_out * a.cos(), cz + r_out * a.sin()));
        }
        let r_out_end = *poly_yz.last().unwrap();
        let a_end = -FRAC_PI_2 + theta;
        let r_in_end = Vec2::new(cy_r + r_in * a_end.cos(), cz + r_in * a_end.sin());
        poly_yz.push(Vec2::new(
            r_out_end.x + dir_y * straight_flange,
            r_out_end.y + dir_z * straight_flange,
        ));
        poly_yz.push(Vec2::new(
            r_in_end.x + dir_y * straight_flange,
            r_in_end.y + dir_z * straight_flange,
        ));
        // Right inner arc back to top of base
        for k in 0..=n_arc {
            let a = a_end - theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_r + r_in * a.cos(), cz + r_in * a.sin()));
        }
        // Left inner arc (mirrored across Y=0: angle -pi/2 -> -pi/2 - theta)
        let a_left_end = -FRAC_PI_2 - theta;
        for k in 0..=n_arc {
            let a = -FRAC_PI_2 - theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_l + r_in * a.cos(), cz + r_in * a.sin()));
        }
        let l_in_end = *poly_yz.last().unwrap();
        let l_out_end = Vec2::new(cy_l + r_out * a_left_end.cos(), cz + r_out * a_left_end.sin());
        let l_dir_y = -dir_y;
        poly_yz.push(Vec2::new(
            l_in_end.x + l_dir_y * straight_flange,
            l_in_end.y + dir_z * straight_flange,
        ));
        poly_yz.push(Vec2::new(
            l_out_end.x + l_dir_y * straight_flange,
            l_out_end.y + dir_z * straight_flange,
        ));
        // Left outer arc back to bottom flat
        for k in 0..n_arc {
            let a = a_left_end + theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_l + r_out * a.cos(), cz + r_out * a.sin()));
        }
    } else {
        // L-bracket centered around Y = 0
        let y_shift = -0.5 * base_l_mm;
        let y_start = y_shift;
        let y_tan = y_shift + (base_l_mm - setback).max(t * 2.0);
        y_tan_pos = y_tan;
        y_flat_min = y_start;
        let cz = t + r_in;
        bend_center_yz = Vec2::new(y_tan, cz);

        poly_yz.push(Vec2::new(y_start, 0.0));
        poly_yz.push(Vec2::new(y_tan, 0.0));
        for k in 1..=n_arc {
            let a = -FRAC_PI_2 + theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(y_tan + r_out * a.cos(), cz + r_out * a.sin()));
        }
        let out_end = *poly_yz.last().unwrap();
        let a_end = -FRAC_PI_2 + theta;
        let in_end = Vec2::new(y_tan + r_in * a_end.cos(), cz + r_in * a_end.sin());
        poly_yz.push(Vec2::new(
            out_end.x + dir_y * straight_flange,
            out_end.y + dir_z * straight_flange,
        ));
        poly_yz.push(Vec2::new(
            in_end.x + dir_y * straight_flange,
            in_end.y + dir_z * straight_flange,
        ));
        for k in 0..=n_arc {
            let a = a_end - theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(y_tan + r_in * a.cos(), cz + r_in * a.sin()));
        }
        poly_yz.push(Vec2::new(y_start, t));
    }

    let raw = ops::extrude(&Profile2D::polygon(&poly_yz), w_mm, part_name)
        .map_err(|e| format!("line {line}: sheet_bracket extrude failed: {e}"))?;
    let r1 = ops::rotate_xyz(&raw, 90.0, 0.0, 0.0);
    let r2 = ops::rotate_xyz(&r1, 0.0, 0.0, 90.0);
    let mut solid = ops::translate(&r2, -w_mm * 0.5, 0.0, 0.0);

    // Optional clean bend-relief circular notches near bend tangent when base & width allow ample clearance
    let relief_d = (t * 1.1).clamp(1.2, 3.0);
    let relief_r = relief_d * 0.5;
    let flat_span = y_tan_pos - y_flat_min;
    if w_mm >= 16.0 && flat_span >= relief_d + 4.0 {
        let rx = (w_mm * 0.5 - relief_r - 2.5).max(3.0);
        let ry = y_tan_pos - relief_r - 1.5;
        if ry > y_flat_min + relief_r + 1.0
            && let Ok(s1) = ops::add_bore(&solid, BoreSpec::through("relief_l", [-rx, ry], relief_d))
            && let Ok(s2) = ops::add_bore(&s1, BoreSpec::through("relief_r", [rx, ry], relief_d))
        {
            solid = s2;
        }
    }

    // Deterministic semantic face naming: `<part>.base`, `<part>.flange`, `<part>.bend_line`, ...
    let flange_out_n = Vec3::new(0.0, theta.sin(), -theta.cos()).normalize();
    let flange_in_n = flange_out_n.scale(-1.0);
    let mut role_counts: HashMap<&'static str, usize> = HashMap::new();
    for f in &mut solid.faces {
        let role: &'static str = match f.surface {
            AnalyticSurface::Cylinder { inward: true, .. } => "relief",
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.z > 0.95 && (origin.z - t).abs() < 0.25 =>
            {
                "base"
            }
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.z < -0.95 && origin.z.abs() < 0.25 =>
            {
                "base_bottom"
            }
            AnalyticSurface::Plane { normal, .. }
                if normal.dot(flange_in_n) > 0.96 || normal.dot(flange_out_n) > 0.96 =>
            {
                "flange"
            }
            AnalyticSurface::Plane { origin, normal, .. } if normal.x.abs() < 0.15 => {
                // Distinguish inner concave bend arc vs outer convex bend arc vs tip edges
                let dy = origin.y - bend_center_yz.x;
                let dz = origin.z - bend_center_yz.y;
                let dist_center = dy.hypot(dz);
                if (dist_center - r_in).abs() < t * 0.45 && (dy * normal.y + dz * normal.z) < 0.0 {
                    "bend_line"
                } else if (dist_center - r_out).abs() < t * 0.45
                    && (dy * normal.y + dz * normal.z) > 0.0
                {
                    "bend_outer"
                } else {
                    "edge"
                }
            }
            _ => "edge",
        };
        let cnt = role_counts.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        f.path = if idx == 0 {
            format!("{part_name}.{role}")
        } else {
            format!("{part_name}.{role}[{idx}]")
        };
        f.lineage.role = role.into();
        f.min_wall_mm = Some(t);
    }

    let sheet_material_label = normalize_sheet_material_name(material_raw);
    solid.metadata.insert("process".into(), "sheet".into());
    solid
        .metadata
        .insert("sheet_material".into(), sheet_material_label.clone());
    solid
        .metadata
        .insert("sheet_thickness_mm".into(), format!("{t:.2}"));
    solid
        .metadata
        .insert("sheet_bend_r_mm".into(), format!("{r_in:.2}"));
    solid
        .metadata
        .insert("sheet_angle_deg".into(), format!("{angle_deg:.1}"));
    solid
        .metadata
        .insert("sheet_k_factor".into(), format!("{kf:.3}"));

    let decl = SheetDecl {
        part_name: part_name.to_string(),
        width_mm: w_mm,
        base_length_mm: base_l_mm,
        flange_height_mm: flange_h_mm,
        thickness_mm: t,
        bend_radius_mm: r_in,
        bend_angle_deg: angle_deg,
        k_factor: kf,
        material: material_raw.to_string(),
        u_channel,
        line,
    };

    Ok((solid, decl))
}

fn normalize_sheet_material_name(raw: &str) -> String {
    let low = raw.trim().to_ascii_lowercase();
    if low == "5052" || low == "5052-h32" || low == "al5052" || low == "al5052-h32" {
        "5052-H32 Aluminum Sheet".into()
    } else if low == "6061" || low == "6061-t6" || low == "al6061" {
        "6061-T6 Aluminum Sheet".into()
    } else if low.contains("sheet") {
        raw.trim().to_string()
    } else {
        format!("{} Sheet", raw.trim())
    }
}

fn build_rib_solid(
    w_mm: f32,
    d_mm: f32,
    h_mm: f32,
    r_start_mm: f32,
    r_end_mm: f32,
    part_name: &str,
    line: usize,
) -> Result<BRepSolid, String> {
    if w_mm <= 0.5 || d_mm <= 0.5 || h_mm <= 0.5 {
        return Err(format!(
            "line {line}: `rib` requires positive dimensions (w={w_mm}, d={d_mm}, h={h_mm})"
        ));
    }
    if r_start_mm < 0.0 || r_end_mm < 0.0 || !r_start_mm.is_finite() || !r_end_mm.is_finite() {
        return Err(format!(
            "line {line}: `rib` fillet radii must be >= 0 (r_start={r_start_mm}, r_end={r_end_mm})"
        ));
    }

    let r_max = r_start_mm.max(r_end_mm);
    if r_max < 1e-4 {
        let mut s = ops::box_solid(w_mm, d_mm, h_mm, part_name)?;
        if let Some(f) = s.faces.first_mut() {
            f.path = format!("{part_name}.rib_fillet");
            f.lineage.role = "rib_fillet".into();
        }
        return Ok(s);
    }

    let n_st = 10usize;
    let n_arc = 6usize;
    let m = 3 + (n_arc + 1); // 0:back-bot, 1:back-top, 2:front-top, 3..=3+n_arc: fillet arc to deck
    let half_w = w_mm * 0.5;
    let half_d = d_mm * 0.5;
    let max_r = (h_mm - 0.15).max(0.1);

    let mut solid = BRepSolid::new(part_name);
    let mut grid: Vec<Vec<u32>> = Vec::with_capacity(n_st + 1);
    for st in 0..=n_st {
        let u = st as f32 / n_st as f32;
        let x = -half_w + w_mm * u;
        let r_u = (r_start_mm + (r_end_mm - r_start_mm) * u).clamp(0.05, max_r);
        let mut col = Vec::with_capacity(m);
        col.push(solid.add_vertex(Vec3::new(x, -half_d, 0.0)));
        col.push(solid.add_vertex(Vec3::new(x, -half_d, h_mm)));
        col.push(solid.add_vertex(Vec3::new(x, half_d, h_mm)));
        for k in 0..=n_arc {
            let ang = PI + FRAC_PI_2 * (k as f32 / n_arc as f32);
            let y = half_d + r_u + r_u * ang.cos();
            let z = (r_u + r_u * ang.sin()).max(0.0);
            col.push(solid.add_vertex(Vec3::new(x, y, z)));
        }
        grid.push(col);
    }

    let mut tris: Vec<(u32, u32, u32, &'static str)> = Vec::with_capacity(n_st * m * 2);
    for st in 0..n_st {
        for k in 0..m {
            let kn = (k + 1) % m;
            let role = match k {
                0 => "back",
                1 => "top",
                2 => "front",
                idx if idx < m - 1 => "rib_fillet",
                _ => "bottom",
            };
            let a = grid[st][kn];
            let b = grid[st][k];
            let c = grid[st + 1][k];
            let d = grid[st + 1][kn];
            tris.push((a, b, c, role));
            tris.push((a, c, d, role));
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
    emit_tagged_faceted_tris(&mut solid, &mut edge_map, &tris, part_name, "rib");

    // Left end cap (`x = -half_w`, outward normal `-X`, loop `0 -> 1 -> ... -> m-1 -> 0`)
    let left_ces: Vec<CoEdge> = (0..m)
        .map(|k| intern_line_coedge(&mut solid, &mut edge_map, grid[0][k], grid[0][(k + 1) % m]))
        .collect();
    solid.add_face(
        format!("{part_name}.left"),
        FaceLineage::new("rib", "left"),
        AnalyticSurface::Plane {
            origin: Vec3::new(-half_w, 0.0, 0.0),
            normal: Vec3::new(-1.0, 0.0, 0.0),
            u_axis: Vec3::Y,
        },
        vec![FaceLoop {
            coedges: left_ces,
            is_outer: true,
        }],
        solid.color,
        Some(d_mm),
        DiffTag::Unchanged,
    );

    // Right end cap (`x = +half_w`, outward normal `+X`, loop reversed)
    let right_ces: Vec<CoEdge> = (0..m)
        .rev()
        .map(|k| {
            intern_line_coedge(
                &mut solid,
                &mut edge_map,
                grid[n_st][(k + 1) % m],
                grid[n_st][k],
            )
        })
        .collect();
    solid.add_face(
        format!("{part_name}.right"),
        FaceLineage::new("rib", "right"),
        AnalyticSurface::Plane {
            origin: Vec3::new(half_w, 0.0, 0.0),
            normal: Vec3::X,
            u_axis: Vec3::Y,
        },
        vec![FaceLoop {
            coedges: right_ces,
            is_outer: true,
        }],
        solid.color,
        Some(d_mm),
        DiffTag::Unchanged,
    );

    Ok(solid)
}
