//! Evaluate declarative programs and parts, retaining source locations and reference diagnostics.

#![forbid(unsafe_code)]

mod assembly;
mod expr;
mod geometry;
mod material;

pub(crate) use assembly::assemble_evaluated;
pub use assembly::{combine_solids_and_meshes, merge_scene_meshes};

use crate::ast::{PartDecl, PartStmt, PartsProgram, SheetDecl, SlicerIntent};
use crate::hardware::lookup_sku;
use crate::units::{UnitEnv, closest_match, eval_expr, quantity_from_unit};
use expr::{
    add_bore_robust, apply_boss_op, apply_pocket_op, apply_solid_pipe_op, axis_frame,
    eval_bore_spec, eval_profile_expr, eval_solid_expr,
};
use material::{
    apply_resolved_part_meta, default_part_color_for_process, parse_hex_color,
    resolve_part_material_and_density,
};
use parts_geom::{AnalyticSurface, BRepSolid, BoreSpec, Profile2D, RefError, SceneMesh, Vec3, ops};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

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
                let next =
                    apply_pocket_op(cur, name, spec, &env, &profiles, &mut ref_errors, *line)?;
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
                            let (entry_origin, entry_normal) =
                                match s.face_by_id(fid).map(|f| &f.surface) {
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

    // Faces without a named feature inherit the part declaration line.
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
