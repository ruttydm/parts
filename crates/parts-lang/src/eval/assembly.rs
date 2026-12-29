//! Resolve placements and face mates, then combine solid and imported mesh instances.

use super::{
    EvaluatedPart, eval_length_or_scalar, format_ref_error, format_ref_not_found,
    rename_imported_mesh, rename_solid,
};
use crate::ast::PartsProgram;
use crate::hardware::lookup_sku;
use crate::units::{UnitEnv, eval_expr};
use parts_geom::{
    Aabb, AnalyticSurface, BRepAssembly, BRepSolid, EdgeCurve, FaceLoop, RefError, SceneMesh, Vec3,
    ops,
};
use std::collections::{BTreeMap, HashMap};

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

pub(super) fn translate_scene_mesh(mesh: &mut SceneMesh, delta: Vec3) {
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
        if let Some(fi) = m
            .faces
            .iter()
            .position(|f| f.path == sel || f.path.ends_with(&format!(".{sel}")))
        {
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
