//! Clean-room universal ISO-10303-21 STEP AP214/AP242 B-rep importer, multi-part assembly
//! transform resolver, presentation style (RGB) reader, and automatic mechanical feature recognizer.
//!
//! Supports real-world STEP exports from SolidWorks, Autodesk Fusion, OpenCASCADE / FreeCAD,
//! McMaster-Carr (inch & metric), KiCad, Siemens NX, Creo, Rhino, and `parts`'s own AP214/AP242
//! exporters with zero external crate dependencies.

use crate::builder::{PosKey, SceneBuilder, quantize};
use crate::nurbs::Vec3d;
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use assembly::{Transform3d, parse_raw_point_vec3d, resolve_assembly_instances};
use colors::resolve_entity_colors;
use cylinders::{merge_split_unnamed_cylinders, try_upgrade_faceted_cylinder};
use lexer::{StepEntity, StepVal, parse_step_entities};
use std::collections::HashMap;
use tessellate::{GeometryContext, TessFace, TessTri};
use units::{UnitScales, detect_context_units};

mod assembly;
mod colors;
mod cylinders;
mod features;
mod lexer;
mod tessellate;
mod units;

pub use features::{
    FeatureKind, RecognizedFeature, StepFeatureReport, inspect_step_features,
    recognize_step_features,
};

const IMPORT_PALETTE: [[f32; 3]; 8] = [
    [0.86, 0.50, 0.25],
    [0.30, 0.66, 0.72],
    [0.72, 0.76, 0.82],
    [0.78, 0.64, 0.34],
    [0.54, 0.68, 0.44],
    [0.68, 0.48, 0.68],
    [0.44, 0.60, 0.80],
    [0.80, 0.44, 0.44],
];

fn is_unnamed_or_generic_face(raw: Option<&str>) -> bool {
    let Some(s) = raw else {
        return true;
    };
    let t = s.trim();
    if t.is_empty() {
        return true;
    }
    let up = t.to_ascii_uppercase();
    if matches!(
        up.as_str(),
        "NONE"
            | "FACE"
            | "ADVANCED_FACE"
            | "FACE_SURFACE"
            | "SURFACE"
            | "NULL"
            | "UNNAMED"
            | "DEFAULT"
            | "NO_NAME"
    ) {
        return true;
    }
    if t.chars().all(|c| c.is_ascii_digit()) || t.starts_with('#') {
        return true;
    }
    if up.starts_with("OPEN CASCADE") || up.starts_with("SW_") {
        return true;
    }
    let tail = t.rsplit('.').next().unwrap_or(t);
    let tail_up = tail.to_ascii_uppercase();
    if let Some(rest) = tail_up
        .strip_prefix("FACE_")
        .or_else(|| tail_up.strip_prefix("FACE#"))
        .or_else(|| tail_up.strip_prefix("FACE "))
        .or_else(|| tail_up.strip_prefix("FACE"))
        .or_else(|| tail_up.strip_prefix("ID_"))
        .or_else(|| tail_up.strip_prefix("SURF_"))
        && !rest.is_empty()
        && rest.chars().all(|c| c.is_ascii_digit())
    {
        return true;
    }
    false
}

/// Universal ISO-10303-21 STEP AP214/AP242 importer supporting real-world SolidWorks, Fusion,
/// OCCT, McMaster-Carr (inch/meter/cm/mm), KiCad, and `parts` exports with full assembly
/// transforms, RGB styles, all 6 analytic/NURBS surface families, and automatic mechanical
/// feature recognition.
pub fn load_universal_step_bytes(bytes: &[u8], name: &str) -> Result<SceneMesh, String> {
    let raw =
        std::str::from_utf8(bytes).map_err(|_| "STEP file is not valid UTF-8 text".to_string())?;
    let (entities, ordered_ids) = parse_step_entities(raw)?;
    if entities.is_empty() {
        return Err("STEP file DATA section contained zero parseable entities".into());
    }

    // 1. Parse raw points & directions once in f64
    let mut raw_points: HashMap<usize, Vec3d> = HashMap::new();
    let mut raw_dirs: HashMap<usize, Vec3d> = HashMap::new();
    for &id in &ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        match ent.kind() {
            Some("CARTESIAN_POINT") => {
                if let Some(v) = parse_raw_point_vec3d(ent) {
                    raw_points.insert(id, v);
                }
            }
            Some("DIRECTION") => {
                if let Some(v) = parse_raw_point_vec3d(ent) {
                    raw_dirs.insert(id, v.normalize());
                }
            }
            _ => {}
        }
    }

    // 2. Auto-detect units (mm, m, cm, inch, radian/degree) & presentation RGB styles
    let (ctx_scales, default_units) = detect_context_units(&entities, &ordered_ids);
    let entity_colors = resolve_entity_colors(&entities, &ordered_ids);

    // 3. Resolve multi-part assembly graph & rigid 4x4 transforms
    let instances = resolve_assembly_instances(
        &entities,
        &ordered_ids,
        &raw_points,
        &raw_dirs,
        &ctx_scales,
        default_units,
        name,
    );

    // Cache GeometryContext by quantized unit scale key to avoid redundant recomputation
    let mut gctx_cache: HashMap<(i64, i64), GeometryContext<'_>> = HashMap::new();
    let unit_key = |u: UnitScales| -> (i64, i64) {
        (
            (u.length_to_mm * 1_000_000.0).round() as i64,
            (u.angle_to_rad * 1_000_000.0).round() as i64,
        )
    };

    let mut scene = SceneBuilder::new(name);
    let smooth_cos = 28.0_f32.to_radians().cos();
    let mut built_part_count = 0usize;

    if !instances.is_empty() {
        for (inst_idx, inst) in instances.iter().enumerate() {
            let uk = unit_key(inst.units);
            let gctx = gctx_cache.entry(uk).or_insert_with(|| {
                GeometryContext::new(&entities, &raw_points, &raw_dirs, inst.units)
            });

            let default_part_color = entity_colors
                .get(&inst.solid_id)
                .or_else(|| inst.mapped_item_id.and_then(|mid| entity_colors.get(&mid)))
                .or_else(|| inst.rep_id.and_then(|rid| entity_colors.get(&rid)))
                .copied()
                .unwrap_or(IMPORT_PALETTE[inst_idx % IMPORT_PALETTE.len()]);

            let shells = collect_solid_shells(inst.solid_id, &entities);
            let mut local_faces: Vec<TessFace> = Vec::new();
            for (shell_id, flip_shell) in shells {
                let shell_color = entity_colors
                    .get(&shell_id)
                    .copied()
                    .unwrap_or(default_part_color);
                for fid in collect_shell_faces(shell_id, &entities) {
                    if let Some(tf) =
                        gctx.tessellate_face(fid, flip_shell, shell_color, &entity_colors)
                        && !tf.tris.is_empty()
                    {
                        local_faces.push(tf);
                    }
                }
            }

            if local_faces.is_empty() {
                continue;
            }

            // Merge unnamed split-cylinder halves (e.g. SolidWorks 180° + 180° bores)
            local_faces = merge_split_unnamed_cylinders(local_faces);

            // Derive part display color: explicit solid style, else dominant face style if uniform, else palette
            let part_color = if entity_colors.contains_key(&inst.solid_id)
                || inst
                    .mapped_item_id
                    .is_some_and(|mid| entity_colors.contains_key(&mid))
            {
                default_part_color
            } else {
                local_faces
                    .first()
                    .map(|f| f.color)
                    .unwrap_or(default_part_color)
            };

            emit_step_part_to_scene(
                &mut scene,
                &inst.part_name,
                part_color,
                built_part_count,
                local_faces,
                &inst.world_xform,
                smooth_cos,
            );
            built_part_count += 1;
        }
    }

    // Fallback 1: standalone CLOSED_SHELL / OPEN_SHELL / ADVANCED_FACE / FACE_SURFACE without solid wrapper
    if built_part_count == 0 {
        let gctx = gctx_cache
            .entry(unit_key(default_units))
            .or_insert_with(|| {
                GeometryContext::new(&entities, &raw_points, &raw_dirs, default_units)
            });
        let color = IMPORT_PALETTE[0];
        let mut local_faces = Vec::new();
        for &fid in &ordered_ids {
            if let Some(ent) = entities.get(&fid)
                && (ent.has_sub("ADVANCED_FACE") || ent.has_sub("FACE_SURFACE"))
                && let Some(tf) = gctx.tessellate_face(fid, false, color, &entity_colors)
                && !tf.tris.is_empty()
            {
                local_faces.push(tf);
            }
        }
        if !local_faces.is_empty() {
            local_faces = merge_split_unnamed_cylinders(local_faces);
            emit_step_part_to_scene(
                &mut scene,
                name,
                color,
                0,
                local_faces,
                &Transform3d::IDENTITY,
                smooth_cos,
            );
            built_part_count += 1;
        }
    }

    // Fallback 2: standalone POLY_LOOP entities
    if built_part_count == 0 {
        let gctx = gctx_cache
            .entry(unit_key(default_units))
            .or_insert_with(|| {
                GeometryContext::new(&entities, &raw_points, &raw_dirs, default_units)
            });
        let mut tris = Vec::new();
        for &lid in &ordered_ids {
            if let Some(ent) = entities.get(&lid)
                && ent.has_sub("POLY_LOOP")
            {
                let (pts, _) = gctx.resolve_loop(lid, true);
                if pts.len() >= 3 {
                    let n = pts[1].sub(pts[0]).cross(pts[2].sub(pts[0])).normalize();
                    for k in 1..(pts.len() - 1) {
                        tris.push(TessTri {
                            pts: [pts[0], pts[k], pts[k + 1]],
                            norms: [n, n, n],
                        });
                    }
                }
            }
        }
        if !tris.is_empty() {
            let color = IMPORT_PALETTE[0];
            let face = TessFace {
                raw_name: None,
                kind: SurfaceKind::Plane,
                color,
                tris,
                exact_normals: false,
                cyl_inward_hint: None,
                cyl_origin_local: None,
            };
            emit_step_part_to_scene(
                &mut scene,
                name,
                color,
                0,
                vec![face],
                &Transform3d::IDENTITY,
                smooth_cos,
            );
            built_part_count += 1;
        }
    }

    if built_part_count == 0 {
        return Err("STEP file contained no readable faceted, analytic, or NURBS faces".into());
    }

    let mut mesh = scene.finish();

    // Run automatic mechanical feature recognition (preserves meaningful semantic face paths verbatim
    // while automatically classifying & naming unnamed SolidWorks/Fusion/McMaster/KiCad faces!).
    let _report = recognize_step_features(&mut mesh);

    Ok(mesh)
}

fn collect_solid_shells(
    solid_id: usize,
    entities: &HashMap<usize, StepEntity>,
) -> Vec<(usize, bool)> {
    let mut out = Vec::new();
    let Some(ent) = entities.get(&solid_id) else {
        return out;
    };
    let Some(args) = ent.simple_args() else {
        return out;
    };
    match ent.kind() {
        Some("MANIFOLD_SOLID_BREP" | "FACETED_BREP") => {
            if let Some(sid) = args.get(1).and_then(StepVal::as_ref) {
                push_shell_ref(sid, entities, &mut out);
            }
        }
        Some("BREP_WITH_VOIDS") => {
            if let Some(outer_sid) = args.get(1).and_then(StepVal::as_ref) {
                push_shell_ref(outer_sid, entities, &mut out);
            }
            if let Some(voids) = args.get(2) {
                let mut vrefs = Vec::new();
                voids.collect_refs(&mut vrefs);
                for vsid in vrefs {
                    push_shell_ref(vsid, entities, &mut out);
                }
            }
        }
        Some("SHELL_BASED_SURFACE_MODEL") => {
            if let Some(shells) = args.get(1) {
                let mut srefs = Vec::new();
                shells.collect_refs(&mut srefs);
                for sid in srefs {
                    push_shell_ref(sid, entities, &mut out);
                }
            }
        }
        _ => {}
    }
    out
}

fn push_shell_ref(sid: usize, entities: &HashMap<usize, StepEntity>, out: &mut Vec<(usize, bool)>) {
    let Some(ent) = entities.get(&sid) else {
        return;
    };
    if let Some(oargs) = ent
        .sub_args("ORIENTED_CLOSED_SHELL")
        .or_else(|| ent.sub_args("ORIENTED_OPEN_SHELL"))
    {
        if let Some(inner_sid) = oargs.get(2).and_then(StepVal::as_ref) {
            let orient = oargs.get(3).and_then(StepVal::as_bool).unwrap_or(true);
            out.push((inner_sid, !orient));
        }
    } else {
        out.push((sid, false));
    }
}

fn collect_shell_faces(shell_id: usize, entities: &HashMap<usize, StepEntity>) -> Vec<usize> {
    let Some(ent) = entities.get(&shell_id) else {
        return Vec::new();
    };
    let Some(args) = ent
        .sub_args("CLOSED_SHELL")
        .or_else(|| ent.sub_args("OPEN_SHELL"))
    else {
        return Vec::new();
    };
    let mut fids = Vec::new();
    if let Some(flist) = args.get(1) {
        flist.collect_refs(&mut fids);
    }
    fids
}

fn transform_surface_kind(kind: SurfaceKind, xform: &Transform3d) -> SurfaceKind {
    match kind {
        SurfaceKind::Cylinder { radius, axis } => SurfaceKind::Cylinder {
            radius,
            axis: xform
                .transform_dir(Vec3d::from_vec3(axis))
                .to_vec3()
                .normalize(),
        },
        SurfaceKind::Torus {
            major_radius,
            minor_radius,
            axis,
        } => SurfaceKind::Torus {
            major_radius,
            minor_radius,
            axis: xform
                .transform_dir(Vec3d::from_vec3(axis))
                .to_vec3()
                .normalize(),
        },
        other => other,
    }
}

fn emit_step_part_to_scene(
    scene: &mut SceneBuilder,
    part_name: &str,
    part_color: [f32; 3],
    part_idx: usize,
    faces: Vec<TessFace>,
    world_xform: &Transform3d,
    smooth_cos: f32,
) {
    let flip_winding = world_xform.determinant() < 0.0;
    let mut pb = scene.start_part(
        part_name.to_string(),
        part_name.to_string(),
        "STEP B-Rep",
        PartKind::Printed,
        part_color,
        Vec3::new(0.0, 0.0, (part_idx as f32) * 18.0),
        1.27,
    );

    // Group faces that carry identical meaningful semantic names (e.g. faceted export_scene_step)
    struct MergedFace {
        path: String,
        kind: SurfaceKind,
        color: [f32; 3],
        exact_normals: bool,
        tris: Vec<TessTri>,
    }

    let mut merged: Vec<MergedFace> = Vec::with_capacity(faces.len());
    let mut named_map: HashMap<String, usize> = HashMap::new();
    let mut anon_counter = 0usize;

    for mut f in faces {
        // Apply world rigid transform to triangles & surface kind
        let kind = transform_surface_kind(f.kind, world_xform);
        for t in &mut f.tris {
            for k in 0..3 {
                t.pts[k] = world_xform.transform_point(t.pts[k]);
                t.norms[k] = world_xform.transform_dir(t.norms[k]);
            }
            if flip_winding {
                t.pts.swap(1, 2);
                t.norms.swap(1, 2);
            }
        }

        if !is_unnamed_or_generic_face(f.raw_name.as_deref()) {
            let fpath = f.raw_name.unwrap();
            if let Some(&idx) = named_map.get(&fpath) {
                merged[idx].tris.extend(f.tris);
                if merged[idx].kind == SurfaceKind::Plane && kind != SurfaceKind::Plane {
                    merged[idx].kind = kind;
                }
            } else {
                let idx = merged.len();
                named_map.insert(fpath.clone(), idx);
                merged.push(MergedFace {
                    path: fpath,
                    kind,
                    color: f.color,
                    exact_normals: f.exact_normals,
                    tris: f.tris,
                });
            }
        } else {
            anon_counter += 1;
            let fpath = format!("{part_name}.face_{anon_counter}");
            merged.push(MergedFace {
                path: fpath,
                kind,
                color: f.color,
                exact_normals: f.exact_normals,
                tris: f.tris,
            });
        }
    }

    // Upgrade multi-triangle faceted planar groups that form exact cylinders (e.g. bearing_block export_step)
    for mf in &mut merged {
        if mf.kind == SurfaceKind::Plane
            && !mf.exact_normals
            && let Some((rad, ax)) = try_upgrade_faceted_cylinder(&mf.tris)
        {
            mf.kind = SurfaceKind::Cylinder {
                radius: rad,
                axis: ax,
            };
        }
    }

    struct PendingTri {
        face_id: u32,
        exact_normals: bool,
        pts: [Vec3; 3],
        norms: [Vec3; 3],
        geo_n: Vec3,
    }

    // Build vertex normal smoothing index for planar/faceted faces
    let mut all_tris: Vec<PendingTri> = Vec::new();
    let mut vert_tris: HashMap<PosKey, Vec<usize>> = HashMap::new();

    for mf in merged {
        let fid = pb.add_face(mf.path, mf.kind, mf.color, None, DiffTag::Unchanged);
        for t in mf.tris {
            let p0 = t.pts[0].to_vec3();
            let p1 = t.pts[1].to_vec3();
            let p2 = t.pts[2].to_vec3();
            let geo_n = p1.sub(p0).cross(p2.sub(p0));
            if geo_n.len_sq() < 1e-12 {
                continue;
            }
            let geo_n = geo_n.normalize();
            let norms = [
                t.norms[0].to_vec3(),
                t.norms[1].to_vec3(),
                t.norms[2].to_vec3(),
            ];
            let ti = all_tris.len();
            all_tris.push(PendingTri {
                face_id: fid,
                exact_normals: mf.exact_normals,
                pts: [p0, p1, p2],
                norms,
                geo_n,
            });
            if !mf.exact_normals {
                vert_tris.entry(quantize(p0)).or_default().push(ti);
                vert_tris.entry(quantize(p1)).or_default().push(ti);
                vert_tris.entry(quantize(p2)).or_default().push(ti);
            }
        }
    }

    for pt in &all_tris {
        let [p0, p1, p2] = pt.pts;
        let [n0, n1, n2] = pt.norms;
        let geo_n = pt.geo_n;
        if pt.exact_normals {
            pb.push_tri(pt.face_id, p0, p1, p2, n0, n1, n2);
        } else {
            let smooth_n = |p: Vec3| -> Vec3 {
                let mut acc = Vec3::ZERO;
                if let Some(list) = vert_tris.get(&quantize(p)) {
                    for &oti in list {
                        let on = all_tris[oti].geo_n;
                        if geo_n.dot(on) >= smooth_cos {
                            acc = acc.add(on);
                        }
                    }
                }
                if acc.len_sq() > 1e-6 {
                    acc.normalize()
                } else {
                    geo_n
                }
            };
            pb.push_tri(
                pt.face_id,
                p0,
                p1,
                p2,
                smooth_n(p0),
                smooth_n(p1),
                smooth_n(p2),
            );
        }
    }

    pb.finish(scene);
}
