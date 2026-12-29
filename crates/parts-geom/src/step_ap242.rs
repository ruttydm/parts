//! Clean-room ISO-10303-21 STEP AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`)
//! writer and parser supporting:
//! - Exact analytic solids (`MANIFOLD_SOLID_BREP`, `PLANE`, `CYLINDRICAL_SURFACE`,
//!   `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`)
//! - Exact polynomial & rational trimmed NURBS surfaces (`B_SPLINE_SURFACE_WITH_KNOTS`,
//!   complex `BOUNDED_SURFACE + B_SPLINE_SURFACE + B_SPLINE_SURFACE_WITH_KNOTS + RATIONAL_B_SPLINE_SURFACE`)
//!   with `B_SPLINE_CURVE_WITH_KNOTS` outer & inner trimming boundaries
//! - Semantic `ADVANCED_FACE('<face_path>', ...)` names
//! - RGB presentation colors (`COLOUR_RGB` + `STYLED_ITEM` + `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION`)
//! - Semantic PMI annotations (`DIMENSIONAL_SIZE`, `DATUM_FEATURE`, `DATUM`, `DESCRIPTIVE_REPRESENTATION_ITEM`)

use crate::brep::{
    AnalyticSurface, BRepEdge, BRepFace, BRepSolid, BRepVertex, CoEdge, EdgeCurve, FaceLineage,
    FaceLoop, ortho_basis,
};
pub use crate::brep::{PmiKind, StepPmiAnnotation};
use crate::builder::quantize;
use crate::nurbs::{
    NurbsCurve, NurbsSurface, TrimmedNurbsFace, Vec3d, compress_knots, expand_knots,
};
use crate::{DiffTag, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::Path;

/// RGB presentation style assignment targeting a semantic face path or part name in STEP AP242.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepStyleColor {
    pub face_or_part: String,
    pub rgb: [f32; 3],
}

/// Lossless parsed representation of an ISO-10303-21 STEP AP242 document.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StepAp242Document {
    pub schema: String,
    pub solid_count: usize,
    pub open_shell_count: usize,
    pub analytic_face_names: Vec<String>,
    pub nurbs_face_names: Vec<String>,
    pub nurbs_surfaces: Vec<NurbsSurface>,
    pub colors: Vec<StepStyleColor>,
    pub pmi: Vec<StepPmiAnnotation>,
    pub bbox_mm: Option<([f64; 3], [f64; 3])>,
}

/// Convert each part of a tessellated `SceneMesh` into a closed faceted `BRepSolid`
/// carrying semantic face paths, per-part RGB colors, and metadata so any model can be
/// exported via `export_ap242_step` with full AP242 PMI and presentation styles.
pub fn brep_solids_from_scene_mesh(mesh: &SceneMesh) -> Vec<BRepSolid> {
    let face_meta_map: HashMap<u32, &crate::FaceMeta> =
        mesh.faces.iter().map(|f| (f.face_id, f)).collect();

    let mut part_tris: HashMap<u32, Vec<(u32, [Vec3; 3])>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        part_tris.entry(v0.part_id).or_default().push((
            v0.face_id,
            [
                Vec3::from_array(v0.pos),
                Vec3::from_array(v1.pos),
                Vec3::from_array(v2.pos),
            ],
        ));
    }

    let mut solids = Vec::with_capacity(mesh.parts.len());
    for part in &mesh.parts {
        let Some(tris) = part_tris.get(&part.part_id) else {
            continue;
        };
        if tris.is_empty() {
            continue;
        }

        let mut pt_map: HashMap<(i64, i64, i64), u32> = HashMap::new();
        let mut vertices: Vec<BRepVertex> = Vec::new();
        let mut edge_map: HashMap<(u32, u32), u32> = HashMap::new();
        let mut edges: Vec<BRepEdge> = Vec::new();
        let mut faces: Vec<BRepFace> = Vec::with_capacity(tris.len());

        for &(fid, [p0, p1, p2]) in tris {
            let mut vids = [0u32; 3];
            for (slot, p) in [p0, p1, p2].into_iter().enumerate() {
                let key = quantize(p);
                let vid = *pt_map.entry(key).or_insert_with(|| {
                    let id = vertices.len() as u32;
                    vertices.push(BRepVertex { id, pos: p });
                    id
                });
                vids[slot] = vid;
            }
            if vids[0] == vids[1] || vids[1] == vids[2] || vids[2] == vids[0] {
                continue;
            }
            let vp0 = vertices[vids[0] as usize].pos;
            let vp1 = vertices[vids[1] as usize].pos;
            let vp2 = vertices[vids[2] as usize].pos;
            let e1 = vp1.sub(vp0);
            let e2 = vp2.sub(vp0);
            let cross = e1.cross(e2);
            if cross.len_sq() < 1e-12 {
                continue;
            }
            let normal = cross.normalize();
            let u_axis = e1.normalize();

            let mut coedges = Vec::with_capacity(3);
            for (a, b) in [(vids[0], vids[1]), (vids[1], vids[2]), (vids[2], vids[0])] {
                let (key, reversed) = if a < b {
                    ((a, b), false)
                } else {
                    ((b, a), true)
                };
                let edge_id = *edge_map.entry(key).or_insert_with(|| {
                    let id = edges.len() as u32;
                    edges.push(BRepEdge {
                        id,
                        start: key.0,
                        end: key.1,
                        curve: EdgeCurve::Line,
                    });
                    id
                });
                coedges.push(CoEdge { edge_id, reversed });
            }

            let meta = face_meta_map.get(&fid).copied();
            let path = meta
                .map(|m| m.path.clone())
                .unwrap_or_else(|| format!("{}.face_{fid}", part.name));
            let role = path.rsplit('.').next().unwrap_or("face").to_string();
            let face_id = faces.len() as u32;
            faces.push(BRepFace {
                id: face_id,
                path,
                lineage: FaceLineage::new(&part.name, role),
                surface: AnalyticSurface::Plane {
                    origin: vp0,
                    normal,
                    u_axis,
                },
                loops: vec![FaceLoop {
                    coedges,
                    is_outer: true,
                }],
                color: meta.map(|m| m.color).unwrap_or(part.color),
                min_wall_mm: meta.and_then(|m| m.min_wall_mm),
                diff: meta.map(|m| m.diff).unwrap_or(DiffTag::Unchanged),
            });
        }

        if faces.is_empty() {
            continue;
        }
        let density_g_cm3 = if part.volume_mm3 > 1e-3 {
            (part.mass_g / (part.volume_mm3 * 1e-3)).clamp(0.5, 20.0)
        } else {
            1.27
        };
        solids.push(BRepSolid {
            name: part.name.clone(),
            label: part.label.clone(),
            material: part.material.clone(),
            kind: part.kind.clone(),
            color: part.color,
            explode_dir: part.explode_dir,
            density_g_cm3,
            vertices,
            edges,
            faces,
            pmi: Vec::new(),
            metadata: BTreeMap::new(),
        });
    }

    solids
}

/// Export analytic B-rep solids, trimmed NURBS faces, semantic PMI annotations, and RGB styles
/// to a compliant ISO-10303-21 STEP AP242 file.
pub fn export_ap242_step(
    solids: &[BRepSolid],
    nurbs_faces: &[TrimmedNurbsFace],
    pmi: &[StepPmiAnnotation],
    colors: &[StepStyleColor],
    path: &Path,
) -> Result<(), String> {
    let title = path
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("parts_ap242");
    let text = brep_to_ap242_string(solids, nurbs_faces, pmi, colors, title)?;
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create directory: {e}"))?;
    }
    fs::write(path, text.as_bytes())
        .map_err(|e| format!("failed to write STEP AP242 '{}': {e}", path.display()))
}

/// Serialize analytic `BRepSolid`s, `TrimmedNurbsFace`s, `StepPmiAnnotation`s, and
/// `StepStyleColor`s into a compliant ISO-10303-21 STEP AP242 string.
pub fn brep_to_ap242_string(
    solids: &[BRepSolid],
    nurbs_faces: &[TrimmedNurbsFace],
    pmi: &[StepPmiAnnotation],
    colors: &[StepStyleColor],
    title: &str,
) -> Result<String, String> {
    if solids.is_empty() && nurbs_faces.is_empty() {
        return Err(
            "brep_to_ap242_string: cannot export empty solids and empty nurbs_faces".into(),
        );
    }

    let mut w = Ap242Writer::new(title);
    let mut brep_ids = Vec::with_capacity(solids.len());
    let mut face_entity_map: HashMap<String, usize> = HashMap::new();
    let mut part_entity_map: HashMap<String, usize> = HashMap::new();

    // 1. Emit all exact analytic BRepSolids
    for solid in solids {
        let mut vert_pt_ids = Vec::with_capacity(solid.vertices.len());
        let mut cart_pt_ids = Vec::with_capacity(solid.vertices.len());
        for v in &solid.vertices {
            let cp = w.cartesian_point_f64([v.pos.x as f64, v.pos.y as f64, v.pos.z as f64]);
            let vp = w.vertex_point(cp);
            cart_pt_ids.push(cp);
            vert_pt_ids.push(vp);
        }

        let mut edge_curve_ids = Vec::with_capacity(solid.edges.len());
        for e in &solid.edges {
            let v_start = vert_pt_ids[e.start as usize];
            let v_end = vert_pt_ids[e.end as usize];
            let curve_id = match e.curve {
                EdgeCurve::Line => {
                    let p0 = solid.vertices[e.start as usize].pos;
                    let p1 = solid.vertices[e.end as usize].pos;
                    let dir_v = p1.sub(p0).normalize();
                    let dir_id = w.direction(dir_v);
                    let vec_id = w.vector(dir_id, 1.0);
                    w.line(cart_pt_ids[e.start as usize], vec_id)
                }
                EdgeCurve::Circle {
                    center,
                    axis,
                    u_axis,
                    radius,
                    ..
                } => {
                    let ax_id = w.axis2_placement_3d(center, axis, u_axis);
                    w.circle(ax_id, radius as f64)
                }
            };
            edge_curve_ids.push(w.edge_curve(v_start, v_end, curve_id, true));
        }

        let mut af_ids = Vec::with_capacity(solid.faces.len());
        for face in &solid.faces {
            let (surf_id, same_sense) = match face.surface {
                AnalyticSurface::Plane {
                    origin,
                    normal,
                    u_axis,
                } => {
                    let ax = w.axis2_placement_3d(origin, normal, u_axis);
                    (w.plane(ax), true)
                }
                AnalyticSurface::Cylinder {
                    origin,
                    axis,
                    radius,
                    inward,
                } => {
                    let (u, _) = ortho_basis(axis);
                    let ax = w.axis2_placement_3d(origin, axis, u);
                    (w.cylindrical_surface(ax, radius as f64), !inward)
                }
                AnalyticSurface::Cone {
                    origin,
                    axis,
                    r_bottom,
                    r_top,
                    height,
                    inward,
                } => {
                    let ax_n = axis.normalize();
                    let (cone_orig, cone_ax, r_ref, semi_angle) = if r_top >= r_bottom {
                        (
                            origin,
                            ax_n,
                            r_bottom,
                            ((r_top - r_bottom) / height.max(1e-5)).atan().max(1e-5),
                        )
                    } else {
                        (
                            origin.add(ax_n.scale(height)),
                            ax_n.scale(-1.0),
                            r_top,
                            ((r_bottom - r_top) / height.max(1e-5)).atan().max(1e-5),
                        )
                    };
                    let (u, _) = ortho_basis(cone_ax);
                    let ax = w.axis2_placement_3d(cone_orig, cone_ax, u);
                    (
                        w.conical_surface(ax, r_ref as f64, semi_angle as f64),
                        !inward,
                    )
                }
                AnalyticSurface::Sphere { center, radius } => {
                    let ax = w.axis2_placement_3d(center, Vec3::Z, Vec3::X);
                    (w.spherical_surface(ax, radius as f64), true)
                }
                AnalyticSurface::Torus {
                    center,
                    axis,
                    major_r,
                    minor_r,
                } => {
                    let (u, _) = ortho_basis(axis);
                    let ax = w.axis2_placement_3d(center, axis, u);
                    (w.toroidal_surface(ax, major_r as f64, minor_r as f64), true)
                }
            };

            let mut bound_ids = Vec::with_capacity(face.loops.len());
            let mut has_outer = false;
            for lp in &face.loops {
                let mut oe_ids = Vec::with_capacity(lp.coedges.len());
                for ce in &lp.coedges {
                    let ec_id = edge_curve_ids[ce.edge_id as usize];
                    oe_ids.push(w.oriented_edge(ec_id, !ce.reversed));
                }
                let el_id = w.edge_loop(&oe_ids);
                let bnd_id = if lp.is_outer && !has_outer {
                    has_outer = true;
                    w.face_outer_bound(el_id, true)
                } else {
                    w.face_bound(el_id, true)
                };
                bound_ids.push(bnd_id);
            }

            let af_id = w.advanced_face(&face.path, &bound_ids, surf_id, same_sense);
            face_entity_map.entry(face.path.clone()).or_insert(af_id);
            af_ids.push(af_id);
        }

        let shell_id = w.closed_shell(&solid.name, &af_ids);
        let brep_id = w.manifold_solid_brep(&solid.name, shell_id);
        part_entity_map.insert(solid.name.clone(), brep_id);
        brep_ids.push(brep_id);
    }

    // 2. Emit Trimmed NURBS faces (B_SPLINE_SURFACE_WITH_KNOTS / RATIONAL_B_SPLINE_SURFACE
    //    + B_SPLINE_CURVE_WITH_KNOTS trim loops)
    let mut nurbs_af_ids = Vec::with_capacity(nurbs_faces.len());
    for face in nurbs_faces {
        let surf_id = w.nurbs_surface(&face.surface);
        let mut bound_ids = Vec::with_capacity(1 + face.inner_loops.len());

        let outer_el = w.nurbs_trim_loop(&face.surface, &face.outer_loop.points_uv);
        bound_ids.push(w.face_outer_bound(outer_el, true));

        for hole in &face.inner_loops {
            let inner_el = w.nurbs_trim_loop(&face.surface, &hole.points_uv);
            bound_ids.push(w.face_bound(inner_el, true));
        }

        let af_id = w.advanced_face(&face.face_path, &bound_ids, surf_id, !face.is_inward);
        face_entity_map.insert(face.face_path.clone(), af_id);
        nurbs_af_ids.push(af_id);
    }

    // 3. Emit shape representation(s) linking solids and open NURBS surface shells
    let mut primary_rep_id = 0usize;
    if !brep_ids.is_empty() {
        let mut items = Vec::with_capacity(brep_ids.len() + 1);
        items.push(w.origin_axis_id);
        items.extend_from_slice(&brep_ids);
        primary_rep_id = w.advanced_brep_shape_rep(&items);
        w.shape_definition_rep(primary_rep_id);
    }
    if !nurbs_af_ids.is_empty() {
        let open_shell_id = w.open_shell("nurbs_surfaces", &nurbs_af_ids);
        let sbsm_id = w.shell_based_surface_model("nurbs_surfaces", &[open_shell_id]);
        let surf_rep_id = w.manifold_surface_shape_rep(&[w.origin_axis_id, sbsm_id]);
        w.shape_definition_rep(surf_rep_id);
        if primary_rep_id == 0 {
            primary_rep_id = surf_rep_id;
        }
    }

    // 4. Emit RGB presentation styles (COLOUR_RGB + STYLED_ITEM + MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION)
    let mut merged_colors: Vec<StepStyleColor> = Vec::new();
    let mut seen_color_keys: HashSet<String> = HashSet::new();
    for c in colors {
        if seen_color_keys.insert(c.face_or_part.clone()) {
            merged_colors.push(c.clone());
        }
    }
    for face in nurbs_faces {
        if seen_color_keys.insert(face.face_path.clone()) {
            merged_colors.push(StepStyleColor {
                face_or_part: face.face_path.clone(),
                rgb: face.color_rgb,
            });
        }
    }
    for solid in solids {
        if seen_color_keys.insert(solid.name.clone()) {
            merged_colors.push(StepStyleColor {
                face_or_part: solid.name.clone(),
                rgb: solid.color,
            });
        }
    }

    let fallback_item = brep_ids
        .first()
        .copied()
        .or_else(|| nurbs_af_ids.first().copied())
        .unwrap_or(w.origin_axis_id);

    let mut styled_item_ids = Vec::with_capacity(merged_colors.len());
    for sc in &merged_colors {
        let target_id = face_entity_map
            .get(&sc.face_or_part)
            .or_else(|| part_entity_map.get(&sc.face_or_part))
            .copied()
            .unwrap_or(fallback_item);
        let si_id = w.styled_color_item(&sc.face_or_part, sc.rgb, target_id);
        styled_item_ids.push(si_id);
    }
    if !styled_item_ids.is_empty() {
        w.mechanical_design_geometric_presentation_rep(&styled_item_ids);
    }

    // 5. Emit semantic PMI annotations (explicit `pmi` slice + any per-solid `solid.pmi`, deduplicated by id)
    let mut all_pmi: Vec<&StepPmiAnnotation> = Vec::new();
    let mut seen_pmi: HashSet<&str> = HashSet::new();
    for ann in pmi {
        if seen_pmi.insert(ann.id.as_str()) {
            all_pmi.push(ann);
        }
    }
    for solid in solids {
        for ann in &solid.pmi {
            if seen_pmi.insert(ann.id.as_str()) {
                all_pmi.push(ann);
            }
        }
    }

    if !all_pmi.is_empty() {
        let mut pmi_rep_items = Vec::with_capacity(all_pmi.len());
        for ann in &all_pmi {
            let sa_id = w.shape_aspect(&ann.id, &ann.label);
            if let Some(&target_ent) = face_entity_map
                .get(&ann.target_face)
                .or_else(|| part_entity_map.get(&ann.target_face))
            {
                w.geometric_item_specific_usage(
                    &ann.id,
                    &ann.target_face,
                    sa_id,
                    primary_rep_id,
                    target_ent,
                );
            }
            match ann.kind {
                PmiKind::Datum => {
                    let dref = ann.datum_ref.as_deref().unwrap_or("A");
                    w.datum_feature(&ann.id, &ann.label);
                    w.datum(&ann.id, &ann.target_face, dref);
                }
                PmiKind::DimensionalSize | PmiKind::Iso286Fit => {
                    w.dimensional_size(sa_id, &ann.label);
                }
                _ => {}
            }
            let dri_id = w.pmi_descriptive_item(ann);
            pmi_rep_items.push(dri_id);
        }
        w.pmi_property_bundle(&pmi_rep_items);
    }

    Ok(w.finish())
}

// ============================================================================
// STEP AP242 Writer
// ============================================================================

struct Ap242Writer {
    title: String,
    out: String,
    next_id: usize,
    origin_axis_id: usize,
}

impl Ap242Writer {
    fn new(title: &str) -> Self {
        let safe_title = step_escape(title);
        let mut out = String::with_capacity(32768);
        let _ = writeln!(out, "ISO-10303-21;");
        let _ = writeln!(out, "HEADER;");
        let _ = writeln!(
            out,
            "FILE_DESCRIPTION(('parts analytic + NURBS + PMI STEP AP242'),'2;1');"
        );
        let _ = writeln!(
            out,
            "FILE_NAME('{safe_title}.step','2026-12-28T00:00:00',('parts'),('Ginger Media'),'parts-geom 1.0','parts','');"
        );
        let _ = writeln!(
            out,
            "FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF {{ 1 0 10303 442 1 1 4 }}'));"
        );
        let _ = writeln!(out, "ENDSEC;");
        let _ = writeln!(out, "DATA;");
        let _ = writeln!(
            out,
            "#1 = APPLICATION_CONTEXT('managed model based 3d engineering');"
        );
        let _ = writeln!(
            out,
            "#2 = APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#1);"
        );
        let _ = writeln!(out, "#3 = PRODUCT_CONTEXT('',#1,'mechanical');");
        let _ = writeln!(out, "#4 = PRODUCT('{safe_title}','{safe_title}','',(#3));");
        let _ = writeln!(out, "#5 = PRODUCT_DEFINITION_FORMATION('','',#4);");
        let _ = writeln!(
            out,
            "#6 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');"
        );
        let _ = writeln!(out, "#7 = PRODUCT_DEFINITION('design','',#5,#6);");
        let _ = writeln!(out, "#8 = PRODUCT_DEFINITION_SHAPE('','',#7);");
        let _ = writeln!(
            out,
            "#9 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );"
        );
        let _ = writeln!(
            out,
            "#10 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );"
        );
        let _ = writeln!(
            out,
            "#11 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );"
        );
        let _ = writeln!(
            out,
            "#12 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#9,'distance_accuracy_value','confusion accuracy');"
        );
        let _ = writeln!(
            out,
            "#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11)) REPRESENTATION_CONTEXT('Context3D','3D Context with UNIT and UNCERTAINTY') );"
        );
        let _ = writeln!(out, "#14 = CARTESIAN_POINT('',(0.,0.,0.));");
        let _ = writeln!(out, "#15 = DIRECTION('',(0.,0.,1.));");
        let _ = writeln!(out, "#16 = DIRECTION('',(1.,0.,0.));");
        let _ = writeln!(out, "#17 = AXIS2_PLACEMENT_3D('',#14,#15,#16);");

        Self {
            title: safe_title,
            out,
            next_id: 20,
            origin_axis_id: 17,
        }
    }

    fn alloc(&mut self) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn cartesian_point_f64(&mut self, p: [f64; 3]) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = CARTESIAN_POINT('',({},{},{}));",
            fmt_f64(p[0]),
            fmt_f64(p[1]),
            fmt_f64(p[2])
        );
        id
    }

    fn direction(&mut self, d: Vec3) -> usize {
        let n = d.normalize();
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = DIRECTION('',({},{},{}));",
            fmt_f64(n.x as f64),
            fmt_f64(n.y as f64),
            fmt_f64(n.z as f64)
        );
        id
    }

    fn vector(&mut self, dir_id: usize, mag: f64) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = VECTOR('',#{dir_id},{});", fmt_f64(mag));
        id
    }

    fn vertex_point(&mut self, cp_id: usize) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = VERTEX_POINT('',#{cp_id});");
        id
    }

    fn axis2_placement_3d(&mut self, origin: Vec3, z_axis: Vec3, x_axis: Vec3) -> usize {
        let cp = self.cartesian_point_f64([origin.x as f64, origin.y as f64, origin.z as f64]);
        let z = z_axis.normalize();
        let x_orth = x_axis.sub(z.scale(x_axis.dot(z)));
        let x = if x_orth.len_sq() > 1e-6 {
            x_orth.normalize()
        } else {
            ortho_basis(z).0
        };
        let dz = self.direction(z);
        let dx = self.direction(x);
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = AXIS2_PLACEMENT_3D('',#{cp},#{dz},#{dx});"
        );
        id
    }

    fn line(&mut self, cp_id: usize, vec_id: usize) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = LINE('',#{cp_id},#{vec_id});");
        id
    }

    fn circle(&mut self, ax_id: usize, radius: f64) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = CIRCLE('',#{ax_id},{});", fmt_f64(radius));
        id
    }

    fn b_spline_curve_with_knots(
        &mut self,
        curve: &NurbsCurve,
        start_cp: usize,
        end_cp: usize,
    ) -> usize {
        let m = curve.control_points.len();
        let mut cp_ids = Vec::with_capacity(m);
        for (i, &pt) in curve.control_points.iter().enumerate() {
            if i == 0 {
                cp_ids.push(start_cp);
            } else if i + 1 == m {
                cp_ids.push(end_cp);
            } else {
                cp_ids.push(self.cartesian_point_f64(pt));
            }
        }
        let (mults, uniq) = compress_knots(&curve.knots);
        let cp_str: Vec<String> = cp_ids.iter().map(|i| format!("#{i}")).collect();
        let mult_str: Vec<String> = mults.iter().map(|m| m.to_string()).collect();
        let knot_str: Vec<String> = uniq.iter().map(|&k| fmt_f64(k)).collect();
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = B_SPLINE_CURVE_WITH_KNOTS('',{},({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.);",
            curve.degree,
            cp_str.join(","),
            mult_str.join(","),
            knot_str.join(",")
        );
        id
    }

    fn nurbs_surface(&mut self, s: &NurbsSurface) -> usize {
        let mut grid_ids = Vec::with_capacity(s.nu);
        for i in 0..s.nu {
            let mut row = Vec::with_capacity(s.nv);
            for j in 0..s.nv {
                row.push(self.cartesian_point_f64(s.cp(i, j)));
            }
            grid_ids.push(row);
        }
        let rows_str: Vec<String> = grid_ids
            .iter()
            .map(|row| {
                let refs: Vec<String> = row.iter().map(|id| format!("#{id}")).collect();
                format!("({})", refs.join(","))
            })
            .collect();
        let cp_grid = format!("({})", rows_str.join(","));

        let (u_mults, u_knots) = compress_knots(&s.knots_u);
        let (v_mults, v_knots) = compress_knots(&s.knots_v);
        let um_s: Vec<String> = u_mults.iter().map(|m| m.to_string()).collect();
        let vm_s: Vec<String> = v_mults.iter().map(|m| m.to_string()).collect();
        let uk_s: Vec<String> = u_knots.iter().map(|&k| fmt_f64(k)).collect();
        let vk_s: Vec<String> = v_knots.iter().map(|&k| fmt_f64(k)).collect();

        let id = self.alloc();
        if !s.is_rational() {
            let _ = writeln!(
                self.out,
                "#{id} = B_SPLINE_SURFACE_WITH_KNOTS('',{},{},{cp_grid},.UNSPECIFIED.,.F.,.F.,.F.,({}),({}),({}),({}),.UNSPECIFIED.);",
                s.degree_u,
                s.degree_v,
                um_s.join(","),
                vm_s.join(","),
                uk_s.join(","),
                vk_s.join(",")
            );
        } else {
            let w_rows: Vec<String> = (0..s.nu)
                .map(|i| {
                    let vals: Vec<String> = (0..s.nv).map(|j| fmt_f64(s.weight(i, j))).collect();
                    format!("({})", vals.join(","))
                })
                .collect();
            let w_grid = format!("({})", w_rows.join(","));
            let _ = writeln!(
                self.out,
                "#{id} = ( BOUNDED_SURFACE() B_SPLINE_SURFACE({},{},{cp_grid},.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS(({}),({}),({}),({}),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE({w_grid}) REPRESENTATION_ITEM('') SURFACE() );",
                s.degree_u,
                s.degree_v,
                um_s.join(","),
                vm_s.join(","),
                uk_s.join(","),
                vk_s.join(",")
            );
        }
        id
    }

    fn nurbs_trim_loop(&mut self, surf: &NurbsSurface, uv_pts: &[[f64; 2]]) -> usize {
        // Sample loop in 3D with at least 8 points so curved NURBS boundaries are accurate
        let n = uv_pts.len();
        let mut pts_3d: Vec<[f64; 3]> = Vec::new();
        let subs = if n <= 6 { 4usize } else { 1usize };
        for i in 0..n {
            let a = uv_pts[i];
            let b = uv_pts[(i + 1) % n];
            for s in 0..subs {
                let t = s as f64 / subs as f64;
                let u = a[0] + (b[0] - a[0]) * t;
                let v = a[1] + (b[1] - a[1]) * t;
                pts_3d.push(surf.eval(u, v));
            }
        }
        if pts_3d.len() < 4 {
            // Fallback safe loop from domain corners
            let (u0, u1) = surf.domain_u();
            let (v0, v1) = surf.domain_v();
            pts_3d = vec![
                surf.eval(u0, v0),
                surf.eval(u1, v0),
                surf.eval(u1, v1),
                surf.eval(u0, v1),
            ];
        }

        // Split closed loop into 2 exact B_SPLINE_CURVE_WITH_KNOTS halves joining v0 <-> v1
        let mid = pts_3d.len() / 2;
        let mut seg1: Vec<[f64; 3]> = pts_3d[..=mid].to_vec();
        let mut seg2: Vec<[f64; 3]> = pts_3d[mid..].to_vec();
        seg2.push(pts_3d[0]);

        // Deduplicate tiny adjacent points
        let clean = |v: &mut Vec<[f64; 3]>| {
            let mut out = Vec::with_capacity(v.len());
            for &p in v.iter() {
                if out
                    .last()
                    .is_none_or(|&prev| Vec3d::from_array(prev).dist(Vec3d::from_array(p)) > 1e-6)
                {
                    out.push(p);
                }
            }
            if out.len() < 2 {
                out = vec![v[0], *v.last().unwrap()];
            }
            *v = out;
        };
        clean(&mut seg1);
        clean(&mut seg2);

        let cp0 = self.cartesian_point_f64(seg1[0]);
        let cp1 = self.cartesian_point_f64(*seg1.last().unwrap());
        let vp0 = self.vertex_point(cp0);
        let vp1 = self.vertex_point(cp1);

        // Degree-1 clamped B_SPLINE_CURVE_WITH_KNOTS guarantees every control point lies
        // strictly on the NURBS surface with zero cubic overshoot across UV corners or poles.
        let c1 = NurbsCurve::interpolate_points(&seg1, 1)
            .unwrap_or_else(|_| NurbsCurve::line(seg1[0], *seg1.last().unwrap()));
        let c2 = NurbsCurve::interpolate_points(&seg2, 1)
            .unwrap_or_else(|_| NurbsCurve::line(seg2[0], *seg2.last().unwrap()));

        let bc1 = self.b_spline_curve_with_knots(&c1, cp0, cp1);
        let bc2 = self.b_spline_curve_with_knots(&c2, cp1, cp0);
        let ec1 = self.edge_curve(vp0, vp1, bc1, true);
        let ec2 = self.edge_curve(vp1, vp0, bc2, true);
        let oe1 = self.oriented_edge(ec1, true);
        let oe2 = self.oriented_edge(ec2, true);
        self.edge_loop(&[oe1, oe2])
    }

    fn edge_curve(
        &mut self,
        v_start: usize,
        v_end: usize,
        curve_id: usize,
        same_sense: bool,
    ) -> usize {
        let id = self.alloc();
        let s = if same_sense { ".T." } else { ".F." };
        let _ = writeln!(
            self.out,
            "#{id} = EDGE_CURVE('',#{v_start},#{v_end},#{curve_id},{s});"
        );
        id
    }

    fn oriented_edge(&mut self, ec_id: usize, orientation: bool) -> usize {
        let id = self.alloc();
        let s = if orientation { ".T." } else { ".F." };
        let _ = writeln!(self.out, "#{id} = ORIENTED_EDGE('',*,*,#{ec_id},{s});");
        id
    }

    fn edge_loop(&mut self, oe_ids: &[usize]) -> usize {
        let id = self.alloc();
        let list: Vec<String> = oe_ids.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(self.out, "#{id} = EDGE_LOOP('',({}));", list.join(","));
        id
    }

    fn face_outer_bound(&mut self, loop_id: usize, orientation: bool) -> usize {
        let id = self.alloc();
        let s = if orientation { ".T." } else { ".F." };
        let _ = writeln!(self.out, "#{id} = FACE_OUTER_BOUND('',#{loop_id},{s});");
        id
    }

    fn face_bound(&mut self, loop_id: usize, orientation: bool) -> usize {
        let id = self.alloc();
        let s = if orientation { ".T." } else { ".F." };
        let _ = writeln!(self.out, "#{id} = FACE_BOUND('',#{loop_id},{s});");
        id
    }

    fn plane(&mut self, ax_id: usize) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = PLANE('',#{ax_id});");
        id
    }

    fn cylindrical_surface(&mut self, ax_id: usize, radius: f64) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = CYLINDRICAL_SURFACE('',#{ax_id},{});",
            fmt_f64(radius)
        );
        id
    }

    fn conical_surface(&mut self, ax_id: usize, radius: f64, semi_angle_rad: f64) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = CONICAL_SURFACE('',#{ax_id},{},{});",
            fmt_f64(radius),
            fmt_f64(semi_angle_rad)
        );
        id
    }

    fn spherical_surface(&mut self, ax_id: usize, radius: f64) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = SPHERICAL_SURFACE('',#{ax_id},{});",
            fmt_f64(radius)
        );
        id
    }

    fn toroidal_surface(&mut self, ax_id: usize, major_r: f64, minor_r: f64) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = TOROIDAL_SURFACE('',#{ax_id},{},{});",
            fmt_f64(major_r),
            fmt_f64(minor_r)
        );
        id
    }

    fn advanced_face(
        &mut self,
        name: &str,
        bound_ids: &[usize],
        surf_id: usize,
        same_sense: bool,
    ) -> usize {
        let id = self.alloc();
        let safe_name = step_escape(name);
        let list: Vec<String> = bound_ids.iter().map(|i| format!("#{i}")).collect();
        let s = if same_sense { ".T." } else { ".F." };
        let _ = writeln!(
            self.out,
            "#{id} = ADVANCED_FACE('{safe_name}',({}),#{surf_id},{s});",
            list.join(",")
        );
        id
    }

    fn closed_shell(&mut self, name: &str, af_ids: &[usize]) -> usize {
        let id = self.alloc();
        let safe_name = step_escape(name);
        let list: Vec<String> = af_ids.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{id} = CLOSED_SHELL('{safe_name}',({}));",
            list.join(",")
        );
        id
    }

    fn open_shell(&mut self, name: &str, af_ids: &[usize]) -> usize {
        let id = self.alloc();
        let safe_name = step_escape(name);
        let list: Vec<String> = af_ids.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{id} = OPEN_SHELL('{safe_name}',({}));",
            list.join(",")
        );
        id
    }

    fn shell_based_surface_model(&mut self, name: &str, shell_ids: &[usize]) -> usize {
        let id = self.alloc();
        let safe_name = step_escape(name);
        let list: Vec<String> = shell_ids.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{id} = SHELL_BASED_SURFACE_MODEL('{safe_name}',({}));",
            list.join(",")
        );
        id
    }

    fn manifold_solid_brep(&mut self, name: &str, shell_id: usize) -> usize {
        let id = self.alloc();
        let safe_name = step_escape(name);
        let _ = writeln!(
            self.out,
            "#{id} = MANIFOLD_SOLID_BREP('{safe_name}',#{shell_id});"
        );
        id
    }

    fn advanced_brep_shape_rep(&mut self, items: &[usize]) -> usize {
        let id = self.alloc();
        let list: Vec<String> = items.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{id} = ADVANCED_BREP_SHAPE_REPRESENTATION('{}',({}),#13);",
            self.title,
            list.join(",")
        );
        id
    }

    fn manifold_surface_shape_rep(&mut self, items: &[usize]) -> usize {
        let id = self.alloc();
        let list: Vec<String> = items.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{id} = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('{}_nurbs',({}),#13);",
            self.title,
            list.join(",")
        );
        id
    }

    fn shape_definition_rep(&mut self, rep_id: usize) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = SHAPE_DEFINITION_REPRESENTATION(#8,#{rep_id});"
        );
        id
    }

    fn styled_color_item(&mut self, name: &str, rgb: [f32; 3], target_id: usize) -> usize {
        let safe_name = step_escape(name);
        let c_id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{c_id} = COLOUR_RGB('{safe_name}',{},{},{});",
            fmt_f64(rgb[0].clamp(0.0, 1.0) as f64),
            fmt_f64(rgb[1].clamp(0.0, 1.0) as f64),
            fmt_f64(rgb[2].clamp(0.0, 1.0) as f64)
        );
        let fasc = self.alloc();
        let _ = writeln!(self.out, "#{fasc} = FILL_AREA_STYLE_COLOUR('',#{c_id});");
        let fas = self.alloc();
        let _ = writeln!(self.out, "#{fas} = FILL_AREA_STYLE('',(#{fasc}));");
        let ssfa = self.alloc();
        let _ = writeln!(self.out, "#{ssfa} = SURFACE_STYLE_FILL_AREA(#{fas});");
        let sss = self.alloc();
        let _ = writeln!(self.out, "#{sss} = SURFACE_SIDE_STYLE('',(#{ssfa}));");
        let ssu = self.alloc();
        let _ = writeln!(self.out, "#{ssu} = SURFACE_STYLE_USAGE(.BOTH.,#{sss});");
        let psa = self.alloc();
        let _ = writeln!(
            self.out,
            "#{psa} = PRESENTATION_STYLE_ASSIGNMENT((#{ssu}));"
        );
        let si = self.alloc();
        let _ = writeln!(
            self.out,
            "#{si} = STYLED_ITEM('{safe_name}',(#{psa}),#{target_id});"
        );
        si
    }

    fn mechanical_design_geometric_presentation_rep(&mut self, styled_ids: &[usize]) -> usize {
        let id = self.alloc();
        let list: Vec<String> = styled_ids.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{id} = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({}),#13);",
            list.join(",")
        );
        id
    }

    fn shape_aspect(&mut self, name: &str, desc: &str) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = SHAPE_ASPECT('{}','{}',#8,.T.);",
            step_escape(name),
            step_escape(desc)
        );
        id
    }

    fn geometric_item_specific_usage(
        &mut self,
        name: &str,
        desc: &str,
        sa_id: usize,
        rep_id: usize,
        item_id: usize,
    ) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = GEOMETRIC_ITEM_SPECIFIC_USAGE('{}','{}',#{sa_id},#{rep_id},#{item_id});",
            step_escape(name),
            step_escape(desc)
        );
        id
    }

    fn dimensional_size(&mut self, sa_id: usize, label: &str) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = DIMENSIONAL_SIZE(#{sa_id},'{}');",
            step_escape(label)
        );
        id
    }

    fn datum_feature(&mut self, name: &str, label: &str) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = DATUM_FEATURE('{}','{}',#8,.T.);",
            step_escape(name),
            step_escape(label)
        );
        id
    }

    fn datum(&mut self, name: &str, target_face: &str, ident: &str) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = DATUM('{}','{}',#8,.F.,'{}');",
            step_escape(name),
            step_escape(target_face),
            step_escape(ident)
        );
        id
    }

    fn pmi_descriptive_item(&mut self, ann: &StepPmiAnnotation) -> usize {
        let id = self.alloc();
        let opt_f = |v: Option<f64>| v.map(fmt_f64).unwrap_or_default();
        let payload = format!(
            "id={}|face={}|label={}|nom={}|lo={}|hi={}|datum={}",
            pmi_encode(&ann.id),
            pmi_encode(&ann.target_face),
            pmi_encode(&ann.label),
            opt_f(ann.nominal_mm),
            opt_f(ann.lower_tol_mm),
            opt_f(ann.upper_tol_mm),
            ann.datum_ref.as_deref().map(pmi_encode).unwrap_or_default()
        );
        let _ = writeln!(
            self.out,
            "#{id} = DESCRIPTIVE_REPRESENTATION_ITEM('PARTS_PMI:{}','{}');",
            ann.kind.as_tag(),
            step_escape(&payload)
        );
        id
    }

    fn pmi_property_bundle(&mut self, dri_ids: &[usize]) {
        let prop_id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{prop_id} = PROPERTY_DEFINITION('PMI','Semantic PMI Annotations',#8);"
        );
        let rep_id = self.alloc();
        let list: Vec<String> = dri_ids.iter().map(|i| format!("#{i}")).collect();
        let _ = writeln!(
            self.out,
            "#{rep_id} = REPRESENTATION('PMI',({}),#13);",
            list.join(",")
        );
        let pdr_id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{pdr_id} = PROPERTY_DEFINITION_REPRESENTATION(#{prop_id},#{rep_id});"
        );
    }

    fn finish(mut self) -> String {
        let _ = writeln!(self.out, "ENDSEC;");
        let _ = writeln!(self.out, "END-ISO-10303-21;");
        self.out
    }
}

// ============================================================================
// Clean-Room ISO-10303-21 STEP AP242 Parser
// ============================================================================

#[derive(Debug, Clone)]
enum RawEntity {
    Simple { kind: String, args: String },
    Complex { body: String },
}

/// Parse an ISO-10303-21 STEP AP242 text document cleanly, recovering schema, solid count,
/// semantic analytic & NURBS face names, exact `NurbsSurface` definitions (control points, knots,
/// weights), RGB `StepStyleColor` assignments, semantic `StepPmiAnnotation`s, and 3D bounding box.
pub fn import_ap242_step(step_text: &str) -> Result<StepAp242Document, String> {
    let cleaned = strip_step_comments(step_text);
    if !cleaned.contains("ISO-10303-21;") || !cleaned.contains("END-ISO-10303-21;") {
        return Err("import_ap242_step: missing ISO-10303-21 framing".into());
    }

    let header_idx = cleaned
        .find("HEADER;")
        .ok_or("import_ap242_step: missing HEADER; section")?;
    let data_idx = cleaned
        .find("DATA;")
        .ok_or("import_ap242_step: missing DATA; section")?;
    let header_sec = &cleaned[header_idx + 7..data_idx];
    let schema = parse_file_schema(header_sec).unwrap_or_default();

    let data_tail = &cleaned[data_idx + 5..];
    let data_end = data_tail
        .find("ENDSEC;")
        .ok_or("import_ap242_step: missing ENDSEC; closing DATA")?;
    let data_sec = &data_tail[..data_end];

    let mut entities: HashMap<usize, RawEntity> = HashMap::new();
    let mut ordered_ids: Vec<usize> = Vec::new();
    for stmt in split_step_statements(data_sec) {
        let Some((eid, rhs)) = parse_entity_assignment(&stmt) else {
            continue;
        };
        if rhs.starts_with('(') {
            entities.insert(
                eid,
                RawEntity::Complex {
                    body: rhs.to_string(),
                },
            );
        } else if let Some((kind, args)) = split_entity_call(rhs) {
            entities.insert(
                eid,
                RawEntity::Simple {
                    kind: kind.to_ascii_uppercase(),
                    args: args.to_string(),
                },
            );
        }
        ordered_ids.push(eid);
    }

    // 1. Parse CARTESIAN_POINTs and DIRECTIONs
    let mut points: HashMap<usize, [f64; 3]> = HashMap::new();
    let mut dirs: HashMap<usize, Vec3d> = HashMap::new();
    for (&eid, ent) in &entities {
        if let RawEntity::Simple { kind, args } = ent {
            if kind == "CARTESIAN_POINT" {
                if let Some(p) = parse_trailing_vec3(args) {
                    points.insert(eid, p);
                }
            } else if kind == "DIRECTION"
                && let Some(d) = parse_trailing_vec3(args)
            {
                dirs.insert(eid, Vec3d::from_array(d).normalize());
            }
        }
    }

    // Parse AXIS2_PLACEMENT_3D for analytic circle/sphere/torus bbox inclusion
    let mut axes: HashMap<usize, (Vec3d, Vec3d, Vec3d)> = HashMap::new();
    for (&eid, ent) in &entities {
        if let RawEntity::Simple { kind, args } = ent
            && kind == "AXIS2_PLACEMENT_3D"
        {
            let refs = extract_refs(args);
            if let Some(&p_id) = refs.first()
                && let Some(&orig) = points.get(&p_id)
            {
                let z = refs
                    .get(1)
                    .and_then(|id| dirs.get(id).copied())
                    .unwrap_or(Vec3d::Z);
                let rx = refs
                    .get(2)
                    .and_then(|id| dirs.get(id).copied())
                    .unwrap_or_else(|| crate::nurbs::ortho_basis_d(z).0);
                let y = z.cross(rx).normalize();
                let x = y.cross(z).normalize();
                axes.insert(eid, (Vec3d::from_array(orig), z, x));
            }
        }
    }

    // 2. Count solids & open shells, parse ADVANCED_FACEs + NURBS surfaces + bbox
    let mut solid_count = 0usize;
    let mut open_shell_count = 0usize;
    let mut analytic_face_names = Vec::new();
    let mut nurbs_face_names = Vec::new();
    let mut nurbs_surfaces = Vec::new();
    let mut parsed_nurbs_ids: HashSet<usize> = HashSet::new();

    let mut bb_min = [f64::INFINITY; 3];
    let mut bb_max = [f64::NEG_INFINITY; 3];
    let mut include_pt = |p: [f64; 3]| {
        for k in 0..3 {
            bb_min[k] = bb_min[k].min(p[k]);
            bb_max[k] = bb_max[k].max(p[k]);
        }
    };

    // Include all vertex points and analytic circle/sphere/torus extrema in bbox
    for ent in entities.values() {
        if let RawEntity::Simple { kind, args } = ent {
            match kind.as_str() {
                "MANIFOLD_SOLID_BREP" => solid_count += 1,
                "OPEN_SHELL" => open_shell_count += 1,
                "VERTEX_POINT" => {
                    if let Some(&pid) = extract_refs(args).first()
                        && let Some(&p) = points.get(&pid)
                    {
                        include_pt(p);
                    }
                }
                "CIRCLE" => {
                    let refs = extract_refs(args);
                    let floats = parse_trailing_floats(args, 1);
                    if let (Some(&aid), Some(&r)) = (refs.first(), floats.first())
                        && let Some(&(c, z, x)) = axes.get(&aid)
                    {
                        let y = z.cross(x).normalize();
                        let ex = r * x.x.hypot(y.x);
                        let ey = r * x.y.hypot(y.y);
                        let ez = r * x.z.hypot(y.z);
                        include_pt([c.x - ex, c.y - ey, c.z - ez]);
                        include_pt([c.x + ex, c.y + ey, c.z + ez]);
                    }
                }
                "SPHERICAL_SURFACE" => {
                    let refs = extract_refs(args);
                    let floats = parse_trailing_floats(args, 1);
                    if let (Some(&aid), Some(&r)) = (refs.first(), floats.first())
                        && let Some(&(c, _, _)) = axes.get(&aid)
                    {
                        include_pt([c.x - r, c.y - r, c.z - r]);
                        include_pt([c.x + r, c.y + r, c.z + r]);
                    }
                }
                "TOROIDAL_SURFACE" => {
                    let refs = extract_refs(args);
                    let floats = parse_trailing_floats(args, 2);
                    if let (Some(&aid), Some(&r_maj), Some(&r_min)) =
                        (refs.first(), floats.first(), floats.get(1))
                        && let Some(&(c, z, x)) = axes.get(&aid)
                    {
                        let y = z.cross(x).normalize();
                        let rmax = r_maj + r_min;
                        let ex = rmax * x.x.hypot(y.x) + r_min * z.x.abs();
                        let ey = rmax * x.y.hypot(y.y) + r_min * z.y.abs();
                        let ez = rmax * x.z.hypot(y.z) + r_min * z.z.abs();
                        include_pt([c.x - ex, c.y - ey, c.z - ez]);
                        include_pt([c.x + ex, c.y + ey, c.z + ez]);
                    }
                }
                _ => {}
            }
        }
    }

    for &eid in &ordered_ids {
        let Some(RawEntity::Simple { kind, args }) = entities.get(&eid) else {
            continue;
        };
        if kind != "ADVANCED_FACE" {
            continue;
        }
        let name = parse_first_step_string(args).unwrap_or_default();
        let refs = extract_refs(args);
        let Some(&surf_id) = refs.last() else {
            continue;
        };
        if let Some(surf_ent) = entities.get(&surf_id) {
            if let Some(ns) = try_parse_nurbs_surface(surf_ent, &points) {
                for &cp in &ns.control_points {
                    include_pt(cp);
                }
                if !name.is_empty() {
                    nurbs_face_names.push(name);
                }
                if parsed_nurbs_ids.insert(surf_id) {
                    nurbs_surfaces.push(ns);
                }
            } else if !name.is_empty() {
                analytic_face_names.push(name);
            }
        }
    }

    // Also pick up any standalone NURBS surfaces not bound to an ADVANCED_FACE
    for &eid in &ordered_ids {
        if parsed_nurbs_ids.contains(&eid) {
            continue;
        }
        if let Some(ent) = entities.get(&eid)
            && let Some(ns) = try_parse_nurbs_surface(ent, &points)
        {
            for &cp in &ns.control_points {
                include_pt(cp);
            }
            parsed_nurbs_ids.insert(eid);
            nurbs_surfaces.push(ns);
        }
    }

    // 3. Parse COLOUR_RGB via STYLED_ITEM chains
    let mut colour_map: HashMap<usize, (String, [f32; 3])> = HashMap::new();
    for (&eid, ent) in &entities {
        if let RawEntity::Simple { kind, args } = ent
            && kind == "COLOUR_RGB"
        {
            let cname = parse_first_step_string(args).unwrap_or_default();
            let vals = parse_trailing_floats(args, 3);
            if vals.len() == 3 {
                colour_map.insert(
                    eid,
                    (cname, [vals[0] as f32, vals[1] as f32, vals[2] as f32]),
                );
            }
        }
    }

    let mut colors: Vec<StepStyleColor> = Vec::new();
    let mut seen_styled: HashSet<String> = HashSet::new();
    for &eid in &ordered_ids {
        let Some(RawEntity::Simple { kind, args }) = entities.get(&eid) else {
            continue;
        };
        if kind != "STYLED_ITEM" {
            continue;
        }
        let style_name = parse_first_step_string(args).unwrap_or_default();
        let refs = extract_refs(args);
        if let Some(rgb) = resolve_styled_rgb(&refs, &entities, &colour_map) {
            let target_name = if !style_name.is_empty() {
                style_name
            } else if let Some(&tgt_id) = refs.last() {
                entity_name(entities.get(&tgt_id)).unwrap_or_else(|| format!("#{tgt_id}"))
            } else {
                format!("#{eid}")
            };
            if seen_styled.insert(target_name.clone()) {
                colors.push(StepStyleColor {
                    face_or_part: target_name,
                    rgb,
                });
            }
        }
    }

    // 4. Parse PMI annotations (structured DESCRIPTIVE_REPRESENTATION_ITEM + fallback DIMENSIONAL_SIZE / DATUM_FEATURE)
    let mut pmi: Vec<StepPmiAnnotation> = Vec::new();
    let mut seen_pmi_ids: HashSet<String> = HashSet::new();
    for &eid in &ordered_ids {
        let Some(RawEntity::Simple { kind, args }) = entities.get(&eid) else {
            continue;
        };
        if kind == "DESCRIPTIVE_REPRESENTATION_ITEM" {
            let strs = parse_all_step_strings(args);
            if strs.len() >= 2
                && let Some(tag) = strs[0].strip_prefix("PARTS_PMI:")
                && let Some(pmi_kind) = PmiKind::from_tag(tag)
                && let Some(ann) = decode_pmi_payload(pmi_kind, &strs[1])
                && seen_pmi_ids.insert(ann.id.clone())
            {
                pmi.push(ann);
            }
        }
    }

    // Fallback for external AP242 files that use bare DIMENSIONAL_SIZE / DATUM_FEATURE without PARTS_PMI tags
    if pmi.is_empty() {
        for &eid in &ordered_ids {
            let Some(RawEntity::Simple { kind, args }) = entities.get(&eid) else {
                continue;
            };
            if kind == "DIMENSIONAL_SIZE" {
                let strs = parse_all_step_strings(args);
                let label = strs.first().cloned().unwrap_or_default();
                let refs = extract_refs(args);
                let target = refs
                    .first()
                    .and_then(|id| entity_name(entities.get(id)))
                    .unwrap_or_default();
                pmi.push(StepPmiAnnotation {
                    id: format!("DIM-{eid}"),
                    kind: PmiKind::DimensionalSize,
                    target_face: target,
                    label,
                    nominal_mm: None,
                    lower_tol_mm: None,
                    upper_tol_mm: None,
                    datum_ref: None,
                });
            } else if kind == "DATUM_FEATURE" {
                let strs = parse_all_step_strings(args);
                let id_s = strs
                    .first()
                    .cloned()
                    .unwrap_or_else(|| format!("DAT-{eid}"));
                let label = strs.get(1).cloned().unwrap_or_default();
                pmi.push(StepPmiAnnotation {
                    id: id_s,
                    kind: PmiKind::Datum,
                    target_face: String::new(),
                    label,
                    nominal_mm: None,
                    lower_tol_mm: None,
                    upper_tol_mm: None,
                    datum_ref: None,
                });
            }
        }
    }

    let bbox_mm = if bb_min[0].is_finite() {
        Some((bb_min, bb_max))
    } else {
        None
    };

    Ok(StepAp242Document {
        schema,
        solid_count,
        open_shell_count,
        analytic_face_names,
        nurbs_face_names,
        nurbs_surfaces,
        colors,
        pmi,
        bbox_mm,
    })
}

fn entity_name(ent: Option<&RawEntity>) -> Option<String> {
    if let Some(RawEntity::Simple { args, .. }) = ent {
        parse_first_step_string(args)
    } else {
        None
    }
}

fn resolve_styled_rgb(
    start_refs: &[usize],
    entities: &HashMap<usize, RawEntity>,
    colour_map: &HashMap<usize, (String, [f32; 3])>,
) -> Option<[f32; 3]> {
    // BFS over presentation style references (excluding the final geometry target ref when len >= 2)
    let mut queue: Vec<usize> = if start_refs.len() >= 2 {
        start_refs[..start_refs.len() - 1].to_vec()
    } else {
        start_refs.to_vec()
    };
    let mut visited: HashSet<usize> = HashSet::new();
    while let Some(cur) = queue.pop() {
        if !visited.insert(cur) {
            continue;
        }
        if let Some(&(_, rgb)) = colour_map.get(&cur) {
            return Some(rgb);
        }
        if let Some(RawEntity::Simple { args, .. }) = entities.get(&cur) {
            for r in extract_refs(args) {
                queue.push(r);
            }
        }
    }
    None
}

fn try_parse_nurbs_surface(
    ent: &RawEntity,
    points: &HashMap<usize, [f64; 3]>,
) -> Option<NurbsSurface> {
    match ent {
        RawEntity::Simple { kind, args } if kind == "B_SPLINE_SURFACE_WITH_KNOTS" => {
            // ('name', deg_u, deg_v, ((#p..),..), form, u_closed, v_closed, self_int, (um..), (vm..), (uk..), (vk..), knot_spec)
            let top = split_top_level_args(args);
            if top.len() < 12 {
                return None;
            }
            let degree_u: usize = top[1].trim().parse().ok()?;
            let degree_v: usize = top[2].trim().parse().ok()?;
            let (nu, nv, cps) = parse_cp_grid(top[3], points)?;
            let u_mults = parse_usize_list(top[8])?;
            let v_mults = parse_usize_list(top[9])?;
            let u_uniq = parse_f64_list(top[10])?;
            let v_uniq = parse_f64_list(top[11])?;
            let knots_u = expand_knots(&u_mults, &u_uniq);
            let knots_v = expand_knots(&v_mults, &v_uniq);
            NurbsSurface::new(
                degree_u,
                degree_v,
                knots_u,
                knots_v,
                nu,
                nv,
                cps,
                vec![1.0; nu * nv],
            )
            .ok()
        }
        RawEntity::Complex { body } if body.contains("B_SPLINE_SURFACE") => {
            let bss_args = extract_subentity_args(body, "B_SPLINE_SURFACE")?;
            let bssk_args = extract_subentity_args(body, "B_SPLINE_SURFACE_WITH_KNOTS")?;
            let rat_args = extract_subentity_args(body, "RATIONAL_B_SPLINE_SURFACE");

            let top_s = split_top_level_args(bss_args);
            if top_s.len() < 3 {
                return None;
            }
            let degree_u: usize = top_s[0].trim().parse().ok()?;
            let degree_v: usize = top_s[1].trim().parse().ok()?;
            let (nu, nv, cps) = parse_cp_grid(top_s[2], points)?;

            let top_k = split_top_level_args(bssk_args);
            if top_k.len() < 4 {
                return None;
            }
            let u_mults = parse_usize_list(top_k[0])?;
            let v_mults = parse_usize_list(top_k[1])?;
            let u_uniq = parse_f64_list(top_k[2])?;
            let v_uniq = parse_f64_list(top_k[3])?;
            let knots_u = expand_knots(&u_mults, &u_uniq);
            let knots_v = expand_knots(&v_mults, &v_uniq);

            let weights = if let Some(ra) = rat_args {
                parse_weight_grid(ra, nu, nv)?
            } else {
                vec![1.0; nu * nv]
            };

            NurbsSurface::new(degree_u, degree_v, knots_u, knots_v, nu, nv, cps, weights).ok()
        }
        _ => None,
    }
}

fn parse_cp_grid(
    grid_str: &str,
    points: &HashMap<usize, [f64; 3]>,
) -> Option<(usize, usize, Vec<[f64; 3]>)> {
    let inner = strip_outer_parens(grid_str)?;
    let rows = split_top_level_args(inner);
    if rows.is_empty() {
        return None;
    }
    let nu = rows.len();
    let mut nv = 0usize;
    let mut cps = Vec::new();
    for row in rows {
        let refs = extract_refs(row);
        if nv == 0 {
            nv = refs.len();
        } else if refs.len() != nv {
            return None;
        }
        for r in refs {
            cps.push(*points.get(&r)?);
        }
    }
    if nu == 0 || nv == 0 {
        None
    } else {
        Some((nu, nv, cps))
    }
}

fn parse_weight_grid(rat_args: &str, nu: usize, nv: usize) -> Option<Vec<f64>> {
    let inner = strip_outer_parens(rat_args)?;
    let rows = split_top_level_args(inner);
    if rows.len() != nu {
        return None;
    }
    let mut out = Vec::with_capacity(nu * nv);
    for row in rows {
        let vals = parse_f64_list(row)?;
        if vals.len() != nv {
            return None;
        }
        out.extend(vals);
    }
    Some(out)
}

fn parse_usize_list(s: &str) -> Option<Vec<usize>> {
    let inner = strip_outer_parens(s)?;
    let mut out = Vec::new();
    for tok in inner.split(',') {
        let t = tok.trim();
        if !t.is_empty() {
            out.push(t.parse().ok()?);
        }
    }
    Some(out)
}

fn parse_f64_list(s: &str) -> Option<Vec<f64>> {
    let inner = strip_outer_parens(s)?;
    let mut out = Vec::new();
    for tok in inner.split(',') {
        let t = tok.trim();
        if !t.is_empty() {
            out.push(t.parse().ok()?);
        }
    }
    Some(out)
}

fn extract_subentity_args<'a>(complex_body: &'a str, name: &str) -> Option<&'a str> {
    // Match exact sub-entity name followed by '(' (ensuring e.g. B_SPLINE_SURFACE doesn't match B_SPLINE_SURFACE_WITH_KNOTS)
    let bytes = complex_body.as_bytes();
    let target = name.as_bytes();
    let mut i = 0usize;
    while i + target.len() < bytes.len() {
        if &bytes[i..i + target.len()] == target {
            let prev_ok = i == 0 || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');
            let mut j = i + target.len();
            while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if prev_ok && j < bytes.len() && bytes[j] == b'(' {
                // Find matching ')'
                let start = j + 1;
                let mut depth = 1usize;
                let mut in_str = false;
                let mut k = start;
                while k < bytes.len() {
                    let ch = bytes[k];
                    if ch == b'\'' {
                        in_str = !in_str;
                    } else if !in_str {
                        if ch == b'(' {
                            depth += 1;
                        } else if ch == b')' {
                            depth -= 1;
                            if depth == 0 {
                                return Some(&complex_body[start..k]);
                            }
                        }
                    }
                    k += 1;
                }
            }
        }
        i += 1;
    }
    None
}

fn strip_outer_parens(s: &str) -> Option<&str> {
    let t = s.trim();
    if t.starts_with('(') && t.ends_with(')') && t.len() >= 2 {
        Some(&t[1..t.len() - 1])
    } else {
        None
    }
}

fn split_top_level_args(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut depth = 0usize;
    let mut in_str = false;
    let mut start = 0usize;
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        let ch = bytes[i];
        if ch == b'\'' {
            if in_str && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                i += 2;
                continue;
            }
            in_str = !in_str;
        } else if !in_str {
            if ch == b'(' {
                depth += 1;
            } else if ch == b')' {
                depth = depth.saturating_sub(1);
            } else if ch == b',' && depth == 0 {
                out.push(s[start..i].trim());
                start = i + 1;
            }
        }
        i += 1;
    }
    if start <= s.len() {
        let tail = s[start..].trim();
        if !tail.is_empty() {
            out.push(tail);
        }
    }
    out
}

fn strip_step_comments(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let chars: Vec<char> = text.chars().collect();
    let mut i = 0;
    let mut in_str = false;
    while i < chars.len() {
        if !in_str && chars[i] == '/' && i + 1 < chars.len() && chars[i + 1] == '*' {
            i += 2;
            while i + 1 < chars.len() && !(chars[i] == '*' && chars[i + 1] == '/') {
                i += 1;
            }
            i = (i + 2).min(chars.len());
            continue;
        }
        if chars[i] == '\'' {
            in_str = !in_str;
        }
        out.push(chars[i]);
        i += 1;
    }
    out
}

fn split_step_statements(section: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut buf = String::new();
    let mut in_str = false;
    for ch in section.chars() {
        if ch == '\'' {
            in_str = !in_str;
        }
        if ch == ';' && !in_str {
            let trimmed = buf.trim();
            if !trimmed.is_empty() {
                out.push(trimmed.to_string());
            }
            buf.clear();
        } else if ch != '\r' && ch != '\n' {
            buf.push(ch);
        }
    }
    out
}

fn parse_file_schema(header_sec: &str) -> Option<String> {
    for stmt in split_step_statements(header_sec) {
        let up = stmt.to_ascii_uppercase();
        if up.starts_with("FILE_SCHEMA") {
            let strs = parse_all_step_strings(&stmt);
            if let Some(first) = strs.into_iter().next() {
                return Some(first);
            }
        }
    }
    None
}

fn parse_entity_assignment(stmt: &str) -> Option<(usize, &str)> {
    let rest = stmt.strip_prefix('#')?;
    let eq = rest.find('=')?;
    let id: usize = rest[..eq].trim().parse().ok()?;
    Some((id, rest[eq + 1..].trim()))
}

fn split_entity_call(rhs: &str) -> Option<(&str, &str)> {
    let lp = rhs.find('(')?;
    let rp = rhs.rfind(')')?;
    if rp <= lp {
        return None;
    }
    Some((rhs[..lp].trim(), rhs[lp + 1..rp].trim()))
}

fn extract_refs(args: &str) -> Vec<usize> {
    let mut refs = Vec::new();
    let bytes = args.as_bytes();
    let mut i = 0;
    let mut in_str = false;
    while i < bytes.len() {
        if bytes[i] == b'\'' {
            if in_str && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                i += 2;
                continue;
            }
            in_str = !in_str;
            i += 1;
            continue;
        }
        if !in_str && bytes[i] == b'#' {
            i += 1;
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if i > start
                && let Ok(v) = args[start..i].parse::<usize>()
            {
                refs.push(v);
            }
            continue;
        }
        i += 1;
    }
    refs
}

fn parse_first_step_string(s: &str) -> Option<String> {
    parse_all_step_strings(s).into_iter().next()
}

fn parse_all_step_strings(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let chars: Vec<char> = s.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        if chars[i] == '\'' {
            i += 1;
            let mut val = String::new();
            while i < chars.len() {
                if chars[i] == '\'' {
                    if i + 1 < chars.len() && chars[i + 1] == '\'' {
                        val.push('\'');
                        i += 2;
                        continue;
                    }
                    i += 1;
                    break;
                }
                val.push(chars[i]);
                i += 1;
            }
            out.push(val);
        } else {
            i += 1;
        }
    }
    out
}

fn parse_trailing_vec3(args: &str) -> Option<[f64; 3]> {
    let rp = args.rfind(')')?;
    let lp = args[..rp].rfind('(')?;
    let parts: Vec<&str> = args[lp + 1..rp].split(',').collect();
    if parts.len() < 3 {
        return None;
    }
    Some([
        parts[0].trim().parse().ok()?,
        parts[1].trim().parse().ok()?,
        parts[2].trim().parse().ok()?,
    ])
}

fn parse_trailing_floats(args: &str, count: usize) -> Vec<f64> {
    // Strip quoted strings first
    let mut cleaned = String::with_capacity(args.len());
    let mut in_str = false;
    for ch in args.chars() {
        if ch == '\'' {
            in_str = !in_str;
            continue;
        }
        if !in_str {
            cleaned.push(ch);
        }
    }
    let mut vals = Vec::new();
    for tok in cleaned.split(',').rev() {
        if let Ok(v) = tok.trim().parse::<f64>() {
            vals.push(v);
            if vals.len() == count {
                break;
            }
        }
    }
    vals.reverse();
    vals
}

fn pmi_encode(s: &str) -> String {
    s.replace('%', "%25").replace('|', "%7C")
}

fn pmi_decode(s: &str) -> String {
    s.replace("%7C", "|").replace("%25", "%")
}

fn decode_pmi_payload(kind: PmiKind, payload: &str) -> Option<StepPmiAnnotation> {
    let mut id = String::new();
    let mut target_face = String::new();
    let mut label = String::new();
    let mut nominal_mm = None;
    let mut lower_tol_mm = None;
    let mut upper_tol_mm = None;
    let mut datum_ref = None;

    for part in payload.split('|') {
        let Some((k, v)) = part.split_once('=') else {
            continue;
        };
        match k {
            "id" => id = pmi_decode(v),
            "face" => target_face = pmi_decode(v),
            "label" => label = pmi_decode(v),
            "nom" if !v.is_empty() => nominal_mm = v.parse().ok(),
            "lo" if !v.is_empty() => lower_tol_mm = v.parse().ok(),
            "hi" if !v.is_empty() => upper_tol_mm = v.parse().ok(),
            "datum" if !v.is_empty() => datum_ref = Some(pmi_decode(v)),
            _ => {}
        }
    }
    if id.is_empty() {
        return None;
    }
    Some(StepPmiAnnotation {
        id,
        kind,
        target_face,
        label,
        nominal_mm,
        lower_tol_mm,
        upper_tol_mm,
        datum_ref,
    })
}

fn fmt_f64(v: f64) -> String {
    let clean = if v.abs() < 1e-12 { 0.0 } else { v };
    format!("{clean:.9}")
}

fn step_escape(s: &str) -> String {
    s.replace('\'', "''")
}
