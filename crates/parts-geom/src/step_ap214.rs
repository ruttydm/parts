use crate::brep::{AnalyticSurface, BRepSolid, EdgeCurve, ortho_basis};
use crate::builder::quantize;
use crate::{SceneMesh, Vec3};
use std::collections::HashMap;
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::Path;

/// Export one or more exact analytic `BRepSolid`s to an ISO-10303-21 STEP AP214 (`AUTOMOTIVE_DESIGN`)
/// file with true analytic surfaces (`PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`,
/// `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`), exact `LINE`/`CIRCLE` edge curves, and semantic
/// `ADVANCED_FACE('<face_path>', ...)` naming.
pub fn export_brep_step(solids: &[BRepSolid], path: &Path) -> Result<(), String> {
    let title = path
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("parts_brep");
    let text = brep_to_step_string(solids, title)?;
    write_text_file(path, &text)
}

/// Serialize exact analytic `BRepSolid`s into a compliant ISO-10303-21 STEP AP214 string.
pub fn brep_to_step_string(solids: &[BRepSolid], title: &str) -> Result<String, String> {
    if solids.is_empty() {
        return Err("export_brep_step: cannot export empty solid slice".into());
    }

    let mut w = StepWriter::new(title, "parts analytic STEP AP214 B-rep");
    let mut brep_ids = Vec::with_capacity(solids.len());

    for solid in solids {
        let mut vert_pt_ids = Vec::with_capacity(solid.vertices.len());
        let mut cart_pt_ids = Vec::with_capacity(solid.vertices.len());
        for v in &solid.vertices {
            let cp = w.cartesian_point(v.pos);
            let vp = w.vertex_point(cp);
            cart_pt_ids.push(cp);
            vert_pt_ids.push(vp);
        }

        // Emit exact LINE / CIRCLE curves and EDGE_CURVE entities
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
                    w.circle(ax_id, radius)
                }
            };
            let ec_id = w.edge_curve(v_start, v_end, curve_id, true);
            edge_curve_ids.push(ec_id);
        }

        // Emit exact analytic surfaces and ADVANCED_FACE entities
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
                    (w.cylindrical_surface(ax, radius), !inward)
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
                    (w.conical_surface(ax, r_ref, semi_angle), !inward)
                }
                AnalyticSurface::Sphere { center, radius } => {
                    let ax = w.axis2_placement_3d(center, Vec3::Z, Vec3::X);
                    (w.spherical_surface(ax, radius), true)
                }
                AnalyticSurface::Torus {
                    center,
                    axis,
                    major_r,
                    minor_r,
                } => {
                    let (u, _) = ortho_basis(axis);
                    let ax = w.axis2_placement_3d(center, axis, u);
                    (w.toroidal_surface(ax, major_r, minor_r), true)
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
            af_ids.push(af_id);
        }

        let shell_id = w.closed_shell(&solid.name, &af_ids);
        let brep_id = w.manifold_solid_brep(&solid.name, shell_id);
        brep_ids.push(brep_id);
    }

    Ok(w.finish(&brep_ids))
}

/// Export a tessellated `SceneMesh` to a compliant ISO-10303-21 STEP AP214 file using shared
/// `VERTEX_POINT`, `LINE` `EDGE_CURVE`, `ORIENTED_EDGE`, `EDGE_LOOP`, `PLANE`, and named
/// `ADVANCED_FACE('<face_path>', ...)` entities.
pub fn export_scene_step(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    let mut w = StepWriter::new(&mesh.name, "parts AP214 manifold B-rep export");

    let face_names: HashMap<u32, &str> = mesh
        .faces
        .iter()
        .map(|f| (f.face_id, f.path.as_str()))
        .collect();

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

    let mut brep_ids = Vec::new();
    for part in &mesh.parts {
        let Some(tris) = part_tris.get(&part.part_id) else {
            continue;
        };
        if tris.is_empty() {
            continue;
        }

        // Deduplicate vertices (CARTESIAN_POINT + VERTEX_POINT) and shared LINE EDGE_CURVEs per part
        let mut pt_map: HashMap<(i64, i64, i64), (usize, usize, Vec3)> = HashMap::new();
        let mut edge_map: HashMap<(usize, usize), usize> = HashMap::new();
        let mut af_ids = Vec::with_capacity(tris.len());

        for &(fid, [p0, p1, p2]) in tris {
            let mut vinfo = [(0usize, 0usize, Vec3::ZERO); 3];
            for (slot, p) in [p0, p1, p2].into_iter().enumerate() {
                let key = quantize(p);
                let entry = *pt_map.entry(key).or_insert_with(|| {
                    let cp = w.cartesian_point(p);
                    let vp = w.vertex_point(cp);
                    (cp, vp, p)
                });
                vinfo[slot] = entry;
            }
            if vinfo[0].1 == vinfo[1].1 || vinfo[1].1 == vinfo[2].1 || vinfo[2].1 == vinfo[0].1 {
                continue;
            }

            let e1 = vinfo[1].2.sub(vinfo[0].2);
            let e2 = vinfo[2].2.sub(vinfo[0].2);
            let cross = e1.cross(e2);
            if cross.len_sq() < 1e-12 {
                continue;
            }
            let n = cross.normalize();
            let u = e1.normalize();

            let mut oe_ids = Vec::with_capacity(3);
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                let (cp_a, vp_a, pa) = vinfo[a];
                let (cp_b, vp_b, pb) = vinfo[b];
                let (key, forward) = if vp_a < vp_b {
                    ((vp_a, vp_b), true)
                } else {
                    ((vp_b, vp_a), false)
                };
                let ec_id = *edge_map.entry(key).or_insert_with(|| {
                    let (start_cp, start_vp, end_vp, dir) = if vp_a < vp_b {
                        (cp_a, vp_a, vp_b, pb.sub(pa).normalize())
                    } else {
                        (cp_b, vp_b, vp_a, pa.sub(pb).normalize())
                    };
                    let d_id = w.direction(dir);
                    let vec_id = w.vector(d_id, 1.0);
                    let line_id = w.line(start_cp, vec_id);
                    w.edge_curve(start_vp, end_vp, line_id, true)
                });
                oe_ids.push(w.oriented_edge(ec_id, forward));
            }

            let ax_id = w.axis2_placement_3d_from_pt(vinfo[0].0, n, u);
            let pl_id = w.plane(ax_id);
            let el_id = w.edge_loop(&oe_ids);
            let bnd_id = w.face_outer_bound(el_id, true);
            let fname = face_names.get(&fid).copied().unwrap_or("");
            let af_id = w.advanced_face(fname, &[bnd_id], pl_id, true);
            af_ids.push(af_id);
        }

        if af_ids.is_empty() {
            continue;
        }
        let shell_id = w.closed_shell(&part.name, &af_ids);
        let brep_id = w.manifold_solid_brep(&part.name, shell_id);
        brep_ids.push(brep_id);
    }

    let text = w.finish(&brep_ids);
    write_text_file(path, &text)
}

struct StepWriter {
    title: String,
    out: String,
    next_id: usize,
    origin_axis_id: usize,
}

impl StepWriter {
    fn new(title: &str, desc: &str) -> Self {
        let safe_title = step_escape(title);
        let safe_desc = step_escape(desc);
        let mut out = String::with_capacity(16384);
        let _ = writeln!(out, "ISO-10303-21;");
        let _ = writeln!(out, "HEADER;");
        let _ = writeln!(out, "FILE_DESCRIPTION(('{safe_desc}'),'2;1');");
        let _ = writeln!(
            out,
            "FILE_NAME('{safe_title}.step','2026-12-28T00:00:00',('parts'),('Ginger Media'),'parts-geom 0.1','parts','');"
        );
        let _ = writeln!(out, "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));");
        let _ = writeln!(out, "ENDSEC;");
        let _ = writeln!(out, "DATA;");
        let _ = writeln!(out, "#1 = APPLICATION_CONTEXT('automotive design');");
        let _ = writeln!(
            out,
            "#2 = APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);"
        );
        let _ = writeln!(out, "#3 = PRODUCT_CONTEXT('',#1,'mechanical');");
        let _ = writeln!(
            out,
            "#4 = PRODUCT('{safe_title}','{safe_title}','',(#3));"
        );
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

    fn cartesian_point(&mut self, p: Vec3) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = CARTESIAN_POINT('',({},{},{}));",
            fmt_f(p.x),
            fmt_f(p.y),
            fmt_f(p.z)
        );
        id
    }

    fn direction(&mut self, d: Vec3) -> usize {
        let n = d.normalize();
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = DIRECTION('',({},{},{}));",
            fmt_f(n.x),
            fmt_f(n.y),
            fmt_f(n.z)
        );
        id
    }

    fn vector(&mut self, dir_id: usize, mag: f32) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = VECTOR('',#{dir_id},{});", fmt_f(mag));
        id
    }

    fn vertex_point(&mut self, cp_id: usize) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = VERTEX_POINT('',#{cp_id});");
        id
    }

    fn axis2_placement_3d(&mut self, origin: Vec3, z_axis: Vec3, x_axis: Vec3) -> usize {
        let cp = self.cartesian_point(origin);
        self.axis2_placement_3d_from_pt(cp, z_axis, x_axis)
    }

    fn axis2_placement_3d_from_pt(&mut self, cp_id: usize, z_axis: Vec3, x_axis: Vec3) -> usize {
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
            "#{id} = AXIS2_PLACEMENT_3D('',#{cp_id},#{dz},#{dx});"
        );
        id
    }

    fn line(&mut self, cp_id: usize, vec_id: usize) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = LINE('',#{cp_id},#{vec_id});");
        id
    }

    fn circle(&mut self, ax_id: usize, radius: f32) -> usize {
        let id = self.alloc();
        let _ = writeln!(self.out, "#{id} = CIRCLE('',#{ax_id},{});", fmt_f(radius));
        id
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
        let _ = writeln!(
            self.out,
            "#{id} = FACE_OUTER_BOUND('',#{loop_id},{s});"
        );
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

    fn cylindrical_surface(&mut self, ax_id: usize, radius: f32) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = CYLINDRICAL_SURFACE('',#{ax_id},{});",
            fmt_f(radius)
        );
        id
    }

    fn conical_surface(&mut self, ax_id: usize, radius: f32, semi_angle_rad: f32) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = CONICAL_SURFACE('',#{ax_id},{},{});",
            fmt_f(radius),
            fmt_f(semi_angle_rad)
        );
        id
    }

    fn spherical_surface(&mut self, ax_id: usize, radius: f32) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = SPHERICAL_SURFACE('',#{ax_id},{});",
            fmt_f(radius)
        );
        id
    }

    fn toroidal_surface(&mut self, ax_id: usize, major_r: f32, minor_r: f32) -> usize {
        let id = self.alloc();
        let _ = writeln!(
            self.out,
            "#{id} = TOROIDAL_SURFACE('',#{ax_id},{},{});",
            fmt_f(major_r),
            fmt_f(minor_r)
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

    fn manifold_solid_brep(&mut self, name: &str, shell_id: usize) -> usize {
        let id = self.alloc();
        let safe_name = step_escape(name);
        let _ = writeln!(
            self.out,
            "#{id} = MANIFOLD_SOLID_BREP('{safe_name}',#{shell_id});"
        );
        id
    }

    fn finish(mut self, brep_ids: &[usize]) -> String {
        let rep_id = self.alloc();
        let sdr_id = self.alloc();
        let mut items = Vec::with_capacity(brep_ids.len() + 1);
        items.push(format!("#{}", self.origin_axis_id));
        for &bid in brep_ids {
            items.push(format!("#{bid}"));
        }
        let _ = writeln!(
            self.out,
            "#{rep_id} = ADVANCED_BREP_SHAPE_REPRESENTATION('{}',({}),#13);",
            self.title,
            items.join(",")
        );
        let _ = writeln!(
            self.out,
            "#{sdr_id} = SHAPE_DEFINITION_REPRESENTATION(#8,#{rep_id});"
        );
        let _ = writeln!(self.out, "ENDSEC;");
        let _ = writeln!(self.out, "END-ISO-10303-21;");
        self.out
    }
}

fn fmt_f(v: f32) -> String {
    let clean = if v.abs() < 1e-7 { 0.0 } else { v };
    format!("{clean:.6}")
}

fn step_escape(s: &str) -> String {
    s.replace('\'', "''")
}

fn write_text_file(path: &Path, text: &str) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create directory: {e}"))?;
    }
    fs::write(path, text.as_bytes())
        .map_err(|e| format!("failed to write STEP '{}': {e}", path.display()))
}
