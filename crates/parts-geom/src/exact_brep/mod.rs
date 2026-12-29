//! Boundary operations on analytic supports in millimetres.
//!
//! The native solid has LINE and CIRCLE edges only. Extended trims (including
//! cylinder intersection curves) and rational blend patches live in the
//! operation reports. Keep the report when exporting or evaluating these.
//! Unsupported configurations return diagnostics instead of running mesh CSG.
#![forbid(unsafe_code)]

mod draft;
mod fillet;
mod shell;
mod split;

pub use draft::*;
pub use fillet::*;
pub use shell::*;
pub use split::*;

use crate::{AnalyticSurface as Surface, BRepFace, BRepSolid, CoEdge, EdgeCurve, FaceLoop, Vec3};
use std::collections::BTreeMap;

const EPS: f32 = 1e-5;

fn checked(s: &BRepSolid) -> Result<crate::TopologyReport, String> {
    if s.vertices
        .iter()
        .enumerate()
        .any(|(i, v)| v.id as usize != i || !v.pos.len_sq().is_finite())
        || s.edges.iter().enumerate().any(|(i, e)| {
            e.id as usize != i
                || e.start as usize >= s.vertices.len()
                || e.end as usize >= s.vertices.len()
        })
        || s.faces.iter().enumerate().any(|(i, f)| {
            f.id as usize != i
                || f.loops.is_empty()
                || f.loops.iter().any(|l| {
                    l.coedges.is_empty()
                        || l.coedges
                            .iter()
                            .any(|c| c.edge_id as usize >= s.edges.len())
                })
        })
    {
        return Err("#SOLID! invalid boundary indices or coordinates".into());
    }
    let report = s.validate_topology();
    if !report.valid {
        return Err(format!("#SOLID! {}", report.errors.join(", ")));
    }
    Ok(report)
}

fn basis(n: Vec3) -> Vec3 {
    n.cross(if n.z.abs() < 0.8 { Vec3::Z } else { Vec3::X })
        .normalize()
}

fn plane(s: &Surface) -> Result<(Vec3, Vec3), String> {
    match *s {
        Surface::Plane { origin, normal, .. } => Ok((origin, normal.normalize())),
        _ => Err("#SOLID! expected a planar support".into()),
    }
}
fn start(s: &BRepSolid, c: CoEdge) -> u32 {
    let e = &s.edges[c.edge_id as usize];
    if c.reversed { e.end } else { e.start }
}
fn ring(s: &BRepSolid, l: &FaceLoop) -> Vec<Vec3> {
    l.coedges
        .iter()
        .map(|&c| s.vertices[start(s, c) as usize].pos)
        .collect()
}
fn reverse(l: &mut FaceLoop) {
    l.coedges.reverse();
    for c in &mut l.coedges {
        c.reversed = !c.reversed;
    }
}
fn invert(f: &mut BRepFace) -> Result<(), String> {
    for l in &mut f.loops {
        reverse(l)
    }
    match &mut f.surface {
        Surface::Plane { normal, .. } => *normal = normal.scale(-1.),
        Surface::Cylinder { inward, .. } | Surface::Cone { inward, .. } => *inward = !*inward,
        _ => return Err("#SOLID! native surface lacks an inward orientation".into()),
    }
    Ok(())
}
fn append(dst: &mut BRepSolid, src: &BRepSolid) {
    let v = dst.vertices.len() as u32;
    let e = dst.edges.len() as u32;
    for p in &src.vertices {
        dst.add_vertex(p.pos);
    }
    for edge in &src.edges {
        dst.add_edge(edge.start + v, edge.end + v, edge.curve.clone());
    }
    for mut f in src.faces.clone() {
        for l in &mut f.loops {
            for c in &mut l.coedges {
                c.edge_id += e;
            }
        }
        f.id = dst.faces.len() as u32;
        dst.faces.push(f);
    }
}
fn rename(f: &mut BRepFace, path: String) {
    f.lineage.history.push(std::mem::replace(&mut f.path, path));
}
fn empty_like(src: &BRepSolid, name: &str) -> BRepSolid {
    let mut dst = src.clone();
    dst.name = name.into();
    dst.vertices.clear();
    dst.edges.clear();
    dst.faces.clear();
    dst
}
fn meet(planes: &[(Vec3, Vec3)]) -> Option<Vec3> {
    // Cramer's rule. More than three supports must agree at the new point.
    for &(a, x) in planes {
        for &(b, y) in planes {
            for &(c, z) in planes {
                let d = x.dot(y.cross(z));
                if d.abs() < EPS {
                    continue;
                }
                let p = y
                    .cross(z)
                    .scale(x.dot(a))
                    .add(z.cross(x).scale(y.dot(b)))
                    .add(x.cross(y).scale(z.dot(c)))
                    .scale(1. / d);
                if planes
                    .iter()
                    .all(|(o, n)| p.sub(*o).dot(*n).abs() < EPS * 10.)
                {
                    return Some(p);
                }
            }
        }
    }
    None
}

/// Re-intersect incident planes and full coaxial rings after support changes.
/// Reject edge reversals, untrimmed supports and topological changes.
fn retrim(src: &BRepSolid, dst: &mut BRepSolid) -> Result<(), String> {
    let mut faces = vec![Vec::new(); src.edges.len()];
    let mut incident = vec![Vec::new(); src.vertices.len()];
    for f in &dst.faces {
        for l in &f.loops {
            for &c in &l.coedges {
                faces[c.edge_id as usize].push(&f.surface);
                incident[start(src, c) as usize].push(&f.surface);
            }
        }
    }
    for (v, surfaces) in dst.vertices.iter_mut().zip(incident) {
        if surfaces.iter().all(|s| matches!(s, Surface::Plane { .. })) {
            let p = surfaces
                .iter()
                .map(|s| plane(s))
                .collect::<Result<Vec<_>, _>>()?;
            v.pos = meet(&p).ok_or("#SOLID! offset planes do not meet at one vertex")?;
        }
    }
    for (e, supports) in dst.edges.iter_mut().zip(faces) {
        let old = &src.edges[e.id as usize];
        match &mut e.curve {
            EdgeCurve::Line => {
                let delta = |s: &BRepSolid| {
                    s.vertices[old.end as usize]
                        .pos
                        .sub(s.vertices[old.start as usize].pos)
                };
                let d = dst.vertices[e.end as usize]
                    .pos
                    .sub(dst.vertices[e.start as usize].pos);
                if d.dot(delta(src)) <= 0. {
                    return Err("#WALL! offset collapses an edge".into());
                }
            }
            EdgeCurve::Circle {
                center,
                axis,
                u_axis,
                radius,
                full_circle: true,
                ..
            } => {
                let (o, n) = supports
                    .iter()
                    .find_map(|s| plane(s).ok())
                    .ok_or("#SOLID! ring requires a planar cap")?;
                if axis.normalize().cross(n).len() > EPS {
                    return Err("#SOLID! oblique ring requires an ellipse".into());
                }
                *center = center.add(n.scale(o.sub(*center).dot(n)));
                *radius = supports
                    .iter()
                    .find_map(|s| match **s {
                        Surface::Cylinder { radius, .. } => Some(radius),
                        Surface::Cone {
                            origin,
                            axis,
                            r_bottom,
                            r_top,
                            height,
                            ..
                        } => Some(
                            r_bottom
                                + (r_top - r_bottom) * center.sub(origin).dot(axis.normalize())
                                    / height,
                        ),
                        _ => None,
                    })
                    .ok_or("#SOLID! ring has no cylindrical or conical support")?;
                if *radius <= EPS {
                    return Err("#WALL! radius collapsed".into());
                }
                dst.vertices[e.start as usize].pos = center.add(u_axis.scale(*radius));
            }
            _ => return Err("#SOLID! partial arc retrimming is unsupported".into()),
        }
    }
    for f in &mut dst.faces {
        if let Surface::Cone {
            origin,
            axis,
            r_bottom,
            r_top,
            height,
            ..
        } = &mut f.surface
        {
            let mut rings = f
                .loops
                .iter()
                .filter_map(|l| match dst.edges[l.coedges[0].edge_id as usize].curve {
                    EdgeCurve::Circle { center, radius, .. } => Some((center, radius)),
                    _ => None,
                })
                .collect::<Vec<_>>();
            if rings.len() != 2 {
                return Err("#SOLID! expected two frustum rings".into());
            }
            rings.sort_by(|a, b| a.0.dot(*axis).total_cmp(&b.0.dot(*axis)));
            *origin = rings[0].0;
            *height = rings[1].0.sub(*origin).dot(*axis);
            *r_bottom = rings[0].1;
            *r_top = rings[1].1;
        }
    }
    Ok(())
}

#[derive(Default)]
struct Stitch {
    edges: BTreeMap<(u32, u32), u32>,
}
impl Stitch {
    fn vertex(&self, s: &mut BRepSolid, p: Vec3) -> u32 {
        s.vertices
            .iter()
            .find(|v| v.pos.sub(p).len() < EPS)
            .map(|v| v.id)
            .unwrap_or_else(|| s.add_vertex(p))
    }
    fn line(&mut self, s: &mut BRepSolid, a: u32, b: u32) -> CoEdge {
        let key = (a.min(b), a.max(b));
        let edge_id = *self
            .edges
            .entry(key)
            .or_insert_with(|| s.add_edge(a, b, EdgeCurve::Line));
        CoEdge {
            edge_id,
            reversed: s.edges[edge_id as usize].start != a,
        }
    }
}

/// Sample the interval between paired parametric trims at matching stations.
/// On cylinders the ruling joining them is itself a straight generator.
fn boolean_mesh(
    s: &BRepSolid,
    trims: &BTreeMap<u32, CylinderTrim>,
    tol: f32,
) -> Result<crate::SceneMesh, String> {
    use crate::{adaptive_circle_segments, builder::SceneBuilder};
    use std::f32::consts::{FRAC_PI_2, TAU};
    let native = s.tessellate(tol);
    if trims.is_empty()
        && !s
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Sphere { .. }))
    {
        return Ok(native);
    }
    let mut scene = SceneBuilder::new(&s.name);
    let mut pb = scene.start_part(
        &s.name,
        &s.label,
        &s.material,
        s.kind.clone(),
        s.color,
        s.explode_dir,
        s.density_g_cm3,
    );
    let max_r = s
        .faces
        .iter()
        .filter_map(|f| match f.surface {
            Surface::Cylinder { radius, .. } => Some(radius),
            _ => None,
        })
        .fold(0., f32::max);
    for f in &s.faces {
        let id = pb.add_face(
            &f.path,
            f.surface.to_surface_kind(),
            f.color,
            f.min_wall_mm,
            f.diff,
        );
        match f.surface {
            Surface::Cylinder { origin, axis, .. } if !trims.is_empty() => {
                let arcs = f.loops[0]
                    .coedges
                    .iter()
                    .filter_map(|ce| trims.get(&ce.edge_id).map(|t| (ce, t)))
                    .collect::<Vec<_>>();
                let [(ce, a), (_, b)] = arcs[..] else {
                    return Err("#SOLID! missing cylinder branch".into());
                };
                let normal = |p: Vec3| {
                    let d = p.sub(origin);
                    d.sub(axis.scale(d.dot(axis))).normalize()
                };
                let n = ((max_r / tol).sqrt().ceil() as usize).clamp(8, 128);
                let sample = |i: usize| {
                    let t = if ce.reversed { n - i } else { i } as f64 / n as f64;
                    (Vec3::from(a.eval(t)), Vec3::from(b.eval(t)))
                };
                for i in 0..n {
                    let (p, r) = sample(i);
                    let (q, t) = sample(i + 1);
                    pb.push_quad_smooth(id, p, q, t, r, normal(p), normal(q), normal(t), normal(r));
                }
            }
            Surface::Sphere { center, radius } => {
                let ce = f.loops[0].coedges[0];
                let EdgeCurve::Circle {
                    center: o,
                    axis,
                    radius: r,
                    full_circle: true,
                    ..
                } = s.edges[ce.edge_id as usize].curve
                else {
                    return Err("#SOLID! expected spherical latitude trim".into());
                };
                let pole = axis.normalize().scale(if ce.reversed { -1. } else { 1. });
                let phi = o.sub(center).dot(pole).atan2(r);
                let n = adaptive_circle_segments(r, TAU, tol);
                let lat = adaptive_circle_segments(radius, FRAC_PI_2 - phi, tol);
                let ring = s.sample_coedge_inclusive(ce, &vec![n; s.edges.len()]);
                let at = |i: usize, j: usize| {
                    if j == 0 {
                        return ring[i];
                    }
                    if j == lat {
                        return center.add(pole.scale(radius));
                    }
                    let angle = phi + (FRAC_PI_2 - phi) * j as f32 / lat as f32;
                    let radial = ring[i].sub(o).normalize();
                    center
                        .add(radial.scale(radius * angle.cos()))
                        .add(pole.scale(radius * angle.sin()))
                };
                for i in 0..n {
                    for j in 0..lat {
                        let [a, b, c, d] = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
                        let [w, x, y, z] = [a, b, c, d].map(|p| p.sub(center).normalize());
                        pb.push_quad_smooth(id, a, b, c, d, w, x, y, z);
                    }
                }
            }
            _ => {
                let fid = native.faces[f.id as usize].face_id;
                for tri in native.indices.as_chunks::<3>().0 {
                    let vs = tri.map(|i| native.vertices[i as usize]);
                    if vs[0].face_id != fid {
                        continue;
                    }
                    let [a, b, c] = vs.map(|v| Vec3::from_array(v.pos));
                    let [x, y, z] = vs.map(|v| Vec3::from_array(v.normal));
                    pb.push_tri(id, a, b, c, x, y, z);
                }
            }
        }
    }
    pb.finish(&mut scene);
    Ok(scene.finish())
}
