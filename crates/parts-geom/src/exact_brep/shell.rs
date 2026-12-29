use super::*;
use crate::{DiffTag, SceneMesh, SurfaceKind, TrimmedNurbsFace, Vec3d, builder::SceneBuilder};
use std::collections::BTreeSet;

#[derive(Debug, Clone)]
pub struct ShellSpec {
    pub thickness_mm: f32,
    pub open_faces: Vec<String>,
    /// Keep the original inner skin and grow the outside.
    pub outward: bool,
}

#[derive(Debug, Clone)]
pub struct ShellReport {
    pub solid: BRepSolid,
    /// Oriented tessellation. Native sphere and torus faces do not carry
    /// an inward flag, so use this mesh for their cavity mass properties.
    pub mesh: SceneMesh,
    pub thickness_mm: f32,
    pub rim_paths: Vec<String>,
}

fn offset(s: &mut BRepSolid, d: f32, open: &BTreeSet<u32>) -> Result<(), String> {
    let src = s.clone();
    let mut round = false;
    for f in &mut s.faces {
        if open.contains(&f.id) {
            continue;
        }
        let collapse = || format!("#WALL! offset collapses {}", f.path);
        match &mut f.surface {
            Surface::Plane { origin, normal, .. } => {
                *origin = origin.add(normal.normalize().scale(d))
            }
            Surface::Cylinder { radius, inward, .. } => {
                *radius += if *inward { -d } else { d };
                if *radius <= EPS {
                    return Err(collapse());
                }
            }
            Surface::Cone {
                r_bottom,
                r_top,
                height,
                inward,
                ..
            } => {
                // r - k*z = c has gradient magnitude sqrt(1+k²).
                let dr =
                    if *inward { -d } else { d } * (1f32).hypot((*r_top - *r_bottom) / *height);
                *r_bottom += dr;
                *r_top += dr;
                if r_bottom.min(*r_top) <= EPS {
                    return Err(collapse());
                }
            }
            Surface::Sphere { radius, .. } => {
                *radius += d;
                if *radius <= EPS {
                    return Err(collapse());
                }
                round = true;
            }
            Surface::Torus {
                minor_r, major_r, ..
            } => {
                *minor_r += d;
                if *minor_r <= EPS || *minor_r >= *major_r {
                    return Err(collapse());
                }
                round = true;
            }
        }
    }
    if round {
        if !open.is_empty() || s.faces.len() != 2 || s.faces[0].surface != s.faces[1].surface {
            return Err("#SOLID! expected a complete sphere or torus".into());
        }
        for e in &mut s.edges {
            let EdgeCurve::Circle {
                center,
                u_axis,
                radius,
                full_circle: true,
                ..
            } = &mut e.curve
            else {
                return Err("#SOLID! expected equator".into());
            };
            *radius += match s.faces[0].surface {
                Surface::Torus { major_r, .. } if *radius < major_r => -d,
                _ => d,
            };
            s.vertices[e.start as usize].pos = center.add(u_axis.scale(*radius));
        }
    } else {
        retrim(&src, s)?;
        for f in &s.faces {
            if let Surface::Cylinder { axis, .. } | Surface::Cone { axis, .. } = f.surface {
                let [a, b] = &f.loops[..] else {
                    return Err("#SOLID! expected full circular wall".into());
                };
                let span = |s: &BRepSolid| {
                    let p = |l: &FaceLoop| s.vertices[start(s, l.coedges[0]) as usize].pos;
                    p(a).sub(p(b)).dot(axis)
                };
                if span(&src) * span(s) <= 0. {
                    return Err("#WALL! collapsed axial height".into());
                }
            }
        }
    }
    Ok(())
}

fn orient_cavity(src: SceneMesh, density: f32) -> SceneMesh {
    let mut scene = SceneBuilder::new(&src.name);
    let p = &src.parts[0];
    let mut part = scene.start_part(
        &p.name,
        &p.label,
        &p.material,
        p.kind.clone(),
        p.color,
        p.explode_dir,
        density,
    );
    for f in &src.faces {
        let id = part.add_face(&f.path, f.kind, f.color, f.min_wall_mm, f.diff);
        let inner = f.path.ends_with(".inner");
        for t in src.indices.as_chunks::<3>().0 {
            let mut vs = [t[0], t[1], t[2]].map(|i| src.vertices[i as usize]);
            if vs[0].face_id != f.face_id {
                continue;
            }
            if inner {
                vs.swap(1, 2)
            }
            let [a, b, c] = vs.map(|v| Vec3::from_array(v.pos));
            let [x, y, z] =
                vs.map(|v| Vec3::from_array(v.normal).scale(if inner { -1. } else { 1. }));
            part.push_tri(id, a, b, c, x, y, z);
        }
    }
    part.finish(&mut scene);
    scene.finish()
}

/// Offset planar polyhedra, capped cylinders/frustums or complete spheres
/// and tori. Openings stay in their original support planes.
pub fn exact_shell_solid(
    src: &BRepSolid,
    spec: &ShellSpec,
    name: &str,
) -> Result<ShellReport, String> {
    checked(src)?;
    let t = spec.thickness_mm;
    if !t.is_finite() || t <= EPS {
        return Err("#WALL! thickness must be positive".into());
    }
    let mut open = BTreeSet::new();
    for sel in &spec.open_faces {
        let id = src.resolve_face(sel).map_err(|e| e.to_string())?;
        let f = &src.faces[id as usize];
        plane(&f.surface)?;
        if f.loops.len() != 1 {
            return Err("#SOLID! opening must have one boundary".into());
        }
        open.insert(id);
    }
    if open.len() == src.faces.len() {
        return Err("#WALL! no retained faces".into());
    }
    let mut outer = src.clone();
    let mut inner = src.clone();
    if spec.outward {
        offset(&mut outer, t, &open)?
    } else {
        offset(&mut inner, -t, &open)?
    }
    let mut out = empty_like(src, name);
    let mut round = false;
    for (skin, suffix) in [(&mut outer, "outer"), (&mut inner, "inner")] {
        for f in &mut skin.faces {
            let path = format!("{name}.{}.{suffix}", f.lineage.role);
            rename(f, path);
            f.min_wall_mm = Some(t);
            if suffix == "inner" {
                if matches!(f.surface, Surface::Sphere { .. } | Surface::Torus { .. }) {
                    round = true;
                    for l in &mut f.loops {
                        reverse(l)
                    }
                } else {
                    invert(f)?
                }
            }
        }
        append(&mut out, skin);
    }
    let count = src.faces.len();
    let mut rims = vec![];
    let mut usage = vec![0; src.edges.len()];
    for &id in &open {
        for c in &src.faces[id as usize].loops[0].coedges {
            usage[c.edge_id as usize] += 1
        }
    }
    let mut stitch = Stitch::default();
    for &id in &open {
        let mut rim = out.faces[id as usize].clone();
        let base = format!("{name}.rim.{}", rim.lineage.role);
        if rim.loops[0]
            .coedges
            .iter()
            .all(|c| usage[c.edge_id as usize] == 1)
        {
            let mut hole = out.faces[count + id as usize].loops[0].clone();
            hole.is_outer = false;
            rim.loops.push(hole);
            rename(&mut rim, base);
            rims.push(rim);
        } else {
            // Adjacent openings share no material along their common edge.
            let dv = src.vertices.len() as u32;
            for &ce in &rim.loops[0].coedges {
                if usage[ce.edge_id as usize] != 1 {
                    continue;
                }
                let a = start(src, ce);
                let b = start(
                    src,
                    CoEdge {
                        reversed: !ce.reversed,
                        ..ce
                    },
                );
                let mut strip = rim.clone();
                strip.loops[0].coedges = vec![
                    ce,
                    stitch.line(&mut out, b, b + dv),
                    CoEdge {
                        edge_id: ce.edge_id + src.edges.len() as u32,
                        reversed: !ce.reversed,
                    },
                    stitch.line(&mut out, a + dv, a),
                ];
                rename(&mut strip, format!("{base}.{}", ce.edge_id));
                rims.push(strip);
            }
        }
    }
    out.faces.retain(|f| !open.contains(&(f.id % count as u32)));
    let rim_paths = rims.iter().map(|f| f.path.clone()).collect();
    out.faces.extend(rims);
    for (i, f) in out.faces.iter_mut().enumerate() {
        f.id = i as u32
    }
    checked(&out)?;
    let mesh = out.tessellate(0.01);
    let mesh = if round {
        orient_cavity(mesh, out.density_g_cm3)
    } else {
        mesh
    };
    if !mesh.watertight {
        return Err("#SOLID! offset skins failed mesh stitching".into());
    }
    Ok(ShellReport {
        solid: out,
        mesh,
        thickness_mm: t,
        rim_paths,
    })
}

/// Procedural normal offset. A general NURBS offset is not itself rational.
#[derive(Debug, Clone)]
pub struct NurbsOffset {
    pub source: TrimmedNurbsFace,
    pub distance_mm: f64,
}
impl NurbsOffset {
    pub fn eval(&self, u: f64, v: f64) -> Result<[f64; 3], String> {
        let s = &self.source.surface;
        if !self.source.contains_uv(u, v) {
            return Err("#REF! point outside trim".into());
        }
        let k = s.curvature(u, v);
        let d = self.distance_mm * if self.source.is_inward { -1. } else { 1. };
        if !d.is_finite() || d.abs() * k.k1.abs().max(k.k2.abs()) >= 1. {
            return Err("#WALL! normal offset reaches local curvature radius".into());
        }
        Ok(Vec3d::from(s.eval(u, v))
            .add(Vec3d::from(s.normal(u, v)).scale(d))
            .into())
    }

    /// Thicken both sides of the same trimmed domain, bridging all boundary
    /// components with ruled strips. Reuse indices to avoid independently
    /// sampling the two skins along a trim.
    pub fn shell_mesh(&self, tol_mm: f64) -> Result<SceneMesh, String> {
        let d = self.distance_mm;
        if !d.is_finite() || d.abs() < 1e-5 || !tol_mm.is_finite() || tol_mm <= 0. {
            return Err("#WALL! invalid offset or tolerance".into());
        }
        let f = &self.source;
        let t = f.tessellate_detailed(tol_mm);
        let mut scene = SceneBuilder::new(&f.face_path);
        let mut part = scene.start_part(
            &f.face_path,
            &f.face_path,
            "",
            crate::PartKind::Printed,
            f.color_rgb,
            Vec3::ZERO,
            1.,
        );
        let [outer, inner, rim] = ["outer", "inner", "rim"].map(|role| {
            part.add_face(
                format!("{}.{role}", f.face_path),
                SurfaceKind::Freeform,
                f.color_rgb,
                Some(d.abs() as f32),
                DiffTag::Added,
            )
        });
        let offset = t
            .uvs
            .iter()
            .map(|&[u, v]| {
                let k = f.surface.curvature(u, v);
                if k.k1.abs().max(k.k2.abs()) * d.abs() >= 1. {
                    return Err("#WALL! curvature collapse");
                }
                let n = Vec3d::from(f.surface.normal(u, v));
                Ok(Vec3::from(
                    Vec3d::from(f.surface.eval(u, v)).add(n.scale(if f.is_inward {
                        -d
                    } else {
                        d
                    })),
                ))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let (a, b) = if d > 0. {
            (&offset, &t.positions)
        } else {
            (&t.positions, &offset)
        };
        let mut boundary = BTreeMap::new();
        for tri in &t.triangles {
            let [i, j, k] = tri.map(|i| i as usize);
            part.push_tri_flat(outer, a[i], a[j], a[k]);
            part.push_tri_flat(inner, b[i], b[k], b[j]);
            for (p, q) in [(i, j), (j, k), (k, i)] {
                if boundary.remove(&(q, p)).is_none() {
                    boundary.insert((p, q), ());
                }
            }
        }
        for ((i, j), _) in boundary {
            part.push_quad_flat(rim, a[j], a[i], b[i], b[j]);
        }
        part.finish(&mut scene);
        let mesh = scene.finish();
        if !mesh.watertight {
            return Err("#SOLID! NURBS rim failed stitching".into());
        }
        Ok(mesh)
    }
}
