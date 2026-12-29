use super::*;
use crate::{
    DiffTag, NurbsCurve, NurbsSurface, RadiusLaw, SceneMesh, SurfaceKind, TrimLoop2D,
    TrimmedNurbsFace, Vec3d,
    builder::{PartBuilder, SceneBuilder},
    corner_blend_patch, rolling_ball_variable_fillet,
};

/// Radius runs from a shared junction towards a free end. With two free
/// ends or two junctions, the source edge's start-to-end direction wins.
#[derive(Debug, Clone)]
pub struct EdgeFilletSpec {
    pub edge_id: u32,
    pub radius: RadiusLaw,
}

impl RadiusLaw {
    /// The zero-end-slope cubic Hermite interpolant, retaining compatibility
    /// with the kernel's existing serialized CubicSmooth variant.
    #[allow(non_snake_case)]
    pub fn CubicHermite(start_r: f64, end_r: f64) -> Self {
        Self::CubicSmooth { start_r, end_r }
    }
}

/// A spherical patch bounded by the terminal arcs of all incident strips.
/// Radial projection keeps the entire patch on the rolling sphere.
#[derive(Debug, Clone)]
pub struct CornerBlend {
    pub face_path: String,
    pub center: Vec3d,
    pub radius_mm: f64,
    pub boundaries: Vec<NurbsCurve>,
    pub interior: Vec3d,
}
impl CornerBlend {
    /// Evaluate the sector adjacent to boundary i. t=0 is the boundary,
    /// t=1 is the common interior point of the fan.
    pub fn eval(&self, i: usize, u: f64, t: f64) -> Vec3d {
        let p = Vec3d::from(self.boundaries[i].eval(u)).lerp(self.interior, t);
        self.center
            .add(p.sub(self.center).normalize().scale(self.radius_mm))
    }
}

#[derive(Debug, Clone)]
pub struct MultiFilletReport {
    pub mesh: SceneMesh,
    pub patches: Vec<TrimmedNurbsFace>,
    pub corners: Vec<CornerBlend>,
    pub max_tangency_err_deg: f64,
    pub watertight: bool,
    /// A linear law needs a short eased end at a spherical junction.
    pub eased_edges: Vec<u32>,
    /// Unselected edges along which a two-edge corner tapers to zero
    /// within two radii of the junction. The rest of the edge stays sharp.
    pub runout_edges: Vec<u32>,
}

const NU: usize = 24;
const NV: usize = 12;
struct Strip {
    supports: [u32; 2],
    patch: TrimmedNurbsFace,
    outward: Vec3,
    sharp_end: Option<(bool, Vec3)>,
}
impl Strip {
    fn rail(&self, fid: u32, rev: bool) -> Vec<Vec3> {
        let v = if self.supports[0] == fid { 0. } else { 1. };
        let mut points: Vec<Vec3> = (0..=NU)
            .map(|i| {
                let u = if rev { NU - i } else { i } as f64 / NU as f64;
                Vec3d::from(self.patch.surface.eval(u, v)).into()
            })
            .collect();
        if let Some((last, p)) = self.sharp_end {
            if last != rev {
                points.push(p)
            } else {
                points.insert(0, p)
            }
        }
        points
    }
    fn end(&self, last: bool) -> NurbsCurve {
        let s = &self.patch.surface;
        let i = if last { s.nu - 1 } else { 0 };
        NurbsCurve {
            degree: s.degree_v,
            knots: s.knots_v.clone(),
            control_points: (0..s.nv).map(|j| s.cp(i, j)).collect(),
            weights: (0..s.nv).map(|j| s.weight(i, j)).collect(),
        }
    }
}
fn face_normal(s: &BRepSolid, id: u32) -> Vec3 {
    plane(&s.faces[id as usize].surface).unwrap().1
}
fn normal_error(a: Vec3d, b: Vec3d) -> f64 {
    a.normalize()
        .dot(b.normalize())
        .abs()
        .clamp(0., 1.)
        .acos()
        .to_degrees()
}

struct Junction {
    radius: f64,
    center: Vec3d,
}
fn junctions(
    s: &BRepSolid,
    selected: &[Vec<u32>],
    radii: &[[f64; 2]],
    all: &[Vec<u32>],
) -> Result<BTreeMap<u32, Junction>, String> {
    let mut result = BTreeMap::new();
    for (i, edges) in selected.iter().enumerate() {
        if edges.len() < 2 {
            continue;
        }
        if edges.len() != all[i].len() {
            return Err(format!("#SOLID! incomplete fillet junction at vertex {i}"));
        }
        let r = |e: u32| radii[e as usize][usize::from(s.edges[e as usize].end == i as u32)];
        let radius = r(edges[0]);
        if edges.iter().any(|&e| (r(e) - radius).abs() > 1e-6) {
            return Err(format!("#SOLID! unequal junction radii at vertex {i}"));
        }
        let planes = s
            .faces
            .iter()
            .filter(|f| f.loops[0].coedges.iter().any(|&c| start(s, c) == i as u32))
            .map(|f| {
                let n = face_normal(s, f.id);
                (s.vertices[i].pos.sub(n.scale(radius as f32)), n)
            })
            .collect::<Vec<_>>();
        let center = meet(&planes).ok_or("#SOLID! no common tangent sphere at junction")?;
        result.insert(
            i as u32,
            Junction {
                radius,
                center: center.into(),
            },
        );
    }
    Ok(result)
}

fn make_strip(
    s: &BRepSolid,
    id: u32,
    supports: [u32; 2],
    law: &RadiusLaw,
    js: &BTreeMap<u32, Junction>,
    eased: &mut Vec<u32>,
) -> Result<Strip, String> {
    let e = &s.edges[id as usize];
    let [p, q] = [e.start, e.end].map(|i| Vec3d::from(s.vertices[i as usize].pos));
    let dir = q.sub(p).normalize();
    let [n, m] = supports.map(|i| Vec3d::from(face_normal(s, i)));
    let dot = n.dot(m);
    if dot.abs() > 0.99999 {
        return Err("#SOLID! degenerate fillet angle".into());
    }
    let mut ends = [p, q];
    for (k, v) in [e.start, e.end].into_iter().enumerate() {
        if let Some(j) = js.get(&v) {
            ends[k] = p.add(dir.scale(j.center.sub(p).dot(dir)));
        } else {
            for f in &s.faces {
                if !supports.contains(&f.id)
                    && f.loops[0].coedges.iter().any(|&c| start(s, c) == v)
                    && Vec3d::from(face_normal(s, f.id)).cross(dir).len() > 1e-5
                {
                    return Err("#SOLID! oblique free end requires additional trimming".into());
                }
            }
        }
    }
    let mut sharp_end = None;
    for k in [0, 1] {
        if law.eval(k as f64) == 0. {
            let apex = ends[1 - k];
            let radius = law.eval((1 - k) as f64);
            sharp_end = Some((k == 1, ends[k].into()));
            ends[k] = apex.add(ends[k].sub(apex).normalize().scale(radius));
        }
    }
    let [a, b] = ends;
    let length = b.sub(a).dot(dir);
    if length <= 1e-4 {
        return Err("#WALL! corner setbacks consume the edge".into());
    }
    let width = s.bounds().size().len() as f64;
    let support = |n: Vec3d, m: Vec3d| {
        NurbsSurface::plane(
            a.into(),
            dir.into(),
            n.scale(dot).sub(m).into(),
            length,
            width,
        )
    };
    let seed_law = RadiusLaw::Constant(law.eval(0.).max(law.eval(1.)));
    let mut patch = rolling_ball_variable_fillet(
        &support(n, m),
        &support(m, n),
        &[a.into(), b.into()],
        if sharp_end.is_some() { &seed_law } else { law },
        13,
    )?;
    // With planar supports the center and both rails are affine in radius.
    // Use the exact cubic Bezier controls instead of a chord-length fit.
    let x = law.eval(0.);
    let y = law.eval(1.);
    let controls = match law {
        RadiusLaw::Constant(_) | RadiusLaw::CubicSmooth { .. } => Some([x, x, y, y]),
        RadiusLaw::Linear { .. } if !js.contains_key(&e.start) && !js.contains_key(&e.end) => {
            Some([x, (2. * x + y) / 3., (x + 2. * y) / 3., y])
        }
        _ => None,
    };
    let surface = &mut patch.surface;
    if let Some(rs) = controls {
        let weights = surface.weights[..3].to_vec();
        let delta = Vec3d::from(patch.spine_points[0])
            .sub(a)
            .scale(1. / if sharp_end.is_some() { x.max(y) } else { x });
        let offsets = [delta.add(n), Vec3d::ZERO, delta.add(m)];
        surface.nu = 4;
        surface.knots_u = vec![0., 0., 0., 0., 1., 1., 1., 1.];
        surface.control_points.clear();
        surface.weights.clear();
        for (i, r) in rs.into_iter().enumerate() {
            let p = a.lerp(b, i as f64 / 3.);
            for j in 0..3 {
                surface
                    .control_points
                    .push(p.add(offsets[j].scale(r)).into());
                surface.weights.push(weights[j]);
            }
        }
    } else {
        // Make the endpoint derivative parallel to the edge, so the
        // variable strip is tangent to the shared sphere all along the arc.
        for (v, i, j) in [(e.start, 0, 1), (e.end, surface.nu - 1, surface.nu - 2)] {
            if js.contains_key(&v) {
                if !eased.contains(&id) {
                    eased.push(id)
                }
                for k in 0..3 {
                    let p = Vec3d::from(surface.cp(i, k));
                    let q = Vec3d::from(surface.cp(j, k));
                    surface.control_points[j * 3 + k] = p.add(dir.scale(q.sub(p).dot(dir))).into();
                }
            }
        }
    }
    let outward = Vec3::from(n.add(m)).normalize();
    let is_inward = Vec3::from(Vec3d::from(surface.normal(0.5, 0.5))).dot(outward) < 0.;
    let [left, right] = supports.map(|i| &s.faces[i as usize].lineage.role);
    Ok(Strip {
        supports,
        outward,
        sharp_end,
        patch: TrimmedNurbsFace {
            face_path: format!("fillet.{left}_{right}"),
            surface: patch.surface,
            outer_loop: TrimLoop2D::rect(0., 1., 0., 1., true),
            inner_loops: vec![],
            color_rgb: s.color,
            is_inward,
        },
    })
}

fn oriented_tri(pb: &mut PartBuilder, id: u32, mut p: [Vec3; 3], mut n: [Vec3; 3]) {
    if p[1]
        .sub(p[0])
        .cross(p[2].sub(p[0]))
        .dot(n[0].add(n[1]).add(n[2]))
        < 0.
    {
        p.swap(1, 2);
        n.swap(1, 2);
    }
    pb.push_tri(id, p[0], p[1], p[2], n[0], n[1], n[2]);
}

fn grid(pb: &mut PartBuilder, id: u32, rows: usize, eval: impl Fn(f64, f64) -> (Vec3, Vec3)) {
    let mut prev = vec![];
    for i in 0..=rows {
        let row = (0..=NV)
            .map(|j| eval(i as f64 / rows as f64, j as f64 / NV as f64))
            .collect::<Vec<_>>();
        if i > 0 {
            for j in 0..NV {
                let [a, b, c, d] = [prev[j], prev[j + 1], row[j + 1], row[j]];
                for tri in [[a, b, c], [a, c, d]] {
                    oriented_tri(pb, id, tri.map(|x| x.0), tri.map(|x| x.1))
                }
            }
        }
        prev = row;
    }
}

fn support_mesh(
    s: &BRepSolid,
    f: &BRepFace,
    strips: &BTreeMap<u32, Strip>,
    selected: &[Vec<u32>],
    pb: &mut PartBuilder,
) -> Result<(), String> {
    let cs = &f.loops[0].coedges;
    let normal = face_normal(s, f.id);
    let mut poly = vec![];
    for (i, &c) in cs.iter().enumerate() {
        let prev = cs[(i + cs.len() - 1) % cs.len()];
        let v = start(s, c);
        if let Some(strip) = strips.get(&c.edge_id) {
            poly.extend(strip.rail(f.id, c.reversed));
        } else if !strips.contains_key(&prev.edge_id) {
            if let Some(&e) = selected[v as usize].first() {
                let arc = strips[&e].end(s.edges[e as usize].end == v);
                let mut pts = (0..=NV)
                    .map(|j| Vec3::from(Vec3d::from(arc.eval(j as f64 / NV as f64))))
                    .collect::<Vec<_>>();
                let p = s.vertices[start(s, prev) as usize].pos;
                if p.sub(pts[0]).len() > p.sub(pts[NV]).len() {
                    pts.reverse()
                }
                poly.extend(pts);
            } else {
                poly.push(s.vertices[v as usize].pos)
            }
        }
    }
    poly.dedup_by(|a, b| a.sub(*b).len() < EPS);
    if poly.len() > 1 && poly[0].sub(*poly.last().unwrap()).len() < EPS {
        poly.pop();
    }
    let center = poly
        .iter()
        .copied()
        .fold(Vec3::ZERO, Vec3::add)
        .scale(1. / poly.len() as f32);
    let id = pb.add_face(&f.path, SurfaceKind::Plane, f.color, f.min_wall_mm, f.diff);
    for (i, &p) in poly.iter().enumerate() {
        let q = poly[(i + 1) % poly.len()];
        if p.sub(center).cross(q.sub(center)).dot(normal) <= 0. {
            return Err(format!(
                "#SOLID! crossed or non-star-shaped trim on {}",
                f.path
            ));
        }
        pb.push_tri(id, center, p, q, normal, normal, normal);
    }
    Ok(())
}

fn blend(
    s: &BRepSolid,
    v: u32,
    j: &Junction,
    edges: &[u32],
    strips: &BTreeMap<u32, Strip>,
) -> Result<CornerBlend, String> {
    let mut pool = edges
        .iter()
        .map(|e| strips[e].end(s.edges[*e as usize].end == v))
        .collect::<Vec<_>>();
    let mut boundaries = vec![pool.remove(0)];
    while !pool.is_empty() {
        let p = Vec3d::from(boundaries.last().unwrap().eval(1.));
        let next = pool
            .iter()
            .position(|c| {
                [0., 1.]
                    .iter()
                    .any(|&t| Vec3d::from(c.eval(t)).dist(p) < 1e-4)
            })
            .ok_or("#SOLID! corner arcs do not join")?;
        let mut c = pool.remove(next);
        if Vec3d::from(c.eval(0.)).dist(p) > 1e-4 {
            c = c.reversed()
        }
        boundaries.push(c);
    }
    let apex = Vec3d::from(s.vertices[v as usize].pos);
    let guide = if let [a, b, c] = &boundaries[..] {
        let coons = corner_blend_patch(a, b, c, apex.into(), [j.radius; 3]);
        Vec3d::from(coons.eval(0.5, 1. / 3.))
    } else {
        boundaries
            .iter()
            .map(|c| Vec3d::from(c.eval(0.5)))
            .fold(Vec3d::ZERO, Vec3d::add)
            .scale(1. / edges.len() as f64)
    };
    let interior = j
        .center
        .add(guide.sub(j.center).normalize().scale(j.radius));
    Ok(CornerBlend {
        face_path: format!("fillet.corner_{v}"),
        center: j.center,
        radius_mm: j.radius,
        boundaries,
        interior,
    })
}

/// Roll along straight convex edges on planar supports. At a shared vertex
/// use a common terminal radius. Two selected edges at a trivalent vertex
/// get a local cubic runout on the third edge. Free ends must
/// meet a perpendicular plane. Patch normals and seam closure are measured.
pub fn exact_multi_edge_fillet(
    s: &BRepSolid,
    specs: &[EdgeFilletSpec],
    name: &str,
) -> Result<MultiFilletReport, String> {
    checked(s)?;
    if specs.is_empty()
        || s.edges.iter().any(|e| e.curve != EdgeCurve::Line)
        || s.faces
            .iter()
            .any(|f| plane(&f.surface).is_err() || f.loops.len() != 1)
    {
        return Err("#SOLID! select straight edges of a planar solid".into());
    }
    let mut selected = vec![vec![]; s.vertices.len()];
    let mut all = selected.clone();
    let mut supports = vec![vec![]; s.edges.len()];
    for f in &s.faces {
        for c in &f.loops[0].coedges {
            supports[c.edge_id as usize].push(f.id)
        }
    }
    for e in &s.edges {
        for v in [e.start, e.end] {
            all[v as usize].push(e.id)
        }
    }
    for spec in specs {
        let e = s
            .edges
            .get(spec.edge_id as usize)
            .ok_or("#REF! edge not found")?;
        for v in [e.start, e.end] {
            let sel = &mut selected[v as usize];
            if sel.contains(&e.id) {
                return Err("#REF! duplicate fillet edge".into());
            }
            sel.push(e.id);
        }
    }
    let mut laws = BTreeMap::new();
    let mut radii = vec![[0.; 2]; s.edges.len()];
    for spec in specs {
        let e = &s.edges[spec.edge_id as usize];
        let flip = selected[e.start as usize].len() == 1 && selected[e.end as usize].len() > 1;
        let mut law = spec.radius.clone();
        if let RadiusLaw::Sampled(pts) = &law
            && (pts.is_empty()
                || pts
                    .iter()
                    .any(|(t, r)| !t.is_finite() || !r.is_finite() || *r <= 0.)
                || pts.windows(2).any(|p| p[0].0 >= p[1].0))
        {
            return Err("#WALL! invalid radius samples".into());
        }
        if flip {
            match &mut law {
                RadiusLaw::Linear { start_r, end_r }
                | RadiusLaw::CubicSmooth { start_r, end_r } => std::mem::swap(start_r, end_r),
                RadiusLaw::Sampled(pts) => {
                    pts.reverse();
                    for (t, _) in pts {
                        *t = 1. - *t
                    }
                }
                _ => (),
            }
        }
        let pair = [law.eval(0.), law.eval(1.)];
        if pair.iter().any(|r| !r.is_finite() || *r < 1e-4) {
            return Err("#WALL! invalid fillet radius".into());
        }
        radii[e.id as usize] = pair;
        laws.insert(e.id, law);
    }
    let mut runout_edges = vec![];
    for (i, sel) in selected.iter().enumerate() {
        if sel.len() != 2 || all[i].len() != 3 {
            continue;
        }
        let id = *all[i].iter().find(|e| !sel.contains(e)).unwrap();
        let e = &s.edges[id as usize];
        let last = e.end == i as u32;
        let other = if last { e.start } else { e.end };
        if !selected[other as usize].is_empty() {
            return Err("#SOLID! overlapping corner runouts".into());
        }
        let first = &s.edges[sel[0] as usize];
        let r = radii[first.id as usize][usize::from(first.end == i as u32)];
        if s.vertices[i].pos.sub(s.vertices[other as usize].pos).len() <= 2. * r as f32 {
            return Err("#WALL! insufficient space for fillet runout".into());
        }
        radii[id as usize][usize::from(last)] = r;
        let [start_r, end_r] = radii[id as usize];
        laws.insert(id, RadiusLaw::CubicSmooth { start_r, end_r });
        runout_edges.push(id);
    }
    for &id in &runout_edges {
        let e = &s.edges[id as usize];
        for v in [e.start, e.end] {
            if !selected[v as usize].is_empty() {
                selected[v as usize].push(id)
            }
        }
    }
    let js = junctions(s, &selected, &radii, &all)?;
    let mut strips = BTreeMap::new();
    let mut eased_edges = vec![];
    let mut max_err = 0f64;
    let mut scene = SceneBuilder::new(name);
    let mut pb = scene.start_part(
        name,
        &s.label,
        &s.material,
        s.kind.clone(),
        s.color,
        s.explode_dir,
        s.density_g_cm3,
    );
    for (&id, law) in &laws {
        let faces = supports[id as usize]
            .as_slice()
            .try_into()
            .map_err(|_| "#SOLID! edge needs two supports")?;
        let strip = make_strip(s, id, faces, law, &js, &mut eased_edges)?;
        let patch = &strip.patch;
        let surf = &patch.surface;
        for i in 0..=NU {
            let t = i as f64 / NU as f64;
            for k in [0, 1] {
                let station = if strip.sharp_end.is_some() {
                    t.clamp(1e-3, 0.999)
                } else {
                    t
                };
                let normal = Vec3d::from(surf.normal(station, k as f64));
                max_err = max_err.max(normal_error(normal, face_normal(s, faces[k]).into()));
                let edge = &s.edges[id as usize];
                if let Some(j) = js.get(&[edge.start, edge.end][k]) {
                    let p = Vec3d::from(surf.eval(k as f64, t));
                    if (p.dist(j.center) - j.radius).abs() > 1e-4 {
                        return Err("#SOLID! corner misses rolling sphere".into());
                    }
                    max_err = max_err.max(normal_error(
                        surf.normal(k as f64, t).into(),
                        p.sub(j.center),
                    ));
                }
            }
        }
        let fid = pb.add_face(
            &patch.face_path,
            SurfaceKind::Freeform,
            s.color,
            None,
            DiffTag::Added,
        );
        grid(&mut pb, fid, NU, |u, v| {
            let p = Vec3::from(Vec3d::from(surf.eval(u, v)));
            let station = if strip.sharp_end.is_some() {
                u.clamp(1e-3, 0.999)
            } else {
                u
            };
            let n = Vec3::from(Vec3d::from(surf.normal(station, v)));
            (
                p,
                if n.dot(strip.outward) < 0. {
                    n.scale(-1.)
                } else {
                    n
                },
            )
        });
        strips.insert(id, strip);
    }
    for f in &s.faces {
        support_mesh(s, f, &strips, &selected, &mut pb)?
    }
    let mut corners = vec![];
    for (&v, j) in &js {
        let corner = blend(s, v, j, &selected[v as usize], &strips)?;
        let fid = pb.add_face(
            &corner.face_path,
            SurfaceKind::Sphere {
                radius: j.radius as f32,
            },
            s.color,
            None,
            DiffTag::Added,
        );
        for i in 0..corner.boundaries.len() {
            grid(&mut pb, fid, 8, |t, u| {
                let p = corner.eval(i, u, t);
                (p.into(), p.sub(j.center).normalize().into())
            });
        }
        corners.push(corner);
    }
    pb.finish(&mut scene);
    let mesh = scene.finish();
    if !mesh.watertight || !max_err.is_finite() || max_err > 0.05 {
        return Err(format!(
            "#SOLID! fillet seam check failed (closed={}, tangent error={max_err}°)",
            mesh.watertight
        ));
    }
    Ok(MultiFilletReport {
        watertight: mesh.watertight,
        mesh,
        patches: strips.into_values().map(|x| x.patch).collect(),
        corners,
        max_tangency_err_deg: max_err,
        eased_edges,
        runout_edges,
    })
}
