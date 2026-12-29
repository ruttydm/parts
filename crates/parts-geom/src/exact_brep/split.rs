use super::*;
use crate::{BooleanOp, IntersectionCurve, TrimmedNurbsFace, Vec3d, nurbs::intersect_surfaces};

pub type ExactBooleanOp = BooleanOp;

#[derive(Debug, Clone)]
pub struct ExactBooleanReport {
    pub solid: BRepSolid,
    /// Tessellation evaluated from the true trim equations, including
    /// non-equatorial spherical caps and non-circular cylinder seams.
    pub mesh: crate::SceneMesh,
    pub analytic_face_count: usize,
    pub watertight: bool,
    pub open_edges: usize,
    pub volume_mm3: f32,
    /// Relative to the left operand, in cubic millimetres.
    pub volume_delta_mm3: f32,
    /// Authoritative trims keyed by native edge id. Native circle spans
    /// through both endpoints and the midpoint are for display only.
    pub extended_trims: BTreeMap<u32, CylinderTrim>,
}

#[derive(Debug, Clone)]
pub enum SurfaceIntersection {
    Line {
        origin: Vec3,
        direction: Vec3,
    },
    /// p(t) = center + u*cos(t) + v*sin(t), with scaled axes.
    Ellipse {
        center: Vec3,
        u: Vec3,
        v: Vec3,
    },
    CylinderBranch(CylinderTrim),
}

/// Two signed square roots over a common normal coordinate. This also
/// handles unequal radii, oblique axes and non-zero axis separation.
#[derive(Debug, Clone)]
pub struct CylinderTrim {
    origin: Vec3d,
    w: Vec3d,
    u: Vec3d,
    v: Vec3d,
    distance: f64,
    ra: f64,
    rb: f64,
    lo: f64,
    hi: f64,
    range: [f64; 2],
}
impl CylinderTrim {
    pub fn eval(&self, t: f64) -> Vec3d {
        let [a, b] = self.range;
        let s = a + (b - a) * t.clamp(0., 1.);
        let y = self.lo + (self.hi - self.lo) * (1. - (std::f64::consts::PI * s).cos()) * 0.5;
        let x = (self.ra * self.ra - y * y).max(0.).sqrt();
        let z = (self.rb * self.rb - (y - self.distance).powi(2))
            .max(0.)
            .sqrt();
        self.origin
            .add(self.w.scale(y))
            .add(self.u.scale(x))
            .add(self.v.scale(z))
    }
}

fn cylinder_branches(a: &Surface, b: &Surface) -> Result<Vec<CylinderTrim>, String> {
    let cyl = |s: &Surface| match *s {
        Surface::Cylinder {
            origin,
            axis,
            radius,
            ..
        } => Ok((
            Vec3d::from(origin),
            Vec3d::from(axis).normalize(),
            radius as f64,
        )),
        _ => Err("#SOLID! expected cylinders"),
    };
    let (p, a, ra) = cyl(a)?;
    let (q, b, rb) = cyl(b)?;
    let w = a.cross(b);
    let sin2 = w.len_sq();
    if sin2 < 1e-12 {
        return Err("#SOLID! parallel cylinders require axial splitting".into());
    }
    let w = w.normalize();
    let c = a.dot(b);
    let u = w.cross(a);
    let v = w.cross(b);
    let d = q.sub(p);
    let distance = d.dot(w);
    let origin = p.add(a.scale(d.dot(a.sub(b.scale(c))) / sin2));
    let lo = (-ra).max(distance - rb);
    let hi = ra.min(distance + rb);
    if hi - lo < 1e-7 {
        return Ok(vec![]);
    }
    Ok((0..4)
        .map(|i| CylinderTrim {
            origin,
            w,
            u: u.sub(v.scale(c))
                .scale(if i & 1 == 0 { 1. } else { -1. } / sin2),
            v: v.sub(u.scale(c))
                .scale(if i & 2 == 0 { 1. } else { -1. } / sin2),
            distance,
            ra,
            rb,
            lo,
            hi,
            range: [0., 1.],
        })
        .collect())
}

/// Intersections of unbounded supports, before trimming to face domains.
pub fn exact_surface_intersections(
    a: &Surface,
    b: &Surface,
) -> Result<Vec<SurfaceIntersection>, String> {
    use Surface::*;
    use SurfaceIntersection::*;
    match (a, b) {
        (Plane { .. }, Plane { .. }) => {
            let (p, n) = plane(a)?;
            let (q, m) = plane(b)?;
            let d = n.cross(m);
            if d.len() < EPS {
                return Ok(vec![]);
            }
            let origin = m
                .cross(d)
                .scale(n.dot(p))
                .add(d.cross(n).scale(m.dot(q)))
                .scale(1. / d.len_sq());
            Ok(vec![Line {
                origin,
                direction: d.normalize(),
            }])
        }
        (Plane { .. }, Sphere { center, radius }) => {
            let (p, n) = plane(a)?;
            let h = p.sub(*center).dot(n);
            if h.abs() >= *radius {
                return Ok(vec![]);
            }
            let u = basis(n).scale((radius * radius - h * h).sqrt());
            Ok(vec![Ellipse {
                center: center.add(n.scale(h)),
                u,
                v: n.cross(u),
            }])
        }
        (
            Plane { .. },
            Cylinder {
                origin,
                axis,
                radius,
                ..
            },
        ) => {
            let (p, n) = plane(a)?;
            let ax = axis.normalize();
            let d = ax.dot(n);
            let h = p.sub(*origin).dot(n);
            if d.abs() < EPS {
                if h.abs() > *radius {
                    return Ok(vec![]);
                }
                let x = (radius * radius - h * h).sqrt();
                let c = origin.add(n.scale(h));
                let offsets = if x < EPS { vec![0.] } else { vec![x, -x] };
                return Ok(offsets
                    .into_iter()
                    .map(|t| Line {
                        origin: c.add(ax.cross(n).scale(t)),
                        direction: ax,
                    })
                    .collect());
            }
            let u = if ax.cross(n).len() < EPS {
                basis(ax)
            } else {
                ax.cross(n).normalize()
            };
            Ok(vec![Ellipse {
                center: origin.add(ax.scale(h / d)),
                u: u.scale(*radius),
                v: n.cross(u).scale(*radius / d),
            }])
        }
        (
            Plane { .. },
            Cone {
                origin,
                axis,
                r_bottom,
                r_top,
                height,
                ..
            },
        ) => {
            let (o, n) = plane(a)?;
            let axis = axis.normalize();
            if n.cross(axis).len() > EPS {
                return Err("#SOLID! oblique conic section".into());
            }
            let h = o.sub(*origin).dot(axis);
            let r = r_bottom + (r_top - r_bottom) * h / height;
            if r <= EPS {
                return Ok(vec![]);
            }
            let u = basis(n).scale(r);
            Ok(vec![Ellipse {
                center: origin.add(axis.scale(h)),
                u,
                v: n.cross(u),
            }])
        }
        (
            Plane { .. },
            Torus {
                center,
                axis,
                major_r,
                minor_r,
            },
        ) => {
            let (o, n) = plane(a)?;
            if n.cross(axis.normalize()).len() > EPS {
                return Err("#SOLID! oblique torus section".into());
            }
            let h = o.sub(*center).dot(n);
            if h.abs() > *minor_r {
                return Ok(vec![]);
            }
            let d = (minor_r * minor_r - h * h).sqrt();
            let radii = if d < EPS {
                vec![*major_r]
            } else {
                vec![major_r - d, major_r + d]
            };
            Ok(radii
                .into_iter()
                .map(|r| {
                    let u = basis(n).scale(r);
                    Ellipse {
                        center: center.add(n.scale(h)),
                        u,
                        v: n.cross(u),
                    }
                })
                .collect())
        }
        (
            Cylinder {
                origin: p,
                axis: x,
                radius: r,
                ..
            },
            Cylinder {
                origin: q,
                axis: y,
                radius: s,
                ..
            },
        ) if x.normalize().cross(y.normalize()).len() < 1e-6 => {
            let n = x.normalize();
            let delta = q.sub(*p);
            let d = delta.sub(n.scale(delta.dot(n)));
            let l = d.len();
            if l < EPS && (r - s).abs() < EPS {
                return Err("#SOLID! coincident cylinders".into());
            }
            if l > r + s || l < (r - s).abs() || l < EPS {
                return Ok(vec![]);
            }
            let h = (l * l + r * r - s * s) / (2. * l);
            let w = (r * r - h * h).max(0.).sqrt();
            let base = p.add(d.normalize().scale(h));
            let offsets = if w < EPS { vec![0.] } else { vec![w, -w] };
            Ok(offsets
                .into_iter()
                .map(|t| Line {
                    origin: base.add(n.cross(d.normalize()).scale(t)),
                    direction: n,
                })
                .collect())
        }
        (Cylinder { .. }, Cylinder { .. }) => Ok(cylinder_branches(a, b)?
            .into_iter()
            .map(CylinderBranch)
            .collect()),
        (Cylinder { .. } | Sphere { .. } | Cone { .. } | Torus { .. }, Plane { .. }) => {
            exact_surface_intersections(b, a)
        }
        _ => Err("#SOLID! unsupported analytic SSI pair".into()),
    }
}

fn trim_crossings(face: &TrimmedNurbsFace, p: [f64; 2], q: [f64; 2], cuts: &mut Vec<f64>) {
    let sub = |a: [f64; 2], b: [f64; 2]| [a[0] - b[0], a[1] - b[1]];
    let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
    let d = sub(q, p);
    for lp in std::iter::once(&face.outer_loop).chain(&face.inner_loops) {
        let ring = &lp.points_uv;
        for (i, &a) in ring.iter().enumerate() {
            let e = sub(ring[(i + 1) % ring.len()], a);
            let det = cross(d, e);
            if det.abs() < 1e-14 {
                continue;
            }
            let t = cross(sub(a, p), e) / det;
            let u = cross(sub(a, p), d) / det;
            if (0.0..1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                cuts.push(t)
            }
        }
    }
}

/// March both spline supports and clip each matched UV segment against
/// both domains. A narrow hole may lie between two marching stations.
pub fn trimmed_nurbs_intersections(
    a: &TrimmedNurbsFace,
    b: &TrimmedNurbsFace,
    tol: f64,
) -> Vec<IntersectionCurve> {
    let mut result = vec![];
    let empty = || IntersectionCurve {
        points_3d: vec![],
        uv1: vec![],
        uv2: vec![],
        is_closed: false,
    };
    for c in intersect_surfaces(&a.surface, &b.surface, tol) {
        let mut run = empty();
        let mut clipped = false;
        for i in 1..c.points_3d.len() {
            let mut cuts = vec![0., 1.];
            trim_crossings(a, c.uv1[i - 1], c.uv1[i], &mut cuts);
            trim_crossings(b, c.uv2[i - 1], c.uv2[i], &mut cuts);
            cuts.sort_by(f64::total_cmp);
            cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-10);
            let uv =
                |x: &[[f64; 2]], t: f64| [0, 1].map(|j| x[i - 1][j] + (x[i][j] - x[i - 1][j]) * t);
            for w in cuts.windows(2) {
                let mid = (w[0] + w[1]) * 0.5;
                let [u, v] = uv(&c.uv1, mid);
                let [r, s] = uv(&c.uv2, mid);
                if !a.contains_uv(u, v) || !b.contains_uv(r, s) {
                    clipped = true;
                    if !run.points_3d.is_empty() {
                        result.push(std::mem::replace(&mut run, empty()))
                    }
                    continue;
                }
                for &t in &w[usize::from(!run.points_3d.is_empty())..] {
                    run.uv1.push(uv(&c.uv1, t));
                    run.uv2.push(uv(&c.uv2, t));
                    run.points_3d.push(
                        Vec3d::from(c.points_3d[i - 1])
                            .lerp(c.points_3d[i].into(), t)
                            .into(),
                    );
                }
            }
        }
        if !run.points_3d.is_empty() {
            run.is_closed = c.is_closed && !clipped;
            result.push(run)
        }
    }
    result
}

fn prefixed(src: &BRepSolid, prefix: &str) -> BRepSolid {
    let mut s = src.clone();
    for f in &mut s.faces {
        let path = format!(
            "{prefix}.{}",
            f.path
                .strip_prefix(&format!("{}.", src.name))
                .unwrap_or(&f.path)
        );
        rename(f, path);
    }
    s
}
fn add_face(dst: &mut BRepSolid, mut f: BRepFace) {
    f.id = dst.faces.len() as u32;
    dst.faces.push(f);
}
fn planar(s: &BRepSolid) -> bool {
    s.faces
        .iter()
        .all(|f| matches!(f.surface, Surface::Plane { .. }) && f.loops.len() == 1)
        && s.edges.iter().all(|e| matches!(e.curve, EdgeCurve::Line))
}

fn convex(s: &BRepSolid) -> Result<Vec<(Vec3, Vec3)>, String> {
    let ps = s
        .faces
        .iter()
        .map(|f| plane(&f.surface))
        .collect::<Result<Vec<_>, _>>()?;
    if !planar(s)
        || ps
            .iter()
            .any(|(p, n)| s.vertices.iter().any(|v| v.pos.sub(*p).dot(*n) > EPS))
    {
        return Err("#SOLID! requires convex planar stock".into());
    }
    Ok(ps)
}

fn split_polygon(poly: &[Vec3], o: Vec3, n: Vec3) -> Vec<Vec<Vec3>> {
    let mut a = vec![];
    let mut b = vec![];
    for (i, &p) in poly.iter().enumerate() {
        let q = poly[(i + 1) % poly.len()];
        let u = p.sub(o).dot(n);
        let v = q.sub(o).dot(n);
        if u >= -EPS {
            a.push(p)
        }
        if u <= EPS {
            b.push(p)
        }
        if (u > EPS && v < -EPS) || (u < -EPS && v > EPS) {
            let hit = p.add(q.sub(p).scale(u / (u - v)));
            a.push(hit);
            b.push(hit);
        }
    }
    if a.len() < 3 || b.len() < 3 || a == b {
        vec![poly.to_vec()]
    } else {
        vec![a, b]
    }
}

// Ray parity against planar convex loops. Resolve hits on a shared edge
// once, using the signed half-space test for ambiguous grazing rays.
fn inside(s: &BRepSolid, p: Vec3) -> bool {
    let ray = Vec3::new(1., 0.463, 0.271);
    let mut hits = 0;
    for f in &s.faces {
        let (o, n) = plane(&f.surface).unwrap();
        if ray.dot(n).abs() < EPS {
            continue;
        }
        let t = o.sub(p).dot(n) / ray.dot(n);
        if t <= 0. {
            continue;
        }
        let hit = p.add(ray.scale(t));
        let poly = ring(s, &f.loops[0]);
        let mut edge = false;
        if poly.iter().enumerate().all(|(i, &a)| {
            let d = poly[(i + 1) % poly.len()].sub(a).cross(hit.sub(a)).dot(n);
            edge |= d.abs() < EPS;
            d >= -EPS
        }) {
            if edge {
                return s.faces.iter().all(|f| {
                    let (o, n) = plane(&f.surface).unwrap();
                    p.sub(o).dot(n) <= EPS
                });
            }
            hits += 1
        }
    }
    hits % 2 == 1
}
fn planes_boolean(a: &BRepSolid, b: &BRepSolid, op: BooleanOp) -> Result<BRepSolid, String> {
    let mut dst = empty_like(a, &a.name);
    let mut stitch = Stitch::default();
    for (s, other, right) in [(a, b, false), (b, a, true)] {
        let ps = convex(other)?;
        for f in &s.faces {
            let (_, n) = plane(&f.surface)?;
            let mut pieces = vec![ring(s, &f.loops[0])];
            for &(o, m) in &ps {
                pieces = pieces
                    .into_iter()
                    .flat_map(|p| split_polygon(&p, o, m))
                    .collect();
            }
            let split = pieces.len() > 1;
            for (i, mut p) in pieces.into_iter().enumerate() {
                let q = p
                    .iter()
                    .copied()
                    .fold(Vec3::ZERO, Vec3::add)
                    .scale(1. / p.len() as f32);
                let on = ps
                    .iter()
                    .all(|(o, m)| q.sub(*o).dot(*m) <= EPS)
                    .then(|| ps.iter().find(|(o, m)| q.sub(*o).dot(*m).abs() < EPS))
                    .flatten();
                let keep = if let Some((_, m)) = on {
                    !right && ((n.dot(*m) > 0.) != (op == BooleanOp::Subtract))
                } else {
                    inside(other, q)
                        == (op == BooleanOp::Intersect || right && op == BooleanOp::Subtract)
                };
                if !keep {
                    continue;
                }
                let mut piece = f.clone();
                if split {
                    rename(&mut piece, format!("{}#split_{i}", f.path));
                    piece.lineage.split_index = i as u32;
                }
                if right && op == BooleanOp::Subtract {
                    invert(&mut piece)?;
                    p.reverse()
                }
                let ids = p
                    .into_iter()
                    .map(|q| stitch.vertex(&mut dst, q))
                    .collect::<Vec<_>>();
                piece.loops[0].coedges = ids
                    .iter()
                    .enumerate()
                    .map(|(i, &id)| stitch.line(&mut dst, id, ids[(i + 1) % ids.len()]))
                    .collect();
                add_face(&mut dst, piece);
            }
        }
    }
    Ok(dst)
}

fn circle(s: &mut BRepSolid, center: Vec3, axis: Vec3, radius: f32) -> u32 {
    let u_axis = basis(axis);
    let v = s.add_vertex(center.add(u_axis.scale(radius)));
    s.add_edge(
        v,
        v,
        EdgeCurve::Circle {
            center,
            axis,
            u_axis,
            radius,
            full_circle: true,
            sweep_rad: std::f32::consts::TAU,
        },
    )
}
fn single(edge_id: u32, reversed: bool, is_outer: bool) -> FaceLoop {
    FaceLoop {
        coedges: vec![CoEdge { edge_id, reversed }],
        is_outer,
    }
}

struct Axial<'a> {
    side: &'a BRepFace,
    caps: [&'a BRepFace; 2],
    axis: Vec3,
    origin: Vec3,
    h: f32,
    r: f32,
    slope: f32,
}
impl<'a> Axial<'a> {
    fn get(s: &'a BRepSolid) -> Option<Self> {
        if s.faces.len() != 3 {
            return None;
        }
        let side = s
            .faces
            .iter()
            .find(|f| !matches!(f.surface, Surface::Plane { .. }))?;
        let (origin, axis, r, slope) = match side.surface {
            Surface::Cylinder {
                origin,
                axis,
                radius,
                inward: false,
            } => (origin, axis.normalize(), radius, 0.),
            Surface::Cone {
                origin,
                axis,
                r_bottom,
                r_top,
                height,
                inward: false,
            } => (
                origin,
                axis.normalize(),
                r_bottom,
                (r_top - r_bottom) / height,
            ),
            _ => return None,
        };
        let cap = |sign: f32| {
            s.faces
                .iter()
                .find(|f| plane(&f.surface).is_ok_and(|(_, n)| n.dot(axis) * sign > 1. - 1e-6))
        };
        let caps = [cap(-1.)?, cap(1.)?];
        let h = plane(&caps[1].surface).ok()?.0.sub(origin).dot(axis);
        if plane(&caps[0].surface).ok()?.0.sub(origin).dot(axis).abs() > EPS || h <= EPS {
            return None;
        }
        Some(Self {
            side,
            caps,
            axis,
            origin,
            h,
            r,
            slope,
        })
    }
    fn radius(&self, z: f32) -> f32 {
        self.r + z * self.slope
    }
    fn at(&self, z: f32) -> Vec3 {
        self.origin.add(self.axis.scale(z))
    }
}

/// Trim an axial tool at the stock's support planes, handling through and
/// blind cuts, bosses, and intersections without tessellating either input.
fn axial_stock(s: &BRepSolid, b: &Axial<'_>, op: BooleanOp) -> Result<BRepSolid, String> {
    let ps = convex(s)?;
    let mut lo = f32::NEG_INFINITY;
    let mut hi = f32::INFINITY;
    let mut ends = [0; 2];
    for (i, &(p, n)) in ps.iter().enumerate() {
        let d = n.dot(b.axis);
        if d.abs() < EPS {
            continue;
        }
        let z = p.sub(b.origin).dot(n) / d;
        if d < 0. && z > lo {
            lo = z;
            ends[0] = i
        }
        if d > 0. && z < hi {
            hi = z;
            ends[1] = i
        }
    }
    for (i, &(p, n)) in ps.iter().enumerate() {
        if ends.contains(&i) {
            if n.cross(b.axis).len() > EPS {
                return Err("#SOLID! oblique stock cap requires ellipse trims".into());
            }
        } else {
            for z in [0., b.h] {
                if b.at(z).sub(p).dot(n) + b.radius(z) * n.cross(b.axis).len() >= -EPS {
                    return Err("#SOLID! tool crosses a lateral stock edge".into());
                }
            }
        }
    }
    let (l, h) = (lo.max(0.), hi.min(b.h));
    if h - l <= EPS {
        return Err("#SOLID! no axial overlap".into());
    }
    let mut dst = if op == BooleanOp::Intersect {
        empty_like(s, &s.name)
    } else {
        s.clone()
    };
    let spans = match op {
        BooleanOp::Union => vec![(0., l), (h, b.h)],
        _ => vec![(l, h)],
    };
    for (i, (z0, z1)) in spans.into_iter().enumerate() {
        if z1 - z0 <= EPS {
            continue;
        }
        let mut wall = b.side.clone();
        wall.loops.clear();
        let cut = op == BooleanOp::Subtract;
        if let Surface::Cone {
            origin,
            r_bottom,
            r_top,
            height,
            ..
        } = &mut wall.surface
        {
            *origin = b.at(z0);
            *r_bottom = b.radius(z0);
            *r_top = b.radius(z1);
            *height = z1 - z0;
        }
        if cut {
            invert(&mut wall)?;
            let prefix = wall.path.split('.').next().unwrap().to_string();
            rename(&mut wall, format!("{prefix}.bore_wall"));
            wall.lineage.role = "bore_wall".into();
        }
        if op == BooleanOp::Union && l > EPS && h < b.h - EPS {
            rename(&mut wall, format!("{}#split_{i}", b.side.path));
            wall.lineage.split_index = i as u32;
        }
        for (end, z) in [z0, z1].into_iter().enumerate() {
            let edge = circle(&mut dst, b.at(z), b.axis, b.radius(z));
            let rev = (end == 1) ^ cut;
            wall.loops.push(single(edge, rev, true));
            let stock = if (z - lo).abs() < EPS {
                Some(ends[0])
            } else if (z - hi).abs() < EPS {
                Some(ends[1])
            } else {
                None
            };
            if let Some(idx) = stock
                && op != BooleanOp::Intersect
            {
                dst.faces[idx].loops.push(single(edge, !rev, false));
            } else {
                let mut cap = stock.map_or(b.caps[end], |j| &s.faces[j]).clone();
                if cut {
                    invert(&mut cap)?
                }
                cap.loops = vec![single(edge, !rev, true)];
                add_face(&mut dst, cap)
            }
        }
        add_face(&mut dst, wall);
    }
    Ok(dst)
}

// Construct a circular display span through three exact points, in f64
// to retain the sagitta near the ends of nearly straight branches.
fn span(trim: &CylinderTrim) -> Result<EdgeCurve, String> {
    let a = trim.eval(0.);
    let b = trim.eval(0.5);
    let c = trim.eval(1.);
    let x = b.sub(a);
    let y = c.sub(a);
    let n = x.cross(y);
    if n.len_sq() < 1e-25 {
        return Err("#SOLID! degenerate cylinder trim".into());
    }
    let center = a.add(
        y.cross(n)
            .scale(x.len_sq())
            .add(n.cross(x).scale(y.len_sq()))
            .scale(0.5 / n.len_sq()),
    );
    let u = a.sub(center);
    let v = c.sub(center);
    let sweep_rad = u.cross(v).len().atan2(u.dot(v)) as f32;
    Ok(EdgeCurve::Circle {
        center: center.into(),
        axis: n.normalize().into(),
        u_axis: u.normalize().into(),
        radius: u.len() as f32,
        full_circle: false,
        sweep_rad,
    })
}

fn cross_bore(
    src: &BRepSolid,
    a: &Axial<'_>,
    b: &Axial<'_>,
    trims: &mut BTreeMap<u32, CylinderTrim>,
) -> Result<BRepSolid, String> {
    let branches = cylinder_branches(&a.side.surface, &b.side.surface)?;
    if branches.is_empty() {
        return Err("#SOLID! cylinders do not intersect".into());
    }
    let mut dst = empty_like(src, &src.name);
    let mut stitch = Stitch::default();
    const N: usize = 16;
    // A native cylindrical cell pairs the two rails by endpoint distance.
    // On skew cylinders a diagonal may be shorter than either ruling.
    // Find the finest common partition with unambiguous rail pairing.
    let stations: Vec<_> = (0..=N)
        .map(|i| {
            branches
                .iter()
                .map(|b| b.eval(i as f64 / N as f64))
                .collect::<Vec<_>>()
        })
        .collect();
    let mut paths = vec![Vec::<usize>::new(); N + 1];
    paths[0].push(0);
    for j in 1..=N {
        for i in 0..j {
            if paths[i].is_empty() || paths[i].len() < paths[j].len() || j - i > N / 2 {
                continue;
            }
            let (p, q) = (&stations[i], &stations[j]);
            if [(0, 2), (1, 3), (0, 1), (2, 3)].iter().all(|&(a, b)| {
                p[a].dist(p[b]).min(q[a].dist(q[b])) < p[a].dist(q[b]).min(q[a].dist(p[b]))
            }) {
                paths[j] = paths[i].clone();
                paths[j].push(j);
            }
        }
    }
    if paths[N].is_empty() {
        return Err("#SOLID! native arcs cannot represent this skew trim".into());
    }
    for (i, interval) in paths[N].windows(2).enumerate() {
        let mut arcs = vec![];
        for branch in &branches {
            let mut trim = branch.clone();
            trim.range = [interval[0] as f64 / N as f64, interval[1] as f64 / N as f64];
            for t in [0., 0.5, 1.] {
                let p = Vec3::from(trim.eval(t));
                for tool in [a, b] {
                    let z = p.sub(tool.origin).dot(tool.axis);
                    if z < -EPS || z > tool.h + EPS {
                        return Err("#SOLID! end cap clips cylinder branch".into());
                    }
                }
            }
            let p = stitch.vertex(&mut dst, trim.eval(0.).into());
            let q = stitch.vertex(&mut dst, trim.eval(1.).into());
            let id = dst.add_edge(p, q, span(&trim)?);
            arcs.push((p, q, id));
            trims.insert(id, trim);
        }
        // Each cylindrical patch holds one square-root sign fixed. Both
        // operands reference the very same trim edges with opposite senses.
        for (k, (tool, l, r)) in [(a, 0, 2), (a, 1, 3), (b, 0, 1), (b, 2, 3)]
            .into_iter()
            .enumerate()
        {
            let (p, q, e) = arcs[l];
            let (x, y, g) = arcs[r];
            let mut ces = vec![CoEdge {
                edge_id: e,
                reversed: false,
            }];
            if q != y {
                ces.push(stitch.line(&mut dst, q, y))
            }
            ces.push(CoEdge {
                edge_id: g,
                reversed: true,
            });
            if x != p {
                ces.push(stitch.line(&mut dst, x, p))
            }
            let mid = |edge| Vec3::from(trims[&edge].eval(0.5));
            let d = mid(e).sub(tool.origin);
            let normal = d.sub(tool.axis.scale(d.dot(tool.axis)));
            let along = dst.vertices[q as usize]
                .pos
                .sub(dst.vertices[p as usize].pos);
            let mut lp = FaceLoop {
                coedges: ces,
                is_outer: true,
            };
            if along.cross(mid(g).sub(mid(e))).dot(normal) < 0. {
                reverse(&mut lp)
            }
            // The native cylinder renderer pairs arcs by closest endpoint.
            // Start at the narrow end so the ruled grid doesn't twist.
            let pos = |v: u32| dst.vertices[v as usize].pos;
            let narrow_first = pos(p).sub(pos(x)).len_sq() <= pos(q).sub(pos(y)).len_sq();
            let j = lp
                .coedges
                .iter()
                .position(|&c| (c.edge_id == e || c.edge_id == g) && c.reversed != narrow_first)
                .unwrap();
            lp.coedges.rotate_left(j);
            let mut face = tool.side.clone();
            let index = i * 2 + k % 2;
            rename(&mut face, format!("{}#split_{index}", tool.side.path));
            face.lineage.split_index = index as u32;
            face.loops = vec![lp];
            add_face(&mut dst, face);
        }
    }
    Ok(dst)
}

fn ball(s: &BRepSolid) -> Option<(Vec3, f32)> {
    if s.faces.len() != 2 || s.faces[0].surface != s.faces[1].surface {
        return None;
    }
    match s.faces[0].surface {
        Surface::Sphere { center, radius } => Some((center, radius)),
        _ => None,
    }
}

fn sphere_stock(s: &BRepSolid, b: &BRepSolid, op: BooleanOp) -> Result<BRepSolid, String> {
    let (center, r) = ball(b).unwrap();
    let mut crossed = None;
    for (i, (o, n)) in convex(s)?.into_iter().enumerate() {
        let d = center.sub(o).dot(n);
        if d >= r {
            return independent(s, b, op);
        }
        if d > -r + EPS && crossed.replace((i, n, d)).is_some() {
            return Err("#SOLID! sphere crosses multiple stock planes".into());
        }
    }
    let Some((i, n, d)) = crossed else {
        return match op {
            BooleanOp::Union => Ok(s.clone()),
            BooleanOp::Intersect => Ok(b.clone()),
            _ => Err("#SOLID! inward sphere requires oriented spherical faces".into()),
        };
    };
    if op == BooleanOp::Subtract {
        return Err("#SOLID! inward spherical cap is unsupported".into());
    }
    let hemi = op == BooleanOp::Union;
    let mut dst = if hemi {
        s.clone()
    } else {
        empty_like(s, &s.name)
    };
    let edge = circle(&mut dst, center.sub(n.scale(d)), n, (r * r - d * d).sqrt());
    if hemi {
        dst.faces[i].loops.push(single(edge, true, false));
    } else {
        let mut cap = s.faces[i].clone();
        cap.loops = vec![single(edge, false, true)];
        add_face(&mut dst, cap)
    }
    let mut f = b.faces[usize::from((n.z < 0.) == hemi)].clone();
    f.loops = vec![single(edge, !hemi, true)];
    add_face(&mut dst, f);
    Ok(dst)
}

// A torus cut through its equator has two independent circular seams.
// The central disk remains part of the stock for a union.
fn torus_stock(s: &BRepSolid, b: &BRepSolid, op: BooleanOp) -> Result<BRepSolid, String> {
    let Surface::Torus {
        center,
        axis,
        major_r,
        minor_r,
    } = b.faces[0].surface
    else {
        unreachable!()
    };
    if b.faces.len() != 2 || b.faces[1].surface != b.faces[0].surface || op == BooleanOp::Subtract {
        return Err("#SOLID! expected a full outward torus".into());
    }
    let mut cap = None;
    for (i, (o, n)) in convex(s)?.into_iter().enumerate() {
        let d = center.sub(o).dot(n);
        let sin = axis.cross(n).len();
        if sin < EPS && d.abs() < EPS {
            cap = Some((i, n))
        } else if d + major_r * sin + minor_r >= -EPS {
            return Err("#SOLID! expected only an equatorial torus cut".into());
        }
    }
    let union = op == BooleanOp::Union;
    let Some((i, n)) = cap else {
        return Ok(if union { s.clone() } else { b.clone() });
    };
    let mut dst = if union {
        s.clone()
    } else {
        empty_like(s, &s.name)
    };
    let outer = circle(&mut dst, center, n, major_r + minor_r);
    let inner = circle(&mut dst, center, n, major_r - minor_r);
    let mut disk = s.faces[i].clone();
    if union {
        dst.faces[i].loops.push(single(outer, true, false));
        disk.loops = vec![single(inner, false, true)];
        rename(&mut disk, format!("{}#split_1", s.faces[i].path));
        disk.lineage.split_index = 1;
    } else {
        disk.loops = vec![single(outer, false, true), single(inner, true, false)];
    }
    add_face(&mut dst, disk);
    let mut f = b.faces[usize::from((n.dot(axis) < 0.) == union)].clone();
    f.surface = Surface::Torus {
        center,
        axis: n,
        major_r,
        minor_r,
    };
    f.loops = vec![single(outer, !union, true), single(inner, union, false)];
    add_face(&mut dst, f);
    Ok(dst)
}

fn independent(a: &BRepSolid, b: &BRepSolid, op: BooleanOp) -> Result<BRepSolid, String> {
    let mut dst = a.clone();
    match op {
        BooleanOp::Union => append(&mut dst, b),
        BooleanOp::Subtract => (),
        BooleanOp::Intersect => return Err("#SOLID! empty intersection".into()),
    }
    Ok(dst)
}

/// Construct boundary cells directly on source supports. No mesh boolean
/// fallback. The volume is a chord-tolerance estimate, not symbolic integration.
pub fn exact_brep_boolean(
    left: &BRepSolid,
    right: &BRepSolid,
    op: BooleanOp,
    name: &str,
) -> Result<ExactBooleanReport, String> {
    checked(left)?;
    checked(right)?;
    let a = &prefixed(left, "a");
    let b = &prefixed(right, "b");
    let mut extended_trims = BTreeMap::new();
    let mut solid = if !a.bounds().intersects(&b.bounds()) {
        independent(a, b, op)?
    } else if planar(a) && planar(b) {
        planes_boolean(a, b, op)?
    } else if let (Some(x), Some(y)) = (Axial::get(a), Axial::get(b))
        && op == BooleanOp::Intersect
    {
        cross_bore(a, &x, &y, &mut extended_trims)?
    } else if planar(a)
        && let Some(tool) = Axial::get(b)
    {
        axial_stock(a, &tool, op)?
    } else if op != BooleanOp::Subtract
        && planar(b)
        && let Some(tool) = Axial::get(a)
    {
        axial_stock(b, &tool, op)?
    } else if planar(a) && matches!(b.faces[0].surface, Surface::Torus { .. }) {
        torus_stock(a, b, op)?
    } else if op != BooleanOp::Subtract
        && planar(b)
        && matches!(a.faces[0].surface, Surface::Torus { .. })
    {
        torus_stock(b, a, op)?
    } else if planar(a) && ball(b).is_some() {
        sphere_stock(a, b, op)?
    } else if op != BooleanOp::Subtract && planar(b) && ball(a).is_some() {
        sphere_stock(b, a, op)?
    } else {
        return Err("#SOLID! unsupported exact trim arrangement".into());
    };
    solid.name = name.into();
    let topology = checked(&solid)?;
    let mesh = boolean_mesh(&solid, &extended_trims, 0.005)?;
    if !mesh.watertight {
        return Err("#SOLID! curved seam failed fine tessellation".into());
    }
    let volume_mm3 = mesh.parts[0].volume_mm3;

    Ok(ExactBooleanReport {
        analytic_face_count: solid.faces.len(),
        solid,
        mesh,
        watertight: topology.watertight,
        open_edges: topology.open_edges,
        volume_mm3,
        volume_delta_mm3: volume_mm3 - left.tessellate(0.005).parts[0].volume_mm3,
        extended_trims,
    })
}
