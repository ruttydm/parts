//! Narrow phase for capsule and surface queries. Distances are in scene millimetres.
use parts_geom::{Aabb, MeshBvh, SceneMesh, Vec3};

type Triangle = [Vec3; 3];

pub(crate) struct Body {
    tree: MeshBvh,
    triangles: Vec<Triangle>,
    pub area: f64,
}

fn bounds(points: &[Vec3], padding: f32) -> Aabb {
    let mut b = Aabb::EMPTY;
    for &p in points {
        b.include_point(p);
    }
    let r = Vec3::new(padding, padding, padding);
    Aabb {
        min: b.min.sub(r),
        max: b.max.add(r),
    }
}

impl Body {
    pub fn new(mesh: &SceneMesh, id: u32) -> Option<Self> {
        // MeshBvh::query_aabb returns source triangle indices after degenerate removal,
        // independent of tree traversal order. Keep a parallel array of coordinates.
        let mut triangles = Vec::new();
        let mut area = 0.;
        for tri in mesh.indices.as_chunks::<3>().0 {
            if mesh.vertices[tri[0] as usize].part_id != id {
                continue;
            }
            let [a, b, c] = tri.map(|i| Vec3::from_array(mesh.vertices[i as usize].pos));
            let twice = b.sub(a).cross(c.sub(a)).len();
            if twice < 1e-8 {
                continue;
            }
            area += f64::from(twice) * 0.5;
            triangles.push([a, b, c]);
        }
        if !area.is_finite() || triangles.is_empty() {
            return None;
        }
        let tree = MeshBvh::from_part(mesh, id);
        (tree.tri_count() == triangles.len()).then_some(Self {
            tree,
            triangles,
            area,
        })
    }

    pub fn blocks(&self, a: Vec3, b: Vec3, radius: f32) -> bool {
        self.tree
            .query_aabb(bounds(&[a, b], radius))
            .into_iter()
            .any(|i| segment_triangle(a, b, self.triangles[i]) < (radius - 1e-5).powi(2))
    }

    /// Nearest surface separation, clipped to the query distance.
    pub fn gap(&self, other: &Self, limit: f32) -> f32 {
        if self.triangles.len() < other.triangles.len() {
            return other.gap(self, limit);
        }
        if !bounds(&[other.tree.bounds().min, other.tree.bounds().max], limit)
            .intersects(&self.tree.bounds())
        {
            return limit;
        }
        let mut best = limit * limit;
        for &t in &other.triangles {
            for i in self.tree.query_aabb(bounds(&t, best.sqrt())) {
                let q = self.triangles[i];
                for j in 0..3 {
                    best = best
                        .min(segment_triangle(t[j], t[(j + 1) % 3], q))
                        .min(segment_triangle(q[j], q[(j + 1) % 3], t));
                    if best == 0. {
                        return 0.;
                    }
                }
            }
        }
        best.sqrt()
    }
}

// Squared distance between finite segments, including parallel and zero-length cases.
fn edge_edge(p: Vec3, q: Vec3, a: Vec3, b: Vec3) -> f32 {
    let u = q.sub(p);
    let v = b.sub(a);
    let w = p.sub(a);
    let uu = u.len_sq();
    let vv = v.len_sq();
    let uv = u.dot(v);
    let uw = u.dot(w);
    let vw = v.dot(w);
    let det = uu * vv - uv * uv;
    let mut s = if det > 0. {
        ((uv * vw - vv * uw) / det).clamp(0., 1.)
    } else {
        0.
    };
    let t = if vv > 0. {
        ((uv * s + vw) / vv).clamp(0., 1.)
    } else {
        0.
    };
    if uu > 0. {
        s = ((uv * t - uw) / uu).clamp(0., 1.);
    }
    w.add(u.scale(s)).sub(v.scale(t)).len_sq()
}

fn segment_triangle(p: Vec3, q: Vec3, t: Triangle) -> f32 {
    let [a, b, c] = t;
    let n = b.sub(a).cross(c.sub(a)).normalize();
    let inside = |x: Vec3| {
        (0..3).all(|i| {
            let v = t[i];
            t[(i + 1) % 3].sub(v).cross(x.sub(v)).dot(n) >= 0.
        })
    };
    let d = p.sub(a).dot(n);
    let e = q.sub(a).dot(n);
    if d * e <= 0. && d != e && inside(p.add(q.sub(p).scale(d / (d - e)))) {
        return 0.;
    }
    let mut best = f32::INFINITY;
    if inside(p) {
        best = d * d;
    }
    if inside(q) {
        best = best.min(e * e);
    }
    for i in 0..3 {
        best = best.min(edge_edge(p, q, t[i], t[(i + 1) % 3]));
    }
    best
}
