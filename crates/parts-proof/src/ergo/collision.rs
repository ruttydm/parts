//! Triangle narrow phase for finite cylinders and tapered tips. BVH indices
//! address nondegenerate triangles in input order (parts_geom::bvh).
use super::ErgoReport;
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, Vec3};
use std::collections::BTreeSet;

pub(super) fn socket_sku(kind: &PartKind) -> Option<String> {
    let PartKind::Bought { sku } = kind else {
        return None;
    };
    let sku = sku.to_ascii_lowercase();
    sku.strip_prefix("din912/").map(str::to_owned)
}

pub(super) struct Obstacles<'a> {
    pub mesh: &'a SceneMesh,
    bvh: MeshBvh,
    triangles: Vec<[u32; 3]>,
    screws: BTreeSet<u32>,
}

#[derive(Clone, Copy)]
pub(super) struct Hit {
    id: u32,
    vertices: [u32; 3],
}

impl Obstacles<'_> {
    pub fn new(mesh: &SceneMesh) -> Obstacles<'_> {
        let bvh = MeshBvh::from_scene(mesh);
        let triangles: Vec<_> = mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .copied()
            .filter(|t| {
                let [a, b, c] = t.map(|i| Vec3::from_array(mesh.vertices[i as usize].pos));
                b.sub(a).cross(c.sub(a)).len() >= 1e-8
            })
            .collect();
        debug_assert_eq!(triangles.len(), bvh.tri_count());
        let screws = mesh
            .parts
            .iter()
            .filter(|p| socket_sku(&p.kind).is_some())
            .map(|p| p.part_id)
            .collect();
        Obstacles {
            mesh,
            bvh,
            triangles,
            screws,
        }
    }

    pub fn name(&self, hit: Hit) -> String {
        self.mesh
            .parts
            .iter()
            .find(|p| p.part_id == hit.id)
            .map(|p| p.name.clone())
            .unwrap_or_else(|| format!("part {}", hit.id))
    }

    pub fn mark(&self, hit: Hit, r: &mut ErgoReport) {
        for i in hit.vertices {
            r.vertex_risk_01[i as usize] = 1.;
        }
    }

    pub fn travel(&self, start: Vec3) -> f32 {
        let b = self.bvh.bounds();
        b.center().sub(start).len() + b.radius() + 1.
    }

    fn find(
        &self,
        bounds: Aabb,
        include_screws: bool,
        test: impl Fn([Vec3; 3]) -> bool,
    ) -> Option<Hit> {
        for idx in self.bvh.query_aabb(bounds) {
            let vertices = self.triangles[idx];
            let id = self.mesh.vertices[vertices[0] as usize].part_id;
            if !include_screws && self.screws.contains(&id) {
                continue;
            }
            if test(vertices.map(|i| Vec3::from_array(self.mesh.vertices[i as usize].pos))) {
                return Some(Hit { id, vertices });
            }
        }
        None
    }

    /// The work plane clips away the intentional pad/board contact.
    pub fn frustum(
        &self,
        start: Vec3,
        axis: Vec3,
        length: f32,
        radii: [f32; 2],
        work_normal: Option<Vec3>,
    ) -> Option<Hit> {
        let end = start.add(axis.scale(length));
        let r = radii[0].max(radii[1]);
        let pad = Vec3::new(r, r, r);
        let bounds = Aabb {
            min: start.min(end).sub(pad),
            max: start.max(end).add(pad),
        };
        self.find(bounds, work_normal.is_some(), |tri| {
            let mut poly = tri.map(|p| p.sub(start)).to_vec();
            if let Some(n) = work_normal {
                clip(&mut poly, n, 0.001);
            }
            clip(&mut poly, axis, 0.);
            clip(&mut poly, axis.scale(-1.), -length);
            // Perspective divide by the local radius maps the clipped polygon
            // to a convex polygon and the tool to a unit disc in the normal plane.
            for p in &mut poly {
                let t = p.dot(axis);
                let radius = radii[0] + (radii[1] - radii[0]) * t / length;
                *p = p.sub(axis.scale(t)).scale(1. / radius);
            }
            intersects_disc(&poly, axis)
        })
    }

    /// Circumscribed rectangular envelope of the key arm translated outward
    /// along the socket axis. The side planes follow the actual azimuth.
    pub fn arm_lift(
        &self,
        bend: Vec3,
        axis: Vec3,
        dir: Vec3,
        length: f32,
        radius: f32,
    ) -> Option<Hit> {
        let side = axis.cross(dir);
        let tip = bend.add(dir.scale(length));
        let lift = axis.scale(self.travel(bend));
        let pad = Vec3::new(radius, radius, radius).scale(2.);
        let bounds = Aabb {
            min: bend.min(tip).add(lift.min(Vec3::ZERO)).sub(pad),
            max: bend.max(tip).add(lift.max(Vec3::ZERO)).add(pad),
        };
        self.find(bounds, false, |tri| {
            let mut poly = tri.map(|p| p.sub(bend)).to_vec();
            clip(&mut poly, axis, -radius);
            clip(&mut poly, dir, 0.);
            clip(&mut poly, dir.scale(-1.), -length);
            clip(&mut poly, side, -radius);
            clip(&mut poly, side.scale(-1.), -radius);
            !poly.is_empty()
        })
    }
}

/// Keep the portion in n·p >= offset, including intersections of long edges.
fn clip(poly: &mut Vec<Vec3>, n: Vec3, offset: f32) {
    let Some(mut prev) = poly.last().copied() else {
        return;
    };
    let mut d = prev.dot(n) - offset;
    if poly.iter().all(|p| p.dot(n) >= offset) {
        return;
    }
    let mut out = Vec::with_capacity(poly.len() + 1);
    for &p in poly.iter() {
        let e = p.dot(n) - offset;
        if (d >= 0.) != (e >= 0.) {
            out.push(prev.add(p.sub(prev).scale(d / (d - e))));
        }
        if e >= 0. {
            out.push(p);
        }
        prev = p;
        d = e;
    }
    *poly = out;
}

fn intersects_disc(poly: &[Vec3], axis: Vec3) -> bool {
    let Some(mut prev) = poly.last().copied() else {
        return false;
    };
    let (mut positive, mut negative) = (false, false);
    for &p in poly {
        let edge = p.sub(prev);
        let t = (-prev.dot(edge) / edge.len_sq().max(1e-20)).clamp(0., 1.);
        if prev.add(edge.scale(t)).len_sq() <= 1. {
            return true;
        }
        let side = prev.cross(p).dot(axis);
        positive |= side > 0.;
        negative |= side < 0.;
        prev = p;
    }
    // A wide triangle can contain the entire tool section.
    positive != negative
}
