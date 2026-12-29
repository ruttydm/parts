//! Holder checks at discrete poses, excluding the cutting flutes. A machine,
//! fixture and swept cutter verification is still required before machining.
use super::FiveAxisPoint;
use parts_geom::{Aabb, MeshBvh, SceneMesh, Vec3};
use serde::Serialize;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct HolderStage {
    pub start_mm: f32,
    pub end_mm: f32,
    pub start_radius_mm: f32,
    pub end_radius_mm: f32,
}
#[derive(Clone, Debug, Serialize)]
pub struct SpindleHolderEnvelope {
    pub stages: Vec<HolderStage>,
}
impl Default for SpindleHolderEnvelope {
    fn default() -> Self {
        // Long-reach shank, ER32 nut, taper and HSK-A63 spindle nose.
        Self {
            stages: [
                (28., 38., 3., 4.),
                (38., 55., 21., 21.),
                (55., 82., 21., 31.5),
                (82., 125., 40., 40.),
            ]
            .map(
                |(start_mm, end_mm, start_radius_mm, end_radius_mm)| HolderStage {
                    start_mm,
                    end_mm,
                    start_radius_mm,
                    end_radius_mm,
                },
            )
            .to_vec(),
        }
    }
}
impl SpindleHolderEnvelope {
    pub(super) fn valid(&self) -> bool {
        !self.stages.is_empty()
            && self.stages.iter().all(|s| {
                s.start_mm >= 0.
                    && s.end_mm > s.start_mm
                    && s.start_radius_mm > 0.
                    && s.end_radius_mm > 0.
                    && (s.end_mm + s.start_radius_mm + s.end_radius_mm).is_finite()
            })
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct HolderCollision {
    pub pose_index: usize,
    pub stage: usize,
    pub diagnostic: String,
}

pub(super) struct Checker {
    pub tree: MeshBvh,
    triangles: Vec<[Vec3; 3]>,
}
impl Checker {
    pub fn new(mesh: &SceneMesh, part: Option<u32>) -> Self {
        // Match MeshBvh's triangle order and degenerate tolerance.
        let triangles = mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|t| part.is_none_or(|id| mesh.vertices[t[0] as usize].part_id == id))
            .map(|t| t.map(|i| Vec3::from_array(mesh.vertices[i as usize].pos)))
            .filter(|[a, b, c]| b.sub(*a).cross(c.sub(*a)).len() >= 1e-8)
            .collect();
        let tree = part.map_or_else(
            || MeshBvh::from_scene(mesh),
            |id| MeshBvh::from_part(mesh, id),
        );
        Self { tree, triangles }
    }
    pub fn hit(&self, tip: Vec3, axis: Vec3, holder: &SpindleHolderEnvelope) -> Option<usize> {
        holder.stages.iter().position(|s| {
            let a = tip.add(axis.scale(s.start_mm));
            let b = tip.add(axis.scale(s.end_mm));
            let r = s.start_radius_mm.max(s.end_radius_mm);
            let pad = Vec3::new(1., 1., 1.).scale(r);
            let bounds = Aabb {
                min: a.min(b).sub(pad),
                max: a.max(b).add(pad),
            };
            if !bounds.intersects(&self.tree.bounds()) {
                return false;
            }
            if self.tree.point_inside(a)
                || self
                    .tree
                    .ray_cast(tip, axis, s.start_mm, s.end_mm)
                    .is_some()
            {
                return true;
            }
            self.tree
                .query_aabb(bounds)
                .into_iter()
                .any(|i| intersects(self.triangles[i].map(|p| p.sub(tip)), axis, s))
        })
    }
}
// Clip triangle against both end planes. With an axis crossing already
// handled by ray casting, contact must occur on a clipped edge.
fn intersects(tri: [Vec3; 3], axis: Vec3, s: &HolderStage) -> bool {
    let mut poly = tri.to_vec();
    for (z, sign) in [(s.start_mm, 1.), (s.end_mm, -1.)] {
        let mut next = Vec::new();
        for i in 0..poly.len() {
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            let da = sign * (a.dot(axis) - z);
            let db = sign * (b.dot(axis) - z);
            if da >= 0. {
                next.push(a)
            }
            if (da >= 0.) != (db >= 0.) {
                next.push(a.add(b.sub(a).scale(da / (da - db))))
            }
        }
        poly = next;
    }
    let slope = (s.end_radius_mm - s.start_radius_mm) / (s.end_mm - s.start_mm);
    (0..poly.len()).any(|i| {
        let a = poly[i];
        let v = poly[(i + 1) % poly.len()].sub(a);
        let az = a.dot(axis);
        let vz = v.dot(axis);
        let r = s.start_radius_mm + slope * (az - s.start_mm);
        let dr = slope * vz;
        let x = a.sub(axis.scale(az));
        let d = v.sub(axis.scale(vz));
        let q = d.len_sq() - dr * dr;
        let t = if q > 0. {
            ((r * dr - x.dot(d)) / q).clamp(0., 1.)
        } else {
            0.
        };
        x.len_sq() <= r * r || x.add(d.scale(t)).len_sq() <= (r + t * dr).powi(2)
    })
}
pub fn check_5axis_holder_collisions(
    mesh: &SceneMesh,
    points: &[FiveAxisPoint],
    holder: &SpindleHolderEnvelope,
) -> Result<Vec<HolderCollision>, String> {
    let check = Checker::new(mesh, None);
    if !holder.valid() || check.tree.is_empty() {
        return Err("#REF! invalid holder or empty collision scene".into());
    }
    let mut hits = vec![];
    for (pose_index, p) in points.iter().enumerate() {
        if !p.tip.len().is_finite()
            || !p.axis.len().is_finite()
            || (p.axis.len() - 1.).abs() > 0.0001
        {
            return Err("#REF! invalid tool pose".into());
        }
        if let Some(stage) = check.hit(p.tip, p.axis, holder) {
            hits.push(HolderCollision {
                pose_index,
                stage,
                diagnostic: format!("#COLLISION! holder stage {stage} at pose {pose_index}"),
            })
        }
    }
    Ok(hits)
}
