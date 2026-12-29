use super::{PartingLine, component, parting::hidden, triangles};
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use serde::Serialize;
use std::collections::BTreeMap;
#[derive(Clone, Debug, Serialize)]
pub struct UndercutRegion {
    pub face_id: u32,
    pub point: Vec3,
    pub area_mm2: f32,
    pub slide_direction: Vec3,
}
#[derive(Clone, Debug, Serialize)]
pub struct MoldDraftAudit {
    pub min_draft_deg: f32,
    pub face_draft_deg: BTreeMap<u32, f32>,
    pub undercuts: Vec<UndercutRegion>,
    pub min_wall_mm: f32,
    pub max_wall_mm: f32,
    pub wall_ratio: f32,
    pub diagnostics: Vec<String>,
}
pub fn audit_moldability(
    scene: &SceneMesh,
    line: &PartingLine,
    min_draft_deg: f32,
) -> Result<MoldDraftAudit, String> {
    if !(0.0..90.).contains(&min_draft_deg) {
        return Err("#DRAFT! invalid requested draft".into());
    }
    let m = component(scene, Some(line.part_id))?;
    let tree = MeshBvh::from_scene(&m);
    let mut faces = BTreeMap::<u32, f32>::new();
    let mut regions = BTreeMap::new();
    let mut walls = vec![];
    let mut diagnostics = vec![];
    for (id, p, cross) in triangles(&m) {
        let n = cross.normalize();
        let d = n.dot(line.pull);
        let angle = d.abs().min(1.).asin().to_degrees();
        faces
            .entry(id)
            .and_modify(|v| *v = v.min(angle))
            .or_insert(angle);
        let center = p[0].add(p[1]).add(p[2]).scale(1. / 3.);
        if hidden(&tree, center, n, line.pull) {
            let side = n.sub(line.pull.scale(d));
            let slide_direction = if side.len() > 1e-5 {
                side.normalize()
            } else {
                super::Frame::new(line.pull).0
            };
            regions
                .entry(id)
                .or_insert(UndercutRegion {
                    face_id: id,
                    point: center,
                    area_mm2: 0.,
                    slide_direction,
                })
                .area_mm2 += 0.5 * cross.len();
        }
        // Shortest chord in three orthogonal directions plus the inward face normal.
        let point = center.sub(n.scale(0.001));
        let mut thickness = f32::INFINITY;
        for axis in [n, Vec3::X, Vec3::Y, Vec3::Z] {
            if let (Some(a), Some(b)) = (
                tree.ray_cast(point, axis, 0.00001, f32::INFINITY),
                tree.ray_cast(point, axis.scale(-1.), 0.00001, f32::INFINITY),
            ) {
                thickness = thickness.min(a.t + b.t);
            }
        }
        if thickness.is_finite() {
            walls.push(thickness)
        }
    }
    for (&id, &a) in &faces {
        if a < min_draft_deg {
            diagnostics.push(format!(
                "#DRAFT! face {id} has {a:.2} deg, needs {min_draft_deg:.2}"
            ))
        }
    }
    if !regions.is_empty() {
        diagnostics.push("#UNDERCUT! side action or lifter required".into())
    }
    if walls.is_empty() {
        return Err("#WALL! no measurable wall chords".into());
    }
    let min = walls.iter().copied().fold(f32::INFINITY, f32::min);
    let max = walls.iter().copied().fold(0., f32::max);
    if max / min > 2.5 {
        diagnostics.push("#SINK! wall ratio exceeds 2.5".into())
    }
    Ok(MoldDraftAudit {
        min_draft_deg,
        face_draft_deg: faces,
        undercuts: regions.into_values().collect(),
        min_wall_mm: min,
        max_wall_mm: max,
        wall_ratio: max / min,
        diagnostics,
    })
}
