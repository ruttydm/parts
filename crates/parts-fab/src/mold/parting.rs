//! Mesh silhouettes and pull visibility. Parallel facets belong to the core
//! for silhouette tracing. A planar shutoff may differ from a stepped silhouette.
use super::{Frame, component, triangles};
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Clone, Debug, Serialize)]
pub struct PartingLine {
    pub part_id: u32,
    pub pull: Vec3,
    /// Plane equation dot(p,pull) = offset_mm.
    pub offset_mm: f32,
    /// Longest projected contour first. Each repeats its starting vertex.
    pub loops: Vec<Vec<Vec3>>,
    pub undercut_area_mm2: f32,
    pub projected_area_mm2: f32,
    pub nonplanar: bool,
}

type Key = [i64; 3];
fn key(p: Vec3) -> Key {
    p.to_array().map(|x| (x * 10000.).round() as i64)
}

pub(super) fn hidden(tree: &MeshBvh, p: Vec3, n: Vec3, pull: Vec3) -> bool {
    let d = n.dot(pull);
    d.abs() > 1e-5
        && tree
            .ray_cast(
                p.add(n.scale(0.0002)),
                pull.scale(d.signum()),
                0.0001,
                f32::INFINITY,
            )
            .is_some()
}

fn analyze(mesh: &SceneMesh, tree: &MeshBvh, pull: Vec3) -> Result<(f32, PartingLine), String> {
    let frame = Frame::new(pull);
    let b = frame.bounds(mesh);
    let mut edges = BTreeMap::new();
    let mut area = 0.;
    let mut under = 0.;
    let mut facing = vec![];
    for (_, p, cross) in triangles(mesh) {
        let n = cross.normalize();
        let center = p[0].add(p[1]).add(p[2]).scale(1. / 3.);
        if hidden(tree, center, n, pull) {
            under += cross.len() * 0.5
        }
        if n.dot(pull).abs() > 1e-5 {
            facing.push((center.dot(pull), cross.dot(pull) * 0.5));
        }
        if n.dot(pull) <= 1e-5 {
            continue;
        }
        area += cross.dot(pull) * 0.5;
        for i in 0..3 {
            let (a, b) = (p[i], p[(i + 1) % 3]);
            let (ka, kb) = (key(a), key(b));
            if ka != kb && edges.remove(&(kb, ka)).is_none() {
                edges.insert((ka, kb), (a, b));
            }
        }
    }
    let mut loops = vec![];
    while let Some(((start, mut k), (a, b))) = edges.pop_first() {
        let mut line = vec![a, b];
        while k != start {
            let Some((&edge, _)) = edges.range((k, [i64::MIN; 3])..=(k, [i64::MAX; 3])).next()
            else {
                return Err("#SOLID! open parting contour".into());
            };
            let (_, end) = edges.remove(&edge).unwrap();
            line.push(end);
            k = edge.1;
        }
        *line.last_mut().unwrap() = a;
        loops.push(line);
    }
    if loops.is_empty() {
        return Err("#SOLID! missing silhouette".into());
    }
    let perimeter =
        |l: &Vec<Vec3>| -> f32 { l.windows(2).map(|p| p[1].sub(p[0]).cross(pull).len()).sum() };
    loops.sort_by(|a, b| perimeter(b).total_cmp(&perimeter(a)));
    let heights = loops[0].iter().map(|p| p.dot(pull));
    let min = heights.clone().fold(f32::INFINITY, f32::min);
    let max = heights.fold(f32::NEG_INFINITY, f32::max);
    // Vertical walls allow the shutoff to slide. Avoid coplanar caps.
    let offset = if min > b.max.z - 0.001 || max - min > 0.001 {
        // Balance opposing projected patches on either side. For an open
        // housing this places the split below the floor, avoiding a loose
        // island of steel inside the shell. Break ties near the middle.
        let cost = |z: f32| {
            let mismatch: f32 = facing
                .iter()
                .filter(|(h, a)| (*h - z) * *a < 0.)
                .map(|(_, a)| a.abs())
                .sum();
            mismatch + 1e-5 * area * ((z - b.center().z) / b.size().z).abs()
        };
        (1..40)
            .map(|i| b.min.z + b.size().z * i as f32 / 40.)
            .filter(|&z| !facing.iter().any(|(h, _)| (h - z).abs() < 0.0001))
            .min_by(|&a, &b| cost(a).total_cmp(&cost(b)))
            .unwrap_or(b.center().z)
    } else {
        ((min + max) * 0.5).clamp(b.min.z + 0.001 * b.size().z, b.max.z - 0.001 * b.size().z)
    };
    let complexity =
        loops.iter().map(perimeter).sum::<f32>() / area.sqrt().max(0.001) + loops.len() as f32;
    let score = under / area.max(0.001) + 0.001 * complexity;
    Ok((
        score,
        PartingLine {
            part_id: mesh.parts[0].part_id,
            pull,
            offset_mm: offset,
            loops,
            undercut_area_mm2: under,
            projected_area_mm2: area,
            nonplanar: max - min > 0.001,
        },
    ))
}

pub fn find_optimal_parting_plane(
    scene: &SceneMesh,
    pull: Option<Vec3>,
) -> Result<PartingLine, String> {
    let mesh = component(scene, None)?;
    let tree = MeshBvh::from_scene(&mesh);
    if let Some(axis) = pull {
        if !axis.len().is_finite() || axis.len() < 1e-6 {
            return Err("#REF! invalid mold pull".into());
        }
        return analyze(&mesh, &tree, axis.normalize()).map(|x| x.1);
    }
    [Vec3::Z, Vec3::Y, Vec3::X]
        .into_iter()
        .filter_map(|axis| analyze(&mesh, &tree, axis).ok())
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|x| x.1)
        .ok_or_else(|| "#SOLID! no closed parting contour".into())
}
