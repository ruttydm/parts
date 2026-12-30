//! Indexed triangular boundary shared by the three compilers.
use crate::{
    Aabb, DiffTag, FaceMeta, PartInstance, PartKind, SceneMesh, SurfaceKind, Vec3, Vertex,
};
use std::collections::{HashMap, HashSet};

#[derive(Default)]
pub(super) struct Surface {
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl Surface {
    pub fn quad(&mut self, [a, b, c, d]: [u32; 4]) {
        self.triangles.extend([[a, b, c], [a, c, d]]);
    }

    /// Rectilinear CSG on exact feature planes. Only emit solid/void interfaces.
    pub fn grid(planes: [&[f64]; 3], solid: impl Fn([usize; 3]) -> bool) -> Self {
        let mut out = Self::default();
        let mut ids = HashMap::new();
        let dims = planes.map(|p| p.len() - 1);
        for x in 0..dims[0] {
            for y in 0..dims[1] {
                for z in 0..dims[2] {
                    let cell = [x, y, z];
                    if !solid(cell) {
                        continue;
                    }
                    for d in 0..3 {
                        for side in 0..=1 {
                            let mut neighbor = cell;
                            neighbor[d] = (cell[d] + 2 * side).wrapping_sub(1);
                            if neighbor[d] < dims[d] && solid(neighbor) {
                                continue;
                            }
                            let mut face = [[0, 0], [1, 0], [1, 1], [0, 1]].map(|[a, b]| {
                                let mut p = cell;
                                p[d] += side;
                                p[(d + 1) % 3] += a;
                                p[(d + 2) % 3] += b;
                                *ids.entry(p).or_insert_with(|| {
                                    let v = std::array::from_fn(|i| planes[i][p[i]] as f32);
                                    out.points.push(Vec3::from_array(v));
                                    out.points.len() as u32 - 1
                                })
                            });
                            if side == 0 {
                                face.reverse();
                            }
                            out.quad(face);
                        }
                    }
                }
            }
        }
        out
    }

    pub fn finish(self, name: &str, density_g_cm3: f64) -> Result<SceneMesh, String> {
        let mut directed = HashSet::with_capacity(self.triangles.len() * 3);
        let mut bounds = Aabb::EMPTY;
        let mut normals = vec![Vec3::ZERO; self.points.len()];
        let mut volume = 0.;
        let mut area = 0.;
        let mut centroid = Vec3::ZERO;
        let mut overhang = 0.0_f32;
        for &[a, b, c] in &self.triangles {
            for e in [(a, b), (b, c), (c, a)] {
                if !directed.insert(e) {
                    return Err("#SOLID! duplicate directed edge".into());
                }
            }
            let [p, q, r] = [a, b, c].map(|i| self.points[i as usize]);
            let cross = q.sub(p).cross(r.sub(p));
            let size = cross.len();
            if !size.is_finite() || size <= 0. {
                return Err("#SOLID! degenerate boundary triangle".into());
            }
            for i in [a, b, c] {
                normals[i as usize] = normals[i as usize].add(cross);
            }
            let center = p.add(q).add(r).scale(1. / 3.);
            overhang = overhang.max(crate::builder::tri_overhang_deg(cross.normalize(), center));
            area += size * 0.5;
            centroid = centroid.add(center.scale(size * 0.5));
            let [[x, y, z], [u, v, w], [i, j, k]] = [p, q, r].map(|p| p.to_array().map(f64::from));
            volume += (x * (v * k - w * j) + y * (w * i - u * k) + z * (u * j - v * i)) / 6.;
        }
        if directed.iter().any(|&(a, b)| !directed.contains(&(b, a))) {
            return Err("#SOLID! open lattice boundary".into());
        }
        let mass_g = (volume * density_g_cm3 / 1000.) as f32;
        super::positive(&[volume as f32 as f64, mass_g as f64, area as f64])?;
        let color = [0.35, 0.68, 0.79];
        let vertices = self
            .points
            .into_iter()
            .zip(normals)
            .map(|(p, n)| {
                bounds.include_point(p);
                let normal = n.normalize();
                Vertex {
                    pos: p.to_array(),
                    normal: normal.to_array(),
                    color,
                    face_id: 1,
                    part_id: 0,
                    overhang_deg: crate::builder::tri_overhang_deg(normal, p),
                    diff_tag: 0.,
                }
            })
            .collect();
        Ok(SceneMesh {
            name: name.into(),
            vertices,
            indices: self.triangles.into_flattened(),
            bounds,
            total_mass_g: mass_g,
            watertight: true,
            edges: vec![],
            parts: vec![PartInstance {
                part_id: 0,
                name: name.into(),
                label: name.into(),
                material: "homogeneous solid".into(),
                kind: PartKind::Printed,
                color,
                explode_dir: Vec3::ZERO,
                mass_g,
                volume_mm3: volume as f32,
                bounds,
                watertight: true,
                visible: true,
            }],
            faces: vec![FaceMeta {
                face_id: 1,
                path: format!("{name}.boundary"),
                part_id: 0,
                part_name: name.into(),
                kind: SurfaceKind::Freeform,
                area_mm2: area,
                centroid: centroid.scale(1. / area),
                normal: Vec3::ZERO,
                overhang_deg: overhang,
                min_wall_mm: None,
                color,
                is_bought: false,
                diff: DiffTag::Unchanged,
            }],
        })
    }
}
