#![forbid(unsafe_code)]
//! Single-impression tooling. All coordinates and lengths are in model mm.
pub mod blocks;
pub mod cooling;
pub mod draft;
pub mod fill;
pub mod parting;
pub use blocks::*;
pub use cooling::*;
pub use draft::*;
pub use fill::*;
pub use parting::*;

use parts_geom::{Aabb, PartKind, SceneMesh, Vec3};

fn component(scene: &SceneMesh, id: Option<u32>) -> Result<SceneMesh, String> {
    let part = scene
        .parts
        .iter()
        .filter(|p| id.map_or(matches!(p.kind, PartKind::Printed), |i| p.part_id == i))
        .max_by(|a, b| a.volume_mm3.total_cmp(&b.volume_mm3))
        .ok_or("#REF! no mold component")?;
    if !part.watertight {
        return Err("#SOLID! mold component must be closed".into());
    }
    let mut mesh = SceneMesh {
        name: part.name.clone(),
        bounds: part.bounds,
        parts: vec![part.clone()],
        watertight: true,
        total_mass_g: part.mass_g,
        ..Default::default()
    };
    mesh.faces = scene
        .faces
        .iter()
        .filter(|f| f.part_id == part.part_id)
        .cloned()
        .collect();
    for tri in scene.indices.as_chunks::<3>().0 {
        if scene.vertices[tri[0] as usize].part_id == part.part_id {
            for &i in tri {
                mesh.indices.push(mesh.vertices.len() as u32);
                mesh.vertices.push(scene.vertices[i as usize]);
            }
        }
    }
    if mesh.indices.is_empty() {
        return Err("#SOLID! missing triangles".into());
    }
    Ok(mesh)
}

fn triangles(m: &SceneMesh) -> impl Iterator<Item = (u32, [Vec3; 3], Vec3)> + '_ {
    m.indices.as_chunks::<3>().0.iter().filter_map(|t| {
        let p = t.map(|i| Vec3::from_array(m.vertices[i as usize].pos));
        let cross = p[1].sub(p[0]).cross(p[2].sub(p[0]));
        (cross.len() > 1e-8).then_some((m.vertices[t[0] as usize].face_id, p, cross))
    })
}

#[derive(Clone, Copy)]
struct Frame(Vec3, Vec3, Vec3);
impl Frame {
    fn new(z: Vec3) -> Self {
        let x = if z.y.abs() < 0.9 { Vec3::Y } else { Vec3::Z }
            .cross(z)
            .normalize();
        Self(x, z.cross(x), z)
    }
    fn local(self, p: Vec3) -> Vec3 {
        Vec3::new(p.dot(self.0), p.dot(self.1), p.dot(self.2))
    }
    fn world(self, p: Vec3) -> Vec3 {
        self.0
            .scale(p.x)
            .add(self.1.scale(p.y))
            .add(self.2.scale(p.z))
    }
    fn bounds(self, m: &SceneMesh) -> Aabb {
        let mut b = Aabb::EMPTY;
        for v in &m.vertices {
            b.include_point(self.local(Vec3::from_array(v.pos)))
        }
        b
    }
}
