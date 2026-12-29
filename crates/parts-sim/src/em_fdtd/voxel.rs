//! Triangle scan conversion in CAD millimetres. Cast rays normal to each
//! coordinate plane at the projected centres of tangential Yee edges.
//! Quantize intersections onto the nearest sheet, retaining thin conductors.
use super::{Material, Point, Vector, YeeGrid};
use parts_geom::{PartKind, SceneMesh};
use parts_lang::PartDoc;
use std::collections::BTreeMap;

impl Material {
    /// Nominal isotropic RF values for screening. Skin depth is unresolved
    /// on a CAD-scale grid, so good conductors are replaced by PEC sheets.
    pub fn from_label(label: &str) -> Option<Self> {
        let s = label.to_ascii_lowercase();
        let token = |name: &str| {
            s.split(|c: char| !c.is_ascii_alphanumeric())
                .any(|word| word == name)
        };
        let contains = |names: &[&str]| names.iter().any(|name| s.contains(name));
        let eps_r =
            if token("pec") || contains(&["copper", "aluminum", "aluminium", "steel", "6061"]) {
                return Some(Self::Pec);
            } else if contains(&["fr-4", "fr4", "pcb"]) {
                4.4
            } else if contains(&["petg"]) {
                3.
            } else if token("pla") {
                2.7
            } else if contains(&["pa12-cf", "pa12cf", "pa12"]) {
                3.5
            } else if token("air") || contains(&["vacuum", "free space"]) {
                1.
            } else {
                return None;
            };
        Some(Self::Medium {
            eps_r,
            sigma_s_m: 0.,
        })
    }
}

type Triangle = [Vector; 3];

fn rasterize(
    grid: &mut YeeGrid,
    triangles: &[Triangle],
    material: Material,
    n: usize,
    a: usize,
) -> bool {
    let b = 3 - a - n;
    let mut rays: BTreeMap<(usize, usize), Vec<f64>> = BTreeMap::new();
    for &[o, p, q] in triangles {
        let ux = p[a] - o[a];
        let uy = p[b] - o[b];
        let vx = q[a] - o[a];
        let vy = q[b] - o[b];
        let det = ux * vy - uy * vx;
        if det.abs() < 1e-14 {
            continue;
        }
        let range = |k: usize| {
            let lo = o[k].min(p[k]).min(q[k]).floor() as usize;
            let hi = o[k].max(p[k]).max(q[k]).ceil() as usize;
            lo..=hi.min(grid.cells[k])
        };
        for u in range(a) {
            for v in range(b) {
                // Small asymmetric displacement avoids grazing shared edges.
                let x = u as f64 + 0.50000013 - o[a];
                let y = v as f64 + 0.00000017 - o[b];
                let r = (x * vy - y * vx) / det;
                let s = (ux * y - uy * x) / det;
                if r >= 0. && s >= 0. && r + s <= 1. {
                    let h = o[n] + r * (p[n] - o[n]) + s * (q[n] - o[n]);
                    rays.entry((u, v)).or_default().push(h);
                }
            }
        }
    }
    let mut unpaired = false;
    for ((u, v), mut hits) in rays {
        hits.sort_by(f64::total_cmp);
        hits.dedup_by(|x, y| (*x - *y).abs() < 1e-8);
        let mut edge = [0; 3];
        edge[a] = u;
        edge[b] = v;
        // An open surface supplies sheets only. Avoid filling a spurious
        // volume extending from an unmatched crossing into free space.
        let chunk = if hits.len() % 2 == 0 {
            2
        } else {
            unpaired = true;
            1
        };
        for pair in hits.chunks(chunk) {
            for h in pair[0].round() as usize..=pair[pair.len() - 1].round() as usize {
                edge[n] = h;
                if !grid.is_pec(edge, a) {
                    grid.set_edge(edge, a, material);
                }
            }
        }
    }
    unpaired
}

/// Map the scene into a preallocated grid. Grid node (0,0,0) is origin_mm.
/// Returns warnings for unknown materials and unresolved surface crossings.
pub fn voxelize_scene(
    grid: &mut YeeGrid,
    doc: &PartDoc,
    mesh: &SceneMesh,
    origin_mm: Vector,
) -> Result<Vec<String>, String> {
    let mut diagnostics = vec![];
    if !mesh.indices.len().is_multiple_of(3) || mesh.indices.is_empty() {
        return Err("#SOLID! Missing or incomplete triangle list".into());
    }
    let mut groups: BTreeMap<u32, Vec<Triangle>> = BTreeMap::new();
    for t in mesh.indices.as_chunks::<3>().0 {
        let mut tri = [[0.; 3]; 3];
        let mut part_id = None;
        for (p, &index) in tri.iter_mut().zip(t) {
            let vertex = mesh
                .vertices
                .get(index as usize)
                .ok_or("#REF! Invalid triangle index")?;
            if part_id
                .replace(vertex.part_id)
                .is_some_and(|id| id != vertex.part_id)
            {
                return Err("#REF! Mixed part IDs in triangle".into());
            }
            for k in 0..3 {
                p[k] = (vertex.pos[k] as f64 - origin_mm[k]) / (1000. * grid.dx[k]);
                if !(0.0..=grid.cells[k] as f64).contains(&p[k]) {
                    return Err("#REF! Scene outside Yee grid".into());
                }
            }
        }
        groups.entry(part_id.unwrap()).or_default().push(tri);
    }
    for (id, triangles) in groups {
        let Some(part) = mesh.parts.iter().find(|p| p.part_id == id) else {
            return Err(format!("#REF! No scene part for vertex ID {id}"));
        };
        let material = Material::from_label(&part.material)
            .or_else(|| Material::from_label(&part.name))
            .or_else(|| Material::from_label(&part.label))
            .or_else(|| {
                if matches!(part.kind, PartKind::Printed) && part.material.is_empty() {
                    Material::from_label(&doc.material)
                } else {
                    None
                }
            });
        let Some(material) = material else {
            diagnostics.push(format!(
                "#APPROX! {} material '{}' modeled as air",
                part.name, part.material
            ));
            continue;
        };
        let mut open = false;
        for n in 0..3 {
            for a in [(n + 1) % 3, (n + 2) % 3] {
                open |= rasterize(grid, &triangles, material, n, a);
            }
        }
        if open {
            diagnostics.push(format!(
                "#APPROX! {} has unpaired scan intersections, using sheets on those rays",
                part.name
            ));
        }
    }
    Ok(diagnostics)
}

pub(super) fn nearest(pos: [f32; 3], origin: Vector, step: f64) -> Point {
    std::array::from_fn(|k| ((pos[k] as f64 - origin[k]) / step).round() as usize)
}
