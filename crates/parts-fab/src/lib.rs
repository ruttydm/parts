#![forbid(unsafe_code)]

use parts_geom::{Aabb, PartKind, SceneMesh, Vec3};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

const PLATE_XY_MM: [f32; 2] = [256.0, 256.0];
const PLATE_Z_MM: f32 = 256.0;
const PETG_EUR_PER_KG: f32 = 22.0;
const EFFECTIVE_INFILL_FACTOR: f32 = 0.65; // 4 perimeters + 40% gyroid infill

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BomRow {
    pub part_name: String,
    pub kind: String,
    pub spec: String,
    pub qty: u32,
    pub mass_g: f32,
    pub est_cost_eur: f32,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SliceSegment {
    pub a: [f32; 2],
    pub b: [f32; 2],
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LayerPreview {
    pub layer_index: usize,
    pub total_layers: usize,
    pub z_mm: f32,
    pub contour_count: usize,
    pub overhang_segments: usize,
    pub segments: Vec<SliceSegment>,
    pub bounds_xy: [f32; 4],
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FabReport {
    pub plate_mm: [f32; 2],
    pub used_xy_mm: [f32; 2],
    pub fits_plate: bool,
    pub total_layers: usize,
    pub layer_height_mm: f32,
    pub print_mass_g: f32,
    pub print_time_min: u32,
    pub filament_cost_eur: f32,
    pub bought_cost_eur: f32,
    pub total_cost_eur: f32,
    pub bom: Vec<BomRow>,
    pub active_layer: LayerPreview,
}

pub fn plan_build(doc: &PartDoc, mesh: &SceneMesh, layer_frac: f32) -> FabReport {
    let layer_h = doc.layer_mm.max(0.05);

    let printed_part_ids: HashSet<u32> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .map(|p| p.part_id)
        .collect();
    let slice_all = printed_part_ids.is_empty();

    let mut printed_bounds = Aabb::EMPTY;
    let mut printed_vol_mm3 = 0.0_f32;
    let mut print_mass_g = 0.0_f32;
    let mut bom = Vec::new();

    for p in &mesh.parts {
        if slice_all || printed_part_ids.contains(&p.part_id) {
            printed_bounds.include_aabb(p.bounds);
            printed_vol_mm3 += p.volume_mm3;
            let eff_mass = p.mass_g * EFFECTIVE_INFILL_FACTOR;
            print_mass_g += eff_mass;
            let part_cost = (eff_mass / 1000.0) * PETG_EUR_PER_KG;
            bom.push(BomRow {
                part_name: p.label.clone(),
                kind: "Printed".into(),
                spec: format!("{} · {:.2} mm", p.material, layer_h),
                qty: 1,
                mass_g: eff_mass,
                est_cost_eur: part_cost,
            });
        }
    }

    if !printed_bounds.is_valid() {
        printed_bounds = mesh.bounds;
    }

    let size = printed_bounds.size();
    let used_xy_mm = [size.x, size.y];
    let fits_plate = used_xy_mm[0] <= PLATE_XY_MM[0]
        && used_xy_mm[1] <= PLATE_XY_MM[1]
        && size.z <= PLATE_Z_MM;

    let z_min = if printed_bounds.is_valid() {
        printed_bounds.min.z
    } else {
        0.0
    };
    let z_max = if printed_bounds.is_valid() {
        printed_bounds.max.z
    } else {
        layer_h
    };
    let z_span = (z_max - z_min).max(layer_h);
    let total_layers = (z_span / layer_h).ceil().max(1.0) as usize;

    let frac = layer_frac.clamp(0.02, 0.98);
    let raw_z = z_min + frac * z_span;
    let layer_index = (((raw_z - z_min) / layer_h).floor() as usize).min(total_layers - 1);
    // Mid-layer slice height + 0.13 micron perturbation to avoid landing exactly on horizontal faces
    let z_mm = (z_min + (layer_index as f32 + 0.5) * layer_h)
        .clamp(z_min + 0.01, (z_max - 0.01).max(z_min + 0.01))
        + 1.3e-4;

    let active_layer = slice_mesh_at_z(
        mesh,
        &printed_part_ids,
        slice_all,
        z_mm,
        layer_index,
        total_layers,
    );

    // Realistic P1S print time: ~600 mm^3/min PETG volumetric rate + 2.5s/layer travel + 5 min prep
    let extruded_mm3 = printed_vol_mm3 * EFFECTIVE_INFILL_FACTOR;
    let extrude_min = extruded_mm3 / 600.0;
    let layer_overhead_min = (total_layers as f32 * 2.5) / 60.0;
    let print_time_min = if extruded_mm3 > 1.0 {
        (extrude_min + layer_overhead_min + 5.0).round() as u32
    } else {
        0
    };

    let filament_cost_eur = (print_mass_g / 1000.0) * PETG_EUR_PER_KG;

    // Bought hardware BOM rows (matched to bought mesh parts for accurate mass)
    let mut bought_cost_eur = 0.0_f32;
    for sku in &doc.bought {
        let matched_mass: f32 = mesh
            .parts
            .iter()
            .filter(|p| matches!(&p.kind, PartKind::Bought { sku: s } if s == &sku.sku))
            .map(|p| p.mass_g)
            .sum();
        let row_cost = sku.unit_cost_eur * sku.qty as f32;
        bought_cost_eur += row_cost;
        bom.push(BomRow {
            part_name: sku.label.clone(),
            kind: "Bought".into(),
            spec: sku.sku.clone(),
            qty: sku.qty,
            mass_g: matched_mass,
            est_cost_eur: row_cost,
        });
    }

    let total_cost_eur = filament_cost_eur + bought_cost_eur;

    FabReport {
        plate_mm: PLATE_XY_MM,
        used_xy_mm,
        fits_plate,
        total_layers,
        layer_height_mm: layer_h,
        print_mass_g,
        print_time_min,
        filament_cost_eur,
        bought_cost_eur,
        total_cost_eur,
        bom,
        active_layer,
    }
}

fn slice_mesh_at_z(
    mesh: &SceneMesh,
    printed_ids: &HashSet<u32>,
    slice_all: bool,
    z_mm: f32,
    layer_index: usize,
    total_layers: usize,
) -> LayerPreview {
    let mut segments = Vec::new();
    let mut overhang_segments = 0usize;
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if !slice_all && !printed_ids.contains(&v0.part_id) {
            continue;
        }
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];

        let p = [
            Vec3::from_array(v0.pos),
            Vec3::from_array(v1.pos),
            Vec3::from_array(v2.pos),
        ];
        let d = [p[0].z - z_mm, p[1].z - z_mm, p[2].z - z_mm];

        let above = [d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0];
        if (above[0] && above[1] && above[2]) || (!above[0] && !above[1] && !above[2]) {
            continue;
        }

        let mut hits = [[0.0_f32; 2]; 2];
        let mut h_count = 0usize;
        for (ia, ib) in [(0, 1), (1, 2), (2, 0)] {
            if above[ia] != above[ib] && h_count < 2 {
                let denom = d[ia] - d[ib];
                if denom.abs() > 1e-9 {
                    let t = (d[ia] / denom).clamp(0.0, 1.0);
                    let x = p[ia].x + (p[ib].x - p[ia].x) * t;
                    let y = p[ia].y + (p[ib].y - p[ia].y) * t;
                    hits[h_count] = [x, y];
                    h_count += 1;
                }
            }
        }
        if h_count == 2 {
            let dx = hits[1][0] - hits[0][0];
            let dy = hits[1][1] - hits[0][1];
            if dx * dx + dy * dy > 1e-8 {
                for pt in hits {
                    min_x = min_x.min(pt[0]);
                    min_y = min_y.min(pt[1]);
                    max_x = max_x.max(pt[0]);
                    max_y = max_y.max(pt[1]);
                }
                let max_ov = v0
                    .overhang_deg
                    .max(v1.overhang_deg)
                    .max(v2.overhang_deg);
                if max_ov > 45.0 {
                    overhang_segments += 1;
                }
                segments.push(SliceSegment {
                    a: hits[0],
                    b: hits[1],
                });
            }
        }
    }

    let contour_count = count_connected_contours(&segments);
    let bounds_xy = if segments.is_empty() {
        [0.0; 4]
    } else {
        [min_x, min_y, max_x, max_y]
    };

    LayerPreview {
        layer_index,
        total_layers,
        z_mm,
        contour_count,
        overhang_segments,
        segments,
        bounds_xy,
    }
}

fn count_connected_contours(segments: &[SliceSegment]) -> usize {
    if segments.is_empty() {
        return 0;
    }
    let quant = |p: [f32; 2]| -> (i64, i64) {
        ((p[0] as f64 * 100.0).round() as i64, (p[1] as f64 * 100.0).round() as i64)
    };

    let mut id_map: HashMap<(i64, i64), usize> = HashMap::new();
    let mut parent: Vec<usize> = Vec::new();

    let find = |parent: &mut Vec<usize>, mut x: usize| -> usize {
        while parent[x] != x {
            let p = parent[x];
            parent[x] = parent[p];
            x = p;
        }
        x
    };

    for seg in segments {
        let ka = quant(seg.a);
        let kb = quant(seg.b);
        let ia = *id_map.entry(ka).or_insert_with(|| {
            let id = parent.len();
            parent.push(id);
            id
        });
        let ib = *id_map.entry(kb).or_insert_with(|| {
            let id = parent.len();
            parent.push(id);
            id
        });
        let ra = find(&mut parent, ia);
        let rb = find(&mut parent, ib);
        if ra != rb {
            parent[rb] = ra;
        }
    }

    let mut roots = HashSet::new();
    for i in 0..parent.len() {
        roots.insert(find(&mut parent, i));
    }
    roots.len()
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts_lang::{
        build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
    };
    use std::collections::BTreeMap;

    #[test]
    fn bearing_block_slices_clean_contours_and_bom() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        // Slice through base flange (low z ~ 4 mm): outer perimeter + 2 bolt holes = 3 contours!
        let flange = plan_build(&doc, &mesh, 0.08);
        assert!(flange.fits_plate);
        assert!(flange.total_layers > 200);
        assert!(flange.print_mass_g > 10.0);
        assert!(flange.print_time_min >= 15);
        assert!(flange.filament_cost_eur > 0.1);
        assert!(flange.bought_cost_eur > 2.0);
        assert!((flange.total_cost_eur - (flange.filament_cost_eur + flange.bought_cost_eur)).abs() < 1e-4);
        assert_eq!(flange.bom.len(), 3); // 1 printed housing + 2 bought SKU lines
        assert!(!flange.active_layer.segments.is_empty());
        assert_eq!(
            flange.active_layer.contour_count, 3,
            "flange slice at z={:.2} should have 1 outer + 2 bolt hole contours",
            flange.active_layer.z_mm
        );

        // Slice through bearing bore centerline (~z = 32 mm, ~66% of 48 mm height): 2 side legs!
        let bore_mid = plan_build(&doc, &mesh, 0.66);
        assert!(!bore_mid.active_layer.segments.is_empty());
        assert_eq!(
            bore_mid.active_layer.contour_count, 2,
            "bore mid-slice at z={:.2} should have 2 tower side contours",
            bore_mid.active_layer.z_mm
        );

        // Slice near top crown of horizontal bearing bore (~z = 42.5 mm, ~88% height): detects overhang segments!
        let crown = plan_build(&doc, &mesh, 0.88);
        assert!(!crown.active_layer.segments.is_empty());
        assert!(
            crown.active_layer.overhang_segments > 0,
            "horizontal bore crown at z={:.2} should report overhang segments",
            crown.active_layer.z_mm
        );
    }

    #[test]
    fn cable_clip_slices_non_empty_contours() {
        let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let rep = plan_build(&doc, &mesh, 0.50);
        assert!(rep.fits_plate);
        assert!(!rep.active_layer.segments.is_empty());
        assert!(rep.active_layer.contour_count >= 1);
        assert!(rep.bom.len() >= 4); // 2 printed + 2 bought
    }
}
