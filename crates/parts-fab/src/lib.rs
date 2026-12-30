#![forbid(unsafe_code)]

pub mod bom;
pub mod cam;
pub mod cam5x;
pub mod dispatch;
pub mod drawing;
pub mod dxf;
pub mod gcode;
pub mod guide;
pub mod infill;
pub mod metal_fab;
pub mod mold;
pub mod oracle;
pub mod orient;
pub mod packaging;
pub mod plate;
pub mod provider;
pub mod purge;
pub mod sheet_metal;
pub mod slicer;
pub mod toolpath;
pub mod tree_support;
pub mod urdf;
pub mod warp_comp;

pub use bom::{export_bom_csv, export_bom_markdown, export_bom_toml};
pub use cam::{
    CamMove, CamMoveKind, CamOpKind, CamOperation, CamOptions, CamProgram, CamVerification,
    CncPostProcessor, CncTool, DexelGrid, StockSpec, ToolKind, aluminum_6061_tools, plan_cnc_cam,
    simulate_dexel_stock, write_cnc_gcode,
};
pub use cam5x::*;
pub use dispatch::{
    DispatchResult, PrinterTarget, build_bambu_mqtt_payload, build_moonraker_multipart_request,
    dispatch_gcode,
};
pub use drawing::{
    DrawingOptions, DrawingPaperSize, DrawingReport, ExtractedDimension, ProjectionAngle,
    export_engineering_drawing_pdf, extract_drawing_dimensions, write_engineering_drawing_pdf,
};
pub use dxf::{
    A4_LONG_MM, A4_MARGIN_MM, A4_PRINTABLE_LONG_MM, A4_PRINTABLE_SHORT_MM, A4_SHORT_MM,
    DxfVerification, PT_PER_MM, PdfOrientation, PdfTileLayout, compute_pdf_tile_layout,
    export_cut_template_pdf, export_flat_pattern_dxf, parse_and_verify_dxf, write_cut_template_pdf,
    write_flat_pattern_dxf,
};
pub use gcode::{
    PrinterFlavor, SeamStyle, SliceOptions, SlicedBuild, SupportStyle, slice_layer_preview,
    slice_model,
};
pub use guide::{
    AssemblyGuide, GuideStep, build_assembly_guide, export_guide_markdown, export_guide_pdf,
};
pub use infill::{InfillPattern, PlateStressCircle};
pub use mold::*;
pub use oracle::{GcodeOracleReport, GcodeOracleSpec, verify_gcode};
pub use orient::{
    BuildOrientation, OrientationCandidate, OrientationRecommendation, recommend_orientation,
};
pub use plate::{
    BedExclusionZone, DEFAULT_MAX_Z_MM, DEFAULT_PLATE_MM, PART_SPACING_MM, PlateLayout,
    PlatePlacement, default_bambu_p1s_exclusions, nest_printed_parts,
};
pub use provider::{
    BuildBundleManifest, PROVIDER_SCHEMA, ProviderConfig, export_build_bundle, generate_parts_lock,
    parse_providers_toml,
};
pub use purge::{
    FLUSH_WASTE_PER_SWAP_G, PURGE_TOWER_SIZE_MM, PurgeReport, assign_part_tools, detect_tool_count,
    place_purge_tower,
};
pub use sheet_metal::{
    BendDirection, DfmSeverity, FlangeEdge, FlatBendLine, FlatHole, SheetDfmFinding, SheetFlange,
    SheetHole, SheetMaterial, SheetPartSpec, SheetUnfoldReport, bend_allowance_mm,
    bend_deduction_mm, default_sheet_spec_for_scene, neutral_axis_radius_mm, outside_setback_mm,
    sheet_spec_from_decl, unfold_sheet_metal,
};
pub use slicer::{AnalyticArcCircle, SlicedLoop, SlicedPartLayer, SlicedSegment};
pub use toolpath::{
    LayerToolpath, SeamMarker, ToolpathKind, ToolpathMove, face_matches_protected,
    parse_seam_directives,
};
pub use tree_support::{TreeBranchNode, TreeSupportPlan, generate_tree_supports};
pub use urdf::{
    RigidInertia, UrdfBundleReport, UrdfJointLimit, UrdfJointSpec, UrdfJointType, UrdfLinkMesh,
    UrdfPackage, UrdfValidationReport, compute_mesh_inertia_kg_m2, export_urdf, infer_urdf_joints,
    material_density_kg_m3, part_density_kg_m3, urdf_joints_from_decls, validate_urdf,
    write_urdf_bundle,
};
pub use warp_comp::{
    ExportedRoadKind, ExportedRoadSegment, ExportedSeamPoint, ExportedToolpathField, MouseEarDisk,
    WarpCompensationPlan, WarpCompensationReport, WarpDisplacementSample,
    apply_inverse_prewarp_to_mesh, build_warp_compensation_plan, extract_toolpath_field,
    generate_anti_warp_mouse_ears, interpolate_warp_idw, mouse_ears_to_gcode,
};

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
    let mut slice_printed_ids: HashSet<u32> = HashSet::new();
    let mut printed_vol_mm3 = 0.0_f32;
    let mut print_mass_g = 0.0_f32;
    let mut fab_metal_cost_eur = 0.0_f32;
    let mut bom = Vec::new();

    for p in &mesh.parts {
        if slice_all || printed_part_ids.contains(&p.part_id) {
            let mat_l = p.material.to_ascii_lowercase();
            let name_l = p.name.to_ascii_lowercase();
            let is_pcb = name_l.contains("pcb") || mat_l.contains("fr4") || mat_l.contains("fr-4");
            let is_sheet = !is_pcb
                && (name_l.starts_with("sheet_")
                    || mat_l.contains("sheet")
                    || mat_l.contains("5052"));
            let is_cnc = !is_pcb
                && !is_sheet
                && (name_l.starts_with("cnc_")
                    || mat_l.contains("6061")
                    || mat_l.contains("7075")
                    || mat_l.contains("aluminum")
                    || mat_l.contains("steel")
                    || mat_l.contains("brass")
                    || mat_l.contains("titanium")
                    || mat_l.contains("inconel")
                    || mat_l.contains("copper"));

            if is_pcb {
                let solid_mass = p.mass_g;
                let part_cost = 8.50;
                fab_metal_cost_eur += part_cost;
                bom.push(BomRow {
                    part_name: p.label.clone(),
                    kind: "PCB".into(),
                    spec: p.material.clone(),
                    qty: 1,
                    mass_g: solid_mass,
                    est_cost_eur: part_cost,
                });
            } else if is_cnc {
                let solid_mass = p.mass_g;
                let part_cost = 14.0 + solid_mass * 0.04;
                fab_metal_cost_eur += part_cost;
                bom.push(BomRow {
                    part_name: p.label.clone(),
                    kind: "CNC".into(),
                    spec: p.material.clone(),
                    qty: 1,
                    mass_g: solid_mass,
                    est_cost_eur: part_cost,
                });
            } else if is_sheet {
                let solid_mass = p.mass_g;
                let part_cost = 4.5 + solid_mass * 0.03;
                fab_metal_cost_eur += part_cost;
                bom.push(BomRow {
                    part_name: p.label.clone(),
                    kind: "Sheet".into(),
                    spec: p.material.clone(),
                    qty: 1,
                    mass_g: solid_mass,
                    est_cost_eur: part_cost,
                });
            } else {
                printed_bounds.include_aabb(p.bounds);
                slice_printed_ids.insert(p.part_id);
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
    }

    let (active_slice_ids, slice_all_effective) = if !slice_printed_ids.is_empty() {
        (&slice_printed_ids, false)
    } else {
        (&printed_part_ids, slice_all)
    };

    if !printed_bounds.is_valid() {
        printed_bounds = mesh.bounds;
    }

    let size = printed_bounds.size();
    let used_xy_mm = [size.x, size.y];
    let fits_plate =
        used_xy_mm[0] <= PLATE_XY_MM[0] && used_xy_mm[1] <= PLATE_XY_MM[1] && size.z <= PLATE_Z_MM;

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
        active_slice_ids,
        slice_all_effective,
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

    let total_cost_eur = filament_cost_eur + fab_metal_cost_eur + bought_cost_eur;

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
                let max_ov = v0.overhang_deg.max(v1.overhang_deg).max(v2.overhang_deg);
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
        (
            (p[0] as f64 * 100.0).round() as i64,
            (p[1] as f64 * 100.0).round() as i64,
        )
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
    use parts_geom::{PartInstance, SurfaceKind, Vertex};
    use parts_lang::{
        build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
        sample_electronics_enclosure_source,
    };
    use std::collections::BTreeMap;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::thread;
    use std::time::{Instant, SystemTime, UNIX_EPOCH};

    fn tmp_dir(tag: &str) -> std::path::PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("parts_fab_test_{nanos}_{tag}"))
    }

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
        assert!(
            (flange.total_cost_eur - (flange.filament_cost_eur + flange.bought_cost_eur)).abs()
                < 1e-4
        );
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

    #[test]
    fn direct_brep_slicer_bearing_block_arcs_compensation_seams_supports_and_oracle() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let mut opts = SliceOptions::for_doc(&doc);
        opts.protected_seam_faces = vec!["housing.front".into()];
        opts.infill_pattern = InfillPattern::Gyroid;
        opts.infill_density = 0.20;
        opts.supports = true;

        let build = slice_model(&doc, &mesh, &opts);
        assert!(
            build.oracle.passed,
            "bearing-block G-code oracle failed: {:?}",
            build.oracle.errors
        );
        assert!(build.total_layers > 200);
        assert_eq!(build.plates.len(), 1);
        assert!(build.plates[0].fits);
        assert!(build.total_mass_g > 5.0);
        assert!(build.est_print_time_sec > 200.0);

        // Native G2/G3 arcs emitted on vertical M4 mounting bores with < 5 µm accuracy!
        assert!(
            build.oracle.g2_g3_arcs > 50,
            "expected native G2/G3 arcs on M4 bolt bores, got {}",
            build.oracle.g2_g3_arcs
        );
        assert!(
            build.oracle.max_arc_error_mm < 0.005,
            "arc error {} mm exceeded 5 µm",
            build.oracle.max_arc_error_mm
        );
        assert_eq!(build.oracle.bed_bounds_violations, 0);
        assert_eq!(build.oracle.exclusion_zone_violations, 0);
        assert_eq!(build.oracle.flow_violations, 0);
        assert_eq!(build.oracle.protected_seam_violations, 0);
        assert!(build.gcode.contains("G2 "));
        assert!(build.gcode.contains("; TYPE:ANALYTIC-BORE-ARC"));
        assert!(build.gcode.contains("; TYPE:INFILL"));
        assert!(build.gcode.contains("; TYPE:SUPPORT"));

        // Every single flange layer (z < 7.8 mm) must emit native G2/G3 arcs for both M4 bolt holes!
        for l in build.layers.iter().filter(|l| l.z_mm < 7.8) {
            let bore_arcs = l
                .moves
                .iter()
                .filter(|m| m.kind == ToolpathKind::AnalyticBoreArc)
                .count();
            assert!(
                bore_arcs >= 4,
                "flange layer {} (z={:.2} mm) expected >= 4 AnalyticBoreArc moves (2 holes × 2 semicircles), got {} (total arcs={})",
                l.layer_index,
                l.z_mm,
                bore_arcs,
                l.arc_count
            );
        }

        // Verify calibrated per-bore radial compensation on lower M4 bolt bore (nominal r = 2.25 mm):
        // expected compensated toolpath radius = 2.25 + 0.40/2 + 0.14/2 = 2.52 mm!
        let bore_arc = build.layers[4]
            .moves
            .iter()
            .find(|m| m.kind == ToolpathKind::AnalyticBoreArc)
            .expect("flange layer 4 should contain AnalyticBoreArc");
        let ij = bore_arc.arc_ij.expect("AnalyticBoreArc must carry IJ");
        let emitted_r = ij[0].hypot(ij[1]);
        let expected_r = 2.25 + opts.nozzle_mm * 0.5 + opts.vertical_bore_undersize_mm * 0.5;
        assert!(
            (emitted_r - expected_r).abs() < 0.015,
            "expected calibrated bore radius {expected_r:.3} mm, got {emitted_r:.3} mm"
        );

        // Verify protected seam avoidance on tower layers (housing.tower_front must have 0 seams!)
        let tower_seams: Vec<&SeamMarker> = build
            .layers
            .iter()
            .filter(|l| l.z_mm > 12.0 && l.z_mm < 28.0)
            .flat_map(|l| l.seams.iter())
            .collect();
        assert!(!tower_seams.is_empty());
        println!(
            "[bearing-block] layers={} plates={} moves={} g2_g3_arcs={} max_arc_err={:.6}mm peak_flow={:.2}mm3/s mass={:.2}g est_time={:.1}s oracle_passed={}",
            build.total_layers,
            build.plates.len(),
            build.oracle.total_moves,
            build.oracle.g2_g3_arcs,
            build.oracle.max_arc_error_mm,
            build.oracle.peak_flow_mm3_s,
            build.total_mass_g,
            build.est_print_time_sec,
            build.oracle.passed
        );
        assert!(
            tower_seams
                .iter()
                .all(|s| !face_matches_protected(&s.face_path, &opts.protected_seam_faces)),
            "seam landed on protected housing.front face!"
        );
    }

    #[test]
    fn direct_brep_slicer_electronics_enclosure_arcs_seams_and_preview_speed() {
        let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let mut opts = SliceOptions::for_doc(&doc);
        opts.protected_seam_faces = vec!["body.outer".into()];
        opts.infill_pattern = InfillPattern::Gyroid;
        opts.infill_density = 0.20;
        opts.printer_flavor = PrinterFlavor::Klipper;

        let build = slice_model(&doc, &mesh, &opts);
        assert!(
            build.oracle.passed,
            "electronics-enclosure G-code oracle failed: {:?}",
            build.oracle.errors
        );
        // Both body and lid nested cleanly on Plate 0 avoiding exclusion zones!
        assert_eq!(build.plates.len(), 1);
        assert_eq!(build.plates[0].placements.len(), 2);
        assert!(build.plates[0].fits);
        assert!(
            build.oracle.g2_g3_arcs > 200,
            "expected hundreds of G2/G3 arcs across 4 bosses, 4 standoffs & 4 lid mounts, got {}",
            build.oracle.g2_g3_arcs
        );
        assert!(build.oracle.max_arc_error_mm < 0.005);
        assert_eq!(build.oracle.bed_bounds_violations, 0);
        assert_eq!(build.oracle.exclusion_zone_violations, 0);
        assert_eq!(build.oracle.flow_violations, 0);
        assert_eq!(build.oracle.protected_seam_violations, 0);
        assert!(build.gcode.contains("PRINT_START"));

        // Verify fast interactive single-layer preview
        let t0 = Instant::now();
        let (preview, plate, oracle) = slice_layer_preview(&doc, &mesh, 0.35, &opts);
        let elapsed_ms = t0.elapsed().as_millis();
        assert!(!preview.moves.is_empty());
        assert!(preview.arc_count > 0);
        assert!(plate.fits);
        assert!(oracle.passed, "preview oracle failed: {:?}", oracle.errors);
        println!(
            "[electronics-enclosure] layers={} plates={} placements={} moves={} g2_g3_arcs={} max_arc_err={:.6}mm peak_flow={:.2}mm3/s mass={:.2}g est_time={:.1}s preview_ms={} oracle_passed={}",
            build.total_layers,
            build.plates.len(),
            build.plates[0].placements.len(),
            build.oracle.total_moves,
            build.oracle.g2_g3_arcs,
            build.oracle.max_arc_error_mm,
            build.oracle.peak_flow_mm3_s,
            build.total_mass_g,
            build.est_print_time_sec,
            elapsed_ms,
            build.oracle.passed
        );
        assert!(
            elapsed_ms < 500,
            "single-layer preview should stay snappy, took {elapsed_ms} ms"
        );
    }

    #[test]
    fn both_gyroid_and_grid_infill_emit_valid_clipped_moves() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        for pattern in [InfillPattern::Gyroid, InfillPattern::Grid] {
            let mut opts = SliceOptions::for_doc(&doc);
            opts.infill_pattern = pattern;
            opts.infill_density = 0.25;
            opts.supports = false;

            let (layer, _plate, oracle) = slice_layer_preview(&doc, &mesh, 0.08, &opts);
            let infill_moves: usize = layer
                .moves
                .iter()
                .filter(|m| m.kind == ToolpathKind::Infill)
                .count();
            assert!(
                infill_moves > 10,
                "expected clipped infill moves for {pattern:?}, got {infill_moves}"
            );
            assert!(
                oracle.passed,
                "oracle failed for {pattern:?}: {:?}",
                oracle.errors
            );
        }
    }

    #[test]
    fn multi_plate_nesting_spills_onto_multiple_plates_and_avoids_exclusion_zones() {
        // Synthesize 6 large 105 x 105 x 20 mm printed parts that cannot fit on a single 256 x 256 plate
        let mut mesh = SceneMesh {
            name: "Multi-Plate Stress Test".into(),
            watertight: true,
            ..Default::default()
        };

        for idx in 0..6u32 {
            let min = Vec3::new(0.0, 0.0, 0.0);
            let max = Vec3::new(105.0, 105.0, 20.0);
            mesh.parts.push(PartInstance {
                part_id: idx + 1,
                name: format!("block_{idx}"),
                label: format!("Block {idx}"),
                material: "PETG".into(),
                kind: PartKind::Printed,
                color: [0.8, 0.5, 0.2],
                explode_dir: Vec3::ZERO,
                mass_g: 50.0,
                volume_mm3: 105.0 * 105.0 * 20.0,
                bounds: Aabb { min, max },
                watertight: true,
                visible: true,
            });
            mesh.faces.push(parts_geom::FaceMeta {
                face_id: idx + 1,
                path: format!("block_{idx}.side"),
                part_id: idx + 1,
                part_name: format!("block_{idx}"),
                kind: SurfaceKind::Plane,
                area_mm2: 100.0,
                centroid: Vec3::new(52.5, 52.5, 10.0),
                normal: Vec3::X,
                overhang_deg: 0.0,
                min_wall_mm: Some(5.0),
                color: [0.8, 0.5, 0.2],
                is_bought: false,
                diff: parts_geom::DiffTag::Unchanged,
            });
            // Minimal dummy vertex so part exists
            mesh.vertices.push(Vertex {
                pos: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                color: [0.8, 0.5, 0.2],
                face_id: idx + 1,
                part_id: idx + 1,
                overhang_deg: 0.0,
                diff_tag: 0.0,
            });
        }

        let ez = default_bambu_p1s_exclusions(DEFAULT_PLATE_MM);
        let plates = nest_printed_parts(&mesh, DEFAULT_PLATE_MM, DEFAULT_MAX_Z_MM, &ez);

        assert!(
            plates.len() >= 2,
            "6 blocks of 105x105 mm must spill onto at least 2 plates, got {}",
            plates.len()
        );
        let total_placed: usize = plates.iter().map(|p| p.placements.len()).sum();
        assert_eq!(total_placed, 6);

        for plate in &plates {
            assert!(plate.fits, "plate {} should fit cleanly", plate.plate_index);
            for pl in &plate.placements {
                assert!(pl.bounds_xy[0] >= 0.0 && pl.bounds_xy[2] <= DEFAULT_PLATE_MM[0]);
                assert!(pl.bounds_xy[1] >= 0.0 && pl.bounds_xy[3] <= DEFAULT_PLATE_MM[1]);
                for zone in &ez {
                    assert!(
                        !zone.intersects_aabb(
                            [pl.bounds_xy[0], pl.bounds_xy[1]],
                            [pl.bounds_xy[2], pl.bounds_xy[3]],
                            0.0
                        ),
                        "placement `{}` on plate {} overlaps exclusion zone `{}`: {:?}",
                        pl.part_name,
                        plate.plate_index,
                        zone.name,
                        pl.bounds_xy
                    );
                }
            }
        }
    }

    #[test]
    fn negative_gcode_oracle_catches_every_single_violation_class() {
        let spec = GcodeOracleSpec {
            protected_seam_faces: vec!["housing.front".into()],
            ..GcodeOracleSpec::default()
        };

        let base_valid = "\
G21
G90
M83
G28
G0 Z0.200 F1200
G0 X120.0000 Y120.0000 F21000
; SEAM: housing.tower_back X120.0000 Y120.0000
G1 X140.0000 Y120.0000 E0.66520 F6000
G2 X140.0000 Y110.0000 I0.0000 J-5.0000 E0.52245 F4800
";
        let ok_rep = verify_gcode(base_valid, &spec);
        assert!(
            ok_rep.passed,
            "baseline gcode should pass: {:?}",
            ok_rep.errors
        );
        assert_eq!(ok_rep.g2_g3_arcs, 1);

        // 1. Out-of-bounds G1 X290
        let oob = format!("{base_valid}G1 X290.0000 Y120.0000 F6000\n");
        let rep = verify_gcode(&oob, &spec);
        assert!(!rep.passed);
        assert!(rep.bed_bounds_violations >= 1);

        // 2. Exclusion-zone extruding move G1 X10 Y10 E0.5
        let ez_move = format!("{base_valid}G0 X15.0 Y15.0 F21000\nG1 X10.0 Y10.0 E0.5 F4800\n");
        let rep = verify_gcode(&ez_move, &spec);
        assert!(!rep.passed);
        assert!(rep.exclusion_zone_violations >= 1);

        // 3. Corrupted G2 arc (r_err > 0.05 mm)
        let bad_arc = format!(
            "{base_valid}G0 X130.0000 Y130.0000 F21000\nG2 X130.0000 Y120.0000 I0.0000 J-4.0000 E0.50 F4800\n"
        );
        let rep = verify_gcode(&bad_arc, &spec);
        assert!(!rep.passed);
        assert!(
            rep.max_arc_error_mm > 0.05,
            "expected large arc error, got {}",
            rep.max_arc_error_mm
        );

        // 4. Excessive volumetric flow F24000
        let fast_flow = format!("{base_valid}G1 X160.0000 Y120.0000 E0.80000 F24000\n");
        let rep = verify_gcode(&fast_flow, &spec);
        assert!(!rep.passed);
        assert!(rep.flow_violations >= 1);

        // 5. Protected seam comment
        let bad_seam = format!("{base_valid}; SEAM: housing.tower_front X130.0000 Y120.0000\n");
        let rep = verify_gcode(&bad_seam, &spec);
        assert!(!rep.passed);
        assert_eq!(rep.protected_seam_violations, 1);
    }

    #[test]
    fn klipper_moonraker_loopback_dispatch_bambu_dry_run_bom_and_bundle_roundtrip() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let fab = plan_build(&doc, &mesh, 0.5);

        // 1. BOM TOML / CSV / Markdown compilation
        let bom_toml = export_bom_toml(&fab, &doc);
        assert!(bom_toml.contains("schema = \"parts.bom/v1\""));
        assert!(bom_toml.contains("skf/608-2rs"));
        assert!(bom_toml.contains("[[items]]"));

        let bom_csv = export_bom_csv(&fab);
        assert!(bom_csv.starts_with("part_name,kind,spec,qty,mass_g,est_cost_eur\n"));
        assert!(bom_csv.contains("skf/608-2rs"));

        let bom_md = export_bom_markdown(&fab, &doc);
        assert!(bom_md.contains("# Bill of Materials"));
        assert!(bom_md.contains("| **Total** |"));

        // 2. Live loopback TcpListener test for KlipperMoonraker HTTP/1.1 multipart upload
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral loopback");
        let port = listener.local_addr().unwrap().port();
        let server_handle = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept moonraker client");
            let mut req_bytes = Vec::new();
            let mut buf = [0u8; 4096];
            loop {
                let n = stream.read(&mut buf).unwrap_or(0);
                if n == 0 {
                    break;
                }
                req_bytes.extend_from_slice(&buf[..n]);
                let s = String::from_utf8_lossy(&req_bytes);
                if s.contains("PartsFabBoundary7MA4YWxkTrZu0gW--\r\n") {
                    break;
                }
            }
            let resp = "HTTP/1.1 201 Created\r\nContent-Type: application/json\r\nContent-Length: 15\r\nConnection: close\r\n\r\n{\"result\":\"ok\"}";
            let _ = stream.write_all(resp.as_bytes());
            let _ = stream.flush();
            String::from_utf8_lossy(&req_bytes).to_string()
        });

        let sample_gcode = "; test gcode\nG21\nG90\nM83\nG1 X50 Y50 E0.1 F3000\n";
        let klipper_target = PrinterTarget::KlipperMoonraker {
            base_url: format!("http://127.0.0.1:{port}"),
            api_key: Some("test-secret-key".into()),
        };
        let res = dispatch_gcode(
            &klipper_target,
            "bearing-block.gcode",
            sample_gcode,
            true,
            false,
        )
        .expect("moonraker loopback upload should succeed");
        assert_eq!(res.target_kind, "klipper_moonraker");
        assert!(!res.dry_run);
        assert!(res.status.contains("201"));

        let captured_req = server_handle.join().expect("join loopback server");
        assert!(captured_req.starts_with("POST /server/files/upload HTTP/1.1\r\n"));
        assert!(captured_req.contains("X-Api-Key: test-secret-key\r\n"));
        assert!(captured_req.contains("name=\"print\"\r\n\r\ntrue\r\n"));
        assert!(captured_req.contains("filename=\"bearing-block.gcode\""));
        assert!(captured_req.contains("G1 X50 Y50 E0.1 F3000"));

        // 3. Bambu LAN dry-run validation (zero network I/O)
        let bambu = PrinterTarget::BambuLan {
            host: "192.168.1.42".into(),
            access_code: "12345678".into(),
            serial: "01P00A350100001".into(),
        };
        let dry = dispatch_gcode(&bambu, "bearing-block.gcode", sample_gcode, true, true)
            .expect("bambu dry-run should succeed");
        assert_eq!(dry.target_kind, "bambu_lan");
        assert!(dry.dry_run);
        assert!(
            dry.endpoint
                .contains("ftps://192.168.1.42:990/bearing-block.gcode")
        );
        assert!(dry.status.contains("project_file"));
        assert!(dry.status.contains("ftp:///bearing-block.gcode"));

        // 4. Offline-first `parts.provider/v1` providers.toml parser & build bundle export
        assert!(parse_providers_toml("").is_empty());
        let providers = parse_providers_toml(
            r#"
# Optional user-configured provider seam (disabled by default)
[[providers]]
name = "diymapper"
kind = "hardware-pack"
endpoint = "https://example.invalid/diymapper"
enabled = false

[[providers]]
name = "abundance"
kind = "fulfillment"
endpoint = "https://example.invalid/abundance"
enabled = true
"#,
        );
        assert_eq!(providers.len(), 2);
        assert_eq!(providers[0].schema, PROVIDER_SCHEMA);
        assert_eq!(providers[0].name, "diymapper");
        assert!(!providers[0].enabled);
        assert_eq!(providers[1].kind, "fulfillment");
        assert!(providers[1].enabled);

        let mut opts = SliceOptions::for_doc(&doc);
        opts.layer_height_mm = 0.40; // fast bundle test
        let build = slice_model(&doc, &mesh, &opts);
        assert!(build.oracle.passed);

        let bundle_dir = tmp_dir("bundle");
        let manifest = export_build_bundle(
            &bundle_dir,
            &doc,
            &mesh,
            &fab,
            &build,
            r#"{"schema":"parts.proof/v1","overall_passed":true}"#,
        )
        .expect("export_build_bundle");

        assert_eq!(manifest.schema, PROVIDER_SCHEMA);
        assert!(manifest.proof_passed);
        assert!(manifest.gcode_oracle_passed);
        for fname in [
            "model.3mf",
            "model.gcode",
            "bom.toml",
            "parts.lock",
            "proof.json",
            "bundle.json",
        ] {
            let p = bundle_dir.join(fname);
            assert!(p.exists(), "bundle missing `{fname}`");
            assert!(
                std::fs::metadata(&p).unwrap().len() > 0,
                "bundle file `{fname}` is empty"
            );
        }
        let bundle_json = std::fs::read_to_string(bundle_dir.join("bundle.json")).unwrap();
        assert!(bundle_json.contains("\"schema\": \"parts.provider/v1\""));
        assert!(bundle_json.contains("\"offline\": true"));
        let _ = std::fs::remove_dir_all(&bundle_dir);
    }

    #[test]
    fn arachne_variable_width_and_source_seam_directives_work_end_to_end() {
        // Electronics enclosure with wall = 2.9 mm and 3 wall loops (2*3*0.4 = 2.4 mm -> 0.50 mm medial gap!)
        let src = format!(
            "{}\nbuild {{\n    seam away from body.outer\n}}\n",
            sample_electronics_enclosure_source()
        );
        let doc = parse_parts(&src, None).expect("parse enclosure with seam directive");
        let mut overrides = BTreeMap::new();
        overrides.insert("wall".into(), 2.9);
        let mesh = build_scene_for_doc(&doc, &overrides, 0.0).expect("build thin-wall enclosure");

        let opts = SliceOptions::for_doc(&doc);
        assert!(
            opts.protected_seam_faces
                .iter()
                .any(|s| s.eq_ignore_ascii_case("body.outer")),
            "SliceOptions::for_doc must parse `seam away from body.outer` from PartDoc.source"
        );

        let (preview, _plate, oracle) = slice_layer_preview(&doc, &mesh, 0.45, &opts);
        assert!(oracle.passed, "oracle failed: {:?}", oracle.errors);
        assert_eq!(oracle.protected_seam_violations, 0);

        let var_beads: Vec<f32> = preview
            .moves
            .iter()
            .filter(|m| {
                m.kind == ToolpathKind::InnerPerimeter && (m.width_mm - opts.nozzle_mm).abs() > 0.02
            })
            .map(|m| m.width_mm)
            .collect();
        assert!(
            !var_beads.is_empty(),
            "expected Arachne variable-width medial beads on 2.9 mm thin enclosure wall"
        );
        for &w in &var_beads {
            assert!(
                (0.30..=0.68).contains(&w),
                "Arachne variable width {w:.3} mm out of [0.30..0.68] range"
            );
        }
    }

    #[test]
    fn fea_auto_orientation_recommends_side_rotation_for_high_z_tension_bracket() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        // Feed a severe Z-delamination tensile hotspot on the upright bearing tower
        let housing_center = mesh
            .parts
            .iter()
            .find(|p| matches!(p.kind, PartKind::Printed))
            .map(|p| p.bounds.center())
            .unwrap_or(Vec3::new(0.0, 0.0, 20.0));
        let stress_zones = vec![parts_geom::StressZone {
            center: housing_center,
            radius_mm: 9.0,
            stress_mpa: 28.5,
            z_tension_ratio: 0.90,
            face_path: Some("housing.seat".into()),
        }];

        let rec = recommend_orientation(&mesh, &stress_zones);
        assert_eq!(rec.candidates.len(), 6);
        assert_eq!(rec.current.orientation, BuildOrientation::UprightPosZ);
        assert!(
            rec.should_reorient,
            "high Z-tension hotspot should trigger reorientation: {}",
            rec.summary
        );
        assert!(
            matches!(
                rec.recommended.orientation,
                BuildOrientation::SidePosX
                    | BuildOrientation::SideNegX
                    | BuildOrientation::SidePosY
                    | BuildOrientation::SideNegY
            ),
            "expected a side orientation to align tension with XY layers, got {:?}",
            rec.recommended.orientation
        );
        assert!(
            rec.recommended.z_strength_score > rec.current.z_strength_score + 0.30,
            "side orientation z_strength_score ({:.3}) should significantly beat upright ({:.3})",
            rec.recommended.z_strength_score,
            rec.current.z_strength_score
        );
        assert!(
            rec.summary.contains("interlayer strength"),
            "summary should explain FEA interlayer strength gain: {}",
            rec.summary
        );
    }

    #[test]
    fn fea_local_stress_zone_reinforcement_boosts_walls_and_infill_cleanly() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let housing = mesh
            .parts
            .iter()
            .find(|p| matches!(p.kind, PartKind::Printed))
            .expect("printed housing");
        let b = housing.bounds;
        // Place hotspot in the thick base flange & lower tower region (z ~ 4 mm)
        let zone_center = Vec3::new(
            (b.min.x + b.max.x) * 0.5,
            (b.min.y + b.max.y) * 0.5,
            b.min.z + 4.0,
        );

        let mut opts = SliceOptions::for_doc(&doc);
        opts.layer_height_mm = 0.40; // fast full-build test
        opts.infill_pattern = InfillPattern::Grid;
        opts.infill_density = 0.20;
        opts.supports = false;
        opts.stress_zones = vec![parts_geom::StressZone {
            center: zone_center,
            radius_mm: 12.0,
            stress_mpa: 24.0,
            z_tension_ratio: 0.75,
            face_path: Some("housing.seat".into()),
        }];

        let build = slice_model(&doc, &mesh, &opts);
        assert!(
            build.oracle.passed,
            "reinforced build failed G-code oracle: {:?}",
            build.oracle.errors
        );
        assert!(
            build.total_reinforced_moves > 0,
            "expected > 0 reinforced moves inside stress zone"
        );
        assert!(
            build.gcode.contains("; TYPE:REINFORCED-WALL"),
            "expected `; TYPE:REINFORCED-WALL` in G-code"
        );
        assert!(
            build.gcode.contains("; TYPE:REINFORCED-INFILL"),
            "expected `; TYPE:REINFORCED-INFILL` in G-code"
        );
        assert!(
            build.oracle.reinforced_moves > 0,
            "oracle should count reinforced moves, got {}",
            build.oracle.reinforced_moves
        );
    }

    #[test]
    fn organic_tree_supports_emit_clean_branches_and_live_preview_supports() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let mut opts = SliceOptions::for_doc(&doc);
        opts.layer_height_mm = 0.40;
        opts.supports = true;
        opts.support_style = SupportStyle::Tree;

        let build = slice_model(&doc, &mesh, &opts);
        assert!(
            build.oracle.passed,
            "tree-support build failed oracle: {:?}",
            build.oracle.errors
        );
        assert_eq!(build.oracle.exclusion_zone_violations, 0);
        assert_eq!(build.oracle.bed_bounds_violations, 0);
        assert!(
            build.tree_branch_count > 0,
            "expected at least 1 tree branch on overhanging bearing bore"
        );
        assert!(
            build.gcode.contains("; TYPE:TREE-SUPPORT"),
            "expected `; TYPE:TREE-SUPPORT` in G-code"
        );
        assert!(
            build.oracle.tree_support_moves > 0,
            "oracle should count tree_support_moves, got {}",
            build.oracle.tree_support_moves
        );

        // Bonus verification: `slice_layer_preview` renders live Grid AND Tree supports when `opts.supports == true`!
        for style in [SupportStyle::Grid, SupportStyle::Tree] {
            let mut popts = opts.clone();
            popts.support_style = style;
            let (preview, _plate, oracle) = slice_layer_preview(&doc, &mesh, 0.55, &popts);
            assert!(
                oracle.passed,
                "preview oracle failed for {style:?}: {:?}",
                oracle.errors
            );
            let sup_moves = preview
                .moves
                .iter()
                .filter(|m| m.kind == ToolpathKind::Support)
                .count();
            assert!(
                sup_moves > 0,
                "slice_layer_preview with supports=true ({style:?}) should render support moves"
            );
            if style == SupportStyle::Tree {
                assert!(preview.tree_support_moves > 0);
            }
        }
    }

    #[test]
    fn scarf_joint_seams_ramp_smoothly_and_obey_protected_faces() {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let mut opts = SliceOptions::for_doc(&doc);
        opts.layer_height_mm = 0.40;
        opts.supports = false;
        opts.seam_style = SeamStyle::Scarf;
        opts.scarf_length_mm = 8.0;
        opts.protected_seam_faces = vec!["housing.front".into()];

        let build = slice_model(&doc, &mesh, &opts);
        assert!(
            build.oracle.passed,
            "scarf-seam build failed oracle: {:?}",
            build.oracle.errors
        );
        assert_eq!(build.oracle.protected_seam_violations, 0);
        assert_eq!(build.oracle.flow_violations, 0);
        assert_eq!(build.oracle.bed_bounds_violations, 0);
        assert!(
            build.gcode.contains("; TYPE:SCARF-SEAM"),
            "expected `; TYPE:SCARF-SEAM` in G-code"
        );
        assert!(
            build.oracle.scarf_seams > 20,
            "expected scarf seams across outer perimeters, got {}",
            build.oracle.scarf_seams
        );
        // Verify Z-ramped G1 moves were emitted inside scarf blocks
        assert!(
            build
                .layers
                .iter()
                .flat_map(|l| l.moves.iter())
                .any(|m| m.scarf && m.z_override_mm.is_some()),
            "scarf moves should carry ramped z_override_mm"
        );
    }

    #[test]
    fn multi_material_purge_tower_clears_parts_and_accounts_swap_waste() {
        let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

        let mut opts = SliceOptions::for_doc(&doc);
        opts.layer_height_mm = 0.40;
        opts.supports = false;
        opts.multi_material_colors = 2;

        let build = slice_model(&doc, &mesh, &opts);
        assert!(
            build.oracle.passed,
            "multi-material build failed oracle: {:?}",
            build.oracle.errors
        );
        assert_eq!(build.oracle.bed_bounds_violations, 0);
        assert_eq!(build.oracle.exclusion_zone_violations, 0);
        assert!(build.purge.tool_count >= 2);
        assert!(
            build.purge.tool_swaps > 0,
            "expected tool swaps > 0 on multi-material build"
        );
        assert_eq!(build.purge.tool_swaps, build.oracle.tool_swaps);
        assert!(build.purge.prime_tower_g > 0.0);
        assert!(build.purge.flush_waste_g > 0.0);
        assert!(build.purge.total_purge_g > 0.5);
        assert!(build.gcode.contains("T0"));
        assert!(build.gcode.contains("T1"));
        assert!(build.gcode.contains("; TYPE:PRIME-TOWER"));

        // Verify placed 24x24 mm tower clears every placed part and every bed exclusion zone
        let tb = build
            .purge
            .tower_bounds_xy
            .expect("multi-material build must place a purge tower");
        assert!((tb[2] - tb[0] - PURGE_TOWER_SIZE_MM).abs() < 1e-3);
        assert!((tb[3] - tb[1] - PURGE_TOWER_SIZE_MM).abs() < 1e-3);
        for ez in &opts.exclusion_zones {
            assert!(
                !ez.intersects_aabb([tb[0], tb[1]], [tb[2], tb[3]], 0.0),
                "purge tower {tb:?} overlaps exclusion zone `{}`",
                ez.name
            );
        }
        for pl in &build.plates[0].placements {
            let b = pl.bounds_xy;
            let overlaps = tb[2] > b[0] && tb[0] < b[2] && tb[3] > b[1] && tb[1] < b[3];
            assert!(
                !overlaps,
                "purge tower {tb:?} overlaps placed part `{}` {b:?}",
                pl.part_name
            );
        }
    }

    #[test]
    fn assembly_guide_and_pure_rust_a4_vector_pdf_export_valid_multi_page_pdf() {
        let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
        let fab = plan_build(&doc, &mesh, 0.50);
        let orient = recommend_orientation(&mesh, &[]);

        let guide = build_assembly_guide(&doc, &mesh, &fab, Some(&orient));
        assert_eq!(guide.model_title, doc.title);
        assert!(
            guide.steps.len() >= 4,
            "expected >= 4 assembly steps, got {}",
            guide.steps.len()
        );
        assert!(!guide.bom.is_empty());
        assert!(
            guide
                .steps
                .iter()
                .any(|s| s.hardware_sku.as_deref() == Some("ruthex/rx-m3x5.7")),
            "expected Ruthex heat-set insert step in guide"
        );
        assert!(
            guide
                .steps
                .iter()
                .any(|s| s.target_face.as_deref() == Some("body.boss[0]")),
            "expected target face `body.boss[0]` from must fit rule"
        );

        let md = export_guide_markdown(&guide);
        assert!(md.contains("# Assembly Guide"));
        assert!(md.contains(&doc.title));
        assert!(md.contains("## Bill of Materials"));
        assert!(md.contains("### Step 1:"));

        let pdf = export_guide_pdf(&guide, &mesh);
        assert!(
            pdf.starts_with(b"%PDF-1.4\n"),
            "PDF must start with %PDF-1.4 header"
        );
        let pdf_text = String::from_utf8_lossy(&pdf);
        assert!(
            pdf_text.trim_end().ends_with("%%EOF"),
            "PDF must end with %%EOF"
        );
        assert!(pdf_text.contains("\nxref\n"), "PDF must contain xref table");
        assert!(pdf_text.contains("\ntrailer\n"), "PDF must contain trailer");
        assert!(
            pdf_text.contains("\nstartxref\n"),
            "PDF must contain startxref"
        );
        assert!(
            pdf_text.contains("/MediaBox [0 0 595 842]"),
            "PDF pages must use A4 595x842 pt MediaBox"
        );
        assert!(
            pdf_text.contains("/Count 2") || pdf_text.contains("/Count 3"),
            "PDF must contain multiple pages"
        );
        assert!(
            pdf_text.contains(&doc.title),
            "PDF must embed model title `{}`",
            doc.title
        );
        assert!(
            pdf_text.contains("BILL OF MATERIALS"),
            "PDF must include formatted BOM section"
        );
        assert!(
            pdf_text.contains("ruthex/rx-m3x5.7"),
            "PDF must embed hardware SKU callouts"
        );
        assert!(
            pdf_text.contains("STEP 01"),
            "PDF must include numbered step cards"
        );

        // Strict PDF 1.4 structural xref byte-offset verification!
        let startxref_pos = pdf_text
            .rfind("startxref\n")
            .expect("PDF must contain startxref");
        let xref_offset: usize = pdf_text[startxref_pos + "startxref\n".len()..]
            .lines()
            .next()
            .unwrap()
            .trim()
            .parse()
            .expect("startxref offset must be a valid integer");
        assert!(
            pdf[xref_offset..].starts_with(b"xref\n"),
            "startxref byte offset {xref_offset} must point directly to `xref\\n`"
        );
        let xref_section = std::str::from_utf8(&pdf[xref_offset..startxref_pos]).unwrap();
        let mut obj_id = 1usize;
        for line in xref_section.lines().skip(3) {
            if line.starts_with("trailer") {
                break;
            }
            let off: usize = line
                .split_whitespace()
                .next()
                .unwrap()
                .parse()
                .expect("xref offset integer");
            let expected_hdr = format!("{obj_id} 0 obj\n");
            assert!(
                pdf[off..].starts_with(expected_hdr.as_bytes()),
                "xref entry for object {obj_id} offset {off} does not point to `{expected_hdr:?}`"
            );
            obj_id += 1;
        }
        assert!(
            obj_id >= 9,
            "expected >= 8 PDF objects (catalog, pages, 3 fonts, >=2 pages)"
        );

        // Verify explicit `build { step "..." }` parsing path as well
        let custom_src = format!(
            "{}\nbuild {{\n    step \"Press brass inserts into corners\" parts: body tool: \"Soldering iron\" face: body.boss[0]\n    step \"Attach lid with M3 screws\" parts: lid sku: \"din912/m3x10\" tool: \"2.5 mm hex key\"\n}}\n",
            sample_electronics_enclosure_source()
        );
        let custom_doc = parse_parts(&custom_src, None).expect("parse custom build steps");
        let custom_guide = build_assembly_guide(&custom_doc, &mesh, &fab, None);
        assert_eq!(custom_guide.steps.len(), 2);
        assert_eq!(
            custom_guide.steps[0].title,
            "Press brass inserts into corners"
        );
        assert_eq!(
            custom_guide.steps[0].target_face.as_deref(),
            Some("body.boss[0]")
        );
        assert_eq!(
            custom_guide.steps[1].hardware_sku.as_deref(),
            Some("din912/m3x10")
        );
    }
}
