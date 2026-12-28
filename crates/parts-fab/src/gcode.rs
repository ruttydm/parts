use crate::infill::{InfillPattern, PlateStressCircle, generate_plate_supports};
use crate::oracle::{GcodeOracleReport, GcodeOracleSpec, verify_gcode};
use crate::plate::{
    BedExclusionZone, DEFAULT_MAX_Z_MM, DEFAULT_PLATE_MM, PlateLayout,
    default_bambu_p1s_exclusions, nest_printed_parts,
};
use crate::purge::{
    FLUSH_WASTE_PER_SWAP_G, PurgeReport, assign_part_tools, detect_tool_count, place_purge_tower,
};
use crate::slicer::{
    FaceLookup, PartTriangles, SlicedPartLayer, extract_part_triangles,
    slice_overhang_segments_at_z, slice_placed_part_at_z,
};
use crate::toolpath::{
    FILAMENT_AREA_MM2, LayerToolpath, ToolpathKind, ToolpathMove, ToolpathParams,
    build_layer_toolpath, parse_seam_directives,
};
pub use crate::toolpath::{SeamStyle, SupportStyle};
use crate::tree_support::generate_tree_supports;
use parts_geom::{SceneMesh, StressZone};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fmt::Write as FmtWrite;

fn default_scarf_length_mm() -> f32 {
    8.0
}

fn default_multi_material_colors() -> usize {
    1
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PrinterFlavor {
    BambuP1S,
    Klipper,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SliceOptions {
    pub plate_mm: [f32; 2],
    pub max_z_mm: f32,
    pub nozzle_mm: f32,
    pub layer_height_mm: f32,
    pub wall_loops: usize,
    pub infill_pattern: InfillPattern,
    pub infill_density: f32,
    pub supports: bool,
    pub vertical_bore_undersize_mm: f32,
    pub max_volumetric_speed_mm3_s: f32,
    pub protected_seam_faces: Vec<String>,
    pub printer_flavor: PrinterFlavor,
    pub filament_density_g_cm3: f32,
    pub exclusion_zones: Vec<BedExclusionZone>,
    #[serde(default)]
    pub support_style: SupportStyle,
    #[serde(default)]
    pub seam_style: SeamStyle,
    #[serde(default = "default_scarf_length_mm")]
    pub scarf_length_mm: f32,
    #[serde(default)]
    pub stress_zones: Vec<StressZone>,
    #[serde(default = "default_multi_material_colors")]
    pub multi_material_colors: usize,
}

impl Default for SliceOptions {
    fn default() -> Self {
        Self {
            plate_mm: DEFAULT_PLATE_MM,
            max_z_mm: DEFAULT_MAX_Z_MM,
            nozzle_mm: 0.4,
            layer_height_mm: 0.20,
            wall_loops: 3,
            infill_pattern: InfillPattern::Gyroid,
            infill_density: 0.20,
            supports: true,
            vertical_bore_undersize_mm: 0.14,
            max_volumetric_speed_mm3_s: 15.0,
            protected_seam_faces: Vec::new(),
            printer_flavor: PrinterFlavor::BambuP1S,
            filament_density_g_cm3: 1.27, // PETG
            exclusion_zones: default_bambu_p1s_exclusions(DEFAULT_PLATE_MM),
            support_style: SupportStyle::Grid,
            seam_style: SeamStyle::Aligned,
            scarf_length_mm: default_scarf_length_mm(),
            stress_zones: Vec::new(),
            multi_material_colors: default_multi_material_colors(),
        }
    }
}

impl SliceOptions {
    pub fn for_doc(doc: &PartDoc) -> Self {
        let prof_lower = doc.printer_profile.to_ascii_lowercase();
        let printer_flavor = if prof_lower.contains("klipper") || prof_lower.contains("voron") {
            PrinterFlavor::Klipper
        } else {
            PrinterFlavor::BambuP1S
        };
        let mat_lower = doc.material.to_ascii_lowercase();
        let filament_density_g_cm3 = if mat_lower.contains("pla") {
            1.24
        } else if mat_lower.contains("abs") || mat_lower.contains("asa") {
            1.05
        } else if mat_lower.contains("tpu") {
            1.21
        } else if mat_lower.contains("pa") || mat_lower.contains("nylon") {
            1.14
        } else {
            1.27
        };
        Self {
            nozzle_mm: doc.nozzle_mm.clamp(0.2, 1.2),
            layer_height_mm: doc.layer_mm.clamp(0.05, 0.6),
            printer_flavor,
            filament_density_g_cm3,
            protected_seam_faces: parse_seam_directives(&doc.source),
            ..Self::default()
        }
    }

    pub fn oracle_spec(&self, protected_faces: Vec<String>) -> GcodeOracleSpec {
        GcodeOracleSpec {
            plate_mm: self.plate_mm,
            max_z_mm: self.max_z_mm,
            exclusion_zones: self.exclusion_zones.clone(),
            max_volumetric_speed_mm3_s: self.max_volumetric_speed_mm3_s,
            nozzle_mm: self.nozzle_mm,
            layer_height_mm: self.layer_height_mm,
            max_arc_error_mm: 0.005,
            protected_seam_faces: protected_faces,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlicedBuild {
    pub plates: Vec<PlateLayout>,
    pub layers: Vec<LayerToolpath>,
    pub gcode: String,
    pub total_layers: usize,
    pub total_arcs: usize,
    pub total_extrusion_mm: f32,
    pub total_mass_g: f32,
    pub est_print_time_sec: f32,
    pub oracle: GcodeOracleReport,
    #[serde(default)]
    pub total_reinforced_moves: usize,
    #[serde(default)]
    pub tree_branch_count: usize,
    #[serde(default)]
    pub purge: PurgeReport,
}

fn merged_protected_faces(doc: &PartDoc, opts: &SliceOptions) -> Vec<String> {
    let mut out = opts.protected_seam_faces.clone();
    for f in parse_seam_directives(&doc.source) {
        if !out.iter().any(|existing| existing.eq_ignore_ascii_case(&f)) {
            out.push(f);
        }
    }
    out
}

/// Map 3D model-space FEA `StressZone` spheres onto per-part 2D plate circles at bed height `z_bed`.
fn map_stress_zones_for_layer(
    mesh: &SceneMesh,
    plate: &PlateLayout,
    part_tris: &HashMap<u32, PartTriangles>,
    stress_zones: &[StressZone],
    z_bed: f32,
    nozzle_mm: f32,
) -> HashMap<u32, Vec<PlateStressCircle>> {
    let mut out: HashMap<u32, Vec<PlateStressCircle>> = HashMap::new();
    if stress_zones.is_empty() || plate.placements.is_empty() {
        return out;
    }

    for zone in stress_zones {
        if zone.radius_mm <= 0.05 {
            continue;
        }
        // Match target placement via face_path first, else nearest printed part bounding box
        let matched = zone
            .face_path
            .as_deref()
            .and_then(|fp| {
                if let Some(fm) = mesh.face_by_path(fp)
                    && let Some(pl) = plate.placements.iter().find(|p| p.part_id == fm.part_id)
                {
                    return Some(pl);
                }
                let prefix = fp.split('.').next().unwrap_or(fp);
                plate
                    .placements
                    .iter()
                    .find(|p| p.part_name.eq_ignore_ascii_case(prefix))
            })
            .or_else(|| {
                plate.placements.iter().min_by(|a, b| {
                    let da = part_aabb_dist_sq(mesh, a.part_id, zone.center);
                    let db = part_aabb_dist_sq(mesh, b.part_id, zone.center);
                    da.total_cmp(&db)
                })
            });

        let Some(pl) = matched else {
            continue;
        };
        let Some(pt) = part_tris.get(&pl.part_id) else {
            continue;
        };

        let cz_bed = zone.center.z - pt.z_min;
        let dz = (z_bed - cz_bed).abs();
        if dz > zone.radius_mm {
            continue;
        }
        let r_2d = (zone.radius_mm * zone.radius_mm - dz * dz)
            .max(0.0)
            .sqrt()
            .max(nozzle_mm * 1.5);
        out.entry(pl.part_id).or_default().push(PlateStressCircle {
            center_xy: [
                zone.center.x + pl.offset_xy[0],
                zone.center.y + pl.offset_xy[1],
            ],
            radius_mm: r_2d,
            stress_mpa: zone.stress_mpa,
        });
    }

    out
}

fn part_aabb_dist_sq(mesh: &SceneMesh, part_id: u32, p: parts_geom::Vec3) -> f32 {
    let Some(part) = mesh.parts.iter().find(|mp| mp.part_id == part_id) else {
        return f32::INFINITY;
    };
    if !part.bounds.is_valid() {
        return f32::INFINITY;
    }
    let dx = if p.x < part.bounds.min.x {
        part.bounds.min.x - p.x
    } else if p.x > part.bounds.max.x {
        p.x - part.bounds.max.x
    } else {
        0.0
    };
    let dy = if p.y < part.bounds.min.y {
        part.bounds.min.y - p.y
    } else if p.y > part.bounds.max.y {
        p.y - part.bounds.max.y
    } else {
        0.0
    };
    let dz = if p.z < part.bounds.min.z {
        part.bounds.min.z - p.z
    } else if p.z > part.bounds.max.z {
        p.z - part.bounds.max.z
    } else {
        0.0
    };
    dx * dx + dy * dy + dz * dz
}

/// Full pure-Rust Direct B-Rep slicer:
/// nests printed parts across 1..N build plates avoiding exclusion zones, slices every layer
/// preserving exact analytic cylinders for native `G2`/`G3` circular arcs, generates
/// Arachne variable-width perimeters + FEA local stress-zone reinforcement + Gyroid/Grid infill +
/// Grid or Organic Tree supports + Aligned/Scarf semantic Z-seams + Multi-material purge tower,
/// emits Bambu P1S / Klipper `.gcode`, and verifies the text with `verify_gcode`.
pub fn slice_model(doc: &PartDoc, mesh: &SceneMesh, opts: &SliceOptions) -> SlicedBuild {
    let layer_h = opts.layer_height_mm.max(0.05);
    let protected_faces = merged_protected_faces(doc, opts);

    let plates = nest_printed_parts(mesh, opts.plate_mm, opts.max_z_mm, &opts.exclusion_zones);
    let part_tris = extract_part_triangles(mesh);
    let faces = FaceLookup::from_mesh(mesh);

    let tool_count = detect_tool_count(mesh, opts.multi_material_colors);
    let multi_material = tool_count > 1;
    let base_part_tools = assign_part_tools(mesh, tool_count);

    let mut all_layers: Vec<LayerToolpath> = Vec::new();
    let mut total_arcs = 0usize;
    let mut total_extrusion_mm = 0.0_f32;
    let mut total_reinforced_moves = 0usize;
    let mut tree_branch_count = 0usize;
    let mut prime_tower_extrusion_mm = 0.0_f32;
    let mut first_tower_bounds: Option<[f32; 4]> = None;
    let mut print_motion_sec = 0.0_f32;

    for plate in &plates {
        let mut plate_max_h = 0.0_f32;
        for pl in &plate.placements {
            if let Some(pt) = part_tris.get(&pl.part_id) {
                plate_max_h = plate_max_h.max((pt.z_max - pt.z_min).max(0.0));
            }
        }
        let n_layers = (plate_max_h / layer_h).ceil().max(1.0) as usize;

        // Slice all layers for this plate first so overhangs can project supports downward
        let mut sliced_plate_layers = Vec::with_capacity(n_layers);
        for layer_idx in 0..n_layers {
            let z_bed = (layer_idx as f32 + 0.5) * layer_h;
            let mut part_layers = Vec::with_capacity(plate.placements.len());
            for pl in &plate.placements {
                if let Some(pt) = part_tris.get(&pl.part_id) {
                    let h = pt.z_max - pt.z_min;
                    if z_bed <= h {
                        part_layers.push(slice_placed_part_at_z(pt, &faces, pl, layer_idx, z_bed));
                    }
                }
            }
            sliced_plate_layers.push(part_layers);
        }

        let (supports_per_layer, is_tree_supports) = if opts.supports {
            match opts.support_style {
                SupportStyle::Grid => (
                    generate_plate_supports(
                        &sliced_plate_layers,
                        opts.plate_mm,
                        &opts.exclusion_zones,
                        opts.nozzle_mm,
                    ),
                    false,
                ),
                SupportStyle::Tree => {
                    let plan = generate_tree_supports(
                        &sliced_plate_layers,
                        opts.plate_mm,
                        &opts.exclusion_zones,
                        opts.nozzle_mm,
                        layer_h,
                    );
                    tree_branch_count += plan.branch_count;
                    (plan.layers, true)
                }
            }
        } else {
            (vec![Vec::new(); n_layers], false)
        };

        // Multi-material planning for this plate
        let distinct_plate_tools: usize = {
            let mut seen = Vec::new();
            for pl in &plate.placements {
                let t = base_part_tools.get(&pl.part_id).copied().unwrap_or(0);
                if !seen.contains(&t) {
                    seen.push(t);
                }
            }
            seen.len()
        };
        let use_z_bands = multi_material && distinct_plate_tools <= 1;
        let band_layers = (n_layers / (tool_count * 2).max(2)).clamp(8, 30);

        let plate_tower = if multi_material {
            let tb = place_purge_tower(plate);
            if first_tower_bounds.is_none() {
                first_tower_bounds = tb;
            }
            tb
        } else {
            None
        };

        // Highest layer on this plate that still needs multi-material swaps
        let last_swap_layer = if !multi_material {
            0
        } else if use_z_bands {
            n_layers.saturating_sub(1)
        } else {
            let mut top_multi = 0usize;
            for (li, pls) in sliced_plate_layers.iter().enumerate() {
                let mut t0 = None;
                let mut multi = false;
                for p in pls {
                    let t = base_part_tools.get(&p.part_id).copied().unwrap_or(0);
                    if let Some(prev) = t0 {
                        if prev != t {
                            multi = true;
                            break;
                        }
                    } else {
                        t0 = Some(t);
                    }
                }
                if multi {
                    top_multi = li;
                }
            }
            top_multi
        };

        let mut head_pos = [0.0_f32, 0.0_f32];
        let mut active_tool: Option<u8> = None;

        for (layer_idx, part_layers) in sliced_plate_layers.iter().enumerate() {
            let z_bed = (layer_idx as f32 + 0.5) * layer_h;
            let stress_circles_by_part = map_stress_zones_for_layer(
                mesh,
                plate,
                &part_tris,
                &opts.stress_zones,
                z_bed,
                opts.nozzle_mm,
            );

            let default_layer_tool = if use_z_bands {
                ((layer_idx / band_layers) % tool_count) as u8
            } else {
                0
            };
            let layer_part_tools = if use_z_bands {
                let mut m = HashMap::new();
                for pl in &plate.placements {
                    m.insert(pl.part_id, default_layer_tool);
                }
                m
            } else {
                base_part_tools.clone()
            };
            let support_tool = if multi_material && use_z_bands && opts.supports {
                ((default_layer_tool as usize + 1) % tool_count) as u8
            } else {
                active_tool.unwrap_or(default_layer_tool)
            };

            let tp_params = ToolpathParams {
                nozzle_mm: opts.nozzle_mm,
                layer_height_mm: layer_h,
                wall_loops: opts.wall_loops,
                infill_pattern: opts.infill_pattern,
                infill_density: opts.infill_density,
                vertical_bore_undersize_mm: opts.vertical_bore_undersize_mm,
                max_volumetric_speed_mm3_s: opts.max_volumetric_speed_mm3_s,
                protected_seam_faces: protected_faces.clone(),
                plate_mm: opts.plate_mm,
                exclusion_zones: opts.exclusion_zones.clone(),
                seam_style: opts.seam_style,
                scarf_length_mm: opts.scarf_length_mm,
                tree_supports: is_tree_supports,
                stress_circles_by_part,
                part_tools: layer_part_tools,
                default_layer_tool,
                support_tool,
                purge_tower_bounds: if layer_idx <= last_swap_layer {
                    plate_tower
                } else {
                    None
                },
                multi_material,
            };

            let lt = build_layer_toolpath(
                plate.plate_index,
                layer_idx,
                z_bed,
                part_layers,
                &supports_per_layer[layer_idx],
                &tp_params,
                &mut head_pos,
                &mut active_tool,
            );
            total_arcs += lt.arc_count;
            total_extrusion_mm += lt.extrusion_mm;
            total_reinforced_moves += lt.reinforced_moves;
            prime_tower_extrusion_mm += lt
                .moves
                .iter()
                .filter(|m| m.prime_tower)
                .map(|m| m.extrusion_mm)
                .sum::<f32>();
            print_motion_sec += lt.est_seconds;
            all_layers.push(lt);
        }
    }

    let total_layers = all_layers.len();
    let extruded_vol_mm3 = total_extrusion_mm * FILAMENT_AREA_MM2;
    let total_mass_g = (extruded_vol_mm3 / 1000.0) * opts.filament_density_g_cm3;

    // Prep & warmup time per plate (homing, bed heating, purge)
    let prep_sec = match opts.printer_flavor {
        PrinterFlavor::BambuP1S => 180.0,
        PrinterFlavor::Klipper => 120.0,
    } * (plates.len().max(1) as f32);
    let est_print_time_sec = if total_extrusion_mm > 0.1 {
        print_motion_sec + prep_sec
    } else {
        0.0
    };

    let (gcode, emitted_tool_swaps) = emit_gcode(
        doc,
        opts,
        &plates,
        &all_layers,
        total_arcs,
        total_reinforced_moves,
        total_mass_g,
        est_print_time_sec,
        tool_count,
    );

    let oracle_spec = opts.oracle_spec(protected_faces);
    let oracle = verify_gcode(&gcode, &oracle_spec);

    let prime_tower_g =
        (prime_tower_extrusion_mm * FILAMENT_AREA_MM2 / 1000.0) * opts.filament_density_g_cm3;
    let flush_waste_g = emitted_tool_swaps as f32 * FLUSH_WASTE_PER_SWAP_G;
    let purge = PurgeReport {
        tool_count,
        tool_swaps: emitted_tool_swaps,
        tower_bounds_xy: first_tower_bounds,
        prime_tower_g,
        flush_waste_g,
        total_purge_g: prime_tower_g + flush_waste_g,
    };

    SlicedBuild {
        plates,
        layers: all_layers,
        gcode,
        total_layers,
        total_arcs,
        total_extrusion_mm,
        total_mass_g,
        est_print_time_sec,
        oracle,
        total_reinforced_moves,
        tree_branch_count,
        purge,
    }
}

/// Interactive single-layer preview (`< 15 ms`) for live color-coded G-code toolpath rendering
/// in the `Build It` UI, including live Grid/Tree supports, FEA stress reinforcement, and scarf seams!
pub fn slice_layer_preview(
    doc: &PartDoc,
    mesh: &SceneMesh,
    layer_frac: f32,
    opts: &SliceOptions,
) -> (LayerToolpath, PlateLayout, GcodeOracleReport) {
    let layer_h = opts.layer_height_mm.max(0.05);
    let protected_faces = merged_protected_faces(doc, opts);

    let plates = nest_printed_parts(mesh, opts.plate_mm, opts.max_z_mm, &opts.exclusion_zones);
    let plate = plates.into_iter().next().unwrap_or(PlateLayout {
        plate_index: 0,
        plate_mm: opts.plate_mm,
        exclusion_zones: opts.exclusion_zones.clone(),
        placements: Vec::new(),
        fits: true,
    });

    let part_tris = extract_part_triangles(mesh);
    let faces = FaceLookup::from_mesh(mesh);

    let mut plate_max_h = 0.0_f32;
    for pl in &plate.placements {
        if let Some(pt) = part_tris.get(&pl.part_id) {
            plate_max_h = plate_max_h.max((pt.z_max - pt.z_min).max(0.0));
        }
    }
    let n_layers = (plate_max_h / layer_h).ceil().max(1.0) as usize;
    let frac = layer_frac.clamp(0.01, 0.99);
    let layer_idx = ((frac * n_layers as f32).floor() as usize).min(n_layers - 1);
    let z_bed = (layer_idx as f32 + 0.5) * layer_h;

    let mut part_layers = Vec::with_capacity(plate.placements.len());
    for pl in &plate.placements {
        if let Some(pt) = part_tris.get(&pl.part_id)
            && z_bed <= (pt.z_max - pt.z_min)
        {
            part_layers.push(slice_placed_part_at_z(pt, &faces, pl, layer_idx, z_bed));
        }
    }

    // Fast live support generation for `slice_layer_preview` when `opts.supports == true`
    let (preview_supports, is_tree_supports) = if opts.supports && layer_idx + 2 < n_layers {
        compute_preview_supports(
            &plate,
            &part_tris,
            &faces,
            &part_layers,
            layer_idx,
            n_layers,
            z_bed,
            layer_h,
            opts,
        )
    } else {
        (Vec::new(), opts.support_style == SupportStyle::Tree)
    };

    let stress_circles_by_part = map_stress_zones_for_layer(
        mesh,
        &plate,
        &part_tris,
        &opts.stress_zones,
        z_bed,
        opts.nozzle_mm,
    );

    let tp_params = ToolpathParams {
        nozzle_mm: opts.nozzle_mm,
        layer_height_mm: layer_h,
        wall_loops: opts.wall_loops,
        infill_pattern: opts.infill_pattern,
        infill_density: opts.infill_density,
        vertical_bore_undersize_mm: opts.vertical_bore_undersize_mm,
        max_volumetric_speed_mm3_s: opts.max_volumetric_speed_mm3_s,
        protected_seam_faces: protected_faces.clone(),
        plate_mm: opts.plate_mm,
        exclusion_zones: opts.exclusion_zones.clone(),
        seam_style: opts.seam_style,
        scarf_length_mm: opts.scarf_length_mm,
        tree_supports: is_tree_supports,
        stress_circles_by_part,
        part_tools: HashMap::new(),
        default_layer_tool: 0,
        support_tool: 0,
        purge_tower_bounds: None,
        multi_material: false,
    };

    let mut head_pos = [0.0_f32, 0.0_f32];
    let mut active_tool = None;
    let lt = build_layer_toolpath(
        plate.plate_index,
        layer_idx,
        z_bed,
        &part_layers,
        &preview_supports,
        &tp_params,
        &mut head_pos,
        &mut active_tool,
    );

    let (gcode, _) = emit_gcode(
        doc,
        opts,
        std::slice::from_ref(&plate),
        std::slice::from_ref(&lt),
        lt.arc_count,
        lt.reinforced_moves,
        (lt.extrusion_mm * FILAMENT_AREA_MM2 / 1000.0) * opts.filament_density_g_cm3,
        lt.est_seconds,
        1,
    );
    let oracle = verify_gcode(&gcode, &opts.oracle_spec(protected_faces));

    (lt, plate, oracle)
}

/// Lightweight single-layer support preview: checks whether overhangs exist above `z_bed`,
/// extracts ONLY overhang segments on upper layers (no polygon chaining!), and generates
/// exact Grid or Organic Tree supports for `layer_idx` in a few milliseconds.
#[allow(clippy::too_many_arguments)]
fn compute_preview_supports(
    plate: &PlateLayout,
    part_tris: &HashMap<u32, PartTriangles>,
    faces: &FaceLookup<'_>,
    current_part_layers: &[SlicedPartLayer],
    layer_idx: usize,
    n_layers: usize,
    z_bed: f32,
    layer_h: f32,
    opts: &SliceOptions,
) -> (Vec<Vec<[f32; 2]>>, bool) {
    let is_tree = opts.support_style == SupportStyle::Tree;

    // Fast O(tris) check: skip immediately if no overhanging triangle lies above `z_bed`
    let has_upper_overhang = plate.placements.iter().any(|pl| {
        part_tris.get(&pl.part_id).is_some_and(|pt| {
            let z_thresh = pt.z_min + z_bed + layer_h;
            pt.tris
                .iter()
                .any(|t| t.overhang_deg > 48.0 && t.z_max > z_thresh)
        })
    });
    if !has_upper_overhang {
        return (Vec::new(), is_tree);
    }

    let mut stack: Vec<Vec<SlicedPartLayer>> = vec![Vec::new(); n_layers];
    stack[layer_idx] = current_part_layers.to_vec();

    // For Tree supports, slice layer 0 so trunks anchor cleanly outside base footprints
    if is_tree && layer_idx > 0 {
        let z0 = 0.5 * layer_h;
        let mut l0 = Vec::with_capacity(plate.placements.len());
        for pl in &plate.placements {
            if let Some(pt) = part_tris.get(&pl.part_id)
                && z0 <= (pt.z_max - pt.z_min)
            {
                l0.push(slice_placed_part_at_z(pt, faces, pl, 0, z0));
            }
        }
        stack[0] = l0;
    }

    // Populate lightweight overhang-only slices for layers above `layer_idx`
    let stride = if n_layers > 120 { 2 } else { 1 };
    let mut l = layer_idx + 2;
    while l < n_layers {
        let zl = (l as f32 + 0.5) * layer_h;
        let mut ov_parts = Vec::new();
        for pl in &plate.placements {
            if let Some(pt) = part_tris.get(&pl.part_id) {
                let segs = slice_overhang_segments_at_z(pt, pl, zl);
                if !segs.is_empty() {
                    ov_parts.push(SlicedPartLayer {
                        part_id: pl.part_id,
                        part_name: pl.part_name.clone(),
                        plate_index: pl.plate_index,
                        layer_index: l,
                        z_mm: zl,
                        loops: Vec::new(),
                        overhang_segments: segs,
                    });
                }
            }
        }
        if !ov_parts.is_empty() {
            stack[l] = ov_parts;
        }
        l += stride;
    }

    if is_tree {
        let plan = generate_tree_supports(
            &stack,
            opts.plate_mm,
            &opts.exclusion_zones,
            opts.nozzle_mm,
            layer_h,
        );
        (plan.layers.into_iter().nth(layer_idx).unwrap_or_default(), true)
    } else {
        let grid = generate_plate_supports(
            &stack,
            opts.plate_mm,
            &opts.exclusion_zones,
            opts.nozzle_mm,
        );
        (grid.into_iter().nth(layer_idx).unwrap_or_default(), false)
    }
}

fn material_temps(material: &str) -> (u32, u32) {
    let m = material.to_ascii_lowercase();
    if m.contains("pla") {
        (60, 215)
    } else if m.contains("abs") || m.contains("asa") {
        (100, 265)
    } else if m.contains("tpu") {
        (50, 225)
    } else if m.contains("pa") || m.contains("nylon") {
        (90, 275)
    } else {
        (70, 245) // PETG
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GcodeFeatureTag {
    OuterWall,
    InnerWall,
    AnalyticBoreArc,
    Infill,
    Support,
    ReinforcedWall,
    ReinforcedInfill,
    TreeSupport,
    ScarfSeam,
    PrimeTower,
}

fn feature_tag_for_move(m: &ToolpathMove) -> Option<GcodeFeatureTag> {
    if m.kind == ToolpathKind::Travel {
        return None;
    }
    if m.scarf {
        return Some(GcodeFeatureTag::ScarfSeam);
    }
    if m.prime_tower {
        return Some(GcodeFeatureTag::PrimeTower);
    }
    if m.tree_support && m.kind == ToolpathKind::Support {
        return Some(GcodeFeatureTag::TreeSupport);
    }
    if m.reinforced {
        return Some(match m.kind {
            ToolpathKind::Infill => GcodeFeatureTag::ReinforcedInfill,
            _ => GcodeFeatureTag::ReinforcedWall,
        });
    }
    Some(match m.kind {
        ToolpathKind::OuterPerimeter => GcodeFeatureTag::OuterWall,
        ToolpathKind::InnerPerimeter => GcodeFeatureTag::InnerWall,
        ToolpathKind::AnalyticBoreArc => GcodeFeatureTag::AnalyticBoreArc,
        ToolpathKind::Infill => GcodeFeatureTag::Infill,
        ToolpathKind::Support => GcodeFeatureTag::Support,
        ToolpathKind::Travel => unreachable!(),
    })
}

fn feature_tag_comment(tag: GcodeFeatureTag) -> &'static str {
    match tag {
        GcodeFeatureTag::OuterWall => "; TYPE:OUTER-WALL",
        GcodeFeatureTag::InnerWall => "; TYPE:INNER-WALL",
        GcodeFeatureTag::AnalyticBoreArc => "; TYPE:ANALYTIC-BORE-ARC",
        GcodeFeatureTag::Infill => "; TYPE:INFILL",
        GcodeFeatureTag::Support => "; TYPE:SUPPORT",
        GcodeFeatureTag::ReinforcedWall => "; TYPE:REINFORCED-WALL",
        GcodeFeatureTag::ReinforcedInfill => "; TYPE:REINFORCED-INFILL",
        GcodeFeatureTag::TreeSupport => "; TYPE:TREE-SUPPORT",
        GcodeFeatureTag::ScarfSeam => "; TYPE:SCARF-SEAM",
        GcodeFeatureTag::PrimeTower => "; TYPE:PRIME-TOWER",
    }
}

#[inline]
fn round4(v: f32) -> f64 {
    (v as f64 * 10_000.0).round() / 10_000.0
}

#[allow(clippy::too_many_arguments)]
fn emit_gcode(
    doc: &PartDoc,
    opts: &SliceOptions,
    plates: &[PlateLayout],
    layers: &[LayerToolpath],
    total_arcs: usize,
    total_reinforced_moves: usize,
    total_mass_g: f32,
    est_time_sec: f32,
    tool_count: usize,
) -> (String, usize) {
    let est_cap = layers.iter().map(|l| l.moves.len() * 48).sum::<usize>() + 1536;
    let mut out = String::with_capacity(est_cap);

    let (bed_temp, nozzle_temp) = material_temps(&doc.material);
    let flavor_tag = match opts.printer_flavor {
        PrinterFlavor::BambuP1S => "BambuP1S",
        PrinterFlavor::Klipper => "Klipper",
    };
    let sup_tag = match opts.support_style {
        SupportStyle::Grid => "Grid",
        SupportStyle::Tree => "Tree",
    };
    let seam_tag = match opts.seam_style {
        SeamStyle::Aligned => "Aligned",
        SeamStyle::Scarf => "Scarf",
    };

    let _ = writeln!(out, "; Generated by parts-fab Direct B-Rep Slicer");
    let _ = writeln!(out, "; MODEL: {}", doc.title);
    let _ = writeln!(out, "; PRINTER: {} ({flavor_tag})", doc.printer_profile);
    let _ = writeln!(out, "; MATERIAL: {}", doc.material);
    let _ = writeln!(out, "; NOZZLE_MM: {:.2}", opts.nozzle_mm);
    let _ = writeln!(out, "; LAYER_HEIGHT_MM: {:.2}", opts.layer_height_mm);
    let _ = writeln!(out, "; SUPPORT_STYLE: {sup_tag}");
    let _ = writeln!(out, "; SEAM_STYLE: {seam_tag}");
    let _ = writeln!(out, "; TOOL_COUNT: {tool_count}");
    let _ = writeln!(out, "; LAYER_COUNT: {}", layers.len());
    let _ = writeln!(out, "; PLATE_COUNT: {}", plates.len());
    let _ = writeln!(out, "; G2_G3_ARCS: {total_arcs}");
    let _ = writeln!(out, "; REINFORCED_MOVES: {total_reinforced_moves}");
    let _ = writeln!(out, "; EST_MASS_G: {total_mass_g:.2}");
    let _ = writeln!(out, "; EST_TIME_SEC: {est_time_sec:.1}");
    out.push_str("G21 ; millimeter units\n");
    out.push_str("G90 ; absolute positioning\n");
    out.push_str("M83 ; relative extrusion\n");

    match opts.printer_flavor {
        PrinterFlavor::BambuP1S => {
            let _ = writeln!(out, "M140 S{bed_temp} ; set bed temp");
            let _ = writeln!(out, "M104 S{nozzle_temp} ; set nozzle temp");
            let _ = writeln!(out, "M190 S{bed_temp} ; wait bed temp");
            let _ = writeln!(out, "M109 S{nozzle_temp} ; wait nozzle temp");
            out.push_str("G28 ; home all axes\n");
        }
        PrinterFlavor::Klipper => {
            let _ = writeln!(
                out,
                "PRINT_START BED={bed_temp} EXTRUDER={nozzle_temp} ; Klipper macro"
            );
            out.push_str("G28 ; home all axes\n");
        }
    }

    let multi_material = tool_count > 1;
    let mut active_plate: Option<usize> = None;
    let mut cur_tool: Option<u8> = None;
    let mut emitted_tool_swaps = 0usize;
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;

    for layer in layers {
        if active_plate != Some(layer.plate_index) {
            let _ = writeln!(out, "; PLATE:{}", layer.plate_index);
            active_plate = Some(layer.plate_index);
        }

        let _ = writeln!(out, "; LAYER:{} Z:{:.2}", layer.layer_index, layer.z_mm);
        let z_clamped = layer.z_mm.clamp(0.0, opts.max_z_mm);
        let mut cur_z = z_clamped as f64;
        let _ = writeln!(out, "G0 Z{z_clamped:.3} F1200");

        let mut last_tag: Option<GcodeFeatureTag> = None;
        let mut seam_cursor = 0usize;

        for m in &layer.moves {
            if m.kind == ToolpathKind::Travel {
                let tx = round4(m.to[0]);
                let ty = round4(m.to[1]);
                if (cur_z - z_clamped as f64).abs() > 1e-3 {
                    let _ = writeln!(out, "G0 Z{z_clamped:.3} F1200");
                    cur_z = z_clamped as f64;
                }
                if (tx - cur_x).hypot(ty - cur_y) >= 1e-4 {
                    let _ = writeln!(out, "G0 X{tx:.4} Y{ty:.4} F{:.0}", m.feed_mm_min);
                    cur_x = tx;
                    cur_y = ty;
                }
                continue;
            }

            // Emit multi-material tool change (T0/T1/...) when tool switches
            if multi_material && cur_tool != Some(m.tool_index) {
                if cur_tool.is_some() {
                    emitted_tool_swaps += 1;
                }
                let _ = writeln!(out, "T{} ; select extruder tool", m.tool_index);
                cur_tool = Some(m.tool_index);
                last_tag = None;
            }

            let fx = round4(m.from[0]);
            let fy = round4(m.from[1]);
            let tx = round4(m.to[0]);
            let ty = round4(m.to[1]);

            // Ensure modal head position matches `m.from` before extruding
            if (fx - cur_x).hypot(fy - cur_y) > 0.005 {
                if (cur_z - z_clamped as f64).abs() > 1e-3 {
                    let _ = writeln!(out, "G0 Z{z_clamped:.3} F1200");
                    cur_z = z_clamped as f64;
                }
                let _ = writeln!(out, "G0 X{fx:.4} Y{fy:.4} F21000");
                cur_x = fx;
                cur_y = fy;
            }

            if m.arc_ij.is_none() && (tx - cur_x).hypot(ty - cur_y) < 0.005 {
                continue; // Absorb sub-5 µm linear slivers into the following move
            }

            // Restore layer Z if previous move was a scarf Z-ramp and this move is flat
            if m.z_override_mm.is_none() && (cur_z - z_clamped as f64).abs() > 1e-3 {
                let _ = writeln!(out, "G0 Z{z_clamped:.3} F1200");
                cur_z = z_clamped as f64;
            }

            if let Some(tag) = feature_tag_for_move(m)
                && last_tag != Some(tag)
            {
                let _ = writeln!(out, "{}", feature_tag_comment(tag));
                last_tag = Some(tag);
            }

            // Emit semantic `; SEAM:` comment right where each loop begins
            while seam_cursor < layer.seams.len() {
                let s = &layer.seams[seam_cursor];
                if (m.from[0] - s.pos[0]).hypot(m.from[1] - s.pos[1]) < 0.02 {
                    let _ = writeln!(
                        out,
                        "; SEAM: {} X{:.4} Y{:.4}",
                        s.face_path,
                        round4(s.pos[0]),
                        round4(s.pos[1])
                    );
                    seam_cursor += 1;
                } else {
                    break;
                }
            }

            if let Some(ij) = m.arc_ij {
                let cmd = if m.clockwise { "G2" } else { "G3" };
                let (i_val, j_val) = if (tx - cur_x).abs() < 1e-6 && ij[0].abs() < 1e-5 {
                    (0.0, 0.5 * (ty - cur_y))
                } else {
                    (round4(ij[0]), round4(ij[1]))
                };
                let r_exact = i_val.hypot(j_val);
                let arc_len = std::f64::consts::PI * r_exact;
                let e_exact = (arc_len
                    * m.width_mm as f64
                    * opts.layer_height_mm.max(0.05) as f64)
                    / FILAMENT_AREA_MM2 as f64;
                let _ = writeln!(
                    out,
                    "{cmd} X{tx:.4} Y{ty:.4} I{i_val:.4} J{j_val:.4} E{e_exact:.6} F{:.0}",
                    m.feed_mm_min
                );
                cur_x = tx;
                cur_y = ty;
            } else {
                let seg_len = (tx - cur_x).hypot(ty - cur_y);
                let full_e = (seg_len
                    * m.width_mm as f64
                    * opts.layer_height_mm.max(0.05) as f64)
                    / FILAMENT_AREA_MM2 as f64;
                let e_exact = if m.scarf {
                    (m.extrusion_mm as f64).clamp(1e-5, full_e.max(1e-5))
                } else {
                    full_e
                };
                if let Some(z_ov) = m.z_override_mm {
                    let tz = z_ov.clamp(0.02, opts.max_z_mm) as f64;
                    let _ = writeln!(
                        out,
                        "G1 X{tx:.4} Y{ty:.4} Z{tz:.3} E{e_exact:.6} F{:.0}",
                        m.feed_mm_min
                    );
                    cur_z = tz;
                } else {
                    let _ = writeln!(
                        out,
                        "G1 X{tx:.4} Y{ty:.4} E{e_exact:.6} F{:.0}",
                        m.feed_mm_min
                    );
                }
                cur_x = tx;
                cur_y = ty;
            }
        }
    }

    out.push_str("M104 S0 ; turn off hotend\n");
    out.push_str("M140 S0 ; turn off heated bed\n");
    out.push_str("G91 ; relative move for safe Z lift\n");
    let final_z = layers.last().map_or(0.0, |l| l.z_mm);
    let lift_z = (opts.max_z_mm - final_z).clamp(0.0, 5.0);
    if lift_z > 0.1 {
        let _ = writeln!(out, "G0 Z{lift_z:.3} F1200");
    }
    out.push_str("G90 ; back to absolute positioning\n");
    out.push_str("M84 ; disable steppers\n");
    out.push_str("; END parts-fab\n");

    (out, emitted_tool_swaps)
}
