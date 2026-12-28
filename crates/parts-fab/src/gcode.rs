use crate::infill::{InfillPattern, generate_plate_supports};
use crate::oracle::{GcodeOracleReport, GcodeOracleSpec, verify_gcode};
use crate::plate::{
    BedExclusionZone, DEFAULT_MAX_Z_MM, DEFAULT_PLATE_MM, PlateLayout,
    default_bambu_p1s_exclusions, nest_printed_parts,
};
use crate::slicer::{FaceLookup, extract_part_triangles, slice_placed_part_at_z};
use crate::toolpath::{
    FILAMENT_AREA_MM2, LayerToolpath, ToolpathKind, ToolpathParams, build_layer_toolpath,
    parse_seam_directives,
};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::fmt::Write as FmtWrite;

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

/// Full pure-Rust Direct B-Rep slicer:
/// nests printed parts across 1..N build plates avoiding exclusion zones, slices every layer
/// preserving exact analytic cylinders for native `G2`/`G3` circular arcs, generates
/// Arachne variable-width perimeters + Gyroid/Grid infill + supports + semantic Z-seams,
/// emits Bambu P1S / Klipper `.gcode`, and verifies the text with `verify_gcode`.
pub fn slice_model(doc: &PartDoc, mesh: &SceneMesh, opts: &SliceOptions) -> SlicedBuild {
    let layer_h = opts.layer_height_mm.max(0.05);
    let protected_faces = merged_protected_faces(doc, opts);

    let plates = nest_printed_parts(mesh, opts.plate_mm, opts.max_z_mm, &opts.exclusion_zones);
    let part_tris = extract_part_triangles(mesh);
    let faces = FaceLookup::from_mesh(mesh);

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
    };

    let mut all_layers: Vec<LayerToolpath> = Vec::new();
    let mut total_arcs = 0usize;
    let mut total_extrusion_mm = 0.0_f32;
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

        let supports_per_layer = if opts.supports {
            generate_plate_supports(
                &sliced_plate_layers,
                opts.plate_mm,
                &opts.exclusion_zones,
                opts.nozzle_mm,
            )
        } else {
            vec![Vec::new(); n_layers]
        };

        let mut head_pos = [0.0_f32, 0.0_f32];
        for (layer_idx, part_layers) in sliced_plate_layers.iter().enumerate() {
            let z_bed = (layer_idx as f32 + 0.5) * layer_h;
            let lt = build_layer_toolpath(
                plate.plate_index,
                layer_idx,
                z_bed,
                part_layers,
                &supports_per_layer[layer_idx],
                &tp_params,
                &mut head_pos,
            );
            total_arcs += lt.arc_count;
            total_extrusion_mm += lt.extrusion_mm;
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

    let gcode = emit_gcode(
        doc,
        opts,
        &plates,
        &all_layers,
        total_arcs,
        total_mass_g,
        est_print_time_sec,
    );

    let oracle_spec = opts.oracle_spec(protected_faces);
    let oracle = verify_gcode(&gcode, &oracle_spec);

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
    }
}

/// Interactive single-layer preview (`< 15 ms`) for live color-coded G-code toolpath rendering
/// in the `Build It` UI!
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
    };

    let mut head_pos = [0.0_f32, 0.0_f32];
    let lt = build_layer_toolpath(
        plate.plate_index,
        layer_idx,
        z_bed,
        &part_layers,
        &[],
        &tp_params,
        &mut head_pos,
    );

    let gcode = emit_gcode(
        doc,
        opts,
        std::slice::from_ref(&plate),
        std::slice::from_ref(&lt),
        lt.arc_count,
        (lt.extrusion_mm * FILAMENT_AREA_MM2 / 1000.0) * opts.filament_density_g_cm3,
        lt.est_seconds,
    );
    let oracle = verify_gcode(&gcode, &opts.oracle_spec(protected_faces));

    (lt, plate, oracle)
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

fn feature_type_comment(kind: ToolpathKind) -> &'static str {
    match kind {
        ToolpathKind::OuterPerimeter => "; TYPE:OUTER-WALL",
        ToolpathKind::InnerPerimeter => "; TYPE:INNER-WALL",
        ToolpathKind::AnalyticBoreArc => "; TYPE:ANALYTIC-BORE-ARC",
        ToolpathKind::Infill => "; TYPE:INFILL",
        ToolpathKind::Support => "; TYPE:SUPPORT",
        ToolpathKind::Travel => "",
    }
}

#[inline]
fn round4(v: f32) -> f64 {
    (v as f64 * 10_000.0).round() / 10_000.0
}

fn emit_gcode(
    doc: &PartDoc,
    opts: &SliceOptions,
    plates: &[PlateLayout],
    layers: &[LayerToolpath],
    total_arcs: usize,
    total_mass_g: f32,
    est_time_sec: f32,
) -> String {
    let est_cap = layers.iter().map(|l| l.moves.len() * 44).sum::<usize>() + 1024;
    let mut out = String::with_capacity(est_cap);

    let (bed_temp, nozzle_temp) = material_temps(&doc.material);
    let flavor_tag = match opts.printer_flavor {
        PrinterFlavor::BambuP1S => "BambuP1S",
        PrinterFlavor::Klipper => "Klipper",
    };

    let _ = writeln!(out, "; Generated by parts-fab Direct B-Rep Slicer");
    let _ = writeln!(out, "; MODEL: {}", doc.title);
    let _ = writeln!(out, "; PRINTER: {} ({flavor_tag})", doc.printer_profile);
    let _ = writeln!(out, "; MATERIAL: {}", doc.material);
    let _ = writeln!(out, "; NOZZLE_MM: {:.2}", opts.nozzle_mm);
    let _ = writeln!(out, "; LAYER_HEIGHT_MM: {:.2}", opts.layer_height_mm);
    let _ = writeln!(out, "; LAYER_COUNT: {}", layers.len());
    let _ = writeln!(out, "; PLATE_COUNT: {}", plates.len());
    let _ = writeln!(out, "; G2_G3_ARCS: {total_arcs}");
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

    let mut active_plate: Option<usize> = None;
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;

    for layer in layers {
        if active_plate != Some(layer.plate_index) {
            let _ = writeln!(out, "; PLATE:{}", layer.plate_index);
            active_plate = Some(layer.plate_index);
        }

        let _ = writeln!(out, "; LAYER:{} Z:{:.2}", layer.layer_index, layer.z_mm);
        let z_clamped = layer.z_mm.clamp(0.0, opts.max_z_mm);
        let _ = writeln!(out, "G0 Z{z_clamped:.3} F1200");

        let mut last_kind: Option<ToolpathKind> = None;
        let mut seam_cursor = 0usize;

        for m in &layer.moves {
            if m.kind == ToolpathKind::Travel {
                let tx = round4(m.to[0]);
                let ty = round4(m.to[1]);
                if (tx - cur_x).hypot(ty - cur_y) >= 1e-4 {
                    let _ = writeln!(out, "G0 X{tx:.4} Y{ty:.4} F{:.0}", m.feed_mm_min);
                    cur_x = tx;
                    cur_y = ty;
                }
                continue;
            }

            let fx = round4(m.from[0]);
            let fy = round4(m.from[1]);
            let tx = round4(m.to[0]);
            let ty = round4(m.to[1]);

            // Ensure modal head position matches `m.from` before extruding
            if (fx - cur_x).hypot(fy - cur_y) > 0.005 {
                let _ = writeln!(out, "G0 X{fx:.4} Y{fy:.4} F21000");
                cur_x = fx;
                cur_y = fy;
            }

            if m.arc_ij.is_none() && (tx - cur_x).hypot(ty - cur_y) < 0.005 {
                continue; // Absorb sub-5 µm linear slivers into the following move
            }

            if last_kind != Some(m.kind) {
                let comment = feature_type_comment(m.kind);
                if !comment.is_empty() {
                    let _ = writeln!(out, "{comment}");
                }
                last_kind = Some(m.kind);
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
                // Exact rounded midpoint center for 180° arcs guarantees < 0.1 µm radial error!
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
                let e_exact = (seg_len
                    * m.width_mm as f64
                    * opts.layer_height_mm.max(0.05) as f64)
                    / FILAMENT_AREA_MM2 as f64;
                let _ = writeln!(
                    out,
                    "G1 X{tx:.4} Y{ty:.4} E{e_exact:.6} F{:.0}",
                    m.feed_mm_min
                );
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

    out
}
