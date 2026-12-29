use crate::plate::{
    BedExclusionZone, DEFAULT_MAX_Z_MM, DEFAULT_PLATE_MM, default_bambu_p1s_exclusions,
};
use crate::toolpath::{FILAMENT_AREA_MM2, face_matches_protected};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeOracleSpec {
    pub plate_mm: [f32; 2],
    pub max_z_mm: f32,
    pub exclusion_zones: Vec<BedExclusionZone>,
    pub max_volumetric_speed_mm3_s: f32,
    pub nozzle_mm: f32,
    pub layer_height_mm: f32,
    pub max_arc_error_mm: f32,
    pub protected_seam_faces: Vec<String>,
}

impl Default for GcodeOracleSpec {
    fn default() -> Self {
        Self {
            plate_mm: DEFAULT_PLATE_MM,
            max_z_mm: DEFAULT_MAX_Z_MM,
            exclusion_zones: default_bambu_p1s_exclusions(DEFAULT_PLATE_MM),
            max_volumetric_speed_mm3_s: 15.0,
            nozzle_mm: 0.4,
            layer_height_mm: 0.20,
            max_arc_error_mm: 0.005, // 5 µm max radial error on G2/G3 arcs
            protected_seam_faces: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GcodeOracleReport {
    pub passed: bool,
    pub total_moves: usize,
    pub g2_g3_arcs: usize,
    pub max_arc_error_mm: f32,
    pub peak_flow_mm3_s: f32,
    pub bed_bounds_violations: usize,
    pub exclusion_zone_violations: usize,
    pub flow_violations: usize,
    pub protected_seam_violations: usize,
    #[serde(default)]
    pub scarf_seams: usize,
    #[serde(default)]
    pub reinforced_moves: usize,
    #[serde(default)]
    pub tree_support_moves: usize,
    #[serde(default)]
    pub tool_swaps: usize,
    pub errors: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ActiveFeatureType {
    Other,
    ReinforcedWall,
    ReinforcedInfill,
    TreeSupport,
    ScarfSeam,
}

/// Independent pure-Rust line-by-line G-code kinematic, bed-bounds, exclusion-zone,
/// volumetric flow, `G2`/`G3` arc fidelity (`< 5 µm`), and protected-seam oracle.
pub fn verify_gcode(gcode: &str, spec: &GcodeOracleSpec) -> GcodeOracleReport {
    let mut rep = GcodeOracleReport::default();

    let mut x = 0.0_f64;
    let mut y = 0.0_f64;
    let mut z = 0.0_f64;
    let mut feed_mm_min = 1200.0_f64;
    let mut abs_xyz = true;
    let mut rel_e = true;
    let mut prev_e = 0.0_f64;
    let mut active_feature = ActiveFeatureType::Other;
    let mut active_tool: Option<u32> = None;

    let plate_x = spec.plate_mm[0] as f64;
    let plate_y = spec.plate_mm[1] as f64;
    let max_z = spec.max_z_mm as f64;
    let max_flow = spec.max_volumetric_speed_mm3_s as f64 + 0.05;
    let fil_area = FILAMENT_AREA_MM2 as f64;

    let push_err = |errors: &mut Vec<String>, msg: String| {
        if errors.len() < 64 {
            errors.push(msg);
        }
    };

    for (line_idx, raw_line) in gcode.lines().enumerate() {
        let line_no = line_idx + 1;
        let (code_part, comment_part) = match raw_line.split_once(';') {
            Some((c, cm)) => (c.trim(), Some(cm.trim())),
            None => (raw_line.trim(), None),
        };

        // 1. Check semantic seam comments & `; TYPE:...` feature tags
        if let Some(cm) = comment_part {
            if let Some(ftype) = parse_feature_type_comment(cm) {
                if ftype == ActiveFeatureType::ScarfSeam
                    && active_feature != ActiveFeatureType::ScarfSeam
                {
                    rep.scarf_seams += 1;
                }
                active_feature = ftype;
            }
            if let Some(seam_face) = extract_seam_face_from_comment(cm)
                && face_matches_protected(seam_face, &spec.protected_seam_faces)
            {
                rep.protected_seam_violations += 1;
                push_err(
                    &mut rep.errors,
                    format!("line {line_no}: Z-seam placed on protected face `{seam_face}`"),
                );
            }
        }

        if code_part.is_empty() {
            continue;
        }

        let mut tokens = code_part.split_whitespace();
        let Some(cmd_raw) = tokens.next() else {
            continue;
        };
        let cmd = cmd_raw.to_ascii_uppercase();

        match cmd.as_str() {
            "G90" => {
                abs_xyz = true;
                continue;
            }
            "G91" => {
                abs_xyz = false;
                continue;
            }
            "M83" => {
                rel_e = true;
                continue;
            }
            "M82" => {
                rel_e = false;
                continue;
            }
            "G28" => {
                x = 0.0;
                y = 0.0;
                z = 0.0;
                continue;
            }
            "G92" => {
                for tok in tokens {
                    if let Some((letter, val)) = parse_word(tok) {
                        match letter {
                            'X' => x = val,
                            'Y' => y = val,
                            'Z' => z = val,
                            'E' => prev_e = val,
                            _ => {}
                        }
                    }
                }
                continue;
            }
            "G0" | "G00" | "G1" | "G01" | "G2" | "G02" | "G3" | "G03" => {}
            other
                if other.starts_with('T')
                    && other.len() >= 2
                    && other[1..].chars().all(|c| c.is_ascii_digit()) =>
            {
                if let Ok(tool_id) = other[1..].parse::<u32>() {
                    if let Some(prev) = active_tool
                        && prev != tool_id
                    {
                        rep.tool_swaps += 1;
                    }
                    active_tool = Some(tool_id);
                }
                continue;
            }
            _ => continue,
        }

        let mut wx: Option<f64> = None;
        let mut wy: Option<f64> = None;
        let mut wz: Option<f64> = None;
        let mut wi: Option<f64> = None;
        let mut wj: Option<f64> = None;
        let mut we: Option<f64> = None;
        let mut wf: Option<f64> = None;

        for tok in tokens {
            if let Some((letter, val)) = parse_word(tok) {
                match letter {
                    'X' => wx = Some(val),
                    'Y' => wy = Some(val),
                    'Z' => wz = Some(val),
                    'I' => wi = Some(val),
                    'J' => wj = Some(val),
                    'E' => we = Some(val),
                    'F' => wf = Some(val),
                    _ => {}
                }
            }
        }

        if let Some(f) = wf
            && f > 0.0
        {
            feed_mm_min = f;
        }

        let nx = match wx {
            Some(v) => {
                if abs_xyz {
                    v
                } else {
                    x + v
                }
            }
            None => x,
        };
        let ny = match wy {
            Some(v) => {
                if abs_xyz {
                    v
                } else {
                    y + v
                }
            }
            None => y,
        };
        let nz = match wz {
            Some(v) => {
                if abs_xyz {
                    v
                } else {
                    z + v
                }
            }
            None => z,
        };

        let delta_e = match we {
            Some(e) => {
                if rel_e {
                    e
                } else {
                    let de = e - prev_e;
                    prev_e = e;
                    de
                }
            }
            None => 0.0,
        };

        let is_extruding = delta_e > 1e-6;
        let is_arc = matches!(cmd.as_str(), "G2" | "G02" | "G3" | "G03");
        let is_cw = matches!(cmd.as_str(), "G2" | "G02");

        rep.total_moves += 1;
        if is_extruding {
            match active_feature {
                ActiveFeatureType::ReinforcedWall | ActiveFeatureType::ReinforcedInfill => {
                    rep.reinforced_moves += 1;
                }
                ActiveFeatureType::TreeSupport => {
                    rep.tree_support_moves += 1;
                }
                ActiveFeatureType::ScarfSeam | ActiveFeatureType::Other => {}
            }
        }

        // 2. Bed bounds verification: [0, plate_x] x [0, plate_y] x [0, max_z]
        let out_of_bounds = |px: f64, py: f64, pz: f64| -> bool {
            px < -1e-3
                || px > plate_x + 1e-3
                || py < -1e-3
                || py > plate_y + 1e-3
                || pz < -1e-3
                || pz > max_z + 1e-3
        };

        if out_of_bounds(nx, ny, nz) {
            rep.bed_bounds_violations += 1;
            push_err(
                &mut rep.errors,
                format!(
                    "line {line_no}: move target ({nx:.3}, {ny:.3}, {nz:.3}) exceeds build volume [0..{plate_x:.1}, 0..{plate_y:.1}, 0..{max_z:.1}]"
                ),
            );
        }

        let mut move_len = (nx - x).hypot(ny - y);

        if is_arc {
            rep.g2_g3_arcs += 1;
            let i_val = wi.unwrap_or(0.0);
            let j_val = wj.unwrap_or(0.0);
            let cx = x + i_val;
            let cy = y + j_val;
            let r_start = (x - cx).hypot(y - cy);
            let r_end = (nx - cx).hypot(ny - cy);
            let arc_err = (r_start - r_end).abs();

            rep.max_arc_error_mm = rep.max_arc_error_mm.max(arc_err as f32);

            if r_start < 1e-6 || arc_err > spec.max_arc_error_mm as f64 {
                push_err(
                    &mut rep.errors,
                    format!(
                        "line {line_no}: {cmd} arc radial error {arc_err:.5} mm exceeds limit {:.5} mm (r_start={r_start:.4}, r_end={r_end:.4})",
                        spec.max_arc_error_mm
                    ),
                );
            }

            // Compute exact arc sweep angle and verify arc points against bed bounds & exclusion zones
            let a_start = (y - cy).atan2(x - cx);
            let a_end = (ny - cy).atan2(nx - cx);
            let mut sweep = if is_cw {
                a_start - a_end
            } else {
                a_end - a_start
            };
            if sweep <= 1e-7 {
                sweep += TAU;
            }
            let r_avg = 0.5 * (r_start + r_end);
            move_len = r_avg * sweep;

            let samples = 16usize;
            let mut arc_oob = false;
            let mut arc_ez = false;
            for s in 0..=samples {
                let frac = s as f64 / samples as f64;
                let ang = if is_cw {
                    a_start - sweep * frac
                } else {
                    a_start + sweep * frac
                };
                let sx = cx + r_avg * ang.cos();
                let sy = cy + r_avg * ang.sin();
                if !arc_oob && out_of_bounds(sx, sy, nz) {
                    arc_oob = true;
                    rep.bed_bounds_violations += 1;
                    push_err(
                        &mut rep.errors,
                        format!(
                            "line {line_no}: {cmd} arc sweeps outside build plate at ({sx:.3}, {sy:.3})"
                        ),
                    );
                }
                if is_extruding
                    && !arc_ez
                    && spec
                        .exclusion_zones
                        .iter()
                        .any(|ez| ez.contains_point([sx as f32, sy as f32]))
                {
                    arc_ez = true;
                    rep.exclusion_zone_violations += 1;
                    push_err(
                        &mut rep.errors,
                        format!(
                            "line {line_no}: extruding {cmd} arc enters bed exclusion zone at ({sx:.3}, {sy:.3})"
                        ),
                    );
                }
            }
        } else if is_extruding {
            // 3. Linear extruding segment exclusion-zone check
            let a_pt = [x as f32, y as f32];
            let b_pt = [nx as f32, ny as f32];
            for ez in &spec.exclusion_zones {
                if ez.intersects_segment(a_pt, b_pt) {
                    rep.exclusion_zone_violations += 1;
                    push_err(
                        &mut rep.errors,
                        format!(
                            "line {line_no}: extruding move ({x:.2},{y:.2})->({nx:.2},{ny:.2}) enters exclusion zone `{}`",
                            ez.name
                        ),
                    );
                    break;
                }
            }
        }

        // 4. Volumetric flow check on extruding moves
        if is_extruding && move_len > 1e-5 {
            let v_mm_s = feed_mm_min / 60.0;
            let flow_from_e = (delta_e * fil_area / move_len) * v_mm_s;
            let flow_nominal = (spec.nozzle_mm as f64) * (spec.layer_height_mm as f64) * v_mm_s;
            let flow = flow_from_e.max(flow_nominal);
            rep.peak_flow_mm3_s = rep.peak_flow_mm3_s.max(flow as f32);

            if flow > max_flow {
                rep.flow_violations += 1;
                push_err(
                    &mut rep.errors,
                    format!(
                        "line {line_no}: volumetric flow {flow:.2} mm³/s exceeds limit {:.2} mm³/s (F{feed_mm_min:.0})",
                        spec.max_volumetric_speed_mm3_s
                    ),
                );
            }
        }

        x = nx;
        y = ny;
        z = nz;
    }

    rep.passed = rep.bed_bounds_violations == 0
        && rep.exclusion_zone_violations == 0
        && rep.flow_violations == 0
        && rep.protected_seam_violations == 0
        && rep.max_arc_error_mm <= spec.max_arc_error_mm
        && rep.errors.is_empty();

    rep
}

fn parse_feature_type_comment(comment: &str) -> Option<ActiveFeatureType> {
    let trimmed = comment.trim();
    let rest = trimmed
        .strip_prefix("TYPE:")
        .or_else(|| trimmed.strip_prefix("type:"))?
        .trim()
        .to_ascii_uppercase();
    let tag = rest.split_whitespace().next().unwrap_or("");
    let ftype = match tag {
        "REINFORCED-WALL" => ActiveFeatureType::ReinforcedWall,
        "REINFORCED-INFILL" => ActiveFeatureType::ReinforcedInfill,
        "TREE-SUPPORT" => ActiveFeatureType::TreeSupport,
        "SCARF-SEAM" => ActiveFeatureType::ScarfSeam,
        _ => ActiveFeatureType::Other,
    };
    Some(ftype)
}

fn extract_seam_face_from_comment(comment: &str) -> Option<&str> {
    let trimmed = comment.trim();
    let rest = trimmed
        .strip_prefix("SEAM:")
        .or_else(|| trimmed.strip_prefix("seam:"))?;
    rest.split_whitespace().next().filter(|s| !s.is_empty())
}

fn parse_word(tok: &str) -> Option<(char, f64)> {
    let mut chars = tok.chars();
    let letter = chars.next()?.to_ascii_uppercase();
    let rest = chars.as_str();
    let val = rest.parse::<f64>().ok()?;
    Some((letter, val))
}
