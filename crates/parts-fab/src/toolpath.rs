use crate::infill::{
    InfillPattern, PlateStressCircle, generate_infill_polylines_with_stress_zones,
};
use crate::plate::BedExclusionZone;
use crate::purge::build_purge_tower_polylines;
use crate::slicer::{
    AnalyticArcCircle, SlicedLoop, SlicedPartLayer, min_dist_to_loops, offset_loop_into_solid,
    point_in_solid, point_to_segment_dist_sq, signed_area_2d,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::f32::consts::PI;

pub const FILAMENT_DIAMETER_MM: f32 = 1.75;
pub const FILAMENT_AREA_MM2: f32 = PI * 0.875 * 0.875;

type PerimeterShell = (Vec<[f32; 2]>, Vec<String>, f32, ToolpathKind);
type VariableBead = ([f32; 2], [f32; 2], f32, String);
type ScarfSubSeg = ([f32; 2], [f32; 2], f32, f32, String);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SupportStyle {
    #[default]
    Grid,
    Tree,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SeamStyle {
    #[default]
    Aligned,
    Scarf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ToolpathKind {
    OuterPerimeter,
    InnerPerimeter,
    AnalyticBoreArc,
    Infill,
    Support,
    Travel,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolpathMove {
    pub kind: ToolpathKind,
    pub from: [f32; 2],
    pub to: [f32; 2],
    pub arc_ij: Option<[f32; 2]>,
    pub clockwise: bool,
    pub width_mm: f32,
    pub feed_mm_min: f32,
    pub extrusion_mm: f32,
    pub face_path: Option<String>,
    #[serde(default)]
    pub reinforced: bool,
    #[serde(default)]
    pub scarf: bool,
    #[serde(default)]
    pub tree_support: bool,
    #[serde(default)]
    pub prime_tower: bool,
    #[serde(default)]
    pub z_override_mm: Option<f32>,
    #[serde(default)]
    pub tool_index: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SeamMarker {
    pub pos: [f32; 2],
    pub face_path: String,
    pub protected_avoided: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LayerToolpath {
    pub layer_index: usize,
    pub z_mm: f32,
    pub plate_index: usize,
    pub moves: Vec<ToolpathMove>,
    pub seams: Vec<SeamMarker>,
    pub arc_count: usize,
    pub seam_on_protected_count: usize,
    pub extrusion_mm: f32,
    pub est_seconds: f32,
    #[serde(default)]
    pub reinforced_moves: usize,
    #[serde(default)]
    pub scarf_moves: usize,
    #[serde(default)]
    pub tree_support_moves: usize,
}

#[derive(Debug, Clone)]
pub struct ToolpathParams {
    pub nozzle_mm: f32,
    pub layer_height_mm: f32,
    pub wall_loops: usize,
    pub infill_pattern: InfillPattern,
    pub infill_density: f32,
    pub vertical_bore_undersize_mm: f32,
    pub max_volumetric_speed_mm3_s: f32,
    pub protected_seam_faces: Vec<String>,
    pub plate_mm: [f32; 2],
    pub exclusion_zones: Vec<BedExclusionZone>,
    pub seam_style: SeamStyle,
    pub scarf_length_mm: f32,
    pub tree_supports: bool,
    pub stress_circles_by_part: HashMap<u32, Vec<PlateStressCircle>>,
    pub part_tools: HashMap<u32, u8>,
    pub default_layer_tool: u8,
    pub support_tool: u8,
    pub purge_tower_bounds: Option<[f32; 4]>,
    pub multi_material: bool,
}

/// Parse `seam away from <face_pattern>` directives from `.parts` source text.
pub fn parse_seam_directives(source: &str) -> Vec<String> {
    let mut out = Vec::new();
    for raw_line in source.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        let lower = line.to_ascii_lowercase();
        let Some(pos) = lower.find("seam away from") else {
            continue;
        };
        let rest = line[pos + "seam away from".len()..].trim();
        for tok in rest.split([',', ';']) {
            let cleaned = tok.trim().trim_matches(|c| c == '"' || c == '\'' || c == '}');
            if !cleaned.is_empty() && !out.iter().any(|e: &String| e.eq_ignore_ascii_case(cleaned))
            {
                out.push(cleaned.to_string());
            }
        }
    }
    out
}

/// Semantic face matcher shared identically between seam placement and G-code oracle!
/// - Matches exact path (`body.outer` matches `body.outer`, NOT `body.outer[1]`)
/// - Matches dot-prefixed child paths (`housing.front` matches `housing.front.top`)
/// - Matches `.front` semantic alias (`housing.front` matches `housing.tower_front`, `housing.seat_rim_front`)
/// - Matches bare role token (`front` matches `*.front` and `*_front`)
pub fn face_matches_protected(face_path: &str, protected: &[String]) -> bool {
    let fp = face_path.trim().to_ascii_lowercase();
    if fp.is_empty() {
        return false;
    }
    for raw_pat in protected {
        let pat = raw_pat.trim().to_ascii_lowercase();
        if pat.is_empty() {
            continue;
        }
        if fp == pat {
            return true;
        }
        if fp.starts_with(&pat) && fp.as_bytes().get(pat.len()) == Some(&b'.') {
            return true;
        }
        if let Some((prefix, role)) = pat.rsplit_once('.') {
            let directional =
                matches!(role, "front" | "back" | "left" | "right" | "top" | "bottom");
            if directional
                && let Some(rest) = fp.strip_prefix(&format!("{prefix}."))
                && (rest == role
                    || rest.ends_with(&format!("_{role}"))
                    || rest.starts_with(&format!("{role}_")))
            {
                return true;
            }
        } else {
            let tail = fp.rsplit('.').next().unwrap_or(&fp);
            if tail == pat || tail.ends_with(&format!("_{pat}")) {
                return true;
            }
        }
    }
    false
}

/// Compute flow-clamped feedrate in mm/min respecting `max_volumetric_speed_mm3_s`.
#[inline]
pub fn clamp_feed_for_flow(
    desired_mm_s: f32,
    width_mm: f32,
    nozzle_mm: f32,
    layer_h: f32,
    max_vol_mm3_s: f32,
) -> f32 {
    let eff_w = width_mm.max(nozzle_mm).max(0.1);
    let eff_h = layer_h.max(0.05);
    let max_speed_mm_s = ((max_vol_mm3_s * 0.96) / (eff_w * eff_h)).max(8.0);
    desired_mm_s.min(max_speed_mm_s) * 60.0
}

#[inline]
pub fn extrusion_for_move(length_mm: f32, width_mm: f32, layer_h: f32) -> f32 {
    (length_mm * width_mm * layer_h) / FILAMENT_AREA_MM2
}

#[inline]
fn segment_in_stress_zone(a: [f32; 2], b: [f32; 2], zones: &[PlateStressCircle], margin: f32) -> bool {
    zones.iter().any(|z| {
        let r = (z.radius_mm + margin).max(0.0);
        point_to_segment_dist_sq(z.center_xy, a, b) <= r * r
    })
}

/// Exact analytical intersection of 2D line segment `a -> b` with a circle `(center, radius)`.
fn clip_segment_to_circle(
    a: [f32; 2],
    b: [f32; 2],
    center: [f32; 2],
    radius: f32,
) -> Option<([f32; 2], [f32; 2])> {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let fx = a[0] - center[0];
    let fy = a[1] - center[1];
    let aa = dx * dx + dy * dy;
    if aa < 1e-10 {
        return None;
    }
    let bb = 2.0 * (fx * dx + fy * dy);
    let cc = fx * fx + fy * fy - radius * radius;
    let disc = bb * bb - 4.0 * aa * cc;
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t0 = ((-bb - s) / (2.0 * aa)).clamp(0.0, 1.0);
    let t1 = ((-bb + s) / (2.0 * aa)).clamp(0.0, 1.0);
    if t1 - t0 < 1e-4 {
        return None;
    }
    let pa = [a[0] + dx * t0, a[1] + dy * t0];
    let pb = [a[0] + dx * t1, a[1] + dy * t1];
    if (pb[0] - pa[0]).hypot(pb[1] - pa[1]) >= 0.15 {
        Some((pa, pb))
    } else {
        None
    }
}

#[inline]
fn loop_near_stress_zone(pts: &[[f32; 2]], zones: &[PlateStressCircle], margin: f32) -> bool {
    let n = pts.len();
    if zones.is_empty() || n < 2 {
        return false;
    }
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        if segment_in_stress_zone(a, b, zones, margin) {
            return true;
        }
    }
    false
}

/// Build the complete ordered toolpath for a single layer on one plate, including:
/// - Calibrated native `G2`/`G3` circular arcs on vertical analytic bores & bosses,
/// - Concentric + Arachne variable-width perimeters + FEA local `+2` reinforced walls,
/// - Semantic named-face Z-seam avoidance + optional smooth Z+E Scarf-Joint seams,
/// - Gyroid or Grid clipped infill + FEA `2×` denser localized reinforced infill,
/// - Clipped Grid or Organic Tree supports,
/// - Multi-material smart tool ordering & prime tower extrusion,
/// - Deterministic trapezoidal kinematic time estimation.
#[allow(clippy::too_many_arguments)]
pub fn build_layer_toolpath(
    plate_index: usize,
    layer_index: usize,
    z_mm: f32,
    part_layers: &[SlicedPartLayer],
    support_polylines: &[Vec<[f32; 2]>],
    params: &ToolpathParams,
    head_pos: &mut [f32; 2],
    active_tool: &mut Option<u8>,
) -> LayerToolpath {
    let mut moves: Vec<ToolpathMove> = Vec::new();
    let mut seams: Vec<SeamMarker> = Vec::new();
    let mut arc_count = 0usize;
    let mut seam_on_protected_count = 0usize;

    let nozzle = params.nozzle_mm.max(0.15);
    let layer_h = params.layer_height_mm.max(0.05);
    let walls = params.wall_loops.max(1);

    let feed_outer = clamp_feed_for_flow(
        110.0,
        nozzle,
        nozzle,
        layer_h,
        params.max_volumetric_speed_mm3_s,
    );
    let feed_arc = clamp_feed_for_flow(
        85.0,
        nozzle,
        nozzle,
        layer_h,
        params.max_volumetric_speed_mm3_s,
    );
    let feed_inner = clamp_feed_for_flow(
        145.0,
        nozzle,
        nozzle,
        layer_h,
        params.max_volumetric_speed_mm3_s,
    );
    let feed_infill = clamp_feed_for_flow(
        170.0,
        nozzle,
        nozzle,
        layer_h,
        params.max_volumetric_speed_mm3_s,
    );
    let feed_support = clamp_feed_for_flow(
        130.0,
        nozzle,
        nozzle,
        layer_h,
        params.max_volumetric_speed_mm3_s,
    );
    let feed_travel = 21000.0_f32; // 350 mm/s

    let move_safe = |a: [f32; 2], b: [f32; 2]| -> bool {
        let in_bed = |p: [f32; 2]| {
            p[0] >= 0.0
                && p[0] <= params.plate_mm[0]
                && p[1] >= 0.0
                && p[1] <= params.plate_mm[1]
        };
        in_bed(a)
            && in_bed(b)
            && !params
                .exclusion_zones
                .iter()
                .any(|ez| ez.intersects_segment(a, b))
    };

    // Order parts on this layer by tool so whichever tool is already loaded prints FIRST
    // (halving tool swaps per layer just like modern multi-material slicers!).
    let mut ordered_parts: Vec<(&SlicedPartLayer, u8)> = part_layers
        .iter()
        .map(|pl| {
            let t = if params.multi_material {
                params
                    .part_tools
                    .get(&pl.part_id)
                    .copied()
                    .unwrap_or(params.default_layer_tool)
            } else {
                0
            };
            (pl, t)
        })
        .collect();
    if params.multi_material && ordered_parts.len() > 1 {
        let cur_t = active_tool.unwrap_or(0);
        ordered_parts.sort_by_key(|&(_, t)| if t == cur_t { 0u8 } else { 1u8 + t });
    }

    let mut tower_printed_this_layer = false;

    let emit_tower = |tool_idx: u8,
                      swapped: bool,
                      head_pos: &mut [f32; 2],
                      moves: &mut Vec<ToolpathMove>| {
        if let Some(tb) = params.purge_tower_bounds {
            let tower_lines = build_purge_tower_polylines(tb, layer_index, nozzle, swapped);
            for line in tower_lines {
                emit_polyline_tagged(
                    &line,
                    ToolpathKind::Support,
                    nozzle,
                    layer_h,
                    feed_support,
                    feed_travel,
                    &move_safe,
                    head_pos,
                    moves,
                    false,
                    false,
                    true,
                    tool_idx,
                );
            }
        }
    };

    for (part, tool_idx) in ordered_parts {
        // Trigger prime tower flush whenever tool switches on a multi-material build
        if params.multi_material {
            let switched = active_tool.is_some_and(|prev| prev != tool_idx);
            *active_tool = Some(tool_idx);
            if switched {
                emit_tower(tool_idx, true, head_pos, &mut moves);
                tower_printed_this_layer = true;
            }
        }

        let part_zones: &[PlateStressCircle] = params
            .stress_circles_by_part
            .get(&part.part_id)
            .map(Vec::as_slice)
            .unwrap_or(&[]);

        let mut arachne_seen: HashSet<(i32, i32)> = HashSet::new();

        // 1. Perimeters: emit inner walls + localized FEA reinforced walls first, then outer wall
        for lp in &part.loops {
            if let Some(circle) = &lp.analytic_circle {
                emit_analytic_circle_walls(
                    circle,
                    &part.loops,
                    walls,
                    nozzle,
                    layer_h,
                    params,
                    part_zones,
                    tool_idx,
                    feed_arc,
                    feed_inner,
                    feed_travel,
                    head_pos,
                    &mut moves,
                    &mut seams,
                    &mut arc_count,
                    &mut seam_on_protected_count,
                );
                continue;
            }

            // General polygonal loop: build concentric wall shells
            let mut shells: Vec<PerimeterShell> = Vec::new();
            let first_offset = nozzle * 0.5;
            if let Some((pts0, paths0)) =
                offset_loop_into_solid(&lp.points, &lp.face_paths, first_offset, lp.is_hole)
            {
                shells.push((pts0, paths0, nozzle, ToolpathKind::OuterPerimeter));
            } else {
                // Ultra-thin contour fallback: follow raw loop at reduced width
                shells.push((
                    lp.points.clone(),
                    lp.face_paths.clone(),
                    (nozzle * 0.85).clamp(0.30, 0.68),
                    ToolpathKind::OuterPerimeter,
                ));
            }

            for w in 1..walls {
                let inset_w = nozzle * (0.5 + w as f32);
                if let Some((ptsw, pathsw)) =
                    offset_loop_into_solid(&lp.points, &lp.face_paths, inset_w, lp.is_hole)
                {
                    if loop_stays_in_solid(&ptsw, &part.loops, nozzle * 0.35) {
                        shells.push((ptsw, pathsw, nozzle, ToolpathKind::InnerPerimeter));
                    } else {
                        break;
                    }
                } else {
                    break;
                }
            }

            // FEA stress-zone local wall boosting: up to +2 extra localized reinforced walls!
            let near_stress = loop_near_stress_zone(
                &lp.points,
                part_zones,
                (walls as f32 + 2.5) * nozzle,
            );
            let mut extra_reinforced_shells: Vec<(Vec<[f32; 2]>, Vec<String>)> = Vec::new();
            if near_stress {
                for extra_w in walls..(walls + 2) {
                    let inset_w = nozzle * (0.5 + extra_w as f32);
                    if let Some((ptsw, pathsw)) =
                        offset_loop_into_solid(&lp.points, &lp.face_paths, inset_w, lp.is_hole)
                    {
                        if loop_stays_in_solid(&ptsw, &part.loops, nozzle * 0.30) {
                            extra_reinforced_shells.push((ptsw, pathsw));
                        } else {
                            break;
                        }
                    } else {
                        break;
                    }
                }
            }

            // Emit localized +2 extra reinforced wall segments clipped cleanly to each stress zone
            let mut emitted_extra_reinforced = false;
            for (rpts, rpaths) in extra_reinforced_shells.into_iter().rev() {
                let rn = rpts.len();
                for step in 0..rn {
                    let i0 = step;
                    let i1 = (step + 1) % rn;
                    let a = rpts[i0];
                    let b = rpts[i1];
                    let fp = rpaths.get(i0).cloned().unwrap_or_else(|| "wall".to_string());
                    for z in part_zones {
                        let Some((ca, cb)) =
                            clip_segment_to_circle(a, b, z.center_xy, z.radius_mm + nozzle * 1.5)
                        else {
                            continue;
                        };
                        let dist = (cb[0] - ca[0]).hypot(cb[1] - ca[1]);
                        if dist < 0.15 || !move_safe(ca, cb) {
                            continue;
                        }
                        push_travel(&mut moves, head_pos, ca, feed_travel, tool_idx);
                        moves.push(ToolpathMove {
                            kind: ToolpathKind::InnerPerimeter,
                            from: ca,
                            to: cb,
                            arc_ij: None,
                            clockwise: false,
                            width_mm: nozzle,
                            feed_mm_min: feed_inner,
                            extrusion_mm: extrusion_for_move(dist, nozzle, layer_h),
                            face_path: Some(fp.clone()),
                            reinforced: true,
                            scarf: false,
                            tree_support: false,
                            prime_tower: false,
                            z_override_mm: None,
                            tool_index: tool_idx,
                        });
                        *head_pos = cb;
                        emitted_extra_reinforced = true;
                    }
                }
            }

            // Arachne-style variable-width gap fill when remaining opposite-wall gap is in [0.6..1.8]*nozzle
            let walls_placed = shells.len();
            if let Some((last_pts, last_paths, _, _)) = shells.last() {
                let medial_beads = extract_arachne_variable_beads(
                    last_pts,
                    last_paths,
                    &part.loops,
                    nozzle,
                    walls_placed,
                    &mut arachne_seen,
                );
                for (a, b, var_width, fpath) in medial_beads {
                    if !move_safe(a, b) {
                        continue;
                    }
                    let dist = (b[0] - a[0]).hypot(b[1] - a[1]);
                    if dist < 0.25 {
                        continue;
                    }
                    let is_reinf = near_stress
                        && segment_in_stress_zone(a, b, part_zones, nozzle * 1.2);
                    push_travel(&mut moves, head_pos, a, feed_travel, tool_idx);
                    let f_var = clamp_feed_for_flow(
                        120.0,
                        var_width,
                        nozzle,
                        layer_h,
                        params.max_volumetric_speed_mm3_s,
                    );
                    moves.push(ToolpathMove {
                        kind: ToolpathKind::InnerPerimeter,
                        from: a,
                        to: b,
                        arc_ij: None,
                        clockwise: false,
                        width_mm: var_width,
                        feed_mm_min: f_var,
                        extrusion_mm: extrusion_for_move(dist, var_width, layer_h),
                        face_path: Some(fpath),
                        reinforced: is_reinf,
                        scarf: false,
                        tree_support: false,
                        prime_tower: false,
                        z_override_mm: None,
                        tool_index: tool_idx,
                    });
                    *head_pos = b;
                }
            }

            // Emit inner walls first, then outer perimeter last (cleaner dimensional finish!)
            for (pts, fpaths, width, kind) in shells.into_iter().rev() {
                let (seam_idx, seam_face, is_protected) =
                    choose_seam_vertex(&pts, &fpaths, &params.protected_seam_faces);

                if kind == ToolpathKind::OuterPerimeter {
                    if is_protected {
                        seam_on_protected_count += 1;
                    }
                    seams.push(SeamMarker {
                        pos: pts[seam_idx],
                        face_path: seam_face.clone(),
                        protected_avoided: !params.protected_seam_faces.is_empty() && !is_protected,
                    });
                }

                let start = pts[seam_idx];
                push_travel(&mut moves, head_pos, start, feed_travel, tool_idx);
                let feed = if kind == ToolpathKind::OuterPerimeter {
                    feed_outer
                } else {
                    feed_inner
                };

                // Scarf-Joint Seam on OuterPerimeter when `seam_style == SeamStyle::Scarf`
                if kind == ToolpathKind::OuterPerimeter && params.seam_style == SeamStyle::Scarf {
                    emit_scarf_outer_loop(
                        &pts,
                        &fpaths,
                        seam_idx,
                        &seam_face,
                        width,
                        layer_h,
                        z_mm,
                        feed_outer,
                        params.scarf_length_mm,
                        tool_idx,
                        &move_safe,
                        head_pos,
                        &mut moves,
                    );
                    continue;
                }

                let n = pts.len();
                for step in 0..n {
                    let i0 = (seam_idx + step) % n;
                    let i1 = (seam_idx + step + 1) % n;
                    let a = pts[i0];
                    let b = pts[i1];
                    let dist = (b[0] - a[0]).hypot(b[1] - a[1]);
                    if dist < 1e-4 || !move_safe(a, b) {
                        continue;
                    }
                    let fp = fpaths
                        .get(i0)
                        .cloned()
                        .unwrap_or_else(|| seam_face.clone());
                    // On thin walls where +2 extra offset shells could not fit inside solid,
                    // reinforce existing inner perimeter moves passing through the stress zone
                    let is_reinf = near_stress
                        && !emitted_extra_reinforced
                        && kind == ToolpathKind::InnerPerimeter
                        && segment_in_stress_zone(a, b, part_zones, nozzle * 1.2);
                    let eff_w = if is_reinf {
                        (width * 1.15).min(0.62)
                    } else {
                        width
                    };
                    let eff_feed = if is_reinf {
                        clamp_feed_for_flow(
                            125.0,
                            eff_w,
                            nozzle,
                            layer_h,
                            params.max_volumetric_speed_mm3_s,
                        )
                    } else {
                        feed
                    };
                    moves.push(ToolpathMove {
                        kind,
                        from: a,
                        to: b,
                        arc_ij: None,
                        clockwise: false,
                        width_mm: eff_w,
                        feed_mm_min: eff_feed,
                        extrusion_mm: extrusion_for_move(dist, eff_w, layer_h),
                        face_path: Some(fp),
                        reinforced: is_reinf,
                        scarf: false,
                        tree_support: false,
                        prime_tower: false,
                        z_override_mm: None,
                        tool_index: tool_idx,
                    });
                    *head_pos = b;
                }
            }
        }

        // 2. Clipped Gyroid or Grid Infill + FEA 2x denser localized Reinforced Infill
        let (mut regular_infill, mut reinforced_infill) =
            generate_infill_polylines_with_stress_zones(
                &part.loops,
                z_mm,
                params.infill_pattern,
                params.infill_density,
                nozzle,
                walls,
                layer_index,
                part_zones,
            );
        order_polylines_nearest(&mut regular_infill, *head_pos);
        for line in regular_infill {
            emit_polyline_tagged(
                &line,
                ToolpathKind::Infill,
                nozzle,
                layer_h,
                feed_infill,
                feed_travel,
                &move_safe,
                head_pos,
                &mut moves,
                false,
                false,
                false,
                tool_idx,
            );
        }
        order_polylines_nearest(&mut reinforced_infill, *head_pos);
        for line in reinforced_infill {
            emit_polyline_tagged(
                &line,
                ToolpathKind::Infill,
                nozzle,
                layer_h,
                feed_infill,
                feed_travel,
                &move_safe,
                head_pos,
                &mut moves,
                true,
                false,
                false,
                tool_idx,
            );
        }
    }

    // 3. Support Polylines (Grid or Organic Tree)
    if !support_polylines.is_empty() {
        let sup_tool = if params.multi_material {
            params.support_tool
        } else {
            0
        };
        if params.multi_material {
            let switched = active_tool.is_some_and(|prev| prev != sup_tool);
            *active_tool = Some(sup_tool);
            if switched {
                emit_tower(sup_tool, true, head_pos, &mut moves);
                tower_printed_this_layer = true;
            }
        }
        let mut sup = support_polylines.to_vec();
        order_polylines_nearest(&mut sup, *head_pos);
        for line in sup {
            emit_polyline_tagged(
                &line,
                ToolpathKind::Support,
                nozzle,
                layer_h,
                feed_support,
                feed_travel,
                &move_safe,
                head_pos,
                &mut moves,
                false,
                params.tree_supports,
                false,
                sup_tool,
            );
        }
    }

    // 4. Stabilizing prime-tower shell on non-swap multi-material layers so the tower stays solid
    if params.multi_material && !tower_printed_this_layer && params.purge_tower_bounds.is_some() {
        let cur_tool = active_tool.unwrap_or(params.default_layer_tool);
        *active_tool = Some(cur_tool);
        emit_tower(cur_tool, false, head_pos, &mut moves);
    }

    let extrusion_mm: f32 = moves.iter().map(|m| m.extrusion_mm).sum();
    let est_seconds = estimate_layer_kinematic_seconds(&moves);
    let reinforced_moves = moves
        .iter()
        .filter(|m| m.kind != ToolpathKind::Travel && m.reinforced)
        .count();
    let scarf_moves = moves
        .iter()
        .filter(|m| m.kind != ToolpathKind::Travel && m.scarf)
        .count();
    let tree_support_moves = moves
        .iter()
        .filter(|m| m.kind == ToolpathKind::Support && m.tree_support)
        .count();

    LayerToolpath {
        layer_index,
        z_mm,
        plate_index,
        moves,
        seams,
        arc_count,
        seam_on_protected_count,
        extrusion_mm,
        est_seconds,
        reinforced_moves,
        scarf_moves,
        tree_support_moves,
    }
}

/// Emit an outer perimeter loop ending with a smooth 4-stage Z+E ramped scarf-joint seam
/// over the final `scarf_length_mm` (preserving all intermediate polygon corners and bed bounds).
#[allow(clippy::too_many_arguments)]
fn emit_scarf_outer_loop(
    pts: &[[f32; 2]],
    fpaths: &[String],
    seam_idx: usize,
    seam_face: &str,
    width: f32,
    layer_h: f32,
    z_mm: f32,
    feed_outer: f32,
    scarf_length_mm: f32,
    tool_idx: u8,
    move_safe: &dyn Fn([f32; 2], [f32; 2]) -> bool,
    head_pos: &mut [f32; 2],
    moves: &mut Vec<ToolpathMove>,
) {
    let n = pts.len();
    if n < 3 {
        return;
    }

    // Build ordered edge list starting & ending at `seam_idx`
    let mut edges: Vec<([f32; 2], [f32; 2], f32, String)> = Vec::with_capacity(n);
    let mut total_len = 0.0_f32;
    for step in 0..n {
        let i0 = (seam_idx + step) % n;
        let i1 = (seam_idx + step + 1) % n;
        let a = pts[i0];
        let b = pts[i1];
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        if len < 1e-4 {
            continue;
        }
        let fp = fpaths
            .get(i0)
            .cloned()
            .unwrap_or_else(|| seam_face.to_string());
        edges.push((a, b, len, fp));
        total_len += len;
    }
    if edges.is_empty() {
        return;
    }

    let scarf_len = scarf_length_mm.clamp(2.0, 20.0).min(total_len * 0.35);
    let split_dist = (total_len - scarf_len).max(0.0);

    // Separate normal portion [0 .. split_dist] and scarf tail [split_dist .. total_len]
    let mut scarf_edges: Vec<([f32; 2], [f32; 2], f32, String)> = Vec::new();
    let mut acc = 0.0_f32;

    for (a, b, len, fp) in edges {
        let next_acc = acc + len;
        if next_acc <= split_dist + 1e-4 || scarf_len < 1.0 {
            if move_safe(a, b) {
                moves.push(ToolpathMove {
                    kind: ToolpathKind::OuterPerimeter,
                    from: a,
                    to: b,
                    arc_ij: None,
                    clockwise: false,
                    width_mm: width,
                    feed_mm_min: feed_outer,
                    extrusion_mm: extrusion_for_move(len, width, layer_h),
                    face_path: Some(fp),
                    reinforced: false,
                    scarf: false,
                    tree_support: false,
                    prime_tower: false,
                    z_override_mm: None,
                    tool_index: tool_idx,
                });
                *head_pos = b;
            }
        } else if acc < split_dist {
            let t = ((split_dist - acc) / len).clamp(0.0, 1.0);
            let mid = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            let l1 = (mid[0] - a[0]).hypot(mid[1] - a[1]);
            if l1 >= 1e-4 && move_safe(a, mid) {
                moves.push(ToolpathMove {
                    kind: ToolpathKind::OuterPerimeter,
                    from: a,
                    to: mid,
                    arc_ij: None,
                    clockwise: false,
                    width_mm: width,
                    feed_mm_min: feed_outer,
                    extrusion_mm: extrusion_for_move(l1, width, layer_h),
                    face_path: Some(fp.clone()),
                    reinforced: false,
                    scarf: false,
                    tree_support: false,
                    prime_tower: false,
                    z_override_mm: None,
                    tool_index: tool_idx,
                });
                *head_pos = mid;
            }
            let l2 = (b[0] - mid[0]).hypot(b[1] - mid[1]);
            if l2 >= 1e-4 {
                scarf_edges.push((mid, b, l2, fp));
            }
        } else {
            scarf_edges.push((a, b, len, fp));
        }
        acc = next_acc;
    }

    if scarf_edges.is_empty() {
        return;
    }

    // Subdivide scarf tail across 4 smooth Z+E ramp milestones preserving intermediate corners!
    let milestones = [0.25 * scarf_len, 0.50 * scarf_len, 0.75 * scarf_len];
    let mut sub_segs: Vec<ScarfSubSeg> = Vec::new();
    let mut s_acc = 0.0_f32;
    for (a, b, len, fp) in scarf_edges {
        let mut cur_p = a;
        let mut cur_s = s_acc;
        let end_s = s_acc + len;
        for &m_dist in &milestones {
            if m_dist > cur_s + 0.05 && m_dist < end_s - 0.05 {
                let frac = ((m_dist - s_acc) / len).clamp(0.0, 1.0);
                let cut_p = [a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac];
                sub_segs.push((cur_p, cut_p, cur_s, m_dist, fp.clone()));
                cur_p = cut_p;
                cur_s = m_dist;
            }
        }
        if end_s - cur_s > 1e-4 {
            sub_segs.push((cur_p, b, cur_s, end_s, fp));
        }
        s_acc = end_s;
    }

    let scarf_feed = (feed_outer * 0.75).max(900.0);
    for (a, b, s0, s1, fp) in sub_segs {
        let dist = (b[0] - a[0]).hypot(b[1] - a[1]);
        if dist < 1e-4 || !move_safe(a, b) {
            continue;
        }
        let mid_frac = (((s0 + s1) * 0.5) / scarf_len.max(1e-3)).clamp(0.0, 1.0);
        let end_frac = (s1 / scarf_len.max(1e-3)).clamp(0.0, 1.0);
        // Smooth Z ramp across 0.5 * layer_h with tapered extrusion (0.85 -> 0.25)
        let z_ramp = (z_mm - 0.5 * layer_h * end_frac).max(0.04);
        let e_taper = (0.90 - 0.68 * mid_frac).clamp(0.22, 0.90);
        moves.push(ToolpathMove {
            kind: ToolpathKind::OuterPerimeter,
            from: a,
            to: b,
            arc_ij: None,
            clockwise: false,
            width_mm: width,
            feed_mm_min: scarf_feed,
            extrusion_mm: extrusion_for_move(dist, width, layer_h) * e_taper,
            face_path: Some(fp),
            reinforced: false,
            scarf: true,
            tree_support: false,
            prime_tower: false,
            z_override_mm: Some(z_ramp),
            tool_index: tool_idx,
        });
        *head_pos = b;
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_analytic_circle_walls(
    circle: &AnalyticArcCircle,
    part_loops: &[SlicedLoop],
    walls: usize,
    nozzle: f32,
    layer_h: f32,
    params: &ToolpathParams,
    part_zones: &[PlateStressCircle],
    tool_idx: u8,
    feed_arc: f32,
    feed_inner: f32,
    feed_travel: f32,
    head_pos: &mut [f32; 2],
    moves: &mut Vec<ToolpathMove>,
    seams: &mut Vec<SeamMarker>,
    arc_count: &mut usize,
    seam_on_protected_count: &mut usize,
) {
    // Per-bore calibrated radial compensation:
    // Vertical analytic holes expand by `vertical_bore_undersize_mm * 0.5 + nozzle * 0.5`;
    // circular outer bosses inset by `nozzle * 0.5`.
    let r0 = if circle.is_hole {
        circle.radius + nozzle * 0.5 + params.vertical_bore_undersize_mm * 0.5
    } else {
        (circle.radius - nozzle * 0.5).max(nozzle * 0.5)
    };

    let near_stress = part_zones.iter().any(|z| {
        let d = (circle.center[0] - z.center_xy[0]).hypot(circle.center[1] - z.center_xy[1]);
        d <= z.radius_mm + r0 + 2.5 * nozzle
    });

    // (radius, kind, feed, reinforced)
    let mut radii: Vec<(f32, ToolpathKind, f32, bool)> = Vec::new();
    let primary_kind = if circle.is_hole {
        ToolpathKind::AnalyticBoreArc
    } else {
        ToolpathKind::OuterPerimeter
    };
    radii.push((r0, primary_kind, feed_arc, false));

    let total_walls = if near_stress { walls + 2 } else { walls };
    let mut extra_placed = false;
    for w in 1..total_walls {
        let rw = if circle.is_hole {
            r0 + w as f32 * nozzle
        } else {
            r0 - w as f32 * nozzle
        };
        if rw < nozzle * 0.6 {
            break;
        }
        if circle_stays_in_solid(circle.center, rw, part_loops, nozzle * 0.35) {
            let is_extra = w >= walls;
            if is_extra {
                extra_placed = true;
            }
            radii.push((rw, ToolpathKind::InnerPerimeter, feed_inner, is_extra));
        } else {
            break;
        }
    }
    if near_stress
        && !extra_placed
        && radii.len() > 1
        && let Some(last) = radii.last_mut()
    {
        last.3 = true;
    }

    let cx = circle.center[0];
    let cy = circle.center[1];
    let clockwise = circle.is_hole; // G2 (CW) for holes, G3 (CCW) for outer circles

    // Emit inner circular shells first, then exact analytic primary shell last
    for (r, kind, feed, reinforced) in radii.into_iter().rev() {
        // Verify full circle bounding box stays within bed & outside exclusion zones
        if cx - r < 0.0
            || cx + r > params.plate_mm[0]
            || cy - r < 0.0
            || cy + r > params.plate_mm[1]
        {
            continue;
        }
        if params
            .exclusion_zones
            .iter()
            .any(|ez| ez.intersects_aabb([cx - r, cy - r], [cx + r, cy + r], 0.05))
        {
            continue;
        }

        // Position seam at rear (+Y) of circle: p_top = (cx, cy + r), p_bot = (cx, cy - r)
        // Exact 180° semicircles along Y axis guarantee < 0.5 µm arc error after formatting!
        let p_top = [cx, cy + r];
        let p_bot = [cx, cy - r];

        if kind == primary_kind {
            let is_prot = face_matches_protected(&circle.face_path, &params.protected_seam_faces);
            if is_prot {
                *seam_on_protected_count += 1;
            }
            seams.push(SeamMarker {
                pos: p_top,
                face_path: circle.face_path.clone(),
                protected_avoided: !params.protected_seam_faces.is_empty() && !is_prot,
            });
        }

        push_travel(moves, head_pos, p_top, feed_travel, tool_idx);

        let semi_len = PI * r;
        let e_semi = extrusion_for_move(semi_len, nozzle, layer_h);

        // Semicircle 1: p_top -> p_bot with center at (cx, cy) => I = 0, J = -r
        moves.push(ToolpathMove {
            kind,
            from: p_top,
            to: p_bot,
            arc_ij: Some([0.0, -r]),
            clockwise,
            width_mm: nozzle,
            feed_mm_min: feed,
            extrusion_mm: e_semi,
            face_path: Some(circle.face_path.clone()),
            reinforced,
            scarf: false,
            tree_support: false,
            prime_tower: false,
            z_override_mm: None,
            tool_index: tool_idx,
        });
        // Semicircle 2: p_bot -> p_top with center at (cx, cy) => I = 0, J = +r
        moves.push(ToolpathMove {
            kind,
            from: p_bot,
            to: p_top,
            arc_ij: Some([0.0, r]),
            clockwise,
            width_mm: nozzle,
            feed_mm_min: feed,
            extrusion_mm: e_semi,
            face_path: Some(circle.face_path.clone()),
            reinforced,
            scarf: false,
            tree_support: false,
            prime_tower: false,
            z_override_mm: None,
            tool_index: tool_idx,
        });
        *arc_count += 2;
        *head_pos = p_top;
    }
}

fn circle_stays_in_solid(
    center: [f32; 2],
    radius: f32,
    loops: &[SlicedLoop],
    min_clearance: f32,
) -> bool {
    const SAMPLES: usize = 16;
    for i in 0..SAMPLES {
        let a = (i as f32 / SAMPLES as f32) * 2.0 * PI;
        let p = [center[0] + radius * a.cos(), center[1] + radius * a.sin()];
        if !point_in_solid(p, loops) || min_dist_to_loops(p, loops) < min_clearance {
            return false;
        }
    }
    true
}

fn loop_stays_in_solid(pts: &[[f32; 2]], loops: &[SlicedLoop], min_clearance: f32) -> bool {
    if pts.is_empty() {
        return false;
    }
    let step = (pts.len() / 24).max(1);
    for (idx, &p) in pts.iter().enumerate() {
        if idx % step != 0 {
            continue;
        }
        if !point_in_solid(p, loops) || min_dist_to_loops(p, loops) < min_clearance {
            return false;
        }
    }
    true
}

/// Arachne-style variable-width thin-wall medial bead generator:
/// When the unfilled gap between opposing inner walls is in `[0.6 * nozzle, 1.8 * nozzle]`,
/// emits a single adaptive-width bead (`0.30..0.68 mm`) along the medial centerline!
fn extract_arachne_variable_beads(
    last_pts: &[[f32; 2]],
    last_paths: &[String],
    all_loops: &[SlicedLoop],
    nozzle: f32,
    walls_placed: usize,
    seen_buckets: &mut HashSet<(i32, i32)>,
) -> Vec<VariableBead> {
    let n = last_pts.len();
    if n < 3 {
        return Vec::new();
    }

    let mut out = Vec::new();
    let wall_depth_one_side = walls_placed as f32 * nozzle;
    let gap_min = 0.6 * nozzle;
    let gap_max = 1.8 * nozzle;

    for i in 0..n {
        let a = last_pts[i];
        let b = last_pts[(i + 1) % n];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy);
        if len < 0.8 {
            continue;
        }
        // Inward left normal
        let nx = -dy / len;
        let ny = dx / len;
        let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];

        // Probe inward from midpoint to estimate opposing solid boundary distance
        let mut d_opp = None;
        let max_probe = wall_depth_one_side + gap_max + nozzle;
        let mut dist = nozzle * 0.55;
        while dist <= max_probe {
            let probe = [mid[0] + nx * dist, mid[1] + ny * dist];
            if !point_in_solid(probe, all_loops) {
                d_opp = Some(dist);
                break;
            }
            dist += 0.15;
        }

        let Some(d_to_outside) = d_opp else {
            continue;
        };
        let remaining_gap = d_to_outside - wall_depth_one_side - 0.5 * nozzle;
        if remaining_gap < gap_min || remaining_gap > gap_max {
            continue;
        }

        let var_width = remaining_gap.clamp(0.30, 0.68);
        let shift = 0.5 * nozzle + 0.5 * var_width;
        let m_a = [a[0] + nx * shift, a[1] + ny * shift];
        let m_b = [b[0] + nx * shift, b[1] + ny * shift];
        let m_mid = [(m_a[0] + m_b[0]) * 0.5, (m_a[1] + m_b[1]) * 0.5];

        if !point_in_solid(m_mid, all_loops)
            || min_dist_to_loops(m_mid, all_loops) < wall_depth_one_side * 0.85
        {
            continue;
        }

        let bucket = (
            (m_mid[0] / (nozzle * 1.5)).round() as i32,
            (m_mid[1] / (nozzle * 1.5)).round() as i32,
        );
        if !seen_buckets.insert(bucket) {
            continue;
        }

        let trim = (0.35 * nozzle).min(len * 0.25);
        let ux = dx / len;
        let uy = dy / len;
        let pa = [m_a[0] + ux * trim, m_a[1] + uy * trim];
        let pb = [m_b[0] - ux * trim, m_b[1] - uy * trim];
        if point_in_solid(pa, all_loops)
            && point_in_solid(pb, all_loops)
            && point_to_segment_dist_sq(m_mid, pa, pb) < 0.01
        {
            let fp = last_paths
                .get(i)
                .cloned()
                .unwrap_or_else(|| "wall".to_string());
            out.push((pa, pb, var_width, fp));
        }
    }

    out
}

/// Choose the optimal Z-seam start/end vertex on a closed perimeter loop:
/// 1. Strictly excludes any vertex adjacent to a protected named face (`seam away from ...`).
/// 2. Prefers sharp reflex (concave) corners, then sharp convex corners, then rear-most (`+Y`).
fn choose_seam_vertex(
    pts: &[[f32; 2]],
    face_paths: &[String],
    protected: &[String],
) -> (usize, String, bool) {
    let n = pts.len();
    let is_ccw = signed_area_2d(pts) >= 0.0;

    let mut best_idx = 0usize;
    let mut best_score = f32::NEG_INFINITY;
    let mut best_face = face_paths
        .first()
        .cloned()
        .unwrap_or_else(|| "wall".to_string());
    let mut best_protected = false;

    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];

        let fp_prev = face_paths
            .get((i + n - 1) % n)
            .map(String::as_str)
            .unwrap_or("wall");
        let fp_curr = face_paths.get(i).map(String::as_str).unwrap_or("wall");

        let prot_prev = face_matches_protected(fp_prev, protected);
        let prot_curr = face_matches_protected(fp_curr, protected);
        let is_prot = prot_prev || prot_curr;

        let v0 = [curr[0] - prev[0], curr[1] - prev[1]];
        let v1 = [next[0] - curr[0], next[1] - curr[1]];
        let l0 = v0[0].hypot(v0[1]).max(1e-6);
        let l1 = v1[0].hypot(v1[1]).max(1e-6);
        let t0 = [v0[0] / l0, v0[1] / l0];
        let t1 = [v1[0] / l1, v1[1] / l1];

        let cross = t0[0] * t1[1] - t0[1] * t1[0];
        let dot = (t0[0] * t1[0] + t0[1] * t1[1]).clamp(-1.0, 1.0);
        let turn_sharpness = 1.0 - dot;
        let is_reflex = (is_ccw && cross < -0.05) || (!is_ccw && cross > 0.05);

        let mut score = 0.0_f32;
        if is_prot {
            score -= 1_000_000.0;
        }
        if is_reflex {
            score += 500.0 + turn_sharpness * 120.0;
        } else {
            score += turn_sharpness * 100.0;
        }
        score += curr[1] * 0.25;

        if score > best_score {
            best_score = score;
            best_idx = i;
            best_face = if !prot_curr {
                fp_curr.to_string()
            } else {
                fp_prev.to_string()
            };
            best_protected = is_prot;
        }
    }

    (best_idx, best_face, best_protected)
}

fn push_travel(
    moves: &mut Vec<ToolpathMove>,
    head_pos: &mut [f32; 2],
    target: [f32; 2],
    feed_travel: f32,
    tool_idx: u8,
) {
    let dist = (target[0] - head_pos[0]).hypot(target[1] - head_pos[1]);
    if dist > 1e-3 {
        moves.push(ToolpathMove {
            kind: ToolpathKind::Travel,
            from: *head_pos,
            to: target,
            arc_ij: None,
            clockwise: false,
            width_mm: 0.0,
            feed_mm_min: feed_travel,
            extrusion_mm: 0.0,
            face_path: None,
            reinforced: false,
            scarf: false,
            tree_support: false,
            prime_tower: false,
            z_override_mm: None,
            tool_index: tool_idx,
        });
        *head_pos = target;
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_polyline_tagged(
    pts: &[[f32; 2]],
    kind: ToolpathKind,
    width: f32,
    layer_h: f32,
    feed: f32,
    feed_travel: f32,
    move_safe: &dyn Fn([f32; 2], [f32; 2]) -> bool,
    head_pos: &mut [f32; 2],
    moves: &mut Vec<ToolpathMove>,
    reinforced: bool,
    tree_support: bool,
    prime_tower: bool,
    tool_idx: u8,
) {
    if pts.len() < 2 {
        return;
    }
    let mut started = false;
    for seg in pts.windows(2) {
        let a = seg[0];
        let b = seg[1];
        let dist = (b[0] - a[0]).hypot(b[1] - a[1]);
        if dist < 1e-4 || !move_safe(a, b) {
            started = false;
            continue;
        }
        if !started || (a[0] - head_pos[0]).hypot(a[1] - head_pos[1]) > 0.05 {
            push_travel(moves, head_pos, a, feed_travel, tool_idx);
            started = true;
        }
        moves.push(ToolpathMove {
            kind,
            from: a,
            to: b,
            arc_ij: None,
            clockwise: false,
            width_mm: width,
            feed_mm_min: feed,
            extrusion_mm: extrusion_for_move(dist, width, layer_h),
            face_path: None,
            reinforced,
            scarf: false,
            tree_support,
            prime_tower,
            z_override_mm: None,
            tool_index: tool_idx,
        });
        *head_pos = b;
    }
}

fn order_polylines_nearest(lines: &mut Vec<Vec<[f32; 2]>>, mut cur: [f32; 2]) {
    if lines.len() <= 1 {
        return;
    }
    let mut ordered = Vec::with_capacity(lines.len());
    let mut remaining = std::mem::take(lines);

    while !remaining.is_empty() {
        let mut best_i = 0usize;
        let mut best_rev = false;
        let mut best_d2 = f32::INFINITY;
        for (i, line) in remaining.iter().enumerate() {
            let Some(&first) = line.first() else {
                continue;
            };
            let Some(&last) = line.last() else {
                continue;
            };
            let d_first = (first[0] - cur[0]).powi(2) + (first[1] - cur[1]).powi(2);
            if d_first < best_d2 {
                best_d2 = d_first;
                best_i = i;
                best_rev = false;
            }
            let d_last = (last[0] - cur[0]).powi(2) + (last[1] - cur[1]).powi(2);
            if d_last < best_d2 {
                best_d2 = d_last;
                best_i = i;
                best_rev = true;
            }
        }
        let mut chosen = remaining.swap_remove(best_i);
        if best_rev {
            chosen.reverse();
        }
        if let Some(&end) = chosen.last() {
            cur = end;
        }
        ordered.push(chosen);
    }

    *lines = ordered;
}

/// Deterministic trapezoidal + junction-deviation kinematic time planner for a layer's moves.
pub fn estimate_layer_kinematic_seconds(moves: &[ToolpathMove]) -> f32 {
    if moves.is_empty() {
        return 0.0;
    }
    const PRINT_ACCEL: f32 = 5000.0; // mm/s^2 (Bambu P1S normal)
    const TRAVEL_ACCEL: f32 = 8000.0; // mm/s^2
    const JUNCTION_DEV: f32 = 0.05; // mm

    let move_length = |m: &ToolpathMove| -> f32 {
        if let Some(ij) = m.arc_ij {
            let r = ij[0].hypot(ij[1]);
            let chord = (m.to[0] - m.from[0]).hypot(m.to[1] - m.from[1]);
            if (chord - 2.0 * r).abs() < 0.05 {
                PI * r
            } else {
                chord.max(r * 0.01)
            }
        } else {
            (m.to[0] - m.from[0]).hypot(m.to[1] - m.from[1])
        }
    };

    let move_dir = |m: &ToolpathMove| -> [f32; 2] {
        let dx = m.to[0] - m.from[0];
        let dy = m.to[1] - m.from[1];
        let l = dx.hypot(dy).max(1e-6);
        [dx / l, dy / l]
    };

    let mut total_sec = 0.0_f32;
    let mut prev_dir: Option<[f32; 2]> = None;
    let mut prev_v = 0.0_f32;

    for (idx, m) in moves.iter().enumerate() {
        let dist = move_length(m);
        if dist < 1e-5 {
            continue;
        }
        let v_nom = (m.feed_mm_min / 60.0).max(1.0);
        let accel = if m.kind == ToolpathKind::Travel {
            TRAVEL_ACCEL
        } else {
            PRINT_ACCEL
        };
        let dir = move_dir(m);

        let v_entry = if let Some(pd) = prev_dir {
            let cos_th = (-pd[0] * dir[0] - pd[1] * dir[1]).clamp(-0.9999, 0.9999);
            let sin_half = ((1.0 - cos_th) * 0.5).max(0.0).sqrt();
            if sin_half > 0.999 {
                v_nom.min(prev_v)
            } else {
                let v_jd = (accel * JUNCTION_DEV * sin_half / (1.0 - sin_half).max(1e-4)).sqrt();
                v_jd.min(v_nom).min(prev_v)
            }
        } else {
            0.0
        };

        let v_exit = if idx + 1 < moves.len() {
            let nxt = &moves[idx + 1];
            let nd = move_dir(nxt);
            let nv = (nxt.feed_mm_min / 60.0).max(1.0);
            let cos_th = (-dir[0] * nd[0] - dir[1] * nd[1]).clamp(-0.9999, 0.9999);
            let sin_half = ((1.0 - cos_th) * 0.5).max(0.0).sqrt();
            if sin_half > 0.999 {
                v_nom.min(nv)
            } else {
                let v_jd = (accel * JUNCTION_DEV * sin_half / (1.0 - sin_half).max(1e-4)).sqrt();
                v_jd.min(v_nom).min(nv)
            }
        } else {
            0.0
        };

        total_sec += trapezoidal_segment_time(dist, v_nom, v_entry, v_exit, accel);
        prev_dir = Some(dir);
        prev_v = v_nom;
    }

    total_sec + 0.12 // layer Z-hop & retract overhead
}

fn trapezoidal_segment_time(dist: f32, v_nom: f32, v0: f32, v1: f32, accel: f32) -> f32 {
    let v0 = v0.min(v_nom);
    let v1 = v1.min(v_nom);
    let d_acc = (v_nom * v_nom - v0 * v0).max(0.0) / (2.0 * accel);
    let d_dec = (v_nom * v_nom - v1 * v1).max(0.0) / (2.0 * accel);

    if dist >= d_acc + d_dec {
        let d_cruise = dist - d_acc - d_dec;
        (v_nom - v0) / accel + d_cruise / v_nom + (v_nom - v1) / accel
    } else {
        let v_peak = ((2.0 * accel * dist + v0 * v0 + v1 * v1) * 0.5)
            .max(v0 * v0)
            .max(v1 * v1)
            .sqrt();
        ((v_peak - v0).max(0.0) + (v_peak - v1).max(0.0)) / accel
    }
}
