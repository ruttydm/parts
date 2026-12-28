use crate::plate::BedExclusionZone;
use crate::slicer::{SlicedLoop, SlicedPartLayer, min_dist_to_loops, point_in_solid};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f32::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum InfillPattern {
    Gyroid,
    Grid,
}

/// 2D build-plate cross-section of a 3D FEA `StressZone` sphere at the current slice height.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PlateStressCircle {
    pub center_xy: [f32; 2],
    pub radius_mm: f32,
    pub stress_mpa: f32,
}

impl PlateStressCircle {
    #[inline]
    pub fn contains_point(&self, p: [f32; 2], margin: f32) -> bool {
        let r = (self.radius_mm + margin).max(0.0);
        let dx = p[0] - self.center_xy[0];
        let dy = p[1] - self.center_xy[1];
        dx * dx + dy * dy <= r * r
    }
}

pub type Polyline2D = Vec<[f32; 2]>;

/// Generate regular infill outside `stress_zones` plus `2×` denser reinforced infill strictly
/// clipped inside `stress_zones`. Returns `(regular_infill, reinforced_infill)`.
#[allow(clippy::too_many_arguments)]
pub fn generate_infill_polylines_with_stress_zones(
    loops: &[SlicedLoop],
    z_mm: f32,
    pattern: InfillPattern,
    density: f32,
    nozzle_mm: f32,
    wall_loops: usize,
    layer_index: usize,
    stress_zones: &[PlateStressCircle],
) -> (Vec<Polyline2D>, Vec<Polyline2D>) {
    if stress_zones.is_empty() {
        return (
            generate_infill_polylines(
                loops,
                z_mm,
                pattern,
                density,
                nozzle_mm,
                wall_loops,
                layer_index,
            ),
            Vec::new(),
        );
    }

    let base_lines = generate_infill_polylines(
        loops,
        z_mm,
        pattern,
        density,
        nozzle_mm,
        wall_loops,
        layer_index,
    );
    let regular_outside = clip_polylines_by_zones(&base_lines, stress_zones, false);

    // 2x denser infill inside FEA stress hotspots (clamped to printable max 90% density)
    let dense_density = (density.max(0.15) * 2.0).clamp(0.30, 0.90);
    let mut dense_lines = generate_infill_polylines(
        loops,
        z_mm,
        pattern,
        dense_density,
        nozzle_mm,
        wall_loops,
        layer_index,
    );
    let mut reinforced_inside = clip_polylines_by_zones(&dense_lines, stress_zones, true);

    // Fallback for narrow high-stress sections where standard wall inset left very tight cavity
    if reinforced_inside.is_empty() && wall_loops > 1 {
        dense_lines = generate_infill_polylines(
            loops,
            z_mm,
            pattern,
            dense_density,
            nozzle_mm,
            wall_loops.saturating_sub(1).max(1),
            layer_index,
        );
        reinforced_inside = clip_polylines_by_zones(&dense_lines, stress_zones, true);
    }

    (regular_outside, reinforced_inside)
}

fn point_in_any_stress_zone(p: [f32; 2], zones: &[PlateStressCircle]) -> bool {
    zones.iter().any(|z| z.contains_point(p, 0.0))
}

fn clip_polylines_by_zones(
    lines: &[Vec<[f32; 2]>],
    zones: &[PlateStressCircle],
    keep_inside: bool,
) -> Vec<Vec<[f32; 2]>> {
    let mut out = Vec::new();
    for line in lines {
        if line.len() < 2 {
            continue;
        }
        let mut cur: Vec<[f32; 2]> = Vec::new();
        for seg in line.windows(2) {
            let a = seg[0];
            let b = seg[1];
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if len < 1e-4 {
                continue;
            }
            let steps = ((len / 0.5).ceil() as usize).clamp(1, 64);
            for s in 0..steps {
                let t0 = s as f32 / steps as f32;
                let t1 = (s + 1) as f32 / steps as f32;
                let p0 = [a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0];
                let p1 = [a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1];
                let mid = [(p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5];
                let in_z = point_in_any_stress_zone(mid, zones);
                if in_z == keep_inside {
                    if cur.is_empty() {
                        cur.push(p0);
                    } else if let Some(&last) = cur.last()
                        && (last[0] - p0[0]).hypot(last[1] - p0[1]) > 0.05
                    {
                        if cur.len() >= 2 {
                            out.push(std::mem::take(&mut cur));
                        } else {
                            cur.clear();
                        }
                        cur.push(p0);
                    }
                    cur.push(p1);
                } else if cur.len() >= 2 {
                    out.push(std::mem::take(&mut cur));
                } else {
                    cur.clear();
                }
            }
        }
        if cur.len() >= 2 {
            out.push(cur);
        }
    }
    out
}

/// Generate clipped continuous infill polylines strictly inside the solid cavity of `loops`
/// (inset inward from outer walls & outward from hole walls by perimeter thickness).
pub fn generate_infill_polylines(
    loops: &[SlicedLoop],
    z_mm: f32,
    pattern: InfillPattern,
    density: f32,
    nozzle_mm: f32,
    wall_loops: usize,
    layer_index: usize,
) -> Vec<Vec<[f32; 2]>> {
    if loops.is_empty() || density <= 0.01 {
        return Vec::new();
    }

    let density = density.clamp(0.05, 0.95);
    let spacing = (nozzle_mm / density).max(nozzle_mm * 1.15);
    // Slight 0.12*nozzle overlap into inner perimeter for strong wall-to-infill bonding
    let inset = ((wall_loops as f32) * nozzle_mm - 0.12 * nozzle_mm).max(nozzle_mm * 0.5);

    let (min_x, min_y, max_x, max_y) = loops_aabb(loops);
    if max_x - min_x < inset * 2.0 || max_y - min_y < inset * 2.0 {
        return Vec::new();
    }

    match pattern {
        InfillPattern::Grid => generate_grid_infill(
            loops,
            [min_x, min_y, max_x, max_y],
            spacing,
            inset,
            layer_index,
        ),
        InfillPattern::Gyroid => {
            generate_gyroid_infill(loops, [min_x, min_y, max_x, max_y], z_mm, spacing, inset)
        }
    }
}

fn loops_aabb(loops: &[SlicedLoop]) -> (f32, f32, f32, f32) {
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for lp in loops {
        for p in &lp.points {
            min_x = min_x.min(p[0]);
            min_y = min_y.min(p[1]);
            max_x = max_x.max(p[0]);
            max_y = max_y.max(p[1]);
        }
    }
    (min_x, min_y, max_x, max_y)
}

#[inline]
fn point_in_infill_cavity(p: [f32; 2], loops: &[SlicedLoop], inset: f32) -> bool {
    point_in_solid(p, loops) && min_dist_to_loops(p, loops) >= inset
}

/// Crisp crossed Grid infill (horizontal + vertical lines on every layer, or alternating offset)
/// clipped strictly inside the solid cavity via exact scanline intersection + boundary clearance.
fn generate_grid_infill(
    loops: &[SlicedLoop],
    bounds: [f32; 4],
    spacing: f32,
    inset: f32,
    layer_index: usize,
) -> Vec<Vec<[f32; 2]>> {
    let mut polylines = Vec::new();
    let [min_x, min_y, max_x, max_y] = bounds;
    let phase = if layer_index.is_multiple_of(2) {
        0.5 * spacing
    } else {
        0.25 * spacing
    };

    // Horizontal scanlines
    let mut y = min_y + inset + phase.min(spacing * 0.5);
    let mut reverse_dir = false;
    while y < max_y - inset {
        let mut xs = scanline_intersections_y(loops, y);
        xs.sort_by(f32::total_cmp);
        for pair in xs.as_chunks::<2>().0 {
            let x0 = pair[0] + inset;
            let x1 = pair[1] - inset;
            if x1 - x0 < 0.3 {
                continue;
            }
            for seg in clip_segment_to_cavity([x0, y], [x1, y], loops, inset) {
                if reverse_dir {
                    polylines.push(vec![seg.1, seg.0]);
                } else {
                    polylines.push(vec![seg.0, seg.1]);
                }
            }
        }
        reverse_dir = !reverse_dir;
        y += spacing;
    }

    // Crossed vertical scanlines
    let mut x = min_x + inset + phase.min(spacing * 0.5);
    reverse_dir = false;
    while x < max_x - inset {
        let mut ys = scanline_intersections_x(loops, x);
        ys.sort_by(f32::total_cmp);
        for pair in ys.as_chunks::<2>().0 {
            let y0 = pair[0] + inset;
            let y1 = pair[1] - inset;
            if y1 - y0 < 0.3 {
                continue;
            }
            for seg in clip_segment_to_cavity([x, y0], [x, y1], loops, inset) {
                if reverse_dir {
                    polylines.push(vec![seg.1, seg.0]);
                } else {
                    polylines.push(vec![seg.0, seg.1]);
                }
            }
        }
        reverse_dir = !reverse_dir;
        x += spacing;
    }

    polylines
}

fn scanline_intersections_y(loops: &[SlicedLoop], y: f32) -> Vec<f32> {
    let mut hits = Vec::new();
    for lp in loops {
        let n = lp.points.len();
        for i in 0..n {
            let a = lp.points[i];
            let b = lp.points[(i + 1) % n];
            if (a[1] <= y && b[1] > y) || (b[1] <= y && a[1] > y) {
                let t = (y - a[1]) / (b[1] - a[1]);
                hits.push(a[0] + t * (b[0] - a[0]));
            }
        }
    }
    hits
}

fn scanline_intersections_x(loops: &[SlicedLoop], x: f32) -> Vec<f32> {
    let mut hits = Vec::new();
    for lp in loops {
        let n = lp.points.len();
        for i in 0..n {
            let a = lp.points[i];
            let b = lp.points[(i + 1) % n];
            if (a[0] <= x && b[0] > x) || (b[0] <= x && a[0] > x) {
                let t = (x - a[0]) / (b[0] - a[0]);
                hits.push(a[1] + t * (b[1] - a[1]));
            }
        }
    }
    hits
}

/// Clip a straight segment to the inset solid cavity (handles parallel nearby walls/bosses cleanly).
fn clip_segment_to_cavity(
    a: [f32; 2],
    b: [f32; 2],
    loops: &[SlicedLoop],
    inset: f32,
) -> Vec<([f32; 2], [f32; 2])> {
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    if len < 0.25 {
        return Vec::new();
    }
    let steps = ((len / 0.6).ceil() as usize).clamp(2, 128);
    let mut out = Vec::new();
    let mut active_start: Option<[f32; 2]> = None;
    let mut prev_pt = a;

    for s in 0..=steps {
        let t = s as f32 / steps as f32;
        let pt = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        let inside = point_in_infill_cavity(pt, loops, inset * 0.92);
        if inside {
            if active_start.is_none() {
                active_start = Some(pt);
            }
            prev_pt = pt;
        } else if let Some(st) = active_start.take()
            && (prev_pt[0] - st[0]).hypot(prev_pt[1] - st[1]) >= 0.25
        {
            out.push((st, prev_pt));
        }
    }
    if let Some(st) = active_start
        && (prev_pt[0] - st[0]).hypot(prev_pt[1] - st[1]) >= 0.25
    {
        out.push((st, prev_pt));
    }
    out
}

/// Genuine trigonometric Gyroid minimal-surface infill:
/// `sin(kx)*cos(ky) + sin(ky)*cos(kz) + sin(kz)*cos(kx) = 0`
/// contoured via Marching Squares across the cavity and chained into smooth wave polylines!
fn generate_gyroid_infill(
    loops: &[SlicedLoop],
    bounds: [f32; 4],
    z_mm: f32,
    spacing: f32,
    inset: f32,
) -> Vec<Vec<[f32; 2]>> {
    let [min_x, min_y, max_x, max_y] = bounds;
    let x0 = min_x + inset * 0.5;
    let y0 = min_y + inset * 0.5;
    let x1 = max_x - inset * 0.5;
    let y1 = max_y - inset * 0.5;
    if x1 <= x0 || y1 <= y0 {
        return Vec::new();
    }

    let k = PI / spacing.max(0.8);
    let cz = (z_mm * k).cos();
    let sz = (z_mm * k).sin();

    // Fine cell resolution for crisp minimal-surface waves (capped to keep runtime blazing fast)
    let target_cell = (spacing / 3.5).clamp(0.65, 1.8);
    let nx = (((x1 - x0) / target_cell).ceil() as usize).clamp(4, 140);
    let ny = (((y1 - y0) / target_cell).ceil() as usize).clamp(4, 140);
    let dx = (x1 - x0) / nx as f32;
    let dy = (y1 - y0) / ny as f32;

    let mut xs = Vec::with_capacity(nx + 1);
    let mut sin_x = Vec::with_capacity(nx + 1);
    let mut cos_x = Vec::with_capacity(nx + 1);
    for ix in 0..=nx {
        let x = x0 + ix as f32 * dx;
        xs.push(x);
        let (s, c) = (x * k).sin_cos();
        sin_x.push(s);
        cos_x.push(c);
    }

    let mut ys = Vec::with_capacity(ny + 1);
    let mut sin_y = Vec::with_capacity(ny + 1);
    let mut cos_y = Vec::with_capacity(ny + 1);
    for iy in 0..=ny {
        let y = y0 + iy as f32 * dy;
        ys.push(y);
        let (s, c) = (y * k).sin_cos();
        sin_y.push(s);
        cos_y.push(c);
    }

    let mut field = vec![0.0_f32; (nx + 1) * (ny + 1)];
    for iy in 0..=ny {
        let row = iy * (nx + 1);
        let sy = sin_y[iy];
        let cy = cos_y[iy];
        let term_yz = sy * cz;
        for ix in 0..=nx {
            field[row + ix] = sin_x[ix] * cy + term_yz + sz * cos_x[ix];
        }
    }

    let mut raw_segs: Vec<([f32; 2], [f32; 2])> = Vec::new();
    let stride = nx + 1;

    for iy in 0..ny {
        let y_bot = ys[iy];
        let y_top = ys[iy + 1];
        let row0 = iy * stride;
        let row1 = (iy + 1) * stride;
        for ix in 0..nx {
            // Corners: 0=BL, 1=BR, 2=TR, 3=TL
            let v0 = field[row0 + ix];
            let v1 = field[row0 + ix + 1];
            let v2 = field[row1 + ix + 1];
            let v3 = field[row1 + ix];

            let mask = (usize::from(v0 >= 0.0))
                | (usize::from(v1 >= 0.0) << 1)
                | (usize::from(v2 >= 0.0) << 2)
                | (usize::from(v3 >= 0.0) << 3);
            if mask == 0 || mask == 15 {
                continue;
            }

            let x_left = xs[ix];
            let x_right = xs[ix + 1];

            // Quick cell center rejection to skip cells far outside the solid
            let center = [(x_left + x_right) * 0.5, (y_bot + y_top) * 0.5];
            let cell_diag = dx.hypot(dy) * 0.55;
            if !point_in_solid(center, loops) && min_dist_to_loops(center, loops) > cell_diag {
                continue;
            }

            let interp = |va: f32, vb: f32, pa: [f32; 2], pb: [f32; 2]| -> [f32; 2] {
                let denom = va - vb;
                let t = if denom.abs() > 1e-9 {
                    (va / denom).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                [pa[0] + (pb[0] - pa[0]) * t, pa[1] + (pb[1] - pa[1]) * t]
            };

            let p0 = [x_left, y_bot];
            let p1 = [x_right, y_bot];
            let p2 = [x_right, y_top];
            let p3 = [x_left, y_top];

            let e_bot = || interp(v0, v1, p0, p1);
            let e_right = || interp(v1, v2, p1, p2);
            let e_top = || interp(v3, v2, p3, p2);
            let e_left = || interp(v0, v3, p0, p3);

            let emit_clipped = |a: [f32; 2], b: [f32; 2], dst: &mut Vec<([f32; 2], [f32; 2])>| {
                if let Some(seg) = clip_micro_segment(a, b, loops, inset * 0.92) {
                    dst.push(seg);
                }
            };

            match mask {
                1 | 14 => emit_clipped(e_left(), e_bot(), &mut raw_segs),
                2 | 13 => emit_clipped(e_bot(), e_right(), &mut raw_segs),
                3 | 12 => emit_clipped(e_left(), e_right(), &mut raw_segs),
                4 | 11 => emit_clipped(e_right(), e_top(), &mut raw_segs),
                5 => {
                    let vc = 0.25 * (v0 + v1 + v2 + v3);
                    if vc >= 0.0 {
                        emit_clipped(e_left(), e_top(), &mut raw_segs);
                        emit_clipped(e_bot(), e_right(), &mut raw_segs);
                    } else {
                        emit_clipped(e_left(), e_bot(), &mut raw_segs);
                        emit_clipped(e_right(), e_top(), &mut raw_segs);
                    }
                }
                6 | 9 => emit_clipped(e_bot(), e_top(), &mut raw_segs),
                7 | 8 => emit_clipped(e_left(), e_top(), &mut raw_segs),
                10 => {
                    let vc = 0.25 * (v0 + v1 + v2 + v3);
                    if vc >= 0.0 {
                        emit_clipped(e_left(), e_bot(), &mut raw_segs);
                        emit_clipped(e_right(), e_top(), &mut raw_segs);
                    } else {
                        emit_clipped(e_left(), e_top(), &mut raw_segs);
                        emit_clipped(e_bot(), e_right(), &mut raw_segs);
                    }
                }
                _ => {}
            }
        }
    }

    chain_unoriented_segments(&raw_segs)
}

fn clip_micro_segment(
    a: [f32; 2],
    b: [f32; 2],
    loops: &[SlicedLoop],
    inset: f32,
) -> Option<([f32; 2], [f32; 2])> {
    let in_a = point_in_infill_cavity(a, loops, inset);
    let in_b = point_in_infill_cavity(b, loops, inset);
    let (pa, pb) = match (in_a, in_b) {
        (true, true) => (a, b),
        (false, false) => return None,
        (true, false) => {
            let mut lo = 0.0_f32;
            let mut hi = 1.0_f32;
            for _ in 0..5 {
                let mid = 0.5 * (lo + hi);
                let pm = [a[0] + (b[0] - a[0]) * mid, a[1] + (b[1] - a[1]) * mid];
                if point_in_infill_cavity(pm, loops, inset) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            (a, [a[0] + (b[0] - a[0]) * lo, a[1] + (b[1] - a[1]) * lo])
        }
        (false, true) => {
            let mut lo = 0.0_f32;
            let mut hi = 1.0_f32;
            for _ in 0..5 {
                let mid = 0.5 * (lo + hi);
                let pm = [a[0] + (b[0] - a[0]) * mid, a[1] + (b[1] - a[1]) * mid];
                if point_in_infill_cavity(pm, loops, inset) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            ([a[0] + (b[0] - a[0]) * hi, a[1] + (b[1] - a[1]) * hi], b)
        }
    };
    if (pb[0] - pa[0]).hypot(pb[1] - pa[1]) >= 0.08 {
        Some((pa, pb))
    } else {
        None
    }
}

fn chain_unoriented_segments(segs: &[([f32; 2], [f32; 2])]) -> Vec<Vec<[f32; 2]>> {
    if segs.is_empty() {
        return Vec::new();
    }
    let quant = |p: [f32; 2]| -> (i64, i64) {
        (
            (p[0] as f64 * 200.0).round() as i64,
            (p[1] as f64 * 200.0).round() as i64,
        )
    };

    let mut adj: HashMap<(i64, i64), Vec<(usize, bool)>> = HashMap::with_capacity(segs.len() * 2);
    for (i, &(a, b)) in segs.iter().enumerate() {
        adj.entry(quant(a)).or_default().push((i, false));
        adj.entry(quant(b)).or_default().push((i, true));
    }

    let mut used = vec![false; segs.len()];
    let mut chains = Vec::new();

    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut line = vec![segs[i].0, segs[i].1];

        // Extend forward from end
        loop {
            let tail = *line.last().unwrap();
            let key = quant(tail);
            let mut next_seg = None;
            if let Some(cands) = adj.get(&key) {
                for &(ci, from_b) in cands {
                    if !used[ci] {
                        next_seg = Some((ci, from_b));
                        break;
                    }
                }
            }
            let Some((ci, from_b)) = next_seg else {
                break;
            };
            used[ci] = true;
            let nxt = if from_b { segs[ci].0 } else { segs[ci].1 };
            line.push(nxt);
        }

        // Extend backward from front
        line.reverse();
        loop {
            let tail = *line.last().unwrap();
            let key = quant(tail);
            let mut next_seg = None;
            if let Some(cands) = adj.get(&key) {
                for &(ci, from_b) in cands {
                    if !used[ci] {
                        next_seg = Some((ci, from_b));
                        break;
                    }
                }
            }
            let Some((ci, from_b)) = next_seg else {
                break;
            };
            used[ci] = true;
            let nxt = if from_b { segs[ci].0 } else { segs[ci].1 };
            line.push(nxt);
        }

        if line.len() >= 2 {
            chains.push(line);
        }
    }

    chains
}

// ============================================================================
// Basic Grid Support Generator (Downward Projection with Z-Gap)
// ============================================================================

/// For each layer on a plate, projects overhanging regions (`overhang_deg > 48°`) downward
/// stopping `support_z_gap = 1 layer` below the overhang, and returns sparse grid support
/// polylines per layer index strictly avoiding solid plastic and bed exclusion zones.
pub fn generate_plate_supports(
    layers: &[Vec<SlicedPartLayer>],
    plate_mm: [f32; 2],
    exclusion_zones: &[BedExclusionZone],
    nozzle_mm: f32,
) -> Vec<Vec<Vec<[f32; 2]>>> {
    let n_layers = layers.len();
    let mut out = vec![Vec::new(); n_layers];
    if n_layers < 2 {
        return out;
    }

    // Cell grid at 1.6 mm resolution covering overhang footprints on this plate
    const CELL_MM: f32 = 1.6;
    let mut active_cells: HashMap<(i32, i32), usize> = HashMap::new();

    // First collect overhang footprints keyed by the highest layer needing support below it
    // (support starts at `layer - 2` to maintain a 1-layer Z separation gap!)
    for layer_idx in (2..n_layers).rev() {
        for part_layer in &layers[layer_idx] {
            for &(a, b) in &part_layer.overhang_segments {
                let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
                let min_x = a[0].min(b[0]) - nozzle_mm;
                let max_x = a[0].max(b[0]) + nozzle_mm;
                let min_y = a[1].min(b[1]) - nozzle_mm;
                let max_y = a[1].max(b[1]) + nozzle_mm;
                let ix0 = (min_x / CELL_MM).floor() as i32;
                let ix1 = (max_x / CELL_MM).floor() as i32;
                let iy0 = (min_y / CELL_MM).floor() as i32;
                let iy1 = (max_y / CELL_MM).floor() as i32;
                let top_support_layer = layer_idx.saturating_sub(2);
                for ix in ix0..=ix1 {
                    for iy in iy0..=iy1 {
                        let cx = (ix as f32 + 0.5) * CELL_MM;
                        let cy = (iy as f32 + 0.5) * CELL_MM;
                        if cx < 2.0
                            || cx > plate_mm[0] - 2.0
                            || cy < 2.0
                            || cy > plate_mm[1] - 2.0
                        {
                            continue;
                        }
                        if exclusion_zones.iter().any(|ez| ez.contains_point([cx, cy])) {
                            continue;
                        }
                        // Only mark cells reasonably close to the overhanging edge
                        if (cx - mid[0]).hypot(cy - mid[1]) <= (a[0] - b[0]).hypot(a[1] - b[1]) + 2.0
                        {
                            active_cells
                                .entry((ix, iy))
                                .and_modify(|top| *top = (*top).max(top_support_layer))
                                .or_insert(top_support_layer);
                        }
                    }
                }
            }
        }
    }

    if active_cells.is_empty() {
        return out;
    }

    let xy_clearance = nozzle_mm * 1.6;
    let support_spacing = 2.4_f32;

    for (layer_idx, part_layers) in layers.iter().enumerate() {
        let all_loops: Vec<&SlicedLoop> = part_layers
            .iter()
            .flat_map(|pl| pl.loops.iter())
            .collect();

        // Collect cells active at this layer that are NOT blocked by solid plastic
        let mut cell_bounds = [f32::INFINITY, f32::INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY];
        let mut valid_cells = HashMap::new();
        for (&(ix, iy), &top_layer) in &active_cells {
            if layer_idx > top_layer {
                continue;
            }
            let cx = (ix as f32 + 0.5) * CELL_MM;
            let cy = (iy as f32 + 0.5) * CELL_MM;
            let blocked = part_layers.iter().any(|pl| {
                point_in_solid([cx, cy], &pl.loops)
                    || min_dist_to_loops([cx, cy], &pl.loops) < xy_clearance
            });
            if !blocked {
                valid_cells.insert((ix, iy), true);
                cell_bounds[0] = cell_bounds[0].min(ix as f32 * CELL_MM);
                cell_bounds[1] = cell_bounds[1].min(iy as f32 * CELL_MM);
                cell_bounds[2] = cell_bounds[2].max((ix + 1) as f32 * CELL_MM);
                cell_bounds[3] = cell_bounds[3].max((iy + 1) as f32 * CELL_MM);
            }
        }

        if valid_cells.is_empty() || all_loops.is_empty() && cell_bounds[0].is_infinite() {
            continue;
        }

        let is_valid_pt = |p: [f32; 2]| -> bool {
            if p[0] < 2.0 || p[0] > plate_mm[0] - 2.0 || p[1] < 2.0 || p[1] > plate_mm[1] - 2.0 {
                return false;
            }
            if exclusion_zones.iter().any(|ez| ez.contains_point(p)) {
                return false;
            }
            let ix = (p[0] / CELL_MM).floor() as i32;
            let iy = (p[1] / CELL_MM).floor() as i32;
            if !valid_cells.contains_key(&(ix, iy)) {
                return false;
            }
            !part_layers.iter().any(|pl| {
                point_in_solid(p, &pl.loops) || min_dist_to_loops(p, &pl.loops) < xy_clearance
            })
        };

        let mut layer_lines = Vec::new();
        let horizontal = layer_idx.is_multiple_of(2);
        if horizontal {
            let mut y = cell_bounds[1] + 0.5 * CELL_MM;
            while y <= cell_bounds[3] {
                emit_support_scanline_x(
                    cell_bounds[0],
                    cell_bounds[2],
                    y,
                    0.5,
                    &is_valid_pt,
                    &mut layer_lines,
                );
                y += support_spacing;
            }
        } else {
            let mut x = cell_bounds[0] + 0.5 * CELL_MM;
            while x <= cell_bounds[2] {
                emit_support_scanline_y(
                    cell_bounds[1],
                    cell_bounds[3],
                    x,
                    0.5,
                    &is_valid_pt,
                    &mut layer_lines,
                );
                x += support_spacing;
            }
        }
        out[layer_idx] = layer_lines;
    }

    out
}

fn emit_support_scanline_x(
    x0: f32,
    x1: f32,
    y: f32,
    step: f32,
    is_valid: &dyn Fn([f32; 2]) -> bool,
    out: &mut Vec<Vec<[f32; 2]>>,
) {
    let mut cur_start: Option<[f32; 2]> = None;
    let mut last_ok = [x0, y];
    let mut x = x0;
    while x <= x1 + 1e-4 {
        let pt = [x, y];
        if is_valid(pt) {
            if cur_start.is_none() {
                cur_start = Some(pt);
            }
            last_ok = pt;
        } else if let Some(st) = cur_start.take()
            && (last_ok[0] - st[0]).abs() >= 0.4
        {
            out.push(vec![st, last_ok]);
        }
        x += step;
    }
    if let Some(st) = cur_start
        && (last_ok[0] - st[0]).abs() >= 0.4
    {
        out.push(vec![st, last_ok]);
    }
}

fn emit_support_scanline_y(
    y0: f32,
    y1: f32,
    x: f32,
    step: f32,
    is_valid: &dyn Fn([f32; 2]) -> bool,
    out: &mut Vec<Vec<[f32; 2]>>,
) {
    let mut cur_start: Option<[f32; 2]> = None;
    let mut last_ok = [x, y0];
    let mut y = y0;
    while y <= y1 + 1e-4 {
        let pt = [x, y];
        if is_valid(pt) {
            if cur_start.is_none() {
                cur_start = Some(pt);
            }
            last_ok = pt;
        } else if let Some(st) = cur_start.take()
            && (last_ok[1] - st[1]).abs() >= 0.4
        {
            out.push(vec![st, last_ok]);
        }
        y += step;
    }
    if let Some(st) = cur_start
        && (last_ok[1] - st[1]).abs() >= 0.4
    {
        out.push(vec![st, last_ok]);
    }
}
