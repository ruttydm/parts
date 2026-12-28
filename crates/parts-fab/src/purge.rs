use crate::plate::{PART_SPACING_MM, PlateLayout};
use parts_geom::{PartKind, SceneMesh};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

pub const PURGE_TOWER_SIZE_MM: f32 = 24.0;
pub const FLUSH_WASTE_PER_SWAP_G: f32 = 0.42;

/// Multi-material prime tower placement and swap waste report.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PurgeReport {
    pub tool_count: usize,
    pub tool_swaps: usize,
    pub tower_bounds_xy: Option<[f32; 4]>,
    pub prime_tower_g: f32,
    pub flush_waste_g: f32,
    pub total_purge_g: f32,
}

fn quantize_color(c: [f32; 3]) -> (i32, i32, i32) {
    (
        (c[0].clamp(0.0, 1.0) * 20.0).round() as i32,
        (c[1].clamp(0.0, 1.0) * 20.0).round() as i32,
        (c[2].clamp(0.0, 1.0) * 20.0).round() as i32,
    )
}

/// Detect effective multi-material tool count from explicit `requested_colors` and distinct
/// printed part colors present on the build plate.
pub fn detect_tool_count(mesh: &SceneMesh, requested_colors: usize) -> usize {
    let mut unique_colors: Vec<(i32, i32, i32)> = Vec::new();
    for p in &mesh.parts {
        if matches!(p.kind, PartKind::Printed) {
            let key = quantize_color(p.color);
            if !unique_colors.contains(&key) {
                unique_colors.push(key);
            }
        }
    }
    requested_colors.max(unique_colors.len()).clamp(1, 8)
}

/// Assign each printed `part_id` a deterministic tool index in `0..tool_count`.
pub fn assign_part_tools(mesh: &SceneMesh, tool_count: usize) -> HashMap<u32, u8> {
    let mut map = HashMap::new();
    let tools = tool_count.clamp(1, 8);
    let mut color_to_tool: Vec<((i32, i32, i32), u8)> = Vec::new();

    let printed: Vec<_> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .collect();

    for (idx, part) in printed.iter().enumerate() {
        if tools == 1 {
            map.insert(part.part_id, 0);
            continue;
        }
        let ckey = quantize_color(part.color);
        let tool_id = if let Some(&(_, t)) = color_to_tool.iter().find(|(k, _)| *k == ckey) {
            // If multiple parts share a color while more tools were explicitly requested,
            // distribute them across requested tools deterministically.
            if color_to_tool.len() < tools && printed.len() >= tools {
                (idx % tools) as u8
            } else {
                t
            }
        } else {
            let next_t = (color_to_tool.len() % tools) as u8;
            color_to_tool.push((ckey, next_t));
            next_t
        };
        map.insert(part.part_id, tool_id);
    }

    map
}

/// Place a `24 × 24 mm` multi-material prime tower on `plate` strictly clear of all placed
/// parts (with `PART_SPACING_MM` clearance) and all `BedExclusionZone`s.
pub fn place_purge_tower(plate: &PlateLayout) -> Option<[f32; 4]> {
    let w = PURGE_TOWER_SIZE_MM;
    let h = PURGE_TOWER_SIZE_MM;
    let bed_margin = 5.0_f32;
    let ez_clearance = 2.0_f32;
    let part_clearance = PART_SPACING_MM;

    let max_x = plate.plate_mm[0] - bed_margin - w;
    let max_y = plate.plate_mm[1] - bed_margin - h;
    if max_x < bed_margin || max_y < bed_margin {
        return None;
    }

    let valid = |x0: f32, y0: f32| -> bool {
        let x1 = x0 + w;
        let y1 = y0 + h;
        if x0 < bed_margin - 1e-3
            || y0 < bed_margin - 1e-3
            || x1 > plate.plate_mm[0] - bed_margin + 1e-3
            || y1 > plate.plate_mm[1] - bed_margin + 1e-3
        {
            return false;
        }
        for ez in &plate.exclusion_zones {
            if ez.intersects_aabb([x0, y0], [x1, y1], ez_clearance) {
                return false;
            }
        }
        for pl in &plate.placements {
            let b = pl.bounds_xy;
            if x1 > b[0] - part_clearance
                && x0 < b[2] + part_clearance
                && y1 > b[1] - part_clearance
                && y0 < b[3] + part_clearance
            {
                return false;
            }
        }
        true
    };

    // Determine highest usable Y below any full-width rear exclusion zone (e.g. Bambu purge chute)
    let mut rear_y = max_y;
    for ez in &plate.exclusion_zones {
        if ez.min_xy[1] > plate.plate_mm[1] * 0.5 {
            rear_y = rear_y.min(ez.min_xy[1] - ez_clearance - h - 0.5);
        }
    }
    rear_y = rear_y.max(bed_margin);

    // Preferred corner candidates first (rear-right, front-right, rear-left, mid-right)
    let preferred = [
        [max_x, rear_y],
        [max_x, bed_margin],
        [bed_margin, rear_y],
        [max_x, (bed_margin + rear_y) * 0.5],
        [bed_margin, (bed_margin + rear_y) * 0.5],
    ];
    for [cx, cy] in preferred {
        if valid(cx, cy) {
            return Some([cx, cy, cx + w, cy + h]);
        }
    }

    // Fallback: deterministic 8 mm grid scan preferring rear-right to front-left
    let step = 8.0_f32;
    let mut y = rear_y;
    while y >= bed_margin - 1e-3 {
        let mut x = max_x;
        while x >= bed_margin - 1e-3 {
            if valid(x, y) {
                return Some([x, y, x + w, y + h]);
            }
            x -= step;
        }
        y -= step;
    }

    None
}

/// Build crisp prime-tower perimeter + alternating purge zigzag polylines for one layer.
pub fn build_purge_tower_polylines(
    bounds_xy: [f32; 4],
    layer_index: usize,
    nozzle_mm: f32,
    swapped_this_layer: bool,
) -> Vec<Vec<[f32; 2]>> {
    let inset = nozzle_mm * 0.5;
    let x0 = bounds_xy[0] + inset;
    let y0 = bounds_xy[1] + inset;
    let x1 = bounds_xy[2] - inset;
    let y1 = bounds_xy[3] - inset;
    if x1 - x0 < 4.0 || y1 - y0 < 4.0 {
        return Vec::new();
    }

    let mut lines = Vec::new();
    // Outer structural shell of the prime tower
    lines.push(vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]]);

    // Dense purge zigzag on swap layers; sparse stabilizing infill on pass-through layers
    let inner_x0 = x0 + nozzle_mm * 1.4;
    let inner_y0 = y0 + nozzle_mm * 1.4;
    let inner_x1 = x1 - nozzle_mm * 1.4;
    let inner_y1 = y1 - nozzle_mm * 1.4;
    let spacing = if swapped_this_layer {
        (nozzle_mm * 3.0).max(1.2)
    } else {
        (nozzle_mm * 10.0).max(4.0)
    };

    let mut zig = Vec::new();
    if layer_index.is_multiple_of(2) {
        let mut y = inner_y0;
        let mut flip = false;
        while y <= inner_y1 + 1e-3 {
            if flip {
                zig.push([inner_x1, y]);
                zig.push([inner_x0, y]);
            } else {
                zig.push([inner_x0, y]);
                zig.push([inner_x1, y]);
            }
            flip = !flip;
            y += spacing;
        }
    } else {
        let mut x = inner_x0;
        let mut flip = false;
        while x <= inner_x1 + 1e-3 {
            if flip {
                zig.push([x, inner_y1]);
                zig.push([x, inner_y0]);
            } else {
                zig.push([x, inner_y0]);
                zig.push([x, inner_y1]);
            }
            flip = !flip;
            x += spacing;
        }
    }
    if zig.len() >= 2 {
        lines.push(zig);
    }

    lines
}
