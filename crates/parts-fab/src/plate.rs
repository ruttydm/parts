use parts_geom::{PartKind, SceneMesh};
use serde::{Deserialize, Serialize};

pub const DEFAULT_PLATE_MM: [f32; 2] = [256.0, 256.0];
pub const DEFAULT_MAX_Z_MM: f32 = 256.0;
pub const PART_SPACING_MM: f32 = 6.0;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BedExclusionZone {
    pub name: String,
    pub min_xy: [f32; 2],
    pub max_xy: [f32; 2],
}

impl BedExclusionZone {
    pub fn new(name: impl Into<String>, min_xy: [f32; 2], max_xy: [f32; 2]) -> Self {
        Self {
            name: name.into(),
            min_xy: [min_xy[0].min(max_xy[0]), min_xy[1].min(max_xy[1])],
            max_xy: [min_xy[0].max(max_xy[0]), min_xy[1].max(max_xy[1])],
        }
    }

    pub fn contains_point(&self, p: [f32; 2]) -> bool {
        const EPS: f32 = 1e-4;
        p[0] > self.min_xy[0] + EPS
            && p[0] < self.max_xy[0] - EPS
            && p[1] > self.min_xy[1] + EPS
            && p[1] < self.max_xy[1] - EPS
    }

    pub fn intersects_aabb(&self, min_xy: [f32; 2], max_xy: [f32; 2], clearance: f32) -> bool {
        max_xy[0] > self.min_xy[0] - clearance
            && min_xy[0] < self.max_xy[0] + clearance
            && max_xy[1] > self.min_xy[1] - clearance
            && min_xy[1] < self.max_xy[1] + clearance
    }

    /// Exact Liang–Barsky 2D segment vs axis-aligned exclusion box intersection.
    pub fn intersects_segment(&self, a: [f32; 2], b: [f32; 2]) -> bool {
        const EPS: f64 = 1e-4;
        let x_min = self.min_xy[0] as f64 + EPS;
        let x_max = self.max_xy[0] as f64 - EPS;
        let y_min = self.min_xy[1] as f64 + EPS;
        let y_max = self.max_xy[1] as f64 - EPS;
        if x_min >= x_max || y_min >= y_max {
            return false;
        }

        let x0 = a[0] as f64;
        let y0 = a[1] as f64;
        let dx = b[0] as f64 - x0;
        let dy = b[1] as f64 - y0;

        let mut t0 = 0.0_f64;
        let mut t1 = 1.0_f64;

        let checks = [
            (-dx, x0 - x_min),
            (dx, x_max - x0),
            (-dy, y0 - y_min),
            (dy, y_max - y0),
        ];

        for (p, q) in checks {
            if p.abs() < 1e-12 {
                if q < 0.0 {
                    return false;
                }
            } else {
                let r = q / p;
                if p < 0.0 {
                    if r > t1 {
                        return false;
                    }
                    if r > t0 {
                        t0 = r;
                    }
                } else {
                    if r < t0 {
                        return false;
                    }
                    if r < t1 {
                        t1 = r;
                    }
                }
            }
        }
        t0 <= t1
    }
}

/// Default Bambu Lab P1S bed exclusion zones:
/// - Front-left physical filament cutter `[0..28, 0..28]`
/// - Rear purge chute margin `[0..plate_x, plate_y-10..plate_y]`
pub fn default_bambu_p1s_exclusions(plate_mm: [f32; 2]) -> Vec<BedExclusionZone> {
    let rear_y = (plate_mm[1] - 10.0).max(0.0);
    vec![
        BedExclusionZone::new("filament_cutter", [0.0, 0.0], [28.0, 28.0]),
        BedExclusionZone::new(
            "rear_purge_chute",
            [0.0, rear_y],
            [plate_mm[0], plate_mm[1]],
        ),
    ]
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlatePlacement {
    pub part_id: u32,
    pub part_name: String,
    pub plate_index: usize,
    pub offset_xy: [f32; 2],
    pub bounds_xy: [f32; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlateLayout {
    pub plate_index: usize,
    pub plate_mm: [f32; 2],
    pub exclusion_zones: Vec<BedExclusionZone>,
    pub placements: Vec<PlatePlacement>,
    pub fits: bool,
}

#[derive(Debug, Clone)]
struct NestItem {
    part_id: u32,
    part_name: String,
    min_xy: [f32; 2],
    size_xy: [f32; 2],
    size_z: f32,
}

/// Multi-plate shelf bin-packer with `PART_SPACING_MM` spacing, bed exclusion-zone avoidance,
/// and per-plate centering on the usable build area.
pub fn nest_printed_parts(
    mesh: &SceneMesh,
    plate_mm: [f32; 2],
    max_z_mm: f32,
    exclusion_zones: &[BedExclusionZone],
) -> Vec<PlateLayout> {
    let printed: Vec<_> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .collect();
    let targets: Vec<_> = if printed.is_empty() {
        mesh.parts.iter().collect()
    } else {
        printed
    };

    if targets.is_empty() {
        return vec![PlateLayout {
            plate_index: 0,
            plate_mm,
            exclusion_zones: exclusion_zones.to_vec(),
            placements: Vec::new(),
            fits: true,
        }];
    }

    let mut items: Vec<NestItem> = targets
        .into_iter()
        .filter(|p| p.bounds.is_valid())
        .map(|p| {
            let sz = p.bounds.size();
            NestItem {
                part_id: p.part_id,
                part_name: p.name.clone(),
                min_xy: [p.bounds.min.x, p.bounds.min.y],
                size_xy: [sz.x.max(0.1), sz.y.max(0.1)],
                size_z: sz.z.max(0.1),
            }
        })
        .collect();

    // Sort tallest (Y) then widest (X) first for tight deterministic shelf packing
    items.sort_by(|a, b| {
        b.size_xy[1]
            .total_cmp(&a.size_xy[1])
            .then_with(|| b.size_xy[0].total_cmp(&a.size_xy[0]))
            .then_with(|| a.part_id.cmp(&b.part_id))
    });

    let mut plates: Vec<PlateLayout> = Vec::new();
    let mut cur_placements: Vec<PlatePlacement> = Vec::new();
    let mut cur_fits = true;
    let mut cur_x = 0.0_f32;
    let mut cur_y = 0.0_f32;
    let mut row_h = 0.0_f32;

    let bed_margin = 4.0_f32;
    let ez_clearance = 1.0_f32;

    let start_plate = |cur_x: &mut f32, cur_y: &mut f32, row_h: &mut f32| {
        *cur_x = bed_margin;
        *cur_y = bed_margin;
        *row_h = 0.0;
    };
    start_plate(&mut cur_x, &mut cur_y, &mut row_h);

    for item in items {
        let w = item.size_xy[0];
        let h = item.size_xy[1];
        let z_ok = item.size_z <= max_z_mm + 1e-3;

        let margin = if w + 2.0 * bed_margin <= plate_mm[0] && h + 2.0 * bed_margin <= plate_mm[1] {
            bed_margin
        } else {
            0.5
        };

        if let Some((px, py, next_x, next_y, next_row_h)) = find_slot_on_plate(
            w,
            h,
            cur_x.max(margin),
            cur_y.max(margin),
            row_h,
            margin,
            plate_mm,
            exclusion_zones,
            ez_clearance,
        ) {
            let plate_idx = plates.len();
            cur_placements.push(make_placement(&item, plate_idx, px, py));
            cur_fits &= z_ok;
            cur_x = next_x;
            cur_y = next_y;
            row_h = next_row_h;
            continue;
        }

        // Current plate is full — finalize if non-empty and spill onto a fresh plate
        if !cur_placements.is_empty() {
            let plate_idx = plates.len();
            center_plate_placements(&mut cur_placements, plate_mm, exclusion_zones, margin);
            plates.push(PlateLayout {
                plate_index: plate_idx,
                plate_mm,
                exclusion_zones: exclusion_zones.to_vec(),
                placements: std::mem::take(&mut cur_placements),
                fits: cur_fits,
            });
            cur_fits = true;
            start_plate(&mut cur_x, &mut cur_y, &mut row_h);
        }

        let plate_idx = plates.len();
        if let Some((px, py, next_x, next_y, next_row_h)) = find_slot_on_plate(
            w,
            h,
            margin,
            margin,
            0.0,
            margin,
            plate_mm,
            exclusion_zones,
            ez_clearance,
        ) {
            cur_placements.push(make_placement(&item, plate_idx, px, py));
            cur_fits &= z_ok;
            cur_x = next_x;
            cur_y = next_y;
            row_h = next_row_h;
        } else {
            // Single oversized part: place centered on its own plate and mark fits = false
            let px = ((plate_mm[0] - w) * 0.5).max(0.0);
            let py = ((plate_mm[1] - h) * 0.5).max(0.0);
            cur_placements.push(make_placement(&item, plate_idx, px, py));
            plates.push(PlateLayout {
                plate_index: plate_idx,
                plate_mm,
                exclusion_zones: exclusion_zones.to_vec(),
                placements: std::mem::take(&mut cur_placements),
                fits: false,
            });
            cur_fits = true;
            start_plate(&mut cur_x, &mut cur_y, &mut row_h);
        }
    }

    if !cur_placements.is_empty() {
        let plate_idx = plates.len();
        center_plate_placements(&mut cur_placements, plate_mm, exclusion_zones, 1.0);
        plates.push(PlateLayout {
            plate_index: plate_idx,
            plate_mm,
            exclusion_zones: exclusion_zones.to_vec(),
            placements: cur_placements,
            fits: cur_fits,
        });
    }

    if plates.is_empty() {
        plates.push(PlateLayout {
            plate_index: 0,
            plate_mm,
            exclusion_zones: exclusion_zones.to_vec(),
            placements: Vec::new(),
            fits: true,
        });
    }

    plates
}

fn make_placement(item: &NestItem, plate_index: usize, px: f32, py: f32) -> PlatePlacement {
    PlatePlacement {
        part_id: item.part_id,
        part_name: item.part_name.clone(),
        plate_index,
        offset_xy: [px - item.min_xy[0], py - item.min_xy[1]],
        bounds_xy: [px, py, px + item.size_xy[0], py + item.size_xy[1]],
    }
}

#[allow(clippy::too_many_arguments)]
fn find_slot_on_plate(
    w: f32,
    h: f32,
    mut x: f32,
    mut y: f32,
    mut row_h: f32,
    margin: f32,
    plate_mm: [f32; 2],
    exclusion_zones: &[BedExclusionZone],
    ez_clearance: f32,
) -> Option<(f32, f32, f32, f32, f32)> {
    let max_x = plate_mm[0] - margin;
    let max_y = plate_mm[1] - margin;

    for _ in 0..256 {
        if y + h > max_y + 1e-4 {
            return None;
        }
        if x + w > max_x + 1e-4 {
            // Move to next shelf
            let step = if row_h > 0.0 {
                row_h + PART_SPACING_MM
            } else {
                // Find lowest exclusion zone bottom blocking this row if row_h == 0
                let mut next_y = y + PART_SPACING_MM;
                for ez in exclusion_zones {
                    if ez.intersects_aabb([margin, y], [margin + w, y + h], ez_clearance) {
                        next_y = next_y.max(ez.max_xy[1] + ez_clearance + 0.1);
                    }
                }
                next_y - y
            };
            y += step;
            x = margin;
            row_h = 0.0;
            continue;
        }

        // Check exclusion zones at candidate [x..x+w, y..y+h]
        let mut blocked_x: Option<f32> = None;
        for ez in exclusion_zones {
            if ez.intersects_aabb([x, y], [x + w, y + h], ez_clearance) {
                let jump = ez.max_xy[0] + ez_clearance + 0.1;
                blocked_x = Some(blocked_x.map_or(jump, |prev| prev.max(jump)));
            }
        }
        if let Some(nx) = blocked_x {
            if nx + w <= max_x + 1e-4 {
                x = nx;
            } else {
                // Cannot fit to the right of exclusion zone on this shelf; jump shelf up
                let mut next_y = y + if row_h > 0.0 {
                    row_h + PART_SPACING_MM
                } else {
                    0.0
                };
                for ez in exclusion_zones {
                    if ez.intersects_aabb([x, y], [x + w, y + h], ez_clearance) {
                        next_y = next_y.max(ez.max_xy[1] + ez_clearance + 0.1);
                    }
                }
                if next_y <= y + 1e-3 {
                    return None;
                }
                y = next_y;
                x = margin;
                row_h = 0.0;
            }
            continue;
        }

        let new_row_h = row_h.max(h);
        let next_x = x + w + PART_SPACING_MM;
        return Some((x, y, next_x, y, new_row_h));
    }

    None
}

fn center_plate_placements(
    placements: &mut [PlatePlacement],
    plate_mm: [f32; 2],
    exclusion_zones: &[BedExclusionZone],
    min_margin: f32,
) {
    if placements.is_empty() {
        return;
    }

    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for p in placements.iter() {
        min_x = min_x.min(p.bounds_xy[0]);
        min_y = min_y.min(p.bounds_xy[1]);
        max_x = max_x.max(p.bounds_xy[2]);
        max_y = max_y.max(p.bounds_xy[3]);
    }

    // Determine usable Y top below full-width rear exclusion zones (e.g. purge chute)
    let mut usable_max_y = plate_mm[1] - min_margin;
    for ez in exclusion_zones {
        if ez.min_xy[0] <= 1.0
            && ez.max_xy[0] >= plate_mm[0] - 1.0
            && ez.min_xy[1] > plate_mm[1] * 0.5
        {
            usable_max_y = usable_max_y.min(ez.min_xy[1] - 1.0);
        }
    }

    let target_cx = plate_mm[0] * 0.5;
    let target_cy = (min_margin + usable_max_y) * 0.5;
    let cur_cx = (min_x + max_x) * 0.5;
    let cur_cy = (min_y + max_y) * 0.5;
    let desired_dx = target_cx - cur_cx;
    let desired_dy = target_cy - cur_cy;

    let shift_valid = |dx: f32, dy: f32| -> bool {
        for p in placements.iter() {
            let b = [
                p.bounds_xy[0] + dx,
                p.bounds_xy[1] + dy,
                p.bounds_xy[2] + dx,
                p.bounds_xy[3] + dy,
            ];
            if b[0] < min_margin - 1e-3
                || b[1] < min_margin - 1e-3
                || b[2] > plate_mm[0] - min_margin + 1e-3
                || b[3] > plate_mm[1] - min_margin + 1e-3
            {
                return false;
            }
            for ez in exclusion_zones {
                if ez.intersects_aabb([b[0], b[1]], [b[2], b[3]], 0.75) {
                    return false;
                }
            }
        }
        true
    };

    // Try full center shift, then independent X/Y shifts, then damped fractions
    let chosen = if shift_valid(desired_dx, desired_dy) {
        (desired_dx, desired_dy)
    } else {
        let dx = if shift_valid(desired_dx, 0.0) {
            desired_dx
        } else {
            0.0
        };
        let dy = if shift_valid(dx, desired_dy) {
            desired_dy
        } else {
            0.0
        };
        (dx, dy)
    };

    if chosen.0.abs() > 1e-4 || chosen.1.abs() > 1e-4 {
        for p in placements.iter_mut() {
            p.offset_xy[0] += chosen.0;
            p.offset_xy[1] += chosen.1;
            p.bounds_xy[0] += chosen.0;
            p.bounds_xy[1] += chosen.1;
            p.bounds_xy[2] += chosen.0;
            p.bounds_xy[3] += chosen.1;
        }
    }
}
