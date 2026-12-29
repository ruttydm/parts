use crate::plate::BedExclusionZone;
use crate::slicer::{SlicedPartLayer, min_dist_to_loops, point_in_solid};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::f32::consts::TAU;

/// One routed organic tree-support branch from a trunk anchor up to an overhang contact tip.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TreeBranchNode {
    pub tip_xy: [f32; 2],
    pub tip_layer: usize,
    pub start_layer: usize,
    pub trunk_xy: [f32; 2],
    pub base_radius_mm: f32,
    pub tip_radius_mm: f32,
}

/// Complete per-layer organic branching tree support toolpath plan for a build plate.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TreeSupportPlan {
    pub layers: Vec<Vec<Vec<[f32; 2]>>>,
    pub branch_count: usize,
    pub trunk_count: usize,
    pub branches: Vec<TreeBranchNode>,
}

#[derive(Clone)]
struct TipCluster {
    xy: [f32; 2],
    tip_layer: usize,
}

#[derive(Clone)]
struct TrunkGroup {
    trunk_xy: [f32; 2],
    start_layer: usize,
    base_radius_mm: f32,
    tips: Vec<TipCluster>,
}

/// Generate organic branching tree supports (`trunk -> branch -> tip`) across all layers on a plate.
///
/// - Detects overhanging edges (`overhang_deg > 48°`) and clusters contact points into tips.
/// - Routes tapering cylindrical trunks from build-plate anchor positions guaranteed outside
///   `exclusion_zones` and solid part interiors (or cleanly rooted on lower open space if enclosed).
/// - Leaves a 1-layer Z interface separation gap (`tip_layer = overhang_layer - 2`).
/// - Emits clean closed polygonal rings per layer (`; TYPE:TREE-SUPPORT`).
pub fn generate_tree_supports(
    layers: &[Vec<SlicedPartLayer>],
    plate_mm: [f32; 2],
    exclusion_zones: &[BedExclusionZone],
    nozzle_mm: f32,
    layer_height_mm: f32,
) -> TreeSupportPlan {
    let n_layers = layers.len();
    if n_layers < 3 {
        return TreeSupportPlan {
            layers: vec![Vec::new(); n_layers],
            ..Default::default()
        };
    }

    let nozzle = nozzle_mm.max(0.2);
    let layer_h = layer_height_mm.max(0.05);
    let xy_clearance = nozzle * 1.45;
    let tip_radius = (nozzle * 2.4).clamp(0.85, 1.35);

    let in_safe_bed = |p: [f32; 2], r: f32| -> bool {
        let margin = r + 2.0;
        if p[0] < margin
            || p[0] > plate_mm[0] - margin
            || p[1] < margin
            || p[1] > plate_mm[1] - margin
        {
            return false;
        }
        !exclusion_zones
            .iter()
            .any(|ez| ez.intersects_aabb([p[0] - r, p[1] - r], [p[0] + r, p[1] + r], 1.0))
    };

    let clear_of_solid = |p: [f32; 2], r: f32, part_layers: &[SlicedPartLayer]| -> bool {
        !part_layers.iter().any(|pl| {
            point_in_solid(p, &pl.loops) || min_dist_to_loops(p, &pl.loops) < r + xy_clearance
        })
    };

    // 1. Collect overhanging contact points above layer 2 (maintaining 1-layer Z interface gap)
    let mut raw_tips: Vec<TipCluster> = Vec::new();
    for layer_idx in (2..n_layers).rev() {
        let tip_layer = layer_idx.saturating_sub(2);
        let target_parts = &layers[tip_layer];
        for part_layer in &layers[layer_idx] {
            for &(a, b) in &part_layer.overhang_segments {
                let dx = b[0] - a[0];
                let dy = b[1] - a[1];
                let seg_len = dx.hypot(dy);
                if seg_len < 0.2 {
                    continue;
                }
                let samples = ((seg_len / 3.5).ceil() as usize).clamp(1, 8);
                // Outward airward normal (solid lies to the LEFT of a->b, so air lies to the RIGHT)
                let air_nx = dy / seg_len;
                let air_ny = -dx / seg_len;
                for s in 0..samples {
                    let t = (s as f32 + 0.5) / samples as f32;
                    let base_pt = [a[0] + dx * t, a[1] + dy * t];
                    // Probe base point then small airward offsets to land cleanly inside open air below overhang
                    let offsets = [0.0_f32, nozzle * 1.6, -nozzle * 1.6, nozzle * 3.0];
                    let mut chosen = None;
                    for off in offsets {
                        let cand = [base_pt[0] + air_nx * off, base_pt[1] + air_ny * off];
                        if in_safe_bed(cand, tip_radius)
                            && clear_of_solid(cand, tip_radius * 0.55, target_parts)
                        {
                            chosen = Some(cand);
                            break;
                        }
                    }
                    if let Some(pt) = chosen {
                        raw_tips.push(TipCluster { xy: pt, tip_layer });
                    }
                }
            }
        }
    }

    if raw_tips.is_empty() {
        return TreeSupportPlan {
            layers: vec![Vec::new(); n_layers],
            ..Default::default()
        };
    }

    // 2. Cluster nearby overhang tips within 4.5 mm radius (keeping highest tip_layer per cluster)
    let mut tips: Vec<TipCluster> = Vec::new();
    const TIP_MERGE_R: f32 = 4.5;
    for cand in raw_tips {
        if let Some(existing) = tips
            .iter_mut()
            .find(|t| (t.xy[0] - cand.xy[0]).hypot(t.xy[1] - cand.xy[1]) < TIP_MERGE_R)
        {
            if cand.tip_layer > existing.tip_layer {
                existing.tip_layer = cand.tip_layer;
                existing.xy = [
                    0.5 * (existing.xy[0] + cand.xy[0]),
                    0.5 * (existing.xy[1] + cand.xy[1]),
                ];
            }
        } else {
            tips.push(cand);
        }
    }

    // 3. Group nearby tips into organic trunks (within 18 mm XY radius)
    const TRUNK_CLUSTER_R: f32 = 18.0;
    let mut raw_groups: Vec<Vec<TipCluster>> = Vec::new();
    for tip in tips {
        if let Some(grp) = raw_groups.iter_mut().find(|g| {
            let cx = g.iter().map(|t| t.xy[0]).sum::<f32>() / g.len() as f32;
            let cy = g.iter().map(|t| t.xy[1]).sum::<f32>() / g.len() as f32;
            (tip.xy[0] - cx).hypot(tip.xy[1] - cy) <= TRUNK_CLUSTER_R
        }) {
            grp.push(tip);
        } else {
            raw_groups.push(vec![tip]);
        }
    }

    let mut trunks: Vec<TrunkGroup> = Vec::new();
    let mut branches: Vec<TreeBranchNode> = Vec::new();

    for group_tips in raw_groups {
        let count = group_tips.len() as f32;
        let cx = group_tips.iter().map(|t| t.xy[0]).sum::<f32>() / count;
        let cy = group_tips.iter().map(|t| t.xy[1]).sum::<f32>() / count;
        let max_tip_layer = group_tips.iter().map(|t| t.tip_layer).max().unwrap_or(1);
        let tip_height_mm = (max_tip_layer as f32 + 1.0) * layer_h;
        let base_radius = (1.6 + 0.045 * tip_height_mm + 0.25 * count.sqrt()).clamp(2.0, 4.2);
        let max_reach = (tip_height_mm * 1.15).clamp(8.0, 44.0);

        // Prefer a bed anchor at layer 0 clear of solid parts and exclusion zones
        let anchor = find_bed_anchor(
            [cx, cy],
            base_radius,
            max_reach,
            &layers[0],
            &in_safe_bed,
            &clear_of_solid,
        );

        let (trunk_xy, start_layer) = if let Some(bed_pt) = anchor {
            (bed_pt, 0usize)
        } else {
            // Enclosed overhang above a lower solid deck: root cleanly above the deck with 1-layer gap
            let mut root_layer = None;
            for l in (0..=max_tip_layer).rev() {
                if !clear_of_solid([cx, cy], tip_radius * 0.8, &layers[l]) {
                    let cand_l = (l + 2).min(max_tip_layer);
                    if cand_l < max_tip_layer && in_safe_bed([cx, cy], tip_radius) {
                        root_layer = Some(cand_l);
                    }
                    break;
                }
            }
            if let Some(rl) = root_layer {
                ([cx, cy], rl)
            } else if in_safe_bed([cx, cy], tip_radius) {
                ([cx, cy], 0)
            } else {
                continue;
            }
        };

        for t in &group_tips {
            if t.tip_layer >= start_layer {
                branches.push(TreeBranchNode {
                    tip_xy: t.xy,
                    tip_layer: t.tip_layer,
                    start_layer,
                    trunk_xy,
                    base_radius_mm: base_radius,
                    tip_radius_mm: tip_radius,
                });
            }
        }

        trunks.push(TrunkGroup {
            trunk_xy,
            start_layer,
            base_radius_mm: base_radius,
            tips: group_tips,
        });
    }

    // 4. Slice each trunk -> branch -> tip taper into clean polygonal loops per layer
    let mut out_layers: Vec<Vec<Vec<[f32; 2]>>> = vec![Vec::new(); n_layers];

    for (layer_idx, part_layers) in layers.iter().enumerate() {
        let mut rings: Vec<Vec<[f32; 2]>> = Vec::new();
        let mut emitted_centers: HashSet<(i32, i32)> = HashSet::new();

        for trunk in &trunks {
            if layer_idx < trunk.start_layer {
                continue;
            }
            let max_l = trunk.tips.iter().map(|t| t.tip_layer).max().unwrap_or(0);
            if layer_idx > max_l {
                continue;
            }

            let trunk_span = (max_l.saturating_sub(trunk.start_layer)).max(1) as f32;
            let trunk_t = ((layer_idx - trunk.start_layer) as f32 / trunk_span).clamp(0.0, 1.0);

            // Lower 45% of trunk: unified tapering cylindrical trunk ring
            if trunk_t <= 0.45 {
                let r = lerp(
                    trunk.base_radius_mm,
                    trunk.base_radius_mm * 0.72,
                    trunk_t / 0.45,
                );
                if let Some(ring) = build_safe_tree_ring(
                    trunk.trunk_xy,
                    r,
                    nozzle,
                    xy_clearance,
                    plate_mm,
                    exclusion_zones,
                    part_layers,
                ) {
                    let key = (
                        (trunk.trunk_xy[0] * 2.0).round() as i32,
                        (trunk.trunk_xy[1] * 2.0).round() as i32,
                    );
                    if emitted_centers.insert(key) {
                        rings.push(ring);
                    }
                }
                continue;
            }

            // Upper 55%: smoothstep organic split from trunk toward each active branch tip!
            for tip in &trunk.tips {
                if layer_idx > tip.tip_layer || layer_idx < trunk.start_layer {
                    continue;
                }
                let span = (tip.tip_layer.saturating_sub(trunk.start_layer)).max(1) as f32;
                let t = ((layer_idx - trunk.start_layer) as f32 / span).clamp(0.0, 1.0);
                let u = ((t - 0.45) / 0.55).clamp(0.0, 1.0);
                let smooth = u * u * (3.0 - 2.0 * u);

                let cx = lerp(trunk.trunk_xy[0], tip.xy[0], smooth);
                let cy = lerp(trunk.trunk_xy[1], tip.xy[1], smooth);
                let mid_r = (trunk.base_radius_mm * 0.72).max(tip_radius * 1.15);
                let r = lerp(mid_r, tip_radius, smooth);

                let key = ((cx * 2.0).round() as i32, (cy * 2.0).round() as i32);
                if !emitted_centers.insert(key) {
                    continue;
                }

                if let Some(ring) = build_safe_tree_ring(
                    [cx, cy],
                    r,
                    nozzle,
                    xy_clearance,
                    plate_mm,
                    exclusion_zones,
                    part_layers,
                ) {
                    rings.push(ring);
                }
            }
        }

        out_layers[layer_idx] = rings;
    }

    TreeSupportPlan {
        layers: out_layers,
        branch_count: branches.len(),
        trunk_count: trunks.len(),
        branches,
    }
}

type SafeBedCheck<'a> = &'a dyn Fn([f32; 2], f32) -> bool;
type ClearSolidCheck<'a> = &'a dyn Fn([f32; 2], f32, &[SlicedPartLayer]) -> bool;

fn find_bed_anchor(
    origin: [f32; 2],
    radius: f32,
    max_reach: f32,
    layer0_parts: &[SlicedPartLayer],
    in_safe_bed: SafeBedCheck<'_>,
    clear_of_solid: ClearSolidCheck<'_>,
) -> Option<[f32; 2]> {
    if in_safe_bed(origin, radius) && clear_of_solid(origin, radius, layer0_parts) {
        return Some(origin);
    }

    let step = 3.0_f32;
    let mut dist = step;
    while dist <= max_reach {
        let angles = 16usize;
        for k in 0..angles {
            let ang = (k as f32 / angles as f32) * TAU;
            let cand = [origin[0] + dist * ang.cos(), origin[1] + dist * ang.sin()];
            if in_safe_bed(cand, radius) && clear_of_solid(cand, radius, layer0_parts) {
                return Some(cand);
            }
        }
        dist += step;
    }
    None
}

/// Build a closed polygonal tree-support ring strictly inside bed bounds, clear of exclusion
/// zones, and clear of solid part plastic (shrinking or gently deflecting if close to a wall).
#[allow(clippy::too_many_arguments)]
fn build_safe_tree_ring(
    center: [f32; 2],
    desired_r: f32,
    nozzle: f32,
    xy_clearance: f32,
    plate_mm: [f32; 2],
    exclusion_zones: &[BedExclusionZone],
    part_layers: &[SlicedPartLayer],
) -> Option<Vec<[f32; 2]>> {
    let min_r = (nozzle * 1.4).max(0.55);
    let ring_valid = |c: [f32; 2], r: f32| -> bool {
        if c[0] - r < 1.5
            || c[0] + r > plate_mm[0] - 1.5
            || c[1] - r < 1.5
            || c[1] + r > plate_mm[1] - 1.5
        {
            return false;
        }
        if exclusion_zones
            .iter()
            .any(|ez| ez.intersects_aabb([c[0] - r, c[1] - r], [c[0] + r, c[1] + r], 0.5))
        {
            return false;
        }
        !part_layers.iter().any(|pl| {
            point_in_solid(c, &pl.loops) || min_dist_to_loops(c, &pl.loops) < r + xy_clearance * 0.7
        })
    };

    // Try desired radius, then gentle radius reduction, then tiny lateral deflection away from wall
    let mut chosen: Option<([f32; 2], f32)> = None;
    for scale in [1.0_f32, 0.80, 0.62, 0.48] {
        let r = (desired_r * scale).max(min_r);
        if ring_valid(center, r) {
            chosen = Some((center, r));
            break;
        }
    }

    if chosen.is_none() {
        let r = (desired_r * 0.65).max(min_r);
        for d in [1.5_f32, 3.0, 4.5] {
            for k in 0..8 {
                let ang = (k as f32 / 8.0) * TAU;
                let c = [center[0] + d * ang.cos(), center[1] + d * ang.sin()];
                if ring_valid(c, r) {
                    chosen = Some((c, r));
                    break;
                }
            }
            if chosen.is_some() {
                break;
            }
        }
    }

    let (c, r) = chosen?;
    let sides = if r >= 2.5 { 16 } else { 12 };
    let mut pts = Vec::with_capacity(sides + 1);
    for i in 0..=sides {
        let ang = (i % sides) as f32 / sides as f32 * TAU;
        pts.push([c[0] + r * ang.cos(), c[1] + r * ang.sin()]);
    }
    Some(pts)
}

#[inline]
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}
