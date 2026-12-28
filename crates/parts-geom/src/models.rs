use crate::advanced_ops::{draft_extrude, involute_gear_2d};
use crate::boolean3d::boolean_union;
use crate::brep::{
    AnalyticSurface, BRepAssembly, BRepSolid, CoEdge, EdgeCurve, FaceLineage, FaceLoop, PmiKind,
    StepPmiAnnotation,
};
use crate::builder::{PartBuilder, SceneBuilder};
use crate::nurbs::{
    NurbsCurve, NurbsSurface, RadiusLaw, TrimLoop2D, TrimmedNurbsFace, Vec3d,
    rolling_ball_variable_fillet,
};
use crate::ops::{
    BoreSpec, add_bore, add_boss, cut_pocket, cut_pocket_on_face, extrude, revolve, rotate_xyz,
    translate,
};
use crate::profile2d::{Contour2D, Profile2D, Vec2};
use crate::step_ap242::StepStyleColor;
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

const COLOR_ENCLOSURE_BODY: [f32; 3] = [0.22, 0.45, 0.56];
const COLOR_ENCLOSURE_LID: [f32; 3] = [0.78, 0.75, 0.68];

const COLOR_HOUSING_PETG: [f32; 3] = [0.91, 0.44, 0.21];
const COLOR_BEARING_OUTER: [f32; 3] = [0.78, 0.81, 0.86];
const COLOR_BEARING_INNER: [f32; 3] = [0.75, 0.78, 0.83];
const COLOR_BEARING_SEAL: [f32; 3] = [0.16, 0.18, 0.22];
const COLOR_BOLT_OXIDE: [f32; 3] = [0.24, 0.27, 0.33];

const COLOR_CLAMP_PETG: [f32; 3] = [0.88, 0.48, 0.22];
const COLOR_LATCH_TEAL: [f32; 3] = [0.20, 0.68, 0.68];
const COLOR_BRASS_INSERT: [f32; 3] = [0.86, 0.70, 0.28];
const COLOR_STEEL_PIN: [f32; 3] = [0.73, 0.76, 0.81];

const DENSITY_PETG: f32 = 1.27;
const DENSITY_STEEL: f32 = 7.85;
const DENSITY_BRASS: f32 = 8.50;

type PerimNode = (f32, f32, bool, Option<(f32, f32)>);

fn param(params: &BTreeMap<String, f32>, key: &str, default: f32) -> f32 {
    params.get(key).copied().unwrap_or(default)
}

fn diff_for(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
    key: &str,
    default: f32,
) -> DiffTag {
    let Some(base) = baseline else {
        return DiffTag::Unchanged;
    };
    let cur = param(params, key, default);
    let old = param(base, key, default);
    let d = cur - old;
    if d > 0.01 {
        DiffTag::Added
    } else if d < -0.01 {
        DiffTag::Removed
    } else {
        DiffTag::Unchanged
    }
}

fn combine_diff(a: DiffTag, b: DiffTag) -> DiffTag {
    if a != DiffTag::Unchanged { a } else { b }
}

/// Simple deterministic ear-clipping triangulator for a non-self-intersecting CCW 2D polygon.
fn triangulate_ccw_2d(pts: &[(f32, f32)]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    let cross2 = |a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> f32 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let point_in_tri = |p: (f32, f32), a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> bool {
        let c1 = cross2(a, b, p);
        let c2 = cross2(b, c, p);
        let c3 = cross2(c, a, p);
        c1 >= -1e-6 && c2 >= -1e-6 && c3 >= -1e-6
    };

    let mut poly: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n.saturating_sub(2));
    let mut guard = 0usize;

    while poly.len() > 3 && guard < n * n * 2 {
        guard += 1;
        let m = poly.len();
        let mut clipped = false;
        for i in 0..m {
            let ip = poly[(i + m - 1) % m];
            let ic = poly[i];
            let inx = poly[(i + 1) % m];
            let a = pts[ip];
            let b = pts[ic];
            let c = pts[inx];
            if cross2(a, b, c) <= 1e-7 {
                continue;
            }
            let mut inside = false;
            for &k in &poly {
                if k == ip || k == ic || k == inx {
                    continue;
                }
                if point_in_tri(pts[k], a, b, c) {
                    inside = true;
                    break;
                }
            }
            if !inside {
                tris.push([ip, ic, inx]);
                poly.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            // Relax collinearity if needed
            let mut best = None;
            let mut best_area = -1.0f32;
            for i in 0..m {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                let area = cross2(pts[ip], pts[ic], pts[inx]);
                if area > best_area {
                    best_area = area;
                    best = Some(i);
                }
            }
            if let Some(i) = best {
                let ip = poly[(i + m - 1) % m];
                let ic = poly[i];
                let inx = poly[(i + 1) % m];
                tris.push([ip, ic, inx]);
                poly.remove(i);
            } else {
                break;
            }
        }
    }
    if poly.len() == 3 {
        tris.push([poly[0], poly[1], poly[2]]);
    }
    tris
}

// ============================================================================
// SHOWCASE MODEL 1: 608-2RS Pillow-Block Bearing Housing
// ============================================================================

pub fn build_bearing_block(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    let bore_d = param(params, "bore_d", 22.20).clamp(14.0, 34.0);
    let pitch = param(params, "pitch", 54.0).clamp(24.0, 96.0);
    let wall = param(params, "wall", 5.0).clamp(1.2, 14.0);
    let height = param(params, "height", 32.0).clamp(20.0, 60.0);
    let depth = param(params, "depth", 18.0).clamp(10.0, 40.0);

    let bore_r = bore_d * 0.5;
    let outer_r = bore_r + wall;
    let flange_h = 8.0_f32.min((height - bore_r - 2.0).max(4.5));
    let base_w = (pitch + 22.0).max(bore_d + 2.0 * wall + 20.0);
    let half_w = base_w * 0.5;
    let half_y = depth * 0.5;
    let hole_x = pitch * 0.5;
    let bolt_r = 2.25_f32; // Ø4.5 mm M4 clearance
    let cbore_r = 3.90_f32; // Ø7.8 mm M4 DIN 912 counterbore
    let cbore_d = 2.5_f32.min(flange_h * 0.45);
    let cbore_z = flange_h - cbore_d;

    let seat_diff = diff_for(params, baseline, "bore_d", 22.20);
    let tower_diff = combine_diff(
        diff_for(params, baseline, "wall", 5.0),
        diff_for(params, baseline, "height", 32.0),
    );
    let pitch_diff = diff_for(params, baseline, "pitch", 54.0);
    let depth_diff = diff_for(params, baseline, "depth", 18.0);
    let front_diff = combine_diff(tower_diff, depth_diff);

    let mut scene = SceneBuilder::new("608-2RS Bearing Block");

    // ------------------------------------------------------------------------
    // Part 0: Printed PETG Pillow-Block Housing
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "housing",
            "Pillow-Block Housing",
            "PETG",
            PartKind::Printed,
            COLOR_HOUSING_PETG,
            Vec3::ZERO,
            DENSITY_PETG,
        );

        let flange_y_wall = (half_y - cbore_r).max(0.5);
        let f_seat = pb.add_face(
            "housing.seat",
            SurfaceKind::Cylinder {
                radius: bore_r,
                axis: Vec3::Y,
            },
            COLOR_HOUSING_PETG,
            Some(wall),
            seat_diff,
        );
        let f_rim_front = pb.add_face(
            "housing.seat_rim_front",
            SurfaceKind::Cone,
            COLOR_HOUSING_PETG,
            Some(wall),
            seat_diff,
        );
        let f_rim_back = pb.add_face(
            "housing.seat_rim_back",
            SurfaceKind::Cone,
            COLOR_HOUSING_PETG,
            Some(wall),
            seat_diff,
        );
        let f_tower = pb.add_face(
            "housing.tower",
            SurfaceKind::Cylinder {
                radius: outer_r,
                axis: Vec3::Y,
            },
            COLOR_HOUSING_PETG,
            Some(wall),
            tower_diff,
        );
        let f_tower_front = pb.add_face(
            "housing.tower_front",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(wall),
            front_diff,
        );
        let f_tower_back = pb.add_face(
            "housing.tower_back",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(wall),
            front_diff,
        );
        let f_rib_left = pb.add_face(
            "housing.rib_left",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(5.0),
            tower_diff,
        );
        let f_rib_right = pb.add_face(
            "housing.rib_right",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(5.0),
            tower_diff,
        );
        let f_base_top = pb.add_face(
            "housing.base_top",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(flange_h),
            pitch_diff,
        );
        let f_base_bottom = pb.add_face(
            "housing.base_bottom",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(flange_h),
            DiffTag::Unchanged,
        );
        let f_base_side = pb.add_face(
            "housing.base_side",
            SurfaceKind::Plane,
            COLOR_HOUSING_PETG,
            Some(flange_y_wall),
            combine_diff(pitch_diff, depth_diff),
        );
        let mount_diff = if pitch_diff != DiffTag::Unchanged {
            DiffTag::Shifted
        } else {
            DiffTag::Unchanged
        };
        let f_mount_left = pb.add_face(
            "housing.mounts[left]",
            SurfaceKind::Cylinder {
                radius: bolt_r,
                axis: Vec3::Z,
            },
            COLOR_HOUSING_PETG,
            Some(flange_y_wall),
            mount_diff,
        );
        let f_mount_right = pb.add_face(
            "housing.mounts[right]",
            SurfaceKind::Cylinder {
                radius: bolt_r,
                axis: Vec3::Z,
            },
            COLOR_HOUSING_PETG,
            Some(flange_y_wall),
            mount_diff,
        );

        let split_candidate = hole_x - cbore_r - 0.8;
        let unified_shell = split_candidate >= outer_r + 0.2;

        if unified_shell {
            let split_x = split_candidate;
            let rib_half_y = 2.5_f32.min(half_y * 0.45);
            let y_nodes = [-half_y, -rib_half_y, 0.0, rib_half_y, half_y];
            let has_ribs = (split_x - outer_r) >= 2.2 && (height - flange_h) >= 8.0;
            let rib_outer_x = if has_ribs {
                (split_x - 0.5).min(outer_r + 7.5)
            } else {
                outer_r
            };
            let rib_top_z = flange_h + (height - flange_h) * 0.72;

            // 1. Left & right flange wings (with rounded corners + M4 through-bore + counterbore)
            emit_flange_wing(
                &mut pb,
                1.0,
                split_x,
                half_w,
                half_y,
                hole_x,
                flange_h,
                cbore_z,
                bolt_r,
                cbore_r,
                &y_nodes,
                f_base_top,
                f_base_bottom,
                f_base_side,
                f_mount_right,
            );
            emit_flange_wing(
                &mut pb,
                -1.0,
                split_x,
                half_w,
                half_y,
                hole_x,
                flange_h,
                cbore_z,
                bolt_r,
                cbore_r,
                &y_nodes,
                f_base_top,
                f_base_bottom,
                f_base_side,
                f_mount_left,
            );

            // 2. Center flange block (x in [-split_x, +split_x], z in [0, flange_h])
            // X-grid matches tower bottom (16 segments across [-outer_r, +outer_r]) plus rib strips
            let n_tower_bot = 16usize;
            let mut x_nodes = Vec::with_capacity(n_tower_bot + 5);
            x_nodes.push(-split_x);
            if has_ribs {
                x_nodes.push(-rib_outer_x);
            }
            for i in 0..=n_tower_bot {
                let t = i as f32 / n_tower_bot as f32;
                x_nodes.push(-outer_r + 2.0 * outer_r * t);
            }
            if has_ribs {
                x_nodes.push(rib_outer_x);
            }
            x_nodes.push(split_x);

            // Bottom face (z = 0, normal -Z) across center block
            for ix in 0..(x_nodes.len() - 1) {
                let x0 = x_nodes[ix];
                let x1 = x_nodes[ix + 1];
                for iy in 0..(y_nodes.len() - 1) {
                    let y0 = y_nodes[iy];
                    let y1 = y_nodes[iy + 1];
                    pb.push_quad_flat(
                        f_base_bottom,
                        Vec3::new(x0, y0, 0.0),
                        Vec3::new(x0, y1, 0.0),
                        Vec3::new(x1, y1, 0.0),
                        Vec3::new(x1, y0, 0.0),
                    );
                }
            }

            // Front (y = -half_y) and back (y = +half_y) flange side walls across center block
            for ix in 0..(x_nodes.len() - 1) {
                let x0 = x_nodes[ix];
                let x1 = x_nodes[ix + 1];
                pb.push_quad_flat(
                    f_base_side,
                    Vec3::new(x0, -half_y, 0.0),
                    Vec3::new(x1, -half_y, 0.0),
                    Vec3::new(x1, -half_y, flange_h),
                    Vec3::new(x0, -half_y, flange_h),
                );
                pb.push_quad_flat(
                    f_base_side,
                    Vec3::new(x0, half_y, 0.0),
                    Vec3::new(x0, half_y, flange_h),
                    Vec3::new(x1, half_y, flange_h),
                    Vec3::new(x1, half_y, 0.0),
                );
            }

            // Top face of center flange outside tower footprint (and omitting gusset footprints)
            let rib_x_idx_left = if has_ribs { Some(1usize) } else { None };
            let rib_x_idx_right = if has_ribs {
                Some(x_nodes.len() - 3)
            } else {
                None
            };
            let tower_x_start = if has_ribs { 2usize } else { 1usize };
            let tower_x_end = tower_x_start + n_tower_bot; // exclusive interval count

            for ix in 0..(x_nodes.len() - 1) {
                if ix >= tower_x_start && ix < tower_x_end {
                    continue; // covered seamlessly by tower
                }
                let x0 = x_nodes[ix];
                let x1 = x_nodes[ix + 1];
                let is_rib_x = Some(ix) == rib_x_idx_left || Some(ix) == rib_x_idx_right;
                for iy in 0..(y_nodes.len() - 1) {
                    let is_rib_y = iy == 1 || iy == 2; // [-rib_half_y, 0] and [0, +rib_half_y]
                    if is_rib_x && is_rib_y {
                        continue; // covered seamlessly by gusset rib
                    }
                    let y0 = y_nodes[iy];
                    let y1 = y_nodes[iy + 1];
                    pb.push_quad_flat(
                        f_base_top,
                        Vec3::new(x0, y0, flange_h),
                        Vec3::new(x1, y0, flange_h),
                        Vec3::new(x1, y1, flange_h),
                        Vec3::new(x0, y1, flange_h),
                    );
                }
            }

            // 3. Arched Bearing Tower + 64-segment Horizontal Bore + 45° Chamfers
            let n_side_below = 4usize;
            let n_side_above = 4usize;
            let mut z_side = Vec::with_capacity(n_side_below + n_side_above + 1);
            for i in 0..=n_side_below {
                let t = i as f32 / n_side_below as f32;
                z_side.push(flange_h + (rib_top_z - flange_h) * t);
            }
            for i in 1..=n_side_above {
                let t = i as f32 / n_side_above as f32;
                z_side.push(rib_top_z + (height - rib_top_z) * t);
            }

            emit_bearing_tower(
                &mut pb,
                outer_r,
                bore_r,
                height,
                flange_h,
                half_y,
                wall,
                &y_nodes,
                &z_side,
                n_side_below,
                has_ribs,
                false, // bottom open into unified flange
                f_seat,
                f_rim_front,
                f_rim_back,
                f_tower,
                f_tower_front,
                f_tower_back,
            );

            // 4. Twin Structural Gusset Ribs (joining tower side walls to flange top cleanly!)
            if has_ribs {
                emit_gusset_rib(
                    &mut pb,
                    1.0,
                    outer_r,
                    rib_outer_x,
                    flange_h,
                    rib_top_z,
                    &z_side[0..=n_side_below],
                    rib_half_y,
                    f_rib_right,
                );
                emit_gusset_rib(
                    &mut pb,
                    -1.0,
                    outer_r,
                    rib_outer_x,
                    flange_h,
                    rib_top_z,
                    &z_side[0..=n_side_below],
                    rib_half_y,
                    f_rib_left,
                );
            }
        } else {
            // Clash-test narrow pitch fallback: build closed flange shell + closed tower shell
            // so even extreme clashing parameter combinations stay 100% manifold and watertight!
            let split_x = (hole_x - cbore_r - 0.4).max(0.5);
            let y_nodes = [-half_y, -half_y * 0.5, 0.0, half_y * 0.5, half_y];
            emit_flange_wing(
                &mut pb,
                1.0,
                split_x,
                half_w,
                half_y,
                hole_x,
                flange_h,
                cbore_z,
                bolt_r,
                cbore_r,
                &y_nodes,
                f_base_top,
                f_base_bottom,
                f_base_side,
                f_mount_right,
            );
            emit_flange_wing(
                &mut pb,
                -1.0,
                split_x,
                half_w,
                half_y,
                hole_x,
                flange_h,
                cbore_z,
                bolt_r,
                cbore_r,
                &y_nodes,
                f_base_top,
                f_base_bottom,
                f_base_side,
                f_mount_left,
            );
            // Center solid flange slab
            for iy in 0..(y_nodes.len() - 1) {
                let y0 = y_nodes[iy];
                let y1 = y_nodes[iy + 1];
                pb.push_quad_flat(
                    f_base_top,
                    Vec3::new(-split_x, y0, flange_h),
                    Vec3::new(split_x, y0, flange_h),
                    Vec3::new(split_x, y1, flange_h),
                    Vec3::new(-split_x, y1, flange_h),
                );
                pb.push_quad_flat(
                    f_base_bottom,
                    Vec3::new(-split_x, y0, 0.0),
                    Vec3::new(-split_x, y1, 0.0),
                    Vec3::new(split_x, y1, 0.0),
                    Vec3::new(split_x, y0, 0.0),
                );
            }
            pb.push_quad_flat(
                f_base_side,
                Vec3::new(-split_x, -half_y, 0.0),
                Vec3::new(split_x, -half_y, 0.0),
                Vec3::new(split_x, -half_y, flange_h),
                Vec3::new(-split_x, -half_y, flange_h),
            );
            pb.push_quad_flat(
                f_base_side,
                Vec3::new(-split_x, half_y, 0.0),
                Vec3::new(-split_x, half_y, flange_h),
                Vec3::new(split_x, half_y, flange_h),
                Vec3::new(split_x, half_y, 0.0),
            );

            // Closed tower shell seated slightly into flange top to prevent z-fighting
            let tower_z0 = flange_h - 0.4;
            let z_side: Vec<f32> = (0..=8)
                .map(|i| tower_z0 + (height - tower_z0) * (i as f32 / 8.0))
                .collect();
            emit_bearing_tower(
                &mut pb,
                outer_r,
                bore_r,
                height,
                tower_z0,
                half_y,
                wall,
                &y_nodes,
                &z_side,
                4,
                false,
                true, // closed bottom cap
                f_seat,
                f_rim_front,
                f_rim_back,
                f_tower,
                f_tower_front,
                f_tower_back,
            );
        }

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 1: Bought SKF 608-2RS Deep-Groove Ball Bearing
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "bearing_608",
            "SKF 608-2RS Bearing",
            "Chrome Steel / NBR",
            PartKind::Bought {
                sku: "skf/608-2rs".into(),
            },
            COLOR_BEARING_OUTER,
            Vec3::new(0.0, -28.0, 0.0),
            DENSITY_STEEL,
        );
        let f_outer = pb.add_face(
            "bearing.outer_race",
            SurfaceKind::Cylinder {
                radius: 11.0,
                axis: Vec3::Y,
            },
            COLOR_BEARING_OUTER,
            None,
            DiffTag::Unchanged,
        );
        let f_inner = pb.add_face(
            "bearing.inner_race",
            SurfaceKind::Cylinder {
                radius: 4.0,
                axis: Vec3::Y,
            },
            COLOR_BEARING_INNER,
            None,
            DiffTag::Unchanged,
        );
        let f_seal_front = pb.add_face(
            "bearing.seal_front",
            SurfaceKind::Plane,
            COLOR_BEARING_SEAL,
            None,
            DiffTag::Unchanged,
        );
        let f_seal_back = pb.add_face(
            "bearing.seal_back",
            SurfaceKind::Plane,
            COLOR_BEARING_SEAL,
            None,
            DiffTag::Unchanged,
        );

        let origin = Vec3::new(0.0, 0.0, height);
        // Outer steel race (r = 9.0..11.0, y = -3.5..+3.5, with 0.3 mm edge chamfers)
        let outer_prof = [
            (-3.5, 9.2),
            (-3.5, 10.7),
            (-3.2, 11.0),
            (3.2, 11.0),
            (3.5, 10.7),
            (3.5, 9.2),
            (3.3, 9.0),
            (-3.3, 9.0),
        ];
        pb.push_revolved_loop(
            origin,
            Vec3::Y,
            &outer_prof,
            &[f_outer; 8],
            &[false, true, true, true, false, true, true, true],
            48,
        );

        // Inner steel race (r = 4.0..6.2, y = -3.5..+3.5, with 0.25 mm chamfers)
        let inner_prof = [
            (-3.5, 4.25),
            (-3.5, 6.0),
            (-3.3, 6.2),
            (3.3, 6.2),
            (3.5, 6.0),
            (3.5, 4.25),
            (3.25, 4.0),
            (-3.25, 4.0),
        ];
        pb.push_revolved_loop(
            origin,
            Vec3::Y,
            &inner_prof,
            &[f_inner; 8],
            &[false, true, true, true, false, true, true, true],
            48,
        );

        // Recessed dark-slate rubber seals (r = 6.24..8.96, y = -3.1..+3.1)
        let seal_prof = [(-3.1, 6.24), (-3.1, 8.96), (3.1, 8.96), (3.1, 6.24)];
        pb.push_revolved_loop(
            origin,
            Vec3::Y,
            &seal_prof,
            &[f_seal_front, f_seal_front, f_seal_back, f_seal_back],
            &[false, true, false, true],
            48,
        );

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Parts 2 & 3: Bought DIN 912 M4x12 Socket Head Cap Screws
    // ------------------------------------------------------------------------
    emit_socket_bolt(&mut scene, "bolt_left", "M4×12 Bolt (Left)", -hole_x, cbore_z);
    emit_socket_bolt(&mut scene, "bolt_right", "M4×12 Bolt (Right)", hole_x, cbore_z);

    scene.finish()
}

#[allow(clippy::too_many_arguments)]
fn emit_flange_wing(
    pb: &mut PartBuilder,
    side: f32, // +1.0 = right wing, -1.0 = left wing
    split_x: f32,
    half_w: f32,
    half_y: f32,
    hole_x: f32,
    flange_h: f32,
    cbore_z: f32,
    bolt_r: f32,
    cbore_r: f32,
    y_nodes: &[f32; 5],
    f_top: u32,
    f_bot: u32,
    f_side: u32,
    f_mount: u32,
) {
    let corner_r = 3.5_f32.min(half_y * 0.42).min((half_w - split_x) * 0.35);
    let mut perim_r: Vec<PerimNode> = Vec::with_capacity(32);

    // Build CCW outer perimeter of right wing (x in [split_x, half_w], y in [-half_y, +half_y]):
    // 1. Bottom edge: (split_x, -half_y) -> (half_w - corner_r, -half_y), 7 segments
    let x_c = half_w - corner_r;
    let y_c = half_y - corner_r;
    for i in 0..7 {
        let t = i as f32 / 7.0;
        perim_r.push((split_x + (x_c - split_x) * t, -half_y, false, None));
    }
    // 2. Bottom-right rounded corner: angle -PI/2 -> 0, 4 segments
    for i in 0..4 {
        let ang = -FRAC_PI_2 + FRAC_PI_2 * (i as f32 / 4.0);
        perim_r.push((
            x_c + corner_r * ang.cos(),
            -y_c + corner_r * ang.sin(),
            false,
            Some((ang.cos(), ang.sin())),
        ));
    }
    // 3. Right outer edge: (half_w, -y_c) -> (half_w, +y_c), 6 segments
    for i in 0..6 {
        let t = i as f32 / 6.0;
        perim_r.push((half_w, -y_c + 2.0 * y_c * t, false, None));
    }
    // 4. Top-right rounded corner: angle 0 -> +PI/2, 4 segments
    for i in 0..4 {
        let ang = FRAC_PI_2 * (i as f32 / 4.0);
        perim_r.push((
            x_c + corner_r * ang.cos(),
            y_c + corner_r * ang.sin(),
            false,
            Some((ang.cos(), ang.sin())),
        ));
    }
    // 5. Top edge: (x_c, +half_y) -> (split_x, +half_y), 7 segments
    for i in 0..7 {
        let t = i as f32 / 7.0;
        perim_r.push((x_c - (x_c - split_x) * t, half_y, false, None));
    }
    // 6. Left seam edge (x = split_x): exact y_nodes reversed (+half_y down to -half_y), 4 segments
    for k in (1..5).rev() {
        perim_r.push((split_x, y_nodes[k], true, None));
    }

    // Mirror to left wing if side < 0, keeping strictly CCW order in XY
    let n = perim_r.len();
    let perim: Vec<PerimNode> = if side > 0.0 {
        perim_r
    } else {
        // Reversing X flips orientation, so reverse sequence to keep CCW!
        // Note: edge i -> (i+1) in mirrored order corresponds to reversed edge!
        let mut pts = Vec::with_capacity(n);
        for i in (0..n).rev() {
            let (px, py, _seam, cn) = perim_r[i];
            let prev_idx = (i + n - 1) % n;
            // Seam flag belongs to the segment starting at this vertex in the new order
            let is_seam = perim_r[prev_idx].2;
            let m_cn = cn.map(|(nx, ny)| (-nx, ny));
            pts.push((-px, py, is_seam, m_cn));
        }
        pts
    };

    let hx = side * hole_x;
    let mut cbore_pts = Vec::with_capacity(n);
    let mut bore_pts = Vec::with_capacity(n);
    let mut rad_dirs = Vec::with_capacity(n);

    for &(px, py, _, _) in &perim {
        let theta = (py).atan2(px - hx);
        let ct = theta.cos();
        let st = theta.sin();
        rad_dirs.push((ct, st));
        cbore_pts.push((hx + cbore_r * ct, cbore_r * st));
        bore_pts.push((hx + bolt_r * ct, bolt_r * st));
    }

    for i in 0..n {
        let j = (i + 1) % n;
        let (ox0, oy0, is_seam, cn0) = perim[i];
        let (ox1, oy1, _, cn1) = perim[j];
        let (cx0, cy0) = cbore_pts[i];
        let (cx1, cy1) = cbore_pts[j];
        let (bx0, by0) = bore_pts[i];
        let (bx1, by1) = bore_pts[j];
        let (rx0, ry0) = rad_dirs[i];
        let (rx1, ry1) = rad_dirs[j];

        // Top annulus (+Z)
        pb.push_quad_flat(
            f_top,
            Vec3::new(cx0, cy0, flange_h),
            Vec3::new(ox0, oy0, flange_h),
            Vec3::new(ox1, oy1, flange_h),
            Vec3::new(cx1, cy1, flange_h),
        );

        // Counterbore vertical wall (inward radial normal)
        let n_in0 = Vec3::new(-rx0, -ry0, 0.0);
        let n_in1 = Vec3::new(-rx1, -ry1, 0.0);
        pb.push_quad_smooth(
            f_mount,
            Vec3::new(cx0, cy0, cbore_z),
            Vec3::new(cx0, cy0, flange_h),
            Vec3::new(cx1, cy1, flange_h),
            Vec3::new(cx1, cy1, cbore_z),
            n_in0,
            n_in0,
            n_in1,
            n_in1,
        );

        // Counterbore shelf (+Z)
        pb.push_quad_flat(
            f_mount,
            Vec3::new(bx0, by0, cbore_z),
            Vec3::new(cx0, cy0, cbore_z),
            Vec3::new(cx1, cy1, cbore_z),
            Vec3::new(bx1, by1, cbore_z),
        );

        // Through-bore vertical wall (inward radial normal)
        pb.push_quad_smooth(
            f_mount,
            Vec3::new(bx0, by0, 0.0),
            Vec3::new(bx0, by0, cbore_z),
            Vec3::new(bx1, by1, cbore_z),
            Vec3::new(bx1, by1, 0.0),
            n_in0,
            n_in0,
            n_in1,
            n_in1,
        );

        // Bottom annulus (-Z)
        pb.push_quad_flat(
            f_bot,
            Vec3::new(ox0, oy0, 0.0),
            Vec3::new(bx0, by0, 0.0),
            Vec3::new(bx1, by1, 0.0),
            Vec3::new(ox1, oy1, 0.0),
        );

        // Outer vertical wall (omit seam edge shared with center flange block!)
        if !is_seam {
            let p0 = Vec3::new(ox0, oy0, 0.0);
            let p1 = Vec3::new(ox1, oy1, 0.0);
            let p2 = Vec3::new(ox1, oy1, flange_h);
            let p3 = Vec3::new(ox0, oy0, flange_h);
            if let (Some((nx0, ny0)), Some((nx1, ny1))) = (cn0, cn1) {
                let vn0 = Vec3::new(nx0, ny0, 0.0);
                let vn1 = Vec3::new(nx1, ny1, 0.0);
                pb.push_quad_smooth(f_side, p0, p1, p2, p3, vn0, vn1, vn1, vn0);
            } else {
                pb.push_quad_flat(f_side, p0, p1, p2, p3);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_bearing_tower(
    pb: &mut PartBuilder,
    outer_r: f32,
    bore_r: f32,
    height: f32,
    z_base: f32,
    half_y: f32,
    wall: f32,
    y_nodes: &[f32; 5],
    z_side: &[f32],
    n_side_below: usize,
    has_ribs: bool,
    cap_bottom: bool,
    f_seat: u32,
    f_rim_front: u32,
    f_rim_back: u32,
    f_tower: u32,
    f_tower_front: u32,
    f_tower_back: u32,
) {
    let n_arch = 32usize;
    let n_side = z_side.len() - 1; // 8
    let n_bot = 16usize;
    let cham = 1.0_f32.min(wall * 0.35).min(half_y * 0.30);
    let cham_r = bore_r + cham;

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum TowerSeg {
        Arch,
        LeftSide(usize),  // z_side index from top down
        Bottom,
        RightSide(usize), // z_side index from bottom up
    }

    let mut outer_xz: Vec<(f32, f32, TowerSeg)> = Vec::with_capacity(n_arch + 2 * n_side + n_bot);

    // 1. Top semicircle arch: phi = 0 -> PI (32 segments)
    for i in 0..n_arch {
        let phi = PI * (i as f32 / n_arch as f32);
        outer_xz.push((
            outer_r * phi.cos(),
            height + outer_r * phi.sin(),
            TowerSeg::Arch,
        ));
    }
    // 2. Left vertical side: x = -outer_r, z from height down to z_base (n_side segments)
    for i in 0..n_side {
        let z_idx = n_side - i;
        outer_xz.push((-outer_r, z_side[z_idx], TowerSeg::LeftSide(z_idx - 1)));
    }
    // 3. Bottom edge: z = z_base, x from -outer_r to +outer_r (16 segments)
    for i in 0..n_bot {
        let t = i as f32 / n_bot as f32;
        outer_xz.push((-outer_r + 2.0 * outer_r * t, z_base, TowerSeg::Bottom));
    }
    // 4. Right vertical side: x = +outer_r, z from z_base up to height (n_side segments)
    for (i, &z) in z_side.iter().enumerate().take(n_side) {
        outer_xz.push((outer_r, z, TowerSeg::RightSide(i)));
    }

    let n = outer_xz.len();
    let mut cham_xz = Vec::with_capacity(n);
    let mut bore_xz = Vec::with_capacity(n);
    let mut rad_xz = Vec::with_capacity(n);

    for &(ox, oz, _) in &outer_xz {
        let phi = (oz - height).atan2(ox);
        let cp = phi.cos();
        let sp = phi.sin();
        rad_xz.push((cp, sp));
        cham_xz.push((cham_r * cp, height + cham_r * sp));
        bore_xz.push((bore_r * cp, height + bore_r * sp));
    }

    let y_front = -half_y;
    let y_back = half_y;
    let y_cf = -half_y + cham;
    let y_cb = half_y - cham;

    for i in 0..n {
        let j = (i + 1) % n;
        let (ox0, oz0, seg) = outer_xz[i];
        let (ox1, oz1, _) = outer_xz[j];
        let (cx0, cz0) = cham_xz[i];
        let (cx1, cz1) = cham_xz[j];
        let (bx0, bz0) = bore_xz[i];
        let (bx1, bz1) = bore_xz[j];
        let (rx0, rz0) = rad_xz[i];
        let (rx1, rz1) = rad_xz[j];

        // Front X-Z face (y = -half_y, normal -Y)
        pb.push_quad_flat(
            f_tower_front,
            Vec3::new(cx0, y_front, cz0),
            Vec3::new(ox0, y_front, oz0),
            Vec3::new(ox1, y_front, oz1),
            Vec3::new(cx1, y_front, cz1),
        );

        // Back X-Z face (y = +half_y, normal +Y)
        pb.push_quad_flat(
            f_tower_back,
            Vec3::new(ox0, y_back, oz0),
            Vec3::new(cx0, y_back, cz0),
            Vec3::new(cx1, y_back, cz1),
            Vec3::new(ox1, y_back, oz1),
        );

        // Front 45° bore chamfer (inward + -Y normal)
        let nf0 = Vec3::new(-rx0, -1.0, -rz0).normalize();
        let nf1 = Vec3::new(-rx1, -1.0, -rz1).normalize();
        pb.push_quad_smooth(
            f_rim_front,
            Vec3::new(cx0, y_front, cz0),
            Vec3::new(cx1, y_front, cz1),
            Vec3::new(bx1, y_cf, bz1),
            Vec3::new(bx0, y_cf, bz0),
            nf0,
            nf1,
            nf1,
            nf0,
        );

        // Inner cylindrical bore seat (inward radial normal)
        let ni0 = Vec3::new(-rx0, 0.0, -rz0);
        let ni1 = Vec3::new(-rx1, 0.0, -rz1);
        pb.push_quad_smooth(
            f_seat,
            Vec3::new(bx0, y_cf, bz0),
            Vec3::new(bx1, y_cf, bz1),
            Vec3::new(bx1, y_cb, bz1),
            Vec3::new(bx0, y_cb, bz0),
            ni0,
            ni1,
            ni1,
            ni0,
        );

        // Back 45° bore chamfer (inward + +Y normal)
        let nb0 = Vec3::new(-rx0, 1.0, -rz0).normalize();
        let nb1 = Vec3::new(-rx1, 1.0, -rz1).normalize();
        pb.push_quad_smooth(
            f_rim_back,
            Vec3::new(bx0, y_cb, bz0),
            Vec3::new(bx1, y_cb, bz1),
            Vec3::new(cx1, y_back, cz1),
            Vec3::new(cx0, y_back, cz0),
            nb0,
            nb1,
            nb1,
            nb0,
        );

        // Outer extruded skin across y_nodes (4 Y-strips matching flange/ribs!)
        match seg {
            TowerSeg::Arch => {
                let no0 = Vec3::new(rx0, 0.0, rz0);
                let no1 = Vec3::new(rx1, 0.0, rz1);
                for iy in 0..(y_nodes.len() - 1) {
                    let y0 = y_nodes[iy];
                    let y1 = y_nodes[iy + 1];
                    pb.push_quad_smooth(
                        f_tower,
                        Vec3::new(ox0, y0, oz0),
                        Vec3::new(ox0, y1, oz0),
                        Vec3::new(ox1, y1, oz1),
                        Vec3::new(ox1, y0, oz1),
                        no0,
                        no0,
                        no1,
                        no1,
                    );
                }
            }
            TowerSeg::LeftSide(z_band) | TowerSeg::RightSide(z_band) => {
                for iy in 0..(y_nodes.len() - 1) {
                    let is_rib_patch = has_ribs && z_band < n_side_below && (iy == 1 || iy == 2);
                    if is_rib_patch {
                        continue; // seamlessly opens into gusset rib
                    }
                    let y0 = y_nodes[iy];
                    let y1 = y_nodes[iy + 1];
                    pb.push_quad_flat(
                        f_tower,
                        Vec3::new(ox0, y0, oz0),
                        Vec3::new(ox0, y1, oz0),
                        Vec3::new(ox1, y1, oz1),
                        Vec3::new(ox1, y0, oz1),
                    );
                }
            }
            TowerSeg::Bottom => {
                if cap_bottom {
                    for iy in 0..(y_nodes.len() - 1) {
                        let y0 = y_nodes[iy];
                        let y1 = y_nodes[iy + 1];
                        pb.push_quad_flat(
                            f_tower,
                            Vec3::new(ox0, y0, oz0),
                            Vec3::new(ox0, y1, oz0),
                            Vec3::new(ox1, y1, oz1),
                            Vec3::new(ox1, y0, oz1),
                        );
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_gusset_rib(
    pb: &mut PartBuilder,
    side: f32, // +1.0 right, -1.0 left
    outer_r: f32,
    rib_outer_x: f32,
    flange_h: f32,
    rib_top_z: f32,
    z_attach: &[f32], // ascending from flange_h to rib_top_z
    rib_half_y: f32,
    face_id: u32,
) {
    let x_in = side * outer_r;
    let x_out = side * rib_outer_x;
    let nose_h = 1.6_f32.min((rib_top_z - flange_h) * 0.25);
    let shoulder = 1.2_f32.min((rib_outer_x - outer_r) * 0.25);
    let x_sh = side * (outer_r + shoulder);
    let y_mid = [-rib_half_y, 0.0, rib_half_y];

    // 2D rib silhouette points (excluding internal tower/flange attachment edges):
    // From (x_in, rib_top_z) -> (x_sh, rib_top_z) -> (x_out, flange_h + nose_h) -> (x_out, flange_h)
    let p_top_in = (x_in, rib_top_z);
    let p_sh = (x_sh, rib_top_z);
    let p_nose = (x_out, flange_h + nose_h);
    let p_foot = (x_out, flange_h);

    // Side faces at y = -rib_half_y (normal -Y) and y = +rib_half_y (normal +Y)
    // Fan from p_nose to all perimeter segments so every z_attach vertex is matched cleanly!
    let mut loop_xz = Vec::with_capacity(z_attach.len() + 3);
    if side > 0.0 {
        // CCW in X-Z: up along x_in (reverse -> down along x_in? Let's trace!)
        // For right rib (x_out > x_in):
        // (x_in, flange_h) -> (x_out, flange_h) -> (x_out, flange_h + nose_h) -> (x_sh, rib_top_z) -> (x_in, rib_top_z) -> down x_in
        loop_xz.push((x_in, flange_h));
        loop_xz.push(p_foot);
        loop_xz.push(p_nose);
        loop_xz.push(p_sh);
        for &z in z_attach.iter().rev() {
            loop_xz.push((x_in, z));
        }
        loop_xz.pop(); // avoid duplicating (x_in, flange_h)
    } else {
        // For left rib (x_out < x_in), CCW in X-Z:
        // (x_out, flange_h) -> (x_in, flange_h) -> up x_in -> (x_in, rib_top_z) -> (x_sh, rib_top_z) -> (x_out, flange_h + nose_h)
        loop_xz.push(p_foot);
        for &z in z_attach {
            loop_xz.push((x_in, z));
        }
        loop_xz.push(p_sh);
        loop_xz.push(p_nose);
    }

    let tris = triangulate_ccw_2d(&loop_xz);
    for [a, b, c] in tris {
        let (ax, az) = loop_xz[a];
        let (bx, bz) = loop_xz[b];
        let (cx, cz) = loop_xz[c];
        // Front face (y = -rib_half_y, normal -Y): CCW in X-Z gives -Y
        pb.push_tri_flat(
            face_id,
            Vec3::new(ax, -rib_half_y, az),
            Vec3::new(bx, -rib_half_y, bz),
            Vec3::new(cx, -rib_half_y, cz),
        );
        // Back face (y = +rib_half_y, normal +Y): reversed order gives +Y
        pb.push_tri_flat(
            face_id,
            Vec3::new(ax, rib_half_y, az),
            Vec3::new(cx, rib_half_y, cz),
            Vec3::new(bx, rib_half_y, bz),
        );
    }

    // Exposed outer perimeter edges of rib extruded across y_mid ([-rib_half_y, 0, +rib_half_y])
    let outer_edges = if side > 0.0 {
        [
            (p_foot, p_nose),
            (p_nose, p_sh),
            (p_sh, p_top_in),
        ]
    } else {
        [
            (p_top_in, p_sh),
            (p_sh, p_nose),
            (p_nose, p_foot),
        ]
    };
    for ((x0, z0), (x1, z1)) in outer_edges {
        for iy in 0..2 {
            let y0 = y_mid[iy];
            let y1 = y_mid[iy + 1];
            pb.push_quad_flat(
                face_id,
                Vec3::new(x0, y0, z0),
                Vec3::new(x0, y1, z0),
                Vec3::new(x1, y1, z1),
                Vec3::new(x1, y0, z1),
            );
        }
    }
}

fn emit_socket_bolt(scene: &mut SceneBuilder, name: &str, label: &str, cx: f32, seat_z: f32) {
    let mut pb = scene.start_part(
        name,
        label,
        "12.9 Oxide Steel",
        PartKind::Bought {
            sku: "din912/m4x12".into(),
        },
        COLOR_BOLT_OXIDE,
        Vec3::new(0.0, 0.0, 22.0),
        DENSITY_STEEL,
    );
    let f_head = pb.add_face(
        format!("{name}.head"),
        SurfaceKind::Cylinder {
            radius: 3.5,
            axis: Vec3::Z,
        },
        COLOR_BOLT_OXIDE,
        None,
        DiffTag::Unchanged,
    );
    let f_shank = pb.add_face(
        format!("{name}.shank"),
        SurfaceKind::Cylinder {
            radius: 2.0,
            axis: Vec3::Z,
        },
        COLOR_BOLT_OXIDE,
        None,
        DiffTag::Unchanged,
    );

    let head_r = 3.5_f32;
    let head_top_r = 3.25_f32;
    let head_h = 4.0_f32;
    let z_head_top = seat_z + head_h;
    let z_cham = z_head_top - 0.28;
    let shank_r = 2.0_f32;
    let z_shank_bot = -3.5_f32;
    let z_shank_tip = z_shank_bot + 0.35;

    let hex_af = 3.0_f32; // M4 DIN 912 uses 3 mm Allen key
    let hex_r = hex_af / 3.0_f32.sqrt(); // circumradius
    let z_hex_bot = z_head_top - 2.0;

    // 24 segments = 4 segments per hex side (exact vertex match between circular head and recessed hex!)
    let n = 24usize;
    let mut circ_head = Vec::with_capacity(n);
    let mut circ_top = Vec::with_capacity(n);
    let mut circ_shank = Vec::with_capacity(n);
    let mut circ_tip = Vec::with_capacity(n);
    let mut hex_ring = Vec::with_capacity(n);
    let mut rad_dirs = Vec::with_capacity(n);

    let hex_corners: Vec<(f32, f32)> = (0..6)
        .map(|k| {
            let a = (k as f32) * (PI / 3.0);
            (cx + hex_r * a.cos(), hex_r * a.sin())
        })
        .collect();

    for i in 0..n {
        let side = i / 4;
        let sub = (i % 4) as f32 / 4.0;
        let a = hex_corners[side];
        let b = hex_corners[(side + 1) % 6];
        let hx = a.0 + (b.0 - a.0) * sub;
        let hy = a.1 + (b.1 - a.1) * sub;
        hex_ring.push((hx, hy));

        let theta = hy.atan2(hx - cx);
        let ct = theta.cos();
        let st = theta.sin();
        rad_dirs.push((ct, st));
        circ_head.push((cx + head_r * ct, head_r * st));
        circ_top.push((cx + head_top_r * ct, head_top_r * st));
        circ_shank.push((cx + shank_r * ct, shank_r * st));
        circ_tip.push((cx + (shank_r - 0.35) * ct, (shank_r - 0.35) * st));
    }

    let hex_center = Vec3::new(cx, 0.0, z_hex_bot);
    let tip_center = Vec3::new(cx, 0.0, z_shank_bot);

    for i in 0..n {
        let j = (i + 1) % n;
        let (rx0, ry0) = rad_dirs[i];
        let (rx1, ry1) = rad_dirs[j];
        let n0 = Vec3::new(rx0, ry0, 0.0);
        let n1 = Vec3::new(rx1, ry1, 0.0);

        // 1. Hex socket floor (+Z)
        pb.push_tri_flat(
            f_head,
            hex_center,
            Vec3::new(hex_ring[i].0, hex_ring[i].1, z_hex_bot),
            Vec3::new(hex_ring[j].0, hex_ring[j].1, z_hex_bot),
        );
        // 2. Hex socket inner vertical walls
        pb.push_quad_flat(
            f_head,
            Vec3::new(hex_ring[i].0, hex_ring[i].1, z_hex_bot),
            Vec3::new(hex_ring[i].0, hex_ring[i].1, z_head_top),
            Vec3::new(hex_ring[j].0, hex_ring[j].1, z_head_top),
            Vec3::new(hex_ring[j].0, hex_ring[j].1, z_hex_bot),
        );
        // 3. Top flat annulus from hex to head_top_r (+Z)
        pb.push_quad_flat(
            f_head,
            Vec3::new(hex_ring[i].0, hex_ring[i].1, z_head_top),
            Vec3::new(circ_top[i].0, circ_top[i].1, z_head_top),
            Vec3::new(circ_top[j].0, circ_top[j].1, z_head_top),
            Vec3::new(hex_ring[j].0, hex_ring[j].1, z_head_top),
        );
        // 4. Top rim chamfer
        let nc0 = Vec3::new(rx0, ry0, 1.0).normalize();
        let nc1 = Vec3::new(rx1, ry1, 1.0).normalize();
        pb.push_quad_smooth(
            f_head,
            Vec3::new(circ_top[i].0, circ_top[i].1, z_head_top),
            Vec3::new(circ_head[i].0, circ_head[i].1, z_cham),
            Vec3::new(circ_head[j].0, circ_head[j].1, z_cham),
            Vec3::new(circ_top[j].0, circ_top[j].1, z_head_top),
            nc0,
            nc0,
            nc1,
            nc1,
        );
        // 5. Head outer cylinder
        pb.push_quad_smooth(
            f_head,
            Vec3::new(circ_head[i].0, circ_head[i].1, seat_z),
            Vec3::new(circ_head[j].0, circ_head[j].1, seat_z),
            Vec3::new(circ_head[j].0, circ_head[j].1, z_cham),
            Vec3::new(circ_head[i].0, circ_head[i].1, z_cham),
            n0,
            n1,
            n1,
            n0,
        );
        // 6. Head underside shoulder (-Z)
        pb.push_quad_flat(
            f_head,
            Vec3::new(circ_head[i].0, circ_head[i].1, seat_z),
            Vec3::new(circ_shank[i].0, circ_shank[i].1, seat_z),
            Vec3::new(circ_shank[j].0, circ_shank[j].1, seat_z),
            Vec3::new(circ_head[j].0, circ_head[j].1, seat_z),
        );
        // 7. Shank cylinder
        pb.push_quad_smooth(
            f_shank,
            Vec3::new(circ_shank[i].0, circ_shank[i].1, z_shank_tip),
            Vec3::new(circ_shank[j].0, circ_shank[j].1, z_shank_tip),
            Vec3::new(circ_shank[j].0, circ_shank[j].1, seat_z),
            Vec3::new(circ_shank[i].0, circ_shank[i].1, seat_z),
            n0,
            n1,
            n1,
            n0,
        );
        // 8. Shank bottom chamfer
        let nb0 = Vec3::new(rx0, ry0, -1.0).normalize();
        let nb1 = Vec3::new(rx1, ry1, -1.0).normalize();
        pb.push_quad_smooth(
            f_shank,
            Vec3::new(circ_tip[i].0, circ_tip[i].1, z_shank_bot),
            Vec3::new(circ_tip[j].0, circ_tip[j].1, z_shank_bot),
            Vec3::new(circ_shank[j].0, circ_shank[j].1, z_shank_tip),
            Vec3::new(circ_shank[i].0, circ_shank[i].1, z_shank_tip),
            nb0,
            nb1,
            nb1,
            nb0,
        );
        // 9. Shank bottom cap (-Z)
        pb.push_tri_flat(
            f_shank,
            tip_center,
            Vec3::new(circ_tip[j].0, circ_tip[j].1, z_shank_bot),
            Vec3::new(circ_tip[i].0, circ_tip[i].1, z_shank_bot),
        );
    }

    pb.finish(scene);
}

// ============================================================================
// SHOWCASE MODEL 2: Hinged PETG Desk Cable Clip
// ============================================================================

pub fn build_cable_clip(
    params: &BTreeMap<String, f32>,
    latch_angle_deg: f32,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    let desk = param(params, "desk", 26.0).clamp(14.0, 46.0);
    let cable = param(params, "cable", 6.5).clamp(3.0, 12.0);
    let wall = param(params, "wall", 4.0).clamp(1.2, 8.0);
    let width = param(params, "width", 18.0).clamp(10.0, 36.0);

    let half_y = width * 0.5;
    let jaw_len = 24.0_f32;
    let spine_t = wall + 1.5;
    let deck_h = (wall + 3.5).max(7.2);
    let z_jaw_bot = wall;
    let z_jaw_top = wall + desk;
    let z_top = z_jaw_top + deck_h;

    let saddle_r = (cable + 0.8) * 0.5;
    let u_cradle = spine_t + saddle_r + 2.4;
    let z_cradle_c = z_top - 0.6;
    let u_front_face = u_cradle + saddle_r + 3.0;

    let ear_r = 4.0_f32;
    let hinge_r = 1.65_f32; // Ø3.3 mm for M3 steel pin
    let u_hinge = u_front_face + ear_r;
    let z_hinge = z_top - ear_r - 0.4;
    let z_front_bot = (z_cradle_c - saddle_r - wall.max(3.2))
        .min(z_jaw_top)
        .min(z_hinge - ear_r - 1.0);
    let ear_half_y = (width * 0.23).clamp(2.2, 4.2);

    // Brass insert bore on top deck (drawn Ø4.14 -> printed Ø4.00 after PETG shrink)
    let u_ins = -10.5_f32;
    let ins_r = 2.07_f32;
    let ins_cham = 0.4_f32;
    let ins_depth = 5.7_f32.min(deck_h - 1.2);
    let ins_box_half = 4.4_f32;
    let u_ins_l = u_ins - ins_box_half;
    let u_ins_r = u_ins + ins_box_half;

    // Shift X so the entire clip is cleanly centered on the build plate
    let x_shift = 0.5 * (-jaw_len + u_hinge + ear_r);

    let desk_diff = diff_for(params, baseline, "desk", 26.0);
    let cable_diff = diff_for(params, baseline, "cable", 6.5);
    let wall_diff = diff_for(params, baseline, "wall", 4.0);
    let width_diff = diff_for(params, baseline, "width", 18.0);

    let mut scene = SceneBuilder::new("PETG Desk Cable Clip");

    // ------------------------------------------------------------------------
    // Part 0: Printed PETG C-Clamp Body
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "clamp",
            "Desk C-Clamp",
            "PETG",
            PartKind::Printed,
            COLOR_CLAMP_PETG,
            Vec3::ZERO,
            DENSITY_PETG,
        );

        let f_neck = pb.add_face(
            "clamp.neck",
            SurfaceKind::Plane,
            COLOR_CLAMP_PETG,
            Some(spine_t),
            combine_diff(wall_diff, desk_diff),
        );
        let f_top = pb.add_face(
            "clamp.top",
            SurfaceKind::Plane,
            COLOR_CLAMP_PETG,
            Some(deck_h),
            combine_diff(wall_diff, desk_diff),
        );
        let f_bottom = pb.add_face(
            "clamp.bottom",
            SurfaceKind::Plane,
            COLOR_CLAMP_PETG,
            Some(wall),
            wall_diff,
        );
        let f_jaw_inner = pb.add_face(
            "clamp.jaw_inner",
            SurfaceKind::Plane,
            COLOR_CLAMP_PETG,
            Some(wall),
            desk_diff,
        );
        let f_insert_bore = pb.add_face(
            "clamp.insert_bore",
            SurfaceKind::Cylinder {
                radius: ins_r,
                axis: Vec3::Z,
            },
            COLOR_CLAMP_PETG,
            Some((half_y - ins_r).max(0.5)),
            DiffTag::Unchanged,
        );
        let f_cradle = pb.add_face(
            "clamp.cradle",
            SurfaceKind::Cylinder {
                radius: saddle_r,
                axis: Vec3::Y,
            },
            COLOR_CLAMP_PETG,
            Some(wall),
            cable_diff,
        );
        let f_hinge_bore = pb.add_face(
            "clamp.hinge_bore",
            SurfaceKind::Cylinder {
                radius: hinge_r,
                axis: Vec3::Y,
            },
            COLOR_CLAMP_PETG,
            Some(ear_r - hinge_r),
            DiffTag::Unchanged,
        );
        let f_side = pb.add_face(
            "clamp.side",
            SurfaceKind::Plane,
            COLOR_CLAMP_PETG,
            Some(width),
            width_diff,
        );

        // Shared Y-grid (6 segments matching both insert-bore O-grid & central hinge ear!)
        let y_grid = [
            -half_y,
            -0.5 * (half_y + ear_half_y),
            -ear_half_y,
            0.0,
            ear_half_y,
            0.5 * (half_y + ear_half_y),
            half_y,
        ];

        // Build CCW 2D profile of clamp body in X-Z (excluding front protruding hinge ear)
        #[derive(Clone, Copy)]
        enum ClampEdge {
            Bottom,
            Neck,
            Front,
            HingeAttach,        // front face segment where hinge ear attaches
            Cradle(f32, f32),   // inward normal (nx, nz) at start & next vertex
            Top,
            InsertCutout,
            JawInner,
        }

        let mut prof: Vec<(f32, f32, ClampEdge)> = Vec::new();
        let fillet_r = 2.0_f32.min(desk * 0.25);

        // 1. Bottom edge on z = 0 from left tip to rear spine corner
        prof.push((-jaw_len + 1.2, 0.0, ClampEdge::Bottom));
        prof.push((spine_t - 1.5, 0.0, ClampEdge::Bottom));
        // Rear bottom corner chamfer
        prof.push((spine_t, 1.5, ClampEdge::Neck));
        // Rear outer spine up to front cradle block underside
        prof.push((spine_t, z_front_bot - 2.0, ClampEdge::Neck));
        // Transition out to front cradle block underside
        prof.push((spine_t + 2.0, z_front_bot, ClampEdge::Neck));
        prof.push((u_front_face, z_front_bot, ClampEdge::Front));

        // Front vertical face up to z_top, with 4 exact segments spanning [z_hinge - ear_r, z_hinge + ear_r]
        let z_ear_bot = z_hinge - ear_r;
        let z_ear_top = z_hinge + ear_r;
        let n_ear_attach = 4usize;
        let mut z_ear_nodes = Vec::with_capacity(n_ear_attach + 1);
        for k in 0..=n_ear_attach {
            z_ear_nodes.push(z_ear_bot + (z_ear_top - z_ear_bot) * (k as f32 / n_ear_attach as f32));
        }
        for &z in z_ear_nodes.iter().take(n_ear_attach) {
            prof.push((u_front_face, z, ClampEdge::HingeAttach));
        }
        prof.push((u_front_face, z_ear_top, ClampEdge::Front));
        prof.push((u_front_face, z_top, ClampEdge::Top));

        // Top deck right of cable cradle -> semicircular cable cradle (16 segments, right to left)
        let n_cradle = 16usize;
        for k in 0..=n_cradle {
            let ang = -PI * (k as f32 / n_cradle as f32); // 0 -> -PI (bottom semicircle)
            let ux = u_cradle + saddle_r * ang.cos();
            let uz = (z_cradle_c + saddle_r * ang.sin()).min(z_top);
            if k < n_cradle {
                // Inward radial normal points toward cradle center: (-cos, -sin)
                let ang_next = -PI * ((k + 1) as f32 / n_cradle as f32);
                prof.push((ux, uz, ClampEdge::Cradle(ang, ang_next)));
            } else {
                prof.push((ux, uz, ClampEdge::Top));
            }
        }

        // Top deck across insert cutout [u_ins_r -> u_ins_l] with 6 exact subdivisions!
        let n_ins_seg = 6usize;
        for k in 0..n_ins_seg {
            let t = k as f32 / n_ins_seg as f32;
            let ux = u_ins_r - (u_ins_r - u_ins_l) * t;
            prof.push((ux, z_top, ClampEdge::InsertCutout));
        }
        prof.push((u_ins_l, z_top, ClampEdge::Top));
        prof.push((-jaw_len + 1.5, z_top, ClampEdge::Top));

        // Upper jaw tip chamfer & underside (inner jaw top at z_jaw_top)
        prof.push((-jaw_len, z_top - 1.5, ClampEdge::Top));
        prof.push((-jaw_len, z_jaw_top + 1.0, ClampEdge::JawInner));
        prof.push((-jaw_len + 1.0, z_jaw_top, ClampEdge::JawInner));

        // Inner upper C-jaw fillet into rear spine (4 segments)
        for k in 0..=4 {
            let ang = FRAC_PI_2 - FRAC_PI_2 * (k as f32 / 4.0);
            prof.push((
                -fillet_r + fillet_r * ang.cos(),
                z_jaw_top - fillet_r + fillet_r * ang.sin(),
                ClampEdge::JawInner,
            ));
        }

        // Inner lower C-jaw fillet into lower jaw top (4 segments)
        for k in 0..=4 {
            let ang = -FRAC_PI_2 * (k as f32 / 4.0);
            prof.push((
                -fillet_r + fillet_r * ang.cos(),
                z_jaw_bot + fillet_r + fillet_r * ang.sin(),
                ClampEdge::JawInner,
            ));
        }

        // Lower jaw top with subtle grip ridge toward tip
        prof.push((-jaw_len + 1.2, z_jaw_bot, ClampEdge::JawInner));
        prof.push((-jaw_len, z_jaw_bot - 1.0, ClampEdge::Bottom));
        prof.push((-jaw_len, 1.2, ClampEdge::Bottom));

        // Shift all u -> x = u - x_shift
        let pts_2d: Vec<(f32, f32)> = prof.iter().map(|&(u, z, _)| (u - x_shift, z)).collect();
        let tris = triangulate_ccw_2d(&pts_2d);
        for [a, b, c] in tris {
            let (ax, az) = pts_2d[a];
            let (bx, bz) = pts_2d[b];
            let (cx, cz) = pts_2d[c];
            // Front face (-Y)
            pb.push_tri_flat(
                f_side,
                Vec3::new(ax, -half_y, az),
                Vec3::new(bx, -half_y, bz),
                Vec3::new(cx, -half_y, cz),
            );
            // Back face (+Y)
            pb.push_tri_flat(
                f_side,
                Vec3::new(ax, half_y, az),
                Vec3::new(cx, half_y, cz),
                Vec3::new(bx, half_y, bz),
            );
        }

        // Extrude perimeter across y_grid (omitting insert cutout & hinge ear attach window!)
        let np = prof.len();
        for i in 0..np {
            let j = (i + 1) % np;
            let (x0, z0) = pts_2d[i];
            let (x1, z1) = pts_2d[j];
            let edge = prof[i].2;
            match edge {
                ClampEdge::InsertCutout => continue, // replaced seamlessly by vertical insert O-grid
                ClampEdge::HingeAttach => {
                    // Emit outer Y strips (iy = 0,1 and 4,5), leave iy = 2,3 ([-ear_half_y, +ear_half_y]) open for hinge ear!
                    for iy in 0..(y_grid.len() - 1) {
                        if iy == 2 || iy == 3 {
                            continue;
                        }
                        let y0 = y_grid[iy];
                        let y1 = y_grid[iy + 1];
                        pb.push_quad_flat(
                            f_neck,
                            Vec3::new(x0, y0, z0),
                            Vec3::new(x0, y1, z0),
                            Vec3::new(x1, y1, z1),
                            Vec3::new(x1, y0, z1),
                        );
                    }
                }
                ClampEdge::Cradle(a0, a1) => {
                    let n0 = Vec3::new(-a0.cos(), 0.0, -a0.sin());
                    let n1 = Vec3::new(-a1.cos(), 0.0, -a1.sin());
                    for iy in 0..(y_grid.len() - 1) {
                        let y0 = y_grid[iy];
                        let y1 = y_grid[iy + 1];
                        pb.push_quad_smooth(
                            f_cradle,
                            Vec3::new(x0, y0, z0),
                            Vec3::new(x0, y1, z0),
                            Vec3::new(x1, y1, z1),
                            Vec3::new(x1, y0, z1),
                            n0,
                            n0,
                            n1,
                            n1,
                        );
                    }
                }
                other => {
                    let fid = match other {
                        ClampEdge::Bottom => f_bottom,
                        ClampEdge::Neck | ClampEdge::Front => f_neck,
                        ClampEdge::Top => f_top,
                        ClampEdge::JawInner => f_jaw_inner,
                        _ => f_neck,
                    };
                    for iy in 0..(y_grid.len() - 1) {
                        let y0 = y_grid[iy];
                        let y1 = y_grid[iy + 1];
                        pb.push_quad_flat(
                            fid,
                            Vec3::new(x0, y0, z0),
                            Vec3::new(x0, y1, z0),
                            Vec3::new(x1, y1, z1),
                            Vec3::new(x1, y0, z1),
                        );
                    }
                }
            }
        }

        // Seamless vertical blind bore for M3 heat-set insert on top deck [u_ins_l..u_ins_r] x [-half_y..+half_y]
        emit_blind_insert_bore(
            &mut pb,
            u_ins - x_shift,
            u_ins_l - x_shift,
            u_ins_r - x_shift,
            &y_grid,
            z_top,
            ins_r,
            ins_cham,
            ins_depth,
            f_top,
            f_insert_bore,
        );

        // Seamless front central clevis hinge ear (y in [-ear_half_y, +ear_half_y])
        emit_hinge_knuckle(
            &mut pb,
            u_front_face - x_shift,
            u_hinge - x_shift,
            z_hinge,
            ear_r,
            hinge_r,
            &z_ear_nodes,
            &[-ear_half_y, 0.0, ear_half_y],
            true, // attaches along x = u_front_face - x_shift
            f_neck,
            f_hinge_bore,
        );

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 1: Printed PETG Hinged Retention Latch (rotates by latch_angle_deg)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "latch",
            "Cable Retention Latch",
            "PETG",
            PartKind::Printed,
            COLOR_LATCH_TEAL,
            Vec3::new(18.0, 0.0, 14.0),
            DENSITY_PETG,
        );

        let f_pivot = pb.add_face(
            "latch.pivot_bore",
            SurfaceKind::Cylinder {
                radius: hinge_r,
                axis: Vec3::Y,
            },
            COLOR_LATCH_TEAL,
            Some(ear_r - hinge_r),
            DiffTag::Unchanged,
        );
        let f_lip = pb.add_face(
            "latch.lip",
            SurfaceKind::Plane,
            COLOR_LATCH_TEAL,
            Some((wall * 0.75).max(2.4)),
            cable_diff,
        );
        let f_body = pb.add_face(
            "latch.body",
            SurfaceKind::Plane,
            COLOR_LATCH_TEAL,
            Some((wall * 0.85).clamp(2.8, 5.5)),
            combine_diff(cable_diff, width_diff),
        );

        let pivot_world = Vec3::new(u_hinge - x_shift, 0.0, z_hinge);
        let rad = latch_angle_deg.to_radians();
        let (sa, ca) = rad.sin_cos();
        // Rotate around +Y at pivot_world so positive angle swings the -X latch arm UPWARD!
        let xform_pt = |local: Vec3| -> Vec3 {
            Vec3::new(
                pivot_world.x + local.x * ca + local.z * sa,
                pivot_world.y + local.y,
                pivot_world.z - local.x * sa + local.z * ca,
            )
        };
        let xform_n = |n: Vec3| -> Vec3 {
            Vec3::new(n.x * ca + n.z * sa, n.y, -n.x * sa + n.z * ca).normalize()
        };

        let latch_half_y = (half_y - 0.15).max(ear_half_y + 1.6);
        let clevis_in_y = ear_half_y + 0.30;
        let arm_thick = (wall * 0.85).clamp(3.0, 5.2);
        // Local coordinates relative to hinge center (0, 0):
        // Clamp top deck sits at dz = z_top - z_hinge = ear_r + 0.4
        let dz_clear_top = (z_top - z_hinge) + 0.35;
        let du_attach = -ear_r - 0.5;
        let du_cradle = u_cradle - u_hinge; // negative
        let du_lip = du_cradle - saddle_r - 3.0;
        let z_arch_top = dz_clear_top + arm_thick;

        let z_cheek_nodes: Vec<f32> = (0..=4)
            .map(|k| -ear_r + 2.0 * ear_r * (k as f32 / 4.0))
            .collect();

        // Build left & right clevis cheeks around (0, 0) + central latch arm bridge cleanly!
        let latch_y = [-latch_half_y, -clevis_in_y, clevis_in_y, latch_half_y];

        // 1. Bridge profile in local (du, dz) for du <= du_attach (full width y in [-latch_half_y, +latch_half_y])
        let mut arm_prof: Vec<(f32, f32, bool)> = Vec::new();
        // Start at (du_attach, -ear_r) going CCW in (du, dz):
        // Up along du_attach (4 cheek attach segments up to +ear_r, then up to z_arch_top)
        for &z in z_cheek_nodes.iter().take(4) {
            arm_prof.push((du_attach, z, true)); // cheek attach zone
        }
        arm_prof.push((du_attach, ear_r, false));
        arm_prof.push((du_attach, z_arch_top, false));
        // Top of latch arm over cable cradle to lip tip
        arm_prof.push((du_lip - 2.0, z_arch_top, false));
        arm_prof.push((du_lip - 3.6, z_arch_top - 1.2, false));
        // Downward snap retention lip (`latch.lip`)
        arm_prof.push((du_lip - 3.6, dz_clear_top - 2.2, false));
        arm_prof.push((du_lip - 1.6, dz_clear_top - 2.2, false));
        arm_prof.push((du_lip - 0.6, dz_clear_top - 0.3, false));
        // Underside of latch arm clearing cable cradle
        arm_prof.push((du_cradle - saddle_r * 0.7, dz_clear_top, false));
        arm_prof.push((du_cradle, dz_clear_top + 0.8, false));
        arm_prof.push((du_cradle + saddle_r * 0.7, dz_clear_top, false));
        arm_prof.push((du_attach - 1.6, dz_clear_top, false));
        // Step down cleanly to bottom of cheek attach plane
        arm_prof.push((du_attach - 1.6, -ear_r + 1.0, false));
        arm_prof.push((du_attach - 0.8, -ear_r, false));

        let arm_2d: Vec<(f32, f32)> = arm_prof.iter().map(|&(u, z, _)| (u, z)).collect();
        let arm_tris = triangulate_ccw_2d(&arm_2d);
        for [a, b, c] in arm_tris {
            let (ax, az) = arm_2d[a];
            let (bx, bz) = arm_2d[b];
            let (cx, cz) = arm_2d[c];
            pb.push_tri_flat(
                f_body,
                xform_pt(Vec3::new(ax, -latch_half_y, az)),
                xform_pt(Vec3::new(bx, -latch_half_y, bz)),
                xform_pt(Vec3::new(cx, -latch_half_y, cz)),
            );
            pb.push_tri_flat(
                f_body,
                xform_pt(Vec3::new(ax, latch_half_y, az)),
                xform_pt(Vec3::new(cx, latch_half_y, cz)),
                xform_pt(Vec3::new(bx, latch_half_y, bz)),
            );
        }

        let na = arm_prof.len();
        for i in 0..na {
            let j = (i + 1) % na;
            let (x0, z0, is_cheek) = arm_prof[i];
            let (x1, z1, _) = arm_prof[j];
            let fid = if x0 <= du_lip - 0.5 && x1 <= du_lip - 0.5 {
                f_lip
            } else {
                f_body
            };
            for iy in 0..3 {
                // On cheek attach plane, omit outer strips (iy == 0 and iy == 2) where cheeks join seamlessly!
                if is_cheek && (iy == 0 || iy == 2) {
                    continue;
                }
                let y0 = latch_y[iy];
                let y1 = latch_y[iy + 1];
                pb.push_quad_flat(
                    fid,
                    xform_pt(Vec3::new(x0, y0, z0)),
                    xform_pt(Vec3::new(x0, y1, z0)),
                    xform_pt(Vec3::new(x1, y1, z1)),
                    xform_pt(Vec3::new(x1, y0, z1)),
                );
            }
        }

        // 2. Twin Clevis Cheeks around local (0, 0), attached seamlessly at du = du_attach!
        for cheek_y in [[-latch_half_y, -clevis_in_y], [clevis_in_y, latch_half_y]] {
            emit_hinge_knuckle_xformed(
                &mut pb,
                du_attach,
                0.0,
                0.0,
                ear_r,
                hinge_r,
                &z_cheek_nodes,
                &cheek_y,
                true,
                &xform_pt,
                &xform_n,
                f_body,
                f_pivot,
            );
        }

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 2: Bought Ruthex M3x5.7 Knurled Brass Heat-Set Insert
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "insert_m3",
            "Ruthex M3×5.7 Brass Insert",
            "CW614N Brass",
            PartKind::Bought {
                sku: "ruthex/rx-m3x5.7".into(),
            },
            COLOR_BRASS_INSERT,
            Vec3::new(0.0, 0.0, 18.0),
            DENSITY_BRASS,
        );
        let f_outer = pb.add_face(
            "insert_m3.outer",
            SurfaceKind::Cylinder {
                radius: 2.3,
                axis: Vec3::Z,
            },
            COLOR_BRASS_INSERT,
            None,
            DiffTag::Unchanged,
        );
        let f_bore = pb.add_face(
            "insert_m3.bore",
            SurfaceKind::Cylinder {
                radius: 1.3,
                axis: Vec3::Z,
            },
            COLOR_BRASS_INSERT,
            None,
            DiffTag::Unchanged,
        );

        let origin = Vec3::new(u_ins - x_shift, 0.0, z_top - 5.7);
        // Stepped dual-band knurled profile (ID 2.6 mm, OD 4.6 mm, height 5.7 mm)
        let prof = [
            (0.0, 1.30),
            (0.0, 1.95),
            (1.1, 1.95),
            (1.3, 2.30),
            (2.8, 2.30),
            (3.0, 2.02),
            (3.6, 2.02),
            (3.8, 2.30),
            (5.45, 2.30),
            (5.7, 2.10),
            (5.7, 1.30),
        ];
        let faces = [
            f_outer, f_outer, f_outer, f_outer, f_outer, f_outer, f_outer, f_outer, f_outer,
            f_outer, f_bore,
        ];
        let smooth = [
            false, true, true, true, true, true, true, true, true, false, true,
        ];
        pb.push_revolved_loop(origin, Vec3::Z, &prof, &faces, &smooth, 32);
        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 3: Bought M3x20 Steel Hinge Pin
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "pin_m3",
            "M3×20 Steel Hinge Pin",
            "Stainless Steel",
            PartKind::Bought {
                sku: "din912/m3x20".into(),
            },
            COLOR_STEEL_PIN,
            Vec3::new(0.0, -22.0, 0.0),
            DENSITY_STEEL,
        );
        let f_shaft = pb.add_face(
            "pin_m3.shaft",
            SurfaceKind::Cylinder {
                radius: 1.5,
                axis: Vec3::Y,
            },
            COLOR_STEEL_PIN,
            None,
            DiffTag::Unchanged,
        );
        let pin_half = (half_y + 1.0).max(10.0);
        let origin = Vec3::new(u_hinge - x_shift, 0.0, z_hinge);
        let prof = [
            (-pin_half, 0.0),
            (-pin_half, 1.15),
            (-pin_half + 0.35, 1.50),
            (pin_half - 0.35, 1.50),
            (pin_half, 1.15),
            (pin_half, 0.0),
        ];
        pb.push_revolved_loop(
            origin,
            Vec3::Y,
            &prof,
            &[f_shaft; 6],
            &[false, true, true, true, false, false],
            28,
        );
        pb.finish(&mut scene);
    }

    scene.finish()
}

#[allow(clippy::too_many_arguments)]
fn emit_blind_insert_bore(
    pb: &mut PartBuilder,
    cx: f32,
    x_l: f32,
    x_r: f32,
    y_grid: &[f32],
    z_top: f32,
    bore_r: f32,
    cham: f32,
    depth: f32,
    f_top: u32,
    f_bore: u32,
) {
    let n_side = y_grid.len() - 1; // 6 segments per side -> 24 total
    let y_min = y_grid[0];
    let y_max = y_grid[n_side];

    // CCW outer rectangle on z = z_top matching exact clamp profile edges!
    let mut outer = Vec::with_capacity(n_side * 4);
    // 1. Front edge (y = y_min): x_l -> x_r
    for k in 0..n_side {
        let t = k as f32 / n_side as f32;
        outer.push((x_l + (x_r - x_l) * t, y_min));
    }
    // 2. Right edge (x = x_r): y_min -> y_max (exact y_grid!)
    for &y in &y_grid[0..n_side] {
        outer.push((x_r, y));
    }
    // 3. Back edge (y = y_max): x_r -> x_l
    for k in 0..n_side {
        let t = k as f32 / n_side as f32;
        outer.push((x_r - (x_r - x_l) * t, y_max));
    }
    // 4. Left edge (x = x_l): y_max -> y_min (exact y_grid reversed!)
    for &y in y_grid[1..=n_side].iter().rev() {
        outer.push((x_l, y));
    }

    let n = outer.len();
    let cham_r = bore_r + cham;
    let z_cham = z_top - cham;
    let z_bot = z_top - depth;

    let mut c_ring = Vec::with_capacity(n);
    let mut b_ring = Vec::with_capacity(n);
    let mut rad = Vec::with_capacity(n);
    for &(ox, oy) in &outer {
        let th = oy.atan2(ox - cx);
        let ct = th.cos();
        let st = th.sin();
        rad.push((ct, st));
        c_ring.push((cx + cham_r * ct, cham_r * st));
        b_ring.push((cx + bore_r * ct, bore_r * st));
    }

    let floor_c = Vec3::new(cx, 0.0, z_bot);
    for i in 0..n {
        let j = (i + 1) % n;
        let (rx0, ry0) = rad[i];
        let (rx1, ry1) = rad[j];

        // Top deck annulus (+Z)
        pb.push_quad_flat(
            f_top,
            Vec3::new(c_ring[i].0, c_ring[i].1, z_top),
            Vec3::new(outer[i].0, outer[i].1, z_top),
            Vec3::new(outer[j].0, outer[j].1, z_top),
            Vec3::new(c_ring[j].0, c_ring[j].1, z_top),
        );

        // Lead-in 45° chamfer into insert bore (inward + +Z normal)
        let nc0 = Vec3::new(-rx0, -ry0, 1.0).normalize();
        let nc1 = Vec3::new(-rx1, -ry1, 1.0).normalize();
        pb.push_quad_smooth(
            f_bore,
            Vec3::new(b_ring[i].0, b_ring[i].1, z_cham),
            Vec3::new(c_ring[i].0, c_ring[i].1, z_top),
            Vec3::new(c_ring[j].0, c_ring[j].1, z_top),
            Vec3::new(b_ring[j].0, b_ring[j].1, z_cham),
            nc0,
            nc0,
            nc1,
            nc1,
        );

        // Inner cylindrical bore wall (inward radial normal)
        let ni0 = Vec3::new(-rx0, -ry0, 0.0);
        let ni1 = Vec3::new(-rx1, -ry1, 0.0);
        pb.push_quad_smooth(
            f_bore,
            Vec3::new(b_ring[i].0, b_ring[i].1, z_bot),
            Vec3::new(b_ring[i].0, b_ring[i].1, z_cham),
            Vec3::new(b_ring[j].0, b_ring[j].1, z_cham),
            Vec3::new(b_ring[j].0, b_ring[j].1, z_bot),
            ni0,
            ni0,
            ni1,
            ni1,
        );

        // Blind bore floor (+Z)
        pb.push_tri_flat(
            f_bore,
            floor_c,
            Vec3::new(b_ring[i].0, b_ring[i].1, z_bot),
            Vec3::new(b_ring[j].0, b_ring[j].1, z_bot),
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_hinge_knuckle(
    pb: &mut PartBuilder,
    x_attach: f32,
    cx: f32,
    cz: f32,
    ear_r: f32,
    bore_r: f32,
    z_attach: &[f32],
    y_nodes: &[f32],
    open_left_attach: bool,
    f_body: u32,
    f_bore: u32,
) {
    emit_hinge_knuckle_xformed(
        pb,
        x_attach,
        cx,
        cz,
        ear_r,
        bore_r,
        z_attach,
        y_nodes,
        open_left_attach,
        &|p| p,
        &|n| n,
        f_body,
        f_bore,
    );
}

#[allow(clippy::too_many_arguments)]
fn emit_hinge_knuckle_xformed(
    pb: &mut PartBuilder,
    x_attach: f32,
    cx: f32,
    cz: f32,
    ear_r: f32,
    bore_r: f32,
    z_attach: &[f32], // ascending from cz - ear_r to cz + ear_r
    y_nodes: &[f32],
    open_left_attach: bool,
    xform_pt: &dyn Fn(Vec3) -> Vec3,
    xform_n: &dyn Fn(Vec3) -> Vec3,
    f_body: u32,
    f_bore: u32,
) {
    // CCW outer X-Z loop around (cx, cz):
    // 1. Semicircular front nose from -PI/2 -> +PI/2 (12 segments)
    // 2. Top horizontal tangent from (cx, cz + ear_r) to (x_attach, cz + ear_r) (2 segments)
    // 3. Left attachment edge down z_attach (4 segments, omitted if open_left_attach)
    // 4. Bottom horizontal tangent from (x_attach, cz - ear_r) to (cx, cz - ear_r) (2 segments)
    let n_arc = 12usize;
    let n_tan = 2usize;
    let n_att = z_attach.len() - 1;
    let mut outer: Vec<PerimNode> = Vec::with_capacity(n_arc + 2 * n_tan + n_att);

    for k in 0..n_arc {
        let a = -FRAC_PI_2 + PI * (k as f32 / n_arc as f32);
        outer.push((
            cx + ear_r * a.cos(),
            cz + ear_r * a.sin(),
            false,
            Some((a.cos(), a.sin())),
        ));
    }
    for k in 0..n_tan {
        let t = k as f32 / n_tan as f32;
        outer.push((cx + (x_attach - cx) * t, cz + ear_r, false, None));
    }
    for k in (1..=n_att).rev() {
        outer.push((x_attach, z_attach[k], true, None));
    }
    for k in 0..n_tan {
        let t = k as f32 / n_tan as f32;
        outer.push((x_attach + (cx - x_attach) * t, cz - ear_r, false, None));
    }

    let n = outer.len();
    let mut bore = Vec::with_capacity(n);
    let mut rad = Vec::with_capacity(n);
    for &(ox, oz, _, _) in &outer {
        let phi = (oz - cz).atan2(ox - cx);
        let cp = phi.cos();
        let sp = phi.sin();
        rad.push((cp, sp));
        bore.push((cx + bore_r * cp, cz + bore_r * sp));
    }

    let y_front = y_nodes[0];
    let y_back = y_nodes[y_nodes.len() - 1];

    for i in 0..n {
        let j = (i + 1) % n;
        let (ox0, oz0, is_attach, an0) = outer[i];
        let (ox1, oz1, _, an1) = outer[j];
        let (bx0, bz0) = bore[i];
        let (bx1, bz1) = bore[j];
        let (rx0, rz0) = rad[i];
        let (rx1, rz1) = rad[j];

        // Front cheek (-Y)
        pb.push_quad_flat(
            f_body,
            xform_pt(Vec3::new(bx0, y_front, bz0)),
            xform_pt(Vec3::new(ox0, y_front, oz0)),
            xform_pt(Vec3::new(ox1, y_front, oz1)),
            xform_pt(Vec3::new(bx1, y_front, bz1)),
        );
        // Back cheek (+Y)
        pb.push_quad_flat(
            f_body,
            xform_pt(Vec3::new(ox0, y_back, oz0)),
            xform_pt(Vec3::new(bx0, y_back, bz0)),
            xform_pt(Vec3::new(bx1, y_back, bz1)),
            xform_pt(Vec3::new(ox1, y_back, oz1)),
        );

        // Inner horizontal hinge bore (inward radial normal)
        let ni0 = xform_n(Vec3::new(-rx0, 0.0, -rz0));
        let ni1 = xform_n(Vec3::new(-rx1, 0.0, -rz1));
        for iy in 0..(y_nodes.len() - 1) {
            let y0 = y_nodes[iy];
            let y1 = y_nodes[iy + 1];
            pb.push_quad_smooth(
                f_bore,
                xform_pt(Vec3::new(bx0, y0, bz0)),
                xform_pt(Vec3::new(bx1, y0, bz1)),
                xform_pt(Vec3::new(bx1, y1, bz1)),
                xform_pt(Vec3::new(bx0, y1, bz0)),
                ni0,
                ni1,
                ni1,
                ni0,
            );
        }

        // Outer knuckle wall (omit attachment edge when fused into main body!)
        if !(open_left_attach && is_attach) {
            for iy in 0..(y_nodes.len() - 1) {
                let y0 = y_nodes[iy];
                let y1 = y_nodes[iy + 1];
                let p0 = xform_pt(Vec3::new(ox0, y0, oz0));
                let p1 = xform_pt(Vec3::new(ox0, y1, oz0));
                let p2 = xform_pt(Vec3::new(ox1, y1, oz1));
                let p3 = xform_pt(Vec3::new(ox1, y0, oz1));
                if let (Some((nx0, nz0)), Some((nx1, nz1))) = (an0, an1) {
                    let vn0 = xform_n(Vec3::new(nx0, 0.0, nz0));
                    let vn1 = xform_n(Vec3::new(nx1, 0.0, nz1));
                    pb.push_quad_smooth(f_body, p0, p1, p2, p3, vn0, vn0, vn1, vn1);
                } else {
                    pb.push_quad_flat(f_body, p0, p1, p2, p3);
                }
            }
        }
    }
}

// ============================================================================
// SHOWCASE MODEL 3: Parametric PETG Electronics Enclosure (Pure-Rust B-Rep)
// ============================================================================

/// Build all 10 exact analytic `BRepSolid`s of the flagship Electronics Enclosure assembly
/// (hollowed rounded body with recessed lid lip, 4 M3 insert bosses, 4 PCB standoffs, front
/// USB-C port cutout, vented counterbored lid, 4 DIN 912 M3×10 screws, and 4 Ruthex M3 inserts).
pub fn build_electronics_enclosure_brep(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
) -> Vec<BRepSolid> {
    let length = param(params, "length", 78.0).clamp(48.0, 180.0);
    let width = param(params, "width", 52.0).clamp(36.0, 140.0);
    let height = param(params, "height", 26.0).clamp(16.0, 80.0);
    let wall = param(params, "wall", 2.8).clamp(1.6, 6.0);
    let corner_r = param(params, "corner_r", 6.0)
        .clamp(wall + 0.8, (width * 0.28).min(length * 0.22));

    let lid_h = 3.2_f32.min(height * 0.22);
    let body_h = height - lid_h;
    let lip_d = 1.4_f32.min(body_h * 0.12);
    let floor_t = wall;
    let cavity_depth = (body_h - lip_d - floor_t).max(4.0);

    let iw = (length - 2.0 * wall).max(20.0);
    let id = (width - 2.0 * wall).max(16.0);
    let inner_r = (corner_r - wall).max(0.8);
    let lip_w = length - wall;
    let lip_y = width - wall;
    let lip_r = (corner_r - wall * 0.5).max(1.2);

    // 4 Corner M3 Boss Coordinates (guaranteed strictly inside rounded cavity corners)
    let boss_od = 7.4_f32;
    let boss_bore = 4.66_f32; // clean 0.05 mm radial assembly clearance around Ø4.56 brass insert
    let boss_r = boss_od * 0.5;
    let bx = (iw * 0.5 - boss_r - 1.8)
        .min(iw * 0.5 - inner_r - 0.6)
        .max(10.0);
    let by = (id * 0.5 - boss_r - 1.8)
        .min(id * 0.5 - inner_r - 0.6)
        .max(8.0);
    let boss_h = (body_h - floor_t - 0.08).max(6.5);
    let z_boss_top = floor_t + boss_h;

    // 4 Internal PCB Standoff Coordinates
    let so_od = 5.4_f32;
    let so_bore = 2.4_f32;
    let so_h = 5.0_f32.min(cavity_depth * 0.45);
    let sx = (bx - 11.5).max(6.0);
    let sy = (by - 5.5).max(4.5);

    let dim_diff = combine_diff(
        diff_for(params, baseline, "length", 78.0),
        combine_diff(
            diff_for(params, baseline, "width", 52.0),
            diff_for(params, baseline, "height", 26.0),
        ),
    );
    let wall_diff = diff_for(params, baseline, "wall", 2.8);
    let r_diff = diff_for(params, baseline, "corner_r", 6.0);

    // ------------------------------------------------------------------------
    // Part 0: Printed PETG Enclosure Body (exact analytic B-rep)
    // ------------------------------------------------------------------------
    let outer_prof = Profile2D::rounded_rect(length, width, corner_r);
    let mut body = extrude(&outer_prof, body_h, "body")
        .expect("enclosure body extrude")
        .with_meta(
            "Electronics Enclosure Body",
            "PETG",
            PartKind::Printed,
            COLOR_ENCLOSURE_BODY,
            Vec3::ZERO,
            DENSITY_PETG,
        );
    body.name = "enclosure_body".into();

    // Recessed lid lip step + deep inner cavity
    let lip_prof = Profile2D::rounded_rect(lip_w, lip_y, lip_r);
    body = cut_pocket(&body, "lip", &lip_prof, lip_d).expect("enclosure lip pocket");
    let cav_prof = Profile2D::rounded_rect(iw, id, inner_r);
    body = cut_pocket(&body, "inner", &cav_prof, cavity_depth).expect("enclosure inner cavity");

    // Clean semantic face names for body shell (`body.rim`, `body.floor`, `body.outer`, `body.inner`)
    for f in &mut body.faces {
        if f.path.ends_with(".top") {
            f.path = "body.rim".into();
            f.lineage.role = "rim".into();
            f.min_wall_mm = Some(wall * 0.5);
            f.diff = combine_diff(wall_diff, dim_diff);
        } else if f.path.ends_with(".inner_floor") {
            f.path = "body.floor".into();
            f.lineage.role = "floor".into();
            f.min_wall_mm = Some(floor_t);
            f.diff = wall_diff;
        } else if f.path.contains(".outer[") {
            if f.path.ends_with(".outer[0]") {
                f.path = "body.outer".into();
                f.lineage.role = "outer".into();
            }
            f.min_wall_mm = Some(wall);
            f.diff = combine_diff(dim_diff, r_diff);
        } else if f.path.contains(".inner[") {
            if f.path.ends_with(".inner[0]") {
                f.path = "body.inner".into();
                f.lineage.role = "inner".into();
            }
            f.min_wall_mm = Some(wall);
            f.diff = wall_diff;
        } else if f.path.ends_with(".bottom") {
            f.path = "body.bottom".into();
            f.lineage.role = "bottom".into();
            f.min_wall_mm = Some(floor_t);
        }
    }

    // 4 Corner M3 Boss Columns (`body.boss[0..3]`)
    let corner_coords = [(-bx, -by), (bx, -by), (-bx, by), (bx, by)];
    for (idx, &(cx, cy)) in corner_coords.iter().enumerate() {
        let bname = format!("boss[{idx}]");
        body = add_boss(&body, &bname, [cx, cy], boss_od, boss_bore, boss_h)
            .expect("enclosure corner boss");
        // Shorten face prefix from `enclosure_body.` to `body.` for crisp selector paths
        let long_prefix = "enclosure_body.";
        for f in &mut body.faces {
            if let Some(rest) = f.path.strip_prefix(long_prefix) {
                f.path = format!("body.{rest}");
            }
        }
    }

    // 4 Internal PCB Standoffs (`body.standoff[0..3]`)
    let standoff_coords = [(-sx, -sy), (sx, -sy), (-sx, sy), (sx, sy)];
    for (idx, &(cx, cy)) in standoff_coords.iter().enumerate() {
        let sname = format!("standoff[{idx}]");
        body = add_boss(&body, &sname, [cx, cy], so_od, so_bore, so_h)
            .expect("enclosure PCB standoff");
        let long_prefix = "enclosure_body.";
        for f in &mut body.faces {
            if let Some(rest) = f.path.strip_prefix(long_prefix) {
                f.path = format!("body.{rest}");
            }
        }
    }

    // Front USB-C Port Cutout (`body.usbc_port`) cleanly piercing outer front wall to inner front wall!
    let front_hx = (length * 0.5 - corner_r).max(1.0);
    let port_w = 9.4_f32.min(front_hx * 1.4);
    let port_h = 3.8_f32.min((cavity_depth - so_h - 1.8).max(2.6));
    let port_z = (floor_t + so_h + 2.2).clamp(floor_t + port_h * 0.5 + 0.6, body_h - lip_d - port_h * 0.5 - 0.6);
    let port_prof = Profile2D::slot(port_w, port_h).translate(front_hx, port_z);
    if let Ok(with_port) = cut_pocket_on_face(&body, "body.outer", "usbc_port", &port_prof, wall + 0.6) {
        body = with_port;
        let mut renamed_primary = false;
        for f in &mut body.faces {
            if let Some(rest) = f.path.strip_prefix("enclosure_body.") {
                f.path = format!("body.{rest}");
            }
            if f.path.starts_with("body.usbc_port[") {
                f.min_wall_mm = Some(wall);
                if !renamed_primary {
                    f.path = "body.usbc_port".into();
                    f.lineage.role = "usbc_port".into();
                    renamed_primary = true;
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // Part 1: Printed PETG Enclosure Lid (4 counterbored M3 mounts + 5 vent slots)
    // ------------------------------------------------------------------------
    let mut lid = extrude(&outer_prof, lid_h, "lid")
        .expect("enclosure lid extrude")
        .translate(0.0, 0.0, body_h)
        .with_meta(
            "Enclosure Lid",
            "PETG",
            PartKind::Printed,
            COLOR_ENCLOSURE_LID,
            Vec3::new(0.0, 0.0, 26.0),
            DENSITY_PETG,
        );
    lid.name = "enclosure_lid".into();

    for (idx, &(cx, cy)) in corner_coords.iter().enumerate() {
        let mut spec = BoreSpec::through(format!("mount[{idx}]"), [cx, cy], 3.4);
        spec.counterbore = Some((6.0, 1.5_f32.min(lid_h * 0.5)));
        lid = add_bore(&lid, spec).expect("enclosure lid M3 counterbore");
    }

    // 5 clean ventilation slots across the lid center
    let vent_len = (length * 0.36).clamp(12.0, 32.0);
    let vent_w = 2.2_f32;
    let vent_pitch = (width * 0.11).clamp(4.0, 6.0);
    for vi in 0..5 {
        let vy = (vi as f32 - 2.0) * vent_pitch;
        let vprof = Profile2D::slot(vent_len, vent_w).translate(0.0, vy);
        lid = cut_pocket(&lid, &format!("vent[{vi}]"), &vprof, lid_h + 0.2)
            .expect("enclosure lid vent slot");
    }

    for f in &mut lid.faces {
        if let Some(rest) = f.path.strip_prefix("enclosure_lid.") {
            f.path = format!("lid.{rest}");
        }
        if f.min_wall_mm.is_none() {
            f.min_wall_mm = Some(lid_h);
        }
        if dim_diff != DiffTag::Unchanged {
            f.diff = dim_diff;
        }
    }

    // ------------------------------------------------------------------------
    // Parts 2..5: Bought DIN 912 M3×10 Socket Cap Screws (`screw_fl/fr/rl/rr`)
    // ------------------------------------------------------------------------
    let seat_z = height - 1.5_f32.min(lid_h * 0.5);
    let shank_len = 10.0_f32.min((seat_z - floor_t - 1.0).max(4.5));
    let screw_prof = [
        (0.0, -shank_len),
        (1.05, -shank_len),
        (1.25, -shank_len + 0.25),
        (1.25, 0.0),
        (2.70, 0.0),
        (2.70, 2.55),
        (2.45, 2.80),
        (0.0, 2.80),
    ];
    let screw_proto = revolve(&screw_prof, 360.0, "screw").expect("M3x10 screw revolve");

    let corner_tags = [
        ("fl", "Front-Left", -bx, -by),
        ("fr", "Front-Right", bx, -by),
        ("rl", "Rear-Left", -bx, by),
        ("rr", "Rear-Right", bx, by),
    ];

    let mut solids = vec![body, lid];

    for (tag, desc, cx, cy) in corner_tags {
        let sname = format!("screw_{tag}");
        let mut s = translate(&screw_proto, cx, cy, seat_z).with_meta(
            format!("M3×10 Socket Screw ({desc})"),
            "12.9 Oxide Steel",
            PartKind::Bought {
                sku: "din912/m3x10".into(),
            },
            COLOR_BOLT_OXIDE,
            Vec3::new(0.0, 0.0, 42.0),
            DENSITY_STEEL,
        );
        s.name = sname.clone();
        for f in &mut s.faces {
            if let Some(rest) = f.path.strip_prefix("screw.") {
                f.path = format!("{sname}.{rest}");
            }
        }
        solids.push(s);
    }

    // ------------------------------------------------------------------------
    // Parts 6..9: Bought Ruthex M3×5.7 Brass Heat-Set Inserts (`insert_fl/fr/rl/rr`)
    // ------------------------------------------------------------------------
    let ins_h = 5.7_f32.min((boss_h - 0.8).max(3.5));
    let insert_prof = [
        (1.30, 0.0),
        (1.95, 0.0),
        (1.95, ins_h * 0.20),
        (2.28, ins_h * 0.25),
        (2.28, ins_h * 0.50),
        (2.02, ins_h * 0.55),
        (2.02, ins_h * 0.65),
        (2.28, ins_h * 0.70),
        (2.28, ins_h - 0.25),
        (2.10, ins_h),
        (1.30, ins_h),
    ];
    let insert_proto = revolve(&insert_prof, 360.0, "insert").expect("M3 insert revolve");
    let ins_z0 = z_boss_top - ins_h - 0.04;

    for (tag, desc, cx, cy) in corner_tags {
        let iname = format!("insert_{tag}");
        let mut ins = translate(&insert_proto, cx, cy, ins_z0).with_meta(
            format!("Ruthex M3×5.7 Insert ({desc})"),
            "CW614N Brass",
            PartKind::Bought {
                sku: "ruthex/rx-m3x5.7".into(),
            },
            COLOR_BRASS_INSERT,
            Vec3::new(0.0, 0.0, 14.0),
            DENSITY_BRASS,
        );
        ins.name = iname.clone();
        for f in &mut ins.faces {
            if let Some(rest) = f.path.strip_prefix("insert.") {
                f.path = format!("{iname}.{rest}");
            }
        }
        solids.push(ins);
    }

    solids
}

/// Build the 3rd flagship showcase assembly (`electronics-enclosure`) via the pure-Rust exact
/// analytic B-rep kernel and adaptively tessellate it to a watertight `SceneMesh`.
pub fn build_electronics_enclosure(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    let solids = build_electronics_enclosure_brep(params, baseline);
    BRepAssembly::to_scene_mesh("PETG Electronics Enclosure", &solids, 0.06)
}

// ============================================================================
// SHOWCASE MODEL 4: Articulated Geared Compliant Latch Mechanism
// ============================================================================

const COLOR_LATCH_BODY: [f32; 3] = [0.24, 0.42, 0.62];
const COLOR_CAM_GEAR: [f32; 3] = [0.90, 0.46, 0.20];
const COLOR_DRIVE_KNOB: [f32; 3] = [0.22, 0.66, 0.64];
const COLOR_DOWEL_STEEL: [f32; 3] = [0.76, 0.79, 0.84];

/// Build all 7 watertight `BRepSolid` parts of the 4th flagship showcase mechanism
/// (`geared-latch`): drafted housing with integrated compliant cantilever spring pawl,
/// rotating involute `cam_gear` sector + cam hook, counter-rotating `drive_knob` involute
/// pinion + twisted helical thumbwheel, two DIN 6325 Ø3×16 steel dowel pins, and two
/// DIN 912 M3×10 socket mounting screws.
pub fn build_geared_latch_brep(
    params: &BTreeMap<String, f32>,
    latch_angle_deg: f32,
    baseline: Option<&BTreeMap<String, f32>>,
) -> Vec<BRepSolid> {
    let m = param(params, "gear_module", 1.6).clamp(1.1, 2.4);
    let z_cam = param(params, "teeth", 14.0).clamp(10.0, 22.0).round() as u32;
    let wall = param(params, "wall", 3.6).clamp(2.2, 6.0);
    let clearance = param(params, "clearance", 0.25).clamp(0.12, 0.70);
    let width = param(params, "width", 16.0).clamp(12.0, 26.0);
    let angle = latch_angle_deg.clamp(-10.0, 120.0);

    let z_knob = ((z_cam as f32 * 0.72).round() as u32).clamp(8, 16);
    let r_p_cam = 0.5 * m * z_cam as f32;
    let r_p_knob = 0.5 * m * z_knob as f32;
    let r_a_cam = r_p_cam + m;
    let r_a_knob = r_p_knob + m;
    let r_f_cam = (r_p_cam - 1.25 * m).max(3.5);

    let x_cam = 0.0f32;
    let center_dist = r_p_cam + r_p_knob + clearance;
    let x_knob = center_dist;

    let base_h = (wall * 1.5).clamp(4.6, 6.8);
    let z_pivot = base_h + r_a_cam + 4.0;
    let half_y = width * 0.5;
    let draft_deg = 4.5f32;
    let draft_inset = base_h * draft_deg.to_radians().tan();
    let ear_outer_y = (half_y - draft_inset - 0.45).max(4.4);
    let ear_t = (wall * 0.68).clamp(2.0, (ear_outer_y - 3.3).max(2.0));
    let bay_half = ear_outer_y - ear_t;
    let gear_lim = (bay_half - clearance.max(0.20)).max(2.4);

    let pin_r = 1.50f32; // Ø3 mm DIN 6325 dowel pin
    let bore_r = pin_r + (clearance * 0.65).max(0.14);
    let bore_d = bore_r * 2.0;

    let x_body_l = -r_a_cam - 13.5;
    let x_body_r = x_knob + r_a_knob + 13.5;
    let base_len = x_body_r - x_body_l;
    let base_cx = 0.5 * (x_body_l + x_body_r);
    let x_mount_l = x_body_l + 5.8;
    let x_mount_r = x_body_r - 5.8;
    let ear_r = (bore_r + wall * 1.05).clamp(4.8, 7.0);

    let gear_diff = combine_diff(
        diff_for(params, baseline, "gear_module", 1.6),
        diff_for(params, baseline, "teeth", 14.0),
    );
    let body_diff = combine_diff(
        diff_for(params, baseline, "wall", 3.6),
        diff_for(params, baseline, "width", 16.0),
    );

    // ------------------------------------------------------------------------
    // Part 0: Printed PETG `latch_body` (drafted housing + dual clevis ears + compliant pawl)
    // ------------------------------------------------------------------------
    let base_prof = Profile2D::rounded_rect(base_len, width, 4.0).translate(base_cx, 0.0);
    let mut base = draft_extrude(&base_prof, base_h, draft_deg, "body_base")
        .expect("geared latch base draft_extrude");
    let cbore_depth = (2.0f32).min(base_h * 0.42);
    let z_screw_seat = base_h - cbore_depth;
    for (mname, mx) in [("mount_l", x_mount_l), ("mount_r", x_mount_r)] {
        let mut spec = BoreSpec::through(mname, [mx, 0.0], 3.4);
        spec.counterbore = Some((6.2, cbore_depth));
        base = add_bore(&base, spec).expect("geared latch M3 mount bore");
    }

    // Twin clevis ear profile in local XY (mapped via Rx(+90°) to XZ; z_local in [0, ear_t] -> -Y)
    let ear_z0 = base_h - 0.9;
    let ear_prof = build_clevis_ear_profile(x_cam, x_knob, z_pivot, ear_z0, ear_r, bore_r);
    let ear_proto = extrude(&ear_prof, ear_t, "clevis").expect("clevis ear extrude");
    let ear_xz = rotate_xyz(&ear_proto, 90.0, 0.0, 0.0);
    // After Rx(+90°), extrusion z in [0, ear_t] maps to y in [-ear_t, 0]
    let ear_front = translate(&ear_xz, 0.0, -bay_half, 0.0);
    let ear_back = translate(&ear_xz, 0.0, bay_half + ear_t, 0.0);

    // Compliant cantilever spring pawl rising from base into the rear gear plane (`y in [+0.45, gear_lim - 0.35]`)
    let pawl_y0 = 0.45f32;
    let pawl_y1 = (gear_lim - 0.35).max(pawl_y0 + 1.4);
    let pawl_t = pawl_y1 - pawl_y0;
    let pawl_prof = build_compliant_pawl_profile(x_cam, z_pivot, ear_z0, r_a_cam, clearance, wall);
    let pawl_raw = extrude(&pawl_prof, pawl_t, "pawl").expect("compliant pawl extrude");
    let pawl_xz = rotate_xyz(&pawl_raw, 90.0, 0.0, 0.0);
    // z in [0, pawl_t] -> y in [-pawl_t, 0]; translate +pawl_y1 so y in [pawl_y0, pawl_y1]
    let pawl_solid = translate(&pawl_xz, 0.0, pawl_y1, 0.0);

    // Combine the three mutually-disjoint upper features (front ear, back ear, compliant pawl)
    // via instant disjoint fast-path union, then fuse cleanly with the drafted base in ONE boolean!
    let ears = boolean_union(&ear_front, &ear_back, "clevis_ears").expect("disjoint union ears");
    let upper = boolean_union(&ears, &pawl_solid, "latch_upper").expect("disjoint union upper");
    let mut latch_body = boolean_union(&base, &upper, "latch_body")
        .expect("union base + upper")
        .with_meta(
            "Geared Latch Housing",
            "PETG",
            PartKind::Printed,
            COLOR_LATCH_BODY,
            Vec3::ZERO,
            DENSITY_PETG,
        );

    // Clean semantic face naming for `latch_body` (`body.pawl`, `body.housing`, `body.base_bottom`, ...)
    let mut renamed = HashMap::<&'static str, usize>::new();
    for f in &mut latch_body.faces {
        let p_low = f.path.to_ascii_lowercase();
        let role: &'static str = if p_low.contains("b_b_") {
            "pawl"
        } else if p_low.contains("mount_l") {
            "mount_l"
        } else if p_low.contains("mount_r") {
            "mount_r"
        } else if p_low.contains("pivot_cam") {
            "pivot_cam"
        } else if p_low.contains("pivot_knob") {
            "pivot_knob"
        } else if p_low.contains("bottom") && matches!(f.surface, AnalyticSurface::Plane { normal, .. } if normal.z < -0.95) {
            "base_bottom"
        } else {
            "housing"
        };
        let cnt = renamed.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        f.path = if idx == 0 {
            format!("body.{role}")
        } else {
            format!("body.{role}[{idx}]")
        };
        f.lineage.role = if idx == 0 {
            role.into()
        } else {
            format!("{role}_facet")
        };
        f.min_wall_mm = Some(wall);
        f.diff = body_diff;
    }

    // ------------------------------------------------------------------------
    // Part 1: Printed PETG `cam_gear` (involute gear sector + cam hook + stepped hub)
    // Rotates by `-angle` in local XY -> swings `cam.hook` upward in `+Z` as `angle` goes 0° -> 95°!
    // ------------------------------------------------------------------------
    let r_hub_cam = (r_f_cam - 1.4).clamp(bore_r + 1.6, 5.8);
    let mut cam_gear = build_cam_gear_solid(
        z_cam,
        m,
        r_a_cam,
        r_f_cam,
        r_hub_cam,
        bore_d,
        gear_lim,
        "cam_gear",
    );
    cam_gear = rotate_xyz(&cam_gear, 0.0, 0.0, -angle);
    cam_gear = rotate_xyz(&cam_gear, 90.0, 0.0, 0.0);
    cam_gear = translate(&cam_gear, x_cam, 0.0, z_pivot).with_meta(
        "Cam Gear & Latch Hook",
        "PETG",
        PartKind::Printed,
        COLOR_CAM_GEAR,
        Vec3::new(0.0, 0.0, 22.0),
        DENSITY_PETG,
    );
    for f in &mut cam_gear.faces {
        f.diff = gear_diff;
        f.min_wall_mm = Some(gear_lim);
    }

    // ------------------------------------------------------------------------
    // Part 2: Printed PETG `drive_knob` (meshing involute pinion + twisted helical thumbwheel)
    // Counter-rotates at EXACT gear ratio `-(z_cam / z_knob) * (-angle) = +(z_cam / z_knob) * angle`!
    // ------------------------------------------------------------------------
    let phase_knob_deg = if z_knob.is_multiple_of(2) {
        180.0 / z_knob as f32
    } else {
        0.0
    };
    let knob_angle = phase_knob_deg + (z_cam as f32 / z_knob as f32) * angle;
    let r_thumb_min = r_a_knob + 0.35;
    let r_thumb_max = (r_a_knob + 1.65).min(center_dist - r_hub_cam - 1.0).max(r_thumb_min + 0.4);
    let mut drive_knob = build_drive_knob_solid(
        z_knob,
        m,
        r_thumb_min,
        r_thumb_max,
        bore_d,
        gear_lim,
        "drive_knob",
    );
    drive_knob = rotate_xyz(&drive_knob, 0.0, 0.0, knob_angle);
    drive_knob = rotate_xyz(&drive_knob, 90.0, 0.0, 0.0);
    drive_knob = translate(&drive_knob, x_knob, 0.0, z_pivot).with_meta(
        "Drive Pinion & Helical Thumbwheel",
        "PETG",
        PartKind::Printed,
        COLOR_DRIVE_KNOB,
        Vec3::new(26.0, 0.0, 10.0),
        DENSITY_PETG,
    );
    for f in &mut drive_knob.faces {
        f.diff = gear_diff;
        f.min_wall_mm = Some(gear_lim);
    }

    // ------------------------------------------------------------------------
    // Parts 3 & 4: Bought DIN 6325 Ø3×16 Hardened Steel Dowel Pivot Pins (`pin_cam`, `pin_knob`)
    // ------------------------------------------------------------------------
    let pin_len = width.max(16.0);
    let pin_half = pin_len * 0.5;
    let pin_prof = [
        (0.0, -pin_half),
        (1.20, -pin_half),
        (pin_r, -pin_half + 0.30),
        (pin_r, pin_half - 0.30),
        (1.20, pin_half),
        (0.0, pin_half),
    ];
    let pin_proto_z = revolve(&pin_prof, 360.0, "pin").expect("dowel pin revolve");
    let pin_proto_y = rotate_xyz(&pin_proto_z, 90.0, 0.0, 0.0);

    let make_pin = |pname: &str, label: &str, px: f32| -> BRepSolid {
        let mut p = translate(&pin_proto_y, px, 0.0, z_pivot).with_meta(
            label,
            "Hardened Steel",
            PartKind::Bought {
                sku: "din6325/d3x16-steel".into(),
            },
            COLOR_DOWEL_STEEL,
            Vec3::new(0.0, -24.0, 0.0),
            DENSITY_STEEL,
        );
        p.name = pname.into();
        let mut shaft_seen = false;
        for f in &mut p.faces {
            if matches!(f.surface, AnalyticSurface::Cylinder { .. }) && !shaft_seen {
                f.path = format!("{pname}.shaft");
                f.lineage.role = "shaft".into();
                shaft_seen = true;
            } else if let Some(rest) = f.path.strip_prefix("pin.") {
                f.path = format!("{pname}.{rest}");
            }
        }
        p
    };
    let pin_cam = make_pin("pin_cam", "DIN 6325 Ø3×16 Pin (Cam)", x_cam);
    let pin_knob = make_pin("pin_knob", "DIN 6325 Ø3×16 Pin (Knob)", x_knob);

    // ------------------------------------------------------------------------
    // Parts 5 & 6: Bought DIN 912 M3×10 Socket Cap Mounting Screws (`screw_l`, `screw_r`)
    // ------------------------------------------------------------------------
    let shank_len = (z_screw_seat - 0.35).clamp(2.4, 10.0);
    let screw_prof = [
        (0.0, -shank_len),
        (1.15, -shank_len),
        (1.40, -shank_len + 0.25),
        (1.40, 0.0),
        (2.70, 0.0),
        (2.70, 2.55),
        (2.45, 2.80),
        (0.0, 2.80),
    ];
    let screw_proto = revolve(&screw_prof, 360.0, "screw").expect("M3 screw revolve");

    let make_screw = |sname: &str, label: &str, sx: f32| -> BRepSolid {
        let mut s = translate(&screw_proto, sx, 0.0, z_screw_seat + 0.06).with_meta(
            label,
            "12.9 Oxide Steel",
            PartKind::Bought {
                sku: "din912/m3x10".into(),
            },
            COLOR_BOLT_OXIDE,
            Vec3::new(0.0, 0.0, 26.0),
            DENSITY_STEEL,
        );
        s.name = sname.into();
        let mut head_seen = false;
        let mut shank_seen = false;
        for f in &mut s.faces {
            if matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if radius > 2.0) && !head_seen {
                f.path = format!("{sname}.head");
                f.lineage.role = "head".into();
                head_seen = true;
            } else if matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if radius < 2.0) && !shank_seen {
                f.path = format!("{sname}.shank");
                f.lineage.role = "shank".into();
                shank_seen = true;
            } else if let Some(rest) = f.path.strip_prefix("screw.") {
                f.path = format!("{sname}.{rest}");
            }
        }
        s
    };
    let screw_l = make_screw("screw_l", "DIN 912 M3×10 Screw (Left)", x_mount_l);
    let screw_r = make_screw("screw_r", "DIN 912 M3×10 Screw (Right)", x_mount_r);

    vec![
        latch_body, cam_gear, drive_knob, pin_cam, pin_knob, screw_l, screw_r,
    ]
}

/// Build the 4th flagship showcase mechanism (`geared-latch`) as a watertight `SceneMesh`.
pub fn build_geared_latch(
    params: &BTreeMap<String, f32>,
    latch_angle_deg: f32,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    let solids = build_geared_latch_brep(params, latch_angle_deg, baseline);
    BRepAssembly::to_scene_mesh("Geared Compliant Latch", &solids, 0.08)
}

fn build_clevis_ear_profile(
    x_cam: f32,
    x_knob: f32,
    z_pivot: f32,
    z_bot: f32,
    ear_r: f32,
    bore_r: f32,
) -> Profile2D {
    let mut pts = Vec::with_capacity(40);
    // Base attachment edge along z = z_bot (subdivided under both pivots for clean triangulation)
    pts.push(Vec2::new(x_cam - ear_r - 0.6, z_bot));
    pts.push(Vec2::new(x_cam, z_bot));
    pts.push(Vec2::new(0.5 * (x_cam + x_knob), z_bot));
    pts.push(Vec2::new(x_knob, z_bot));
    pts.push(Vec2::new(x_knob + ear_r + 0.6, z_bot));
    // Right pivot arch around (x_knob, z_pivot) from angle 0 -> +125°
    let n_arc = 10usize;
    for i in 0..=n_arc {
        let a = (125.0f32.to_radians()) * (i as f32 / n_arc as f32);
        pts.push(Vec2::new(x_knob + ear_r * a.cos(), z_pivot + ear_r * a.sin()));
    }
    // Gentle dipped structural bridge between right & left pivot bosses
    let x_mid = 0.5 * (x_cam + x_knob);
    let z_bridge = z_pivot + ear_r * 0.45;
    pts.push(Vec2::new(x_mid, z_bridge));
    // Left pivot arch around (x_cam, z_pivot) from angle +55° -> +180°
    for i in 0..=n_arc {
        let a = 55.0f32.to_radians() + 125.0f32.to_radians() * (i as f32 / n_arc as f32);
        pts.push(Vec2::new(x_cam + ear_r * a.cos(), z_pivot + ear_r * a.sin()));
    }

    Profile2D::polygon(&pts)
        .with_hole(Contour2D::circle(Vec2::new(x_cam, z_pivot), bore_r).with_name("pivot_cam"))
        .with_hole(Contour2D::circle(Vec2::new(x_knob, z_pivot), bore_r).with_name("pivot_knob"))
}

/// Slender compliant PETG cantilever spring pawl rising from the base and curving under `cam_gear`
/// with a detent tooth tip resting cleanly at `r_a_cam + clearance` (zero clash at all angles!).
fn build_compliant_pawl_profile(
    x_cam: f32,
    z_pivot: f32,
    z_bot: f32,
    r_a_cam: f32,
    clearance: f32,
    wall: f32,
) -> Profile2D {
    let beam_t = (wall * 0.48).clamp(1.4, 2.2);
    let r_clear = r_a_cam + clearance + 0.25;
    let z_tip = (z_pivot - r_clear).max(z_bot + 2.2);
    let x_root = x_cam + (r_a_cam * 0.42).clamp(4.0, 6.2);
    let x_tip = x_cam - 2.6;
    let z_elbow = z_bot + (z_tip - z_bot) * 0.55;

    Profile2D::polygon(&[
        Vec2::new(x_root, z_bot),
        Vec2::new(x_root + beam_t + 0.8, z_bot),
        Vec2::new(x_root + beam_t * 0.6, z_elbow),
        Vec2::new(x_cam + 0.8, z_tip - 0.15),
        Vec2::new(x_tip + 0.8, z_tip + 0.35),
        Vec2::new(x_tip, z_tip - beam_t * 0.65),
        Vec2::new(x_cam + 0.2, z_tip - beam_t * 1.05),
        Vec2::new(x_root - 0.5, z_elbow - beam_t * 0.4),
    ])
}

/// Exact direct stepped B-rep for `cam_gear`: rear involute spur gear sector + curved cam hook
/// (`z in [-gear_lim, -0.15]`), front cylindrical hub (`z in [-0.15, +gear_lim]`), and exact
/// analytic cylindrical through-bore (`cam.pivot_bore`).
#[allow(clippy::too_many_arguments)]
fn build_cam_gear_solid(
    teeth: u32,
    module_mm: f32,
    r_a_cam: f32,
    r_f_cam: f32,
    r_hub: f32,
    bore_d: f32,
    gear_lim: f32,
    name: &str,
) -> BRepSolid {
    // Build unified involute gear sector + bold curved cam hook contour in XY:
    // Keep genuine involute teeth across angles outside [148°, 212°], and replace [148°, 212°]
    // with a smooth protruding cam latch hook arm!
    let base_gear = involute_gear_2d(teeth, module_mm, 20.0, 0.0);
    let hook_lo = 148.0f32.to_radians();
    let hook_hi = 212.0f32.to_radians();

    let mut outer_pts: Vec<(Vec2, bool)> = Vec::with_capacity(base_gear.outer.points.len() + 16);
    let mut inserted_hook = false;

    for &p in &base_gear.outer.points {
        let mut a = p.y.atan2(p.x);
        if a < 0.0 {
            a += TAU;
        }
        if a >= hook_lo && a <= hook_hi {
            if !inserted_hook {
                inserted_hook = true;
                // Smooth protruding C-hook jaw extending radially to r_a_cam + 5.6 mm!
                let hook_nodes: [(f32, f32); 9] = [
                    (149.0, r_f_cam + 0.4),
                    (154.0, r_a_cam + 2.8),
                    (162.0, r_a_cam + 5.6),
                    (172.0, r_a_cam + 5.9),
                    (182.0, r_a_cam + 4.4),
                    (190.0, r_a_cam + 2.4),
                    (198.0, r_a_cam + 3.6),
                    (205.0, r_a_cam + 2.2),
                    (211.0, r_f_cam + 0.4),
                ];
                for &(deg, r) in &hook_nodes {
                    let rad = deg.to_radians();
                    outer_pts.push((Vec2::new(r * rad.cos(), r * rad.sin()), true));
                }
            }
        } else {
            outer_pts.push((p, false));
        }
    }

    let z_rear = -gear_lim;
    let z_mid = -0.15f32;
    let z_front = gear_lim;
    let r_bore = bore_d * 0.5;
    let n = outer_pts.len();

    let mut solid = BRepSolid::new(name);
    let color = solid.color;

    let mut v_rear = Vec::with_capacity(n);
    let mut v_mid = Vec::with_capacity(n);
    for &(p, _) in &outer_pts {
        v_rear.push(solid.add_vertex(Vec3::new(p.x, p.y, z_rear)));
        v_mid.push(solid.add_vertex(Vec3::new(p.x, p.y, z_mid)));
    }
    let mut e_rear = Vec::with_capacity(n);
    let mut e_mid = Vec::with_capacity(n);
    let mut e_vert = Vec::with_capacity(n);
    for i in 0..n {
        let j = (i + 1) % n;
        e_rear.push(solid.add_edge(v_rear[i], v_rear[j], EdgeCurve::Line));
        e_mid.push(solid.add_edge(v_mid[i], v_mid[j], EdgeCurve::Line));
        e_vert.push(solid.add_edge(v_rear[i], v_mid[i], EdgeCurve::Line));
    }

    // Lateral gear teeth & cam hook walls
    let mut hook_cnt = 0usize;
    let mut teeth_cnt = 0usize;
    for i in 0..n {
        let j = (i + 1) % n;
        let p0 = solid.vertices[v_rear[i] as usize].pos;
        let p1 = solid.vertices[v_rear[j] as usize].pos;
        let u = p1.sub(p0).normalize();
        let out_n = u.cross(Vec3::Z).normalize();
        let is_hook = outer_pts[i].1 || outer_pts[j].1;
        let (path, role): (String, String) = if is_hook {
            let k = hook_cnt;
            hook_cnt += 1;
            if k == 3 {
                ("cam.hook".into(), "hook".into())
            } else {
                (format!("cam.hook[{k}]"), "hook_facet".into())
            }
        } else {
            let k = teeth_cnt;
            teeth_cnt += 1;
            if k == 0 {
                ("cam.teeth".into(), "teeth".into())
            } else {
                (format!("cam.teeth[{k}]"), "teeth_facet".into())
            }
        };
        solid.add_face(
            path,
            FaceLineage::new("geared_latch", role),
            AnalyticSurface::Plane {
                origin: p0,
                normal: out_n,
                u_axis: u,
            },
            vec![FaceLoop {
                coedges: vec![
                    CoEdge { edge_id: e_rear[i], reversed: false },
                    CoEdge { edge_id: e_vert[j], reversed: false },
                    CoEdge { edge_id: e_mid[i], reversed: true },
                    CoEdge { edge_id: e_vert[i], reversed: true },
                ],
                is_outer: true,
            }],
            color,
            None,
            DiffTag::Unchanged,
        );
    }

    // Exact analytic hub & bore circle edges
    let make_circ = |s: &mut BRepSolid, z: f32, r: f32| -> u32 {
        let v = s.add_vertex(Vec3::new(r, 0.0, z));
        s.add_edge(
            v,
            v,
            EdgeCurve::Circle {
                center: Vec3::new(0.0, 0.0, z),
                axis: Vec3::Z,
                u_axis: Vec3::X,
                radius: r,
                full_circle: true,
                sweep_rad: TAU,
            },
        )
    };
    let e_hub_mid = make_circ(&mut solid, z_mid, r_hub);
    let e_hub_front = make_circ(&mut solid, z_front, r_hub);
    let e_bore_rear = make_circ(&mut solid, z_rear, r_bore);
    let e_bore_front = make_circ(&mut solid, z_front, r_bore);

    // Rear face (`z = z_rear`, normal -Z): outer CW (`e_rear` rev), bore CCW (`e_bore_rear` fwd)
    solid.add_face(
        "cam.rear_face",
        FaceLineage::new("geared_latch", "rear_face"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z_rear),
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        vec![
            FaceLoop {
                coedges: e_rear.iter().rev().map(|&id| CoEdge { edge_id: id, reversed: true }).collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_rear, reversed: false }],
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Step face (`z = z_mid`, normal +Z): outer CCW (`e_mid` fwd), hub hole CW (`e_hub_mid` rev)
    solid.add_face(
        "cam.step_face",
        FaceLineage::new("geared_latch", "step_face"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z_mid),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        vec![
            FaceLoop {
                coedges: e_mid.iter().map(|&id| CoEdge { edge_id: id, reversed: false }).collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_hub_mid, reversed: true }],
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Front hub cylinder (outward): `e_hub_mid` fwd, `e_hub_front` rev
    solid.add_face(
        "cam.hub",
        FaceLineage::new("geared_latch", "hub"),
        AnalyticSurface::Cylinder {
            origin: Vec3::new(0.0, 0.0, z_mid),
            axis: Vec3::Z,
            radius: r_hub,
            inward: false,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_hub_mid, reversed: false }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_hub_front, reversed: true }],
                is_outer: true,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Front hub cap (`z = z_front`, normal +Z): outer CCW (`e_hub_front` fwd), bore hole CW (`e_bore_front` rev)
    solid.add_face(
        "cam.front_face",
        FaceLineage::new("geared_latch", "front_face"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z_front),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_hub_front, reversed: false }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_front, reversed: true }],
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Exact analytic cylindrical through-bore (`cam.pivot_bore`, inward): `e_bore_rear` rev, `e_bore_front` fwd
    solid.add_face(
        "cam.pivot_bore",
        FaceLineage::new("geared_latch", "pivot_bore"),
        AnalyticSurface::Cylinder {
            origin: Vec3::new(0.0, 0.0, z_rear),
            axis: Vec3::Z,
            radius: r_bore,
            inward: true,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_rear, reversed: true }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_front, reversed: false }],
                is_outer: true,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    solid
}

/// Exact direct stepped B-rep for `drive_knob`: rear involute spur pinion (`z in [-gear_lim, -0.15]`),
/// front 5-section twisted helical fluted thumbwheel (`z in [-0.15, +gear_lim]`), and exact
/// analytic cylindrical through-bore (`knob.pivot_bore`).
#[allow(clippy::too_many_arguments)]
fn build_drive_knob_solid(
    teeth: u32,
    module_mm: f32,
    r_thumb_min: f32,
    r_thumb_max: f32,
    bore_d: f32,
    gear_lim: f32,
    name: &str,
) -> BRepSolid {
    let pinion = involute_gear_2d(teeth, module_mm, 20.0, 0.0);
    let p_pts = &pinion.outer.points;
    let np = p_pts.len();

    let z_rear = -gear_lim;
    let z_mid = -0.15f32;
    let z_front = gear_lim;
    let r_bore = bore_d * 0.5;

    let mut solid = BRepSolid::new(name);
    let color = solid.color;

    // 1. Rear involute pinion walls (`z_rear .. z_mid`)
    let mut vp_rear = Vec::with_capacity(np);
    let mut vp_mid = Vec::with_capacity(np);
    for &p in p_pts {
        vp_rear.push(solid.add_vertex(Vec3::new(p.x, p.y, z_rear)));
        vp_mid.push(solid.add_vertex(Vec3::new(p.x, p.y, z_mid)));
    }
    let mut ep_rear = Vec::with_capacity(np);
    let mut ep_mid = Vec::with_capacity(np);
    let mut ep_vert = Vec::with_capacity(np);
    for i in 0..np {
        let j = (i + 1) % np;
        ep_rear.push(solid.add_edge(vp_rear[i], vp_rear[j], EdgeCurve::Line));
        ep_mid.push(solid.add_edge(vp_mid[i], vp_mid[j], EdgeCurve::Line));
        ep_vert.push(solid.add_edge(vp_rear[i], vp_mid[i], EdgeCurve::Line));
    }

    for i in 0..np {
        let j = (i + 1) % np;
        let p0 = solid.vertices[vp_rear[i] as usize].pos;
        let p1 = solid.vertices[vp_rear[j] as usize].pos;
        let u = p1.sub(p0).normalize();
        let out_n = u.cross(Vec3::Z).normalize();
        let (path, role): (String, String) = if i == 0 {
            ("knob.teeth".into(), "teeth".into())
        } else {
            (format!("knob.teeth[{i}]"), "teeth_facet".into())
        };
        solid.add_face(
            path,
            FaceLineage::new("geared_latch", role),
            AnalyticSurface::Plane {
                origin: p0,
                normal: out_n,
                u_axis: u,
            },
            vec![FaceLoop {
                coedges: vec![
                    CoEdge { edge_id: ep_rear[i], reversed: false },
                    CoEdge { edge_id: ep_vert[j], reversed: false },
                    CoEdge { edge_id: ep_mid[i], reversed: true },
                    CoEdge { edge_id: ep_vert[i], reversed: true },
                ],
                is_outer: true,
            }],
            color,
            None,
            DiffTag::Unchanged,
        );
    }

    // 2. Front 5-station twisted helical fluted thumbwheel (`z_mid .. z_front`)
    let n_flutes = 12usize;
    let nt = n_flutes * 4; // 48 vertices around circumference -> crisp sinusoidal flutes
    let n_slices = 4usize;
    let total_twist_rad = 24.0f32.to_radians();
    let r_mid = 0.5 * (r_thumb_min + r_thumb_max);
    let r_amp = 0.5 * (r_thumb_max - r_thumb_min);

    let mut vt_rings: Vec<Vec<u32>> = Vec::with_capacity(n_slices + 1);
    for s in 0..=n_slices {
        let frac = s as f32 / n_slices as f32;
        let z = z_mid + (z_front - z_mid) * frac;
        let twist = total_twist_rad * frac;
        let mut ring = Vec::with_capacity(nt);
        for k in 0..nt {
            let th = (k as f32 / nt as f32) * TAU;
            let r = r_mid + r_amp * (n_flutes as f32 * th).cos();
            let a = th + twist;
            ring.push(solid.add_vertex(Vec3::new(r * a.cos(), r * a.sin(), z)));
        }
        vt_rings.push(ring);
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::new();
    let mut intern = |s: &mut BRepSolid, a: u32, b: u32| -> CoEdge {
        let (key, rev) = if a < b { ((a, b), false) } else { ((b, a), true) };
        let eid = *edge_map
            .entry(key)
            .or_insert_with(|| s.add_edge(key.0, key.1, EdgeCurve::Line));
        CoEdge {
            edge_id: eid,
            reversed: rev,
        }
    };

    let mut grip_cnt = 0usize;
    for s in 0..n_slices {
        for k in 0..nt {
            let kn = (k + 1) % nt;
            let a = vt_rings[s][k];
            let b = vt_rings[s][kn];
            let c = vt_rings[s + 1][kn];
            let d = vt_rings[s + 1][k];
            for [v0, v1, v2] in [[a, b, c], [a, c, d]] {
                let p0 = solid.vertices[v0 as usize].pos;
                let p1 = solid.vertices[v1 as usize].pos;
                let p2 = solid.vertices[v2 as usize].pos;
                let e1 = p1.sub(p0);
                let nrm = e1.cross(p2.sub(p0)).normalize();
                let ce0 = intern(&mut solid, v0, v1);
                let ce1 = intern(&mut solid, v1, v2);
                let ce2 = intern(&mut solid, v2, v0);
                let idx = grip_cnt;
                grip_cnt += 1;
                let (path, role): (String, String) = if idx == 0 {
                    ("knob.grip".into(), "grip".into())
                } else {
                    (format!("knob.grip[{idx}]"), "grip_facet".into())
                };
                solid.add_face(
                    path,
                    FaceLineage::new("geared_latch", role),
                    AnalyticSurface::Plane {
                        origin: p0,
                        normal: nrm,
                        u_axis: e1.normalize(),
                    },
                    vec![FaceLoop {
                        coedges: vec![ce0, ce1, ce2],
                        is_outer: true,
                    }],
                    color,
                    None,
                    DiffTag::Unchanged,
                );
            }
        }
    }

    // Exact analytic bore circles at z_rear and z_front
    let make_circ = |s: &mut BRepSolid, z: f32, r: f32| -> u32 {
        let v = s.add_vertex(Vec3::new(r, 0.0, z));
        s.add_edge(
            v,
            v,
            EdgeCurve::Circle {
                center: Vec3::new(0.0, 0.0, z),
                axis: Vec3::Z,
                u_axis: Vec3::X,
                radius: r,
                full_circle: true,
                sweep_rad: TAU,
            },
        )
    };
    let e_bore_rear = make_circ(&mut solid, z_rear, r_bore);
    let e_bore_front = make_circ(&mut solid, z_front, r_bore);

    // Rear pinion cap (`z = z_rear`, normal -Z): outer CW (`ep_rear` rev), bore CCW (`e_bore_rear` fwd)
    solid.add_face(
        "knob.rear_face",
        FaceLineage::new("geared_latch", "rear_face"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z_rear),
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        vec![
            FaceLoop {
                coedges: ep_rear.iter().rev().map(|&id| CoEdge { edge_id: id, reversed: true }).collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_rear, reversed: false }],
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Step face (`z = z_mid`, normal -Z): thumbwheel base outer CW, pinion inner hole CCW (`ep_mid` fwd)!
    let thumb_mid_outer: Vec<CoEdge> = (0..nt)
        .rev()
        .map(|k| intern(&mut solid, vt_rings[0][(k + 1) % nt], vt_rings[0][k]))
        .collect();
    solid.add_face(
        "knob.step_face",
        FaceLineage::new("geared_latch", "step_face"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z_mid),
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        vec![
            FaceLoop {
                coedges: thumb_mid_outer,
                is_outer: true,
            },
            FaceLoop {
                coedges: ep_mid.iter().map(|&id| CoEdge { edge_id: id, reversed: false }).collect(),
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Front thumbwheel cap (`z = z_front`, normal +Z): outer CCW, bore hole CW (`e_bore_front` rev)
    let thumb_front_outer: Vec<CoEdge> = (0..nt)
        .map(|k| intern(&mut solid, vt_rings[n_slices][k], vt_rings[n_slices][(k + 1) % nt]))
        .collect();
    solid.add_face(
        "knob.front_face",
        FaceLineage::new("geared_latch", "front_face"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z_front),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        vec![
            FaceLoop {
                coedges: thumb_front_outer,
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_front, reversed: true }],
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Exact analytic cylindrical through-bore (`knob.pivot_bore`, inward)
    solid.add_face(
        "knob.pivot_bore",
        FaceLineage::new("geared_latch", "pivot_bore"),
        AnalyticSurface::Cylinder {
            origin: Vec3::new(0.0, 0.0, z_rear),
            axis: Vec3::Z,
            radius: r_bore,
            inward: true,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_rear, reversed: true }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge { edge_id: e_bore_front, reversed: false }],
                is_outer: true,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    solid
}

// ============================================================================
// SHOWCASE MODEL 5: Precision CNC + Sheet-Metal + Trimmed-NURBS Servo Bracket (v1.0)
// ============================================================================

const COLOR_AL_6061_CNC: [f32; 3] = [0.71, 0.76, 0.83];
const COLOR_AL_5052_SHEET: [f32; 3] = [0.24, 0.56, 0.62];
const COLOR_NURBS_SHROUD: [f32; 3] = [0.90, 0.44, 0.18];
const DENSITY_AL_6061: f32 = 2.70;
const DENSITY_AL_5052: f32 = 2.68;
const DENSITY_PA12_CF: f32 = 1.18;

/// Parametric engineering configuration for the 5th flagship v1.0 assembly (`servo-bracket`):
/// CNC 6061-T6 machined base plate with Ø20 H7/g6 bearing bore, corner-filleted CNC pockets &
/// variable rolling-ball filleted stiffening rib + 2.0 mm 5052-H32 bent sheet-metal L-gusset +
/// ergonomic lofted trimmed-NURBS cable shroud with circular cutout port + bearing & 4× M4 bolts.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ServoBracketParams {
    pub base_length_mm: f32,
    pub base_width_mm: f32,
    pub base_thickness_mm: f32,
    pub bore_diameter_mm: f32,
    pub pocket_depth_mm: f32,
    pub pocket_corner_r_mm: f32,
    pub sheet_thickness_mm: f32,
    pub bend_radius_mm: f32,
    pub rib_fillet_r_start_mm: f32,
    pub rib_fillet_r_end_mm: f32,
    pub shroud_port_d_mm: f32,
}

impl Default for ServoBracketParams {
    fn default() -> Self {
        Self {
            base_length_mm: 84.0,
            base_width_mm: 56.0,
            base_thickness_mm: 14.0,
            bore_diameter_mm: 20.0,
            pocket_depth_mm: 6.0,
            pocket_corner_r_mm: 4.0,
            sheet_thickness_mm: 2.0,
            bend_radius_mm: 2.5,
            rib_fillet_r_start_mm: 1.5,
            rib_fillet_r_end_mm: 4.0,
            shroud_port_d_mm: 10.0,
        }
    }
}

impl ServoBracketParams {
    pub fn from_map(params: &BTreeMap<String, f32>) -> Self {
        let d = Self::default();
        Self {
            base_length_mm: param(params, "base_length", d.base_length_mm).clamp(72.0, 120.0),
            base_width_mm: param(params, "base_width", d.base_width_mm).clamp(48.0, 80.0),
            base_thickness_mm: param(params, "base_thickness", d.base_thickness_mm).clamp(10.0, 24.0),
            bore_diameter_mm: param(params, "bore_d", d.bore_diameter_mm).clamp(16.0, 26.0),
            pocket_depth_mm: param(params, "pocket_depth", d.pocket_depth_mm).clamp(3.0, 10.0),
            pocket_corner_r_mm: param(params, "pocket_r", d.pocket_corner_r_mm).clamp(2.0, 6.0),
            sheet_thickness_mm: param(params, "sheet_t", d.sheet_thickness_mm).clamp(1.2, 3.5),
            bend_radius_mm: param(params, "bend_r", d.bend_radius_mm).clamp(1.5, 5.0),
            rib_fillet_r_start_mm: param(params, "rib_r_start", d.rib_fillet_r_start_mm).clamp(1.0, 3.0),
            rib_fillet_r_end_mm: param(params, "rib_r_end", d.rib_fillet_r_end_mm).clamp(2.0, 5.5),
            shroud_port_d_mm: param(params, "port_d", d.shroud_port_d_mm).clamp(6.0, 16.0),
        }
    }
}

struct ShroudNurbsData {
    outer_face: TrimmedNurbsFace,
    inner_face: TrimmedNurbsFace,
}

fn build_servo_shroud_nurbs(p: &ServoBracketParams) -> ShroudNurbsData {
    let base_h = p.base_thickness_mm as f64;
    let z_foot = base_h + 11.5; // strictly above CNC base & front rib (Z <= base_h + 9.5)
    let wall_t = 2.4f64;

    // 4 ergonomic arch section curves swept smoothly along Y in [-6.0, +24.0]
    let y_stations: [(f64, f64, f64); 4] = [
        (-6.0, 21.0, 10.5),
        (4.0, 22.5, 13.8),
        (14.0, 22.5, 14.2),
        (24.0, 20.5, 11.8),
    ];

    let mut outer_curves = Vec::with_capacity(4);
    let mut inner_curves = Vec::with_capacity(4);
    for &(y, half_x, crown_h) in &y_stations {
        let arch_pts: Vec<[f64; 3]> = (0..7)
            .map(|k| {
                let s = -1.0 + 2.0 * (k as f64 / 6.0); // -1 .. +1
                let x = half_x * s;
                // Smooth ergonomic cosine-parabolic arch
                let profile = (1.0 - s * s).max(0.0).powf(0.82);
                let z = z_foot + crown_h * profile;
                [x, y, z]
            })
            .collect();
        let inner_pts: Vec<[f64; 3]> = (0..7)
            .map(|k| {
                let s = -1.0 + 2.0 * (k as f64 / 6.0);
                // Smooth inward offset preserving uniform wall thickness along arch normal
                let dx = half_x;
                let dz_ds = if s.abs() < 1e-6 {
                    0.0
                } else {
                    -2.0 * s * 0.82 * crown_h * (1.0 - s * s).max(1e-4).powf(-0.18)
                };
                // Outward arch normal in XZ is (-dz_ds, +dx) normalized
                let n = Vec3d::new(-dz_ds, 0.0, dx).normalize();
                let o = Vec3d::from_array(arch_pts[k]);
                let mut inp = o.sub(n.scale(wall_t));
                // Keep side skirt feet cleanly aligned at inner offset height
                if k == 0 || k == 6 {
                    inp = Vec3d::new(o.x - o.x.signum() * wall_t * 0.65, y, o.z - wall_t * 0.75);
                }
                inp.to_array()
            })
            .collect();

        outer_curves.push(
            NurbsCurve::interpolate_points(&arch_pts, 3)
                .expect("shroud outer section interpolation"),
        );
        inner_curves.push(
            NurbsCurve::interpolate_points(&inner_pts, 3)
                .expect("shroud inner section interpolation"),
        );
    }

    let outer_surf = NurbsSurface::loft_curves(&outer_curves).expect("shroud outer loft");
    let inner_surf = NurbsSurface::loft_curves(&inner_curves).expect("shroud inner loft");

    // Trimmed circular cable pass-through port centered on the ergonomic crown
    let r_port = (p.shroud_port_d_mm as f64 * 0.5).clamp(2.5, 7.5);
    let r_u = (r_port / 50.0).clamp(0.06, 0.24);
    let r_v = (r_port / 30.0).clamp(0.08, 0.28);
    let port_loop = TrimLoop2D::circle(0.5, 0.52, r_u, r_v, 28, false);
    let rect_loop = TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true);

    let outer_face = TrimmedNurbsFace {
        face_path: "nurbs_shroud.skin".into(),
        surface: outer_surf,
        outer_loop: rect_loop.clone(),
        inner_loops: vec![port_loop.clone()],
        color_rgb: COLOR_NURBS_SHROUD,
        is_inward: false,
    };
    let inner_face = TrimmedNurbsFace {
        face_path: "nurbs_shroud.inner_skin".into(),
        surface: inner_surf,
        outer_loop: rect_loop,
        inner_loops: vec![port_loop],
        color_rgb: COLOR_NURBS_SHROUD,
        is_inward: true,
    };

    ShroudNurbsData {
        outer_face,
        inner_face,
    }
}

/// Directly stitch a watertight stiffening rib with exact variable-radius rolling-ball fillet
/// cross-sections onto the flat `Z = z_deck` top face of `solid` (preserving every analytic
/// cylinder and cone on `solid` with zero boolean tessellation).
#[allow(clippy::too_many_arguments)]
fn attach_variable_fillet_rib(
    solid: &mut BRepSolid,
    fillet_surf: &NurbsSurface,
    rib_half_x: f64,
    y_outer: f64,
    y_wall: f64,
    z_deck: f64,
    z_top: f64,
) {
    let top_idx = solid
        .faces
        .iter()
        .position(|f| {
            matches!(
                f.surface,
                AnalyticSurface::Plane { origin, normal, .. }
                if normal.z > 0.99 && (origin.z as f64 - z_deck).abs() < 0.05
            )
        })
        .expect("cnc_base must have a flat top planar face at Z = base_h");

    let n_st = 9usize;
    let n_arc_pts = 5usize; // indices 3..=7 along the exact rolling-ball fillet arc
    let n_prof = 3 + n_arc_pts; // 8 vertices per station

    // Determine whether v = 0 or v = 1 is the wall end (higher Z)
    let z_v0 = fillet_surf.eval(0.5, 0.0)[2];
    let z_v1 = fillet_surf.eval(0.5, 1.0)[2];
    let wall_at_v0 = z_v0 > z_v1;

    let mut grid: Vec<Vec<u32>> = Vec::with_capacity(n_st);
    for s in 0..n_st {
        let u = s as f64 / (n_st - 1) as f64;
        let x = -rib_half_x + 2.0 * rib_half_x * u;
        let mut col = Vec::with_capacity(n_prof);
        col.push(solid.add_vertex(Vec3::new(x as f32, y_outer as f32, z_deck as f32)));
        col.push(solid.add_vertex(Vec3::new(x as f32, y_outer as f32, z_top as f32)));
        col.push(solid.add_vertex(Vec3::new(x as f32, y_wall as f32, z_top as f32)));
        for k in 0..n_arc_pts {
            let frac = k as f64 / (n_arc_pts - 1) as f64;
            let v = if wall_at_v0 { frac } else { 1.0 - frac };
            let mut pt = fillet_surf.eval(u, v);
            // Snap exact boundary contact coordinates to prevent 1e-6 deck/wall mismatch
            pt[0] = x;
            if k == 0 {
                pt[1] = y_wall;
            }
            if k + 1 == n_arc_pts {
                pt[2] = z_deck;
            }
            col.push(solid.add_vertex(Vec3::new(pt[0] as f32, pt[1] as f32, pt[2] as f32)));
        }
        grid.push(col);
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::new();
    let mut intern = |s: &mut BRepSolid, a: u32, b: u32| -> CoEdge {
        let (key, rev) = if a < b { ((a, b), false) } else { ((b, a), true) };
        let eid = *edge_map
            .entry(key)
            .or_insert_with(|| s.add_edge(key.0, key.1, EdgeCurve::Line));
        CoEdge {
            edge_id: eid,
            reversed: rev,
        }
    };

    let last_s = n_st - 1;
    let last_k = n_prof - 1;
    let color = solid.color;

    // 1. Add CW footprint cutout hole loop onto `cnc_base.top`
    let mut hole_ce = Vec::with_capacity(2 * n_st);
    hole_ce.push(intern(solid, grid[0][0], grid[0][last_k]));
    for s in 0..last_s {
        hole_ce.push(intern(solid, grid[s][last_k], grid[s + 1][last_k]));
    }
    hole_ce.push(intern(solid, grid[last_s][last_k], grid[last_s][0]));
    for s in (0..last_s).rev() {
        hole_ce.push(intern(solid, grid[s + 1][0], grid[s][0]));
    }
    solid.faces[top_idx].loops.push(FaceLoop {
        coedges: hole_ce,
        is_outer: false,
    });

    // 2. Left end cap (x = -rib_half_x, outward normal -X)
    let mut left_ce = Vec::with_capacity(n_prof);
    left_ce.push(intern(solid, grid[0][last_k], grid[0][0]));
    for k in 0..last_k {
        left_ce.push(intern(solid, grid[0][k], grid[0][k + 1]));
    }
    solid.add_face(
        "rib_left_cap",
        FaceLineage::new("servo_bracket", "rib"),
        AnalyticSurface::Plane {
            origin: solid.vertices[grid[0][0] as usize].pos,
            normal: Vec3::new(-1.0, 0.0, 0.0),
            u_axis: Vec3::Y,
        },
        vec![FaceLoop {
            coedges: left_ce,
            is_outer: true,
        }],
        color,
        Some(5.0),
        DiffTag::Unchanged,
    );

    // 3. Right end cap (x = +rib_half_x, outward normal +X)
    let mut right_ce = Vec::with_capacity(n_prof);
    right_ce.push(intern(solid, grid[last_s][0], grid[last_s][last_k]));
    for k in (0..last_k).rev() {
        right_ce.push(intern(solid, grid[last_s][k + 1], grid[last_s][k]));
    }
    solid.add_face(
        "rib_right_cap",
        FaceLineage::new("servo_bracket", "rib"),
        AnalyticSurface::Plane {
            origin: solid.vertices[grid[last_s][0] as usize].pos,
            normal: Vec3::X,
            u_axis: Vec3::Y,
        },
        vec![FaceLoop {
            coedges: right_ce,
            is_outer: true,
        }],
        color,
        Some(5.0),
        DiffTag::Unchanged,
    );

    // 4. Lateral walls + variable rolling-ball fillet strips
    for s in 0..last_s {
        for k in 0..last_k {
            let a = grid[s][k];
            let b = grid[s][k + 1];
            let c = grid[s + 1][k + 1];
            let d = grid[s + 1][k];
            let fname = if k >= 3 { "rib_fillet" } else { "rib_wall" };

            if k <= 1 {
                let pa = solid.vertices[a as usize].pos;
                let pd = solid.vertices[d as usize].pos;
                let pb = solid.vertices[b as usize].pos;
                let u_ax = pd.sub(pa).normalize();
                let nrm = u_ax.cross(pb.sub(pa)).normalize();
                let ces = vec![
                    intern(solid, a, d),
                    intern(solid, d, c),
                    intern(solid, c, b),
                    intern(solid, b, a),
                ];
                solid.add_face(
                    fname,
                    FaceLineage::new("servo_bracket", fname),
                    AnalyticSurface::Plane {
                        origin: pa,
                        normal: nrm,
                        u_axis: u_ax,
                    },
                    vec![FaceLoop {
                        coedges: ces,
                        is_outer: true,
                    }],
                    color,
                    Some(5.0),
                    DiffTag::Unchanged,
                );
            } else {
                for [v0, v1, v2] in [[a, d, c], [a, c, b]] {
                    let p0 = solid.vertices[v0 as usize].pos;
                    let p1 = solid.vertices[v1 as usize].pos;
                    let p2 = solid.vertices[v2 as usize].pos;
                    let u_ax = p1.sub(p0).normalize();
                    let nrm = u_ax.cross(p2.sub(p0)).normalize();
                    let ces = vec![
                        intern(solid, v0, v1),
                        intern(solid, v1, v2),
                        intern(solid, v2, v0),
                    ];
                    solid.add_face(
                        fname,
                        FaceLineage::new("servo_bracket", fname),
                        AnalyticSurface::Plane {
                            origin: p0,
                            normal: nrm,
                            u_axis: u_ax,
                        },
                        vec![FaceLoop {
                            coedges: ces,
                            is_outer: true,
                        }],
                        color,
                        Some(5.0),
                        DiffTag::Unchanged,
                    );
                }
            }
        }
    }
}

/// Build the full AP242 dataset for the 5th flagship v1.0 model (`servo-bracket`):
/// `(analytic BRepSolids, TrimmedNurbsFaces, StepPmiAnnotations, StepStyleColors)`.
pub fn build_servo_bracket_ap242(
    params: &ServoBracketParams,
) -> (
    Vec<BRepSolid>,
    Vec<TrimmedNurbsFace>,
    Vec<StepPmiAnnotation>,
    Vec<StepStyleColor>,
) {
    let base_l = params.base_length_mm.clamp(72.0, 120.0);
    let base_w = params.base_width_mm.clamp(48.0, 80.0);
    let base_h = params.base_thickness_mm.clamp(10.0, 24.0);
    let bore_d = params.bore_diameter_mm.clamp(16.0, 26.0);
    let pocket_depth = params.pocket_depth_mm.clamp(3.0, base_h - 4.0);
    let pocket_r = params.pocket_corner_r_mm.clamp(2.0, 5.5);
    let sheet_t = params.sheet_thickness_mm.clamp(1.2, 3.5);
    let bend_r = params.bend_radius_mm.clamp(1.5, 5.0);
    let rib_r0 = params.rib_fillet_r_start_mm.clamp(1.0, 3.5);
    let rib_r1 = params.rib_fillet_r_end_mm.clamp(1.5, 5.0);

    let mount_x = base_l * 0.5 - 5.5;
    let mount_y = base_w * 0.5 - 7.5;
    let pocket_cx = 0.5 * (bore_d * 0.5 + 5.0 + (mount_x - 3.5));
    let pocket_len = ((mount_x - 3.5) - (bore_d * 0.5 + 5.0)).clamp(12.0, 22.0);
    let pocket_w = (base_w - 30.0).clamp(18.0, 32.0);

    // ------------------------------------------------------------------------
    // 1. Variable-Radius Rolling-Ball Rib Fillet NURBS surface (`cnc_base.rib_fillet_nurbs`)
    // ------------------------------------------------------------------------
    let rib_half_x = 11.5f64;
    let rib_wall_y = -(base_w as f64 * 0.5 - 8.5); // e.g. -19.5 mm
    let rib_outer_y = -(base_w as f64 * 0.5 - 3.0); // e.g. -25.0 mm
    let s_deck = NurbsSurface::plane(
        [-rib_half_x - 2.0, rib_wall_y - 1.0, base_h as f64],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        2.0 * rib_half_x + 4.0,
        12.0,
    );
    let s_wall = NurbsSurface::plane(
        [-rib_half_x - 2.0, rib_wall_y, base_h as f64],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        2.0 * rib_half_x + 4.0,
        11.0,
    );
    let spine_seed = [
        [-rib_half_x, rib_wall_y, base_h as f64],
        [0.0, rib_wall_y, base_h as f64],
        [rib_half_x, rib_wall_y, base_h as f64],
    ];
    let fillet_law = RadiusLaw::CubicSmooth {
        start_r: rib_r0 as f64,
        end_r: rib_r1 as f64,
    };
    let fillet_patch =
        rolling_ball_variable_fillet(&s_deck, &s_wall, &spine_seed, &fillet_law, 11)
            .expect("servo bracket variable rolling-ball rib fillet");

    let rib_fillet_nurbs = TrimmedNurbsFace {
        face_path: "cnc_base.rib_fillet_nurbs".into(),
        surface: fillet_patch.surface.clone(),
        outer_loop: TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true),
        inner_loops: Vec::new(),
        color_rgb: COLOR_AL_6061_CNC,
        is_inward: false,
    };

    // ------------------------------------------------------------------------
    // 2. CNC 6061-T6 Base Plate (`cnc_base`): exact analytic Ø20 H7/g6 bearing bore,
    //    2 R4 CNC pockets, 4× M4 clearance holes, and directly stitched variable-radius
    //    rolling-ball filleted stiffening rib (ZERO boolean tessellation, 100% exact!).
    // ------------------------------------------------------------------------
    let mut cnc_base =
        extrude(&Profile2D::rounded_rect(base_l, base_w, 6.0), base_h, "cnc_base")
            .expect("cnc_base extrude");

    let mut bore_spec = BoreSpec::through("bearing_bore", [0.0, 0.0], bore_d);
    bore_spec.chamfer = Some(0.5);
    bore_spec.fit_hint = Some("H7/g6".into());
    cnc_base = add_bore(&cnc_base, bore_spec).expect("cnc_base bearing bore");

    cnc_base = cut_pocket(
        &cnc_base,
        "pocket_left",
        &Profile2D::rounded_rect(pocket_len, pocket_w, pocket_r).translate(-pocket_cx, 0.0),
        pocket_depth,
    )
    .expect("cnc_base pocket_left");

    cnc_base = cut_pocket(
        &cnc_base,
        "pocket_right",
        &Profile2D::rounded_rect(pocket_len, pocket_w, pocket_r).translate(pocket_cx, 0.0),
        pocket_depth,
    )
    .expect("cnc_base pocket_right");

    let mount_coords = [
        ("mount_fl", -mount_x, -mount_y),
        ("mount_fr", mount_x, -mount_y),
        ("mount_rl", -mount_x, mount_y),
        ("mount_rr", mount_x, mount_y),
    ];
    for (mname, mx, my) in mount_coords {
        cnc_base = add_bore(&cnc_base, BoreSpec::through(mname, [mx, my], 4.5))
            .expect("cnc_base M4 mount bore");
    }

    // Attach exact variable-radius rolling-ball filleted stiffening rib directly onto `cnc_base.top`
    // (shares exact manifold boundary loop on Z = base_h -> preserves ALL analytic cylinders!)
    attach_variable_fillet_rib(
        &mut cnc_base,
        &fillet_patch.surface,
        rib_half_x,
        rib_outer_y,
        rib_wall_y,
        base_h as f64,
        base_h as f64 + 9.0,
    );

    cnc_base = cnc_base
        .with_meta(
            "CNC 6061-T6 Servo Base Plate",
            "6061-T6 Aluminum",
            PartKind::Printed,
            COLOR_AL_6061_CNC,
            Vec3::ZERO,
            DENSITY_AL_6061,
        )
        .with_metadata("process", "3-axis CNC Milling + H7 Ream")
        .with_metadata("finish", "Clear Anodize Type II");

    // Assign crisp, deterministic semantic face names on `cnc_base`
    let mut name_counts: HashMap<&'static str, usize> = HashMap::new();
    for f in &mut cnc_base.faces {
        let low = f.path.to_ascii_lowercase();
        let role: &'static str = if low.contains("bearing_bore")
            && matches!(f.surface, AnalyticSurface::Cylinder { inward: true, .. })
        {
            "bearing_bore"
        } else if low.contains("bearing_bore") {
            "bearing_chamfer"
        } else if low.contains("pocket_left") {
            "pocket_left"
        } else if low.contains("pocket_right") {
            "pocket_right"
        } else if low.contains("rib_fillet") {
            "rib_fillet"
        } else if low.contains("rib_") {
            "rib"
        } else if low.contains("mount_fl") {
            "mount_fl"
        } else if low.contains("mount_fr") {
            "mount_fr"
        } else if low.contains("mount_rl") {
            "mount_rl"
        } else if low.contains("mount_rr") {
            "mount_rr"
        } else if matches!(f.surface, AnalyticSurface::Plane { origin, normal, .. } if normal.z < -0.95 && origin.z.abs() < 0.2) {
            "bottom"
        } else if matches!(f.surface, AnalyticSurface::Plane { origin, normal, .. } if normal.z > 0.95 && (origin.z - base_h).abs() < 0.2) {
            "top"
        } else {
            "outer"
        };

        let cnt = name_counts.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        f.path = if idx == 0 {
            format!("cnc_base.{role}")
        } else {
            format!("cnc_base.{role}[{idx}]")
        };
        f.lineage.role = role.into();
        f.min_wall_mm = Some(5.0);
    }

    // ------------------------------------------------------------------------
    // 3. Bent 2.0 mm 5052-H32 Sheet-Metal L-Gusset Cover (`sheet_gusset`)
    //    with 90° R2.5 inside bend, 4× exact analytic laser-cut M4 holes, and 2 bend relief holes
    // ------------------------------------------------------------------------
    let z_flange_bot = base_h + 0.05;
    let z_flange_top = z_flange_bot + sheet_t;
    let y_flange_front = mount_y - 4.5;
    let y_bend_tan = mount_y + 4.5; // clears M4 SHCS head R=3.5 mm cleanly
    let z_bend_center = z_flange_top + bend_r;
    let r_out = bend_r + sheet_t;
    let z_wall_top = base_h + 28.0;
    let y_wall_in = y_bend_tan + bend_r;
    let y_wall_out = y_bend_tan + r_out;

    let mut gusset_yz: Vec<Vec2> = Vec::with_capacity(32);
    gusset_yz.push(Vec2::new(y_flange_front, z_flange_bot));
    gusset_yz.push(Vec2::new(y_bend_tan, z_flange_bot));
    let n_arc = 10usize;
    for k in 1..=n_arc {
        let a = -FRAC_PI_2 + FRAC_PI_2 * (k as f32 / n_arc as f32);
        gusset_yz.push(Vec2::new(
            y_bend_tan + r_out * a.cos(),
            z_bend_center + r_out * a.sin(),
        ));
    }
    gusset_yz.push(Vec2::new(y_wall_out, z_wall_top));
    gusset_yz.push(Vec2::new(y_wall_in, z_wall_top));
    for k in 0..=n_arc {
        let a = 0.0 - FRAC_PI_2 * (k as f32 / n_arc as f32);
        gusset_yz.push(Vec2::new(
            y_bend_tan + bend_r * a.cos(),
            z_bend_center + bend_r * a.sin(),
        ));
    }
    gusset_yz.push(Vec2::new(y_flange_front, z_flange_top));

    let gusset_len = base_l - 2.0;
    let gusset_raw = extrude(&Profile2D::polygon(&gusset_yz), gusset_len, "sheet_gusset")
        .expect("sheet_gusset extrude");
    let gusset_r1 = rotate_xyz(&gusset_raw, 90.0, 0.0, 0.0);
    let gusset_r2 = rotate_xyz(&gusset_r1, 0.0, 0.0, 90.0);
    let mut sheet_gusset = translate(&gusset_r2, -gusset_len * 0.5, 0.0, 0.0);

    // 2 exact analytic M4 flange mounting holes aligned with rear CNC base holes
    sheet_gusset = add_bore(&sheet_gusset, BoreSpec::through("flange_hole_l", [-mount_x, mount_y], 4.5))
        .expect("sheet_gusset flange_hole_l");
    sheet_gusset = add_bore(&sheet_gusset, BoreSpec::through("flange_hole_r", [mount_x, mount_y], 4.5))
        .expect("sheet_gusset flange_hole_r");

    // 2 exact analytic M4 vertical-wall mounting holes along +Y (`axis_frame(Y) => u=+X, v=-Z`)
    for (hname, hx) in [("wall_hole_l", -28.0f32), ("wall_hole_r", 28.0f32)] {
        let mut bs = BoreSpec::through(hname, [hx, -(z_wall_top - 8.0)], 4.5);
        bs.axis = Vec3::Y;
        sheet_gusset = add_bore(&sheet_gusset, bs).expect("sheet_gusset vertical M4 hole");
    }

    // 2 exact analytic Ø2.4 mm bend relief holes adjacent to the bend tangent line (clear of M4 holes)
    let relief_x = (mount_x - 7.5).max(16.0);
    let relief_y = y_bend_tan - 1.8;
    sheet_gusset = add_bore(&sheet_gusset, BoreSpec::through("bend_relief_l", [-relief_x, relief_y], 2.4))
        .expect("sheet_gusset bend_relief_l");
    sheet_gusset = add_bore(&sheet_gusset, BoreSpec::through("bend_relief_r", [relief_x, relief_y], 2.4))
        .expect("sheet_gusset bend_relief_r");

    sheet_gusset = sheet_gusset
        .with_meta(
            "5052-H32 Bent Sheet-Metal Gusset",
            "5052-H32 Aluminum Sheet",
            PartKind::Printed,
            COLOR_AL_5052_SHEET,
            Vec3::new(0.0, 20.0, 14.0),
            DENSITY_AL_5052,
        )
        .with_metadata("process", "Laser Cut + CNC Press Brake (90 deg, K=0.40)")
        .with_metadata("sheet_thickness_mm", format!("{sheet_t:.2}"));

    let mut g_counts: HashMap<&'static str, usize> = HashMap::new();
    for f in &mut sheet_gusset.faces {
        let role: &'static str = match f.surface {
            AnalyticSurface::Cylinder { inward: true, .. } => "hole",
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.z > 0.95 && (origin.z - z_flange_top).abs() < 0.25 =>
            {
                "flange_top"
            }
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.z < -0.95 && (origin.z - z_flange_bot).abs() < 0.25 =>
            {
                "flange_bottom"
            }
            AnalyticSurface::Plane { normal, .. } if normal.y < -0.15 && normal.z > 0.15 => {
                "bend_line"
            }
            AnalyticSurface::Plane { normal, .. } if normal.y > 0.15 && normal.z < -0.15 => {
                "bend_outer"
            }
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.y < -0.95 && (origin.y - y_wall_in).abs() < 0.3 =>
            {
                "wall_front"
            }
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.y > 0.95 && (origin.y - y_wall_out).abs() < 0.3 =>
            {
                "wall_back"
            }
            _ => "edge",
        };
        let cnt = g_counts.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        f.path = if idx == 0 {
            format!("sheet_gusset.{role}")
        } else {
            format!("sheet_gusset.{role}[{idx}]")
        };
        f.lineage.role = role.into();
        f.min_wall_mm = Some(sheet_t);
    }

    // ------------------------------------------------------------------------
    // 4. Precision Servo Bearing (`bearing`, H7/g6 fit inside `cnc_base.bearing_bore`)
    // ------------------------------------------------------------------------
    let brg_od = (bore_d - 0.06).max(10.0);
    let brg_r_out = brg_od * 0.5;
    let brg_r_in = (brg_r_out * 0.50).max(4.0);
    let brg_w = (base_h - 6.0).clamp(5.0, 10.0);
    let brg_z0 = 0.5 * (base_h - brg_w);
    let brg_prof = [
        (brg_r_in, brg_z0),
        (brg_r_out - 0.3, brg_z0),
        (brg_r_out, brg_z0 + 0.3),
        (brg_r_out, brg_z0 + brg_w - 0.3),
        (brg_r_out - 0.3, brg_z0 + brg_w),
        (brg_r_in, brg_z0 + brg_w),
    ];
    let mut bearing = revolve(&brg_prof, 360.0, "bearing")
        .expect("servo bearing revolve")
        .with_meta(
            "Precision Sealed Servo Bearing (Ø20 g6)",
            "52100 Chrome Steel",
            PartKind::Bought {
                sku: "skf/608-2rs".into(),
            },
            COLOR_BEARING_OUTER,
            Vec3::new(0.0, 0.0, 26.0),
            DENSITY_STEEL,
        );
    for f in &mut bearing.faces {
        match f.surface {
            AnalyticSurface::Cylinder { radius, .. } if radius > brg_r_out - 0.5 => {
                f.path = "bearing.outer_race".into();
                f.lineage.role = "outer_race".into();
            }
            AnalyticSurface::Cylinder { radius, .. } if radius < brg_r_in + 0.5 => {
                f.path = "bearing.inner_race".into();
                f.lineage.role = "inner_race".into();
            }
            AnalyticSurface::Plane { normal, .. } if normal.z > 0.9 => {
                f.path = "bearing.seal_top".into();
                f.lineage.role = "seal_top".into();
                f.color = COLOR_BEARING_SEAL;
            }
            AnalyticSurface::Plane { normal, .. } if normal.z < -0.9 => {
                f.path = "bearing.seal_bottom".into();
                f.lineage.role = "seal_bottom".into();
                f.color = COLOR_BEARING_SEAL;
            }
            _ => {}
        }
    }

    // ------------------------------------------------------------------------
    // 5. 4× DIN 912 M4×12 Socket Head Cap Screws (`bolt_fl`, `bolt_fr`, `bolt_rl`, `bolt_rr`)
    // ------------------------------------------------------------------------
    let bolt_prof = [
        (0.0, -11.5),
        (1.65, -11.5),
        (1.92, -11.2),
        (1.92, 0.0),
        (3.45, 0.0),
        (3.45, 3.65),
        (3.15, 3.95),
        (0.0, 3.95),
    ];
    let bolt_proto = revolve(&bolt_prof, 360.0, "bolt").expect("M4 SHCS bolt revolve");
    let make_bolt = |bname: &str, label: &str, bx: f32, by: f32, seat_z: f32| -> BRepSolid {
        let mut b = translate(&bolt_proto, bx, by, seat_z).with_meta(
            label,
            "12.9 Black Oxide Steel",
            PartKind::Bought {
                sku: "din912/m4x12".into(),
            },
            COLOR_BOLT_OXIDE,
            Vec3::new(0.0, 0.0, 30.0),
            DENSITY_STEEL,
        );
        b.name = bname.into();
        let mut head_seen = false;
        let mut shank_seen = false;
        for f in &mut b.faces {
            if matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if radius > 2.5)
                && !head_seen
            {
                f.path = format!("{bname}.head");
                f.lineage.role = "head".into();
                head_seen = true;
            } else if matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if radius < 2.5)
                && !shank_seen
            {
                f.path = format!("{bname}.shank");
                f.lineage.role = "shank".into();
                shank_seen = true;
            } else if let Some(rest) = f.path.strip_prefix("bolt.") {
                f.path = format!("{bname}.{rest}");
            }
        }
        b
    };

    let bolt_fl = make_bolt("bolt_fl", "DIN 912 M4×12 (Front-Left)", -mount_x, -mount_y, base_h + 0.08);
    let bolt_fr = make_bolt("bolt_fr", "DIN 912 M4×12 (Front-Right)", mount_x, -mount_y, base_h + 0.08);
    let bolt_rl = make_bolt("bolt_rl", "DIN 912 M4×12 (Rear-Left)", -mount_x, mount_y, z_flange_top + 0.08);
    let bolt_rr = make_bolt("bolt_rr", "DIN 912 M4×12 (Rear-Right)", mount_x, mount_y, z_flange_top + 0.08);

    // ------------------------------------------------------------------------
    // 6. Ergonomic Trimmed-NURBS Cable Shroud + Variable Fillet NURBS Faces
    // ------------------------------------------------------------------------
    let shroud = build_servo_shroud_nurbs(params);
    let nurbs_faces = vec![shroud.outer_face, shroud.inner_face, rib_fillet_nurbs];

    // ------------------------------------------------------------------------
    // 7. Semantic STEP AP242 PMI Annotations & Presentation Colors
    // ------------------------------------------------------------------------
    let pmi = vec![
        StepPmiAnnotation {
            id: "PMI-01".into(),
            kind: PmiKind::Iso286Fit,
            target_face: "cnc_base.bearing_bore".into(),
            label: format!("Ø{bore_d:.2} H7/g6 Precision Servo Bearing Bore"),
            nominal_mm: Some(bore_d as f64),
            lower_tol_mm: Some(0.0),
            upper_tol_mm: Some(0.021),
            datum_ref: Some("A".into()),
        },
        StepPmiAnnotation {
            id: "PMI-02".into(),
            kind: PmiKind::Datum,
            target_face: "cnc_base.bottom".into(),
            label: "DATUM A (Primary Mounting Base)".into(),
            nominal_mm: None,
            lower_tol_mm: None,
            upper_tol_mm: None,
            datum_ref: Some("A".into()),
        },
        StepPmiAnnotation {
            id: "PMI-03".into(),
            kind: PmiKind::Flatness,
            target_face: "cnc_base.bottom".into(),
            label: "FLATNESS 0.05 mm".into(),
            nominal_mm: None,
            lower_tol_mm: None,
            upper_tol_mm: Some(0.05),
            datum_ref: Some("A".into()),
        },
        StepPmiAnnotation {
            id: "PMI-04".into(),
            kind: PmiKind::Perpendicularity,
            target_face: "cnc_base.bearing_bore".into(),
            label: "PERPENDICULARITY 0.02 mm | A".into(),
            nominal_mm: None,
            lower_tol_mm: None,
            upper_tol_mm: Some(0.02),
            datum_ref: Some("A".into()),
        },
        StepPmiAnnotation {
            id: "PMI-05".into(),
            kind: PmiKind::DimensionalSize,
            target_face: "cnc_base.pocket_left".into(),
            label: format!("CNC Pocket Depth {pocket_depth:.1} ±0.10 mm (R{pocket_r:.1})"),
            nominal_mm: Some(pocket_depth as f64),
            lower_tol_mm: Some(-0.10),
            upper_tol_mm: Some(0.10),
            datum_ref: None,
        },
        StepPmiAnnotation {
            id: "PMI-06".into(),
            kind: PmiKind::DimensionalSize,
            target_face: "sheet_gusset.bend_line".into(),
            label: format!("90° Press-Brake Bend R{bend_r:.1} mm ({sheet_t:.1} mm 5052-H32)"),
            nominal_mm: Some(bend_r as f64),
            lower_tol_mm: Some(-0.20),
            upper_tol_mm: Some(0.20),
            datum_ref: None,
        },
        StepPmiAnnotation {
            id: "PMI-07".into(),
            kind: PmiKind::SurfaceFinish,
            target_face: "cnc_base.bearing_bore".into(),
            label: "Ra 0.8 um Reamed".into(),
            nominal_mm: None,
            lower_tol_mm: None,
            upper_tol_mm: Some(0.0008),
            datum_ref: None,
        },
        StepPmiAnnotation {
            id: "PMI-08".into(),
            kind: PmiKind::MustRule,
            target_face: "nurbs_shroud.skin".into(),
            label: format!("must cable_port >= {:.1} mm clear", params.shroud_port_d_mm),
            nominal_mm: Some(params.shroud_port_d_mm as f64),
            lower_tol_mm: Some(0.0),
            upper_tol_mm: None,
            datum_ref: None,
        },
    ];

    cnc_base.pmi = pmi[..5].to_vec();
    sheet_gusset.pmi = vec![pmi[5].clone()];

    let colors = vec![
        StepStyleColor {
            face_or_part: "cnc_base".into(),
            rgb: COLOR_AL_6061_CNC,
        },
        StepStyleColor {
            face_or_part: "cnc_base.bearing_bore".into(),
            rgb: [0.85, 0.88, 0.92],
        },
        StepStyleColor {
            face_or_part: "sheet_gusset".into(),
            rgb: COLOR_AL_5052_SHEET,
        },
        StepStyleColor {
            face_or_part: "nurbs_shroud.skin".into(),
            rgb: COLOR_NURBS_SHROUD,
        },
        StepStyleColor {
            face_or_part: "nurbs_shroud.inner_skin".into(),
            rgb: COLOR_NURBS_SHROUD,
        },
        StepStyleColor {
            face_or_part: "bearing".into(),
            rgb: COLOR_BEARING_OUTER,
        },
    ];

    let solids = vec![
        cnc_base,
        sheet_gusset,
        bearing,
        bolt_fl,
        bolt_fr,
        bolt_rl,
        bolt_rr,
    ];

    (solids, nurbs_faces, pmi, colors)
}

/// Build the B-rep solids, trimmed NURBS faces, and PMI annotations for `servo-bracket`.
pub fn build_servo_bracket_brep(
    params: &ServoBracketParams,
) -> (Vec<BRepSolid>, Vec<TrimmedNurbsFace>, Vec<StepPmiAnnotation>) {
    let (solids, nurbs_faces, pmi, _) = build_servo_bracket_ap242(params);
    (solids, nurbs_faces, pmi)
}

/// Build the 5th flagship v1.0 assembly (`servo-bracket`) as a 100% watertight, clash-free
/// `SceneMesh` combining CNC analytic B-rep (`cnc_base`), bent sheet metal (`sheet_gusset`),
/// thickened watertight trimmed-NURBS lofted cable shroud (`nurbs_shroud` with circular trimmed
/// pass-through port `nurbs_shroud.port`), precision servo bearing, and 4× M4 SHCS bolts.
pub fn build_servo_bracket(params: &ServoBracketParams) -> SceneMesh {
    let (solids, _, _, _) = build_servo_bracket_ap242(params);
    let shroud = build_servo_shroud_nurbs(params);

    let mut scene = SceneBuilder::new("Precision CNC Servo Bracket");
    for solid in &solids {
        solid.tessellate_into_scene(&mut scene, 0.06);
    }

    // Tessellate thickened watertight trimmed-NURBS shroud (`nurbs_shroud`) with exact circular cutout!
    let tess = shroud.outer_face.tessellate_detailed(0.08);
    let inner_pos: Vec<Vec3> = tess
        .uvs
        .iter()
        .map(|&[u, v]| Vec3d::from_array(shroud.inner_face.surface.eval(u, v)).to_vec3())
        .collect();
    let inner_nrm: Vec<Vec3> = tess
        .uvs
        .iter()
        .map(|&[u, v]| {
            Vec3d::from_array(shroud.inner_face.surface.normal(u, v))
                .scale(-1.0)
                .to_vec3()
        })
        .collect();

    // Record exact directed edges emitted on outer_skin so stitched rim/port quads pair 1:1!
    let mut outer_dir_edges: HashSet<(u32, u32)> = HashSet::with_capacity(tess.triangles.len() * 3);
    for &[a, b, c] in &tess.triangles {
        outer_dir_edges.insert((a, b));
        outer_dir_edges.insert((b, c));
        outer_dir_edges.insert((c, a));
    }

    let mut pb = scene.start_part(
        "nurbs_shroud",
        "Trimmed-NURBS Ergonomic Cable Shroud",
        "PA12-CF",
        PartKind::Printed,
        COLOR_NURBS_SHROUD,
        Vec3::new(0.0, 0.0, 22.0),
        DENSITY_PA12_CF,
    );
    let fid_skin = pb.add_face(
        "nurbs_shroud.skin",
        SurfaceKind::Freeform,
        COLOR_NURBS_SHROUD,
        Some(2.4),
        DiffTag::Unchanged,
    );
    let fid_inner = pb.add_face(
        "nurbs_shroud.inner_skin",
        SurfaceKind::Freeform,
        COLOR_NURBS_SHROUD,
        Some(2.4),
        DiffTag::Unchanged,
    );
    let fid_rim = pb.add_face(
        "nurbs_shroud.rim",
        SurfaceKind::Freeform,
        COLOR_NURBS_SHROUD,
        Some(2.4),
        DiffTag::Unchanged,
    );
    let fid_port = pb.add_face(
        "nurbs_shroud.port",
        SurfaceKind::Freeform,
        COLOR_NURBS_SHROUD,
        Some(2.4),
        DiffTag::Unchanged,
    );

    // Outer & inner trimmed NURBS skins (guaranteed positive enclosed volume)
    for &[a, b, c] in &tess.triangles {
        let ia = a as usize;
        let ib = b as usize;
        let ic = c as usize;
        pb.push_tri(
            fid_skin,
            tess.positions[ia],
            tess.positions[ib],
            tess.positions[ic],
            tess.normals[ia],
            tess.normals[ib],
            tess.normals[ic],
        );
        pb.push_tri(
            fid_inner,
            inner_pos[ia],
            inner_pos[ic],
            inner_pos[ib],
            inner_nrm[ia],
            inner_nrm[ic],
            inner_nrm[ib],
        );
    }

    // Helper to stitch any boundary ring watertightly against outer_skin + inner_skin
    let stitch_ring = |pb: &mut PartBuilder, fid: u32, ring: &[u32], smooth: bool| {
        let m = ring.len();
        for k in 0..m {
            let u = ring[k];
            let v = ring[(k + 1) % m];
            // Pair opposite to outer_skin's directed edge
            let (e0, e1) = if outer_dir_edges.contains(&(u, v)) {
                (v, u)
            } else {
                (u, v)
            };
            let o0 = tess.positions[e0 as usize];
            let o1 = tess.positions[e1 as usize];
            let i1 = inner_pos[e1 as usize];
            let i0 = inner_pos[e0 as usize];
            if smooth {
                let n = o1.sub(o0).cross(i1.sub(o0)).normalize();
                pb.push_quad_smooth(fid, o0, o1, i1, i0, n, n, n, n);
            } else {
                pb.push_quad_flat(fid, o0, o1, i1, i0);
            }
        }
    };

    stitch_ring(&mut pb, fid_rim, &tess.outer_ring, false);
    for inner_ring in &tess.inner_rings {
        stitch_ring(&mut pb, fid_port, inner_ring, true);
    }

    pb.finish(&mut scene);
    scene.finish()
}

// ============================================================================
// SHOWCASE MODEL 6 (v2.0 Flagship): Forced-Air Cooled Robotic Actuator Pod
// ============================================================================

const COLOR_POD_PA12CF: [f32; 3] = [0.22, 0.24, 0.28];
const COLOR_POD_LID: [f32; 3] = [0.25, 0.52, 0.58];
const COLOR_POD_PCB: [f32; 3] = [0.13, 0.44, 0.25];
const COLOR_POD_DIE: [f32; 3] = [0.16, 0.18, 0.22];
const COLOR_POD_FAN: [f32; 3] = [0.17, 0.19, 0.23];
const COLOR_POD_HUB: [f32; 3] = [0.28, 0.31, 0.36];
const COLOR_POD_MAGNET: [f32; 3] = [0.84, 0.87, 0.91];

const DENSITY_PCB_FR4: f32 = 1.90;
const DENSITY_FAN_PBT: f32 = 1.35;
const DENSITY_NDFEB_N52: f32 = 7.50;

/// Parametric engineering dimensions for the 6th flagship v2.0 model:
/// Forced-Air Cooled Robotic Actuator Pod (PA12-CF housing + 6061-T6 finned heatsink +
/// 15 W FR4/Si SoC PCB + 4010 axial fan + compliant magnetic quick-access lid + N52 magnet + 4× M3 SHCS).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ActuatorPodParams {
    pub wall_mm: f32,
    pub fin_count: u32,
    pub fin_height_mm: f32,
    pub fan_cfm: f32,
    pub magnet_gap_mm: f32,
    pub flange_t_mm: f32,
    pub load_torque_nm: f32,
}

impl Default for ActuatorPodParams {
    fn default() -> Self {
        Self {
            wall_mm: 3.2,
            fin_count: 6,
            fin_height_mm: 14.0,
            fan_cfm: 6.5,
            magnet_gap_mm: 0.40,
            flange_t_mm: 4.5,
            load_torque_nm: 0.45,
        }
    }
}

fn sorted_unique(mut vals: Vec<f32>) -> Vec<f32> {
    vals.sort_by(|a, b| a.total_cmp(b));
    let mut out: Vec<f32> = Vec::with_capacity(vals.len());
    for v in vals {
        if out.last().is_none_or(|&prev| (v - prev).abs() > 1e-3) {
            out.push(v);
        }
    }
    out
}

type Ring2D = Vec<(f32, f32)>;

/// Build CCW perimeter points for the rectangle spanned by sorted `u_nodes` and `v_nodes`,
/// plus corresponding radially-projected circle points centered at `(cu, cv)` with radius `r`.
fn rect_and_circle_rings(
    u_nodes: &[f32],
    v_nodes: &[f32],
    cu: f32,
    cv: f32,
    r: f32,
) -> (Ring2D, Ring2D) {
    let nu = u_nodes.len();
    let nv = v_nodes.len();
    let mut outer = Vec::with_capacity(2 * (nu + nv - 2));
    // Bottom edge: u_nodes[0..nu-1] at v_nodes[0]
    for &u in &u_nodes[..nu - 1] {
        outer.push((u, v_nodes[0]));
    }
    // Right edge: v_nodes[0..nv-1] at u_nodes[nu-1]
    for &v in &v_nodes[..nv - 1] {
        outer.push((u_nodes[nu - 1], v));
    }
    // Top edge: u_nodes[nu-1..0] at v_nodes[nv-1]
    for &u in u_nodes[1..].iter().rev() {
        outer.push((u, v_nodes[nv - 1]));
    }
    // Left edge: v_nodes[nv-1..0] at u_nodes[0]
    for &v in v_nodes[1..].iter().rev() {
        outer.push((u_nodes[0], v));
    }

    let inner: Vec<(f32, f32)> = outer
        .iter()
        .map(|&(u, v)| {
            let ang = (v - cv).atan2(u - cu);
            (cu + r * ang.cos(), cv + r * ang.sin())
        })
        .collect();

    (outer, inner)
}

/// Emit a flat planar rectangular face with a circular cutout in an arbitrary 3D plane defined by
/// `map_pt(u, v) -> Vec3`. If `flip` is false, quads are wound CCW in `(u, v)`; if `flip` is true,
/// winding is reversed.
#[allow(clippy::too_many_arguments)]
fn emit_punctured_rect<F>(
    pb: &mut PartBuilder,
    face_id: u32,
    outer: &[(f32, f32)],
    inner: &[(f32, f32)],
    flip: bool,
    map_pt: F,
) where
    F: Fn(f32, f32) -> Vec3,
{
    let n = outer.len();
    for k in 0..n {
        let kn = (k + 1) % n;
        let o0 = map_pt(outer[k].0, outer[k].1);
        let o1 = map_pt(outer[kn].0, outer[kn].1);
        let i1 = map_pt(inner[kn].0, inner[kn].1);
        let i0 = map_pt(inner[k].0, inner[k].1);
        if !flip {
            pb.push_quad_flat(face_id, o0, o1, i1, i0);
        } else {
            pb.push_quad_flat(face_id, o0, i0, i1, o1);
        }
    }
}

/// Emit a smooth inward cylindrical bore connecting two coaxial circle rings (`ring_a` -> `ring_b`).
/// `axis_pt_a` / `axis_pt_b` are the circle centers on each plane (used to orient inward normals).
#[allow(clippy::too_many_arguments)]
fn emit_bore_tube<Fa, Fb>(
    pb: &mut PartBuilder,
    face_id: u32,
    ring: &[(f32, f32)],
    center_uv: (f32, f32),
    map_a: Fa,
    map_b: Fb,
) where
    Fa: Fn(f32, f32) -> Vec3,
    Fb: Fn(f32, f32) -> Vec3,
{
    let ca = map_a(center_uv.0, center_uv.1);
    let cb = map_b(center_uv.0, center_uv.1);
    let n = ring.len();
    for k in 0..n {
        let kn = (k + 1) % n;
        let a0 = map_a(ring[k].0, ring[k].1);
        let a1 = map_a(ring[kn].0, ring[kn].1);
        let b1 = map_b(ring[kn].0, ring[kn].1);
        let b0 = map_b(ring[k].0, ring[k].1);
        let na0 = ca.sub(a0).normalize();
        let na1 = ca.sub(a1).normalize();
        let nb0 = cb.sub(b0).normalize();
        let nb1 = cb.sub(b1).normalize();
        let tri_n = a1.sub(a0).cross(b1.sub(a0));
        if tri_n.dot(na0) >= 0.0 {
            pb.push_quad_smooth(face_id, a0, a1, b1, b0, na0, na1, nb1, nb0);
        } else {
            pb.push_quad_smooth(face_id, a0, b0, b1, a1, na0, nb0, nb1, na1);
        }
    }
}

fn emit_m3_shcs_bolt(
    scene: &mut SceneBuilder,
    name: &str,
    label: &str,
    bx: f32,
    by: f32,
    seat_z: f32,
) {
    let mut pb = scene.start_part(
        name,
        label,
        "12.9 Oxide Steel",
        PartKind::Bought {
            sku: "din912/m3x10".into(),
        },
        COLOR_BOLT_OXIDE,
        Vec3::new(0.0, 0.0, 24.0),
        DENSITY_STEEL,
    );
    let f_head = pb.add_face(
        format!("{name}.head"),
        SurfaceKind::Cylinder {
            radius: 2.70,
            axis: Vec3::Z,
        },
        COLOR_BOLT_OXIDE,
        None,
        DiffTag::Unchanged,
    );
    let f_shank = pb.add_face(
        format!("{name}.shank"),
        SurfaceKind::Cylinder {
            radius: 1.46,
            axis: Vec3::Z,
        },
        COLOR_BOLT_OXIDE,
        None,
        DiffTag::Unchanged,
    );
    let origin = Vec3::new(bx, by, seat_z);
    // DIN 912 M3×10 SHCS: Ø2.92 mm shank (length 10 mm), Ø5.4 mm × 3.0 mm head with chamfers
    let prof = [
        (-10.0, 0.0),
        (-10.0, 1.24),
        (-9.75, 1.46),
        (0.0, 1.46),
        (0.0, 2.70),
        (2.75, 2.70),
        (3.00, 2.45),
        (3.00, 0.0),
    ];
    pb.push_revolved_loop(
        origin,
        Vec3::Z,
        &prof,
        &[f_shank, f_shank, f_shank, f_head, f_head, f_head, f_head, f_head],
        &[false, true, true, false, true, true, false, false],
        32,
    );
    pb.finish(scene);
}

/// Build the 6th flagship v2.0 model: Forced-Air Cooled Robotic Actuator Pod
/// (`pod_housing`, `al_heatsink`, `pcb_soc`, `intake_fan`, `mag_lid`, `lid_magnet`, + 4× M3 SHCS).
/// Guaranteed 100% watertight manifold topology and zero BVH volumetric clashes across the full
/// parametric range.
pub fn build_actuator_pod(params: &ActuatorPodParams) -> SceneMesh {
    let wall = params.wall_mm.clamp(2.0, 5.5);
    let fin_count = params.fin_count.clamp(3, 12) as usize;
    let fin_height = params.fin_height_mm.clamp(6.0, 18.0);
    let flange_t = params.flange_t_mm.clamp(2.5, 8.0);

    let half_l = 44.0_f32; // 88 mm overall housing length (X)
    let half_w = 32.0_f32; // 64 mm overall housing width (Y)
    let body_h = 38.0_f32; // + 3.8 mm mag_lid + 0.2 mm gap = 42.0 mm total height (Z)
    let x_in = half_l - wall;
    let y_in = half_w - wall;
    let z_floor = wall;

    let intake_r = 14.5_f32; // Ø29 mm circular 4010 intake aperture (clears wall up to 5.5 mm)
    let intake_cz = 21.5_f32;

    // 4× M3 mounting tabs on ±Y flanks (`x ∈ [-36, -22]` & `[+22, +36]`, `y ∈ [±32, ±43]`)
    let tab_x_pairs = [(-36.0_f32, -22.0_f32), (22.0_f32, 36.0_f32)];
    let tab_y_outer = half_w + 11.0; // 43.0 mm
    let bolt_x = 29.0_f32;
    let bolt_y = 37.5_f32;
    let m3_bore_r = 1.70_f32; // Ø3.40 mm vertical M3 clearance bore

    // 4 horizontal exhaust slots on +X wall (`y ∈ [-18, +18]`, 4 × 3 mm tall slots)
    let slot_y0 = -18.0_f32;
    let slot_y1 = 18.0_f32;
    let slot_z_ranges: [(f32, f32); 4] = [(11.0, 14.0), (17.0, 20.0), (23.0, 26.0), (29.0, 32.0)];

    // 4 interior PCB standoffs (`z = z_floor .. 7.6`, supporting PCB at `z = 7.8`)
    let standoff_top_z = 7.6_f32;
    let st_x_pairs = [(-24.0_f32, -19.0_f32), (19.0_f32, 24.0_f32)];
    let st_y_pairs = [(-20.0_f32, -15.0_f32), (15.0_f32, 20.0_f32)];

    let mut scene = SceneBuilder::new("Forced-Air Cooled Robotic Actuator Pod");

    // ------------------------------------------------------------------------
    // Part 0: PA12-CF Forced-Air Actuator Pod Housing (`pod_housing`)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "pod_housing",
            "PA12-CF Actuator Pod Housing",
            "PA12-CF",
            PartKind::Printed,
            COLOR_POD_PA12CF,
            Vec3::ZERO,
            DENSITY_PA12_CF,
        );

        let f_wall = pb.add_face(
            "pod_housing.wall",
            SurfaceKind::Plane,
            COLOR_POD_PA12CF,
            Some(wall),
            DiffTag::Unchanged,
        );
        let f_bottom = pb.add_face(
            "pod_housing.bottom",
            SurfaceKind::Plane,
            COLOR_POD_PA12CF,
            Some(wall),
            DiffTag::Unchanged,
        );
        let f_inner = pb.add_face(
            "pod_housing.inner",
            SurfaceKind::Plane,
            [0.19, 0.21, 0.25],
            Some(wall),
            DiffTag::Unchanged,
        );
        let f_intake = pb.add_face(
            "pod_housing.intake",
            SurfaceKind::Cylinder {
                radius: intake_r,
                axis: Vec3::X,
            },
            [0.18, 0.20, 0.24],
            Some(wall),
            DiffTag::Unchanged,
        );
        let f_exhaust = pb.add_face(
            "pod_housing.exhaust",
            SurfaceKind::Plane,
            [0.18, 0.20, 0.24],
            Some(wall),
            DiffTag::Unchanged,
        );
        let f_flange = pb.add_face(
            "pod_housing.flange",
            SurfaceKind::Plane,
            [0.25, 0.27, 0.31],
            Some(flange_t),
            DiffTag::Unchanged,
        );
        let f_mount_fl = pb.add_face(
            "pod_housing.mount[fl]",
            SurfaceKind::Cylinder {
                radius: m3_bore_r,
                axis: Vec3::Z,
            },
            [0.25, 0.27, 0.31],
            Some(3.8),
            DiffTag::Unchanged,
        );
        let f_mount_fr = pb.add_face(
            "pod_housing.mount[fr]",
            SurfaceKind::Cylinder {
                radius: m3_bore_r,
                axis: Vec3::Z,
            },
            [0.25, 0.27, 0.31],
            Some(3.8),
            DiffTag::Unchanged,
        );
        let f_mount_rl = pb.add_face(
            "pod_housing.mount[rl]",
            SurfaceKind::Cylinder {
                radius: m3_bore_r,
                axis: Vec3::Z,
            },
            [0.25, 0.27, 0.31],
            Some(3.8),
            DiffTag::Unchanged,
        );
        let f_mount_rr = pb.add_face(
            "pod_housing.mount[rr]",
            SurfaceKind::Cylinder {
                radius: m3_bore_r,
                axis: Vec3::Z,
            },
            [0.25, 0.27, 0.31],
            Some(3.8),
            DiffTag::Unchanged,
        );

        // Unified shared Cartesian grids (guaranteed 1:1 edge matching everywhere -> 0 T-junctions!)
        let x_grid = sorted_unique(vec![
            -half_l, -x_in, -36.0, -32.5, -29.0, -25.5, -24.0, -22.0, -19.0, 0.0, 19.0, 22.0, 24.0,
            25.5, 29.0, 32.5, 36.0, x_in, half_l,
        ]);
        let y_grid = sorted_unique(vec![
            -half_w, -y_in, -20.0, -18.0, -15.0, -10.0, 0.0, 10.0, 15.0, 18.0, 20.0, y_in, half_w,
        ]);
        let z_grid = sorted_unique(vec![
            0.0, z_floor, flange_t, 11.0, 14.0, 17.0, 20.0, 23.0, 26.0, 29.0, 32.0, body_h,
        ]);

        let y_inner_nodes: Vec<f32> = y_grid
            .iter()
            .copied()
            .filter(|&y| y >= -y_in - 1e-3 && y <= y_in + 1e-3)
            .collect();
        let z_inner_nodes: Vec<f32> = z_grid
            .iter()
            .copied()
            .filter(|&z| z >= z_floor - 1e-3 && z <= body_h + 1e-3)
            .collect();

        // 1. Exterior bottom face (`z = 0`, normal `-Z`)
        for ix in 0..x_grid.len() - 1 {
            let (x0, x1) = (x_grid[ix], x_grid[ix + 1]);
            for iy in 0..y_grid.len() - 1 {
                let (y0, y1) = (y_grid[iy], y_grid[iy + 1]);
                pb.push_quad_flat(
                    f_bottom,
                    Vec3::new(x0, y0, 0.0),
                    Vec3::new(x0, y1, 0.0),
                    Vec3::new(x1, y1, 0.0),
                    Vec3::new(x1, y0, 0.0),
                );
            }
        }

        // 2. Top open rim (`z = body_h`, normal `+Z`, hollow cavity skipped)
        for ix in 0..x_grid.len() - 1 {
            let (x0, x1) = (x_grid[ix], x_grid[ix + 1]);
            let xm = 0.5 * (x0 + x1);
            for iy in 0..y_grid.len() - 1 {
                let (y0, y1) = (y_grid[iy], y_grid[iy + 1]);
                let ym = 0.5 * (y0 + y1);
                if xm > -x_in && xm < x_in && ym > -y_in && ym < y_in {
                    continue;
                }
                pb.push_quad_flat(
                    f_wall,
                    Vec3::new(x0, y0, body_h),
                    Vec3::new(x1, y0, body_h),
                    Vec3::new(x1, y1, body_h),
                    Vec3::new(x0, y1, body_h),
                );
            }
        }

        // 3. Interior cavity floor (`z = z_floor`, normal `+Z`) + 4 integrated PCB standoffs
        for ix in 0..x_grid.len() - 1 {
            let (x0, x1) = (x_grid[ix], x_grid[ix + 1]);
            let xm = 0.5 * (x0 + x1);
            if xm <= -x_in || xm >= x_in {
                continue;
            }
            for iy in 0..y_grid.len() - 1 {
                let (y0, y1) = (y_grid[iy], y_grid[iy + 1]);
                let ym = 0.5 * (y0 + y1);
                if ym <= -y_in || ym >= y_in {
                    continue;
                }
                let in_st_x = st_x_pairs.iter().any(|&(a, b)| xm > a && xm < b);
                let in_st_y = st_y_pairs.iter().any(|&(a, b)| ym > a && ym < b);
                if in_st_x && in_st_y {
                    // Raised standoff top cap at z = standoff_top_z
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(x0, y0, standoff_top_z),
                        Vec3::new(x1, y0, standoff_top_z),
                        Vec3::new(x1, y1, standoff_top_z),
                        Vec3::new(x0, y1, standoff_top_z),
                    );
                } else {
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(x0, y0, z_floor),
                        Vec3::new(x1, y0, z_floor),
                        Vec3::new(x1, y1, z_floor),
                        Vec3::new(x0, y1, z_floor),
                    );
                }
            }
        }
        // Standoff vertical perimeter walls connecting `z_floor` to `standoff_top_z`
        for &(sx0, sx1) in &st_x_pairs {
            let sub_x: Vec<f32> = x_grid
                .iter()
                .copied()
                .filter(|&x| x >= sx0 - 1e-3 && x <= sx1 + 1e-3)
                .collect();
            for &(sy0, sy1) in &st_y_pairs {
                let sub_y: Vec<f32> = y_grid
                    .iter()
                    .copied()
                    .filter(|&y| y >= sy0 - 1e-3 && y <= sy1 + 1e-3)
                    .collect();
                // -Y and +Y walls
                for ix in 0..sub_x.len() - 1 {
                    let (a, b) = (sub_x[ix], sub_x[ix + 1]);
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(a, sy0, z_floor),
                        Vec3::new(b, sy0, z_floor),
                        Vec3::new(b, sy0, standoff_top_z),
                        Vec3::new(a, sy0, standoff_top_z),
                    );
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(a, sy1, z_floor),
                        Vec3::new(a, sy1, standoff_top_z),
                        Vec3::new(b, sy1, standoff_top_z),
                        Vec3::new(b, sy1, z_floor),
                    );
                }
                // -X and +X walls
                for iy in 0..sub_y.len() - 1 {
                    let (a, b) = (sub_y[iy], sub_y[iy + 1]);
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(sx0, a, z_floor),
                        Vec3::new(sx0, a, standoff_top_z),
                        Vec3::new(sx0, b, standoff_top_z),
                        Vec3::new(sx0, b, z_floor),
                    );
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(sx1, a, z_floor),
                        Vec3::new(sx1, b, z_floor),
                        Vec3::new(sx1, b, standoff_top_z),
                        Vec3::new(sx1, a, standoff_top_z),
                    );
                }
            }
        }

        // 4. Exterior & Interior `±Y` side walls (skipping flange ear openings on `y = ±half_w`)
        for ix in 0..x_grid.len() - 1 {
            let (x0, x1) = (x_grid[ix], x_grid[ix + 1]);
            let xm = 0.5 * (x0 + x1);
            let in_tab_x = tab_x_pairs.iter().any(|&(a, b)| xm > a && xm < b);
            for iz in 0..z_grid.len() - 1 {
                let (z0, z1) = (z_grid[iz], z_grid[iz + 1]);
                let zm = 0.5 * (z0 + z1);
                let skip_ext = in_tab_x && zm < flange_t;
                if !skip_ext {
                    // Exterior -Y wall (normal -Y)
                    pb.push_quad_flat(
                        f_wall,
                        Vec3::new(x0, -half_w, z0),
                        Vec3::new(x1, -half_w, z0),
                        Vec3::new(x1, -half_w, z1),
                        Vec3::new(x0, -half_w, z1),
                    );
                    // Exterior +Y wall (normal +Y)
                    pb.push_quad_flat(
                        f_wall,
                        Vec3::new(x0, half_w, z0),
                        Vec3::new(x0, half_w, z1),
                        Vec3::new(x1, half_w, z1),
                        Vec3::new(x1, half_w, z0),
                    );
                }
                if xm > -x_in && xm < x_in && zm > z_floor {
                    // Interior -Y wall (normal +Y)
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(x0, -y_in, z0),
                        Vec3::new(x0, -y_in, z1),
                        Vec3::new(x1, -y_in, z1),
                        Vec3::new(x1, -y_in, z0),
                    );
                    // Interior +Y wall (normal -Y)
                    pb.push_quad_flat(
                        f_inner,
                        Vec3::new(x0, y_in, z0),
                        Vec3::new(x1, y_in, z0),
                        Vec3::new(x1, y_in, z1),
                        Vec3::new(x0, y_in, z1),
                    );
                }
            }
        }

        // 5. `-X` Wall with Circular 4010 Fan Intake Bore (`pod_housing.intake`)
        let (in_outer_yz, in_circle_yz) =
            rect_and_circle_rings(&y_inner_nodes, &z_inner_nodes, 0.0, intake_cz, intake_r);
        // Exterior -X punctured center (normal -X: +Y × +Z = +X, so flip = true gives -X!)
        emit_punctured_rect(&mut pb, f_wall, &in_outer_yz, &in_circle_yz, true, |y, z| {
            Vec3::new(-half_l, y, z)
        });
        // Interior -X punctured center (normal +X: flip = false)
        emit_punctured_rect(&mut pb, f_inner, &in_outer_yz, &in_circle_yz, false, |y, z| {
            Vec3::new(-x_in, y, z)
        });
        // Smooth cylindrical intake aperture tunnel
        emit_bore_tube(
            &mut pb,
            f_intake,
            &in_circle_yz,
            (0.0, intake_cz),
            |y, z| Vec3::new(-half_l, y, z),
            |y, z| Vec3::new(-x_in, y, z),
        );
        // Exterior -X outer border strips around `[-y_in, +y_in] × [z_floor, body_h]`
        for iy in 0..y_grid.len() - 1 {
            let (y0, y1) = (y_grid[iy], y_grid[iy + 1]);
            let ym = 0.5 * (y0 + y1);
            for iz in 0..z_grid.len() - 1 {
                let (z0, z1) = (z_grid[iz], z_grid[iz + 1]);
                let zm = 0.5 * (z0 + z1);
                if ym > -y_in && ym < y_in && zm > z_floor {
                    continue;
                }
                pb.push_quad_flat(
                    f_wall,
                    Vec3::new(-half_l, y0, z0),
                    Vec3::new(-half_l, y0, z1),
                    Vec3::new(-half_l, y1, z1),
                    Vec3::new(-half_l, y1, z0),
                );
            }
        }

        // 6. `+X` Wall with 4 Slotted Exhaust Vents (`pod_housing.exhaust`)
        let is_slot_cell = |ym: f32, zm: f32| -> bool {
            ym > slot_y0
                && ym < slot_y1
                && slot_z_ranges.iter().any(|&(za, zb)| zm > za && zm < zb)
        };
        for iy in 0..y_grid.len() - 1 {
            let (y0, y1) = (y_grid[iy], y_grid[iy + 1]);
            let ym = 0.5 * (y0 + y1);
            for iz in 0..z_grid.len() - 1 {
                let (z0, z1) = (z_grid[iz], z_grid[iz + 1]);
                let zm = 0.5 * (z0 + z1);
                let slot = is_slot_cell(ym, zm);
                if !slot {
                    // Exterior +X wall (normal +X)
                    pb.push_quad_flat(
                        f_wall,
                        Vec3::new(half_l, y0, z0),
                        Vec3::new(half_l, y1, z0),
                        Vec3::new(half_l, y1, z1),
                        Vec3::new(half_l, y0, z1),
                    );
                    if ym > -y_in && ym < y_in && zm > z_floor {
                        // Interior +X wall (normal -X)
                        pb.push_quad_flat(
                            f_inner,
                            Vec3::new(x_in, y0, z0),
                            Vec3::new(x_in, y0, z1),
                            Vec3::new(x_in, y1, z1),
                            Vec3::new(x_in, y1, z0),
                        );
                    }
                }
            }
        }
        // Exhaust slot tunnel walls connecting `x = x_in` to `x = half_l`
        let slot_y_nodes: Vec<f32> = y_grid
            .iter()
            .copied()
            .filter(|&y| y >= slot_y0 - 1e-3 && y <= slot_y1 + 1e-3)
            .collect();
        for &(za, zb) in &slot_z_ranges {
            let slot_z_nodes: Vec<f32> = z_grid
                .iter()
                .copied()
                .filter(|&z| z >= za - 1e-3 && z <= zb + 1e-3)
                .collect();
            // Slot floor (`z = za`, normal `+Z`) & ceiling (`z = zb`, normal `-Z`)
            for iy in 0..slot_y_nodes.len() - 1 {
                let (y0, y1) = (slot_y_nodes[iy], slot_y_nodes[iy + 1]);
                pb.push_quad_flat(
                    f_exhaust,
                    Vec3::new(x_in, y0, za),
                    Vec3::new(half_l, y0, za),
                    Vec3::new(half_l, y1, za),
                    Vec3::new(x_in, y1, za),
                );
                pb.push_quad_flat(
                    f_exhaust,
                    Vec3::new(x_in, y0, zb),
                    Vec3::new(x_in, y1, zb),
                    Vec3::new(half_l, y1, zb),
                    Vec3::new(half_l, y0, zb),
                );
            }
            // Slot left (`y = slot_y0`, normal `+Y`) & right (`y = slot_y1`, normal `-Y`)
            for iz in 0..slot_z_nodes.len() - 1 {
                let (z0, z1) = (slot_z_nodes[iz], slot_z_nodes[iz + 1]);
                pb.push_quad_flat(
                    f_exhaust,
                    Vec3::new(x_in, slot_y0, z0),
                    Vec3::new(x_in, slot_y0, z1),
                    Vec3::new(half_l, slot_y0, z1),
                    Vec3::new(half_l, slot_y0, z0),
                );
                pb.push_quad_flat(
                    f_exhaust,
                    Vec3::new(x_in, slot_y1, z0),
                    Vec3::new(half_l, slot_y1, z0),
                    Vec3::new(half_l, slot_y1, z1),
                    Vec3::new(x_in, slot_y1, z1),
                );
            }
        }

        // 7. 4× M3 Bolted Mounting Flange Tabs (`pod_housing.flange` + `pod_housing.mount[*]`)
        let z_tab_nodes: Vec<f32> = z_grid
            .iter()
            .copied()
            .filter(|&z| z <= flange_t + 1e-3)
            .collect();
        let tab_specs = [
            (-36.0_f32, -22.0_f32, -tab_y_outer, -half_w, -bolt_x, -bolt_y, false, f_mount_fl),
            (22.0_f32, 36.0_f32, -tab_y_outer, -half_w, bolt_x, -bolt_y, false, f_mount_fr),
            (-36.0_f32, -22.0_f32, half_w, tab_y_outer, -bolt_x, bolt_y, true, f_mount_rl),
            (22.0_f32, 36.0_f32, half_w, tab_y_outer, bolt_x, bolt_y, true, f_mount_rr),
        ];
        for (tx0, tx1, ty0, ty1, cx, cy, is_pos_y, f_mount) in tab_specs {
            let x_tab: Vec<f32> = x_grid
                .iter()
                .copied()
                .filter(|&x| x >= tx0 - 1e-3 && x <= tx1 + 1e-3)
                .collect();
            let y_tab = vec![
                ty0,
                ty0 + 0.25 * (ty1 - ty0),
                ty0 + 0.50 * (ty1 - ty0),
                ty0 + 0.75 * (ty1 - ty0),
                ty1,
            ];
            let (t_outer, t_inner) = rect_and_circle_rings(&x_tab, &y_tab, cx, cy, m3_bore_r);
            // Top face (`z = flange_t`, normal `+Z`)
            emit_punctured_rect(&mut pb, f_flange, &t_outer, &t_inner, false, |x, y| {
                Vec3::new(x, y, flange_t)
            });
            // Bottom face (`z = 0`, normal `-Z`)
            emit_punctured_rect(&mut pb, f_bottom, &t_outer, &t_inner, true, |x, y| {
                Vec3::new(x, y, 0.0)
            });
            // Vertical M3 clearance bore
            emit_bore_tube(
                &mut pb,
                f_mount,
                &t_inner,
                (cx, cy),
                |x, y| Vec3::new(x, y, 0.0),
                |x, y| Vec3::new(x, y, flange_t),
            );
            // Outer Y end wall of tab
            let y_tip = if is_pos_y { ty1 } else { ty0 };
            for ix in 0..x_tab.len() - 1 {
                let (xa, xb) = (x_tab[ix], x_tab[ix + 1]);
                for iz in 0..z_tab_nodes.len() - 1 {
                    let (za, zb) = (z_tab_nodes[iz], z_tab_nodes[iz + 1]);
                    if is_pos_y {
                        pb.push_quad_flat(
                            f_flange,
                            Vec3::new(xa, y_tip, za),
                            Vec3::new(xa, y_tip, zb),
                            Vec3::new(xb, y_tip, zb),
                            Vec3::new(xb, y_tip, za),
                        );
                    } else {
                        pb.push_quad_flat(
                            f_flange,
                            Vec3::new(xa, y_tip, za),
                            Vec3::new(xb, y_tip, za),
                            Vec3::new(xb, y_tip, zb),
                            Vec3::new(xa, y_tip, zb),
                        );
                    }
                }
            }
            // Left (`x = tx0`, normal `-X`) & Right (`x = tx1`, normal `+X`) vertical side walls
            for iy in 0..y_tab.len() - 1 {
                let (ya, yb) = (y_tab[iy], y_tab[iy + 1]);
                for iz in 0..z_tab_nodes.len() - 1 {
                    let (za, zb) = (z_tab_nodes[iz], z_tab_nodes[iz + 1]);
                    pb.push_quad_flat(
                        f_flange,
                        Vec3::new(tx0, ya, za),
                        Vec3::new(tx0, ya, zb),
                        Vec3::new(tx0, yb, zb),
                        Vec3::new(tx0, yb, za),
                    );
                    pb.push_quad_flat(
                        f_flange,
                        Vec3::new(tx1, ya, za),
                        Vec3::new(tx1, yb, za),
                        Vec3::new(tx1, yb, zb),
                        Vec3::new(tx1, ya, zb),
                    );
                }
            }
        }

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 1: CNC 6061-T6 Finned Aluminum Heatsink (`al_heatsink`)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "al_heatsink",
            "CNC 6061-T6 Finned Heatsink",
            "6061-T6 Aluminum",
            PartKind::Printed,
            COLOR_AL_6061_CNC,
            Vec3::new(0.0, 0.0, 16.0),
            DENSITY_AL_6061,
        );
        let f_base = pb.add_face(
            "al_heatsink.base",
            SurfaceKind::Plane,
            COLOR_AL_6061_CNC,
            Some(3.0),
            DiffTag::Unchanged,
        );
        let f_fins = pb.add_face(
            "al_heatsink.fins",
            SurfaceKind::Plane,
            [0.82, 0.85, 0.90],
            Some(1.4),
            DiffTag::Unchanged,
        );

        let hs_hx = 20.0_f32;
        let hs_hy = 20.0_f32;
        let z_bot = 12.2_f32;
        let z_base_top = 15.2_f32;
        let z_fin_top = z_base_top + fin_height;
        let fin_t = (24.0 / (fin_count as f32 * 2.0 - 1.0)).clamp(1.2, 2.2);

        // Evenly distribute `fin_count` fins across `[-hs_hy, +hs_hy]`
        let span_y = 2.0 * hs_hy;
        let gap_y = (span_y - fin_count as f32 * fin_t) / (fin_count as f32 - 1.0).max(1.0);
        let mut hs_y = Vec::with_capacity(fin_count * 2);
        let mut is_fin_strip = Vec::with_capacity(fin_count * 2 - 1);
        for k in 0..fin_count {
            let y0 = -hs_hy + k as f32 * (fin_t + gap_y);
            let y1 = if k + 1 == fin_count { hs_hy } else { y0 + fin_t };
            if k == 0 {
                hs_y.push(y0);
            }
            hs_y.push(y1);
            is_fin_strip.push(true);
            if k + 1 < fin_count {
                let next_y0 = -hs_hy + (k + 1) as f32 * (fin_t + gap_y);
                hs_y.push(next_y0);
                is_fin_strip.push(false);
            }
        }

        // Bottom (`z_bot`, normal `-Z`) & ±X base end walls (`z_bot..z_base_top`)
        for iy in 0..hs_y.len() - 1 {
            let (y0, y1) = (hs_y[iy], hs_y[iy + 1]);
            pb.push_quad_flat(
                f_base,
                Vec3::new(-hs_hx, y0, z_bot),
                Vec3::new(-hs_hx, y1, z_bot),
                Vec3::new(hs_hx, y1, z_bot),
                Vec3::new(hs_hx, y0, z_bot),
            );
            pb.push_quad_flat(
                f_base,
                Vec3::new(-hs_hx, y0, z_bot),
                Vec3::new(-hs_hx, y0, z_base_top),
                Vec3::new(-hs_hx, y1, z_base_top),
                Vec3::new(-hs_hx, y1, z_bot),
            );
            pb.push_quad_flat(
                f_base,
                Vec3::new(hs_hx, y0, z_bot),
                Vec3::new(hs_hx, y1, z_bot),
                Vec3::new(hs_hx, y1, z_base_top),
                Vec3::new(hs_hx, y0, z_base_top),
            );
            if is_fin_strip[iy] {
                // Fin extruded from z_base_top to z_fin_top
                pb.push_quad_flat(
                    f_fins,
                    Vec3::new(-hs_hx, y0, z_fin_top),
                    Vec3::new(hs_hx, y0, z_fin_top),
                    Vec3::new(hs_hx, y1, z_fin_top),
                    Vec3::new(-hs_hx, y1, z_fin_top),
                );
                // Fin ±Y flanks
                pb.push_quad_flat(
                    f_fins,
                    Vec3::new(-hs_hx, y0, z_base_top),
                    Vec3::new(hs_hx, y0, z_base_top),
                    Vec3::new(hs_hx, y0, z_fin_top),
                    Vec3::new(-hs_hx, y0, z_fin_top),
                );
                pb.push_quad_flat(
                    f_fins,
                    Vec3::new(-hs_hx, y1, z_base_top),
                    Vec3::new(-hs_hx, y1, z_fin_top),
                    Vec3::new(hs_hx, y1, z_fin_top),
                    Vec3::new(hs_hx, y1, z_base_top),
                );
                // Fin ±X end caps
                pb.push_quad_flat(
                    f_fins,
                    Vec3::new(-hs_hx, y0, z_base_top),
                    Vec3::new(-hs_hx, y0, z_fin_top),
                    Vec3::new(-hs_hx, y1, z_fin_top),
                    Vec3::new(-hs_hx, y1, z_base_top),
                );
                pb.push_quad_flat(
                    f_fins,
                    Vec3::new(hs_hx, y0, z_base_top),
                    Vec3::new(hs_hx, y1, z_base_top),
                    Vec3::new(hs_hx, y1, z_fin_top),
                    Vec3::new(hs_hx, y0, z_fin_top),
                );
            } else {
                // Base channel floor between fins
                pb.push_quad_flat(
                    f_base,
                    Vec3::new(-hs_hx, y0, z_base_top),
                    Vec3::new(hs_hx, y0, z_base_top),
                    Vec3::new(hs_hx, y1, z_base_top),
                    Vec3::new(-hs_hx, y1, z_base_top),
                );
            }
        }
        // Outer ±Y base plate walls (`z_bot..z_base_top`)
        pb.push_quad_flat(
            f_base,
            Vec3::new(-hs_hx, -hs_hy, z_bot),
            Vec3::new(hs_hx, -hs_hy, z_bot),
            Vec3::new(hs_hx, -hs_hy, z_base_top),
            Vec3::new(-hs_hx, -hs_hy, z_base_top),
        );
        pb.push_quad_flat(
            f_base,
            Vec3::new(-hs_hx, hs_hy, z_bot),
            Vec3::new(-hs_hx, hs_hy, z_base_top),
            Vec3::new(hs_hx, hs_hy, z_base_top),
            Vec3::new(hs_hx, hs_hy, z_bot),
        );

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 2: Internal FR4 Electronics PCB + 15 W SoC Die (`pcb_soc`)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "pcb_soc",
            "Actuator Control PCB + 15W SoC",
            "FR4 PCB / Silicon",
            PartKind::Printed,
            COLOR_POD_PCB,
            Vec3::new(0.0, 0.0, 8.0),
            DENSITY_PCB_FR4,
        );
        let f_board = pb.add_face(
            "pcb_soc.board",
            SurfaceKind::Plane,
            COLOR_POD_PCB,
            Some(1.6),
            DiffTag::Unchanged,
        );
        let f_die = pb.add_face(
            "pcb_soc.die",
            SurfaceKind::Plane,
            COLOR_POD_DIE,
            Some(2.6),
            DiffTag::Unchanged,
        );

        let px = [-26.0_f32, -7.5, 7.5, 26.0];
        let py = [-22.0_f32, -7.5, 7.5, 22.0];
        let z0 = 7.8_f32;
        let z1 = 9.4_f32;
        let z_die = 12.0_f32;

        // PCB bottom & top (with center cell extruded up to 15×15 mm SoC die!)
        for ix in 0..3 {
            for iy in 0..3 {
                let (xa, xb) = (px[ix], px[ix + 1]);
                let (ya, yb) = (py[iy], py[iy + 1]);
                pb.push_quad_flat(
                    f_board,
                    Vec3::new(xa, ya, z0),
                    Vec3::new(xa, yb, z0),
                    Vec3::new(xb, yb, z0),
                    Vec3::new(xb, ya, z0),
                );
                if ix == 1 && iy == 1 {
                    // SoC die top + 4 side walls
                    pb.push_quad_flat(
                        f_die,
                        Vec3::new(xa, ya, z_die),
                        Vec3::new(xb, ya, z_die),
                        Vec3::new(xb, yb, z_die),
                        Vec3::new(xa, yb, z_die),
                    );
                    pb.push_quad_flat(
                        f_die,
                        Vec3::new(xa, ya, z1),
                        Vec3::new(xb, ya, z1),
                        Vec3::new(xb, ya, z_die),
                        Vec3::new(xa, ya, z_die),
                    );
                    pb.push_quad_flat(
                        f_die,
                        Vec3::new(xa, yb, z1),
                        Vec3::new(xa, yb, z_die),
                        Vec3::new(xb, yb, z_die),
                        Vec3::new(xb, yb, z1),
                    );
                    pb.push_quad_flat(
                        f_die,
                        Vec3::new(xa, ya, z1),
                        Vec3::new(xa, ya, z_die),
                        Vec3::new(xa, yb, z_die),
                        Vec3::new(xa, yb, z1),
                    );
                    pb.push_quad_flat(
                        f_die,
                        Vec3::new(xb, ya, z1),
                        Vec3::new(xb, yb, z1),
                        Vec3::new(xb, yb, z_die),
                        Vec3::new(xb, ya, z_die),
                    );
                } else {
                    pb.push_quad_flat(
                        f_board,
                        Vec3::new(xa, ya, z1),
                        Vec3::new(xb, ya, z1),
                        Vec3::new(xb, yb, z1),
                        Vec3::new(xa, yb, z1),
                    );
                }
            }
        }
        // PCB outer perimeter sides
        for ix in 0..3 {
            let (xa, xb) = (px[ix], px[ix + 1]);
            pb.push_quad_flat(
                f_board,
                Vec3::new(xa, py[0], z0),
                Vec3::new(xb, py[0], z0),
                Vec3::new(xb, py[0], z1),
                Vec3::new(xa, py[0], z1),
            );
            pb.push_quad_flat(
                f_board,
                Vec3::new(xa, py[3], z0),
                Vec3::new(xa, py[3], z1),
                Vec3::new(xb, py[3], z1),
                Vec3::new(xb, py[3], z0),
            );
        }
        for iy in 0..3 {
            let (ya, yb) = (py[iy], py[iy + 1]);
            pb.push_quad_flat(
                f_board,
                Vec3::new(px[0], ya, z0),
                Vec3::new(px[0], ya, z1),
                Vec3::new(px[0], yb, z1),
                Vec3::new(px[0], yb, z0),
            );
            pb.push_quad_flat(
                f_board,
                Vec3::new(px[3], ya, z0),
                Vec3::new(px[3], yb, z0),
                Vec3::new(px[3], yb, z1),
                Vec3::new(px[3], ya, z1),
            );
        }

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 3: Bought 4010 Axial Cooling Fan (`intake_fan`, SKU `"sunon/mf40101v1"`)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "intake_fan",
            "Sunon 4010 Axial Cooling Fan",
            "PBT Glass-Filled",
            PartKind::Bought {
                sku: "sunon/mf40101v1".into(),
            },
            COLOR_POD_FAN,
            Vec3::new(-28.0, 0.0, 0.0),
            DENSITY_FAN_PBT,
        );
        let f_shroud = pb.add_face(
            "intake_fan.shroud",
            SurfaceKind::Plane,
            COLOR_POD_FAN,
            None,
            DiffTag::Unchanged,
        );
        let f_bore = pb.add_face(
            "intake_fan.bore",
            SurfaceKind::Cylinder {
                radius: 17.0,
                axis: Vec3::X,
            },
            COLOR_POD_FAN,
            None,
            DiffTag::Unchanged,
        );
        let f_hub = pb.add_face(
            "intake_fan.hub",
            SurfaceKind::Cylinder {
                radius: 7.5,
                axis: Vec3::X,
            },
            COLOR_POD_HUB,
            None,
            DiffTag::Unchanged,
        );

        let fx0 = -half_l - 10.15; // -54.15 mm
        let fx1 = -half_l - 0.15; // -44.15 mm (0.15 mm clearance from pod_housing)
        let fy_nodes: Vec<f32> = (0..=8).map(|i| -20.0 + 5.0 * i as f32).collect();
        let fz_nodes: Vec<f32> = (0..=8).map(|i| 1.5 + 5.0 * i as f32).collect();
        let (fo, fi) = rect_and_circle_rings(&fy_nodes, &fz_nodes, 0.0, intake_cz, 17.0);

        emit_punctured_rect(&mut pb, f_shroud, &fo, &fi, true, |y, z| Vec3::new(fx0, y, z));
        emit_punctured_rect(&mut pb, f_shroud, &fo, &fi, false, |y, z| Vec3::new(fx1, y, z));
        emit_bore_tube(
            &mut pb,
            f_bore,
            &fi,
            (0.0, intake_cz),
            |y, z| Vec3::new(fx0, y, z),
            |y, z| Vec3::new(fx1, y, z),
        );
        // Fan outer square shroud walls
        for iy in 0..fy_nodes.len() - 1 {
            let (ya, yb) = (fy_nodes[iy], fy_nodes[iy + 1]);
            // Bottom (z = 1.5, normal -Z) & Top (z = 41.5, normal +Z)
            pb.push_quad_flat(
                f_shroud,
                Vec3::new(fx0, ya, 1.5),
                Vec3::new(fx0, yb, 1.5),
                Vec3::new(fx1, yb, 1.5),
                Vec3::new(fx1, ya, 1.5),
            );
            pb.push_quad_flat(
                f_shroud,
                Vec3::new(fx0, ya, 41.5),
                Vec3::new(fx1, ya, 41.5),
                Vec3::new(fx1, yb, 41.5),
                Vec3::new(fx0, yb, 41.5),
            );
        }
        for iz in 0..fz_nodes.len() - 1 {
            let (za, zb) = (fz_nodes[iz], fz_nodes[iz + 1]);
            // -Y & +Y outer walls
            pb.push_quad_flat(
                f_shroud,
                Vec3::new(fx0, -20.0, za),
                Vec3::new(fx1, -20.0, za),
                Vec3::new(fx1, -20.0, zb),
                Vec3::new(fx0, -20.0, zb),
            );
            pb.push_quad_flat(
                f_shroud,
                Vec3::new(fx0, 20.0, za),
                Vec3::new(fx0, 20.0, zb),
                Vec3::new(fx1, 20.0, zb),
                Vec3::new(fx1, 20.0, za),
            );
        }
        // Central brushless motor rotor hub
        let hub_prof = [(-4.2, 0.0), (-4.2, 7.5), (4.2, 7.5), (4.2, 0.0)];
        pb.push_revolved_loop(
            Vec3::new(0.5 * (fx0 + fx1), 0.0, intake_cz),
            Vec3::X,
            &hub_prof,
            &[f_hub; 4],
            &[false, true, false, false],
            32,
        );

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 4: Magnetic Quick-Access Inspection Lid (`mag_lid`)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "mag_lid",
            "PA12-CF Magnetic Inspection Lid",
            "PA12-CF",
            PartKind::Printed,
            COLOR_POD_LID,
            Vec3::new(0.0, 0.0, 26.0),
            DENSITY_PA12_CF,
        );
        let f_top = pb.add_face(
            "mag_lid.top",
            SurfaceKind::Plane,
            COLOR_POD_LID,
            Some(3.8),
            DiffTag::Unchanged,
        );
        let f_bottom = pb.add_face(
            "mag_lid.bottom",
            SurfaceKind::Plane,
            COLOR_POD_LID,
            Some(2.0),
            DiffTag::Unchanged,
        );
        let f_side = pb.add_face(
            "mag_lid.side",
            SurfaceKind::Plane,
            COLOR_POD_LID,
            Some(3.8),
            DiffTag::Unchanged,
        );
        let f_snap = pb.add_face(
            "mag_lid.snap_lip",
            SurfaceKind::Plane,
            [0.21, 0.45, 0.51],
            Some(2.6),
            DiffTag::Unchanged,
        );
        let mag_r = 3.12_f32; // Ø6.24 mm drawn press pocket for Ø6×3 mm N52 magnet
        let f_mag_pocket = pb.add_face(
            "mag_lid.magnet",
            SurfaceKind::Cylinder {
                radius: mag_r,
                axis: Vec3::Z,
            },
            [0.20, 0.43, 0.49],
            Some(2.0),
            DiffTag::Unchanged,
        );

        let z_lid_bot = body_h + 0.20; // 38.20 mm
        let z_lid_top = body_h + 4.00; // 42.00 mm
        let z_mag_floor = z_lid_top - 3.15; // 38.85 mm
        let z_boss_bot = z_lid_bot - 1.40; // 36.80 mm (gives 2.05 mm solid floor under magnet!)
        let z_snap_bot = z_lid_bot - 4.80; // 33.40 mm

        let mag_cx = -31.0_f32;
        let mag_cy = 0.0_f32;
        let lx = sorted_unique(vec![
            -half_l, -37.0, -34.0, -31.0, -28.0, -25.0, 33.0, 35.6, half_l,
        ]);
        let ly = sorted_unique(vec![-half_w, -8.0, -6.0, -3.0, 0.0, 3.0, 6.0, 8.0, half_w]);

        let mag_x_nodes: Vec<f32> = lx
            .iter()
            .copied()
            .filter(|x| (-37.0 - 1e-3..=-25.0 + 1e-3).contains(x))
            .collect();
        let mag_y_nodes: Vec<f32> = ly
            .iter()
            .copied()
            .filter(|y| (-6.0 - 1e-3..=6.0 + 1e-3).contains(y))
            .collect();
        let (mo, mi) = rect_and_circle_rings(&mag_x_nodes, &mag_y_nodes, mag_cx, mag_cy, mag_r);

        // Top face around magnet pocket + punctured pocket surround
        for ix in 0..lx.len() - 1 {
            let (xa, xb) = (lx[ix], lx[ix + 1]);
            let xm = 0.5 * (xa + xb);
            for iy in 0..ly.len() - 1 {
                let (ya, yb) = (ly[iy], ly[iy + 1]);
                let ym = 0.5 * (ya + yb);
                let in_mag_zone = xm > -37.0 && xm < -25.0 && ym > -6.0 && ym < 6.0;
                if !in_mag_zone {
                    pb.push_quad_flat(
                        f_top,
                        Vec3::new(xa, ya, z_lid_top),
                        Vec3::new(xb, ya, z_lid_top),
                        Vec3::new(xb, yb, z_lid_top),
                        Vec3::new(xa, yb, z_lid_top),
                    );
                }
                let in_snap_zone = xm > 33.0 && xm < 35.6 && ym > -8.0 && ym < 8.0;
                if in_mag_zone {
                    // Magnet boss bottom cap at z_boss_bot
                    pb.push_quad_flat(
                        f_bottom,
                        Vec3::new(xa, ya, z_boss_bot),
                        Vec3::new(xa, yb, z_boss_bot),
                        Vec3::new(xb, yb, z_boss_bot),
                        Vec3::new(xb, ya, z_boss_bot),
                    );
                } else if in_snap_zone {
                    // Compliant snap-fit tongue bottom tip at z_snap_bot
                    pb.push_quad_flat(
                        f_snap,
                        Vec3::new(xa, ya, z_snap_bot),
                        Vec3::new(xa, yb, z_snap_bot),
                        Vec3::new(xb, yb, z_snap_bot),
                        Vec3::new(xb, ya, z_snap_bot),
                    );
                } else {
                    pb.push_quad_flat(
                        f_bottom,
                        Vec3::new(xa, ya, z_lid_bot),
                        Vec3::new(xa, yb, z_lid_bot),
                        Vec3::new(xb, yb, z_lid_bot),
                        Vec3::new(xb, ya, z_lid_bot),
                    );
                }
            }
        }
        // Punctured magnet top ring + cylindrical recess + pocket floor
        emit_punctured_rect(&mut pb, f_top, &mo, &mi, false, |x, y| {
            Vec3::new(x, y, z_lid_top)
        });
        emit_bore_tube(
            &mut pb,
            f_mag_pocket,
            &mi,
            (mag_cx, mag_cy),
            |x, y| Vec3::new(x, y, z_mag_floor),
            |x, y| Vec3::new(x, y, z_lid_top),
        );
        let floor_c = Vec3::new(mag_cx, mag_cy, z_mag_floor);
        for k in 0..mi.len() {
            let kn = (k + 1) % mi.len();
            pb.push_tri_flat(
                f_mag_pocket,
                floor_c,
                Vec3::new(mi[k].0, mi[k].1, z_mag_floor),
                Vec3::new(mi[kn].0, mi[kn].1, z_mag_floor),
            );
        }

        // Magnet boss vertical walls (`z_boss_bot..z_lid_bot`)
        for ix in 0..mag_x_nodes.len() - 1 {
            let (xa, xb) = (mag_x_nodes[ix], mag_x_nodes[ix + 1]);
            pb.push_quad_flat(
                f_bottom,
                Vec3::new(xa, -6.0, z_boss_bot),
                Vec3::new(xb, -6.0, z_boss_bot),
                Vec3::new(xb, -6.0, z_lid_bot),
                Vec3::new(xa, -6.0, z_lid_bot),
            );
            pb.push_quad_flat(
                f_bottom,
                Vec3::new(xa, 6.0, z_boss_bot),
                Vec3::new(xa, 6.0, z_lid_bot),
                Vec3::new(xb, 6.0, z_lid_bot),
                Vec3::new(xb, 6.0, z_boss_bot),
            );
        }
        for iy in 0..mag_y_nodes.len() - 1 {
            let (ya, yb) = (mag_y_nodes[iy], mag_y_nodes[iy + 1]);
            pb.push_quad_flat(
                f_bottom,
                Vec3::new(-37.0, ya, z_boss_bot),
                Vec3::new(-37.0, ya, z_lid_bot),
                Vec3::new(-37.0, yb, z_lid_bot),
                Vec3::new(-37.0, yb, z_boss_bot),
            );
            pb.push_quad_flat(
                f_bottom,
                Vec3::new(-25.0, ya, z_boss_bot),
                Vec3::new(-25.0, yb, z_boss_bot),
                Vec3::new(-25.0, yb, z_lid_bot),
                Vec3::new(-25.0, ya, z_lid_bot),
            );
        }

        // Compliant snap-fit tongue vertical walls (`z_snap_bot..z_lid_bot`)
        let snap_y_nodes: Vec<f32> = ly
            .iter()
            .copied()
            .filter(|y| (-8.0 - 1e-3..=8.0 + 1e-3).contains(y))
            .collect();
        pb.push_quad_flat(
            f_snap,
            Vec3::new(33.0, -8.0, z_snap_bot),
            Vec3::new(35.6, -8.0, z_snap_bot),
            Vec3::new(35.6, -8.0, z_lid_bot),
            Vec3::new(33.0, -8.0, z_lid_bot),
        );
        pb.push_quad_flat(
            f_snap,
            Vec3::new(33.0, 8.0, z_snap_bot),
            Vec3::new(33.0, 8.0, z_lid_bot),
            Vec3::new(35.6, 8.0, z_lid_bot),
            Vec3::new(35.6, 8.0, z_snap_bot),
        );
        for iy in 0..snap_y_nodes.len() - 1 {
            let (ya, yb) = (snap_y_nodes[iy], snap_y_nodes[iy + 1]);
            pb.push_quad_flat(
                f_snap,
                Vec3::new(33.0, ya, z_snap_bot),
                Vec3::new(33.0, ya, z_lid_bot),
                Vec3::new(33.0, yb, z_lid_bot),
                Vec3::new(33.0, yb, z_snap_bot),
            );
            pb.push_quad_flat(
                f_snap,
                Vec3::new(35.6, ya, z_snap_bot),
                Vec3::new(35.6, yb, z_snap_bot),
                Vec3::new(35.6, yb, z_lid_bot),
                Vec3::new(35.6, ya, z_lid_bot),
            );
        }

        // Lid outer perimeter walls (`z_lid_bot..z_lid_top`)
        for ix in 0..lx.len() - 1 {
            let (xa, xb) = (lx[ix], lx[ix + 1]);
            pb.push_quad_flat(
                f_side,
                Vec3::new(xa, -half_w, z_lid_bot),
                Vec3::new(xb, -half_w, z_lid_bot),
                Vec3::new(xb, -half_w, z_lid_top),
                Vec3::new(xa, -half_w, z_lid_top),
            );
            pb.push_quad_flat(
                f_side,
                Vec3::new(xa, half_w, z_lid_bot),
                Vec3::new(xa, half_w, z_lid_top),
                Vec3::new(xb, half_w, z_lid_top),
                Vec3::new(xb, half_w, z_lid_bot),
            );
        }
        for iy in 0..ly.len() - 1 {
            let (ya, yb) = (ly[iy], ly[iy + 1]);
            pb.push_quad_flat(
                f_side,
                Vec3::new(-half_l, ya, z_lid_bot),
                Vec3::new(-half_l, ya, z_lid_top),
                Vec3::new(-half_l, yb, z_lid_top),
                Vec3::new(-half_l, yb, z_lid_bot),
            );
            pb.push_quad_flat(
                f_side,
                Vec3::new(half_l, ya, z_lid_bot),
                Vec3::new(half_l, yb, z_lid_bot),
                Vec3::new(half_l, yb, z_lid_top),
                Vec3::new(half_l, ya, z_lid_top),
            );
        }

        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Part 5: Bought N52 Ø6×3 mm Neodymium Disc Magnet (`lid_magnet`, SKU `"kj/d42-n52"`)
    // ------------------------------------------------------------------------
    {
        let mut pb = scene.start_part(
            "lid_magnet",
            "K&J N52 Ø6×3 mm Neodymium Magnet",
            "NdFeB N52 (NiCuNi)",
            PartKind::Bought {
                sku: "kj/d42-n52".into(),
            },
            COLOR_POD_MAGNET,
            Vec3::new(0.0, 0.0, 34.0),
            DENSITY_NDFEB_N52,
        );
        let f_outer = pb.add_face(
            "lid_magnet.outer",
            SurfaceKind::Cylinder {
                radius: 2.98,
                axis: Vec3::Z,
            },
            COLOR_POD_MAGNET,
            None,
            DiffTag::Unchanged,
        );
        let f_pole_top = pb.add_face(
            "lid_magnet.pole_top",
            SurfaceKind::Plane,
            COLOR_POD_MAGNET,
            None,
            DiffTag::Unchanged,
        );
        let f_pole_bot = pb.add_face(
            "lid_magnet.pole_bottom",
            SurfaceKind::Plane,
            COLOR_POD_MAGNET,
            None,
            DiffTag::Unchanged,
        );
        let mag_z0 = body_h + 4.00 - 3.05; // 38.95 mm (0.10 mm above pocket floor 38.85 mm)
        let mag_prof = [
            (0.0, 0.0),
            (0.0, 2.80),
            (0.18, 2.98),
            (2.82, 2.98),
            (3.00, 2.80),
            (3.00, 0.0),
        ];
        pb.push_revolved_loop(
            Vec3::new(-31.0, 0.0, mag_z0),
            Vec3::Z,
            &mag_prof,
            &[f_pole_bot, f_outer, f_outer, f_outer, f_pole_top, f_pole_top],
            &[false, true, true, true, false, false],
            32,
        );
        pb.finish(&mut scene);
    }

    // ------------------------------------------------------------------------
    // Parts 6..9: 4× DIN 912 M3×10 Socket Head Cap Screws on Mounting Flange
    // ------------------------------------------------------------------------
    let bolt_seat_z = flange_t + 0.08;
    emit_m3_shcs_bolt(&mut scene, "bolt_fl", "M3×10 SHCS (Front-Left)", -bolt_x, -bolt_y, bolt_seat_z);
    emit_m3_shcs_bolt(&mut scene, "bolt_fr", "M3×10 SHCS (Front-Right)", bolt_x, -bolt_y, bolt_seat_z);
    emit_m3_shcs_bolt(&mut scene, "bolt_rl", "M3×10 SHCS (Rear-Left)", -bolt_x, bolt_y, bolt_seat_z);
    emit_m3_shcs_bolt(&mut scene, "bolt_rr", "M3×10 SHCS (Rear-Right)", bolt_x, bolt_y, bolt_seat_z);

    scene.finish()
}
