//! Pillow-block housing with a 608-2RS bearing and two mounting bolts.

use crate::builder::SceneBuilder;
use crate::models::common::{
    COLOR_BEARING_OUTER, COLOR_BEARING_SEAL, DENSITY_PETG, DENSITY_STEEL, combine_diff, diff_for,
    param,
};
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use std::collections::BTreeMap;

mod geometry;
use geometry::{emit_bearing_tower, emit_flange_wing, emit_gusset_rib, emit_socket_bolt};

const COLOR_HOUSING_PETG: [f32; 3] = [0.91, 0.44, 0.21];
const COLOR_BEARING_INNER: [f32; 3] = [0.75, 0.78, 0.83];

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
    emit_socket_bolt(
        &mut scene,
        "bolt_left",
        "M4×12 Bolt (Left)",
        -hole_x,
        cbore_z,
    );
    emit_socket_bolt(
        &mut scene,
        "bolt_right",
        "M4×12 Bolt (Right)",
        hole_x,
        cbore_z,
    );

    scene.finish()
}
