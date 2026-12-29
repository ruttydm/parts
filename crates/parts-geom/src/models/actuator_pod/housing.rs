//! Vented pod housing, mounting flanges and PCB standoffs.

use super::{
    BODY_H, BOLT_X, BOLT_Y, HALF_L, HALF_W, INTAKE_CZ, emit_bore_tube, emit_punctured_rect,
    rect_and_circle_rings, sorted_unique,
};
use crate::builder::SceneBuilder;
use crate::models::common::DENSITY_PA12_CF;
use crate::{DiffTag, PartKind, SurfaceKind, Vec3};

const COLOR_POD_PA12CF: [f32; 3] = [0.22, 0.24, 0.28];

pub(super) fn emit_housing(scene: &mut SceneBuilder, wall: f32, flange_t: f32) {
    let x_in = HALF_L - wall;
    let y_in = HALF_W - wall;
    let z_floor = wall;

    let intake_r = 14.5_f32; // Ø29 mm circular 4010 intake aperture (clears wall up to 5.5 mm)

    // 4× M3 mounting tabs on ±Y flanks (`x ∈ [-36, -22]` & `[+22, +36]`, `y ∈ [±32, ±43]`)
    let tab_x_pairs = [(-36.0_f32, -22.0_f32), (22.0_f32, 36.0_f32)];
    let tab_y_outer = HALF_W + 11.0; // 43.0 mm
    let m3_bore_r = 1.70_f32; // Ø3.40 mm vertical M3 clearance bore

    // 4 horizontal exhaust slots on +X wall (`y ∈ [-18, +18]`, 4 × 3 mm tall slots)
    let slot_y0 = -18.0_f32;
    let slot_y1 = 18.0_f32;
    let slot_z_ranges: [(f32, f32); 4] = [(11.0, 14.0), (17.0, 20.0), (23.0, 26.0), (29.0, 32.0)];

    // 4 interior PCB standoffs (`z = z_floor .. 7.6`, supporting PCB at `z = 7.8`)
    let standoff_top_z = 7.6_f32;
    let st_x_pairs = [(-24.0_f32, -19.0_f32), (19.0_f32, 24.0_f32)];
    let st_y_pairs = [(-20.0_f32, -15.0_f32), (15.0_f32, 20.0_f32)];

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
        -HALF_L, -x_in, -36.0, -32.5, -29.0, -25.5, -24.0, -22.0, -19.0, 0.0, 19.0, 22.0, 24.0,
        25.5, 29.0, 32.5, 36.0, x_in, HALF_L,
    ]);
    let y_grid = sorted_unique(vec![
        -HALF_W, -y_in, -20.0, -18.0, -15.0, -10.0, 0.0, 10.0, 15.0, 18.0, 20.0, y_in, HALF_W,
    ]);
    let z_grid = sorted_unique(vec![
        0.0, z_floor, flange_t, 11.0, 14.0, 17.0, 20.0, 23.0, 26.0, 29.0, 32.0, BODY_H,
    ]);

    let y_inner_nodes: Vec<f32> = y_grid
        .iter()
        .copied()
        .filter(|&y| y >= -y_in - 1e-3 && y <= y_in + 1e-3)
        .collect();
    let z_inner_nodes: Vec<f32> = z_grid
        .iter()
        .copied()
        .filter(|&z| z >= z_floor - 1e-3 && z <= BODY_H + 1e-3)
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

    // 2. Top open rim (`z = BODY_H`, normal `+Z`, hollow cavity skipped)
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
                Vec3::new(x0, y0, BODY_H),
                Vec3::new(x1, y0, BODY_H),
                Vec3::new(x1, y1, BODY_H),
                Vec3::new(x0, y1, BODY_H),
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

    // 4. Exterior & Interior `±Y` side walls (skipping flange ear openings on `y = ±HALF_W`)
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
                    Vec3::new(x0, -HALF_W, z0),
                    Vec3::new(x1, -HALF_W, z0),
                    Vec3::new(x1, -HALF_W, z1),
                    Vec3::new(x0, -HALF_W, z1),
                );
                // Exterior +Y wall (normal +Y)
                pb.push_quad_flat(
                    f_wall,
                    Vec3::new(x0, HALF_W, z0),
                    Vec3::new(x0, HALF_W, z1),
                    Vec3::new(x1, HALF_W, z1),
                    Vec3::new(x1, HALF_W, z0),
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
        rect_and_circle_rings(&y_inner_nodes, &z_inner_nodes, 0.0, INTAKE_CZ, intake_r);
    // Exterior -X punctured center (normal -X: +Y × +Z = +X, so flip = true gives -X!)
    emit_punctured_rect(
        &mut pb,
        f_wall,
        &in_outer_yz,
        &in_circle_yz,
        true,
        |y, z| Vec3::new(-HALF_L, y, z),
    );
    // Interior -X punctured center (normal +X: flip = false)
    emit_punctured_rect(
        &mut pb,
        f_inner,
        &in_outer_yz,
        &in_circle_yz,
        false,
        |y, z| Vec3::new(-x_in, y, z),
    );
    // Smooth cylindrical intake aperture tunnel
    emit_bore_tube(
        &mut pb,
        f_intake,
        &in_circle_yz,
        (0.0, INTAKE_CZ),
        |y, z| Vec3::new(-HALF_L, y, z),
        |y, z| Vec3::new(-x_in, y, z),
    );
    // Exterior -X outer border strips around `[-y_in, +y_in] × [z_floor, BODY_H]`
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
                Vec3::new(-HALF_L, y0, z0),
                Vec3::new(-HALF_L, y0, z1),
                Vec3::new(-HALF_L, y1, z1),
                Vec3::new(-HALF_L, y1, z0),
            );
        }
    }

    // 6. `+X` Wall with 4 Slotted Exhaust Vents (`pod_housing.exhaust`)
    let is_slot_cell = |ym: f32, zm: f32| -> bool {
        ym > slot_y0 && ym < slot_y1 && slot_z_ranges.iter().any(|&(za, zb)| zm > za && zm < zb)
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
                    Vec3::new(HALF_L, y0, z0),
                    Vec3::new(HALF_L, y1, z0),
                    Vec3::new(HALF_L, y1, z1),
                    Vec3::new(HALF_L, y0, z1),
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
    // Exhaust slot tunnel walls connecting `x = x_in` to `x = HALF_L`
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
                Vec3::new(HALF_L, y0, za),
                Vec3::new(HALF_L, y1, za),
                Vec3::new(x_in, y1, za),
            );
            pb.push_quad_flat(
                f_exhaust,
                Vec3::new(x_in, y0, zb),
                Vec3::new(x_in, y1, zb),
                Vec3::new(HALF_L, y1, zb),
                Vec3::new(HALF_L, y0, zb),
            );
        }
        // Slot left (`y = slot_y0`, normal `+Y`) & right (`y = slot_y1`, normal `-Y`)
        for iz in 0..slot_z_nodes.len() - 1 {
            let (z0, z1) = (slot_z_nodes[iz], slot_z_nodes[iz + 1]);
            pb.push_quad_flat(
                f_exhaust,
                Vec3::new(x_in, slot_y0, z0),
                Vec3::new(x_in, slot_y0, z1),
                Vec3::new(HALF_L, slot_y0, z1),
                Vec3::new(HALF_L, slot_y0, z0),
            );
            pb.push_quad_flat(
                f_exhaust,
                Vec3::new(x_in, slot_y1, z0),
                Vec3::new(HALF_L, slot_y1, z0),
                Vec3::new(HALF_L, slot_y1, z1),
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
        (
            -36.0_f32,
            -22.0_f32,
            -tab_y_outer,
            -HALF_W,
            -BOLT_X,
            -BOLT_Y,
            false,
            f_mount_fl,
        ),
        (
            22.0_f32,
            36.0_f32,
            -tab_y_outer,
            -HALF_W,
            BOLT_X,
            -BOLT_Y,
            false,
            f_mount_fr,
        ),
        (
            -36.0_f32,
            -22.0_f32,
            HALF_W,
            tab_y_outer,
            -BOLT_X,
            BOLT_Y,
            true,
            f_mount_rl,
        ),
        (
            22.0_f32,
            36.0_f32,
            HALF_W,
            tab_y_outer,
            BOLT_X,
            BOLT_Y,
            true,
            f_mount_rr,
        ),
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

    pb.finish(scene);
}
