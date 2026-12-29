//! Hinged PETG desk cable clip with a heat-set insert.

use crate::builder::{PartBuilder, SceneBuilder};
use crate::models::common::{
    COLOR_BRASS_INSERT, DENSITY_BRASS, DENSITY_PETG, DENSITY_STEEL, PerimNode, combine_diff,
    diff_for, param, triangulate_ccw_2d,
};
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use std::collections::BTreeMap;
use std::f32::consts::{FRAC_PI_2, PI};

const COLOR_CLAMP_PETG: [f32; 3] = [0.88, 0.48, 0.22];
const COLOR_LATCH_TEAL: [f32; 3] = [0.20, 0.68, 0.68];
const COLOR_STEEL_PIN: [f32; 3] = [0.73, 0.76, 0.81];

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
            HingeAttach,      // front face segment where hinge ear attaches
            Cradle(f32, f32), // inward normal (nx, nz) at start & next vertex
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
            z_ear_nodes
                .push(z_ear_bot + (z_ear_top - z_ear_bot) * (k as f32 / n_ear_attach as f32));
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
