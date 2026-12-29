//! Flanges, tower, gussets and mounting hardware for the bearing housing.

use crate::builder::{PartBuilder, SceneBuilder};
use crate::models::common::{COLOR_BOLT_OXIDE, DENSITY_STEEL, PerimNode, triangulate_ccw_2d};
use crate::{DiffTag, PartKind, SurfaceKind, Vec3};
use std::f32::consts::{FRAC_PI_2, PI};

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_flange_wing(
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
pub(super) fn emit_bearing_tower(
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
        LeftSide(usize), // z_side index from top down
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
pub(super) fn emit_gusset_rib(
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
        [(p_foot, p_nose), (p_nose, p_sh), (p_sh, p_top_in)]
    } else {
        [(p_top_in, p_sh), (p_sh, p_nose), (p_nose, p_foot)]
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

pub(super) fn emit_socket_bolt(
    scene: &mut SceneBuilder,
    name: &str,
    label: &str,
    cx: f32,
    seat_z: f32,
) {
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
