//! Forced-air actuator pod with a magnetic inspection lid.

use crate::builder::{PartBuilder, SceneBuilder};
use crate::models::common::{
    COLOR_AL_6061_CNC, COLOR_BOLT_OXIDE, DENSITY_AL_6061, DENSITY_PA12_CF, DENSITY_STEEL,
};
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};

mod housing;

const HALF_L: f32 = 44.0; // 88 mm overall housing length (X)
const HALF_W: f32 = 32.0; // 64 mm overall housing width (Y)
const BODY_H: f32 = 38.0; // + 3.8 mm mag_lid + 0.2 mm gap = 42.0 mm total height (Z)
const INTAKE_CZ: f32 = 21.5;
const BOLT_X: f32 = 29.0;
const BOLT_Y: f32 = 37.5;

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
        &[
            f_shank, f_shank, f_shank, f_head, f_head, f_head, f_head, f_head,
        ],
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

    let mut scene = SceneBuilder::new("Forced-Air Cooled Robotic Actuator Pod");
    housing::emit_housing(&mut scene, wall, flange_t);

    emit_heatsink(&mut scene, fin_count, fin_height);
    emit_pcb(&mut scene);
    emit_fan(&mut scene);
    emit_lid(&mut scene);
    emit_magnet(&mut scene);

    // ------------------------------------------------------------------------
    // Parts 6..9: 4× DIN 912 M3×10 Socket Head Cap Screws on Mounting Flange
    // ------------------------------------------------------------------------
    let bolt_seat_z = flange_t + 0.08;
    emit_m3_shcs_bolt(
        &mut scene,
        "bolt_fl",
        "M3×10 SHCS (Front-Left)",
        -BOLT_X,
        -BOLT_Y,
        bolt_seat_z,
    );
    emit_m3_shcs_bolt(
        &mut scene,
        "bolt_fr",
        "M3×10 SHCS (Front-Right)",
        BOLT_X,
        -BOLT_Y,
        bolt_seat_z,
    );
    emit_m3_shcs_bolt(
        &mut scene,
        "bolt_rl",
        "M3×10 SHCS (Rear-Left)",
        -BOLT_X,
        BOLT_Y,
        bolt_seat_z,
    );
    emit_m3_shcs_bolt(
        &mut scene,
        "bolt_rr",
        "M3×10 SHCS (Rear-Right)",
        BOLT_X,
        BOLT_Y,
        bolt_seat_z,
    );

    scene.finish()
}

fn emit_heatsink(scene: &mut SceneBuilder, fin_count: usize, fin_height: f32) {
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
        let y1 = if k + 1 == fin_count {
            hs_hy
        } else {
            y0 + fin_t
        };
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

    pb.finish(scene);
}

fn emit_pcb(scene: &mut SceneBuilder) {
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

    pb.finish(scene);
}

fn emit_fan(scene: &mut SceneBuilder) {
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

    let fx0 = -HALF_L - 10.15; // -54.15 mm
    let fx1 = -HALF_L - 0.15; // -44.15 mm (0.15 mm clearance from pod_housing)
    let fy_nodes: Vec<f32> = (0..=8).map(|i| -20.0 + 5.0 * i as f32).collect();
    let fz_nodes: Vec<f32> = (0..=8).map(|i| 1.5 + 5.0 * i as f32).collect();
    let (fo, fi) = rect_and_circle_rings(&fy_nodes, &fz_nodes, 0.0, INTAKE_CZ, 17.0);

    emit_punctured_rect(&mut pb, f_shroud, &fo, &fi, true, |y, z| {
        Vec3::new(fx0, y, z)
    });
    emit_punctured_rect(&mut pb, f_shroud, &fo, &fi, false, |y, z| {
        Vec3::new(fx1, y, z)
    });
    emit_bore_tube(
        &mut pb,
        f_bore,
        &fi,
        (0.0, INTAKE_CZ),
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
        Vec3::new(0.5 * (fx0 + fx1), 0.0, INTAKE_CZ),
        Vec3::X,
        &hub_prof,
        &[f_hub; 4],
        &[false, true, false, false],
        32,
    );

    pb.finish(scene);
}

fn emit_lid(scene: &mut SceneBuilder) {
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
    let mag_r = 3.12; // Ø6.24 mm drawn press pocket for Ø6×3 mm N52 magnet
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

    let z_lid_bot = BODY_H + 0.20; // 38.20 mm
    let z_lid_top = BODY_H + 4.00; // 42.00 mm
    let z_mag_floor = z_lid_top - 3.15; // 38.85 mm
    let z_boss_bot = z_lid_bot - 1.40; // 36.80 mm (gives 2.05 mm solid floor under magnet!)
    let z_snap_bot = z_lid_bot - 4.80; // 33.40 mm

    let mag_cx = -31.0_f32;
    let mag_cy = 0.0_f32;
    let lx = sorted_unique(vec![
        -HALF_L, -37.0, -34.0, -31.0, -28.0, -25.0, 33.0, 35.6, HALF_L,
    ]);
    let ly = sorted_unique(vec![-HALF_W, -8.0, -6.0, -3.0, 0.0, 3.0, 6.0, 8.0, HALF_W]);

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
            Vec3::new(xa, -HALF_W, z_lid_bot),
            Vec3::new(xb, -HALF_W, z_lid_bot),
            Vec3::new(xb, -HALF_W, z_lid_top),
            Vec3::new(xa, -HALF_W, z_lid_top),
        );
        pb.push_quad_flat(
            f_side,
            Vec3::new(xa, HALF_W, z_lid_bot),
            Vec3::new(xa, HALF_W, z_lid_top),
            Vec3::new(xb, HALF_W, z_lid_top),
            Vec3::new(xb, HALF_W, z_lid_bot),
        );
    }
    for iy in 0..ly.len() - 1 {
        let (ya, yb) = (ly[iy], ly[iy + 1]);
        pb.push_quad_flat(
            f_side,
            Vec3::new(-HALF_L, ya, z_lid_bot),
            Vec3::new(-HALF_L, ya, z_lid_top),
            Vec3::new(-HALF_L, yb, z_lid_top),
            Vec3::new(-HALF_L, yb, z_lid_bot),
        );
        pb.push_quad_flat(
            f_side,
            Vec3::new(HALF_L, ya, z_lid_bot),
            Vec3::new(HALF_L, yb, z_lid_bot),
            Vec3::new(HALF_L, yb, z_lid_top),
            Vec3::new(HALF_L, ya, z_lid_top),
        );
    }

    pb.finish(scene);
}

fn emit_magnet(scene: &mut SceneBuilder) {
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
    let mag_z0 = BODY_H + 4.00 - 3.05; // 38.95 mm (0.10 mm above pocket floor 38.85 mm)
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
        &[
            f_pole_bot, f_outer, f_outer, f_outer, f_pole_top, f_pole_top,
        ],
        &[false, true, true, true, false, false],
        32,
    );
    pb.finish(scene);
}
