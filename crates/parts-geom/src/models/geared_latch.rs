//! Articulated geared latch with a compliant pawl.

use crate::advanced_ops::{draft_extrude, involute_gear_2d};
use crate::boolean3d::boolean_union;
use crate::brep::{
    AnalyticSurface, BRepAssembly, BRepSolid, CoEdge, EdgeCurve, FaceLineage, FaceLoop,
};
use crate::models::common::{
    COLOR_BOLT_OXIDE, DENSITY_PETG, DENSITY_STEEL, combine_diff, diff_for, param,
};
use crate::ops::{BoreSpec, add_bore, extrude, revolve, rotate_xyz, translate};
use crate::profile2d::{Contour2D, Profile2D, Vec2};
use crate::{DiffTag, PartKind, SceneMesh, Vec3};
use std::collections::{BTreeMap, HashMap};
use std::f32::consts::TAU;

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
        } else if p_low.contains("bottom")
            && matches!(f.surface, AnalyticSurface::Plane { normal, .. } if normal.z < -0.95)
        {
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
        z_cam, m, r_a_cam, r_f_cam, r_hub_cam, bore_d, gear_lim, "cam_gear",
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
    let r_thumb_max = (r_a_knob + 1.65)
        .min(center_dist - r_hub_cam - 1.0)
        .max(r_thumb_min + 0.4);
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
            if matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if radius > 2.0)
                && !head_seen
            {
                f.path = format!("{sname}.head");
                f.lineage.role = "head".into();
                head_seen = true;
            } else if matches!(f.surface, AnalyticSurface::Cylinder { radius, .. } if radius < 2.0)
                && !shank_seen
            {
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
        pts.push(Vec2::new(
            x_knob + ear_r * a.cos(),
            z_pivot + ear_r * a.sin(),
        ));
    }
    // Gentle dipped structural bridge between right & left pivot bosses
    let x_mid = 0.5 * (x_cam + x_knob);
    let z_bridge = z_pivot + ear_r * 0.45;
    pts.push(Vec2::new(x_mid, z_bridge));
    // Left pivot arch around (x_cam, z_pivot) from angle +55° -> +180°
    for i in 0..=n_arc {
        let a = 55.0f32.to_radians() + 125.0f32.to_radians() * (i as f32 / n_arc as f32);
        pts.push(Vec2::new(
            x_cam + ear_r * a.cos(),
            z_pivot + ear_r * a.sin(),
        ));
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
                    CoEdge {
                        edge_id: e_rear[i],
                        reversed: false,
                    },
                    CoEdge {
                        edge_id: e_vert[j],
                        reversed: false,
                    },
                    CoEdge {
                        edge_id: e_mid[i],
                        reversed: true,
                    },
                    CoEdge {
                        edge_id: e_vert[i],
                        reversed: true,
                    },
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
                coedges: e_rear
                    .iter()
                    .rev()
                    .map(|&id| CoEdge {
                        edge_id: id,
                        reversed: true,
                    })
                    .collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_bore_rear,
                    reversed: false,
                }],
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
                coedges: e_mid
                    .iter()
                    .map(|&id| CoEdge {
                        edge_id: id,
                        reversed: false,
                    })
                    .collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_hub_mid,
                    reversed: true,
                }],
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
                coedges: vec![CoEdge {
                    edge_id: e_hub_mid,
                    reversed: false,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_hub_front,
                    reversed: true,
                }],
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
                coedges: vec![CoEdge {
                    edge_id: e_hub_front,
                    reversed: false,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_bore_front,
                    reversed: true,
                }],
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
                coedges: vec![CoEdge {
                    edge_id: e_bore_rear,
                    reversed: true,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_bore_front,
                    reversed: false,
                }],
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
                    CoEdge {
                        edge_id: ep_rear[i],
                        reversed: false,
                    },
                    CoEdge {
                        edge_id: ep_vert[j],
                        reversed: false,
                    },
                    CoEdge {
                        edge_id: ep_mid[i],
                        reversed: true,
                    },
                    CoEdge {
                        edge_id: ep_vert[i],
                        reversed: true,
                    },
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
        let (key, rev) = if a < b {
            ((a, b), false)
        } else {
            ((b, a), true)
        };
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
                coedges: ep_rear
                    .iter()
                    .rev()
                    .map(|&id| CoEdge {
                        edge_id: id,
                        reversed: true,
                    })
                    .collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_bore_rear,
                    reversed: false,
                }],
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
                coedges: ep_mid
                    .iter()
                    .map(|&id| CoEdge {
                        edge_id: id,
                        reversed: false,
                    })
                    .collect(),
                is_outer: false,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    // Front thumbwheel cap (`z = z_front`, normal +Z): outer CCW, bore hole CW (`e_bore_front` rev)
    let thumb_front_outer: Vec<CoEdge> = (0..nt)
        .map(|k| {
            intern(
                &mut solid,
                vt_rings[n_slices][k],
                vt_rings[n_slices][(k + 1) % nt],
            )
        })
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
                coedges: vec![CoEdge {
                    edge_id: e_bore_front,
                    reversed: true,
                }],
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
                coedges: vec![CoEdge {
                    edge_id: e_bore_rear,
                    reversed: true,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_bore_front,
                    reversed: false,
                }],
                is_outer: true,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    solid
}
