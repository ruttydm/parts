//! Electronics enclosure, lid and mounting hardware.

use crate::brep::{BRepAssembly, BRepSolid};
use crate::models::common::{
    COLOR_BOLT_OXIDE, COLOR_BRASS_INSERT, DENSITY_BRASS, DENSITY_PETG, DENSITY_STEEL, combine_diff,
    diff_for, param,
};
use crate::ops::{
    BoreSpec, add_bore, add_boss, cut_pocket, cut_pocket_on_face, extrude, revolve, translate,
};
use crate::profile2d::Profile2D;
use crate::{DiffTag, PartKind, SceneMesh, Vec3};
use std::collections::BTreeMap;

const COLOR_ENCLOSURE_BODY: [f32; 3] = [0.22, 0.45, 0.56];
const COLOR_ENCLOSURE_LID: [f32; 3] = [0.78, 0.75, 0.68];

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
    let corner_r =
        param(params, "corner_r", 6.0).clamp(wall + 0.8, (width * 0.28).min(length * 0.22));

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
    let port_z = (floor_t + so_h + 2.2).clamp(
        floor_t + port_h * 0.5 + 0.6,
        body_h - lip_d - port_h * 0.5 - 0.6,
    );
    let port_prof = Profile2D::slot(port_w, port_h).translate(front_hx, port_z);
    if let Ok(with_port) =
        cut_pocket_on_face(&body, "body.outer", "usbc_port", &port_prof, wall + 0.6)
    {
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
