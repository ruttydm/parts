//! Machined servo bracket with a bent gusset, trimmed shroud and AP242 annotations.

use crate::brep::{
    AnalyticSurface, BRepSolid, CoEdge, EdgeCurve, FaceLineage, FaceLoop, PmiKind,
    StepPmiAnnotation,
};
use crate::builder::{PartBuilder, SceneBuilder};
use crate::models::common::{
    COLOR_AL_6061_CNC, COLOR_BEARING_OUTER, COLOR_BEARING_SEAL, COLOR_BOLT_OXIDE, DENSITY_AL_6061,
    DENSITY_PA12_CF, DENSITY_STEEL, param,
};
use crate::nurbs::{
    NurbsCurve, NurbsSurface, RadiusLaw, TrimLoop2D, TrimmedNurbsFace, Vec3d,
    rolling_ball_variable_fillet,
};
use crate::ops::{BoreSpec, add_bore, cut_pocket, extrude, revolve, rotate_xyz, translate};
use crate::profile2d::{Profile2D, Vec2};
use crate::step_ap242::StepStyleColor;
use crate::{DiffTag, PartKind, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f32::consts::FRAC_PI_2;

const COLOR_AL_5052_SHEET: [f32; 3] = [0.24, 0.56, 0.62];
const COLOR_NURBS_SHROUD: [f32; 3] = [0.90, 0.44, 0.18];
const DENSITY_AL_5052: f32 = 2.68;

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
            base_thickness_mm: param(params, "base_thickness", d.base_thickness_mm)
                .clamp(10.0, 24.0),
            bore_diameter_mm: param(params, "bore_d", d.bore_diameter_mm).clamp(16.0, 26.0),
            pocket_depth_mm: param(params, "pocket_depth", d.pocket_depth_mm).clamp(3.0, 10.0),
            pocket_corner_r_mm: param(params, "pocket_r", d.pocket_corner_r_mm).clamp(2.0, 6.0),
            sheet_thickness_mm: param(params, "sheet_t", d.sheet_thickness_mm).clamp(1.2, 3.5),
            bend_radius_mm: param(params, "bend_r", d.bend_radius_mm).clamp(1.5, 5.0),
            rib_fillet_r_start_mm: param(params, "rib_r_start", d.rib_fillet_r_start_mm)
                .clamp(1.0, 3.0),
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
    let fillet_patch = rolling_ball_variable_fillet(&s_deck, &s_wall, &spine_seed, &fillet_law, 11)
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
    let mut cnc_base = extrude(
        &Profile2D::rounded_rect(base_l, base_w, 6.0),
        base_h,
        "cnc_base",
    )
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
        } else if matches!(f.surface, AnalyticSurface::Plane { origin, normal, .. } if normal.z < -0.95 && origin.z.abs() < 0.2)
        {
            "bottom"
        } else if matches!(f.surface, AnalyticSurface::Plane { origin, normal, .. } if normal.z > 0.95 && (origin.z - base_h).abs() < 0.2)
        {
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
    sheet_gusset = add_bore(
        &sheet_gusset,
        BoreSpec::through("flange_hole_l", [-mount_x, mount_y], 4.5),
    )
    .expect("sheet_gusset flange_hole_l");
    sheet_gusset = add_bore(
        &sheet_gusset,
        BoreSpec::through("flange_hole_r", [mount_x, mount_y], 4.5),
    )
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
    sheet_gusset = add_bore(
        &sheet_gusset,
        BoreSpec::through("bend_relief_l", [-relief_x, relief_y], 2.4),
    )
    .expect("sheet_gusset bend_relief_l");
    sheet_gusset = add_bore(
        &sheet_gusset,
        BoreSpec::through("bend_relief_r", [relief_x, relief_y], 2.4),
    )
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

    let bolt_fl = make_bolt(
        "bolt_fl",
        "DIN 912 M4×12 (Front-Left)",
        -mount_x,
        -mount_y,
        base_h + 0.08,
    );
    let bolt_fr = make_bolt(
        "bolt_fr",
        "DIN 912 M4×12 (Front-Right)",
        mount_x,
        -mount_y,
        base_h + 0.08,
    );
    let bolt_rl = make_bolt(
        "bolt_rl",
        "DIN 912 M4×12 (Rear-Left)",
        -mount_x,
        mount_y,
        z_flange_top + 0.08,
    );
    let bolt_rr = make_bolt(
        "bolt_rr",
        "DIN 912 M4×12 (Rear-Right)",
        mount_x,
        mount_y,
        z_flange_top + 0.08,
    );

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
) -> (
    Vec<BRepSolid>,
    Vec<TrimmedNurbsFace>,
    Vec<StepPmiAnnotation>,
) {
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
