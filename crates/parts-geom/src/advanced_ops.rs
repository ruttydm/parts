use crate::boolean3d::boolean_subtract;
use crate::brep::{AnalyticSurface, BRepSolid, CoEdge, EdgeCurve, FaceLineage, FaceLoop};
use crate::ops::{
    BoreSpec, add_bore, cone_solid, cylinder_solid, extract_face_hole_contours_2d,
    extract_top_face_contour_2d, extrude, revolve, shell_open_top, translate,
};
use crate::profile2d::{Contour2D, ContourKind, Profile2D, Vec2, triangulate_polygon_with_holes};
use crate::{DiffTag, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

// ============================================================================
// 1. Helical Sweeps & ISO 68-1 60° Metric Threads
// ============================================================================

/// Specification for generating a true 3D watertight ISO 68-1 60° metric screw thread.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ThreadSpec {
    pub major_d: f32,
    pub pitch: f32,
    pub length: f32,
    pub turns: Option<f32>,
    pub external: bool,
    pub lead_in_chamfer: bool,
}

impl ThreadSpec {
    /// Standard external ISO metric coarse/fine thread (e.g. M8×1.25, M10×1.5, M20×2.5).
    pub fn external_metric(major_d: f32, pitch: f32, length: f32) -> Self {
        Self {
            major_d,
            pitch,
            length,
            turns: None,
            external: true,
            lead_in_chamfer: true,
        }
    }

    /// Standard internal ISO metric threaded sleeve / nut blank.
    pub fn internal_metric(major_d: f32, pitch: f32, length: f32) -> Self {
        Self {
            major_d,
            pitch,
            length,
            turns: None,
            external: false,
            lead_in_chamfer: true,
        }
    }
}

/// Generate a genuine watertight 3D helical ISO 68-1 60° trapezoidal-crest/root metric screw
/// thread solid with smooth lead-in/lead-out transitions, accurate core cylinder, optional 45°
/// lead-in chamfer, and semantic faces:
/// `<name>.thread_flank_upper`, `<name>.thread_flank_lower`, `<name>.crest`, `<name>.core`,
/// `<name>.top`, `<name>.bottom`.
pub fn helical_thread(spec: &ThreadSpec, name: &str) -> Result<BRepSolid, String> {
    if spec.major_d <= 0.5 || !spec.major_d.is_finite() {
        return Err(format!(
            "helical_thread: major_d must be > 0.5 mm, got {}",
            spec.major_d
        ));
    }
    if spec.pitch <= 0.1 || !spec.pitch.is_finite() {
        return Err(format!(
            "helical_thread: pitch must be > 0.1 mm, got {}",
            spec.pitch
        ));
    }
    if spec.length <= 0.5 || !spec.length.is_finite() {
        return Err(format!(
            "helical_thread: length must be > 0.5 mm, got {}",
            spec.length
        ));
    }

    // ISO 68-1 exact 60° profile geometry:
    // H = sqrt(3)/2 * P, minor radius = R_maj - 5/8 * H
    let r_maj = spec.major_d * 0.5;
    let h_iso = 0.866_025_4 * spec.pitch;
    let max_depth = (r_maj * 0.42).min(0.625 * h_iso);
    let r_min = (r_maj - max_depth).max(0.25);
    let thread_depth = (r_maj - r_min).max(0.05);

    let length = spec.length;
    let cham = if spec.lead_in_chamfer {
        (thread_depth * 0.55)
            .min(length * 0.10)
            .min(r_min * 0.35)
            .max(0.0)
    } else {
        0.0
    };

    let z_bot_core = cham;
    let z_top_core = length - cham;
    let usable_h = z_top_core - z_bot_core;
    if usable_h <= 0.25 {
        return Err("helical_thread: usable thread length too small".into());
    }

    // Determine effective pitch & integer helical turn count `n_turns >= 2` so bottom/top wrap
    // seams stay strictly within [z_bot_core, z_top_core] with clean lead-in & lead-out fade!
    let eff_pitch = spec.pitch.min(usable_h / 3.25);
    let max_turns = (((usable_h - 0.2 * eff_pitch) / eff_pitch).floor() as i32 - 1).max(2) as usize;
    let n_turns = match spec.turns {
        Some(req) if req.is_finite() && req > 0.5 => (req.round() as usize).clamp(2, max_turns),
        _ => max_turns,
    };

    // Center the helical span vertically inside [z_bot_core, z_top_core]
    let total_helix_span = (n_turns as f32 + 1.0) * eff_pitch;
    let z0_start = z_bot_core + 0.5 * (usable_h - total_helix_span).max(0.08 * eff_pitch);

    // Circumferential discretization (24 segments = 15° steps; accurate & fast for 5k corpus)
    let n_seg: usize = 24;
    let p_steps: usize = 4; // 0=root_start, 1=lower_flank_start, 2=crest_start, 3=upper_flank_start
    // Exact ISO 68-1 fractional axial positions within one pitch P:
    // [0.0000 -> 0.2500] root core (P/4)
    // [0.2500 -> 0.5625] lower 30° flank (5P/16)
    // [0.5625 -> 0.6875] crest flat (P/8)
    // [0.6875 -> 1.0000] upper 30° flank (5P/16)
    const U_PROF: [f32; 4] = [0.0, 0.25, 0.5625, 0.6875];
    const R_FRAC: [f32; 4] = [0.0, 0.0, 1.0, 1.0];

    let total_rows_k0 = (n_turns + 1) * p_steps + 1; // rows 0..=(T+1)*4 at seam k=0
    let total_rows_int = n_turns * p_steps + 1; // rows 0..=T*4 at k=1..N-1

    // Smooth lead-in/lead-out fade ensuring ALL seam transition vertices sit cleanly on base radius
    let z_fade_lo = z0_start + 1.02 * eff_pitch;
    let z_fade_hi = z0_start + (n_turns as f32 - 0.02) * eff_pitch;
    let ramp = (0.45 * eff_pitch).min(0.45 * (z_fade_hi - z_fade_lo).max(1e-3));

    let fade_at_z = |z: f32| -> f32 {
        if z <= z_fade_lo || z >= z_fade_hi {
            0.0
        } else if z < z_fade_lo + ramp {
            let t = (z - z_fade_lo) / ramp;
            0.5 - 0.5 * (PI * t).cos()
        } else if z > z_fade_hi - ramp {
            let t = (z_fade_hi - z) / ramp;
            0.5 - 0.5 * (PI * t).cos()
        } else {
            1.0
        }
    };

    let mut solid = BRepSolid::new(name);
    let mut cos_t = Vec::with_capacity(n_seg);
    let mut sin_t = Vec::with_capacity(n_seg);
    for k in 0..n_seg {
        let th = (k as f32 / n_seg as f32) * TAU;
        cos_t.push(th.cos());
        sin_t.push(th.sin());
    }

    let base_r = if spec.external { r_min } else { r_maj };

    // Allocate helical grid vertices: H[k][row]
    let mut h_verts: Vec<Vec<u32>> = Vec::with_capacity(n_seg);
    for k in 0..n_seg {
        let rows = if k == 0 {
            total_rows_k0
        } else {
            total_rows_int
        };
        let mut col = Vec::with_capacity(rows);
        for row in 0..rows {
            let turn = (row / p_steps) as f32;
            let p = row % p_steps;
            let z = z0_start + (turn + U_PROF[p] + (k as f32 / n_seg as f32)) * eff_pitch;
            let f = if k == 0 && (row <= p_steps || row >= n_turns * p_steps) {
                0.0
            } else {
                fade_at_z(z)
            };
            let r = if spec.external {
                r_min + f * thread_depth * R_FRAC[p]
            } else {
                r_maj - f * thread_depth * R_FRAC[p]
            };
            let vid = solid.add_vertex(Vec3::new(r * cos_t[k], r * sin_t[k], z));
            col.push(vid);
        }
        h_verts.push(col);
    }

    // Bottom & top core rings at z_bot_core and z_top_core
    let mut bot_core = Vec::with_capacity(n_seg);
    let mut top_core = Vec::with_capacity(n_seg);
    for k in 0..n_seg {
        bot_core.push(solid.add_vertex(Vec3::new(
            base_r * cos_t[k],
            base_r * sin_t[k],
            z_bot_core,
        )));
        top_core.push(solid.add_vertex(Vec3::new(
            base_r * cos_t[k],
            base_r * sin_t[k],
            z_top_core,
        )));
    }

    // Optional chamfer end rings at z = 0 and z = length
    let (bot_end, top_end) = if cham > 1e-4 {
        let r_ch = if spec.external {
            (r_min - cham).max(0.2)
        } else {
            r_maj + cham * 0.6
        };
        let mut be = Vec::with_capacity(n_seg);
        let mut te = Vec::with_capacity(n_seg);
        for k in 0..n_seg {
            be.push(solid.add_vertex(Vec3::new(r_ch * cos_t[k], r_ch * sin_t[k], 0.0)));
            te.push(solid.add_vertex(Vec3::new(r_ch * cos_t[k], r_ch * sin_t[k], length)));
        }
        (be, te)
    } else {
        (bot_core.clone(), top_core.clone())
    };

    // Collect tagged triangles `(v0, v1, v2, role)` for outward-oriented external shell
    // (or flipped inward for internal thread surrounded by outer cylinder!)
    let mut tris: Vec<(u32, u32, u32, &'static str)> =
        Vec::with_capacity(n_turns * p_steps * n_seg * 2 + n_seg * 16);

    let push_tri = |list: &mut Vec<(u32, u32, u32, &'static str)>,
                    a: u32,
                    b: u32,
                    c: u32,
                    role: &'static str,
                    flip: bool| {
        if flip {
            list.push((a, c, b, role));
        } else {
            list.push((a, b, c, role));
        }
    };
    let push_quad = |list: &mut Vec<(u32, u32, u32, &'static str)>,
                     a: u32,
                     b: u32,
                     c: u32,
                     d: u32,
                     role: &'static str,
                     flip: bool| {
        push_tri(list, a, b, c, role, flip);
        push_tri(list, a, c, d, role, flip);
    };

    let flip_helix = !spec.external;

    // 1. Main helical thread ribbon (exact 1:1 edge pairing around periodic wrap!)
    const STRIP_ROLES: [&str; 4] = ["core", "thread_flank_lower", "crest", "thread_flank_upper"];
    for row in 0..(n_turns * p_steps) {
        let role = STRIP_ROLES[row % p_steps];
        for k in 0..n_seg {
            let v00 = h_verts[k][row];
            let v01 = h_verts[k][row + 1];
            let (v10, v11) = if k + 1 < n_seg {
                (h_verts[k + 1][row], h_verts[k + 1][row + 1])
            } else {
                (h_verts[0][row + p_steps], h_verts[0][row + p_steps + 1])
            };
            push_quad(&mut tris, v00, v10, v11, v01, role, flip_helix);
        }
    }

    // 2. Bottom cylindrical skirt stitching `bot_core` cleanly to bottom helical boundary + seam
    for k in 0..(n_seg - 1) {
        push_quad(
            &mut tris,
            bot_core[k],
            bot_core[k + 1],
            h_verts[k + 1][0],
            h_verts[k][0],
            "core",
            flip_helix,
        );
    }
    // Seam fan at k = n_seg - 1 closing B[N-1] -> B[0] -> H[0][0..=4] -> H[N-1][0]
    let anchor_bot = h_verts[n_seg - 1][0];
    push_tri(
        &mut tris,
        anchor_bot,
        bot_core[n_seg - 1],
        bot_core[0],
        "core",
        flip_helix,
    );
    push_tri(
        &mut tris,
        anchor_bot,
        bot_core[0],
        h_verts[0][0],
        "core",
        flip_helix,
    );
    for p in 0..p_steps {
        push_tri(
            &mut tris,
            anchor_bot,
            h_verts[0][p],
            h_verts[0][p + 1],
            "core",
            flip_helix,
        );
    }

    // 3. Top cylindrical skirt stitching top helical boundary + seam cleanly to `top_core`
    let top_row = n_turns * p_steps;
    for k in 0..(n_seg - 1) {
        push_quad(
            &mut tris,
            h_verts[k][top_row],
            h_verts[k + 1][top_row],
            top_core[k + 1],
            top_core[k],
            "core",
            flip_helix,
        );
    }
    let anchor_top = top_core[n_seg - 1];
    push_tri(
        &mut tris,
        anchor_top,
        h_verts[n_seg - 1][top_row],
        h_verts[0][top_row + p_steps],
        "core",
        flip_helix,
    );
    for p in (0..p_steps).rev() {
        push_tri(
            &mut tris,
            anchor_top,
            h_verts[0][top_row + p + 1],
            h_verts[0][top_row + p],
            "core",
            flip_helix,
        );
    }
    push_tri(
        &mut tris,
        anchor_top,
        h_verts[0][top_row],
        top_core[0],
        "core",
        flip_helix,
    );

    // 4. Optional bottom & top lead-in chamfer rings
    if cham > 1e-4 {
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            push_quad(
                &mut tris,
                bot_end[k],
                bot_end[kn],
                bot_core[kn],
                bot_core[k],
                "core",
                flip_helix,
            );
            push_quad(
                &mut tris,
                top_core[k],
                top_core[kn],
                top_end[kn],
                top_end[k],
                "core",
                flip_helix,
            );
        }
    }

    // 5. Close ends: solid planar disks for external bolt, OR outer sleeve + annular caps for internal nut!
    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);

    if spec.external {
        emit_faceted_triangles(&mut solid, &mut edge_map, &tris, name, "helical_thread");
        // Single planar bottom cap (`z = 0`, normal `-Z`, CW from +Z)
        let mut bot_ces = Vec::with_capacity(n_seg);
        for k in (0..n_seg).rev() {
            let kn = (k + 1) % n_seg;
            bot_ces.push(intern_coedge(
                &mut solid,
                &mut edge_map,
                bot_end[kn],
                bot_end[k],
            ));
        }
        solid.add_face(
            format!("{name}.bottom"),
            FaceLineage::new("helical_thread", "bottom"),
            AnalyticSurface::Plane {
                origin: Vec3::ZERO,
                normal: Vec3::new(0.0, 0.0, -1.0),
                u_axis: Vec3::X,
            },
            vec![FaceLoop {
                coedges: bot_ces,
                is_outer: true,
            }],
            solid.color,
            None,
            DiffTag::Unchanged,
        );

        // Single planar top cap (`z = length`, normal `+Z`, CCW from +Z)
        let mut top_ces = Vec::with_capacity(n_seg);
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            top_ces.push(intern_coedge(
                &mut solid,
                &mut edge_map,
                top_end[k],
                top_end[kn],
            ));
        }
        solid.add_face(
            format!("{name}.top"),
            FaceLineage::new("helical_thread", "top"),
            AnalyticSurface::Plane {
                origin: Vec3::new(0.0, 0.0, length),
                normal: Vec3::Z,
                u_axis: Vec3::X,
            },
            vec![FaceLoop {
                coedges: top_ces,
                is_outer: true,
            }],
            solid.color,
            None,
            DiffTag::Unchanged,
        );
    } else {
        // Internal metric thread sleeve: add outer cylinder wall + annular bottom & top caps
        let r_out = r_maj + (1.6 * spec.pitch).max(1.8) + cham;
        let mut out_bot = Vec::with_capacity(n_seg);
        let mut out_top = Vec::with_capacity(n_seg);
        for k in 0..n_seg {
            out_bot.push(solid.add_vertex(Vec3::new(r_out * cos_t[k], r_out * sin_t[k], 0.0)));
            out_top.push(solid.add_vertex(Vec3::new(r_out * cos_t[k], r_out * sin_t[k], length)));
        }
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            // Outer cylinder wall (outward)
            push_quad(
                &mut tris,
                out_bot[k],
                out_bot[kn],
                out_top[kn],
                out_top[k],
                "outer",
                false,
            );
        }
        emit_faceted_triangles(&mut solid, &mut edge_map, &tris, name, "helical_thread");

        // Annular bottom face (`z = 0`, normal `-Z`: outer CW, inner CCW!)
        let mut bot_outer_ces = Vec::with_capacity(n_seg);
        let mut bot_inner_ces = Vec::with_capacity(n_seg);
        for k in (0..n_seg).rev() {
            let kn = (k + 1) % n_seg;
            bot_outer_ces.push(intern_coedge(
                &mut solid,
                &mut edge_map,
                out_bot[kn],
                out_bot[k],
            ));
        }
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            bot_inner_ces.push(intern_coedge(
                &mut solid,
                &mut edge_map,
                bot_end[k],
                bot_end[kn],
            ));
        }
        solid.add_face(
            format!("{name}.bottom"),
            FaceLineage::new("helical_thread", "bottom"),
            AnalyticSurface::Plane {
                origin: Vec3::ZERO,
                normal: Vec3::new(0.0, 0.0, -1.0),
                u_axis: Vec3::X,
            },
            vec![
                FaceLoop {
                    coedges: bot_outer_ces,
                    is_outer: true,
                },
                FaceLoop {
                    coedges: bot_inner_ces,
                    is_outer: false,
                },
            ],
            solid.color,
            None,
            DiffTag::Unchanged,
        );

        // Annular top face (`z = length`, normal `+Z`: outer CCW, inner CW!)
        let mut top_outer_ces = Vec::with_capacity(n_seg);
        let mut top_inner_ces = Vec::with_capacity(n_seg);
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            top_outer_ces.push(intern_coedge(
                &mut solid,
                &mut edge_map,
                out_top[k],
                out_top[kn],
            ));
        }
        for k in (0..n_seg).rev() {
            let kn = (k + 1) % n_seg;
            top_inner_ces.push(intern_coedge(
                &mut solid,
                &mut edge_map,
                top_end[kn],
                top_end[k],
            ));
        }
        solid.add_face(
            format!("{name}.top"),
            FaceLineage::new("helical_thread", "top"),
            AnalyticSurface::Plane {
                origin: Vec3::new(0.0, 0.0, length),
                normal: Vec3::Z,
                u_axis: Vec3::X,
            },
            vec![
                FaceLoop {
                    coedges: top_outer_ces,
                    is_outer: true,
                },
                FaceLoop {
                    coedges: top_inner_ces,
                    is_outer: false,
                },
            ],
            solid.color,
            None,
            DiffTag::Unchanged,
        );
    }

    Ok(solid)
}

/// Sweep any closed 2D cross-section `section_rz` (local `(dr, dz)` offsets around the helix
/// centerline at `radius`) along a 3D helix of `pitch` mm/turn for `turns` revolutions,
/// producing a closed watertight manifold solid with exact planar end caps.
pub fn sweep_helix(
    section_rz: &[(f32, f32)],
    radius: f32,
    pitch: f32,
    turns: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    if radius <= 0.1 || !radius.is_finite() {
        return Err(format!(
            "sweep_helix: radius must be > 0.1 mm, got {radius}"
        ));
    }
    if pitch.abs() < 0.05 || !pitch.is_finite() {
        return Err(format!("sweep_helix: pitch must be non-zero, got {pitch}"));
    }
    if turns <= 0.05 || !turns.is_finite() {
        return Err(format!("sweep_helix: turns must be > 0.05, got {turns}"));
    }

    // Deduplicate and ensure CCW in (dr, dz)
    let mut prof: Vec<(f32, f32)> = Vec::with_capacity(section_rz.len());
    for &(dr, dz) in section_rz {
        if !dr.is_finite() || !dz.is_finite() {
            return Err("sweep_helix: non-finite section coordinate".into());
        }
        if radius + dr <= 0.05 {
            return Err(format!(
                "sweep_helix: section extends past Z axis (radius={radius}, dr={dr})"
            ));
        }
        if prof
            .last()
            .is_none_or(|&(pr, pz)| (dr - pr).hypot(dz - pz) > 1e-4)
        {
            prof.push((dr, dz));
        }
    }
    if prof.len() >= 2 {
        let f = prof[0];
        let l = *prof.last().unwrap();
        if (f.0 - l.0).hypot(f.1 - l.1) <= 1e-4 {
            prof.pop();
        }
    }
    if prof.len() < 3 {
        return Err("sweep_helix: section_rz must have at least 3 distinct points".into());
    }

    let mut area2 = 0.0f64;
    for i in 0..prof.len() {
        let (r0, z0) = prof[i];
        let (r1, z1) = prof[(i + 1) % prof.len()];
        area2 += (r0 as f64) * (z1 as f64) - (r1 as f64) * (z0 as f64);
    }
    if area2.abs() < 1e-6 {
        return Err("sweep_helix: section_rz has zero area".into());
    }
    if area2 < 0.0 {
        prof.reverse();
    }

    let segs_per_turn = 24usize;
    let n_steps = ((turns * segs_per_turn as f32).ceil() as usize).clamp(12, 360);
    let m = prof.len();

    let mut solid = BRepSolid::new(name);
    let mut rings: Vec<Vec<u32>> = Vec::with_capacity(n_steps + 1);
    for s in 0..=n_steps {
        let frac = s as f32 / n_steps as f32;
        let th = frac * turns * TAU;
        let (st, ct) = th.sin_cos();
        let zc = frac * turns * pitch;
        let mut ring = Vec::with_capacity(m);
        for &(dr, dz) in &prof {
            let r = radius + dr;
            ring.push(solid.add_vertex(Vec3::new(r * ct, r * st, zc + dz)));
        }
        rings.push(ring);
    }

    let mut tris: Vec<(u32, u32, u32, &'static str)> = Vec::with_capacity(n_steps * m * 2);
    for s in 0..n_steps {
        for i in 0..m {
            let j = (i + 1) % m;
            let a = rings[s][i];
            let b = rings[s + 1][i];
            let c = rings[s + 1][j];
            let d = rings[s][j];
            tris.push((a, b, c, "helix"));
            tris.push((a, c, d, "helix"));
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
    emit_faceted_triangles(&mut solid, &mut edge_map, &tris, name, "sweep_helix");

    // Start planar cap at theta = 0 (normal -Y, boundary loop CCW in (dr, dz) = rings[0][i] -> rings[0][j]!)
    let mut start_ces = Vec::with_capacity(m);
    for i in 0..m {
        let j = (i + 1) % m;
        start_ces.push(intern_coedge(
            &mut solid,
            &mut edge_map,
            rings[0][i],
            rings[0][j],
        ));
    }
    solid.add_face(
        format!("{name}.cap_start"),
        FaceLineage::new("sweep_helix", "cap_start"),
        AnalyticSurface::Plane {
            origin: Vec3::new(radius, 0.0, 0.0),
            normal: Vec3::new(0.0, -1.0, 0.0),
            u_axis: Vec3::X,
        },
        vec![FaceLoop {
            coedges: start_ces,
            is_outer: true,
        }],
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    // End planar cap at theta = turns * TAU (normal +e_theta = (-sin, cos, 0), boundary reversed!)
    let end_th = turns * TAU;
    let (se, ce) = end_th.sin_cos();
    let end_ring = &rings[n_steps];
    let mut end_ces = Vec::with_capacity(m);
    for i in (0..m).rev() {
        let j = (i + 1) % m;
        end_ces.push(intern_coedge(
            &mut solid,
            &mut edge_map,
            end_ring[j],
            end_ring[i],
        ));
    }
    solid.add_face(
        format!("{name}.cap_end"),
        FaceLineage::new("sweep_helix", "cap_end"),
        AnalyticSurface::Plane {
            origin: Vec3::new(radius * ce, radius * se, turns * pitch),
            normal: Vec3::new(-se, ce, 0.0),
            u_axis: Vec3::new(ce, se, 0.0),
        },
        vec![FaceLoop {
            coedges: end_ces,
            is_outer: true,
        }],
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    Ok(solid)
}

// ============================================================================
// 2. Multi-Section B-Rep Loft
// ============================================================================

/// Planar cross-section station for [`loft`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoftSection {
    pub profile: Profile2D,
    pub z: f32,
    pub offset_xy: [f32; 2],
    pub rot_deg: f32,
    pub scale: f32,
}

impl LoftSection {
    pub fn new(profile: Profile2D, z: f32) -> Self {
        Self {
            profile,
            z,
            offset_xy: [0.0, 0.0],
            rot_deg: 0.0,
            scale: 1.0,
        }
    }
}

/// Smoothly loft a watertight multi-section B-rep solid through 2 or more planar cross-sections
/// at arbitrary Z heights, XY offsets, rotations, and scales. Preserves exact analytic `Cylinder`
/// / `Cone` surfaces for concentric circular 2-section lofts, and aligns general sections by
/// minimum-twist arc-length resampling with `<name>.bottom`, `<name>.top`, and `<name>.skin` faces.
pub fn loft(sections: &[LoftSection], name: &str) -> Result<BRepSolid, String> {
    if sections.len() < 2 {
        return Err("loft requires at least 2 sections".into());
    }

    // Validate sections & ensure strictly increasing Z order
    let mut ordered: Vec<&LoftSection> = sections.iter().collect();
    for s in &ordered {
        if !s.z.is_finite() || !s.scale.is_finite() || s.scale <= 1e-4 {
            return Err(format!(
                "loft section has invalid z={} or scale={}",
                s.z, s.scale
            ));
        }
        if s.profile.outer.points.len() < 3 {
            return Err("loft section outer contour has fewer than 3 points".into());
        }
    }
    ordered.sort_by(|a, b| a.z.total_cmp(&b.z));
    for w in ordered.windows(2) {
        if w[1].z - w[0].z <= 1e-4 {
            return Err(format!(
                "loft sections must have strictly distinct Z heights ({} vs {})",
                w[0].z, w[1].z
            ));
        }
    }

    // Analytic fast path: 2 concentric circular sections with no holes -> exact Cylinder or Cone!
    if ordered.len() == 2
        && ordered[0].profile.holes.is_empty()
        && ordered[1].profile.holes.is_empty()
        && let (
            ContourKind::Circle {
                center: c0,
                radius: r0,
            },
            ContourKind::Circle {
                center: c1,
                radius: r1,
            },
        ) = (
            &ordered[0].profile.outer.kind,
            &ordered[1].profile.outer.kind,
        )
    {
        let p0 = c0
            .scale(ordered[0].scale)
            .rotate(ordered[0].rot_deg.to_radians())
            .add(Vec2::new(ordered[0].offset_xy[0], ordered[0].offset_xy[1]));
        let p1 = c1
            .scale(ordered[1].scale)
            .rotate(ordered[1].rot_deg.to_radians())
            .add(Vec2::new(ordered[1].offset_xy[0], ordered[1].offset_xy[1]));
        if p0.dist(p1) < 1e-3 {
            let rad0 = r0 * ordered[0].scale;
            let rad1 = r1 * ordered[1].scale;
            let h = ordered[1].z - ordered[0].z;
            let mut s = if (rad0 - rad1).abs() < 1e-4 {
                cylinder_solid(rad0 * 2.0, h, name)?
            } else {
                cone_solid(rad0 * 2.0, rad1 * 2.0, h, name)?
            };
            s = translate(&s, p0.x, p0.y, ordered[0].z);
            for f in &mut s.faces {
                if matches!(
                    f.surface,
                    AnalyticSurface::Cylinder { .. } | AnalyticSurface::Cone { .. }
                ) {
                    f.path = format!("{name}.skin");
                    f.lineage = FaceLineage::new("loft", "skin");
                }
            }
            return Ok(s);
        }
    }

    // Transform all outer contours into world XY
    let transformed_outers: Vec<Contour2D> = ordered
        .iter()
        .map(|s| transform_contour(&s.profile.outer, s.scale, s.rot_deg, s.offset_xy).ensure_ccw())
        .collect();

    // Check if ALL sections have the exact same hole count (e.g. hollow lofted duct)
    let n_holes = ordered[0].profile.holes.len();
    let loft_holes = n_holes > 0 && ordered.iter().all(|s| s.profile.holes.len() == n_holes);

    // Choose uniform resampling vertex count N preserving polygon corners cleanly when possible
    let n_outer: usize = choose_loft_ring_count(&transformed_outers);
    let mut outer_rings_2d: Vec<Vec<Vec2>> = transformed_outers
        .iter()
        .map(|c| resample_contour_arc_length(&c.points, n_outer))
        .collect();

    // Minimum-twist cyclic alignment between consecutive rings
    for s in 1..outer_rings_2d.len() {
        let prev = outer_rings_2d[s - 1].clone();
        align_ring_2d_min_twist(&prev, &mut outer_rings_2d[s]);
    }

    let mut solid = BRepSolid::new(name);
    let mut outer_vrings: Vec<Vec<u32>> = Vec::with_capacity(ordered.len());
    for (s, ring2d) in outer_rings_2d.iter().enumerate() {
        let z = ordered[s].z;
        let mut vr = Vec::with_capacity(n_outer);
        for &p in ring2d {
            vr.push(solid.add_vertex(Vec3::new(p.x, p.y, z)));
        }
        outer_vrings.push(vr);
    }

    let mut tris: Vec<(u32, u32, u32, &'static str)> =
        Vec::with_capacity((ordered.len() - 1) * n_outer * 2);

    for s in 0..(ordered.len() - 1) {
        let r0 = &outer_vrings[s];
        let r1 = &outer_vrings[s + 1];
        for i in 0..n_outer {
            let j = (i + 1) % n_outer;
            emit_best_diagonal_quad(&solid, &mut tris, r0[i], r0[j], r1[j], r1[i], "skin");
        }
    }

    // Optional inner lofted hole channels
    let mut hole_vrings_all: Vec<Vec<Vec<u32>>> = Vec::new();
    if loft_holes {
        for hi in 0..n_holes {
            let h_contours: Vec<Contour2D> = ordered
                .iter()
                .map(|s| {
                    transform_contour(&s.profile.holes[hi], s.scale, s.rot_deg, s.offset_xy)
                        .ensure_ccw()
                })
                .collect();
            let nh = choose_loft_ring_count(&h_contours);
            let mut h_rings: Vec<Vec<Vec2>> = h_contours
                .iter()
                .map(|c| resample_contour_arc_length(&c.points, nh))
                .collect();
            for s in 1..h_rings.len() {
                let prev = h_rings[s - 1].clone();
                align_ring_2d_min_twist(&prev, &mut h_rings[s]);
            }
            let mut h_vr: Vec<Vec<u32>> = Vec::with_capacity(ordered.len());
            for (s, ring2d) in h_rings.iter().enumerate() {
                let z = ordered[s].z;
                let mut vr = Vec::with_capacity(nh);
                for &p in ring2d {
                    vr.push(solid.add_vertex(Vec3::new(p.x, p.y, z)));
                }
                h_vr.push(vr);
            }
            for s in 0..(ordered.len() - 1) {
                let r0 = &h_vr[s];
                let r1 = &h_vr[s + 1];
                for i in 0..nh {
                    let j = (i + 1) % nh;
                    // Inward-facing hole wall: reversed horizontal order!
                    emit_best_diagonal_quad(&solid, &mut tris, r0[j], r0[i], r1[i], r1[j], "inner");
                }
            }
            hole_vrings_all.push(h_vr);
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
    emit_faceted_triangles(&mut solid, &mut edge_map, &tris, name, "loft");

    // Bottom cap (`z = ordered[0].z`, normal `-Z`)
    let bot_ring = &outer_vrings[0];
    let mut bot_loops = vec![FaceLoop {
        coedges: (0..n_outer)
            .rev()
            .map(|i| {
                intern_coedge(
                    &mut solid,
                    &mut edge_map,
                    bot_ring[(i + 1) % n_outer],
                    bot_ring[i],
                )
            })
            .collect(),
        is_outer: true,
    }];
    for h_vr in &hole_vrings_all {
        let hr = &h_vr[0];
        let nh = hr.len();
        bot_loops.push(FaceLoop {
            coedges: (0..nh)
                .map(|i| intern_coedge(&mut solid, &mut edge_map, hr[i], hr[(i + 1) % nh]))
                .collect(),
            is_outer: false,
        });
    }
    solid.add_face(
        format!("{name}.bottom"),
        FaceLineage::new("loft", "bottom"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, ordered[0].z),
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        bot_loops,
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    // Top cap (`z = ordered.last().z`, normal `+Z`)
    let top_ring = outer_vrings.last().unwrap();
    let mut top_loops = vec![FaceLoop {
        coedges: (0..n_outer)
            .map(|i| {
                intern_coedge(
                    &mut solid,
                    &mut edge_map,
                    top_ring[i],
                    top_ring[(i + 1) % n_outer],
                )
            })
            .collect(),
        is_outer: true,
    }];
    for h_vr in &hole_vrings_all {
        let hr = h_vr.last().unwrap();
        let nh = hr.len();
        top_loops.push(FaceLoop {
            coedges: (0..nh)
                .rev()
                .map(|i| intern_coedge(&mut solid, &mut edge_map, hr[(i + 1) % nh], hr[i]))
                .collect(),
            is_outer: false,
        });
    }
    solid.add_face(
        format!("{name}.top"),
        FaceLineage::new("loft", "top"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, ordered.last().unwrap().z),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        top_loops,
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    Ok(solid)
}

// ============================================================================
// 3. Draft Angles (`draft_extrude`)
// ============================================================================

/// Extrude any 2D planar profile along `+Z` (`z in [0, height]`) with a uniform draft angle
/// `draft_deg` (e.g. `-20°..+20°`; positive tapers inward toward `+Z`, negative flares outward).
/// Emits exact analytic `Cone` faces for circular contours and exact tilted planar walls for
/// polygonal profiles!
pub fn draft_extrude(
    profile: &Profile2D,
    height: f32,
    draft_deg: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    if height <= 1e-4 || !height.is_finite() {
        return Err(format!(
            "draft_extrude: height must be positive, got {height}"
        ));
    }
    if !draft_deg.is_finite() || draft_deg.abs() >= 45.0 {
        return Err(format!(
            "draft_extrude: draft_deg must be in (-45, 45), got {draft_deg}"
        ));
    }
    if draft_deg.abs() < 1e-4 {
        return extrude(profile, height, name);
    }

    let delta = height * draft_deg.to_radians().tan();

    // Exact analytic Cone fast-path for circular contours!
    if let ContourKind::Circle { center, radius } = profile.outer.kind {
        let r_top = radius - delta;
        if r_top <= 0.05 {
            return Err(format!(
                "draft_extrude: draft angle {draft_deg}° collapses top circle (r_bot={radius}, r_top={r_top})"
            ));
        }
        let mut solid = cone_solid(radius * 2.0, r_top * 2.0, height, name)?;
        if center.x.abs() > 1e-5 || center.y.abs() > 1e-5 {
            solid = translate(&solid, center.x, center.y, 0.0);
        }
        // Re-apply circular through-holes if any
        for (hi, h) in profile.holes.iter().enumerate() {
            if let ContourKind::Circle {
                center: hc,
                radius: hr,
            } = h.kind
                && hr < r_top.min(radius) - 0.15
            {
                let hname = h.name.clone().unwrap_or_else(|| format!("hole[{hi}]"));
                solid = add_bore(&solid, BoreSpec::through(hname, [hc.x, hc.y], hr * 2.0))?;
            }
        }
        return Ok(solid);
    }

    // Compute exact offset top profile
    let bot_outer = profile.outer.clone().ensure_ccw();
    let top_outer = bot_outer.offset(-delta).ensure_ccw();
    if top_outer.signed_area().abs() < 1e-2 || top_outer.points.len() < 3 {
        return Err(format!(
            "draft_extrude: draft angle {draft_deg}° collapses outer profile"
        ));
    }

    // Check if top & bottom outer contours have matching vertex counts and strictly parallel edges
    // -> emit exact single-quad planar walls (zero extra triangles)!
    let mut holes_ok = true;
    let mut top_holes = Vec::with_capacity(profile.holes.len());
    for h in &profile.holes {
        let bh = h.clone().ensure_ccw();
        let th = bh.offset(delta).ensure_ccw(); // Holes draft oppositely (widening upward when draft > 0)
        if th.signed_area().abs() < 1e-2 || th.points.len() != bh.points.len() {
            holes_ok = false;
            break;
        }
        // Verify hole stays strictly inside top outer contour
        if !th.points.iter().all(|&p| top_outer.contains_point(p)) {
            holes_ok = false;
            break;
        }
        top_holes.push(th);
    }

    if top_outer.points.len() == bot_outer.points.len() && holes_ok {
        // Verify every edge direction stays aligned (no inverted miter edge)
        let n = bot_outer.points.len();
        let aligned = (0..n).all(|i| {
            let j = (i + 1) % n;
            let eb = bot_outer.points[j].sub(bot_outer.points[i]);
            let et = top_outer.points[j].sub(top_outer.points[i]);
            eb.dot(et) > 1e-5
        });
        if aligned {
            return build_matched_draft_solid(
                &bot_outer,
                &top_outer,
                &profile.holes,
                &top_holes,
                height,
                name,
            );
        }
    }

    // Fallback when draft changes polygon corner count: clean 2-section loft!
    let top_prof = Profile2D {
        outer: top_outer,
        holes: if holes_ok {
            top_holes.into_iter().map(|h| h.ensure_cw()).collect()
        } else {
            Vec::new()
        },
    };
    let bot_prof = Profile2D {
        outer: bot_outer,
        holes: if holes_ok {
            profile.holes.clone()
        } else {
            Vec::new()
        },
    };
    loft(
        &[
            LoftSection::new(bot_prof, 0.0),
            LoftSection::new(top_prof, height),
        ],
        name,
    )
}

fn build_matched_draft_solid(
    bot_outer: &Contour2D,
    top_outer: &Contour2D,
    bot_holes: &[Contour2D],
    top_holes: &[Contour2D],
    height: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    let mut solid = BRepSolid::new(name);
    let color = solid.color;

    let build_ring_band = |solid: &mut BRepSolid,
                           bot_pts: &[Vec2],
                           top_pts: &[Vec2],
                           is_hole: bool,
                           prefix: &str|
     -> (FaceLoop, FaceLoop) {
        let n = bot_pts.len();
        let mut vb = Vec::with_capacity(n);
        let mut vt = Vec::with_capacity(n);
        for i in 0..n {
            vb.push(solid.add_vertex(Vec3::new(bot_pts[i].x, bot_pts[i].y, 0.0)));
            vt.push(solid.add_vertex(Vec3::new(top_pts[i].x, top_pts[i].y, height)));
        }
        let mut eb = Vec::with_capacity(n);
        let mut et = Vec::with_capacity(n);
        let mut ev = Vec::with_capacity(n);
        for i in 0..n {
            let j = (i + 1) % n;
            eb.push(solid.add_edge(vb[i], vb[j], EdgeCurve::Line));
            et.push(solid.add_edge(vt[i], vt[j], EdgeCurve::Line));
            ev.push(solid.add_edge(vb[i], vt[i], EdgeCurve::Line));
        }

        for i in 0..n {
            let j = (i + 1) % n;
            let p0 = solid.vertices[vb[i] as usize].pos;
            let p1 = solid.vertices[vb[j] as usize].pos;
            let p2 = solid.vertices[vt[i] as usize].pos;
            let u = p1.sub(p0).normalize();
            let raw_n = u.cross(p2.sub(p0)).normalize();
            let (normal, u_axis, coedges) = if is_hole {
                (
                    raw_n.scale(-1.0),
                    u.scale(-1.0),
                    vec![
                        CoEdge {
                            edge_id: eb[i],
                            reversed: true,
                        },
                        CoEdge {
                            edge_id: ev[i],
                            reversed: false,
                        },
                        CoEdge {
                            edge_id: et[i],
                            reversed: false,
                        },
                        CoEdge {
                            edge_id: ev[j],
                            reversed: true,
                        },
                    ],
                )
            } else {
                (
                    raw_n,
                    u,
                    vec![
                        CoEdge {
                            edge_id: eb[i],
                            reversed: false,
                        },
                        CoEdge {
                            edge_id: ev[j],
                            reversed: false,
                        },
                        CoEdge {
                            edge_id: et[i],
                            reversed: true,
                        },
                        CoEdge {
                            edge_id: ev[i],
                            reversed: true,
                        },
                    ],
                )
            };
            let role = format!("{prefix}[{i}]");
            solid.add_face(
                format!("{name}.{role}"),
                FaceLineage::new("draft_extrude", &role),
                AnalyticSurface::Plane {
                    origin: p0,
                    normal,
                    u_axis,
                },
                vec![FaceLoop {
                    coedges,
                    is_outer: true,
                }],
                color,
                None,
                DiffTag::Unchanged,
            );
        }

        if is_hole {
            (
                FaceLoop {
                    coedges: eb
                        .iter()
                        .map(|&id| CoEdge {
                            edge_id: id,
                            reversed: false,
                        })
                        .collect(),
                    is_outer: false,
                },
                FaceLoop {
                    coedges: et
                        .iter()
                        .rev()
                        .map(|&id| CoEdge {
                            edge_id: id,
                            reversed: true,
                        })
                        .collect(),
                    is_outer: false,
                },
            )
        } else {
            (
                FaceLoop {
                    coedges: eb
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
                    coedges: et
                        .iter()
                        .map(|&id| CoEdge {
                            edge_id: id,
                            reversed: false,
                        })
                        .collect(),
                    is_outer: true,
                },
            )
        }
    };

    let (bot_out_lp, top_out_lp) = build_ring_band(
        &mut solid,
        &bot_outer.points,
        &top_outer.points,
        false,
        "wall",
    );
    let mut bot_loops = vec![bot_out_lp];
    let mut top_loops = vec![top_out_lp];

    for (hi, (bh, th)) in bot_holes.iter().zip(top_holes.iter()).enumerate() {
        let bh_ccw = bh.clone().ensure_ccw();
        let th_ccw = th.clone().ensure_ccw();
        let (bl, tl) = build_ring_band(
            &mut solid,
            &bh_ccw.points,
            &th_ccw.points,
            true,
            &format!("hole[{hi}]"),
        );
        bot_loops.push(bl);
        top_loops.push(tl);
    }

    solid.add_face(
        format!("{name}.bottom"),
        FaceLineage::new("draft_extrude", "bottom"),
        AnalyticSurface::Plane {
            origin: Vec3::ZERO,
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        bot_loops,
        color,
        None,
        DiffTag::Unchanged,
    );
    solid.add_face(
        format!("{name}.top"),
        FaceLineage::new("draft_extrude", "top"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, height),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        top_loops,
        color,
        None,
        DiffTag::Unchanged,
    );

    Ok(solid)
}

// ============================================================================
// 4. General Multi-Face Shelling (`shell_solid`)
// ============================================================================

/// Hollow an extruded, prismatic, box, cylindrical, or lofted `BRepSolid` by removing one or more
/// named open faces (e.g. `["top"]`, `["top", "bottom"]`, `["top", "front"]`) with clean inner
/// cavity walls of exact `wall_thickness`.
pub fn shell_solid(
    solid: &BRepSolid,
    wall_thickness: f32,
    open_faces: &[&str],
    name: &str,
) -> Result<BRepSolid, String> {
    if wall_thickness <= 1e-3 || !wall_thickness.is_finite() {
        return Err(format!(
            "shell_solid: wall_thickness must be positive, got {wall_thickness}"
        ));
    }
    if open_faces.is_empty() {
        return Err("shell_solid: at least one open face selector must be provided".into());
    }

    // Resolve open faces (forgiving suffix/role matching for common names like "top", "front", etc.)
    let mut open_ids: HashSet<u32> = HashSet::new();
    let mut open_normals: Vec<Vec3> = Vec::new();
    for &sel in open_faces {
        if let Ok(fid) = solid.resolve_face(sel) {
            open_ids.insert(fid);
            if let Some(f) = solid.face_by_id(fid)
                && let AnalyticSurface::Plane { normal, .. } = f.surface
            {
                open_normals.push(normal.normalize());
            }
        } else {
            // Fallback directional matching for canonical names ("top", "bottom", "front", "back", "left", "right")
            let target_dir = match sel.trim().to_ascii_lowercase().as_str() {
                "top" => Some(Vec3::Z),
                "bottom" => Some(Vec3::new(0.0, 0.0, -1.0)),
                "front" => Some(Vec3::new(0.0, -1.0, 0.0)),
                "back" => Some(Vec3::Y),
                "right" => Some(Vec3::X),
                "left" => Some(Vec3::new(-1.0, 0.0, 0.0)),
                _ => None,
            };
            let Some(dir) = target_dir else {
                return Err(format!("shell_solid: could not resolve open face '{sel}'"));
            };
            let best = solid
                .faces
                .iter()
                .filter_map(|f| match f.surface {
                    AnalyticSurface::Plane { origin, normal, .. }
                        if normal.normalize().dot(dir) > 0.92 =>
                    {
                        Some((f.id, origin.dot(dir), normal.normalize()))
                    }
                    _ => None,
                })
                .max_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((fid, _, nrm)) = best {
                open_ids.insert(fid);
                open_normals.push(nrm);
            } else {
                return Err(format!(
                    "shell_solid: solid '{}' has no face matching '{sel}'",
                    solid.name
                ));
            }
        }
    }

    let bounds = solid.bounds();
    let sz = bounds.size();
    if sz.x <= 2.0 * wall_thickness + 0.1
        || sz.y <= 2.0 * wall_thickness + 0.1
        || sz.z <= wall_thickness + 0.1
    {
        return Err(format!(
            "shell_solid: wall_thickness ({wall_thickness}) too thick for solid bounds ({:.2}x{:.2}x{:.2})",
            sz.x, sz.y, sz.z
        ));
    }

    let has_top = open_normals.iter().any(|n| n.z > 0.95);
    let has_bot = open_normals.iter().any(|n| n.z < -0.95);
    let has_side = open_normals.iter().any(|n| n.z.abs() < 0.5);

    // Check if solid is a pure vertical Z-extrusion (all faces horizontal planes or vertical walls)
    let is_vertical_prism = solid.faces.iter().all(|f| match f.surface {
        AnalyticSurface::Plane { normal, .. } => normal.z.abs() > 0.98 || normal.z.abs() < 0.02,
        AnalyticSurface::Cylinder { axis, .. } => axis.normalize().z.abs() > 0.98,
        _ => false,
    });

    // Fast-path 1: Single open top on a prismatic solid -> exact analytic `shell_open_top`!
    if is_vertical_prism && has_top && !has_bot && !has_side && sz.z > wall_thickness + 0.1 {
        let mut s = shell_open_top(solid, wall_thickness, wall_thickness)?;
        rename_solid_faces(&mut s, name);
        return Ok(s);
    }

    // Fast-path 2: Open top + bottom on a prismatic solid -> exact analytic hollow tube!
    if is_vertical_prism
        && has_top
        && has_bot
        && !has_side
        && let Some(top_idx) = find_top_planar_face(solid)
        && let Ok(outer) = extract_top_face_contour_2d(solid, top_idx)
    {
        let inner = outer.offset(-wall_thickness).ensure_cw();
        if inner.signed_area().abs() > 1e-2 {
            let prof = Profile2D {
                outer: outer.ensure_ccw(),
                holes: vec![inner],
            };
            let mut tube = extrude(&prof, sz.z, name)?;
            if bounds.min.z.abs() > 1e-5 {
                tube = translate(&tube, 0.0, 0.0, bounds.min.z);
            }
            tube.color = solid.color;
            return Ok(tube);
        }
    }

    // Fast-path 3: Multi-face open shelling on any prismatic solid (e.g. `["top", "front"]`!)
    if is_vertical_prism
        && let Some(top_idx) = find_top_planar_face(solid)
        && let Ok(outer) = extract_top_face_contour_2d(solid, top_idx)
    {
        let z0 = if has_bot {
            bounds.min.z - 1.5
        } else {
            bounds.min.z + wall_thickness
        };
        let z1 = if has_top {
            bounds.max.z + 1.5
        } else {
            bounds.max.z - wall_thickness
        };
        if z1 <= z0 + 0.05 {
            return Err("shell_solid: Z cavity height collapsed".into());
        }

        // Build inner cavity contour: start with inward offset of outer, then extend outward
        // along every open lateral face direction so the cavity punches cleanly through open walls!
        let mut cav_prof = Profile2D {
            outer: outer.offset(-wall_thickness).ensure_ccw(),
            holes: Vec::new(),
        };
        if cav_prof.area() < 1e-2 {
            return Err("shell_solid: cavity XY area collapsed".into());
        }
        let (cmin, cmax) = cav_prof.outer.bounds();
        let cw = (cmax.x - cmin.x).max(0.2);
        let cd = (cmax.y - cmin.y).max(0.2);
        let cx = 0.5 * (cmin.x + cmax.x);
        let cy = 0.5 * (cmin.y + cmax.y);

        for n in &open_normals {
            if n.z.abs() > 0.5 {
                continue;
            }
            // Project a clean extension box from the cavity interior outward past the open side wall
            let ext = if n.y < -0.9 {
                let y_far = bounds.min.y - 1.5;
                let h_ext = (cy - y_far).max(0.5);
                Some(Profile2D::rect(cw, h_ext).translate(cx, y_far + h_ext * 0.5))
            } else if n.y > 0.9 {
                let y_far = bounds.max.y + 1.5;
                let h_ext = (y_far - cy).max(0.5);
                Some(Profile2D::rect(cw, h_ext).translate(cx, cy + h_ext * 0.5))
            } else if n.x < -0.9 {
                let x_far = bounds.min.x - 1.5;
                let w_ext = (cx - x_far).max(0.5);
                Some(Profile2D::rect(w_ext, cd).translate(x_far + w_ext * 0.5, cy))
            } else if n.x > 0.9 {
                let x_far = bounds.max.x + 1.5;
                let w_ext = (x_far - cx).max(0.5);
                Some(Profile2D::rect(w_ext, cd).translate(cx + w_ext * 0.5, cy))
            } else {
                // Arbitrary angled open lateral wall: oriented extension rectangle along +n
                let ang = n.y.atan2(n.x).to_degrees();
                let reach = sz.x.hypot(sz.y) * 0.6 + 2.0;
                let span = cw.min(cd) * 0.9;
                Some(
                    Profile2D::rect(reach, span)
                        .translate(reach * 0.5, 0.0)
                        .rotate(ang)
                        .translate(cx, cy),
                )
            };
            if let Some(ext_p) = ext {
                cav_prof = cav_prof.union_2d(&ext_p);
            }
        }

        let mut cavity = extrude(&cav_prof, z1 - z0, "cavity")?;
        cavity = translate(&cavity, 0.0, 0.0, z0);
        return boolean_subtract(solid, &cavity, name);
    }

    // General path (lofts, drafted solids, arbitrary closed solids):
    // Build an inward-offset inner cavity solid (extended past open faces) and boolean-subtract!
    let cavity = build_general_cavity_solid(solid, wall_thickness, &open_ids)?;
    boolean_subtract(solid, &cavity, name)
}

fn build_general_cavity_solid(
    solid: &BRepSolid,
    wall: f32,
    open_ids: &HashSet<u32>,
) -> Result<BRepSolid, String> {
    let bounds = solid.bounds();
    let center = bounds.center();
    let sz = bounds.size();
    let min_dim = sz.x.min(sz.y).min(sz.z);
    if min_dim <= 2.0 * wall + 0.1 {
        return Err("shell_solid: solid too thin for requested wall_thickness".into());
    }

    // Collect open-face planes & non-open face planes
    let mut open_planes: Vec<(Vec3, Vec3)> = Vec::new();
    for f in &solid.faces {
        if open_ids.contains(&f.id)
            && let AnalyticSurface::Plane { origin, normal, .. } = f.surface
        {
            open_planes.push((origin, normal.normalize()));
        }
    }

    // Scale solid uniformly inward around centroid so every wall recedes by >= wall_thickness,
    // while pushing vertices lying on open faces outward by +1.5 mm so the cavity punches cleanly!
    let sx = ((sz.x - 2.0 * wall) / sz.x).clamp(0.15, 0.98);
    let sy = ((sz.y - 2.0 * wall) / sz.y).clamp(0.15, 0.98);
    let sz_s = ((sz.z - 2.0 * wall) / sz.z).clamp(0.15, 0.98);

    // Tessellate solid cleanly, build vertex-offset closed cavity BRepSolid
    let mesh = solid.tessellate(0.12);
    if !mesh.watertight {
        return Err("shell_solid: input solid must be watertight".into());
    }

    let mut q_map: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut cavity = BRepSolid::new("cavity");
    let mut tri_idx: Vec<[u32; 3]> = Vec::with_capacity(mesh.indices.len() / 3);

    for tri in mesh.indices.as_chunks::<3>().0 {
        let mut ids = [0u32; 3];
        for (slot, &vi) in tri.iter().enumerate() {
            let p = Vec3::from_array(mesh.vertices[vi as usize].pos);
            let key = crate::builder::quantize(p);
            let cid = *q_map.entry(key).or_insert_with(|| {
                let d = p.sub(center);
                let mut np = Vec3::new(
                    center.x + d.x * sx,
                    center.y + d.y * sy,
                    center.z + d.z * sz_s,
                );
                // If original vertex sits on an open face, push it cleanly outside that open face
                for &(po, pn) in &open_planes {
                    if (p.sub(po).dot(pn)).abs() < 0.05 {
                        // Project back onto open plane + 1.5 mm outward along pn
                        let cur_dist = np.sub(po).dot(pn);
                        np = np.add(pn.scale(1.5 - cur_dist));
                    }
                }
                cavity.add_vertex(np)
            });
            ids[slot] = cid;
        }
        if ids[0] != ids[1] && ids[1] != ids[2] && ids[2] != ids[0] {
            tri_idx.push(ids);
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tri_idx.len() * 2);
    let tagged: Vec<(u32, u32, u32, &'static str)> = tri_idx
        .into_iter()
        .map(|[a, b, c]| (a, b, c, "inner"))
        .collect();
    emit_faceted_triangles(&mut cavity, &mut edge_map, &tagged, "cavity", "shell_solid");
    Ok(cavity)
}

// ============================================================================
// 5. Constant & Variable Multi-Edge Fillets
// ============================================================================

/// Extrude `profile` along `+Z` to `height` with a genuine multi-strip rolling-ball circular-arc
/// fillet along the top perimeter whose radius smoothly varies from `r_start` to `r_end` around
/// the perimeter (or stays exact constant when `r_start == r_end`).
pub fn variable_fillet_extrude(
    profile: &Profile2D,
    height: f32,
    r_start: f32,
    r_end: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    if height <= 1e-4 || !height.is_finite() {
        return Err(format!("variable_fillet_extrude: invalid height {height}"));
    }
    if r_start < 0.0 || r_end < 0.0 || !r_start.is_finite() || !r_end.is_finite() {
        return Err(format!(
            "variable_fillet_extrude: fillet radii must be >= 0 (r_start={r_start}, r_end={r_end})"
        ));
    }
    let r_max = r_start.max(r_end);
    if r_max < 1e-4 {
        return extrude(profile, height, name);
    }
    if r_max >= height - 0.05 {
        return Err(format!(
            "variable_fillet_extrude: max radius {r_max} too large for height {height}"
        ));
    }

    build_filleted_prism(
        &profile.outer,
        &profile.holes,
        0.0,
        height,
        r_start,
        r_end,
        0.0,
        name,
    )
}

/// Apply genuine multi-strip rolling-ball circular-arc fillets of radius `r_top` to the top
/// perimeter and `r_bottom` to the bottom perimeter of a prismatic or cylindrical `BRepSolid`,
/// preserving existing circular through-holes.
pub fn fillet_top_bottom_edges(
    solid: &BRepSolid,
    r_top: f32,
    r_bottom: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    if r_top < 0.0 || r_bottom < 0.0 || !r_top.is_finite() || !r_bottom.is_finite() {
        return Err(format!(
            "fillet_top_bottom_edges: radii must be >= 0 (r_top={r_top}, r_bottom={r_bottom})"
        ));
    }
    if r_top < 1e-4 && r_bottom < 1e-4 {
        let mut out = solid.clone();
        rename_solid_faces(&mut out, name);
        return Ok(out);
    }

    let bounds = solid.bounds();
    let z0 = bounds.min.z;
    let z1 = bounds.max.z;
    let h = z1 - z0;
    if r_top + r_bottom >= h - 0.05 {
        return Err(format!(
            "fillet_top_bottom_edges: r_top ({r_top}) + r_bottom ({r_bottom}) exceeds height ({h})"
        ));
    }

    let top_idx = find_top_planar_face(solid).ok_or_else(|| {
        "fillet_top_bottom_edges: solid has no horizontal top planar face".to_string()
    })?;
    let outer = extract_top_face_contour_2d(solid, top_idx)?;
    let holes = extract_face_hole_contours_2d(solid, top_idx);

    let mut out = build_filleted_prism(&outer, &holes, z0, z1, r_top, r_top, r_bottom, name)?;
    out.label = solid.label.clone();
    out.material = solid.material.clone();
    out.kind = solid.kind.clone();
    out.color = solid.color;
    out.explode_dir = solid.explode_dir;
    out.density_g_cm3 = solid.density_g_cm3;
    for f in &mut out.faces {
        f.color = solid.color;
    }
    Ok(out)
}

/// Convenience constant-radius multi-edge fillet applying `radius` to both top and bottom rims.
pub fn fillet_edges(solid: &BRepSolid, radius: f32, name: &str) -> Result<BRepSolid, String> {
    fillet_top_bottom_edges(solid, radius, radius, name)
}

/// Convenience variable-radius fillet varying smoothly from `r_start` to `r_end` around the top rim.
pub fn variable_fillet(
    solid: &BRepSolid,
    r_start: f32,
    r_end: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    let bounds = solid.bounds();
    let z0 = bounds.min.z;
    let z1 = bounds.max.z;
    let top_idx = find_top_planar_face(solid)
        .ok_or_else(|| "variable_fillet: solid has no horizontal top planar face".to_string())?;
    let outer = extract_top_face_contour_2d(solid, top_idx)?;
    let holes = extract_face_hole_contours_2d(solid, top_idx);
    let mut out = build_filleted_prism(&outer, &holes, z0, z1, r_start, r_end, 0.0, name)?;
    out.color = solid.color;
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn build_filleted_prism(
    outer_raw: &Contour2D,
    holes: &[Contour2D],
    z0: f32,
    z1: f32,
    r_top_start: f32,
    r_top_end: f32,
    r_bot: f32,
    name: &str,
) -> Result<BRepSolid, String> {
    let r_top_max = r_top_start.max(r_top_end);
    let r_max = r_top_max.max(r_bot);
    let h = z1 - z0;
    if r_top_max + r_bot >= h - 0.04 {
        return Err("fillet radii exceed solid height".into());
    }

    // Exact revolved fast-path for constant-radius filleted cylinders!
    if let ContourKind::Circle { center, radius } = outer_raw.kind
        && (r_top_start - r_top_end).abs() < 1e-4
    {
        if r_max >= radius - 0.05 {
            return Err(format!(
                "fillet radius {r_max} exceeds cylinder radius {radius}"
            ));
        }
        let k_arc = 5usize;
        let mut prof: Vec<(f32, f32)> = Vec::with_capacity(2 * k_arc + 6);
        prof.push((0.0, z0));
        if r_bot > 1e-4 {
            for k in 0..=k_arc {
                let a = -FRAC_PI_2 + FRAC_PI_2 * (k as f32 / k_arc as f32);
                prof.push((
                    radius - r_bot + r_bot * a.cos(),
                    z0 + r_bot + r_bot * a.sin(),
                ));
            }
        } else {
            prof.push((radius, z0));
        }
        if r_top_max > 1e-4 {
            for k in 0..=k_arc {
                let a = FRAC_PI_2 * (k as f32 / k_arc as f32);
                prof.push((
                    radius - r_top_max + r_top_max * a.cos(),
                    z1 - r_top_max + r_top_max * a.sin(),
                ));
            }
        } else {
            prof.push((radius, z1));
        }
        prof.push((0.0, z1));
        let mut s = revolve(&prof, 360.0, name)?;
        if center.x.abs() > 1e-5 || center.y.abs() > 1e-5 {
            s = translate(&s, center.x, center.y, 0.0);
        }
        for (hi, hc) in holes.iter().enumerate() {
            if let ContourKind::Circle {
                center: h_cent,
                radius: hr,
            } = hc.kind
                && hr < radius - r_max - 0.15
            {
                let hname = hc.name.clone().unwrap_or_else(|| format!("hole[{hi}]"));
                s = add_bore(&s, BoreSpec::through(hname, [h_cent.x, h_cent.y], hr * 2.0))?;
            }
        }
        return Ok(s);
    }

    // General contour: compute exact `outer.offset(-r_max)` so even sharp 90° box corners or
    // tight rounded rects NEVER self-intersect under rolling-ball inward inset!
    let outer_ccw = outer_raw.clone().ensure_ccw();
    let (bmin, bmax) = outer_ccw.bounds();
    let min_span = (bmax.x - bmin.x).min(bmax.y - bmin.y);
    if 2.0 * r_max >= min_span - 0.1 {
        return Err(format!(
            "fillet radius {r_max} too large for profile width {min_span}"
        ));
    }

    let inner_max_c = outer_ccw.offset(-r_max).ensure_ccw();
    if inner_max_c.signed_area().abs() < 1e-2 || inner_max_c.points.len() < 3 {
        return Err(format!(
            "fillet radius {r_max} collapses interior top/bottom cap"
        ));
    }

    let n = 48usize;
    let pts = resample_contour_arc_length(&outer_ccw.points, n);
    let mut inner_pts = resample_contour_arc_length(&inner_max_c.points, n);
    align_ring_2d_min_twist(&pts, &mut inner_pts);

    // Per-vertex unit inward displacement vector scaled to reach `inner_pts` at inset == r_max
    let inward_per_mm: Vec<Vec2> = (0..n)
        .map(|i| inner_pts[i].sub(pts[i]).scale(1.0 / r_max))
        .collect();

    let r_at_i = |i: usize| -> f32 {
        let s = i as f32 / n as f32;
        let t = 0.5 * (1.0 - (TAU * s).cos());
        r_top_start + (r_top_end - r_top_start) * t
    };

    let k_arc: usize = 5;
    let mut rings_3d: Vec<(Vec<Vec3>, &'static str)> = Vec::new();

    // Bottom fillet rings (from z0 inward to z0 + r_bot on outer wall)
    if r_bot > 1e-4 {
        for k in 0..=k_arc {
            let ang = (k as f32 / k_arc as f32) * FRAC_PI_2;
            let inset = r_bot * (1.0 - ang.sin());
            let z = z0 + r_bot * (1.0 - ang.cos());
            let ring = (0..n)
                .map(|i| {
                    let q = pts[i].add(inward_per_mm[i].scale(inset));
                    Vec3::new(q.x, q.y, z)
                })
                .collect();
            rings_3d.push((ring, "fillet_bottom"));
        }
    } else {
        let ring = (0..n).map(|i| Vec3::new(pts[i].x, pts[i].y, z0)).collect();
        rings_3d.push((ring, "outer"));
    }

    // Top fillet rings (from z1 - r_i on outer wall up to z1 inward by r_i)
    if r_top_max > 1e-4 {
        for k in 0..=k_arc {
            let ang = (k as f32 / k_arc as f32) * FRAC_PI_2;
            let ring = (0..n)
                .map(|i| {
                    let ri = r_at_i(i);
                    let inset = ri * (1.0 - ang.cos());
                    let z = (z1 - ri) + ri * ang.sin();
                    let q = pts[i].add(inward_per_mm[i].scale(inset));
                    Vec3::new(q.x, q.y, z)
                })
                .collect();
            let role = if k == 0 { "outer" } else { "fillet_top" };
            rings_3d.push((ring, role));
        }
    } else {
        let ring = (0..n).map(|i| Vec3::new(pts[i].x, pts[i].y, z1)).collect();
        rings_3d.push((ring, "outer"));
    }

    let mut solid = BRepSolid::new(name);
    let mut vrings: Vec<Vec<u32>> = Vec::with_capacity(rings_3d.len());
    for (ring, _) in &rings_3d {
        let mut vr = Vec::with_capacity(n);
        for &p in ring {
            vr.push(solid.add_vertex(p));
        }
        vrings.push(vr);
    }

    let mut tris: Vec<(u32, u32, u32, &'static str)> =
        Vec::with_capacity((vrings.len() - 1) * n * 2);
    for r in 0..(vrings.len() - 1) {
        let role = rings_3d[r + 1].1;
        for i in 0..n {
            let j = (i + 1) % n;
            emit_best_diagonal_quad(
                &solid,
                &mut tris,
                vrings[r][i],
                vrings[r][j],
                vrings[r + 1][j],
                vrings[r + 1][i],
                role,
            );
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
    emit_faceted_triangles(&mut solid, &mut edge_map, &tris, name, "fillet");

    // Bottom cap (`z = z0`, normal `-Z`)
    let bot_vr = &vrings[0];
    let bot_ces: Vec<CoEdge> = (0..n)
        .rev()
        .map(|i| intern_coedge(&mut solid, &mut edge_map, bot_vr[(i + 1) % n], bot_vr[i]))
        .collect();
    solid.add_face(
        format!("{name}.bottom"),
        FaceLineage::new("fillet", "bottom"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z0),
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        vec![FaceLoop {
            coedges: bot_ces,
            is_outer: true,
        }],
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    // Top cap (`z = z1`, normal `+Z`)
    let top_vr = vrings.last().unwrap();
    let top_ces: Vec<CoEdge> = (0..n)
        .map(|i| intern_coedge(&mut solid, &mut edge_map, top_vr[i], top_vr[(i + 1) % n]))
        .collect();
    solid.add_face(
        format!("{name}.top"),
        FaceLineage::new("fillet", "top"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z1),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        vec![FaceLoop {
            coedges: top_ces,
            is_outer: true,
        }],
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    // Re-apply circular through-holes cleanly
    for (hi, hc) in holes.iter().enumerate() {
        if let ContourKind::Circle {
            center: h_cent,
            radius: hr,
        } = hc.kind
        {
            let hname = hc.name.clone().unwrap_or_else(|| format!("hole[{hi}]"));
            if let Ok(with_bore) = add_bore(
                &solid,
                BoreSpec::through(hname, [h_cent.x, h_cent.y], hr * 2.0),
            ) {
                solid = with_bore;
            }
        }
    }

    Ok(solid)
}

// ============================================================================
// 6. Involute Spur Gear Profile Helper (`involute_gear_2d`)
// ============================================================================

/// Generate a true ISO 53 / AGMA involute spur gear 2D profile with `teeth` teeth, metric module
/// `module_mm`, pressure angle `pressure_angle_deg` (typically `20.0°`), and optional center bore
/// `bore_d` (emitted as an exact analytic circular hole!).
pub fn involute_gear_2d(
    teeth: u32,
    module_mm: f32,
    pressure_angle_deg: f32,
    bore_d: f32,
) -> Profile2D {
    let z = teeth.max(6);
    let m = module_mm.clamp(0.3, 20.0);
    let alpha = pressure_angle_deg.clamp(14.5, 25.0).to_radians();

    let r_p = 0.5 * m * z as f32;
    let r_b = r_p * alpha.cos();
    let r_a = r_p + m;
    let r_f = (r_p - 1.25 * m).max(0.5);

    let inv_alpha = alpha.tan() - alpha;
    // Slight realistic 2.5% tooth backlash relief for crisp meshing without interference
    let half_tooth_pitch = (PI / (2.0 * z as f32)) * 0.975;
    let psi_b = half_tooth_pitch + inv_alpha;

    let pitch_step = TAU / z as f32;
    let r_inv_start = r_b.max(r_f);

    let inv_angle_at = |r: f32| -> f32 {
        let ratio = (r_b / r.max(r_b)).clamp(-1.0, 1.0);
        let phi = ratio.acos();
        phi.tan() - phi
    };

    let mut pts = Vec::with_capacity(z as usize * 12);
    let flank_steps = 4usize;

    for k in 0..z {
        let theta_c = k as f32 * pitch_step;
        let ang_root_l = theta_c - psi_b - 0.08 * pitch_step;
        let ang_root_r = theta_c + psi_b + 0.08 * pitch_step;

        // 1. Left root fillet point (clamped strictly inside tooth sector so polar angles never fold)
        let sector_lo = theta_c - 0.5 * pitch_step + 1e-4;
        let sector_hi = theta_c + 0.5 * pitch_step - 1e-4;
        let a_rl = ang_root_l.max(sector_lo);
        pts.push(Vec2::new(r_f * a_rl.cos(), r_f * a_rl.sin()));

        // 2. Left involute flank from r_inv_start up to tip radius r_a
        for s in 0..=flank_steps {
            let t = s as f32 / flank_steps as f32;
            let r = r_inv_start + (r_a - r_inv_start) * t;
            let a = (theta_c - (psi_b - inv_angle_at(r))).clamp(a_rl + 1e-5, theta_c - 1e-4);
            pts.push(Vec2::new(r * a.cos(), r * a.sin()));
        }

        // 3. Right involute flank from tip radius r_a down to r_inv_start
        for s in (0..=flank_steps).rev() {
            let t = s as f32 / flank_steps as f32;
            let r = r_inv_start + (r_a - r_inv_start) * t;
            let a = (theta_c + (psi_b - inv_angle_at(r)))
                .clamp(theta_c + 1e-4, ang_root_r.min(sector_hi) - 1e-5);
            pts.push(Vec2::new(r * a.cos(), r * a.sin()));
        }

        // 4. Right root fillet point
        let a_rr = ang_root_r.min(sector_hi);
        pts.push(Vec2::new(r_f * a_rr.cos(), r_f * a_rr.sin()));
    }

    let mut prof = Profile2D::polygon(&pts);
    if bore_d > 0.1 && bore_d < 2.0 * r_f - 0.6 {
        prof = prof.with_hole(Contour2D::circle(Vec2::ZERO, bore_d * 0.5).with_name("pivot_bore"));
    }
    prof
}

// ============================================================================
// Internal Shared Topology & Geometry Helpers
// ============================================================================

fn intern_coedge(
    solid: &mut BRepSolid,
    edge_map: &mut HashMap<(u32, u32), u32>,
    a: u32,
    b: u32,
) -> CoEdge {
    let (key, reversed) = if a < b {
        ((a, b), false)
    } else {
        ((b, a), true)
    };
    let eid = *edge_map
        .entry(key)
        .or_insert_with(|| solid.add_edge(key.0, key.1, EdgeCurve::Line));
    CoEdge {
        edge_id: eid,
        reversed,
    }
}

fn emit_faceted_triangles(
    solid: &mut BRepSolid,
    edge_map: &mut HashMap<(u32, u32), u32>,
    tris: &[(u32, u32, u32, &'static str)],
    solid_name: &str,
    creator: &str,
) {
    let color = solid.color;
    let mut role_counts: HashMap<&'static str, usize> = HashMap::new();
    for &(v0, v1, v2, role) in tris {
        let p0 = solid.vertices[v0 as usize].pos;
        let p1 = solid.vertices[v1 as usize].pos;
        let p2 = solid.vertices[v2 as usize].pos;
        let e1 = p1.sub(p0);
        let n = e1.cross(p2.sub(p0)).normalize();
        let u = e1.normalize();

        let ce0 = intern_coedge(solid, edge_map, v0, v1);
        let ce1 = intern_coedge(solid, edge_map, v1, v2);
        let ce2 = intern_coedge(solid, edge_map, v2, v0);

        let idx = role_counts.entry(role).or_insert(0);
        let cur = *idx;
        *idx += 1;

        let path = if cur == 0 {
            format!("{solid_name}.{role}")
        } else {
            format!("{solid_name}.{role}[{cur}]")
        };
        let lin_role = if cur == 0 {
            role.to_string()
        } else {
            format!("{role}_facet")
        };

        solid.add_face(
            path,
            FaceLineage {
                creator_node: creator.into(),
                role: lin_role,
                split_index: cur as u32,
                history: Vec::new(),
            },
            AnalyticSurface::Plane {
                origin: p0,
                normal: n,
                u_axis: u,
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

fn emit_best_diagonal_quad(
    solid: &BRepSolid,
    tris: &mut Vec<(u32, u32, u32, &'static str)>,
    a: u32,
    b: u32,
    c: u32,
    d: u32,
    role: &'static str,
) {
    let pa = solid.vertices[a as usize].pos;
    let pb = solid.vertices[b as usize].pos;
    let pc = solid.vertices[c as usize].pos;
    let pd = solid.vertices[d as usize].pos;
    if pa.sub(pc).len_sq() <= pb.sub(pd).len_sq() {
        tris.push((a, b, c, role));
        tris.push((a, c, d, role));
    } else {
        tris.push((a, b, d, role));
        tris.push((b, c, d, role));
    }
}

fn transform_contour(c: &Contour2D, scale: f32, rot_deg: f32, offset_xy: [f32; 2]) -> Contour2D {
    let rad = rot_deg.to_radians();
    let xf = |p: Vec2| {
        p.scale(scale)
            .rotate(rad)
            .add(Vec2::new(offset_xy[0], offset_xy[1]))
    };
    let pts: Vec<Vec2> = c.points.iter().map(|&p| xf(p)).collect();
    let kind = match c.kind {
        ContourKind::Polygon => ContourKind::Polygon,
        ContourKind::Circle { center, radius } => ContourKind::Circle {
            center: xf(center),
            radius: radius * scale,
        },
        ContourKind::RoundedRect {
            center,
            w,
            h,
            r,
            angle_rad,
        } => ContourKind::RoundedRect {
            center: xf(center),
            w: w * scale,
            h: h * scale,
            r: r * scale,
            angle_rad: angle_rad + rad,
        },
        ContourKind::Slot {
            center,
            len,
            w,
            angle_rad,
        } => ContourKind::Slot {
            center: xf(center),
            len: len * scale,
            w: w * scale,
            angle_rad: angle_rad + rad,
        },
    };
    Contour2D {
        points: pts,
        kind,
        name: c.name.clone(),
    }
}

fn choose_loft_ring_count(contours: &[Contour2D]) -> usize {
    let all_small_poly = contours
        .iter()
        .all(|c| matches!(c.kind, ContourKind::Polygon) && c.points.len() <= 8);
    if all_small_poly {
        let first_len = contours[0].points.len();
        if contours.iter().all(|c| c.points.len() == first_len) {
            return first_len; // Exact corner-to-corner loft (e.g. rotated square pyramid/prism!)
        }
    }
    36 // Divisible by 3, 4, 6, 12 -> preserves exact triangle/square/hex corners cleanly!
}

fn resample_contour_arc_length(pts: &[Vec2], n: usize) -> Vec<Vec2> {
    let m = pts.len();
    if m == 0 || n == 0 {
        return Vec::new();
    }
    if m == n {
        return pts.to_vec();
    }

    // If `n` is an exact multiple of a low-vertex polygon `m`, subdivide each edge evenly so
    // exact sharp polygon corners are 100% preserved!
    if m <= 12 && n.is_multiple_of(m) {
        let sub = n / m;
        let mut out = Vec::with_capacity(n);
        for i in 0..m {
            let a = pts[i];
            let b = pts[(i + 1) % m];
            for k in 0..sub {
                let t = k as f32 / sub as f32;
                out.push(Vec2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t));
            }
        }
        return out;
    }

    // Uniform arc-length resampling around closed perimeter
    let mut cum = Vec::with_capacity(m + 1);
    cum.push(0.0f32);
    let mut total = 0.0f32;
    for i in 0..m {
        total += pts[i].dist(pts[(i + 1) % m]);
        cum.push(total);
    }
    if total < 1e-6 {
        return vec![pts[0]; n];
    }

    let mut out = Vec::with_capacity(n);
    let mut seg = 0usize;
    for k in 0..n {
        let target = (k as f32 / n as f32) * total;
        while seg + 1 < m && cum[seg + 1] < target {
            seg += 1;
        }
        let seg_len = (cum[seg + 1] - cum[seg]).max(1e-7);
        let t = ((target - cum[seg]) / seg_len).clamp(0.0, 1.0);
        let a = pts[seg];
        let b = pts[(seg + 1) % m];
        out.push(Vec2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t));
    }
    out
}

fn align_ring_2d_min_twist(prev: &[Vec2], cur: &mut [Vec2]) {
    let n = prev.len();
    if n < 3 || cur.len() != n {
        return;
    }
    let mut best_shift = 0usize;
    let mut best_cost = f32::INFINITY;
    for shift in 0..n {
        let mut cost = 0.0f32;
        for i in 0..n {
            cost += prev[i].sub(cur[(i + shift) % n]).len_sq();
        }
        if cost < best_cost {
            best_cost = cost;
            best_shift = shift;
        }
    }
    cur.rotate_left(best_shift);
}

fn find_top_planar_face(solid: &BRepSolid) -> Option<usize> {
    solid
        .faces
        .iter()
        .enumerate()
        .filter(
            |(_, f)| matches!(f.surface, AnalyticSurface::Plane { normal, .. } if normal.z > 0.98),
        )
        .max_by(|(_, a), (_, b)| {
            let za = match a.surface {
                AnalyticSurface::Plane { origin, .. } => origin.z,
                _ => f32::NEG_INFINITY,
            };
            let zb = match b.surface {
                AnalyticSurface::Plane { origin, .. } => origin.z,
                _ => f32::NEG_INFINITY,
            };
            za.total_cmp(&zb)
        })
        .map(|(i, _)| i)
}

fn rename_solid_faces(solid: &mut BRepSolid, new_name: &str) {
    let old_prefix = format!("{}.", solid.name);
    solid.name = new_name.to_string();
    for f in &mut solid.faces {
        if let Some(rest) = f.path.strip_prefix(&old_prefix) {
            f.path = format!("{new_name}.{rest}");
        }
    }
}

/// Ensure triangulation helper is exercised cleanly when building custom caps if ever needed.
#[allow(dead_code)]
fn _keep_triangulate_ref(outer: &[Vec2]) -> Vec<[Vec2; 3]> {
    triangulate_polygon_with_holes(outer, &[])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ops::box_solid;

    #[test]
    fn helical_thread_external_and_internal_watertight_with_semantic_faces() {
        let m8 = helical_thread(&ThreadSpec::external_metric(8.0, 1.25, 12.0), "m8_bolt")
            .expect("m8 thread");
        let topo = m8.validate_topology();
        assert!(
            topo.valid && topo.watertight,
            "m8 errors: {:?}",
            topo.errors
        );
        assert!(
            topo.volume_mm3 > 350.0 && topo.volume_mm3 < 650.0,
            "m8 vol={}",
            topo.volume_mm3
        );

        for role in [
            "m8_bolt.thread_flank_upper",
            "m8_bolt.thread_flank_lower",
            "m8_bolt.crest",
            "m8_bolt.core",
            "m8_bolt.top",
            "m8_bolt.bottom",
        ] {
            assert!(
                m8.resolve_face(role).is_ok(),
                "missing expected thread face '{role}'"
            );
        }

        let nut = helical_thread(&ThreadSpec::internal_metric(10.0, 1.5, 10.0), "m10_nut")
            .expect("m10 internal thread");
        let tn = nut.validate_topology();
        assert!(tn.valid && tn.watertight, "nut errors: {:?}", tn.errors);
    }

    #[test]
    fn sweep_helix_spring_watertight() {
        let r_wire = 1.2_f32;
        let circle_sec: Vec<(f32, f32)> = (0..10)
            .map(|i| {
                let a = (i as f32 / 10.0) * TAU;
                (r_wire * a.cos(), r_wire * a.sin())
            })
            .collect();
        let spring = sweep_helix(&circle_sec, 8.0, 4.5, 3.0, "coil_spring").expect("spring");
        let ts = spring.validate_topology();
        assert!(ts.valid && ts.watertight, "spring errors: {:?}", ts.errors);
        assert!(ts.volume_mm3 > 300.0);
    }

    #[test]
    fn loft_square_to_circle_and_analytic_cone() {
        // 1. Concentric circles -> exact analytic Cone
        let c0 = LoftSection::new(Profile2D::circle(24.0), 0.0);
        let c1 = LoftSection::new(Profile2D::circle(12.0), 18.0);
        let cone_loft = loft(&[c0, c1], "duct_cone").expect("cone loft");
        let tc = cone_loft.validate_topology();
        assert!(
            tc.valid && tc.watertight,
            "cone loft errors: {:?}",
            tc.errors
        );
        assert!(
            cone_loft
                .faces
                .iter()
                .any(|f| matches!(f.surface, AnalyticSurface::Cone { .. })),
            "2-circle loft should preserve analytic Cone surface"
        );

        // 2. 3-section square -> rotated octagon -> offset circle
        let s0 = LoftSection::new(Profile2D::rect(28.0, 28.0), 0.0);
        let s1 = LoftSection {
            profile: Profile2D::rounded_rect(22.0, 18.0, 4.0),
            z: 12.0,
            offset_xy: [2.0, 1.0],
            rot_deg: 20.0,
            scale: 1.0,
        };
        let s2 = LoftSection {
            profile: Profile2D::circle(14.0),
            z: 26.0,
            offset_xy: [4.0, -2.0],
            rot_deg: 0.0,
            scale: 1.0,
        };
        let trans = loft(&[s0, s1, s2], "transition_duct").expect("multi loft");
        let tt = trans.validate_topology();
        assert!(
            tt.valid && tt.watertight,
            "multi loft errors: {:?}",
            tt.errors
        );
        assert!(trans.resolve_face("transition_duct.bottom").is_ok());
        assert!(trans.resolve_face("transition_duct.top").is_ok());
        assert!(trans.resolve_face("transition_duct.skin").is_ok());
    }

    #[test]
    fn draft_extrude_shell_solid_variable_fillets_and_involute_gear() {
        // Draft circle -> analytic Cone
        let dc = draft_extrude(&Profile2D::circle(24.0), 16.0, 8.0, "draft_cyl").unwrap();
        let tdc = dc.validate_topology();
        assert!(
            tdc.valid && tdc.watertight,
            "draft cyl errors: {:?}",
            tdc.errors
        );
        assert!(
            dc.faces
                .iter()
                .any(|f| matches!(f.surface, AnalyticSurface::Cone { .. }))
        );

        // Draft polygon (inward & outward)
        let dp = draft_extrude(&Profile2D::rect(30.0, 20.0), 14.0, -10.0, "flared_box").unwrap();
        let tdp = dp.validate_topology();
        assert!(
            tdp.valid && tdp.watertight,
            "draft poly errors: {:?}",
            tdp.errors
        );

        // Multi-face shell_solid (`["top", "front"]` and `["top", "bottom"]`)
        let bx = box_solid(36.0, 28.0, 18.0, "encl").unwrap();
        let sh2 = shell_solid(&bx, 2.5, &["top", "front"], "open_tray").expect("multi-face shell");
        let tsh2 = sh2.validate_topology();
        assert!(
            tsh2.valid && tsh2.watertight,
            "multi shell errors: {:?}",
            tsh2.errors
        );

        let tube = shell_solid(&bx, 3.0, &["top", "bottom"], "rect_tube").expect("tube shell");
        let ttb = tube.validate_topology();
        assert!(
            ttb.valid && ttb.watertight,
            "tube shell errors: {:?}",
            ttb.errors
        );

        // Variable fillet extrude & constant top/bottom edge fillets
        let vf = variable_fillet_extrude(
            &Profile2D::rounded_rect(34.0, 24.0, 4.0),
            14.0,
            1.5,
            4.0,
            "var_fil",
        )
        .expect("variable fillet");
        let tvf = vf.validate_topology();
        assert!(
            tvf.valid && tvf.watertight,
            "var fillet errors: {:?}",
            tvf.errors
        );

        let cf = fillet_top_bottom_edges(&bx, 3.0, 2.0, "fil_box").expect("top/bottom fillet");
        let tcf = cf.validate_topology();
        assert!(
            tcf.valid && tcf.watertight,
            "const fillet errors: {:?}",
            tcf.errors
        );

        // Involute spur gear
        let gprof = involute_gear_2d(14, 1.6, 20.0, 3.25);
        let gear = extrude(&gprof, 6.0, "spur_gear").expect("gear extrude");
        let tg = gear.validate_topology();
        assert!(tg.valid && tg.watertight, "gear errors: {:?}", tg.errors);
    }
}
