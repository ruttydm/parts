//! Construct helical sweeps, trimmed NURBS canopies, sheet brackets and ribs.

use crate::ast::SheetDecl;
use parts_geom::{
    AnalyticSurface, BRepSolid, BoreSpec, CoEdge, DiffTag, EdgeCurve, FaceLineage, FaceLoop,
    MirrorAxis, NurbsCurve, NurbsSurface, Profile2D, TrimLoop2D, TrimmedNurbsFace, Vec2, Vec3,
    Vec3d, ops, sweep_helix,
};
use std::collections::{HashMap, HashSet};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

fn intern_line_coedge(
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
    let edge_id = *edge_map
        .entry(key)
        .or_insert_with(|| solid.add_edge(key.0, key.1, EdgeCurve::Line));
    CoEdge { edge_id, reversed }
}

fn emit_tagged_faceted_tris(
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
        let e2 = p2.sub(p0);
        let raw_n = e1.cross(e2);
        let n = if raw_n.len() > 1e-9 {
            raw_n.normalize()
        } else {
            Vec3::Z
        };
        let u = if e1.len() > 1e-9 {
            e1.normalize()
        } else {
            Vec3::X
        };
        let ce0 = intern_line_coedge(solid, edge_map, v0, v1);
        let ce1 = intern_line_coedge(solid, edge_map, v1, v2);
        let ce2 = intern_line_coedge(solid, edge_map, v2, v0);
        let cnt = role_counts.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        let path = if idx == 0 {
            format!("{solid_name}.{role}")
        } else {
            format!("{solid_name}.{role}[{idx}]")
        };
        let lin_role = if idx == 0 {
            role.to_string()
        } else {
            format!("{role}_facet")
        };
        solid.add_face(
            path,
            FaceLineage {
                creator_node: creator.into(),
                role: lin_role,
                split_index: idx as u32,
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

#[allow(clippy::too_many_arguments)]
pub(super) fn build_sweep_helix_solid(
    radius: f32,
    pitch: f32,
    turns: f32,
    wire_d: f32,
    left_hand: bool,
    segments_per_turn: usize,
    part_name: &str,
    line: usize,
) -> Result<BRepSolid, String> {
    if radius <= 0.1 || !radius.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` radius must be > 0.1 mm, got {radius}"
        ));
    }
    if wire_d <= 0.1 || !wire_d.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` wire_d must be > 0.1 mm, got {wire_d}"
        ));
    }
    let r_wire = wire_d * 0.5;
    if r_wire >= radius - 0.05 {
        return Err(format!(
            "line {line}: `sweep_helix` wire radius ({r_wire:.2} mm) must be smaller than helix radius ({radius:.2} mm)"
        ));
    }
    if pitch.abs() < 0.05 || !pitch.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` pitch must be non-zero, got {pitch}"
        ));
    }
    if turns <= 0.05 || !turns.is_finite() {
        return Err(format!(
            "line {line}: `sweep_helix` turns must be > 0.05, got {turns}"
        ));
    }

    let n_prof = 12usize;
    let section_rz: Vec<(f32, f32)> = (0..n_prof)
        .map(|k| {
            let a = (k as f32 / n_prof as f32) * TAU;
            (r_wire * a.cos(), r_wire * a.sin())
        })
        .collect();

    let mut solid = if segments_per_turn == 24 {
        sweep_helix(&section_rz, radius, pitch, turns, part_name)
            .map_err(|e| format!("line {line}: {e}"))?
    } else {
        let n_steps = ((turns * segments_per_turn as f32).ceil() as usize).clamp(12, 480);
        let m = section_rz.len();
        let mut s = BRepSolid::new(part_name);
        let mut rings: Vec<Vec<u32>> = Vec::with_capacity(n_steps + 1);
        for st in 0..=n_steps {
            let frac = st as f32 / n_steps as f32;
            let th = frac * turns * TAU;
            let (sin_t, cos_t) = th.sin_cos();
            let zc = frac * turns * pitch;
            let mut ring = Vec::with_capacity(m);
            for &(dr, dz) in &section_rz {
                let rr = radius + dr;
                ring.push(s.add_vertex(Vec3::new(rr * cos_t, rr * sin_t, zc + dz)));
            }
            rings.push(ring);
        }
        let mut tris: Vec<(u32, u32, u32, &'static str)> = Vec::with_capacity(n_steps * m * 2);
        for st in 0..n_steps {
            for i in 0..m {
                let j = (i + 1) % m;
                let a = rings[st][i];
                let b = rings[st + 1][i];
                let c = rings[st + 1][j];
                let d = rings[st][j];
                tris.push((a, b, c, "helix"));
                tris.push((a, c, d, "helix"));
            }
        }
        let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
        emit_tagged_faceted_tris(&mut s, &mut edge_map, &tris, part_name, "sweep_helix");

        let start_ces: Vec<CoEdge> = (0..m)
            .map(|i| intern_line_coedge(&mut s, &mut edge_map, rings[0][i], rings[0][(i + 1) % m]))
            .collect();
        s.add_face(
            format!("{part_name}.cap_start"),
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
            s.color,
            None,
            DiffTag::Unchanged,
        );

        let end_th = turns * TAU;
        let (se, ce) = end_th.sin_cos();
        let end_ring = &rings[n_steps];
        let end_ces: Vec<CoEdge> = (0..m)
            .rev()
            .map(|i| intern_line_coedge(&mut s, &mut edge_map, end_ring[(i + 1) % m], end_ring[i]))
            .collect();
        s.add_face(
            format!("{part_name}.cap_end"),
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
            s.color,
            None,
            DiffTag::Unchanged,
        );
        s
    };

    if left_hand {
        solid = ops::mirror(&solid, MirrorAxis::X);
    }
    let z_shift = r_wire - (turns * pitch).min(0.0);
    solid = ops::translate(&solid, 0.0, 0.0, z_shift);
    Ok(solid)
}

pub(super) fn parse_nurbs_holes_meta(val: Option<&String>) -> Vec<(f64, f64, f64)> {
    let Some(raw) = val else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for entry in raw.split(';') {
        let parts: Vec<&str> = entry.split(',').collect();
        if parts.len() == 3
            && let (Ok(u), Ok(v), Ok(d)) = (
                parts[0].parse::<f64>(),
                parts[1].parse::<f64>(),
                parts[2].parse::<f64>(),
            )
        {
            out.push((u, v, d));
        }
    }
    out
}

fn encode_nurbs_holes_meta(holes: &[(f64, f64, f64)]) -> String {
    holes
        .iter()
        .map(|(u, v, d)| format!("{u:.6},{v:.6},{d:.6}"))
        .collect::<Vec<_>>()
        .join(";")
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_nurbs_canopy_solid(
    w_mm: f32,
    d_mm: f32,
    crown_h_mm: f32,
    thickness_mm: f32,
    holes: &[(f64, f64, f64)],
    part_name: &str,
    line: usize,
) -> Result<BRepSolid, String> {
    if w_mm <= 2.0 || d_mm <= 2.0 || crown_h_mm <= 1.0 || thickness_mm <= 0.2 {
        return Err(format!(
            "line {line}: `nurbs_canopy` requires positive dimensions (w={w_mm}, d={d_mm}, crown_h={crown_h_mm}, thickness={thickness_mm})"
        ));
    }

    let w = f64::from(w_mm);
    let d = f64::from(d_mm);
    let crown_h = f64::from(crown_h_mm);
    let wall_t = f64::from(thickness_mm).clamp(0.4, (crown_h * 0.6).min(w * 0.2).max(0.5));
    let z_foot = wall_t;

    // 4 smooth ergonomic arch section curves swept along Y in [-d/2, +d/2]
    const TAPER_X: [f64; 4] = [0.94, 1.0, 1.0, 0.92];
    const TAPER_H: [f64; 4] = [0.80, 0.98, 1.0, 0.84];

    let mut outer_curves = Vec::with_capacity(4);
    let mut inner_curves = Vec::with_capacity(4);
    for j in 0..4 {
        let frac = j as f64 / 3.0;
        let y = -0.5 * d + d * frac;
        let half_x = 0.5 * w * TAPER_X[j];
        let st_crown = crown_h * TAPER_H[j];

        let arch_pts: Vec<[f64; 3]> = (0..7)
            .map(|k| {
                let s = -1.0 + 2.0 * (k as f64 / 6.0);
                let x = half_x * s;
                let profile = (1.0 - s * s).max(0.0).powf(0.82);
                let z = z_foot + st_crown * profile;
                [x, y, z]
            })
            .collect();
        let inner_pts: Vec<[f64; 3]> = (0..7)
            .map(|k| {
                let s = -1.0 + 2.0 * (k as f64 / 6.0);
                let dx = half_x;
                let dz_ds = if s.abs() < 1e-6 {
                    0.0
                } else {
                    -2.0 * s * 0.82 * st_crown * (1.0 - s * s).max(1e-4).powf(-0.18)
                };
                let n = Vec3d::new(-dz_ds, 0.0, dx).normalize();
                let o = Vec3d::from_array(arch_pts[k]);
                let mut inp = o.sub(n.scale(wall_t));
                if k == 0 || k == 6 {
                    inp = Vec3d::new(
                        o.x - o.x.signum() * wall_t * 0.65,
                        y,
                        (o.z - wall_t * 0.75).max(0.0),
                    );
                }
                inp.to_array()
            })
            .collect();

        outer_curves.push(
            NurbsCurve::interpolate_points(&arch_pts, 3)
                .map_err(|e| format!("line {line}: nurbs_canopy outer curve failed: {e}"))?,
        );
        inner_curves.push(
            NurbsCurve::interpolate_points(&inner_pts, 3)
                .map_err(|e| format!("line {line}: nurbs_canopy inner curve failed: {e}"))?,
        );
    }

    let outer_surf = NurbsSurface::loft_curves(&outer_curves)
        .map_err(|e| format!("line {line}: nurbs_canopy outer loft failed: {e}"))?;
    let inner_surf = NurbsSurface::loft_curves(&inner_curves)
        .map_err(|e| format!("line {line}: nurbs_canopy inner loft failed: {e}"))?;

    let rect_loop = TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true);
    let mut inner_loops = Vec::with_capacity(holes.len());
    for &(u_c, v_c, port_d) in holes {
        let uc = u_c.clamp(0.12, 0.88);
        let vc = v_c.clamp(0.12, 0.88);
        let du = 0.02;
        let dv = 0.02;
        let p_u0 = Vec3d::from_array(outer_surf.eval((uc - du).max(0.0), vc));
        let p_u1 = Vec3d::from_array(outer_surf.eval((uc + du).min(1.0), vc));
        let u_span = p_u1.dist(p_u0) / ((uc + du).min(1.0) - (uc - du).max(0.0)).max(1e-6);
        let p_v0 = Vec3d::from_array(outer_surf.eval(uc, (vc - dv).max(0.0)));
        let p_v1 = Vec3d::from_array(outer_surf.eval(uc, (vc + dv).min(1.0)));
        let v_span = p_v1.dist(p_v0) / ((vc + dv).min(1.0) - (vc - dv).max(0.0)).max(1e-6);

        let max_ru = uc.min(1.0 - uc) - 0.05;
        let max_rv = vc.min(1.0 - vc) - 0.05;
        let r_u = ((port_d * 0.5) / u_span.max(1.0)).clamp(0.04, max_ru.max(0.05));
        let r_v = ((port_d * 0.5) / v_span.max(1.0)).clamp(0.04, max_rv.max(0.05));
        inner_loops.push(TrimLoop2D::circle(uc, vc, r_u, r_v, 28, false));
    }

    let outer_face = TrimmedNurbsFace {
        face_path: format!("{part_name}.skin"),
        surface: outer_surf,
        outer_loop: rect_loop,
        inner_loops,
        color_rgb: [0.36, 0.68, 0.52],
        is_inward: false,
    };

    let tess = outer_face.tessellate_detailed(0.15);
    if tess.positions.is_empty() || tess.triangles.is_empty() {
        return Err(format!(
            "line {line}: `nurbs_canopy` tessellation produced empty surface"
        ));
    }

    let mut solid = BRepSolid::new(part_name);
    let n = tess.positions.len();
    let mut outer_vid = Vec::with_capacity(n);
    let mut inner_vid = Vec::with_capacity(n);
    for (idx, &pos) in tess.positions.iter().enumerate() {
        outer_vid.push(solid.add_vertex(pos));
        let [u, v] = tess.uvs[idx];
        let ip = Vec3d::from_array(inner_surf.eval(u, v)).to_vec3();
        inner_vid.push(solid.add_vertex(ip));
    }

    let mut dir_edges: HashSet<(u32, u32)> = HashSet::with_capacity(tess.triangles.len() * 3);
    let mut all_tris: Vec<(u32, u32, u32, &'static str)> =
        Vec::with_capacity(tess.triangles.len() * 2 + tess.outer_ring.len() * 2 + 128);

    for &[a, b, c] in &tess.triangles {
        dir_edges.insert((a, b));
        dir_edges.insert((b, c));
        dir_edges.insert((c, a));
        all_tris.push((
            outer_vid[a as usize],
            outer_vid[b as usize],
            outer_vid[c as usize],
            "skin",
        ));
        all_tris.push((
            inner_vid[a as usize],
            inner_vid[c as usize],
            inner_vid[b as usize],
            "inner_skin",
        ));
    }

    let mut inner_ring_verts: HashSet<u32> = HashSet::new();
    for ring in &tess.inner_rings {
        for &vid in ring {
            inner_ring_verts.insert(vid);
        }
    }

    // Sort boundary edges before stitching the outer and inner skins.
    let mut boundary_edges: Vec<(u32, u32)> = dir_edges
        .iter()
        .copied()
        .filter(|&(u, v)| !dir_edges.contains(&(v, u)))
        .collect();
    boundary_edges.sort_unstable();

    for (u, v) in boundary_edges {
        let role = if inner_ring_verts.contains(&u) && inner_ring_verts.contains(&v) {
            "port"
        } else {
            "rim"
        };
        let ou = outer_vid[u as usize];
        let ov = outer_vid[v as usize];
        let iu = inner_vid[u as usize];
        let iv = inner_vid[v as usize];
        all_tris.push((ov, ou, iu, role));
        all_tris.push((ov, iu, iv, role));
    }

    // Ensure strictly positive enclosed volume
    let mut signed_vol6 = 0.0f64;
    for &(a, b, c, _) in &all_tris {
        let pa = Vec3d::from_vec3(solid.vertices[a as usize].pos);
        let pb = Vec3d::from_vec3(solid.vertices[b as usize].pos);
        let pc = Vec3d::from_vec3(solid.vertices[c as usize].pos);
        signed_vol6 += pa.dot(pb.cross(pc));
    }
    if signed_vol6 < 0.0 {
        for t in &mut all_tris {
            std::mem::swap(&mut t.1, &mut t.2);
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(all_tris.len() * 2);
    emit_tagged_faceted_tris(
        &mut solid,
        &mut edge_map,
        &all_tris,
        part_name,
        "nurbs_canopy",
    );

    solid.metadata.insert("nurbs_kind".into(), "canopy".into());
    solid.metadata.insert("nurbs_w".into(), format!("{w_mm}"));
    solid.metadata.insert("nurbs_d".into(), format!("{d_mm}"));
    solid
        .metadata
        .insert("nurbs_crown_h".into(), format!("{crown_h_mm}"));
    solid
        .metadata
        .insert("nurbs_thickness".into(), format!("{thickness_mm}"));
    if !holes.is_empty() {
        solid
            .metadata
            .insert("nurbs_holes".into(), encode_nurbs_holes_meta(holes));
    }

    Ok(solid)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_sheet_bracket_solid(
    w_mm: f32,
    base_l_mm: f32,
    flange_h_mm: f32,
    thickness_mm: f32,
    bend_r_mm: f32,
    angle_deg: f32,
    k_factor: f32,
    material_raw: &str,
    u_channel: bool,
    part_name: &str,
    line: usize,
) -> Result<(BRepSolid, SheetDecl), String> {
    if w_mm <= 1.0
        || base_l_mm <= 2.0
        || flange_h_mm <= 2.0
        || thickness_mm < 0.2
        || bend_r_mm < 0.1
    {
        return Err(format!(
            "line {line}: `sheet_bracket` requires positive dimensions (w={w_mm}, base_l={base_l_mm}, flange_h={flange_h_mm}, t={thickness_mm}, bend_r={bend_r_mm})"
        ));
    }
    if !(10.0..=170.0).contains(&angle_deg) {
        return Err(format!(
            "line {line}: `sheet_bracket` bend angle must be in 10..170 deg, got {angle_deg}"
        ));
    }
    let kf = k_factor.clamp(0.10, 0.80);
    let t = thickness_mm;
    let r_in = bend_r_mm;
    let r_out = r_in + t;
    let theta = angle_deg.to_radians();
    let dir_y = theta.cos();
    let dir_z = theta.sin();
    let n_arc = 10usize;
    let setback = r_out * (theta * 0.5).tan().clamp(0.2, 2.0);
    let straight_flange = (flange_h_mm - setback).max(t);

    let mut poly_yz: Vec<Vec2> = Vec::with_capacity(64);
    let bend_center_yz: Vec2;
    let y_tan_pos: f32;
    let y_flat_min: f32;

    if u_channel {
        // Symmetric U-channel centered around Y = 0 with flanges on both -Y and +Y ends
        let half_flat = ((base_l_mm * 0.5) - setback).max(t * 2.0);
        y_tan_pos = half_flat;
        y_flat_min = -half_flat;
        let cy_r = half_flat;
        let cy_l = -half_flat;
        let cz = t + r_in;
        bend_center_yz = Vec2::new(cy_r, cz);

        // Bottom flat left->right
        poly_yz.push(Vec2::new(cy_l, 0.0));
        poly_yz.push(Vec2::new(cy_r, 0.0));
        // Right outer arc (-pi/2 -> -pi/2 + theta)
        for k in 1..=n_arc {
            let a = -FRAC_PI_2 + theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_r + r_out * a.cos(), cz + r_out * a.sin()));
        }
        let r_out_end = *poly_yz.last().unwrap();
        let a_end = -FRAC_PI_2 + theta;
        let r_in_end = Vec2::new(cy_r + r_in * a_end.cos(), cz + r_in * a_end.sin());
        poly_yz.push(Vec2::new(
            r_out_end.x + dir_y * straight_flange,
            r_out_end.y + dir_z * straight_flange,
        ));
        poly_yz.push(Vec2::new(
            r_in_end.x + dir_y * straight_flange,
            r_in_end.y + dir_z * straight_flange,
        ));
        // Right inner arc back to top of base
        for k in 0..=n_arc {
            let a = a_end - theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_r + r_in * a.cos(), cz + r_in * a.sin()));
        }
        // Left inner arc (mirrored across Y=0: angle -pi/2 -> -pi/2 - theta)
        let a_left_end = -FRAC_PI_2 - theta;
        for k in 0..=n_arc {
            let a = -FRAC_PI_2 - theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_l + r_in * a.cos(), cz + r_in * a.sin()));
        }
        let l_in_end = *poly_yz.last().unwrap();
        let l_out_end = Vec2::new(
            cy_l + r_out * a_left_end.cos(),
            cz + r_out * a_left_end.sin(),
        );
        let l_dir_y = -dir_y;
        poly_yz.push(Vec2::new(
            l_in_end.x + l_dir_y * straight_flange,
            l_in_end.y + dir_z * straight_flange,
        ));
        poly_yz.push(Vec2::new(
            l_out_end.x + l_dir_y * straight_flange,
            l_out_end.y + dir_z * straight_flange,
        ));
        // Left outer arc back to bottom flat
        for k in 0..n_arc {
            let a = a_left_end + theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(cy_l + r_out * a.cos(), cz + r_out * a.sin()));
        }
    } else {
        // L-bracket centered around Y = 0
        let y_shift = -0.5 * base_l_mm;
        let y_start = y_shift;
        let y_tan = y_shift + (base_l_mm - setback).max(t * 2.0);
        y_tan_pos = y_tan;
        y_flat_min = y_start;
        let cz = t + r_in;
        bend_center_yz = Vec2::new(y_tan, cz);

        poly_yz.push(Vec2::new(y_start, 0.0));
        poly_yz.push(Vec2::new(y_tan, 0.0));
        for k in 1..=n_arc {
            let a = -FRAC_PI_2 + theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(y_tan + r_out * a.cos(), cz + r_out * a.sin()));
        }
        let out_end = *poly_yz.last().unwrap();
        let a_end = -FRAC_PI_2 + theta;
        let in_end = Vec2::new(y_tan + r_in * a_end.cos(), cz + r_in * a_end.sin());
        poly_yz.push(Vec2::new(
            out_end.x + dir_y * straight_flange,
            out_end.y + dir_z * straight_flange,
        ));
        poly_yz.push(Vec2::new(
            in_end.x + dir_y * straight_flange,
            in_end.y + dir_z * straight_flange,
        ));
        for k in 0..=n_arc {
            let a = a_end - theta * (k as f32 / n_arc as f32);
            poly_yz.push(Vec2::new(y_tan + r_in * a.cos(), cz + r_in * a.sin()));
        }
        poly_yz.push(Vec2::new(y_start, t));
    }

    let raw = ops::extrude(&Profile2D::polygon(&poly_yz), w_mm, part_name)
        .map_err(|e| format!("line {line}: sheet_bracket extrude failed: {e}"))?;
    let r1 = ops::rotate_xyz(&raw, 90.0, 0.0, 0.0);
    let r2 = ops::rotate_xyz(&r1, 0.0, 0.0, 90.0);
    let mut solid = ops::translate(&r2, -w_mm * 0.5, 0.0, 0.0);

    // Optional clean bend-relief circular notches near bend tangent when base & width allow ample clearance
    let relief_d = (t * 1.1).clamp(1.2, 3.0);
    let relief_r = relief_d * 0.5;
    let flat_span = y_tan_pos - y_flat_min;
    if w_mm >= 16.0 && flat_span >= relief_d + 4.0 {
        let rx = (w_mm * 0.5 - relief_r - 2.5).max(3.0);
        let ry = y_tan_pos - relief_r - 1.5;
        if ry > y_flat_min + relief_r + 1.0
            && let Ok(s1) =
                ops::add_bore(&solid, BoreSpec::through("relief_l", [-rx, ry], relief_d))
            && let Ok(s2) = ops::add_bore(&s1, BoreSpec::through("relief_r", [rx, ry], relief_d))
        {
            solid = s2;
        }
    }

    // Deterministic semantic face naming: `<part>.base`, `<part>.flange`, `<part>.bend_line`, ...
    let flange_out_n = Vec3::new(0.0, theta.sin(), -theta.cos()).normalize();
    let flange_in_n = flange_out_n.scale(-1.0);
    let mut role_counts: HashMap<&'static str, usize> = HashMap::new();
    for f in &mut solid.faces {
        let role: &'static str = match f.surface {
            AnalyticSurface::Cylinder { inward: true, .. } => "relief",
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.z > 0.95 && (origin.z - t).abs() < 0.25 =>
            {
                "base"
            }
            AnalyticSurface::Plane { origin, normal, .. }
                if normal.z < -0.95 && origin.z.abs() < 0.25 =>
            {
                "base_bottom"
            }
            AnalyticSurface::Plane { normal, .. }
                if normal.dot(flange_in_n) > 0.96 || normal.dot(flange_out_n) > 0.96 =>
            {
                "flange"
            }
            AnalyticSurface::Plane { origin, normal, .. } if normal.x.abs() < 0.15 => {
                // Distinguish inner concave bend arc vs outer convex bend arc vs tip edges
                let dy = origin.y - bend_center_yz.x;
                let dz = origin.z - bend_center_yz.y;
                let dist_center = dy.hypot(dz);
                if (dist_center - r_in).abs() < t * 0.45 && (dy * normal.y + dz * normal.z) < 0.0 {
                    "bend_line"
                } else if (dist_center - r_out).abs() < t * 0.45
                    && (dy * normal.y + dz * normal.z) > 0.0
                {
                    "bend_outer"
                } else {
                    "edge"
                }
            }
            _ => "edge",
        };
        let cnt = role_counts.entry(role).or_insert(0);
        let idx = *cnt;
        *cnt += 1;
        f.path = if idx == 0 {
            format!("{part_name}.{role}")
        } else {
            format!("{part_name}.{role}[{idx}]")
        };
        f.lineage.role = role.into();
        f.min_wall_mm = Some(t);
    }

    let sheet_material_label = normalize_sheet_material_name(material_raw);
    solid.metadata.insert("process".into(), "sheet".into());
    solid
        .metadata
        .insert("sheet_material".into(), sheet_material_label.clone());
    solid
        .metadata
        .insert("sheet_thickness_mm".into(), format!("{t:.2}"));
    solid
        .metadata
        .insert("sheet_bend_r_mm".into(), format!("{r_in:.2}"));
    solid
        .metadata
        .insert("sheet_angle_deg".into(), format!("{angle_deg:.1}"));
    solid
        .metadata
        .insert("sheet_k_factor".into(), format!("{kf:.3}"));

    let decl = SheetDecl {
        part_name: part_name.to_string(),
        width_mm: w_mm,
        base_length_mm: base_l_mm,
        flange_height_mm: flange_h_mm,
        thickness_mm: t,
        bend_radius_mm: r_in,
        bend_angle_deg: angle_deg,
        k_factor: kf,
        material: material_raw.to_string(),
        u_channel,
        line,
    };

    Ok((solid, decl))
}

fn normalize_sheet_material_name(raw: &str) -> String {
    let low = raw.trim().to_ascii_lowercase();
    if low == "5052" || low == "5052-h32" || low == "al5052" || low == "al5052-h32" {
        "5052-H32 Aluminum Sheet".into()
    } else if low == "6061" || low == "6061-t6" || low == "al6061" {
        "6061-T6 Aluminum Sheet".into()
    } else if low.contains("sheet") {
        raw.trim().to_string()
    } else {
        format!("{} Sheet", raw.trim())
    }
}

pub(super) fn build_rib_solid(
    w_mm: f32,
    d_mm: f32,
    h_mm: f32,
    r_start_mm: f32,
    r_end_mm: f32,
    part_name: &str,
    line: usize,
) -> Result<BRepSolid, String> {
    if w_mm <= 0.5 || d_mm <= 0.5 || h_mm <= 0.5 {
        return Err(format!(
            "line {line}: `rib` requires positive dimensions (w={w_mm}, d={d_mm}, h={h_mm})"
        ));
    }
    if r_start_mm < 0.0 || r_end_mm < 0.0 || !r_start_mm.is_finite() || !r_end_mm.is_finite() {
        return Err(format!(
            "line {line}: `rib` fillet radii must be >= 0 (r_start={r_start_mm}, r_end={r_end_mm})"
        ));
    }

    let r_max = r_start_mm.max(r_end_mm);
    if r_max < 1e-4 {
        let mut s = ops::box_solid(w_mm, d_mm, h_mm, part_name)?;
        if let Some(f) = s.faces.first_mut() {
            f.path = format!("{part_name}.rib_fillet");
            f.lineage.role = "rib_fillet".into();
        }
        return Ok(s);
    }

    let n_st = 10usize;
    let n_arc = 6usize;
    let m = 3 + (n_arc + 1); // 0:back-bot, 1:back-top, 2:front-top, 3..=3+n_arc: fillet arc to deck
    let half_w = w_mm * 0.5;
    let half_d = d_mm * 0.5;
    let max_r = (h_mm - 0.15).max(0.1);

    let mut solid = BRepSolid::new(part_name);
    let mut grid: Vec<Vec<u32>> = Vec::with_capacity(n_st + 1);
    for st in 0..=n_st {
        let u = st as f32 / n_st as f32;
        let x = -half_w + w_mm * u;
        let r_u = (r_start_mm + (r_end_mm - r_start_mm) * u).clamp(0.05, max_r);
        let mut col = Vec::with_capacity(m);
        col.push(solid.add_vertex(Vec3::new(x, -half_d, 0.0)));
        col.push(solid.add_vertex(Vec3::new(x, -half_d, h_mm)));
        col.push(solid.add_vertex(Vec3::new(x, half_d, h_mm)));
        for k in 0..=n_arc {
            let ang = PI + FRAC_PI_2 * (k as f32 / n_arc as f32);
            let y = half_d + r_u + r_u * ang.cos();
            let z = (r_u + r_u * ang.sin()).max(0.0);
            col.push(solid.add_vertex(Vec3::new(x, y, z)));
        }
        grid.push(col);
    }

    let mut tris: Vec<(u32, u32, u32, &'static str)> = Vec::with_capacity(n_st * m * 2);
    for st in 0..n_st {
        for k in 0..m {
            let kn = (k + 1) % m;
            let role = match k {
                0 => "back",
                1 => "top",
                2 => "front",
                idx if idx < m - 1 => "rib_fillet",
                _ => "bottom",
            };
            let a = grid[st][kn];
            let b = grid[st][k];
            let c = grid[st + 1][k];
            let d = grid[st + 1][kn];
            tris.push((a, b, c, role));
            tris.push((a, c, d, role));
        }
    }

    let mut edge_map: HashMap<(u32, u32), u32> = HashMap::with_capacity(tris.len() * 2);
    emit_tagged_faceted_tris(&mut solid, &mut edge_map, &tris, part_name, "rib");

    // Left end cap (`x = -half_w`, outward normal `-X`, loop `0 -> 1 -> ... -> m-1 -> 0`)
    let left_ces: Vec<CoEdge> = (0..m)
        .map(|k| intern_line_coedge(&mut solid, &mut edge_map, grid[0][k], grid[0][(k + 1) % m]))
        .collect();
    solid.add_face(
        format!("{part_name}.left"),
        FaceLineage::new("rib", "left"),
        AnalyticSurface::Plane {
            origin: Vec3::new(-half_w, 0.0, 0.0),
            normal: Vec3::new(-1.0, 0.0, 0.0),
            u_axis: Vec3::Y,
        },
        vec![FaceLoop {
            coedges: left_ces,
            is_outer: true,
        }],
        solid.color,
        Some(d_mm),
        DiffTag::Unchanged,
    );

    // Right end cap (`x = +half_w`, outward normal `+X`, loop reversed)
    let right_ces: Vec<CoEdge> = (0..m)
        .rev()
        .map(|k| {
            intern_line_coedge(
                &mut solid,
                &mut edge_map,
                grid[n_st][(k + 1) % m],
                grid[n_st][k],
            )
        })
        .collect();
    solid.add_face(
        format!("{part_name}.right"),
        FaceLineage::new("rib", "right"),
        AnalyticSurface::Plane {
            origin: Vec3::new(half_w, 0.0, 0.0),
            normal: Vec3::X,
            u_axis: Vec3::Y,
        },
        vec![FaceLoop {
            coedges: right_ces,
            is_outer: true,
        }],
        solid.color,
        Some(d_mm),
        DiffTag::Unchanged,
    );

    Ok(solid)
}
