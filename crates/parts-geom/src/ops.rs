use crate::brep::{
    AnalyticSurface, BRepAssembly, BRepEdge, BRepFace, BRepSolid, CoEdge, EdgeCurve, FaceLineage,
    FaceLoop, ortho_basis,
};
use crate::profile2d::{Contour2D, ContourKind, Profile2D, Vec2};
use crate::{DiffTag, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// Axis selector for mirroring a solid across a coordinate plane through the origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MirrorAxis {
    X,
    Y,
    Z,
}

/// Specification for cutting a precision cylindrical bore (through or blind, with optional
/// counterbore and 45-degree entry chamfer) into a `BRepSolid`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoreSpec {
    pub name: String,
    pub center_xy: [f32; 2],
    pub axis: Vec3,
    pub diameter: f32,
    /// `None` = through-hole; `Some(d)` = blind bore of depth `d` from the entry face.
    pub depth: Option<f32>,
    /// Optional `(counterbore_diameter, counterbore_depth)` from the entry face.
    pub counterbore: Option<(f32, f32)>,
    /// Optional 45-degree entry chamfer distance at the entry rim.
    pub chamfer: Option<f32>,
    /// Optional engineering fit hint (e.g. `"H7/g6"`, `"clearance"`, `"heat-set"`).
    pub fit_hint: Option<String>,
}

impl BoreSpec {
    pub fn through(name: impl Into<String>, center_xy: [f32; 2], diameter: f32) -> Self {
        Self {
            name: name.into(),
            center_xy,
            axis: Vec3::Z,
            diameter,
            depth: None,
            counterbore: None,
            chamfer: None,
            fit_hint: None,
        }
    }

    pub fn blind(name: impl Into<String>, center_xy: [f32; 2], diameter: f32, depth: f32) -> Self {
        Self {
            name: name.into(),
            center_xy,
            axis: Vec3::Z,
            diameter,
            depth: Some(depth),
            counterbore: None,
            chamfer: None,
            fit_hint: None,
        }
    }
}

// ============================================================================
// Core Extrude & Revolve Operations
// ============================================================================

/// Extrude a 2D planar profile along `+Z` from `z = 0` to `z = height` into an exact analytic B-rep.
/// Preserves exact `Cylinder` faces for `Circle`, `RoundedRect`, and `Slot` contours and holes.
pub fn extrude(profile: &Profile2D, height: f32, name: &str) -> Result<BRepSolid, String> {
    if height <= 1e-4 || !height.is_finite() {
        return Err(format!("extrude height must be positive, got {height}"));
    }
    if profile.outer.points.len() < 3 {
        return Err("extrude outer contour has fewer than 3 vertices".into());
    }

    let mut solid = BRepSolid::new(name);
    let frame = Frame3D::xy_at(0.0);

    // Build outer boundary loops & lateral faces
    let outer_ccw = profile.outer.clone().ensure_ccw();
    let (bot_outer_loop, top_outer_loop) = build_contour_prism(
        &mut solid,
        &outer_ccw,
        frame,
        height,
        false,
        name,
        "outer",
        true,
    );

    let mut bot_loops = vec![bot_outer_loop];
    let mut top_loops = vec![top_outer_loop];

    // Build inner hole loops & inward lateral faces
    for (hi, hole) in profile.holes.iter().enumerate() {
        if hole.points.len() < 3 {
            continue;
        }
        let role = hole
            .name
            .clone()
            .unwrap_or_else(|| format!("hole[{hi}]"));
        let hole_ccw = hole.clone().ensure_ccw();
        let (bot_h, top_h) = build_contour_prism(
            &mut solid,
            &hole_ccw,
            frame,
            height,
            true,
            name,
            &role,
            true,
        );
        bot_loops.push(bot_h);
        top_loops.push(top_h);
    }

    // Planar bottom cap (z = 0, normal -Z)
    solid.add_face(
        format!("{name}.bottom"),
        FaceLineage::new("extrude", "bottom"),
        AnalyticSurface::Plane {
            origin: Vec3::ZERO,
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        bot_loops,
        solid.color,
        None,
        DiffTag::Unchanged,
    );

    // Planar top cap (z = height, normal +Z)
    solid.add_face(
        format!("{name}.top"),
        FaceLineage::new("extrude", "top"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, height),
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

/// Revolve a closed 2D `(r, z)` cross-section around the `+Z` axis by `angle_deg` (`0 < deg <= 360`).
/// Emits exact `Plane`, `Cylinder`, and `Cone` analytic faces (plus planar end-caps for partial sweeps).
pub fn revolve(profile_rz: &[(f32, f32)], angle_deg: f32, name: &str) -> Result<BRepSolid, String> {
    if angle_deg <= 1e-3 || angle_deg > 360.0 + 1e-3 || !angle_deg.is_finite() {
        return Err(format!(
            "revolve angle_deg must be in (0, 360], got {angle_deg}"
        ));
    }
    let mut pts: Vec<(f32, f32)> = Vec::with_capacity(profile_rz.len());
    for &(r, z) in profile_rz {
        if r < -1e-4 {
            return Err(format!("revolve radius must be >= 0, got {r}"));
        }
        let p = (r.max(0.0), z);
        if pts
            .last()
            .is_none_or(|&(pr, pz)| (p.0 - pr).hypot(p.1 - pz) > 1e-5)
        {
            pts.push(p);
        }
    }
    if pts.len() >= 2 {
        let f = pts[0];
        let l = *pts.last().unwrap();
        if (f.0 - l.0).hypot(f.1 - l.1) <= 1e-5 {
            pts.pop();
        }
    }
    if pts.len() < 3 {
        return Err("revolve profile must have at least 3 distinct (r, z) points".into());
    }

    // Ensure CCW orientation in (r, z) so outward normal is (dz, -dr)
    let mut area2 = 0.0f64;
    for i in 0..pts.len() {
        let (r0, z0) = pts[i];
        let (r1, z1) = pts[(i + 1) % pts.len()];
        area2 += (r0 as f64) * (z1 as f64) - (r1 as f64) * (z0 as f64);
    }
    if area2.abs() < 1e-6 {
        return Err("revolve profile has zero area".into());
    }
    if area2 < 0.0 {
        pts.reverse();
    }

    let full = (angle_deg - 360.0).abs() < 1e-2;
    let mut solid = BRepSolid::new(name);
    let n = pts.len();

    if full {
        // Create one full-circle edge per off-axis profile vertex
        let mut circ_edge: Vec<Option<u32>> = vec![None; n];
        for (i, &(r, z)) in pts.iter().enumerate() {
            if r > 1e-5 {
                let vid = solid.add_vertex(Vec3::new(r, 0.0, z));
                let eid = solid.add_edge(
                    vid,
                    vid,
                    EdgeCurve::Circle {
                        center: Vec3::new(0.0, 0.0, z),
                        axis: Vec3::Z,
                        u_axis: Vec3::X,
                        radius: r,
                        full_circle: true,
                        sweep_rad: TAU,
                    },
                );
                circ_edge[i] = Some(eid);
            }
        }

        let mut face_idx = 0usize;
        for i in 0..n {
            let j = (i + 1) % n;
            let (r0, z0) = pts[i];
            let (r1, z1) = pts[j];
            if r0 <= 1e-5 && r1 <= 1e-5 {
                continue; // on-axis interior segment
            }
            let dr = r1 - r0;
            let dz = z1 - z0;
            if dr.hypot(dz) < 1e-5 {
                continue;
            }
            let role = format!("revolve[{face_idx}]");
            face_idx += 1;

            if dz.abs() < 1e-4 {
                // Horizontal planar disk or annulus (normal along -Z if dr > 0, +Z if dr < 0)
                let normal = if dr > 0.0 {
                    Vec3::new(0.0, 0.0, -1.0)
                } else {
                    Vec3::Z
                };
                let mut loops = Vec::new();
                if dr > 0.0 {
                    // Outer is r1 (rev = true), optional hole is r0 (rev = false)
                    if let Some(e1) = circ_edge[j] {
                        loops.push(FaceLoop {
                            coedges: vec![CoEdge {
                                edge_id: e1,
                                reversed: true,
                            }],
                            is_outer: true,
                        });
                    }
                    if let Some(e0) = circ_edge[i] {
                        loops.push(FaceLoop {
                            coedges: vec![CoEdge {
                                edge_id: e0,
                                reversed: false,
                            }],
                            is_outer: false,
                        });
                    }
                } else {
                    // Outer is r0 (rev = false), optional hole is r1 (rev = true)
                    if let Some(e0) = circ_edge[i] {
                        loops.push(FaceLoop {
                            coedges: vec![CoEdge {
                                edge_id: e0,
                                reversed: false,
                            }],
                            is_outer: true,
                        });
                    }
                    if let Some(e1) = circ_edge[j] {
                        loops.push(FaceLoop {
                            coedges: vec![CoEdge {
                                edge_id: e1,
                                reversed: true,
                            }],
                            is_outer: false,
                        });
                    }
                }
                solid.add_face(
                    format!("{name}.{role}"),
                    FaceLineage::new("revolve", &role),
                    AnalyticSurface::Plane {
                        origin: Vec3::new(0.0, 0.0, z0),
                        normal,
                        u_axis: Vec3::X,
                    },
                    loops,
                    solid.color,
                    None,
                    DiffTag::Unchanged,
                );
            } else if dr.abs() < 1e-4 {
                // Vertical cylinder (dz > 0 => outward, dz < 0 => inward bore)
                let inward = dz < 0.0;
                let z_min = z0.min(z1);
                let mut loops = Vec::new();
                if let Some(e0) = circ_edge[i] {
                    loops.push(FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e0,
                            reversed: false,
                        }],
                        is_outer: true,
                    });
                }
                if let Some(e1) = circ_edge[j] {
                    loops.push(FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e1,
                            reversed: true,
                        }],
                        is_outer: true,
                    });
                }
                solid.add_face(
                    format!("{name}.{role}"),
                    FaceLineage::new("revolve", &role),
                    AnalyticSurface::Cylinder {
                        origin: Vec3::new(0.0, 0.0, z_min),
                        axis: Vec3::Z,
                        radius: 0.5 * (r0 + r1),
                        inward,
                    },
                    loops,
                    solid.color,
                    None,
                    DiffTag::Unchanged,
                );
            } else {
                // Conical frustum or pointed cone
                // Outward normal in (r, z) is (dz, -dr). Inward iff radial component dz < 0.
                let inward = dz < 0.0;
                let (z_bot, r_bot, r_top, h) = if z1 > z0 {
                    (z0, r0, r1, z1 - z0)
                } else {
                    (z1, r1, r0, z0 - z1)
                };
                let mut loops = Vec::new();
                if let Some(e0) = circ_edge[i] {
                    loops.push(FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e0,
                            reversed: false,
                        }],
                        is_outer: true,
                    });
                }
                if let Some(e1) = circ_edge[j] {
                    loops.push(FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e1,
                            reversed: true,
                        }],
                        is_outer: true,
                    });
                }
                solid.add_face(
                    format!("{name}.{role}"),
                    FaceLineage::new("revolve", &role),
                    AnalyticSurface::Cone {
                        origin: Vec3::new(0.0, 0.0, z_bot),
                        axis: Vec3::Z,
                        r_bottom: r_bot,
                        r_top,
                        height: h,
                        inward,
                    },
                    loops,
                    solid.color,
                    None,
                    DiffTag::Unchanged,
                );
            }
        }
    } else {
        // Partial sweep: 0 < angle_deg < 360
        let sweep = angle_deg.to_radians();
        let (sa, ca) = sweep.sin_cos();
        let mut v_start = Vec::with_capacity(n);
        let mut v_end = Vec::with_capacity(n);
        let mut arc_edge: Vec<Option<u32>> = vec![None; n];

        for (i, &(r, z)) in pts.iter().enumerate() {
            if r <= 1e-5 {
                let vid = solid.add_vertex(Vec3::new(0.0, 0.0, z));
                v_start.push(vid);
                v_end.push(vid);
            } else {
                let vs = solid.add_vertex(Vec3::new(r, 0.0, z));
                let ve = solid.add_vertex(Vec3::new(r * ca, r * sa, z));
                let ae = solid.add_edge(
                    vs,
                    ve,
                    EdgeCurve::Circle {
                        center: Vec3::new(0.0, 0.0, z),
                        axis: Vec3::Z,
                        u_axis: Vec3::X,
                        radius: r,
                        full_circle: false,
                        sweep_rad: sweep,
                    },
                );
                v_start.push(vs);
                v_end.push(ve);
                arc_edge[i] = Some(ae);
            }
        }

        let mut start_edges = Vec::with_capacity(n);
        let mut end_edges = Vec::with_capacity(n);
        for i in 0..n {
            let j = (i + 1) % n;
            let es = solid.add_edge(v_start[i], v_start[j], EdgeCurve::Line);
            let ee = if v_start[i] == v_end[i] && v_start[j] == v_end[j] {
                es // shared on-axis segment
            } else {
                solid.add_edge(v_end[i], v_end[j], EdgeCurve::Line)
            };
            start_edges.push(es);
            end_edges.push(ee);
        }

        // Start cap plane (theta = 0, outward normal -Y)
        solid.add_face(
            format!("{name}.cap_start"),
            FaceLineage::new("revolve", "cap_start"),
            AnalyticSurface::Plane {
                origin: Vec3::new(pts[0].0, 0.0, pts[0].1),
                normal: Vec3::new(0.0, -1.0, 0.0),
                u_axis: Vec3::X,
            },
            vec![FaceLoop {
                coedges: start_edges
                    .iter()
                    .map(|&eid| CoEdge {
                        edge_id: eid,
                        reversed: false,
                    })
                    .collect(),
                is_outer: true,
            }],
            solid.color,
            None,
            DiffTag::Unchanged,
        );

        // End cap plane (theta = sweep, outward normal (-sin, cos, 0))
        solid.add_face(
            format!("{name}.cap_end"),
            FaceLineage::new("revolve", "cap_end"),
            AnalyticSurface::Plane {
                origin: Vec3::new(pts[0].0 * ca, pts[0].0 * sa, pts[0].1),
                normal: Vec3::new(-sa, ca, 0.0),
                u_axis: Vec3::new(ca, sa, 0.0),
            },
            vec![FaceLoop {
                coedges: end_edges
                    .iter()
                    .rev()
                    .map(|&eid| CoEdge {
                        edge_id: eid,
                        reversed: true,
                    })
                    .collect(),
                is_outer: true,
            }],
            solid.color,
            None,
            DiffTag::Unchanged,
        );

        // Revolved side faces
        let mut face_idx = 0usize;
        for i in 0..n {
            let j = (i + 1) % n;
            let (r0, z0) = pts[i];
            let (r1, z1) = pts[j];
            if r0 <= 1e-5 && r1 <= 1e-5 {
                continue;
            }
            let dr = r1 - r0;
            let dz = z1 - z0;
            let role = format!("revolve[{face_idx}]");
            face_idx += 1;

            let mut coedges = Vec::with_capacity(4);
            if let Some(a0) = arc_edge[i] {
                coedges.push(CoEdge {
                    edge_id: a0,
                    reversed: false,
                });
            }
            coedges.push(CoEdge {
                edge_id: end_edges[i],
                reversed: false,
            });
            if let Some(a1) = arc_edge[j] {
                coedges.push(CoEdge {
                    edge_id: a1,
                    reversed: true,
                });
            }
            coedges.push(CoEdge {
                edge_id: start_edges[i],
                reversed: true,
            });

            let surface = if dz.abs() < 1e-4 {
                AnalyticSurface::Plane {
                    origin: Vec3::new(0.0, 0.0, z0),
                    normal: if dr > 0.0 {
                        Vec3::new(0.0, 0.0, -1.0)
                    } else {
                        Vec3::Z
                    },
                    u_axis: Vec3::X,
                }
            } else if dr.abs() < 1e-4 {
                AnalyticSurface::Cylinder {
                    origin: Vec3::new(0.0, 0.0, z0.min(z1)),
                    axis: Vec3::Z,
                    radius: 0.5 * (r0 + r1),
                    inward: dz < 0.0,
                }
            } else {
                let (z_bot, r_bot, r_top, h) = if z1 > z0 {
                    (z0, r0, r1, z1 - z0)
                } else {
                    (z1, r1, r0, z0 - z1)
                };
                AnalyticSurface::Cone {
                    origin: Vec3::new(0.0, 0.0, z_bot),
                    axis: Vec3::Z,
                    r_bottom: r_bot,
                    r_top,
                    height: h,
                    inward: dz < 0.0,
                }
            };

            solid.add_face(
                format!("{name}.{role}"),
                FaceLineage::new("revolve", &role),
                surface,
                vec![FaceLoop {
                    coedges,
                    is_outer: true,
                }],
                solid.color,
                None,
                DiffTag::Unchanged,
            );
        }
    }

    Ok(solid)
}

// ============================================================================
// Exact Analytic Primitives
// ============================================================================

/// Axis-aligned box centered in XY (`[-w/2, w/2] × [-d/2, d/2]`) sitting on `z in [0, h]`.
pub fn box_solid(w: f32, d: f32, h: f32, name: &str) -> Result<BRepSolid, String> {
    if w <= 1e-4 || d <= 1e-4 || h <= 1e-4 {
        return Err(format!("box dimensions must be positive ({w}, {d}, {h})"));
    }
    let mut s = extrude(&Profile2D::rect(w, d), h, name)?;
    // Give clean semantic names to the 4 side walls: front (-Y), right (+X), back (+Y), left (-X)
    let side_names = ["front", "right", "back", "left"];
    for (idx, &role) in side_names.iter().enumerate() {
        if let Some(face) = s.faces.get_mut(idx) {
            face.path = format!("{name}.{role}");
            face.lineage = FaceLineage::new("box", role);
        }
    }
    Ok(s)
}

/// Exact analytic cylinder centered at XY `(0, 0)` with diameter `d` and height `h` (`z in [0, h]`).
pub fn cylinder_solid(d: f32, h: f32, name: &str) -> Result<BRepSolid, String> {
    if d <= 1e-4 || h <= 1e-4 {
        return Err(format!("cylinder dimensions must be positive (d={d}, h={h})"));
    }
    extrude(&Profile2D::circle(d), h, name)
}

/// Exact analytic cone or frustum centered at XY `(0, 0)`, `z in [0, h]`.
/// Supports pointed cones (`d_top == 0` or `d_bot == 0`) and frustums (`d_bot > 0 && d_top > 0`).
pub fn cone_solid(d_bot: f32, d_top: f32, h: f32, name: &str) -> Result<BRepSolid, String> {
    if h <= 1e-4 || d_bot < 0.0 || d_top < 0.0 || (d_bot <= 1e-4 && d_top <= 1e-4) {
        return Err(format!(
            "invalid cone dimensions (d_bot={d_bot}, d_top={d_top}, h={h})"
        ));
    }
    let r_bot = d_bot * 0.5;
    let r_top = d_top * 0.5;
    let mut prof = Vec::with_capacity(4);
    prof.push((0.0, 0.0));
    if r_bot > 1e-5 {
        prof.push((r_bot, 0.0));
    }
    if r_top > 1e-5 {
        prof.push((r_top, h));
    }
    prof.push((0.0, h));
    let mut s = revolve(&prof, 360.0, name)?;
    // Assign semantic names to bottom / outer / top faces
    for f in &mut s.faces {
        match f.surface {
            AnalyticSurface::Cone { .. } | AnalyticSurface::Cylinder { .. } => {
                f.path = format!("{name}.outer");
                f.lineage = FaceLineage::new("cone", "outer");
            }
            AnalyticSurface::Plane { normal, .. } if normal.z < 0.0 => {
                f.path = format!("{name}.bottom");
                f.lineage = FaceLineage::new("cone", "bottom");
            }
            AnalyticSurface::Plane { .. } => {
                f.path = format!("{name}.top");
                f.lineage = FaceLineage::new("cone", "top");
            }
            _ => {}
        }
    }
    Ok(s)
}

/// Exact analytic sphere of diameter `d` centered at origin `(0, 0, 0)` (2 manifold hemispheres).
pub fn sphere_solid(d: f32, name: &str) -> Result<BRepSolid, String> {
    if d <= 1e-4 || !d.is_finite() {
        return Err(format!("sphere diameter must be positive, got {d}"));
    }
    let r = d * 0.5;
    let mut s = BRepSolid::new(name);
    let v_eq = s.add_vertex(Vec3::new(r, 0.0, 0.0));
    let e_eq = s.add_edge(
        v_eq,
        v_eq,
        EdgeCurve::Circle {
            center: Vec3::ZERO,
            axis: Vec3::Z,
            u_axis: Vec3::X,
            radius: r,
            full_circle: true,
            sweep_rad: TAU,
        },
    );

    s.add_face(
        format!("{name}.north"),
        FaceLineage::new("sphere", "north"),
        AnalyticSurface::Sphere {
            center: Vec3::ZERO,
            radius: r,
        },
        vec![FaceLoop {
            coedges: vec![CoEdge {
                edge_id: e_eq,
                reversed: false,
            }],
            is_outer: true,
        }],
        s.color,
        None,
        DiffTag::Unchanged,
    );

    s.add_face(
        format!("{name}.south"),
        FaceLineage::new("sphere", "south"),
        AnalyticSurface::Sphere {
            center: Vec3::ZERO,
            radius: r,
        },
        vec![FaceLoop {
            coedges: vec![CoEdge {
                edge_id: e_eq,
                reversed: true,
            }],
            is_outer: true,
        }],
        s.color,
        None,
        DiffTag::Unchanged,
    );

    Ok(s)
}

/// Exact analytic torus centered at origin `(0, 0, 0)` around `+Z` with major diameter `major_d`
/// and tube diameter `minor_d` (`major_d > minor_d > 0`).
pub fn torus_solid(major_d: f32, minor_d: f32, name: &str) -> Result<BRepSolid, String> {
    let major_r = major_d * 0.5;
    let minor_r = minor_d * 0.5;
    if minor_r <= 1e-4 || major_r <= minor_r + 1e-4 {
        return Err(format!(
            "torus requires major_d ({major_d}) > minor_d ({minor_d}) > 0"
        ));
    }
    let mut s = BRepSolid::new(name);
    let r_out = major_r + minor_r;
    let r_in = major_r - minor_r;
    let v_out = s.add_vertex(Vec3::new(r_out, 0.0, 0.0));
    let v_in = s.add_vertex(Vec3::new(r_in, 0.0, 0.0));

    let e_out = s.add_edge(
        v_out,
        v_out,
        EdgeCurve::Circle {
            center: Vec3::ZERO,
            axis: Vec3::Z,
            u_axis: Vec3::X,
            radius: r_out,
            full_circle: true,
            sweep_rad: TAU,
        },
    );
    let e_in = s.add_edge(
        v_in,
        v_in,
        EdgeCurve::Circle {
            center: Vec3::ZERO,
            axis: Vec3::Z,
            u_axis: Vec3::X,
            radius: r_in,
            full_circle: true,
            sweep_rad: TAU,
        },
    );

    // Upper half-shell (+Z side): outer circle CCW, inner circle CW
    s.add_face(
        format!("{name}.upper"),
        FaceLineage::new("torus", "upper"),
        AnalyticSurface::Torus {
            center: Vec3::ZERO,
            axis: Vec3::Z,
            major_r,
            minor_r,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_out,
                    reversed: false,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_in,
                    reversed: true,
                }],
                is_outer: false,
            },
        ],
        s.color,
        None,
        DiffTag::Unchanged,
    );

    // Lower half-shell (-Z side): inner circle CCW, outer circle CW
    s.add_face(
        format!("{name}.lower"),
        FaceLineage::new("torus", "lower"),
        AnalyticSurface::Torus {
            center: Vec3::ZERO,
            axis: Vec3::Z,
            major_r,
            minor_r,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_in,
                    reversed: false,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_out,
                    reversed: true,
                }],
                is_outer: false,
            },
        ],
        s.color,
        None,
        DiffTag::Unchanged,
    );

    Ok(s)
}

// ============================================================================
// Rigid Transforms (Translate, Rotate XYZ, Mirror)
// ============================================================================

pub fn translate(solid: &BRepSolid, dx: f32, dy: f32, dz: f32) -> BRepSolid {
    let d = Vec3::new(dx, dy, dz);
    let mut out = solid.clone();
    for v in &mut out.vertices {
        v.pos = v.pos.add(d);
    }
    for e in &mut out.edges {
        if let EdgeCurve::Circle { center, .. } = &mut e.curve {
            *center = center.add(d);
        }
    }
    for f in &mut out.faces {
        match &mut f.surface {
            AnalyticSurface::Plane { origin, .. }
            | AnalyticSurface::Cylinder { origin, .. }
            | AnalyticSurface::Cone { origin, .. } => *origin = origin.add(d),
            AnalyticSurface::Sphere { center, .. } | AnalyticSurface::Torus { center, .. } => {
                *center = center.add(d);
            }
        }
    }
    out
}

pub fn rotate_xyz(solid: &BRepSolid, rx_deg: f32, ry_deg: f32, rz_deg: f32) -> BRepSolid {
    let rx = rx_deg.to_radians();
    let ry = ry_deg.to_radians();
    let rz = rz_deg.to_radians();
    let (sx, cx) = rx.sin_cos();
    let (sy, cy) = ry.sin_cos();
    let (sz, cz) = rz.sin_cos();

    let rot = |p: Vec3| -> Vec3 {
        // Rz * Ry * Rx * p
        let y1 = p.y * cx - p.z * sx;
        let z1 = p.y * sx + p.z * cx;
        let x2 = p.x * cy + z1 * sy;
        let z2 = -p.x * sy + z1 * cy;
        let x3 = x2 * cz - y1 * sz;
        let y3 = x2 * sz + y1 * cz;
        Vec3::new(x3, y3, z2)
    };

    let mut out = solid.clone();
    for v in &mut out.vertices {
        v.pos = rot(v.pos);
    }
    for e in &mut out.edges {
        if let EdgeCurve::Circle {
            center,
            axis,
            u_axis,
            ..
        } = &mut e.curve
        {
            *center = rot(*center);
            *axis = rot(*axis).normalize();
            *u_axis = rot(*u_axis).normalize();
        }
    }
    for f in &mut out.faces {
        match &mut f.surface {
            AnalyticSurface::Plane {
                origin,
                normal,
                u_axis,
            } => {
                *origin = rot(*origin);
                *normal = rot(*normal).normalize();
                *u_axis = rot(*u_axis).normalize();
            }
            AnalyticSurface::Cylinder { origin, axis, .. }
            | AnalyticSurface::Cone { origin, axis, .. } => {
                *origin = rot(*origin);
                *axis = rot(*axis).normalize();
            }
            AnalyticSurface::Sphere { center, .. } => {
                *center = rot(*center);
            }
            AnalyticSurface::Torus { center, axis, .. } => {
                *center = rot(*center);
                *axis = rot(*axis).normalize();
            }
        }
    }
    out
}

/// Mirror a solid across a coordinate plane (X=0, Y=0, or Z=0), preserving outward normals & manifold winding.
pub fn mirror(solid: &BRepSolid, axis: MirrorAxis) -> BRepSolid {
    let reflect = |p: Vec3| -> Vec3 {
        match axis {
            MirrorAxis::X => Vec3::new(-p.x, p.y, p.z),
            MirrorAxis::Y => Vec3::new(p.x, -p.y, p.z),
            MirrorAxis::Z => Vec3::new(p.x, p.y, -p.z),
        }
    };

    let mut out = solid.clone();
    for v in &mut out.vertices {
        v.pos = reflect(v.pos);
    }

    // Reflection reverses handedness: flip circle axis (so CCW sweep matches reflected arc)
    // and reverse every face loop so outward normals remain strictly outward!
    for e in &mut out.edges {
        if let EdgeCurve::Circle {
            center,
            axis: c_ax,
            u_axis,
            ..
        } = &mut e.curve
        {
            *center = reflect(*center);
            // Reflecting both u and v flips u × v, so negate reflected axis to keep sweep direction exact!
            *c_ax = reflect(*c_ax).scale(-1.0).normalize();
            *u_axis = reflect(*u_axis).normalize();
        }
    }

    for f in &mut out.faces {
        match &mut f.surface {
            AnalyticSurface::Plane {
                origin,
                normal,
                u_axis,
            } => {
                *origin = reflect(*origin);
                *normal = reflect(*normal).normalize();
                *u_axis = reflect(*u_axis).normalize();
            }
            AnalyticSurface::Cylinder {
                origin,
                axis: c_ax,
                ..
            }
            | AnalyticSurface::Cone {
                origin,
                axis: c_ax,
                ..
            } => {
                *origin = reflect(*origin);
                *c_ax = reflect(*c_ax).normalize();
            }
            AnalyticSurface::Sphere { center, .. } => {
                *center = reflect(*center);
            }
            AnalyticSurface::Torus {
                center,
                axis: t_ax,
                ..
            } => {
                *center = reflect(*center);
                *t_ax = reflect(*t_ax).scale(-1.0).normalize();
            }
        }
        // Reverse loop order & flip each coedge to preserve 1-fwd / 1-rev manifold pairing & outward winding
        for lp in &mut f.loops {
            lp.coedges.reverse();
            for ce in &mut lp.coedges {
                ce.reversed = !ce.reversed;
            }
        }
    }

    out
}

impl BRepSolid {
    pub fn translate(&self, dx: f32, dy: f32, dz: f32) -> Self {
        translate(self, dx, dy, dz)
    }

    pub fn rotate_xyz(&self, rx_deg: f32, ry_deg: f32, rz_deg: f32) -> Self {
        rotate_xyz(self, rx_deg, ry_deg, rz_deg)
    }

    pub fn mirror(&self, axis: MirrorAxis) -> Self {
        mirror(self, axis)
    }
}

// ============================================================================
// 2D-Axis B-Rep Feature Operations (Bores, Pockets, Shells, Bosses, Chamfers, Fillets)
// ============================================================================

/// Cut a precision circular through-hole or blind bore (with optional counterbore and 45° entry
/// chamfer) into a prismatic `BRepSolid`, preserving exact analytic `Cylinder`/`Cone` faces!
pub fn add_bore(solid: &BRepSolid, spec: BoreSpec) -> Result<BRepSolid, String> {
    if spec.diameter <= 1e-4 {
        return Err(format!("bore diameter must be positive, got {}", spec.diameter));
    }
    let ax = if spec.axis.len() > 1e-5 {
        spec.axis.normalize()
    } else {
        Vec3::Z
    };
    let bore_r = spec.diameter * 0.5;
    let (u_ax, v_ax) = axis_frame(ax);

    // Map spec.center_xy into world coordinates on the plane perpendicular to `ax`
    let center_perp = u_ax
        .scale(spec.center_xy[0])
        .add(v_ax.scale(spec.center_xy[1]));

    // Find entry planar face (normal aligned with +ax, containing center_perp) with max height along ax
    let entry_idx = find_planar_face_containing(solid, center_perp, ax, true)
        .ok_or_else(|| {
            format!(
                "add_bore '{}': no planar entry face aligned with axis ({:.2},{:.2},{:.2}) contains ({:.2},{:.2})",
                spec.name, ax.x, ax.y, ax.z, spec.center_xy[0], spec.center_xy[1]
            )
        })?;

    let z_entry = match solid.faces[entry_idx].surface {
        AnalyticSurface::Plane { origin, .. } => origin.dot(ax),
        _ => unreachable!(),
    };

    // Determine exit face (for through-hole) or blind depth
    let exit_opt = find_planar_face_containing(solid, center_perp, ax.scale(-1.0), false);
    let (is_through, exit_idx, z_exit) = match spec.depth {
        None => {
            let ex_i = exit_opt.ok_or_else(|| {
                format!(
                    "add_bore '{}': through-hole requested but no opposing exit planar face found",
                    spec.name
                )
            })?;
            let ze = match solid.faces[ex_i].surface {
                AnalyticSurface::Plane { origin, .. } => origin.dot(ax),
                _ => unreachable!(),
            };
            (true, Some(ex_i), ze)
        }
        Some(d) => {
            if d <= 1e-4 {
                return Err(format!("add_bore '{}': depth must be positive", spec.name));
            }
            if let Some(ex_i) = exit_opt {
                let ze = match solid.faces[ex_i].surface {
                    AnalyticSurface::Plane { origin, .. } => origin.dot(ax),
                    _ => unreachable!(),
                };
                if d >= (z_entry - ze) - 1e-3 {
                    (true, Some(ex_i), ze)
                } else {
                    (false, None, z_entry - d)
                }
            } else {
                (false, None, z_entry - d)
            }
        }
    };

    let total_depth = z_entry - z_exit;
    if total_depth <= 1e-4 {
        return Err(format!("add_bore '{}': degenerate bore depth", spec.name));
    }

    let mut out = solid.clone();
    let pname = out.name.clone();
    let color = out.color;

    let cbore = spec.counterbore.filter(|&(cd, ch)| cd > spec.diameter + 1e-3 && ch > 1e-4 && ch < total_depth - 1e-3);
    let top_outer_r = cbore.map(|(cd, _)| cd * 0.5).unwrap_or(bore_r);
    let cham = spec
        .chamfer
        .filter(|&c| c > 1e-4 && c < cbore.map(|(_, ch)| ch).unwrap_or(total_depth) * 0.85);

    // Helper to create a full-circle edge at axial coordinate `z` with radius `r` (CCW around `+ax`)
    let make_circle = |s: &mut BRepSolid, z: f32, r: f32| -> u32 {
        let c = center_perp.add(ax.scale(z));
        let v = s.add_vertex(c.add(u_ax.scale(r)));
        s.add_edge(
            v,
            v,
            EdgeCurve::Circle {
                center: c,
                axis: ax,
                u_axis: u_ax,
                radius: r,
                full_circle: true,
                sweep_rad: TAU,
            },
        )
    };

    // Start at entry rim (top face gets a CW hole loop => reversed = true around +ax!)
    let entry_r = top_outer_r + cham.unwrap_or(0.0);
    let mut cur_z = z_entry;
    let mut cur_edge = make_circle(&mut out, cur_z, entry_r);

    out.faces[entry_idx].loops.push(FaceLoop {
        coedges: vec![CoEdge {
            edge_id: cur_edge,
            reversed: true,
        }],
        is_outer: false,
    });

    // Optional 45° entry chamfer cone
    if let Some(c) = cham {
        let next_z = cur_z - c;
        let next_edge = make_circle(&mut out, next_z, top_outer_r);
        out.add_face(
            format!("{pname}.{}_chamfer", spec.name),
            FaceLineage::new("add_bore", format!("{}_chamfer", spec.name)),
            AnalyticSurface::Cone {
                origin: center_perp.add(ax.scale(next_z)),
                axis: ax,
                r_bottom: top_outer_r,
                r_top: entry_r,
                height: c,
                inward: true,
            },
            vec![
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: next_edge,
                        reversed: true,
                    }],
                    is_outer: true,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: cur_edge,
                        reversed: false,
                    }],
                    is_outer: true,
                },
            ],
            color,
            None,
            DiffTag::Unchanged,
        );
        cur_z = next_z;
        cur_edge = next_edge;
    }

    // Optional counterbore cylinder + planar annular seat
    if let Some((cb_d, cb_depth)) = cbore {
        let cb_r = cb_d * 0.5;
        let z_seat = z_entry - cb_depth;
        let seat_outer_edge = make_circle(&mut out, z_seat, cb_r);
        out.add_face(
            format!("{pname}.{}_cbore", spec.name),
            FaceLineage::new("add_bore", format!("{}_cbore", spec.name)),
            AnalyticSurface::Cylinder {
                origin: center_perp.add(ax.scale(z_seat)),
                axis: ax,
                radius: cb_r,
                inward: true,
            },
            vec![
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: seat_outer_edge,
                        reversed: true,
                    }],
                    is_outer: true,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: cur_edge,
                        reversed: false,
                    }],
                    is_outer: true,
                },
            ],
            color,
            None,
            DiffTag::Unchanged,
        );

        let seat_inner_edge = make_circle(&mut out, z_seat, bore_r);
        out.add_face(
            format!("{pname}.{}_seat", spec.name),
            FaceLineage::new("add_bore", format!("{}_seat", spec.name)),
            AnalyticSurface::Plane {
                origin: center_perp.add(ax.scale(z_seat)),
                normal: ax,
                u_axis: u_ax,
            },
            vec![
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: seat_outer_edge,
                        reversed: false,
                    }],
                    is_outer: true,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: seat_inner_edge,
                        reversed: true,
                    }],
                    is_outer: false,
                },
            ],
            color,
            None,
            DiffTag::Unchanged,
        );
        cur_z = z_seat;
        cur_edge = seat_inner_edge;
    }

    // Main cylindrical bore wall down to z_exit
    let bot_edge = make_circle(&mut out, z_exit, bore_r);
    let _ = cur_z;
    out.add_face(
        format!("{pname}.{}", spec.name),
        FaceLineage::new("add_bore", &spec.name),
        AnalyticSurface::Cylinder {
            origin: center_perp.add(ax.scale(z_exit)),
            axis: ax,
            radius: bore_r,
            inward: true,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: bot_edge,
                    reversed: true,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: cur_edge,
                    reversed: false,
                }],
                is_outer: true,
            },
        ],
        color,
        None,
        DiffTag::Unchanged,
    );

    if is_through {
        // Punch matching exit hole into the opposing bottom face (CCW around +ax == CW viewed from -ax!)
        let ex_i = exit_idx.unwrap();
        out.faces[ex_i].loops.push(FaceLoop {
            coedges: vec![CoEdge {
                edge_id: bot_edge,
                reversed: false,
            }],
            is_outer: false,
        });
    } else {
        // Cap blind bore floor facing +ax (outer loop CCW around +ax => reversed = false)
        out.add_face(
            format!("{pname}.{}_floor", spec.name),
            FaceLineage::new("add_bore", format!("{}_floor", spec.name)),
            AnalyticSurface::Plane {
                origin: center_perp.add(ax.scale(z_exit)),
                normal: ax,
                u_axis: u_ax,
            },
            vec![FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: bot_edge,
                    reversed: false,
                }],
                is_outer: true,
            }],
            color,
            None,
            DiffTag::Unchanged,
        );
    }

    Ok(out)
}

/// Cut a recessed pocket (or through-slot when `depth` reaches the bottom face) from the top planar
/// face containing `profile_2d`.
pub fn cut_pocket(
    solid: &BRepSolid,
    name: &str,
    profile_2d: &Profile2D,
    depth: f32,
) -> Result<BRepSolid, String> {
    if depth <= 1e-4 {
        return Err(format!("cut_pocket '{name}': depth must be positive"));
    }
    let cent = contour_centroid(&profile_2d.outer);
    let entry_idx = find_planar_face_containing(solid, Vec3::new(cent.x, cent.y, 0.0), Vec3::Z, true)
        .ok_or_else(|| format!("cut_pocket '{name}': no top planar face contains pocket center"))?;
    cut_pocket_on_face_idx(solid, entry_idx, name, profile_2d, depth)
}

/// Cut a pocket or through-opening into a specific planar face (selected by face path/role),
/// using `profile_2d` in the face's local `(u, v)` frame (centered at the face's plane origin!).
pub fn cut_pocket_on_face(
    solid: &BRepSolid,
    face_selector: &str,
    name: &str,
    profile_2d: &Profile2D,
    depth: f32,
) -> Result<BRepSolid, String> {
    if depth <= 1e-4 {
        return Err(format!("cut_pocket_on_face '{name}': depth must be positive"));
    }
    let fid = solid
        .resolve_face(face_selector)
        .map_err(|e| e.to_string())?;
    let entry_idx = solid
        .faces
        .iter()
        .position(|f| f.id == fid)
        .ok_or_else(|| format!("face id {fid} not found"))?;
    cut_pocket_on_face_idx(solid, entry_idx, name, profile_2d, depth)
}

fn cut_pocket_on_face_idx(
    solid: &BRepSolid,
    entry_idx: usize,
    name: &str,
    profile_2d: &Profile2D,
    depth: f32,
) -> Result<BRepSolid, String> {
    let (origin, n, u_ax) = match solid.faces[entry_idx].surface {
        AnalyticSurface::Plane {
            origin,
            normal,
            u_axis,
        } => {
            let nn = normal.normalize();
            let uu = u_axis.sub(nn.scale(u_axis.dot(nn))).normalize();
            (origin, nn, uu)
        }
        _ => {
            return Err(format!(
                "cut_pocket '{name}': target face '{}' is not planar",
                solid.faces[entry_idx].path
            ));
        }
    };
    let v_ax = n.cross(u_ax).normalize();
    let cent_2d = contour_centroid(&profile_2d.outer);
    let cent_3d = origin.add(u_ax.scale(cent_2d.x)).add(v_ax.scale(cent_2d.y));
    let entry_coord = origin.dot(n);

    // Check if there is an opposing planar face at `entry_coord - depth` (through-cutout!)
    let mut through_exit: Option<(usize, f32)> = None;
    for (idx, f) in solid.faces.iter().enumerate() {
        if idx == entry_idx {
            continue;
        }
        if let AnalyticSurface::Plane {
            origin: fo,
            normal: fnrm,
            ..
        } = f.surface
            && fnrm.normalize().dot(n) < -0.99
        {
            let fc = fo.dot(n);
            let dist = entry_coord - fc;
            if dist > 1e-3
                && dist <= depth + 1e-2
                && point_inside_planar_face(solid, f, cent_3d)
            {
                let replace = through_exit.is_none_or(|(_, best_d)| dist < best_d);
                if replace {
                    through_exit = Some((idx, dist));
                }
            }
        }
    }

    let actual_depth = through_exit.map(|(_, d)| d).unwrap_or(depth);
    let floor_origin = origin.sub(n.scale(actual_depth));
    let frame = Frame3D {
        origin: floor_origin,
        u: u_ax,
        v: v_ax,
        n,
    };

    let mut out = solid.clone();
    let pname = out.name.clone();
    let color = out.color;
    let contour_ccw = profile_2d.outer.clone().ensure_ccw();

    let (bot_loop, top_hole_loop) = build_contour_prism(
        &mut out,
        &contour_ccw,
        frame,
        actual_depth,
        true,
        &pname,
        name,
        false,
    );

    // Punch CW hole loop into entry face
    out.faces[entry_idx].loops.push(top_hole_loop);

    if let Some((exit_idx, _)) = through_exit {
        // Punch matching CCW (in entry frame == CW in exit frame!) hole into opposing face
        let mut exit_hole = bot_loop;
        exit_hole.is_outer = false;
        out.faces[exit_idx].loops.push(exit_hole);
    } else {
        // Cap pocket floor facing +n
        let mut floor_outer = bot_loop;
        floor_outer.is_outer = true;
        out.add_face(
            format!("{pname}.{name}_floor"),
            FaceLineage::new("cut_pocket", format!("{name}_floor")),
            AnalyticSurface::Plane {
                origin: floor_origin,
                normal: n,
                u_axis: u_ax,
            },
            vec![floor_outer],
            color,
            None,
            DiffTag::Unchanged,
        );
    }

    Ok(out)
}

/// Hollow a prismatic solid from its open top face with uniform wall thickness `wall` and floor
/// thickness `floor`, naming faces `<part>.rim`, `<part>.inner*`, and `<part>.floor`.
pub fn shell_open_top(solid: &BRepSolid, wall: f32, floor: f32) -> Result<BRepSolid, String> {
    if wall <= 1e-3 || floor <= 1e-3 {
        return Err(format!(
            "shell_open_top requires positive wall ({wall}) and floor ({floor})"
        ));
    }
    let bounds = solid.bounds();
    let height = bounds.max.z - bounds.min.z;
    if floor >= height - 1e-2 {
        return Err(format!(
            "shell_open_top floor ({floor}) must be smaller than solid height ({height})"
        ));
    }

    // Locate top planar face (+Z) and extract its outer 2D contour
    let top_idx = solid
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| matches!(f.surface, AnalyticSurface::Plane { normal, .. } if normal.z > 0.99))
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
        .ok_or_else(|| "shell_open_top: solid has no horizontal top planar face".to_string())?;

    let outer_2d = extract_top_face_contour_2d(solid, top_idx)?;
    let inner_2d = outer_2d.offset(-wall).ensure_ccw();
    if inner_2d.signed_area().abs() < 1e-2 {
        return Err("shell_open_top: wall thickness collapses interior cavity".into());
    }

    let pocket_depth = height - floor;
    let pocket_prof = Profile2D {
        outer: inner_2d,
        holes: Vec::new(),
    };

    let mut out = cut_pocket_on_face_idx(solid, top_idx, "inner", &pocket_prof, pocket_depth)?;
    let pname = out.name.clone();

    // Rename top face to `<name>.rim` and pocket floor to `<name>.floor`
    out.faces[top_idx].path = format!("{pname}.rim");
    out.faces[top_idx].lineage = FaceLineage::new("shell_open_top", "rim");
    out.faces[top_idx].min_wall_mm = Some(wall);

    if let Some(floor_face) = out
        .faces
        .iter_mut()
        .find(|f| f.path == format!("{pname}.inner_floor"))
    {
        floor_face.path = format!("{pname}.floor");
        floor_face.lineage = FaceLineage::new("shell_open_top", "floor");
        floor_face.min_wall_mm = Some(floor);
    }

    for f in &mut out.faces {
        if f.lineage.role.starts_with("inner") && f.min_wall_mm.is_none() {
            f.min_wall_mm = Some(wall);
        }
    }

    Ok(out)
}

/// Add a cylindrical mounting boss or PCB standoff onto the horizontal planar face containing
/// `center_xy` (e.g., an enclosure cavity floor or plate top), seamlessly fused as ONE watertight shell!
pub fn add_boss(
    solid: &BRepSolid,
    name: &str,
    center_xy: [f32; 2],
    outer_d: f32,
    bore_d: f32,
    height: f32,
) -> Result<BRepSolid, String> {
    if outer_d <= 1e-3 || height <= 1e-3 {
        return Err(format!(
            "add_boss '{name}': outer_d ({outer_d}) and height ({height}) must be positive"
        ));
    }
    if bore_d >= outer_d - 0.1 {
        return Err(format!(
            "add_boss '{name}': bore_d ({bore_d}) must be smaller than outer_d ({outer_d})"
        ));
    }

    let base_idx = find_planar_face_containing(
        solid,
        Vec3::new(center_xy[0], center_xy[1], 0.0),
        Vec3::Z,
        true,
    )
    .ok_or_else(|| {
        format!(
            "add_boss '{name}': no upward planar face contains ({:.2}, {:.2})",
            center_xy[0], center_xy[1]
        )
    })?;

    let z_base = match solid.faces[base_idx].surface {
        AnalyticSurface::Plane { origin, .. } => origin.z,
        _ => unreachable!(),
    };
    let z_top = z_base + height;
    let r_out = outer_d * 0.5;
    let cx = center_xy[0];
    let cy = center_xy[1];

    let mut out = solid.clone();
    let pname = out.name.clone();
    let color = out.color;
    let wall_t = if bore_d > 1e-3 {
        Some((outer_d - bore_d) * 0.5)
    } else {
        Some(outer_d)
    };

    let make_z_circle = |s: &mut BRepSolid, z: f32, r: f32| -> u32 {
        let v = s.add_vertex(Vec3::new(cx + r, cy, z));
        s.add_edge(
            v,
            v,
            EdgeCurve::Circle {
                center: Vec3::new(cx, cy, z),
                axis: Vec3::Z,
                u_axis: Vec3::X,
                radius: r,
                full_circle: true,
                sweep_rad: TAU,
            },
        )
    };

    let e_out_bot = make_z_circle(&mut out, z_base, r_out);
    let e_out_top = make_z_circle(&mut out, z_top, r_out);

    // Punch circular hole into base planar face (+Z => CW hole => reversed = true)
    out.faces[base_idx].loops.push(FaceLoop {
        coedges: vec![CoEdge {
            edge_id: e_out_bot,
            reversed: true,
        }],
        is_outer: false,
    });

    // Outer boss cylinder (e_out_bot fwd, e_out_top rev)
    out.add_face(
        format!("{pname}.{name}_outer"),
        FaceLineage::new("add_boss", format!("{name}_outer")),
        AnalyticSurface::Cylinder {
            origin: Vec3::new(cx, cy, z_base),
            axis: Vec3::Z,
            radius: r_out,
            inward: false,
        },
        vec![
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_out_bot,
                    reversed: false,
                }],
                is_outer: true,
            },
            FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_out_top,
                    reversed: true,
                }],
                is_outer: true,
            },
        ],
        color,
        wall_t,
        DiffTag::Unchanged,
    );

    if bore_d > 1e-3 {
        let r_in = bore_d * 0.5;
        let bore_floor_z = z_base + 0.4_f32.min(height * 0.15);
        let e_in_top = make_z_circle(&mut out, z_top, r_in);
        let e_in_bot = make_z_circle(&mut out, bore_floor_z, r_in);

        // Top annular face (+Z): outer CCW (rev=false), inner bore CW (rev=true)
        out.add_face(
            format!("{pname}.{name}_top"),
            FaceLineage::new("add_boss", format!("{name}_top")),
            AnalyticSurface::Plane {
                origin: Vec3::new(cx, cy, z_top),
                normal: Vec3::Z,
                u_axis: Vec3::X,
            },
            vec![
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e_out_top,
                        reversed: false,
                    }],
                    is_outer: true,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e_in_top,
                        reversed: true,
                    }],
                    is_outer: false,
                },
            ],
            color,
            wall_t,
            DiffTag::Unchanged,
        );

        // Inner cylindrical bore named `<part>.<name>` (inward)
        out.add_face(
            format!("{pname}.{name}"),
            FaceLineage::new("add_boss", name),
            AnalyticSurface::Cylinder {
                origin: Vec3::new(cx, cy, bore_floor_z),
                axis: Vec3::Z,
                radius: r_in,
                inward: true,
            },
            vec![
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e_in_bot,
                        reversed: true,
                    }],
                    is_outer: true,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e_in_top,
                        reversed: false,
                    }],
                    is_outer: true,
                },
            ],
            color,
            wall_t,
            DiffTag::Unchanged,
        );

        // Blind bore floor (+Z)
        out.add_face(
            format!("{pname}.{name}_floor"),
            FaceLineage::new("add_boss", format!("{name}_floor")),
            AnalyticSurface::Plane {
                origin: Vec3::new(cx, cy, bore_floor_z),
                normal: Vec3::Z,
                u_axis: Vec3::X,
            },
            vec![FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_in_bot,
                    reversed: false,
                }],
                is_outer: true,
            }],
            color,
            Some(bore_floor_z),
            DiffTag::Unchanged,
        );
    } else {
        // Solid boss top disk (+Z)
        out.add_face(
            format!("{pname}.{name}"),
            FaceLineage::new("add_boss", name),
            AnalyticSurface::Plane {
                origin: Vec3::new(cx, cy, z_top),
                normal: Vec3::Z,
                u_axis: Vec3::X,
            },
            vec![FaceLoop {
                coedges: vec![CoEdge {
                    edge_id: e_out_top,
                    reversed: false,
                }],
                is_outer: true,
            }],
            color,
            wall_t,
            DiffTag::Unchanged,
        );
    }

    Ok(out)
}

/// Apply a constant 45° chamfer along both the top and bottom outer perimeters of a prismatic or
/// cylindrical solid, generating exact analytic `Plane` or `Cone` bevel faces!
pub fn chamfer_top_bottom(solid: &BRepSolid, dist: f32) -> Result<BRepSolid, String> {
    if dist <= 1e-4 {
        return Ok(solid.clone());
    }
    let bounds = solid.bounds();
    let z0 = bounds.min.z;
    let z1 = bounds.max.z;
    let h = z1 - z0;
    if 2.0 * dist >= h - 1e-2 {
        return Err(format!(
            "chamfer distance ({dist}) too large for solid height ({h})"
        ));
    }

    let top_idx = solid
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| matches!(f.surface, AnalyticSurface::Plane { normal, .. } if normal.z > 0.99))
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
        .ok_or_else(|| "chamfer_top_bottom: solid has no top planar face".to_string())?;

    let outer = extract_top_face_contour_2d(solid, top_idx)?;
    let holes = extract_face_hole_contours_2d(solid, top_idx);

    let mut out = BRepSolid::new(&solid.name).with_meta(
        &solid.label,
        &solid.material,
        solid.kind.clone(),
        solid.color,
        solid.explode_dir,
        solid.density_g_cm3,
    );
    let pname = out.name.clone();
    let color = out.color;

    if let ContourKind::Circle { center, radius } = outer.kind {
        let r_in = radius - dist;
        if r_in <= 1e-3 {
            return Err("chamfer distance exceeds cylinder radius".into());
        }
        let prof = [
            (0.0, z0),
            (r_in, z0),
            (radius, z0 + dist),
            (radius, z1 - dist),
            (r_in, z1),
            (0.0, z1),
        ];
        let mut rev = revolve(&prof, 360.0, &pname)?;
        if center.x.abs() > 1e-5 || center.y.abs() > 1e-5 {
            rev = translate(&rev, center.x, center.y, 0.0);
        }
        rev = rev.with_meta(
            &solid.label,
            &solid.material,
            solid.kind.clone(),
            solid.color,
            solid.explode_dir,
            solid.density_g_cm3,
        );
        // Re-apply through-holes if any
        for (hi, h_c) in holes.iter().enumerate() {
            if let ContourKind::Circle {
                center: hc,
                radius: hr,
            } = h_c.kind
            {
                let hname = h_c.name.clone().unwrap_or_else(|| format!("hole[{hi}]"));
                rev = add_bore(&rev, BoreSpec::through(hname, [hc.x, hc.y], hr * 2.0))?;
            }
        }
        return Ok(rev);
    }

    // General polygon chamfered prism: 3 Z-bands [z0, z0+dist], [z0+dist, z1-dist], [z1-dist, z1]
    let outer_ccw = outer.ensure_ccw();
    let inset_ccw = outer_ccw.offset(-dist).ensure_ccw();
    let n = outer_ccw.points.len();
    if inset_ccw.points.len() != n {
        return Err("chamfer_top_bottom: offset polygon topology changed".into());
    }

    let z_levels = [z0, z0 + dist, z1 - dist, z1];
    let rings_2d = [&inset_ccw.points, &outer_ccw.points, &outer_ccw.points, &inset_ccw.points];

    let mut ring_v: Vec<Vec<u32>> = Vec::with_capacity(4);
    let mut ring_e: Vec<Vec<u32>> = Vec::with_capacity(4);
    for lvl in 0..4 {
        let mut vs = Vec::with_capacity(n);
        for &p in rings_2d[lvl] {
            vs.push(out.add_vertex(Vec3::new(p.x, p.y, z_levels[lvl])));
        }
        let mut es = Vec::with_capacity(n);
        for i in 0..n {
            es.push(out.add_edge(vs[i], vs[(i + 1) % n], EdgeCurve::Line));
        }
        ring_v.push(vs);
        ring_e.push(es);
    }

    // Create vertical/sloped connector edges between levels (0->1, 1->2, 2->3)
    let mut conn_e: Vec<Vec<u32>> = Vec::with_capacity(3);
    for band in 0..3 {
        let mut ce = Vec::with_capacity(n);
        for i in 0..n {
            ce.push(out.add_edge(ring_v[band][i], ring_v[band + 1][i], EdgeCurve::Line));
        }
        conn_e.push(ce);
    }

    // Emit the 3 lateral bands (bottom chamfer, outer walls, top chamfer)
    let band_roles = ["chamfer_bottom", "outer", "chamfer_top"];
    for band in 0..3 {
        for i in 0..n {
            let j = (i + 1) % n;
            let p0 = out.vertices[ring_v[band][i] as usize].pos;
            let p1 = out.vertices[ring_v[band][j] as usize].pos;
            let p2 = out.vertices[ring_v[band + 1][i] as usize].pos;
            let u_dir = p1.sub(p0).normalize();
            let normal = u_dir.cross(p2.sub(p0)).normalize();
            let role = format!("{}[{i}]", band_roles[band]);
            out.add_face(
                format!("{pname}.{role}"),
                FaceLineage::new("chamfer_top_bottom", &role),
                AnalyticSurface::Plane {
                    origin: p0,
                    normal,
                    u_axis: u_dir,
                },
                vec![FaceLoop {
                    coedges: vec![
                        CoEdge {
                            edge_id: ring_e[band][i],
                            reversed: false,
                        },
                        CoEdge {
                            edge_id: conn_e[band][j],
                            reversed: false,
                        },
                        CoEdge {
                            edge_id: ring_e[band + 1][i],
                            reversed: true,
                        },
                        CoEdge {
                            edge_id: conn_e[band][i],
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
    }

    // Bottom cap (-Z) and top cap (+Z)
    let bot_outer = FaceLoop {
        coedges: ring_e[0]
            .iter()
            .rev()
            .map(|&eid| CoEdge {
                edge_id: eid,
                reversed: true,
            })
            .collect(),
        is_outer: true,
    };
    let top_outer = FaceLoop {
        coedges: ring_e[3]
            .iter()
            .map(|&eid| CoEdge {
                edge_id: eid,
                reversed: false,
            })
            .collect(),
        is_outer: true,
    };

    out.add_face(
        format!("{pname}.bottom"),
        FaceLineage::new("chamfer_top_bottom", "bottom"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z0),
            normal: Vec3::new(0.0, 0.0, -1.0),
            u_axis: Vec3::X,
        },
        vec![bot_outer],
        color,
        None,
        DiffTag::Unchanged,
    );
    out.add_face(
        format!("{pname}.top"),
        FaceLineage::new("chamfer_top_bottom", "top"),
        AnalyticSurface::Plane {
            origin: Vec3::new(0.0, 0.0, z1),
            normal: Vec3::Z,
            u_axis: Vec3::X,
        },
        vec![top_outer],
        color,
        None,
        DiffTag::Unchanged,
    );

    out.metadata = solid.metadata.clone();
    out.pmi = solid.pmi.clone();

    // Collect any existing recessed blind pocket / blind bore floor faces strictly inside (z0, z1)
    let mut blind_floors: Vec<(String, f32, Contour2D)> = Vec::new();
    for (fi, f) in solid.faces.iter().enumerate() {
        if fi == top_idx {
            continue;
        }
        if let AnalyticSurface::Plane { origin, normal, .. } = f.surface
            && normal.z > 0.99
            && origin.z > z0 + 1e-2
            && origin.z < z1 - 1e-2
            && let Ok(c) = extract_top_face_contour_2d(solid, fi)
        {
            let depth = (z1 - origin.z).max(0.05);
            let raw_name = f
                .path
                .strip_prefix(&format!("{pname}."))
                .unwrap_or(&f.path);
            let feat_name = raw_name
                .strip_suffix("_floor")
                .or_else(|| raw_name.strip_suffix(".floor"))
                .unwrap_or(raw_name)
                .to_string();
            blind_floors.push((feat_name, depth, c));
        }
    }

    // Re-apply circular holes (preserving blind vs through depth cleanly)
    for (hi, h_c) in holes.iter().enumerate() {
        if let ContourKind::Circle {
            center: hc,
            radius: hr,
        } = h_c.kind
        {
            let hname = h_c.name.clone().unwrap_or_else(|| format!("hole[{hi}]"));
            let blind_depth = blind_floors.iter().find_map(|(_, d, fc)| {
                if let ContourKind::Circle { center, radius } = fc.kind
                    && center.dist(hc) < 0.25
                    && (radius - hr).abs() < 0.25
                {
                    Some(*d)
                } else {
                    None
                }
            });
            let spec = if let Some(d) = blind_depth {
                BoreSpec::blind(hname, [hc.x, hc.y], hr * 2.0, d)
            } else {
                BoreSpec::through(hname, [hc.x, hc.y], hr * 2.0)
            };
            out = add_bore(&out, spec)?;
        }
    }

    // Re-apply non-circular blind pockets (e.g. `extrude(...) |> pocket(...) |> chamfer(...)`)
    for (feat_name, depth, contour) in &blind_floors {
        if matches!(contour.kind, ContourKind::Circle { .. }) {
            continue;
        }
        let prof = Profile2D {
            outer: contour.clone().ensure_ccw(),
            holes: Vec::new(),
        };
        if let Ok(pocketed) = cut_pocket(&out, feat_name, &prof, *depth) {
            out = pocketed;
        }
    }

    Ok(out)
}

/// Round the vertical outer corners of a prismatic solid to radius `r`, creating exact analytic
/// `Cylinder` corner fillet faces while preserving existing through-holes.
pub fn fillet_vertical_corners(solid: &BRepSolid, r: f32) -> Result<BRepSolid, String> {
    if r <= 1e-4 {
        return Ok(solid.clone());
    }
    let bounds = solid.bounds();
    let z0 = bounds.min.z;
    let h = bounds.max.z - z0;
    if h <= 1e-4 {
        return Err("fillet_vertical_corners: degenerate solid height".into());
    }

    let top_idx = solid
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| matches!(f.surface, AnalyticSurface::Plane { normal, .. } if normal.z > 0.99))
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
        .ok_or_else(|| "fillet_vertical_corners: solid has no top planar face".to_string())?;

    let outer = extract_top_face_contour_2d(solid, top_idx)?;
    let holes = extract_face_hole_contours_2d(solid, top_idx);
    let rounded_prof = Profile2D {
        outer,
        holes,
    }
    .round_corners(r);

    let mut out = extrude(&rounded_prof, h, &solid.name)?;
    if z0.abs() > 1e-5 {
        out = translate(&out, 0.0, 0.0, z0);
    }
    out = out.with_meta(
        &solid.label,
        &solid.material,
        solid.kind.clone(),
        solid.color,
        solid.explode_dir,
        solid.density_g_cm3,
    );
    Ok(out)
}

// ============================================================================
// Patterns, Face Splitting (#REF! Lineage) & Assembly Combination
// ============================================================================

/// Create `count` linearly stepped copies of `solid`: instance `k` translated by `step * k`.
pub fn pattern_linear(solid: &BRepSolid, count: usize, step: Vec3) -> Vec<BRepSolid> {
    (0..count)
        .map(|k| {
            let mut copy = translate(
                solid,
                step.x * k as f32,
                step.y * k as f32,
                step.z * k as f32,
            );
            copy.name = format!("{}_{}", solid.name, k);
            for f in &mut copy.faces {
                if let Some(rest) = f.path.strip_prefix(&solid.name) {
                    f.path = format!("{}{rest}", copy.name);
                }
            }
            copy
        })
        .collect()
}

/// Create `count` radially patterned copies around `axis` at offset `radius` (spaced evenly over 360°).
pub fn pattern_radial(solid: &BRepSolid, count: usize, radius: f32, axis: Vec3) -> Vec<BRepSolid> {
    if count == 0 {
        return Vec::new();
    }
    let ax = axis.normalize();
    let (u, v) = ortho_basis(ax);
    (0..count)
        .map(|k| {
            let deg = 360.0 * (k as f32 / count as f32);
            let rad = deg.to_radians();
            // Rotate around primary coordinate axis if aligned, otherwise translate radially
            let rotated = if ax.z.abs() > 0.99 {
                rotate_xyz(solid, 0.0, 0.0, deg)
            } else if ax.y.abs() > 0.99 {
                rotate_xyz(solid, 0.0, deg, 0.0)
            } else if ax.x.abs() > 0.99 {
                rotate_xyz(solid, deg, 0.0, 0.0)
            } else {
                solid.clone()
            };
            let offset = u.scale(radius * rad.cos()).add(v.scale(radius * rad.sin()));
            let mut copy = translate(&rotated, offset.x, offset.y, offset.z);
            copy.name = format!("{}_{}", solid.name, k);
            for f in &mut copy.faces {
                if let Some(rest) = f.path.strip_prefix(&solid.name) {
                    f.path = format!("{}{rest}", copy.name);
                }
            }
            copy
        })
        .collect()
}

/// Explicitly split a planar face by a 3D plane `(plane_origin, plane_normal)` into two watertight
/// sub-faces `<path>#0` and `<path>#1` with preserved `FaceLineage` history.
/// Querying the original face path afterwards yields `Err(RefError::Ambiguous)`!
pub fn split_face_by_plane(
    solid: &BRepSolid,
    face_selector: &str,
    plane_origin: Vec3,
    plane_normal: Vec3,
) -> Result<BRepSolid, String> {
    let target_id = solid
        .resolve_face(face_selector)
        .map_err(|e| e.to_string())?;
    let target_idx = solid
        .faces
        .iter()
        .position(|f| f.id == target_id)
        .ok_or_else(|| format!("face id {target_id} not found"))?;

    let (f_origin, f_normal, f_u) = match solid.faces[target_idx].surface {
        AnalyticSurface::Plane {
            origin,
            normal,
            u_axis,
        } => (origin, normal.normalize(), u_axis.normalize()),
        _ => {
            return Err(format!(
                "split_face_by_plane: face '{}' must be planar",
                solid.faces[target_idx].path
            ));
        }
    };

    let pn = plane_normal.normalize();
    let signed_dist = |p: Vec3| -> f32 { p.sub(plane_origin).dot(pn) };

    let mut out = solid.clone();
    let orig_face = out.faces[target_idx].clone();
    let outer_loop = orig_face
        .loops
        .iter()
        .find(|l| l.is_outer)
        .or_else(|| orig_face.loops.first())
        .ok_or_else(|| "split_face_by_plane: target face has no outer loop".to_string())?
        .clone();

    // 1. Split any straight outer boundary edge that strictly crosses the cutting plane
    let mut subdivided_coedges: Vec<CoEdge> = Vec::new();
    let mut split_edge_map: HashMap<u32, (u32, u32)> = HashMap::new();

    for ce in &outer_loop.coedges {
        let edge = out.edges[ce.edge_id as usize].clone();
        if !matches!(edge.curve, EdgeCurve::Line) {
            subdivided_coedges.push(*ce);
            continue;
        }
        let p0 = out.vertices[edge.start as usize].pos;
        let p1 = out.vertices[edge.end as usize].pos;
        let d0 = signed_dist(p0);
        let d1 = signed_dist(p1);
        if (d0 > 1e-4 && d1 < -1e-4) || (d0 < -1e-4 && d1 > 1e-4) {
            let t = d0 / (d0 - d1);
            let pm = p0.add(p1.sub(p0).scale(t));
            let vm = out.add_vertex(pm);
            let e_first = out.add_edge(edge.start, vm, EdgeCurve::Line);
            let e_second = out.add_edge(vm, edge.end, EdgeCurve::Line);
            split_edge_map.insert(ce.edge_id, (e_first, e_second));
            if ce.reversed {
                subdivided_coedges.push(CoEdge {
                    edge_id: e_second,
                    reversed: true,
                });
                subdivided_coedges.push(CoEdge {
                    edge_id: e_first,
                    reversed: true,
                });
            } else {
                subdivided_coedges.push(CoEdge {
                    edge_id: e_first,
                    reversed: false,
                });
                subdivided_coedges.push(CoEdge {
                    edge_id: e_second,
                    reversed: false,
                });
            }
        } else {
            subdivided_coedges.push(*ce);
        }
    }

    // Update every other face in the solid that shared a split boundary edge so topology stays manifold!
    if !split_edge_map.is_empty() {
        for (fi, face) in out.faces.iter_mut().enumerate() {
            if fi == target_idx {
                continue;
            }
            for lp in &mut face.loops {
                let mut new_ces = Vec::with_capacity(lp.coedges.len() + 2);
                for &ce in &lp.coedges {
                    if let Some(&(e_first, e_second)) = split_edge_map.get(&ce.edge_id) {
                        if ce.reversed {
                            new_ces.push(CoEdge {
                                edge_id: e_second,
                                reversed: true,
                            });
                            new_ces.push(CoEdge {
                                edge_id: e_first,
                                reversed: true,
                            });
                        } else {
                            new_ces.push(CoEdge {
                                edge_id: e_first,
                                reversed: false,
                            });
                            new_ces.push(CoEdge {
                                edge_id: e_second,
                                reversed: false,
                            });
                        }
                    } else {
                        new_ces.push(ce);
                    }
                }
                lp.coedges = new_ces;
            }
        }
    }

    // 2. Locate the two vertices on `subdivided_coedges` lying on the cutting plane (|d| <= 1e-3)
    let m = subdivided_coedges.len();
    let ce_start_vid = |ce: CoEdge, edges: &[BRepEdge]| -> u32 {
        let e = &edges[ce.edge_id as usize];
        if ce.reversed { e.end } else { e.start }
    };

    let mut cut_positions: Vec<usize> = Vec::new();
    for (idx, &ce) in subdivided_coedges.iter().enumerate() {
        let vid = ce_start_vid(ce, &out.edges);
        if signed_dist(out.vertices[vid as usize].pos).abs() <= 1e-3 {
            cut_positions.push(idx);
        }
    }

    if cut_positions.len() < 2 {
        return Err(format!(
            "split_face_by_plane: plane does not bisect face '{}' into two halves",
            orig_face.path
        ));
    }

    let idx_a = cut_positions[0];
    let idx_b = cut_positions[1];
    let va = ce_start_vid(subdivided_coedges[idx_a], &out.edges);
    let vb = ce_start_vid(subdivided_coedges[idx_b], &out.edges);
    let e_split = out.add_edge(va, vb, EdgeCurve::Line);

    // Loop 0: walk idx_a -> idx_b along boundary, then close vb -> va via e_split (reversed = true)
    let mut loop0_ces = Vec::new();
    for ce in &subdivided_coedges[idx_a..idx_b] {
        loop0_ces.push(*ce);
    }
    loop0_ces.push(CoEdge {
        edge_id: e_split,
        reversed: true,
    });

    // Loop 1: walk idx_b -> m -> idx_a along boundary, then close va -> vb via e_split (reversed = false)
    let mut loop1_ces = Vec::new();
    for ce in &subdivided_coedges[idx_b..m] {
        loop1_ces.push(*ce);
    }
    for ce in &subdivided_coedges[0..idx_a] {
        loop1_ces.push(*ce);
    }
    loop1_ces.push(CoEdge {
        edge_id: e_split,
        reversed: false,
    });

    // Partition any inner hole loops from the original face by centroid side
    let mut loops0 = vec![FaceLoop {
        coedges: loop0_ces,
        is_outer: true,
    }];
    let mut loops1 = vec![FaceLoop {
        coedges: loop1_ces,
        is_outer: true,
    }];

    // Determine which loop is on the +pn side
    let loop0_side: f32 = loops0[0]
        .coedges
        .iter()
        .map(|&ce| signed_dist(out.vertices[ce_start_vid(ce, &out.edges) as usize].pos))
        .sum();
    for hole_lp in orig_face.loops.iter().filter(|l| !l.is_outer) {
        let hc_sum: f32 = hole_lp
            .coedges
            .iter()
            .map(|&ce| signed_dist(out.vertices[ce_start_vid(ce, &out.edges) as usize].pos))
            .sum();
        if (hc_sum >= 0.0) == (loop0_side >= 0.0) {
            loops0.push(hole_lp.clone());
        } else {
            loops1.push(hole_lp.clone());
        }
    }

    // Build two descendant faces with `#0` and `#1` and preserved lineage history!
    let mut hist0 = orig_face.lineage.history.clone();
    hist0.push(orig_face.path.clone());
    let hist1 = hist0.clone();

    let face0 = BRepFace {
        id: orig_face.id,
        path: format!("{}#0", orig_face.path),
        lineage: FaceLineage {
            creator_node: "split_face_by_plane".into(),
            role: orig_face.lineage.role.clone(),
            split_index: 0,
            history: hist0,
        },
        surface: AnalyticSurface::Plane {
            origin: f_origin,
            normal: f_normal,
            u_axis: f_u,
        },
        loops: loops0,
        color: orig_face.color,
        min_wall_mm: orig_face.min_wall_mm,
        diff: orig_face.diff,
    };

    let face1 = BRepFace {
        id: out.faces.len() as u32,
        path: format!("{}#1", orig_face.path),
        lineage: FaceLineage {
            creator_node: "split_face_by_plane".into(),
            role: orig_face.lineage.role.clone(),
            split_index: 1,
            history: hist1,
        },
        surface: AnalyticSurface::Plane {
            origin: f_origin,
            normal: f_normal,
            u_axis: f_u,
        },
        loops: loops1,
        color: orig_face.color,
        min_wall_mm: orig_face.min_wall_mm,
        diff: orig_face.diff,
    };

    out.faces[target_idx] = face0;
    out.faces.push(face1);
    for (idx, f) in out.faces.iter_mut().enumerate() {
        f.id = idx as u32;
    }

    Ok(out)
}

/// Combine multiple `BRepSolid`s into a single `SceneMesh` using adaptive tessellation.
pub fn combine_solids(name: &str, parts: &[BRepSolid], chord_tol_mm: f32) -> SceneMesh {
    BRepAssembly::to_scene_mesh(name, parts, chord_tol_mm)
}

// ============================================================================
// Internal Exact Prism / Contour / Face Helpers
// ============================================================================

#[derive(Clone, Copy)]
struct Frame3D {
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    n: Vec3,
}

impl Frame3D {
    fn xy_at(z: f32) -> Self {
        Self {
            origin: Vec3::new(0.0, 0.0, z),
            u: Vec3::X,
            v: Vec3::Y,
            n: Vec3::Z,
        }
    }

    fn pt(&self, p: Vec2, h: f32) -> Vec3 {
        self.origin
            .add(self.u.scale(p.x))
            .add(self.v.scale(p.y))
            .add(self.n.scale(h))
    }

    fn dir2(&self, d: Vec2) -> Vec3 {
        self.u.scale(d.x).add(self.v.scale(d.y)).normalize()
    }
}

/// Segment descriptor for exact analytic contours (Straight line or Circular arc).
enum Seg2D {
    Line {
        start: Vec2,
    },
    Arc {
        start: Vec2,
        center: Vec2,
        radius: f32,
        sweep_rad: f32,
    },
}

/// Construct bottom & top boundary loops and exact analytic lateral wall faces for a CCW `Contour2D`
/// extruded along `frame.n` by `height`.
///
/// Edge orientation invariants (guaranteed 1 fwd + 1 rev on EVERY edge):
/// - `is_hole = false` (outer wall):
///   - `bot_loop` = CW in `(u, v)` (`rev = true`, `is_outer = true`) for bottom face `-n`
///   - `top_loop` = CCW in `(u, v)` (`rev = false`, `is_outer = true`) for top face `+n`
/// - `is_hole = true` (inner hole / pocket wall):
///   - `bot_loop` = CCW in `(u, v)` (`rev = false`, `is_outer = false`) for exit face `-n` OR pocket floor `+n`
///   - `top_loop` = CW in `(u, v)` (`rev = true`, `is_outer = false`) for entry face `+n`
#[allow(clippy::too_many_arguments)]
fn build_contour_prism(
    solid: &mut BRepSolid,
    contour_ccw: &Contour2D,
    frame: Frame3D,
    height: f32,
    is_hole: bool,
    solid_name: &str,
    role_prefix: &str,
    from_extrude: bool,
) -> (FaceLoop, FaceLoop) {
    let creator = if from_extrude { "extrude" } else { "cut_pocket" };
    let color = solid.color;

    // 1. Exact full Circle contour -> single exact 360° Cylinder face!
    if let ContourKind::Circle { center, radius } = contour_ccw.kind {
        let c0 = frame.pt(center, 0.0);
        let c1 = frame.pt(center, height);
        let v0 = solid.add_vertex(c0.add(frame.u.scale(radius)));
        let v1 = solid.add_vertex(c1.add(frame.u.scale(radius)));
        let e0 = solid.add_edge(
            v0,
            v0,
            EdgeCurve::Circle {
                center: c0,
                axis: frame.n,
                u_axis: frame.u,
                radius,
                full_circle: true,
                sweep_rad: TAU,
            },
        );
        let e1 = solid.add_edge(
            v1,
            v1,
            EdgeCurve::Circle {
                center: c1,
                axis: frame.n,
                u_axis: frame.u,
                radius,
                full_circle: true,
                sweep_rad: TAU,
            },
        );

        let (bot_lp, top_lp, cyl_loops) = if is_hole {
            (
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e0,
                        reversed: false,
                    }],
                    is_outer: false,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e1,
                        reversed: true,
                    }],
                    is_outer: false,
                },
                vec![
                    FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e0,
                            reversed: true,
                        }],
                        is_outer: true,
                    },
                    FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e1,
                            reversed: false,
                        }],
                        is_outer: true,
                    },
                ],
            )
        } else {
            (
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e0,
                        reversed: true,
                    }],
                    is_outer: true,
                },
                FaceLoop {
                    coedges: vec![CoEdge {
                        edge_id: e1,
                        reversed: false,
                    }],
                    is_outer: true,
                },
                vec![
                    FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e0,
                            reversed: false,
                        }],
                        is_outer: true,
                    },
                    FaceLoop {
                        coedges: vec![CoEdge {
                            edge_id: e1,
                            reversed: true,
                        }],
                        is_outer: true,
                    },
                ],
            )
        };

        solid.add_face(
            format!("{solid_name}.{role_prefix}"),
            FaceLineage::new(creator, role_prefix),
            AnalyticSurface::Cylinder {
                origin: c0,
                axis: frame.n,
                radius,
                inward: is_hole,
            },
            cyl_loops,
            color,
            None,
            DiffTag::Unchanged,
        );

        return (bot_lp, top_lp);
    }

    // 2. Decompose RoundedRect, Slot, or Polygon into exact Line + Circular Arc segments
    let segs: Vec<Seg2D> = match contour_ccw.kind {
        ContourKind::RoundedRect {
            center,
            w,
            h,
            r,
            angle_rad,
        } => {
            let hx = (w * 0.5 - r).max(0.0);
            let hy = (h * 0.5 - r).max(0.0);
            let xf = |p: Vec2| p.rotate(angle_rad).add(center);
            let mut s = Vec::with_capacity(8);
            // Bottom edge -> BR arc -> Right edge -> TR arc -> Top edge -> TL arc -> Left edge -> BL arc
            if hx > 1e-4 {
                s.push(Seg2D::Line {
                    start: xf(Vec2::new(-hx, -h * 0.5)),
                });
            }
            s.push(Seg2D::Arc {
                start: xf(Vec2::new(hx, -h * 0.5)),
                center: xf(Vec2::new(hx, -hy)),
                radius: r,
                sweep_rad: FRAC_PI_2,
            });
            if hy > 1e-4 {
                s.push(Seg2D::Line {
                    start: xf(Vec2::new(w * 0.5, -hy)),
                });
            }
            s.push(Seg2D::Arc {
                start: xf(Vec2::new(w * 0.5, hy)),
                center: xf(Vec2::new(hx, hy)),
                radius: r,
                sweep_rad: FRAC_PI_2,
            });
            if hx > 1e-4 {
                s.push(Seg2D::Line {
                    start: xf(Vec2::new(hx, h * 0.5)),
                });
            }
            s.push(Seg2D::Arc {
                start: xf(Vec2::new(-hx, h * 0.5)),
                center: xf(Vec2::new(-hx, hy)),
                radius: r,
                sweep_rad: FRAC_PI_2,
            });
            if hy > 1e-4 {
                s.push(Seg2D::Line {
                    start: xf(Vec2::new(-w * 0.5, hy)),
                });
            }
            s.push(Seg2D::Arc {
                start: xf(Vec2::new(-w * 0.5, -hy)),
                center: xf(Vec2::new(-hx, -hy)),
                radius: r,
                sweep_rad: FRAC_PI_2,
            });
            s
        }
        ContourKind::Slot {
            center,
            len,
            w,
            angle_rad,
        } => {
            let r = w * 0.5;
            let hx = ((len - w) * 0.5).max(0.0);
            let xf = |p: Vec2| p.rotate(angle_rad).add(center);
            vec![
                Seg2D::Line {
                    start: xf(Vec2::new(-hx, -r)),
                },
                Seg2D::Arc {
                    start: xf(Vec2::new(hx, -r)),
                    center: xf(Vec2::new(hx, 0.0)),
                    radius: r,
                    sweep_rad: PI,
                },
                Seg2D::Line {
                    start: xf(Vec2::new(hx, r)),
                },
                Seg2D::Arc {
                    start: xf(Vec2::new(-hx, r)),
                    center: xf(Vec2::new(-hx, 0.0)),
                    radius: r,
                    sweep_rad: PI,
                },
            ]
        }
        ContourKind::Polygon | ContourKind::Circle { .. } => contour_ccw
            .points
            .iter()
            .map(|&p| Seg2D::Line { start: p })
            .collect(),
    };

    let m = segs.len();
    let mut v_bot = Vec::with_capacity(m);
    let mut v_top = Vec::with_capacity(m);
    for seg in &segs {
        let p2 = match *seg {
            Seg2D::Line { start } | Seg2D::Arc { start, .. } => start,
        };
        v_bot.push(solid.add_vertex(frame.pt(p2, 0.0)));
        v_top.push(solid.add_vertex(frame.pt(p2, height)));
    }

    let mut e_bot = Vec::with_capacity(m);
    let mut e_top = Vec::with_capacity(m);
    let mut e_vert = Vec::with_capacity(m);

    for i in 0..m {
        let j = (i + 1) % m;
        let (curve_bot, curve_top) = match segs[i] {
            Seg2D::Line { .. } => (EdgeCurve::Line, EdgeCurve::Line),
            Seg2D::Arc {
                start,
                center,
                radius,
                sweep_rad,
            } => {
                let u_dir = frame.dir2(start.sub(center));
                (
                    EdgeCurve::Circle {
                        center: frame.pt(center, 0.0),
                        axis: frame.n,
                        u_axis: u_dir,
                        radius,
                        full_circle: false,
                        sweep_rad,
                    },
                    EdgeCurve::Circle {
                        center: frame.pt(center, height),
                        axis: frame.n,
                        u_axis: u_dir,
                        radius,
                        full_circle: false,
                        sweep_rad,
                    },
                )
            }
        };
        e_bot.push(solid.add_edge(v_bot[i], v_bot[j], curve_bot));
        e_top.push(solid.add_edge(v_top[i], v_top[j], curve_top));
        e_vert.push(solid.add_edge(v_bot[i], v_top[i], EdgeCurve::Line));
    }

    // Emit lateral wall faces (exact Plane for straight segments, exact Cylinder for arc segments!)
    for i in 0..m {
        let j = (i + 1) % m;
        let role = format!("{role_prefix}[{i}]");
        let surface = match segs[i] {
            Seg2D::Line { start } => {
                let next_p = match segs[j] {
                    Seg2D::Line { start: np } | Seg2D::Arc { start: np, .. } => np,
                };
                let d2 = next_p.sub(start);
                let u_dir = frame.dir2(d2);
                let out_n = u_dir.cross(frame.n).normalize();
                AnalyticSurface::Plane {
                    origin: frame.pt(start, 0.0),
                    normal: if is_hole { out_n.scale(-1.0) } else { out_n },
                    u_axis: if is_hole { u_dir.scale(-1.0) } else { u_dir },
                }
            }
            Seg2D::Arc { center, radius, .. } => AnalyticSurface::Cylinder {
                origin: frame.pt(center, 0.0),
                axis: frame.n,
                radius,
                inward: is_hole,
            },
        };

        let wall_coedges = if is_hole {
            vec![
                CoEdge {
                    edge_id: e_bot[i],
                    reversed: true,
                },
                CoEdge {
                    edge_id: e_vert[i],
                    reversed: false,
                },
                CoEdge {
                    edge_id: e_top[i],
                    reversed: false,
                },
                CoEdge {
                    edge_id: e_vert[j],
                    reversed: true,
                },
            ]
        } else {
            vec![
                CoEdge {
                    edge_id: e_bot[i],
                    reversed: false,
                },
                CoEdge {
                    edge_id: e_vert[j],
                    reversed: false,
                },
                CoEdge {
                    edge_id: e_top[i],
                    reversed: true,
                },
                CoEdge {
                    edge_id: e_vert[i],
                    reversed: true,
                },
            ]
        };

        solid.add_face(
            format!("{solid_name}.{role}"),
            FaceLineage::new(creator, &role),
            surface,
            vec![FaceLoop {
                coedges: wall_coedges,
                is_outer: true,
            }],
            color,
            None,
            DiffTag::Unchanged,
        );
    }

    let (bot_lp, top_lp) = if is_hole {
        (
            FaceLoop {
                coedges: e_bot
                    .iter()
                    .map(|&eid| CoEdge {
                        edge_id: eid,
                        reversed: false,
                    })
                    .collect(),
                is_outer: false,
            },
            FaceLoop {
                coedges: e_top
                    .iter()
                    .rev()
                    .map(|&eid| CoEdge {
                        edge_id: eid,
                        reversed: true,
                    })
                    .collect(),
                is_outer: false,
            },
        )
    } else {
        (
            FaceLoop {
                coedges: e_bot
                    .iter()
                    .rev()
                    .map(|&eid| CoEdge {
                        edge_id: eid,
                        reversed: true,
                    })
                    .collect(),
                is_outer: true,
            },
            FaceLoop {
                coedges: e_top
                    .iter()
                    .map(|&eid| CoEdge {
                        edge_id: eid,
                        reversed: false,
                    })
                    .collect(),
                is_outer: true,
            },
        )
    };

    (bot_lp, top_lp)
}

fn axis_frame(ax: Vec3) -> (Vec3, Vec3) {
    let a = ax.normalize();
    if a.z.abs() > 0.99 {
        let sign = if a.z >= 0.0 { 1.0 } else { -1.0 };
        (Vec3::X, Vec3::new(0.0, sign, 0.0))
    } else if a.y.abs() > 0.99 {
        let sign = if a.y >= 0.0 { 1.0 } else { -1.0 };
        (Vec3::X, Vec3::new(0.0, 0.0, -sign))
    } else if a.x.abs() > 0.99 {
        let sign = if a.x >= 0.0 { 1.0 } else { -1.0 };
        (Vec3::Y, Vec3::new(0.0, 0.0, sign))
    } else {
        ortho_basis(a)
    }
}

fn find_planar_face_containing(
    solid: &BRepSolid,
    point_on_perp: Vec3,
    target_normal: Vec3,
    pick_max_along_normal: bool,
) -> Option<usize> {
    let tn = target_normal.normalize();
    let mut best: Option<(usize, f32)> = None;
    for (idx, f) in solid.faces.iter().enumerate() {
        if let AnalyticSurface::Plane { origin, normal, .. } = f.surface
            && normal.normalize().dot(tn) > 0.98
        {
            // Project point onto this face's plane
            let dist = origin.sub(point_on_perp).dot(tn);
            let p_on_plane = point_on_perp.add(tn.scale(dist));
            if point_inside_planar_face(solid, f, p_on_plane) {
                let coord = origin.dot(tn);
                let _ = pick_max_along_normal;
                let better = best.is_none_or(|(_, b_c)| coord > b_c);
                if better {
                    best = Some((idx, coord));
                }
            }
        }
    }
    best.map(|(i, _)| i)
}

fn point_inside_planar_face(solid: &BRepSolid, face: &BRepFace, point: Vec3) -> bool {
    let AnalyticSurface::Plane {
        origin,
        normal,
        u_axis,
    } = face.surface
    else {
        return false;
    };
    let n = normal.normalize();
    let u = u_axis.sub(n.scale(u_axis.dot(n))).normalize();
    let v = n.cross(u).normalize();
    let to_2d = |p: Vec3| -> Vec2 {
        let d = p.sub(origin);
        Vec2::new(d.dot(u), d.dot(v))
    };
    let q = to_2d(point);

    let edge_segs: Vec<usize> = solid
        .edges
        .iter()
        .map(|e| match e.curve {
            EdgeCurve::Line => 1,
            EdgeCurve::Circle { full_circle, .. } => {
                if full_circle {
                    32
                } else {
                    12
                }
            }
        })
        .collect();

    let mut in_outer = false;
    for lp in &face.loops {
        let mut pts = Vec::new();
        for &ce in &lp.coedges {
            let s = solid.sample_coedge_inclusive(ce, &edge_segs);
            if s.len() >= 2 {
                for &p in &s[..s.len() - 1] {
                    pts.push(to_2d(p));
                }
            }
        }
        let c = Contour2D::polygon(&pts);
        if lp.is_outer {
            if c.contains_point(q) {
                in_outer = true;
            }
        } else if c.contains_point(q) {
            return false;
        }
    }
    in_outer
}

fn contour_centroid(c: &Contour2D) -> Vec2 {
    match c.kind {
        ContourKind::Circle { center, .. }
        | ContourKind::RoundedRect { center, .. }
        | ContourKind::Slot { center, .. } => center,
        ContourKind::Polygon => {
            if c.points.is_empty() {
                return Vec2::ZERO;
            }
            let (mut sx, mut sy) = (0.0f32, 0.0f32);
            for &p in &c.points {
                sx += p.x;
                sy += p.y;
            }
            Vec2::new(sx / c.points.len() as f32, sy / c.points.len() as f32)
        }
    }
}

/// Reconstruct the exact 2D outer contour (preserving `Circle` / `RoundedRect` / `Slot` metadata)
/// of a horizontal planar face.
pub(crate) fn extract_top_face_contour_2d(solid: &BRepSolid, face_idx: usize) -> Result<Contour2D, String> {
    let face = &solid.faces[face_idx];
    let outer_lp = face
        .loops
        .iter()
        .find(|l| l.is_outer)
        .or_else(|| face.loops.first())
        .ok_or_else(|| "top face has no outer loop".to_string())?;
    Ok(loop_to_contour_2d(solid, outer_lp))
}

pub(crate) fn extract_face_hole_contours_2d(solid: &BRepSolid, face_idx: usize) -> Vec<Contour2D> {
    let face = &solid.faces[face_idx];
    face.loops
        .iter()
        .filter(|l| !l.is_outer)
        .map(|lp| loop_to_contour_2d(solid, lp).ensure_cw())
        .collect()
}

fn loop_to_contour_2d(solid: &BRepSolid, lp: &FaceLoop) -> Contour2D {
    // 1. Single full circle edge -> exact Contour2D::circle!
    if lp.coedges.len() == 1
        && let EdgeCurve::Circle {
            center,
            radius,
            full_circle: true,
            ..
        } = solid.edges[lp.coedges[0].edge_id as usize].curve
    {
        return Contour2D::circle(Vec2::new(center.x, center.y), radius);
    }

    // 2. Check for exact axis-aligned RoundedRect (4 straight + 4 equal-radius 90° arcs)
    let mut arc_radii = Vec::new();
    for ce in &lp.coedges {
        if let EdgeCurve::Circle {
            radius, sweep_rad, ..
        } = solid.edges[ce.edge_id as usize].curve
            && (sweep_rad - FRAC_PI_2).abs() < 1e-2
        {
            arc_radii.push(radius);
        }
    }

    let edge_segs: Vec<usize> = solid
        .edges
        .iter()
        .map(|e| match e.curve {
            EdgeCurve::Line => 1,
            EdgeCurve::Circle { full_circle, .. } => {
                if full_circle {
                    48
                } else {
                    12
                }
            }
        })
        .collect();

    let mut pts = Vec::new();
    for &ce in &lp.coedges {
        let s = solid.sample_coedge_inclusive(ce, &edge_segs);
        if s.len() >= 2 {
            for &p in &s[..s.len() - 1] {
                pts.push(Vec2::new(p.x, p.y));
            }
        }
    }

    if arc_radii.len() == 4 && lp.coedges.len() == 8 {
        let r0 = arc_radii[0];
        if arc_radii.iter().all(|&r| (r - r0).abs() < 1e-3) {
            let poly = Contour2D::polygon(&pts);
            let (mn, mx) = poly.bounds();
            let center = Vec2::new((mn.x + mx.x) * 0.5, (mn.y + mx.y) * 0.5);
            return Contour2D::rounded_rect(center, mx.x - mn.x, mx.y - mn.y, r0);
        }
    }

    Contour2D::polygon(&pts)
}
