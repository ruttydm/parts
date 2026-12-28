#![forbid(unsafe_code)]

//! Exact analytic + BVH 3D digital caliper measurement engine for CAD inspection.
//!
//! Supports exact plane-to-plane, cylinder-to-cylinder (parallel, coaxial, and skew),
//! cylinder-to-plane, and arbitrary surface-to-surface measurements with BVH-accelerated
//! exact triangle-to-triangle minimum surface clearance.

use parts_geom::{Aabb, FaceMeta, SceneMesh, SurfaceKind, Vec3};

/// Classification of the geometric relationship measured by a 3D digital caliper.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaliperKind {
    PlaneToPlane,
    CylinderToCylinder,
    CylinderToPlane,
    SurfaceToSurface,
}

/// Exact 3D digital caliper inspection result between two semantic CAD faces.
#[derive(Debug, Clone, PartialEq)]
pub struct CaliperMeasurement {
    pub face_id_a: u32,
    pub face_id_b: u32,
    pub face_a: String,
    pub face_b: String,
    pub kind: CaliperKind,
    /// Exact 3D anchor endpoint on face A for the viewport dimension line.
    pub point_a: Vec3,
    /// Exact 3D anchor endpoint on face B for the viewport dimension line.
    pub point_b: Vec3,
    /// Primary engineering distance in mm (parallel offset, center pitch, axis-to-plane, or gap).
    pub primary_mm: f32,
    /// Human-readable label for `primary_mm` (e.g. `"Parallel distance"`, `"Center pitch"`).
    pub primary_label: String,
    /// Exact angle in degrees (`[0..180]`) between plane normals, cylinder axes, or axis-to-plane.
    pub angle_deg: Option<f32>,
    /// Centerline offset in mm for parallel/coaxial cylinder pairs.
    pub coaxiality_mm: Option<f32>,
    /// Exact `(diameter_a_mm, diameter_b_mm)` for cylinder-to-cylinder measurements.
    pub bore_diameters_mm: Option<(f32, f32)>,
    /// Remaining solid/gap clearance in mm (`axis_dist - r` or `pitch - r_a - r_b`, clamped >= 0).
    pub wall_clearance_mm: Option<f32>,
    /// Signed axis deltas `point_b - point_a` in mm.
    pub delta_xyz_mm: [f32; 3],
    /// Exact BVH-accelerated minimum surface-to-surface distance between face A and face B triangles.
    pub min_surface_gap_mm: f32,
    /// Compact 1-line summary suitable for a floating viewport pill.
    pub summary: String,
    /// Clean 1-line engineering snippet for copy-pasting into coding agents.
    pub agent_snippet: String,
}

/// Visual configuration for rendering a 3D caliper dimension line in the viewport.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaliperOverlayLine {
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub tick_length_mm: f32,
    pub color: [f32; 4],
    pub halo_color: [f32; 4],
}

impl CaliperOverlayLine {
    /// Vivid signal-amber/gold (`#ffb347`) dimension stroke color.
    pub const DEFAULT_COLOR: [f32; 4] = [1.0, 179.0 / 255.0, 71.0 / 255.0, 1.0];
    /// Subtle dark contrast halo casing so the amber dimension reads on both dark and light themes.
    pub const DEFAULT_HALO: [f32; 4] = [0.05, 0.06, 0.08, 0.88];

    pub fn from_measurement(m: &CaliperMeasurement) -> Self {
        Self {
            point_a: m.point_a,
            point_b: m.point_b,
            tick_length_mm: 3.0,
            color: Self::DEFAULT_COLOR,
            halo_color: Self::DEFAULT_HALO,
        }
    }
}

/// Measures the exact 3D geometric relationship between two face IDs in `mesh`.
pub fn measure_faces(
    mesh: &SceneMesh,
    face_id_a: u32,
    face_id_b: u32,
) -> Result<CaliperMeasurement, String> {
    if face_id_a == face_id_b {
        return Err(format!("cannot measure face #{face_id_a} to itself"));
    }
    let meta_a = mesh
        .face_by_id(face_id_a)
        .ok_or_else(|| format!("face id {face_id_a} not found in mesh '{}'", mesh.name))?;
    let meta_b = mesh
        .face_by_id(face_id_b)
        .ok_or_else(|| format!("face id {face_id_b} not found in mesh '{}'", mesh.name))?;

    let tris_a = collect_face_triangles(mesh, face_id_a);
    let tris_b = collect_face_triangles(mesh, face_id_b);

    let surface_closest = if !tris_a.is_empty() && !tris_b.is_empty() {
        Some(min_distance_between_face_meshes(&tris_a, &tris_b))
    } else {
        None
    };

    let (
        kind,
        point_a,
        point_b,
        primary_mm,
        primary_label,
        angle_deg,
        coaxiality_mm,
        bore_diameters_mm,
        wall_clearance_mm,
    ) = match (meta_a.kind, meta_b.kind) {
        (SurfaceKind::Plane, SurfaceKind::Plane) => {
            let pa = extract_plane(meta_a, &tris_a);
            let pb = extract_plane(meta_b, &tris_b);
            let cos_a = pa.normal.dot(pb.normal).clamp(-1.0, 1.0);
            let angle = cos_a.acos().to_degrees();
            if cos_a.abs() > 0.998 {
                let signed = pb.origin.sub(pa.origin).dot(pa.normal);
                let dist = signed.abs();
                let pt_a = pa.origin;
                let pt_b = pa.origin.add(pa.normal.scale(signed));
                (
                    CaliperKind::PlaneToPlane,
                    pt_a,
                    pt_b,
                    dist,
                    "Parallel distance".to_string(),
                    Some(angle),
                    None,
                    None,
                    None,
                )
            } else {
                let (pt_a, pt_b, gap) = surface_closest.unwrap_or_else(|| {
                    (
                        pa.origin,
                        pb.origin,
                        pb.origin.sub(pa.origin).len(),
                    )
                });
                let label = if gap > 1e-3 {
                    "Plane clearance"
                } else {
                    "Plane angle"
                };
                (
                    CaliperKind::PlaneToPlane,
                    pt_a,
                    pt_b,
                    gap,
                    label.to_string(),
                    Some(angle),
                    None,
                    None,
                    None,
                )
            }
        }
        (
            SurfaceKind::Cylinder {
                radius: ra,
                axis: aa,
            },
            SurfaceKind::Cylinder {
                radius: rb,
                axis: ab,
            },
        ) => {
            let ca = extract_cylinder(meta_a, ra, aa, &tris_a);
            let cb = extract_cylinder(meta_b, rb, ab, &tris_b);
            let cos_a = ca.axis.dot(cb.axis).clamp(-1.0, 1.0);
            let angle = cos_a.acos().to_degrees();
            let d_a = ca.radius * 2.0;
            let d_b = cb.radius * 2.0;

            if cos_a.abs() > 0.998 {
                // Parallel (or coaxial) cylinders: pick axial coordinate cleanly inside their overlap.
                let axis = ca.axis;
                let (lo_a, hi_a) = project_axial_span(&tris_a, ca.origin, axis);
                let (lo_b, hi_b) = project_axial_span(&tris_b, cb.origin, axis);
                let ov_lo = lo_a.max(lo_b);
                let ov_hi = hi_a.min(hi_b);
                let t_ref = if ov_lo <= ov_hi {
                    0.5 * (ov_lo + ov_hi)
                } else {
                    0.25 * (lo_a + hi_a + lo_b + hi_b)
                };
                let pt_a = ca.origin.add(axis.scale(t_ref - ca.origin.dot(axis)));
                let pt_b = cb.origin.add(axis.scale(t_ref - cb.origin.dot(axis)));
                let pitch = pt_b.sub(pt_a).len();
                let clearance = (pitch - 0.5 * d_a - 0.5 * d_b).max(0.0);
                let label = if pitch < 0.02 {
                    "Coaxial offset"
                } else {
                    "Center pitch"
                };
                (
                    CaliperKind::CylinderToCylinder,
                    pt_a,
                    pt_b,
                    pitch,
                    label.to_string(),
                    Some(angle),
                    Some(pitch),
                    Some((d_a, d_b)),
                    Some(clearance),
                )
            } else {
                // Non-parallel (skew or intersecting) 3D cylinder axes: exact closest line-to-line segment.
                let (pt_a, pt_b) = closest_points_lines(ca.origin, ca.axis, cb.origin, cb.axis);
                let pitch = pt_b.sub(pt_a).len();
                let clearance = (pitch - 0.5 * d_a - 0.5 * d_b).max(0.0);
                (
                    CaliperKind::CylinderToCylinder,
                    pt_a,
                    pt_b,
                    pitch,
                    "Center pitch".to_string(),
                    Some(angle),
                    None,
                    Some((d_a, d_b)),
                    Some(clearance),
                )
            }
        }
        (SurfaceKind::Cylinder { radius, axis }, SurfaceKind::Plane) => {
            let cyl = extract_cylinder(meta_a, radius, axis, &tris_a);
            let pl = extract_plane(meta_b, &tris_b);
            measure_cyl_plane(cyl, pl, false, surface_closest)
        }
        (SurfaceKind::Plane, SurfaceKind::Cylinder { radius, axis }) => {
            let pl = extract_plane(meta_a, &tris_a);
            let cyl = extract_cylinder(meta_b, radius, axis, &tris_b);
            measure_cyl_plane(cyl, pl, true, surface_closest)
        }
        _ => {
            let (pt_a, pt_b, gap) = surface_closest.unwrap_or_else(|| {
                (
                    meta_a.centroid,
                    meta_b.centroid,
                    meta_b.centroid.sub(meta_a.centroid).len(),
                )
            });
            (
                CaliperKind::SurfaceToSurface,
                pt_a,
                pt_b,
                gap,
                "Surface clearance".to_string(),
                None,
                None,
                None,
                None,
            )
        }
    };

    let min_surface_gap_mm = surface_closest
        .map(|(_, _, d)| d)
        .unwrap_or(primary_mm);
    let delta = point_b.sub(point_a);
    let delta_xyz_mm = [delta.x, delta.y, delta.z];

    let summary = format_summary(
        kind,
        &primary_label,
        primary_mm,
        angle_deg,
        bore_diameters_mm,
        wall_clearance_mm,
        min_surface_gap_mm,
    );
    let agent_snippet = format_agent_snippet(
        &meta_a.path,
        &meta_b.path,
        &primary_label,
        primary_mm,
        delta_xyz_mm,
        angle_deg,
        coaxiality_mm,
        bore_diameters_mm,
        wall_clearance_mm,
        min_surface_gap_mm,
    );

    Ok(CaliperMeasurement {
        face_id_a,
        face_id_b,
        face_a: meta_a.path.clone(),
        face_b: meta_b.path.clone(),
        kind,
        point_a,
        point_b,
        primary_mm,
        primary_label,
        angle_deg,
        coaxiality_mm,
        bore_diameters_mm,
        wall_clearance_mm,
        delta_xyz_mm,
        min_surface_gap_mm,
        summary,
        agent_snippet,
    })
}

/// Measures between two faces specified by exact path or unambiguous suffix/prefix selector.
pub fn measure_face_paths(
    mesh: &SceneMesh,
    path_a: &str,
    path_b: &str,
) -> Result<CaliperMeasurement, String> {
    let fa = resolve_face_path(mesh, path_a)?;
    let fb = resolve_face_path(mesh, path_b)?;
    measure_faces(mesh, fa.face_id, fb.face_id)
}

fn resolve_face_path<'a>(mesh: &'a SceneMesh, raw_query: &str) -> Result<&'a FaceMeta, String> {
    let q = raw_query.trim();
    if q.is_empty() {
        return Err("face selector must not be empty".into());
    }

    // 1. Exact match
    if let Some(f) = mesh.faces.iter().find(|f| f.path == q) {
        return Ok(f);
    }

    let q_low = q.to_ascii_lowercase();

    // 2. Case-insensitive exact match
    let exact_ci: Vec<&FaceMeta> = mesh
        .faces
        .iter()
        .filter(|f| f.path.to_ascii_lowercase() == q_low)
        .collect();
    if exact_ci.len() == 1 {
        return Ok(exact_ci[0]);
    }

    // 3. Clean segment suffix match (`.<query>` or `/<query>`)
    let dot_suffix = format!(".{q_low}");
    let slash_suffix = format!("/{q_low}");
    let seg_suffix: Vec<&FaceMeta> = mesh
        .faces
        .iter()
        .filter(|f| {
            let p = f.path.to_ascii_lowercase();
            p.ends_with(&dot_suffix) || p.ends_with(&slash_suffix)
        })
        .collect();
    if let Some(res) = pick_unique(q, &seg_suffix)? {
        return Ok(res);
    }

    // 4. General suffix match (e.g. "bottom" -> "housing.base_bottom", "top" -> "housing.base_top")
    let suffix: Vec<&FaceMeta> = mesh
        .faces
        .iter()
        .filter(|f| f.path.to_ascii_lowercase().ends_with(&q_low))
        .collect();
    if let Some(res) = pick_unique(q, &suffix)? {
        return Ok(res);
    }

    // 5. Prefix match
    let prefix: Vec<&FaceMeta> = mesh
        .faces
        .iter()
        .filter(|f| f.path.to_ascii_lowercase().starts_with(&q_low))
        .collect();
    if let Some(res) = pick_unique(q, &prefix)? {
        return Ok(res);
    }

    // 6. Substring match
    let contains: Vec<&FaceMeta> = mesh
        .faces
        .iter()
        .filter(|f| f.path.to_ascii_lowercase().contains(&q_low))
        .collect();
    if let Some(res) = pick_unique(q, &contains)? {
        return Ok(res);
    }

    // 7. Indexed array-family shorthand (e.g. `mounts[0]` -> first `*.mounts[*]` face in mesh order)
    if let Some((stem, idx)) = parse_indexed_selector(&q_low) {
        let stem_open = format!("{stem}[");
        let dot_stem_open = format!(".{stem}[");
        let slash_stem_open = format!("/{stem}[");
        let mut family: Vec<&FaceMeta> = mesh
            .faces
            .iter()
            .filter(|f| {
                let p = f.path.to_ascii_lowercase();
                p.starts_with(&stem_open)
                    || p.contains(&dot_stem_open)
                    || p.contains(&slash_stem_open)
            })
            .collect();
        family.sort_by_key(|f| f.face_id);
        if let Some(found) = family.get(idx) {
            return Ok(found);
        }
    }

    Err(format!(
        "face '{q}' not found in mesh '{}' (available: {})",
        mesh.name,
        mesh.faces
            .iter()
            .take(8)
            .map(|f| f.path.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    ))
}

fn pick_unique<'a>(query: &str, matches: &[&'a FaceMeta]) -> Result<Option<&'a FaceMeta>, String> {
    match matches.len() {
        0 => Ok(None),
        1 => Ok(Some(matches[0])),
        _ => {
            let names: Vec<&str> = matches.iter().map(|f| f.path.as_str()).collect();
            Err(format!(
                "ambiguous face selector '{query}': matches [{}]",
                names.join(", ")
            ))
        }
    }
}

fn parse_indexed_selector(q_low: &str) -> Option<(&str, usize)> {
    let rest = q_low.strip_suffix(']')?;
    let (stem, idx_str) = rest.rsplit_once('[')?;
    if stem.is_empty() {
        return None;
    }
    let idx = idx_str.parse::<usize>().ok()?;
    Some((stem, idx))
}

// ============================================================================
// Analytic Surface Extraction
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct FaceTri {
    p: [Vec3; 3],
    n: [Vec3; 3],
    geo_n: Vec3,
    area: f32,
    bounds: Aabb,
}

#[derive(Debug, Clone, Copy)]
struct AnalyticPlane {
    origin: Vec3,
    normal: Vec3,
}

#[derive(Debug, Clone, Copy)]
struct AnalyticCylinder {
    origin: Vec3,
    axis: Vec3,
    radius: f32,
}

fn collect_face_triangles(mesh: &SceneMesh, face_id: u32) -> Vec<FaceTri> {
    let mut out = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        if v0.face_id != face_id {
            continue;
        }
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(v1.pos);
        let p2 = Vec3::from_array(v2.pos);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let area2 = cross.len();
        let (geo_n, area) = if area2 > 1e-9 {
            (cross.scale(1.0 / area2), 0.5 * area2)
        } else {
            (Vec3::from_array(v0.normal).normalize(), 0.0)
        };
        let mut bounds = Aabb::EMPTY;
        bounds.include_point(p0);
        bounds.include_point(p1);
        bounds.include_point(p2);
        out.push(FaceTri {
            p: [p0, p1, p2],
            n: [
                Vec3::from_array(v0.normal).normalize(),
                Vec3::from_array(v1.normal).normalize(),
                Vec3::from_array(v2.normal).normalize(),
            ],
            geo_n,
            area,
            bounds,
        });
    }
    out
}

fn extract_plane(meta: &FaceMeta, tris: &[FaceTri]) -> AnalyticPlane {
    let normal = if meta.normal.len() > 1e-4 {
        meta.normal.normalize()
    } else {
        let mut sum = [0.0f64; 3];
        for t in tris {
            let w = t.area as f64;
            sum[0] += t.geo_n.x as f64 * w;
            sum[1] += t.geo_n.y as f64 * w;
            sum[2] += t.geo_n.z as f64 * w;
        }
        let v = Vec3::new(sum[0] as f32, sum[1] as f32, sum[2] as f32);
        if v.len() > 1e-6 {
            v.normalize()
        } else {
            Vec3::Z
        }
    };

    let origin = if meta.area_mm2 > 1e-6 || tris.is_empty() {
        meta.centroid
    } else {
        let mut sum = [0.0f64; 3];
        let mut w_tot = 0.0f64;
        for t in tris {
            let w = (t.area as f64).max(1e-9);
            let c = t.p[0].add(t.p[1]).add(t.p[2]).scale(1.0 / 3.0);
            sum[0] += c.x as f64 * w;
            sum[1] += c.y as f64 * w;
            sum[2] += c.z as f64 * w;
            w_tot += w;
        }
        if w_tot > 0.0 {
            Vec3::new(
                (sum[0] / w_tot) as f32,
                (sum[1] / w_tot) as f32,
                (sum[2] / w_tot) as f32,
            )
        } else {
            meta.centroid
        }
    };

    AnalyticPlane { origin, normal }
}

/// Recovers exact cylinder `(origin, unit_axis, radius)` from `FaceMeta` and triangle normals.
///
/// Uses `SurfaceKind::Cylinder`'s axis/radius when valid (falling back to cross-product / normal
/// covariance axis recovery when needed), then solves exact 2D normal-ray intersection in the
/// plane perpendicular to the axis to recover the centerline origin to sub-micron accuracy even
/// for partial arcs (e.g. 180° bearing tower arches) and multi-radius stepped counterbores.
fn extract_cylinder(
    meta: &FaceMeta,
    meta_radius: f32,
    meta_axis: Vec3,
    tris: &[FaceTri],
) -> AnalyticCylinder {
    let axis = if meta_axis.len() > 1e-4 {
        meta_axis.normalize()
    } else {
        infer_cylinder_axis_from_normals(tris).unwrap_or_else(|| {
            if meta.normal.len() > 1e-4 {
                meta.normal.normalize()
            } else {
                Vec3::Z
            }
        })
    };

    let (u, v) = ortho_basis(axis);

    // 1. Prefer smooth-normal cylindrical wall triangles (immune to flat side walls and flat
    //    counterbore shelves sharing the same face_id).
    let smooth_center = fit_cylinder_center_2d(tris, axis, u, v, true);
    // 2. Fallback to all wall triangles with normal perpendicular to axis (handles flat-shaded
    //    STL/faceted cylinders).
    let wall_center = smooth_center.or_else(|| fit_cylinder_center_2d(tris, axis, u, v, false));

    let (lo, hi) = project_axial_span(tris, meta.centroid, axis);
    let t_mid = 0.5 * (lo + hi);

    let origin = if let Some((cx, cy)) = wall_center {
        u.scale(cx).add(v.scale(cy)).add(axis.scale(t_mid))
    } else {
        meta.centroid
    };

    let radius = if meta_radius > 1e-5 {
        meta_radius
    } else {
        estimate_cylinder_radius(tris, origin, axis)
    };

    AnalyticCylinder {
        origin,
        axis,
        radius,
    }
}

/// Recovers unit cylinder axis by accumulating cross products `n_i × n_j` of distinct normals
/// (all cylinder wall normals are perpendicular to the axis, so pairwise cross products align
/// directly along `±axis`).
fn infer_cylinder_axis_from_normals(tris: &[FaceTri]) -> Option<Vec3> {
    let mut normals: Vec<Vec3> = Vec::new();
    for t in tris {
        for &n in &t.n {
            if n.len() > 0.5
                && !normals.iter().any(|prev| prev.dot(n).abs() > 0.996)
            {
                normals.push(n);
                if normals.len() >= 64 {
                    break;
                }
            }
        }
        if normals.len() >= 64 {
            break;
        }
    }
    if normals.len() < 2 {
        return None;
    }

    let mut ref_axis: Option<Vec3> = None;
    let mut accum = [0.0f64; 3];
    for i in 0..normals.len() {
        for j in (i + 1)..normals.len() {
            let c = normals[i].cross(normals[j]);
            let len = c.len();
            if len < 0.08 {
                continue;
            }
            let unit = c.scale(1.0 / len);
            let dir = match ref_axis {
                None => {
                    ref_axis = Some(unit);
                    unit
                }
                Some(r) => {
                    if unit.dot(r) < 0.0 {
                        unit.scale(-1.0)
                    } else {
                        unit
                    }
                }
            };
            // Weight by sin(theta) = len for maximum stability on orthogonal normal pairs.
            let w = len as f64;
            accum[0] += dir.x as f64 * w;
            accum[1] += dir.y as f64 * w;
            accum[2] += dir.z as f64 * w;
        }
    }
    let v = Vec3::new(accum[0] as f32, accum[1] as f32, accum[2] as f32);
    if v.len() > 1e-4 {
        Some(canonicalize_axis_sign(v.normalize()))
    } else {
        None
    }
}

fn canonicalize_axis_sign(a: Vec3) -> Vec3 {
    let ax = a.x.abs();
    let ay = a.y.abs();
    let az = a.z.abs();
    let neg = if az >= ax && az >= ay {
        a.z < 0.0
    } else if ay >= ax {
        a.y < 0.0
    } else {
        a.x < 0.0
    };
    if neg { a.scale(-1.0) } else { a }
}

/// Solves 2D least-squares normal-ray intersection in the `(u, v)` plane perpendicular to `axis`:
/// every radial normal line through `p_2d` along `n_2d` satisfies `t_2d · c = t_2d · p_2d`, where
/// `t_2d = (-n_v, n_u)`. This recovers the exact center for both inward bores and outward bosses,
/// partial arcs, and stepped counterbored holes with multiple radii sharing the same axis.
fn fit_cylinder_center_2d(
    tris: &[FaceTri],
    axis: Vec3,
    u: Vec3,
    v: Vec3,
    smooth_only: bool,
) -> Option<(f32, f32)> {
    let mut a00 = 0.0f64;
    let mut a01 = 0.0f64;
    let mut a11 = 0.0f64;
    let mut b0 = 0.0f64;
    let mut b1 = 0.0f64;
    let mut samples = 0usize;

    let mut add_ray = |p: Vec3, n: Vec3, w: f64| {
        if n.dot(axis).abs() > 0.15 {
            return;
        }
        let nu = n.dot(u) as f64;
        let nv = n.dot(v) as f64;
        let nlen = (nu * nu + nv * nv).sqrt();
        if nlen < 0.5 {
            return;
        }
        let tx = -nv / nlen;
        let ty = nu / nlen;
        let px = p.dot(u) as f64;
        let py = p.dot(v) as f64;
        let rhs = tx * px + ty * py;
        a00 += w * tx * tx;
        a01 += w * tx * ty;
        a11 += w * ty * ty;
        b0 += w * tx * rhs;
        b1 += w * ty * rhs;
        samples += 1;
    };

    for t in tris {
        if smooth_only {
            let is_curved = t.n[0].dot(t.n[1]) < 0.99995
                || t.n[1].dot(t.n[2]) < 0.99995
                || t.n[2].dot(t.n[0]) < 0.99995;
            if !is_curved {
                continue;
            }
            let w = (t.area as f64).max(1e-6) / 3.0;
            for k in 0..3 {
                add_ray(t.p[k], t.n[k], w);
            }
        } else {
            // For flat-faceted cylinders, the geometric face normal at the triangle centroid
            // passes much closer to the true circle center than individual chord endpoints.
            let c = t.p[0].add(t.p[1]).add(t.p[2]).scale(1.0 / 3.0);
            let w = (t.area as f64).max(1e-6);
            add_ray(c, t.geo_n, w);
        }
    }

    if samples < 2 {
        return None;
    }
    let trace = a00 + a11;
    let det = a00 * a11 - a01 * a01;
    // Require non-degenerate angular spread so a single flat wall never hallucinates a center.
    if trace <= 1e-12 || det <= 1e-5 * trace * trace {
        return None;
    }
    let cx = (a11 * b0 - a01 * b1) / det;
    let cy = (a00 * b1 - a01 * b0) / det;
    if cx.is_finite() && cy.is_finite() {
        Some((cx as f32, cy as f32))
    } else {
        None
    }
}

fn project_axial_span(tris: &[FaceTri], fallback_origin: Vec3, axis: Vec3) -> (f32, f32) {
    if tris.is_empty() {
        let t = fallback_origin.dot(axis);
        return (t, t);
    }
    let mut lo = f32::INFINITY;
    let mut hi = f32::NEG_INFINITY;
    for t in tris {
        for &p in &t.p {
            let s = p.dot(axis);
            lo = lo.min(s);
            hi = hi.max(s);
        }
    }
    if lo.is_finite() && hi.is_finite() {
        (lo, hi)
    } else {
        let t = fallback_origin.dot(axis);
        (t, t)
    }
}

fn estimate_cylinder_radius(tris: &[FaceTri], origin: Vec3, axis: Vec3) -> f32 {
    let mut sum = 0.0f64;
    let mut count = 0usize;
    for t in tris {
        for k in 0..3 {
            if t.n[k].dot(axis).abs() > 0.2 {
                continue;
            }
            let rel = t.p[k].sub(origin);
            let radial = rel.sub(axis.scale(rel.dot(axis)));
            sum += radial.len() as f64;
            count += 1;
        }
    }
    if count > 0 {
        (sum / count as f64) as f32
    } else {
        0.0
    }
}

fn ortho_basis(axis: Vec3) -> (Vec3, Vec3) {
    let ref_v = if axis.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let u = axis.cross(ref_v).normalize();
    let v = axis.cross(u).normalize();
    (u, v)
}

/// Exact closest points between two non-parallel 3D lines `L_a(s) = o_a + s*a_a` and `L_b(t) = o_b + t*a_b`.
fn closest_points_lines(o_a: Vec3, a_a: Vec3, o_b: Vec3, a_b: Vec3) -> (Vec3, Vec3) {
    let w0 = o_a.sub(o_b);
    let b = a_a.dot(a_b) as f64;
    let d = a_a.dot(w0) as f64;
    let e = a_b.dot(w0) as f64;
    let denom = 1.0 - b * b;
    if denom.abs() < 1e-10 {
        let proj = o_b.add(a_b.scale(o_a.sub(o_b).dot(a_b)));
        return (o_a, proj);
    }
    let s = ((b * e - d) / denom) as f32;
    let t = ((e - b * d) / denom) as f32;
    (o_a.add(a_a.scale(s)), o_b.add(a_b.scale(t)))
}

#[allow(clippy::type_complexity)]
fn measure_cyl_plane(
    cyl: AnalyticCylinder,
    plane: AnalyticPlane,
    plane_is_a: bool,
    surface_closest: Option<(Vec3, Vec3, f32)>,
) -> (
    CaliperKind,
    Vec3,
    Vec3,
    f32,
    String,
    Option<f32>,
    Option<f32>,
    Option<(f32, f32)>,
    Option<f32>,
) {
    let sin_a = cyl.axis.dot(plane.normal).abs().clamp(0.0, 1.0);
    // Axis-to-plane inclination angle in [0..90] degrees (0° = axis parallel to plane).
    let angle = sin_a.asin().to_degrees();
    if sin_a < 0.05 {
        let signed = cyl.origin.sub(plane.origin).dot(plane.normal);
        let axis_dist = signed.abs();
        let pt_cyl = cyl.origin;
        let pt_plane = cyl.origin.sub(plane.normal.scale(signed));
        let (pt_a, pt_b) = if plane_is_a {
            (pt_plane, pt_cyl)
        } else {
            (pt_cyl, pt_plane)
        };
        let wall_clearance = (axis_dist - cyl.radius).max(0.0);
        (
            CaliperKind::CylinderToPlane,
            pt_a,
            pt_b,
            axis_dist,
            "Axis to plane".to_string(),
            Some(angle),
            None,
            None,
            Some(wall_clearance),
        )
    } else {
        let (pt_a, pt_b, gap) = surface_closest.unwrap_or_else(|| {
            let signed = cyl.origin.sub(plane.origin).dot(plane.normal);
            let pt_plane = cyl.origin.sub(plane.normal.scale(signed));
            if plane_is_a {
                (pt_plane, cyl.origin, signed.abs())
            } else {
                (cyl.origin, pt_plane, signed.abs())
            }
        });
        (
            CaliperKind::CylinderToPlane,
            pt_a,
            pt_b,
            gap,
            "Surface clearance".to_string(),
            Some(angle),
            None,
            None,
            Some(gap),
        )
    }
}

// ============================================================================
// Dual-BVH Exact Triangle-to-Triangle Minimum Distance Engine
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct LocalBvhNode {
    bounds: Aabb,
    left: u32,
    right: u32,
    is_leaf: bool,
}

struct LocalFaceBvh<'a> {
    tris: &'a [FaceTri],
    order: Vec<usize>,
    nodes: Vec<LocalBvhNode>,
}

impl<'a> LocalFaceBvh<'a> {
    fn build(tris: &'a [FaceTri]) -> Self {
        let n = tris.len();
        let mut order: Vec<usize> = (0..n).collect();
        let mut nodes = Vec::with_capacity(n * 2);
        if n > 0 {
            Self::build_node(tris, &mut order, 0, n, &mut nodes);
        }
        Self { tris, order, nodes }
    }

    fn build_node(
        tris: &[FaceTri],
        order: &mut [usize],
        start: usize,
        end: usize,
        nodes: &mut Vec<LocalBvhNode>,
    ) -> u32 {
        let mut bounds = Aabb::EMPTY;
        let mut centroid_bounds = Aabb::EMPTY;
        for &idx in &order[start..end] {
            let t = &tris[idx];
            bounds.include_aabb(t.bounds);
            let c = t.p[0].add(t.p[1]).add(t.p[2]).scale(1.0 / 3.0);
            centroid_bounds.include_point(c);
        }
        let count = end - start;
        let node_idx = nodes.len() as u32;
        if count <= 4 {
            nodes.push(LocalBvhNode {
                bounds,
                left: start as u32,
                right: count as u32,
                is_leaf: true,
            });
            return node_idx;
        }

        let ext = centroid_bounds.size();
        let split_axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };

        let mid = start + count / 2;
        order[start..end].select_nth_unstable_by(mid - start, |&ia, &ib| {
            let ca = tri_centroid_axis(&tris[ia], split_axis);
            let cb = tri_centroid_axis(&tris[ib], split_axis);
            ca.total_cmp(&cb)
        });

        nodes.push(LocalBvhNode {
            bounds,
            left: 0,
            right: 0,
            is_leaf: false,
        });
        let left = Self::build_node(tris, order, start, mid, nodes);
        let right = Self::build_node(tris, order, mid, end, nodes);
        nodes[node_idx as usize].left = left;
        nodes[node_idx as usize].right = right;
        node_idx
    }
}

#[inline]
fn tri_centroid_axis(t: &FaceTri, axis: usize) -> f32 {
    match axis {
        0 => t.p[0].x + t.p[1].x + t.p[2].x,
        1 => t.p[0].y + t.p[1].y + t.p[2].y,
        _ => t.p[0].z + t.p[1].z + t.p[2].z,
    }
}

#[inline]
fn aabb_aabb_dist_sq(a: &Aabb, b: &Aabb) -> f32 {
    let dx = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(0.0);
    let dy = (a.min.y - b.max.y).max(b.min.y - a.max.y).max(0.0);
    let dz = (a.min.z - b.max.z).max(b.min.z - a.max.z).max(0.0);
    dx * dx + dy * dy + dz * dz
}

/// Computes the exact minimum surface-to-surface distance and nearest point pair `(pa, pb)`
/// between two face triangle sets via dual-BVH branch-and-bound traversal.
fn min_distance_between_face_meshes(tris_a: &[FaceTri], tris_b: &[FaceTri]) -> (Vec3, Vec3, f32) {
    let bvh_a = LocalFaceBvh::build(tris_a);
    let bvh_b = LocalFaceBvh::build(tris_b);

    let mut best_sq = f32::INFINITY;
    let mut best_a = tris_a[0].p[0];
    let mut best_b = tris_b[0].p[0];

    // Stack stores `(node_a, node_b, lower_bound_sq)` with closer pairs explored first.
    let mut stack: Vec<(usize, usize, f32)> = Vec::with_capacity(64);
    let root_lb = aabb_aabb_dist_sq(&bvh_a.nodes[0].bounds, &bvh_b.nodes[0].bounds);
    stack.push((0, 0, root_lb));

    while let Some((ia, ib, lb)) = stack.pop() {
        if lb >= best_sq {
            continue;
        }
        let na = bvh_a.nodes[ia];
        let nb = bvh_b.nodes[ib];
        if na.is_leaf && nb.is_leaf {
            let sa = na.left as usize;
            let ca = na.right as usize;
            let sb = nb.left as usize;
            let cb = nb.right as usize;
            for &ta_i in &bvh_a.order[sa..sa + ca] {
                let ta = &bvh_a.tris[ta_i];
                for &tb_i in &bvh_b.order[sb..sb + cb] {
                    let tb = &bvh_b.tris[tb_i];
                    if aabb_aabb_dist_sq(&ta.bounds, &tb.bounds) >= best_sq {
                        continue;
                    }
                    let (pa, pb, d_sq) = closest_points_tri_tri(ta.p, tb.p);
                    if d_sq < best_sq {
                        best_sq = d_sq;
                        best_a = pa;
                        best_b = pb;
                        if best_sq <= 1e-10 {
                            return (best_a, best_b, 0.0);
                        }
                    }
                }
            }
        } else {
            let split_a =
                nb.is_leaf || (!na.is_leaf && na.bounds.size().len_sq() >= nb.bounds.size().len_sq());
            let (c1, c2) = if split_a {
                let l = na.left as usize;
                let r = na.right as usize;
                (
                    (l, ib, aabb_aabb_dist_sq(&bvh_a.nodes[l].bounds, &nb.bounds)),
                    (r, ib, aabb_aabb_dist_sq(&bvh_a.nodes[r].bounds, &nb.bounds)),
                )
            } else {
                let l = nb.left as usize;
                let r = nb.right as usize;
                (
                    (ia, l, aabb_aabb_dist_sq(&na.bounds, &bvh_b.nodes[l].bounds)),
                    (ia, r, aabb_aabb_dist_sq(&na.bounds, &bvh_b.nodes[r].bounds)),
                )
            };
            // Push farther child first so the closer child is popped first (faster pruning).
            if c1.2 <= c2.2 {
                if c2.2 < best_sq {
                    stack.push(c2);
                }
                if c1.2 < best_sq {
                    stack.push(c1);
                }
            } else {
                if c1.2 < best_sq {
                    stack.push(c1);
                }
                if c2.2 < best_sq {
                    stack.push(c2);
                }
            }
        }
    }

    (best_a, best_b, best_sq.max(0.0).sqrt())
}

/// Exact closest point pair `(pa, pb, dist_sq)` between two 3D triangles.
fn closest_points_tri_tri(a: [Vec3; 3], b: [Vec3; 3]) -> (Vec3, Vec3, f32) {
    // 1. Check strict edge-pierces-triangle intersection (distance = 0).
    for i in 0..3 {
        let j = (i + 1) % 3;
        if let Some(hit) = segment_intersects_triangle(a[i], a[j], b[0], b[1], b[2]) {
            return (hit, hit, 0.0);
        }
        if let Some(hit) = segment_intersects_triangle(b[i], b[j], a[0], a[1], a[2]) {
            return (hit, hit, 0.0);
        }
    }

    let mut best_sq = f32::INFINITY;
    let mut best_a = a[0];
    let mut best_b = b[0];

    // 2. Vertices of A against triangle B.
    for &va in &a {
        let qb = closest_point_on_triangle(va, b[0], b[1], b[2]);
        let d_sq = va.sub(qb).len_sq();
        if d_sq < best_sq {
            best_sq = d_sq;
            best_a = va;
            best_b = qb;
        }
    }

    // 3. Vertices of B against triangle A.
    for &vb in &b {
        let qa = closest_point_on_triangle(vb, a[0], a[1], a[2]);
        let d_sq = qa.sub(vb).len_sq();
        if d_sq < best_sq {
            best_sq = d_sq;
            best_a = qa;
            best_b = vb;
        }
    }

    // 4. All 9 edge-to-edge pairs.
    for i in 0..3 {
        let a0 = a[i];
        let a1 = a[(i + 1) % 3];
        for j in 0..3 {
            let b0 = b[j];
            let b1 = b[(j + 1) % 3];
            let (pa, pb) = closest_points_segment_segment(a0, a1, b0, b1);
            let d_sq = pa.sub(pb).len_sq();
            if d_sq < best_sq {
                best_sq = d_sq;
                best_a = pa;
                best_b = pb;
            }
        }
    }

    (best_a, best_b, best_sq)
}

/// Möller–Trumbore closed segment `[s0, s1]` vs triangle `(a, b, c)` intersection.
fn segment_intersects_triangle(
    s0: Vec3,
    s1: Vec3,
    a: Vec3,
    b: Vec3,
    c: Vec3,
) -> Option<Vec3> {
    let dir = s1.sub(s0);
    let e1 = b.sub(a);
    let e2 = c.sub(a);
    let h = dir.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-8 {
        return None;
    }
    let inv_det = 1.0 / det;
    let s = s0.sub(a);
    let u = inv_det * s.dot(h);
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = inv_det * dir.dot(q);
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = inv_det * e2.dot(q);
    if (-1e-6..=1.0 + 1e-6).contains(&t) {
        Some(s0.add(dir.scale(t.clamp(0.0, 1.0))))
    } else {
        None
    }
}

/// Exact Voronoi-region closest point on triangle `(a, b, c)` to point `p`.
fn closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b.sub(a);
    let ac = c.sub(a);
    let ap = p.sub(a);
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = p.sub(b);
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a.add(ab.scale(v));
    }

    let cp = p.sub(c);
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a.add(ac.scale(w));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denom = (d4 - d3) + (d5 - d6);
        let w = if denom.abs() > 1e-12 {
            (d4 - d3) / denom
        } else {
            0.0
        };
        return b.add(c.sub(b).scale(w));
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a.add(ab.scale(v)).add(ac.scale(w))
}

/// Exact closest point pair between 3D line segments `[p1, q1]` and `[p2, q2]`.
fn closest_points_segment_segment(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    let d1 = q1.sub(p1);
    let d2 = q2.sub(p2);
    let r = p1.sub(p2);
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);

    let (s, t) = if a <= 1e-10 && e <= 1e-10 {
        (0.0, 0.0)
    } else if a <= 1e-10 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-10 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-10 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };

    (p1.add(d1.scale(s)), p2.add(d2.scale(t)))
}

// ============================================================================
// Formatting Helpers (Floating Pill Summary & Coding-Agent 1-Line Snippet)
// ============================================================================

fn format_summary(
    kind: CaliperKind,
    primary_label: &str,
    primary_mm: f32,
    angle_deg: Option<f32>,
    bore_diameters_mm: Option<(f32, f32)>,
    wall_clearance_mm: Option<f32>,
    min_surface_gap_mm: f32,
) -> String {
    match kind {
        CaliperKind::PlaneToPlane => {
            if let Some(ang) = angle_deg {
                if primary_label == "Plane angle" {
                    format!("Plane angle: {ang:.1}° · gap {min_surface_gap_mm:.3} mm")
                } else {
                    format!("{primary_label}: {primary_mm:.3} mm ({ang:.1}°)")
                }
            } else {
                format!("{primary_label}: {primary_mm:.3} mm")
            }
        }
        CaliperKind::CylinderToCylinder => {
            let mut parts = vec![format!("{primary_label}: {primary_mm:.3} mm")];
            if let Some((da, db)) = bore_diameters_mm {
                parts.push(format!("Ø{da:.2} / Ø{db:.2} mm"));
            }
            if let Some(w) = wall_clearance_mm {
                if primary_mm < 0.02 {
                    parts.push(format!("gap {min_surface_gap_mm:.3} mm"));
                } else {
                    parts.push(format!("wall {w:.2} mm"));
                }
            }
            parts.join(" · ")
        }
        CaliperKind::CylinderToPlane => {
            if let Some(w) = wall_clearance_mm {
                format!("{primary_label}: {primary_mm:.3} mm · wall clearance {w:.3} mm")
            } else {
                format!("{primary_label}: {primary_mm:.3} mm")
            }
        }
        CaliperKind::SurfaceToSurface => {
            format!("{primary_label}: {primary_mm:.3} mm")
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn format_agent_snippet(
    face_a: &str,
    face_b: &str,
    primary_label: &str,
    primary_mm: f32,
    delta_xyz_mm: [f32; 3],
    angle_deg: Option<f32>,
    coaxiality_mm: Option<f32>,
    bore_diameters_mm: Option<(f32, f32)>,
    wall_clearance_mm: Option<f32>,
    min_surface_gap_mm: f32,
) -> String {
    let mut extras = vec![format!(
        "dXYZ=[{:.3}, {:.3}, {:.3}] mm",
        delta_xyz_mm[0], delta_xyz_mm[1], delta_xyz_mm[2]
    )];
    if let Some(ang) = angle_deg {
        extras.push(format!("angle={ang:.1}°"));
    }
    if let Some(coax) = coaxiality_mm {
        extras.push(format!("coaxiality={coax:.3} mm"));
    }
    if let Some((da, db)) = bore_diameters_mm {
        extras.push(format!("bores=Ø{da:.2}/Ø{db:.2} mm"));
    }
    if let Some(w) = wall_clearance_mm {
        extras.push(format!("wall_clearance={w:.3} mm"));
    }
    extras.push(format!("min_gap={min_surface_gap_mm:.3} mm"));
    format!(
        "caliper({face_a} <-> {face_b}): {primary_label} = {primary_mm:.3} mm ({})",
        extras.join(", ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closest_points_on_skew_and_crossing_triangles_are_exact() {
        // Skew orthogonal lines: (0, y, 32) and (-27, 0, z) -> exact distance 27.0 mm
        let (pa, pb) = closest_points_lines(
            Vec3::new(0.0, 5.0, 32.0),
            Vec3::Y,
            Vec3::new(-27.0, 0.0, 4.0),
            Vec3::Z,
        );
        assert!((pa.x - 0.0).abs() < 1e-5 && (pa.y - 0.0).abs() < 1e-5 && (pa.z - 32.0).abs() < 1e-5);
        assert!((pb.x + 27.0).abs() < 1e-5 && (pb.y - 0.0).abs() < 1e-5 && (pb.z - 32.0).abs() < 1e-5);

        // Two triangles whose closest pair lies on interior edges (not vertices!):
        // Tri A in Z=0 from (-10, 0, 0)-(10, 0, 0)-(0, -10, 0)
        // Tri B in Z=5 from (0, -10, 5)-(0, 10, 5)-(10, 0, 5)
        // Closest pair is (0, 0, 0) <-> (0, 0, 5), exact distance 5.0 mm!
        let a = [
            Vec3::new(-10.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, -10.0, 0.0),
        ];
        let b = [
            Vec3::new(0.0, -10.0, 5.0),
            Vec3::new(0.0, 10.0, 5.0),
            Vec3::new(10.0, 0.0, 5.0),
        ];
        let (ta, tb, d_sq) = closest_points_tri_tri(a, b);
        assert!((d_sq.sqrt() - 5.0).abs() < 1e-5, "got {}", d_sq.sqrt());
        assert!((ta.z - 0.0).abs() < 1e-5 && (tb.z - 5.0).abs() < 1e-5);
    }

    #[test]
    fn cylinder_axis_recovery_without_metadata_axis() {
        let mut tris = Vec::new();
        let center = Vec3::new(12.5, -7.25, 0.0);
        let r = 4.5f32;
        let segs = 24usize;
        for i in 0..segs {
            let a0 = (i as f32 / segs as f32) * std::f32::consts::TAU;
            let a1 = ((i + 1) as f32 / segs as f32) * std::f32::consts::TAU;
            let n0 = Vec3::new(a0.cos(), a0.sin(), 0.0);
            let n1 = Vec3::new(a1.cos(), a1.sin(), 0.0);
            let p00 = center.add(n0.scale(r));
            let p10 = center.add(n1.scale(r));
            let p11 = p10.add(Vec3::new(0.0, 0.0, 10.0));
            let p01 = p00.add(Vec3::new(0.0, 0.0, 10.0));
            let mut b = Aabb::EMPTY;
            b.include_point(p00);
            b.include_point(p10);
            b.include_point(p11);
            tris.push(FaceTri {
                p: [p00, p10, p11],
                n: [n0, n1, n1],
                geo_n: p10.sub(p00).cross(p11.sub(p00)).normalize(),
                area: 1.0,
                bounds: b,
            });
            let mut b2 = Aabb::EMPTY;
            b2.include_point(p00);
            b2.include_point(p11);
            b2.include_point(p01);
            tris.push(FaceTri {
                p: [p00, p11, p01],
                n: [n0, n1, n0],
                geo_n: p11.sub(p00).cross(p01.sub(p00)).normalize(),
                area: 1.0,
                bounds: b2,
            });
        }

        let axis = infer_cylinder_axis_from_normals(&tris).expect("axis recovered");
        assert!(axis.dot(Vec3::Z).abs() > 0.9999, "axis={axis:?}");
        let (u, v) = ortho_basis(axis);
        let (cx, cy) = fit_cylinder_center_2d(&tris, axis, u, v, true).expect("center fit");
        let recovered = u.scale(cx).add(v.scale(cy));
        assert!((recovered.x - center.x).abs() < 1e-4, "recovered={recovered:?}");
        assert!((recovered.y - center.y).abs() < 1e-4, "recovered={recovered:?}");
    }
}
