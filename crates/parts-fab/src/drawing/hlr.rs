//! Project mesh edges, classify visibility with BVH rays and render orthographic and isometric views.

use super::bores::{AxisDir, DetectedBore};
use super::layout::RectMm;
use super::pdf::{
    PT_PER_MM, pdf_line_mm, pdf_rect_fill_mm, pdf_rect_stroke_mm, pdf_text_centered_mm,
    pdf_text_mm, set_fill_rgb,
};
use super::{
    DrawingPaperSize, FILL_HEADER, FILL_ISO_BG, INK_BORDER_THIN, INK_CENTERLINE, INK_HIDDEN,
    INK_MUTED, INK_PRIMARY,
};
use parts_geom::{Aabb, MeshBvh, SceneMesh, Vec3};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

#[derive(Debug, Clone, Copy)]
pub(super) enum ViewProjection {
    FrontXZ,
    TopXY { flip_y: bool },
    SideYZ { look_from_pos_x: bool },
    Isometric,
}

impl ViewProjection {
    /// Unit vector pointing from object toward the orthographic camera.
    fn to_camera(self) -> Vec3 {
        match self {
            Self::FrontXZ => Vec3::new(0.0, -1.0, 0.0),
            Self::TopXY { .. } => Vec3::new(0.0, 0.0, 1.0),
            Self::SideYZ { look_from_pos_x } => {
                if look_from_pos_x {
                    Vec3::new(1.0, 0.0, 0.0)
                } else {
                    Vec3::new(-1.0, 0.0, 0.0)
                }
            }
            Self::Isometric => Vec3::new(1.0, -1.0, 1.0).normalize(),
        }
    }

    /// Project a 3D world point (mm) into local view `(u, v)` coordinates (mm relative to `bounds.min`).
    pub(super) fn project_local(self, p: Vec3, bounds: Aabb) -> [f64; 2] {
        match self {
            Self::FrontXZ => [(p.x - bounds.min.x) as f64, (p.z - bounds.min.z) as f64],
            Self::TopXY { flip_y } => {
                let u = (p.x - bounds.min.x) as f64;
                let v = if flip_y {
                    (bounds.max.y - p.y) as f64
                } else {
                    (p.y - bounds.min.y) as f64
                };
                [u, v]
            }
            Self::SideYZ { look_from_pos_x } => {
                let u = if look_from_pos_x {
                    (p.y - bounds.min.y) as f64
                } else {
                    (bounds.max.y - p.y) as f64
                };
                let v = (p.z - bounds.min.z) as f64;
                [u, v]
            }
            Self::Isometric => {
                let c = bounds.center();
                let q = p.sub(c);
                let (r, u) = iso_basis();
                [q.dot(r) as f64, q.dot(u) as f64]
            }
        }
    }
}

/// Orthonormal `(right, up)` basis for classic ISO/ASME isometric projection looking from `(+1, -1, +1)`.
fn iso_basis() -> (Vec3, Vec3) {
    let to_cam = Vec3::new(1.0, -1.0, 1.0).normalize();
    let view_dir = to_cam.scale(-1.0);
    let right = view_dir.cross(Vec3::Z).normalize();
    let up = right.cross(view_dir).normalize();
    (right, up)
}

#[derive(Debug, Clone, Copy)]
struct TriIncident {
    normal: Vec3,
    part_id: u32,
}

#[derive(Debug, Clone)]
struct SharedEdge {
    a: Vec3,
    b: Vec3,
    incidents: Vec<TriIncident>,
}

pub(super) struct TriEdgeMap {
    shared_edges: Vec<SharedEdge>,
}

type QuantPt3 = (i32, i32, i32);
type EdgeKey3 = (QuantPt3, QuantPt3);
type EdgeKey2 = ((i32, i32), (i32, i32));

#[inline]
fn quant_pt3(p: Vec3) -> QuantPt3 {
    (
        (p.x * 100.0).round() as i32,
        (p.y * 100.0).round() as i32,
        (p.z * 100.0).round() as i32,
    )
}

#[inline]
fn canon_edge_key(a: Vec3, b: Vec3) -> EdgeKey3 {
    let qa = quant_pt3(a);
    let qb = quant_pt3(b);
    if qa <= qb { (qa, qb) } else { (qb, qa) }
}

pub(super) fn build_tri_edge_map(mesh: &SceneMesh) -> TriEdgeMap {
    let mut map: HashMap<EdgeKey3, usize> = HashMap::with_capacity(mesh.indices.len() / 2);
    let mut shared_edges: Vec<SharedEdge> = Vec::with_capacity(mesh.indices.len() / 2);

    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let p0 = Vec3::from_array(v0.pos);
        let p1 = Vec3::from_array(v1.pos);
        let p2 = Vec3::from_array(v2.pos);
        let cross = p1.sub(p0).cross(p2.sub(p0));
        let len = cross.len();
        if len < 1e-7 {
            continue;
        }
        let normal = cross.scale(1.0 / len);
        let inc = TriIncident {
            normal,
            part_id: v0.part_id,
        };

        for (pa, pb) in [(p0, p1), (p1, p2), (p2, p0)] {
            let key = canon_edge_key(pa, pb);
            if key.0 == key.1 {
                continue;
            }
            if let Some(&idx) = map.get(&key) {
                shared_edges[idx].incidents.push(inc);
            } else {
                let idx = shared_edges.len();
                map.insert(key, idx);
                shared_edges.push(SharedEdge {
                    a: pa,
                    b: pb,
                    incidents: vec![inc],
                });
            }
        }
    }

    TriEdgeMap { shared_edges }
}

#[derive(Debug, Clone, Copy)]
struct Seg2 {
    a: [f64; 2],
    b: [f64; 2],
}

pub(super) struct HlrResult {
    visible: Vec<Seg2>,
    hidden: Vec<Seg2>,
}

impl HlrResult {
    pub(super) fn visible_count(&self) -> usize {
        self.visible.len()
    }

    pub(super) fn hidden_count(&self) -> usize {
        self.hidden.len()
    }
}

pub(super) fn compute_view_hlr(
    mesh: &SceneMesh,
    bvh: &MeshBvh,
    edge_map: &TriEdgeMap,
    proj: ViewProjection,
    bounds: Aabb,
    include_hidden: bool,
) -> HlrResult {
    let to_cam = proj.to_camera();
    let max_ray_t = (bounds.size().len() * 2.5).max(50.0);

    // 1. Gather unique 3D candidate feature edges (`mesh.edges`) + view-dependent silhouette edges
    let mut seen_3d: HashSet<EdgeKey3> = HashSet::with_capacity(mesh.edges.len() + 512);
    let mut candidates: Vec<(Vec3, Vec3)> = Vec::with_capacity(mesh.edges.len() + 512);

    for e in &mesh.edges {
        let a = Vec3::from_array(e.a);
        let b = Vec3::from_array(e.b);
        let key = canon_edge_key(a, b);
        if key.0 != key.1 && seen_3d.insert(key) {
            candidates.push((a, b));
        }
    }

    let fallback_sharp = mesh.edges.is_empty();
    for se in &edge_map.shared_edges {
        let mut is_silhouette = false;
        let mut is_sharp = fallback_sharp && se.incidents.len() == 1;
        for i in 0..se.incidents.len() {
            for j in (i + 1)..se.incidents.len() {
                if se.incidents[i].part_id != se.incidents[j].part_id {
                    continue;
                }
                let d0 = se.incidents[i].normal.dot(to_cam);
                let d1 = se.incidents[j].normal.dot(to_cam);
                if (d0 > 1e-3 && d1 < -1e-3) || (d0 < -1e-3 && d1 > 1e-3) {
                    is_silhouette = true;
                    break;
                }
                if fallback_sharp && se.incidents[i].normal.dot(se.incidents[j].normal) < 0.85 {
                    is_sharp = true;
                }
            }
            if is_silhouette {
                break;
            }
        }
        if is_silhouette || is_sharp {
            let key = canon_edge_key(se.a, se.b);
            if key.0 != key.1 && seen_3d.insert(key) {
                candidates.push((se.a, se.b));
            }
        }
    }

    // 2. Raycast candidate edges against `MeshBvh`, subdividing long edges & merging co-linear runs
    let mut raw_visible: Vec<Seg2> = Vec::with_capacity(candidates.len());
    let mut raw_hidden: Vec<Seg2> = Vec::with_capacity(candidates.len() / 2);

    for (a3, b3) in candidates {
        let a2 = proj.project_local(a3, bounds);
        let b2 = proj.project_local(b3, bounds);
        let len2 = (b2[0] - a2[0]).hypot(b2[1] - a2[1]);
        if len2 < 0.05 {
            continue;
        }

        let len3 = b3.sub(a3).len();
        if len3 <= 4.0 {
            // Test quarter-points and midpoint for short edges (e.g. tessellated bore arcs)
            let v1 = is_point_visible(bvh, lerp3(a3, b3, 0.25), to_cam, max_ray_t);
            let v2 = is_point_visible(bvh, lerp3(a3, b3, 0.50), to_cam, max_ray_t);
            let v3 = is_point_visible(bvh, lerp3(a3, b3, 0.75), to_cam, max_ray_t);
            if v1 && v2 && v3 {
                raw_visible.push(Seg2 { a: a2, b: b2 });
            } else if !v1 && !v2 && !v3 {
                if include_hidden {
                    raw_hidden.push(Seg2 { a: a2, b: b2 });
                }
            } else {
                // Split cleanly at midpoint when crossing an occlusion boundary
                let mid2 = [0.5 * (a2[0] + b2[0]), 0.5 * (a2[1] + b2[1])];
                if v1 {
                    raw_visible.push(Seg2 { a: a2, b: mid2 });
                } else if include_hidden {
                    raw_hidden.push(Seg2 { a: a2, b: mid2 });
                }
                if v3 {
                    raw_visible.push(Seg2 { a: mid2, b: b2 });
                } else if include_hidden {
                    raw_hidden.push(Seg2 { a: mid2, b: b2 });
                }
            }
        } else {
            // Subdivide longer edges for accurate partial-occlusion splitting, then merge runs
            let steps = ((len3 / 3.2).ceil() as usize).clamp(3, 14);
            let mut run_start = 0usize;
            let mut run_vis =
                is_point_visible(bvh, lerp3(a3, b3, 0.5 / steps as f32), to_cam, max_ray_t);

            for i in 1..steps {
                let t_mid = (i as f32 + 0.5) / steps as f32;
                let vis = is_point_visible(bvh, lerp3(a3, b3, t_mid), to_cam, max_ray_t);
                if vis != run_vis {
                    let s0 = lerp2(a2, b2, run_start as f64 / steps as f64);
                    let s1 = lerp2(a2, b2, i as f64 / steps as f64);
                    if run_vis {
                        raw_visible.push(Seg2 { a: s0, b: s1 });
                    } else if include_hidden {
                        raw_hidden.push(Seg2 { a: s0, b: s1 });
                    }
                    run_start = i;
                    run_vis = vis;
                }
            }
            let s0 = lerp2(a2, b2, run_start as f64 / steps as f64);
            if run_vis {
                raw_visible.push(Seg2 { a: s0, b: b2 });
            } else if include_hidden {
                raw_hidden.push(Seg2 { a: s0, b: b2 });
            }
        }
    }

    // 3. Deduplicate projected 2D edges with visible edges strictly dominating hidden edges
    let quant2 = |p: [f64; 2]| -> (i32, i32) {
        ((p[0] * 10.0).round() as i32, (p[1] * 10.0).round() as i32)
    };
    let key2 = |seg: Seg2| -> EdgeKey2 {
        let qa = quant2(seg.a);
        let qb = quant2(seg.b);
        if qa <= qb { (qa, qb) } else { (qb, qa) }
    };

    let mut seen_vis: HashSet<EdgeKey2> = HashSet::with_capacity(raw_visible.len());
    let mut visible: Vec<Seg2> = Vec::with_capacity(raw_visible.len());
    for seg in raw_visible {
        let k = key2(seg);
        if k.0 != k.1 && seen_vis.insert(k) {
            visible.push(seg);
        }
    }

    let mut seen_hid: HashSet<EdgeKey2> = HashSet::with_capacity(raw_hidden.len());
    let mut hidden: Vec<Seg2> = Vec::with_capacity(raw_hidden.len());
    for seg in raw_hidden {
        let k = key2(seg);
        if k.0 != k.1 && !seen_vis.contains(&k) && seen_hid.insert(k) {
            hidden.push(seg);
        }
    }

    HlrResult { visible, hidden }
}

#[inline]
fn is_point_visible(bvh: &MeshBvh, p: Vec3, to_cam: Vec3, max_t: f32) -> bool {
    let origin = p.add(to_cam.scale(0.14));
    bvh.ray_cast(origin, to_cam, 0.0, max_t).is_none()
}

#[inline]
fn lerp3(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    Vec3::new(
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t,
    )
}

#[inline]
fn lerp2(a: [f64; 2], b: [f64; 2], t: f64) -> [f64; 2] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

#[allow(clippy::too_many_arguments)]
pub(super) fn render_ortho_view(
    buf: &mut String,
    hlr: &HlrResult,
    rect: RectMm,
    scale: f64,
    bores: &[DetectedBore],
    proj: ViewProjection,
    bounds: Aabb,
    caption: &str,
    caption_below_mm: f64,
    paper: DrawingPaperSize,
) {
    let to_sheet = |p: [f64; 2]| -> [f64; 2] { [rect.x + p[0] * scale, rect.y + p[1] * scale] };

    // 1. Hidden internal bore/pocket edges (ISO dashed `[3 2] 0 d`, 0.24 pt, #6b7585)
    if !hlr.hidden.is_empty() {
        let _ = writeln!(
            buf,
            "q [3 2] 0 d 0.24 w {:.3} {:.3} {:.3} RG",
            INK_HIDDEN[0], INK_HIDDEN[1], INK_HIDDEN[2]
        );
        for seg in &hlr.hidden {
            let a = to_sheet(seg.a);
            let b = to_sheet(seg.b);
            let _ = writeln!(
                buf,
                "{:.2} {:.2} m {:.2} {:.2} l S",
                a[0] * PT_PER_MM,
                a[1] * PT_PER_MM,
                b[0] * PT_PER_MM,
                b[1] * PT_PER_MM
            );
        }
        buf.push_str("Q\n");
    }

    // 2. Bore centerlines & crosshairs (thin chain-dash `[6 2 1.5 2] 0 d`, 0.22 pt, #2864a8)
    draw_view_bore_centerlines(buf, bores, proj, bounds, rect, scale);

    // 3. Visible solid feature & silhouette edges (0.50 pt, #10141c)
    if !hlr.visible.is_empty() {
        let _ = writeln!(
            buf,
            "q 1 J 1 j 0.50 w {:.3} {:.3} {:.3} RG",
            INK_PRIMARY[0], INK_PRIMARY[1], INK_PRIMARY[2]
        );
        for seg in &hlr.visible {
            let a = to_sheet(seg.a);
            let b = to_sheet(seg.b);
            let _ = writeln!(
                buf,
                "{:.2} {:.2} m {:.2} {:.2} l S",
                a[0] * PT_PER_MM,
                a[1] * PT_PER_MM,
                b[0] * PT_PER_MM,
                b[1] * PT_PER_MM
            );
        }
        buf.push_str("Q\n");
    }

    // 4. Center the caption below its view.
    let cap_size = if matches!(paper, DrawingPaperSize::A3Landscape) {
        6.8
    } else {
        5.8
    };
    set_fill_rgb(buf, INK_MUTED);
    pdf_text_centered_mm(
        buf,
        "F2",
        cap_size,
        rect.x + rect.w * 0.5,
        rect.y - caption_below_mm,
        caption,
    );
}

fn draw_view_bore_centerlines(
    buf: &mut String,
    bores: &[DetectedBore],
    proj: ViewProjection,
    bounds: Aabb,
    rect: RectMm,
    scale: f64,
) {
    if bores.is_empty() {
        return;
    }

    let mut drawn_axes: HashSet<(i32, i32, i32, i32)> = HashSet::new();
    let _ = writeln!(
        buf,
        "q [6 2 1.5 2] 0 d 0.22 w {:.3} {:.3} {:.3} RG",
        INK_CENTERLINE[0], INK_CENTERLINE[1], INK_CENTERLINE[2]
    );

    let view_normal_axis = match proj {
        ViewProjection::FrontXZ => AxisDir::Y,
        ViewProjection::TopXY { .. } => AxisDir::Z,
        ViewProjection::SideYZ { .. } => AxisDir::X,
        ViewProjection::Isometric => return,
    };

    for bore in bores {
        let a_vec = bore.axis.unit();
        if bore.axis == view_normal_axis {
            // Circular bore in this view: draw + crosshair extending 2.0 mm past bore radius
            let c_loc = proj.project_local(bore.center, bounds);
            let cx = rect.x + c_loc[0] * scale;
            let cy = rect.y + c_loc[1] * scale;
            let arm = bore.radius_mm as f64 * scale + 2.0;
            let key = (
                (cx * 5.0).round() as i32,
                (cy * 5.0).round() as i32,
                1,
                (arm * 5.0).round() as i32,
            );
            if drawn_axes.insert(key) {
                let _ = writeln!(
                    buf,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    (cx - arm) * PT_PER_MM,
                    cy * PT_PER_MM,
                    (cx + arm) * PT_PER_MM,
                    cy * PT_PER_MM
                );
                let _ = writeln!(
                    buf,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    cx * PT_PER_MM,
                    (cy - arm) * PT_PER_MM,
                    cx * PT_PER_MM,
                    (cy + arm) * PT_PER_MM
                );
            }
        } else {
            // Side profile of bore: draw axial centerline extending 1.8 mm past bore ends
            let (e1, e2) = bore.axis.ortho_basis();
            let base = e1
                .scale(bore.center.dot(e1))
                .add(e2.scale(bore.center.dot(e2)));
            let p0 = base.add(a_vec.scale(bore.axial_min));
            let p1 = base.add(a_vec.scale(bore.axial_max));
            let q0 = proj.project_local(p0, bounds);
            let q1 = proj.project_local(p1, bounds);
            let x0 = rect.x + q0[0] * scale;
            let y0 = rect.y + q0[1] * scale;
            let x1 = rect.x + q1[0] * scale;
            let y1 = rect.y + q1[1] * scale;
            let dx = x1 - x0;
            let dy = y1 - y0;
            let len = dx.hypot(dy);
            if len < 0.5 {
                continue;
            }
            let ext = 1.8;
            let ux = dx / len * ext;
            let uy = dy / len * ext;
            let key = (
                ((x0 + x1) * 2.5).round() as i32,
                ((y0 + y1) * 2.5).round() as i32,
                (dx.abs() > dy.abs()) as i32,
                (len * 2.0).round() as i32,
            );
            if drawn_axes.insert(key) {
                let _ = writeln!(
                    buf,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    (x0 - ux) * PT_PER_MM,
                    (y0 - uy) * PT_PER_MM,
                    (x1 + ux) * PT_PER_MM,
                    (y1 + uy) * PT_PER_MM
                );
            }
        }
    }

    buf.push_str("Q\n");
}

pub(super) fn render_isometric_view(
    buf: &mut String,
    mesh: &SceneMesh,
    bvh: &MeshBvh,
    edge_map: &TriEdgeMap,
    bounds: Aabb,
    rect: RectMm,
    paper: DrawingPaperSize,
) -> usize {
    // Crisp viewport card frame in upper-right quadrant
    pdf_rect_fill_mm(buf, rect.x, rect.y, rect.w, rect.h, FILL_ISO_BG);
    pdf_rect_stroke_mm(buf, rect.x, rect.y, rect.w, rect.h, 0.45, INK_BORDER_THIN);

    let hdr_h = if matches!(paper, DrawingPaperSize::A3Landscape) {
        6.0
    } else {
        5.0
    };
    pdf_rect_fill_mm(buf, rect.x, rect.y1() - hdr_h, rect.w, hdr_h, FILL_HEADER);
    pdf_line_mm(
        buf,
        rect.x,
        rect.y1() - hdr_h,
        rect.x1(),
        rect.y1() - hdr_h,
        0.35,
        INK_BORDER_THIN,
    );
    set_fill_rgb(buf, INK_PRIMARY);
    let title_sz = if matches!(paper, DrawingPaperSize::A3Landscape) {
        6.8
    } else {
        5.8
    };
    pdf_text_mm(
        buf,
        "F2",
        title_sz,
        rect.x + 3.0,
        rect.y1() - hdr_h + 1.6,
        "ISOMETRIC VIEW (NTS)",
    );

    let iso_hlr = compute_view_hlr(
        mesh,
        bvh,
        edge_map,
        ViewProjection::Isometric,
        bounds,
        false,
    );

    // Compute exact projected isometric bounding box across all mesh vertices
    let (iso_r, iso_u) = iso_basis();
    let to_cam = ViewProjection::Isometric.to_camera();
    let center = bounds.center();
    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;

    for v in &mesh.vertices {
        let q = Vec3::from_array(v.pos).sub(center);
        let pu = q.dot(iso_r) as f64;
        let pv = q.dot(iso_u) as f64;
        min_u = min_u.min(pu);
        max_u = max_u.max(pu);
        min_v = min_v.min(pv);
        max_v = max_v.max(pv);
    }

    if !min_u.is_finite() {
        return 0;
    }

    let pad = 6.0;
    let draw_w = (rect.w - 2.0 * pad).max(10.0);
    let draw_h = (rect.h - hdr_h - 2.0 * pad).max(10.0);
    let span_u = (max_u - min_u).max(1.0);
    let span_v = (max_v - min_v).max(1.0);
    let iso_scale = (draw_w / span_u).min(draw_h / span_v);
    let off_x = rect.x + pad + (draw_w - span_u * iso_scale) * 0.5;
    let off_y = rect.y + pad + (draw_h - span_v * iso_scale) * 0.5;

    let to_sheet = |p: [f64; 2]| -> [f64; 2] {
        [
            off_x + (p[0] - min_u) * iso_scale,
            off_y + (p[1] - min_v) * iso_scale,
        ]
    };

    // Clip to isometric canvas interior
    let _ = writeln!(
        buf,
        "q {:.2} {:.2} {:.2} {:.2} re W n",
        (rect.x + 0.5) * PT_PER_MM,
        (rect.y + 0.5) * PT_PER_MM,
        (rect.w - 1.0) * PT_PER_MM,
        (rect.h - hdr_h - 0.5) * PT_PER_MM
    );

    // 1. Subtle painter's-algorithm shaded front-facing surfaces (clean CAD illustration tone)
    let light_dir = Vec3::new(0.45, -0.55, 0.70).normalize();
    let mut shaded_tris: Vec<(f32, [[f64; 2]; 3], [f64; 3])> = Vec::new();
    let tri_count = mesh.indices.len() / 3;
    if tri_count <= 24_000 {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let v0 = mesh.vertices[tri[0] as usize];
            let v1 = mesh.vertices[tri[1] as usize];
            let v2 = mesh.vertices[tri[2] as usize];
            let p0 = Vec3::from_array(v0.pos);
            let p1 = Vec3::from_array(v1.pos);
            let p2 = Vec3::from_array(v2.pos);
            let cross = p1.sub(p0).cross(p2.sub(p0));
            let len = cross.len();
            if len < 1e-7 {
                continue;
            }
            let n = cross.scale(1.0 / len);
            if n.dot(to_cam) <= 0.01 {
                continue;
            }
            let q0 = p0.sub(center);
            let q1 = p1.sub(center);
            let q2 = p2.sub(center);
            let s0 = to_sheet([q0.dot(iso_r) as f64, q0.dot(iso_u) as f64]);
            let s1 = to_sheet([q1.dot(iso_r) as f64, q1.dot(iso_u) as f64]);
            let s2 = to_sheet([q2.dot(iso_r) as f64, q2.dot(iso_u) as f64]);
            let area2 =
                ((s1[0] - s0[0]) * (s2[1] - s0[1]) - (s2[0] - s0[0]) * (s1[1] - s0[1])).abs();
            if area2 < 0.04 {
                continue;
            }
            let depth = p0.add(p1).add(p2).scale(1.0 / 3.0).dot(to_cam);
            let ndl = n.dot(light_dir).clamp(0.0, 1.0) as f64;
            // Desaturate part color toward clean light technical blueprint paper tone
            let tint_mix = 0.22;
            let shade = 0.78 + 0.19 * ndl;
            let base_r = (1.0 - tint_mix) + tint_mix * v0.color[0] as f64;
            let base_g = (1.0 - tint_mix) + tint_mix * v0.color[1] as f64;
            let base_b = (1.0 - tint_mix) + tint_mix * v0.color[2] as f64;
            let rgb = [
                (base_r * shade).clamp(0.55, 0.98),
                (base_g * shade).clamp(0.55, 0.98),
                (base_b * shade).clamp(0.58, 0.99),
            ];
            shaded_tris.push((depth, [s0, s1, s2], rgb));
        }

        // Back-to-front depth sort
        shaded_tris.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut last_rgb = [-1.0_f64; 3];
        for (_, pts, rgb) in &shaded_tris {
            if (rgb[0] - last_rgb[0]).abs() > 0.008
                || (rgb[1] - last_rgb[1]).abs() > 0.008
                || (rgb[2] - last_rgb[2]).abs() > 0.008
            {
                let _ = writeln!(buf, "{:.3} {:.3} {:.3} rg", rgb[0], rgb[1], rgb[2]);
                last_rgb = *rgb;
            }
            let _ = writeln!(
                buf,
                "{:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l f",
                pts[0][0] * PT_PER_MM,
                pts[0][1] * PT_PER_MM,
                pts[1][0] * PT_PER_MM,
                pts[1][1] * PT_PER_MM,
                pts[2][0] * PT_PER_MM,
                pts[2][1] * PT_PER_MM
            );
        }
    }

    // 2. Crisp HLR visible feature & silhouette wireframe on top
    if !iso_hlr.visible.is_empty() {
        let _ = writeln!(
            buf,
            "1 J 1 j 0.42 w {:.3} {:.3} {:.3} RG",
            INK_PRIMARY[0], INK_PRIMARY[1], INK_PRIMARY[2]
        );
        for seg in &iso_hlr.visible {
            let a = to_sheet(seg.a);
            let b = to_sheet(seg.b);
            let _ = writeln!(
                buf,
                "{:.2} {:.2} m {:.2} {:.2} l S",
                a[0] * PT_PER_MM,
                a[1] * PT_PER_MM,
                b[0] * PT_PER_MM,
                b[1] * PT_PER_MM
            );
        }
    }

    // 3. Compact XYZ orientation triad in bottom-left of isometric frame
    let tx = rect.x + 8.5;
    let ty = rect.y + 8.0;
    let axis_len = 5.5;
    let axes = [
        (Vec3::X, [0.75, 0.18, 0.18], "X"),
        (Vec3::Y, [0.16, 0.56, 0.24], "Y"),
        (Vec3::Z, [0.16, 0.36, 0.72], "Z"),
    ];
    for (dir, rgb, lbl) in axes {
        let ex = tx + dir.dot(iso_r) as f64 * axis_len;
        let ey = ty + dir.dot(iso_u) as f64 * axis_len;
        pdf_line_mm(buf, tx, ty, ex, ey, 0.55, rgb);
        set_fill_rgb(buf, rgb);
        pdf_text_mm(
            buf,
            "F2",
            5.0,
            ex + dir.dot(iso_r) as f64 * 1.6 - 0.8,
            ey + dir.dot(iso_u) as f64 * 1.6 - 0.8,
            lbl,
        );
    }

    buf.push_str("Q\n");
    iso_hlr.visible.len()
}
