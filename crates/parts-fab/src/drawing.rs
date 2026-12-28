//! Pure-Rust ISO 128 / ASME Y14.5 2D Dimensioned Engineering Shop Drawing PDF Generator.
//!
//! Generates crisp, print-ready `%PDF-1.4` multi-view engineering blueprints offline with:
//! - Standard A3 (`420 x 297 mm`) and A4 (`297 x 210 mm`) landscape sheets with double borders,
//!   ISO 5457 alphanumeric zone grids (`1..6`, `A..D`), and centering fold ticks
//! - Automatic ISO 5455 standard scale selection (`2:1`, `1:1`, `1:2`, `1:5`, `1:10`, ...)
//! - Strictly aligned orthographic views (Front `XZ`, Top `XY`, Right/Left `YZ`) supporting both
//!   ASME Y14.5 Third-Angle and ISO 128 First-Angle projections, plus a shaded Isometric 3D view
//! - Real Hidden-Line Removal (HLR) via [`parts_geom::MeshBvh`] raycasting distinguishing solid
//!   visible feature/silhouette edges from ISO dashed hidden internal edges
//! - Automatic overall linear dimension chains (`W`, `H`, `D`), grouped cylindrical bore callouts
//!   with ISO 286 fit tolerances (`H7/g6`, etc.), chain-dash centerlines, GD&T datum triangles
//!   (`A`, `B`), and vector feature control frames
//! - Compact BOM table and classic ISO 7200 / ASME Y14.1 title block with vector projection cone

use crate::FabReport;
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, SurfaceKind, Vec3};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

/// Exact typographical PostScript points per millimeter (`72 / 25.4`).
const PT_PER_MM: f64 = 72.0 / 25.4;

/// Exact 4-segment cubic Bezier circle constant `4/3 * (sqrt(2) - 1)`.
const BEZIER_CIRCLE_KAPPA: f64 = 0.552_284_749_8;

// Engineering ink palette (high-contrast print-ready RGB)
const INK_PRIMARY: [f64; 3] = [0.063, 0.078, 0.110]; // #10141c visible object lines & heavy borders
const INK_BORDER_THIN: [f64; 3] = [0.220, 0.260, 0.330];
const INK_HIDDEN: [f64; 3] = [0.420, 0.459, 0.522]; // #6b7585 ISO dashed hidden lines
const INK_CENTERLINE: [f64; 3] = [0.157, 0.392, 0.659]; // #2864a8 bore & symmetry centerlines
const INK_DIM: [f64; 3] = [0.120, 0.160, 0.225]; // dimension lines & callout leaders
const INK_MUTED: [f64; 3] = [0.340, 0.390, 0.465]; // field captions & zone letters
const FILL_HEADER: [f64; 3] = [0.925, 0.942, 0.965];
const FILL_STRIPE: [f64; 3] = [0.968, 0.975, 0.985];
const FILL_ISO_BG: [f64; 3] = [0.988, 0.992, 0.997];

/// Engineering sheet paper size (landscape).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum DrawingPaperSize {
    /// ISO A3 Landscape (`420 x 297 mm`) — spacious classic shop blueprint.
    #[default]
    A3Landscape,
    /// ISO A4 Landscape (`297 x 210 mm`) — compact desktop/shop binder sheet.
    A4Landscape,
}

impl DrawingPaperSize {
    /// Return `(width_mm, height_mm)` for this sheet size.
    pub const fn dimensions_mm(self) -> (f64, f64) {
        match self {
            Self::A3Landscape => (420.0, 297.0),
            Self::A4Landscape => (297.0, 210.0),
        }
    }

    /// Short ISO sheet code (`"A3"` or `"A4"`).
    pub const fn code(self) -> &'static str {
        match self {
            Self::A3Landscape => "A3",
            Self::A4Landscape => "A4",
        }
    }
}

/// Orthographic multi-view projection convention.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ProjectionAngle {
    /// ASME Y14.5 Third-Angle Projection: Top above Front, Right beside Front.
    #[default]
    ThirdAngle,
    /// ISO 128 First-Angle Projection: Top below Front, Left beside Front.
    FirstAngle,
}

impl ProjectionAngle {
    /// Human-readable projection label.
    pub const fn label(self) -> &'static str {
        match self {
            Self::ThirdAngle => "THIRD ANGLE",
            Self::FirstAngle => "FIRST ANGLE",
        }
    }
}

/// Configuration options for engineering drawing PDF generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingOptions {
    pub paper: DrawingPaperSize,
    pub projection: ProjectionAngle,
    pub revision: String,
    pub drawn_by: String,
    pub general_tolerance: String,
    pub include_hidden_lines: bool,
    pub include_bom: bool,
    pub show_isometric: bool,
}

impl Default for DrawingOptions {
    fn default() -> Self {
        Self {
            paper: DrawingPaperSize::A3Landscape,
            projection: ProjectionAngle::ThirdAngle,
            revision: "A".into(),
            drawn_by: "parts-fab".into(),
            general_tolerance: "ISO 2768-mK".into(),
            include_hidden_lines: true,
            include_bom: true,
            show_isometric: true,
        }
    }
}

/// A single dimension or bore callout extracted from the CAD model for shop drawing annotation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExtractedDimension {
    pub view: String,
    pub label: String,
    pub value_mm: f32,
    pub tolerance: Option<String>,
}

/// Summary report returned alongside generated engineering shop drawing PDF bytes.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DrawingReport {
    pub page_width_mm: f64,
    pub page_height_mm: f64,
    pub scale_label: String,
    pub scale_ratio: f64,
    pub visible_edges: usize,
    pub hidden_edges: usize,
    pub bore_callouts: Vec<String>,
    pub outer_dims_mm: [f32; 3],
    pub datum_count: usize,
    pub bom_rows: usize,
    pub pdf_bytes: usize,
}

/// Extract overall envelope dimensions and cylindrical bore dimensions from `doc` and `mesh`.
pub fn extract_drawing_dimensions(doc: &PartDoc, mesh: &SceneMesh) -> Vec<ExtractedDimension> {
    let bvh = MeshBvh::from_scene(mesh);
    let bounds = valid_scene_bounds(mesh);
    let sz = bounds.size();
    let mut dims = vec![
        ExtractedDimension {
            view: "Front".into(),
            label: format!("{:.1}", sz.x),
            value_mm: sz.x,
            tolerance: None,
        },
        ExtractedDimension {
            view: "Front".into(),
            label: format!("{:.1}", sz.z),
            value_mm: sz.z,
            tolerance: None,
        },
        ExtractedDimension {
            view: "Side".into(),
            label: format!("{:.1}", sz.y),
            value_mm: sz.y,
            tolerance: None,
        },
    ];

    let bores = extract_inward_bores(doc, mesh, &bvh);
    let groups = group_bores(&bores);
    for g in groups {
        let view = match g.axis {
            AxisDir::Z => "Top",
            AxisDir::Y => "Front",
            AxisDir::X => "Side",
        };
        dims.push(ExtractedDimension {
            view: view.into(),
            label: g.callout_text.clone(),
            value_mm: g.diameter_mm,
            tolerance: g.tolerance.clone(),
        });
    }
    dims
}

/// Generate a complete ISO 128 / ASME Y14.5 2D dimensioned engineering shop drawing as `%PDF-1.4` bytes.
pub fn export_engineering_drawing_pdf(
    doc: &PartDoc,
    mesh: &SceneMesh,
    fab: &FabReport,
    opts: &DrawingOptions,
) -> (Vec<u8>, DrawingReport) {
    let (page_w_mm, page_h_mm) = opts.paper.dimensions_mm();
    let bounds = valid_scene_bounds(mesh);
    let sz = bounds.size();
    let outer_dims_mm = [sz.x, sz.y, sz.z];

    let bvh = MeshBvh::from_scene(mesh);
    let edge_map = build_tri_edge_map(mesh);
    let bores = extract_inward_bores(doc, mesh, &bvh);
    let bore_groups = group_bores(&bores);
    let bore_callouts: Vec<String> = bore_groups
        .iter()
        .map(|g| g.callout_text.clone())
        .collect();

    let bom_rows = if opts.include_bom { fab.bom.len() } else { 0 };
    let layout = compute_sheet_layout(page_w_mm, page_h_mm, bounds, opts, bom_rows);

    let mut s = String::with_capacity(65536);

    // 1. Sheet frame, double border, alphanumeric zones (1..6, A..D), center fold ticks
    draw_sheet_frame(&mut s, page_w_mm, page_h_mm);

    // 2. Compute HLR projections for Front, Top, Side orthographic views
    let front_proj = ViewProjection::FrontXZ;
    let top_proj = ViewProjection::TopXY {
        flip_y: matches!(opts.projection, ProjectionAngle::FirstAngle),
    };
    let side_proj = ViewProjection::SideYZ {
        look_from_pos_x: matches!(opts.projection, ProjectionAngle::ThirdAngle),
    };

    let front_hlr = compute_view_hlr(
        mesh,
        &bvh,
        &edge_map,
        front_proj,
        bounds,
        opts.include_hidden_lines,
    );
    let top_hlr = compute_view_hlr(
        mesh,
        &bvh,
        &edge_map,
        top_proj,
        bounds,
        opts.include_hidden_lines,
    );
    let side_hlr = compute_view_hlr(
        mesh,
        &bvh,
        &edge_map,
        side_proj,
        bounds,
        opts.include_hidden_lines,
    );

    let mut total_visible =
        front_hlr.visible.len() + top_hlr.visible.len() + side_hlr.visible.len();
    let total_hidden = front_hlr.hidden.len() + top_hlr.hidden.len() + side_hlr.hidden.len();

    // 3. Render Orthographic Views (hidden lines -> bore centerlines -> visible solid edges -> captions)
    let side_label = match opts.projection {
        ProjectionAngle::ThirdAngle => "RIGHT VIEW",
        ProjectionAngle::FirstAngle => "LEFT VIEW",
    };

    let front_cap_off = match opts.projection {
        ProjectionAngle::ThirdAngle => {
            if matches!(opts.paper, DrawingPaperSize::A3Landscape) {
                16.5
            } else {
                14.5
            }
        }
        ProjectionAngle::FirstAngle => 5.2,
    };
    let top_cap_off = 5.2;
    let side_cap_off = front_cap_off;

    render_ortho_view(
        &mut s,
        &front_hlr,
        layout.front_rect,
        layout.scale_ratio,
        &bores,
        front_proj,
        bounds,
        "FRONT VIEW",
        front_cap_off,
        opts.paper,
    );
    render_ortho_view(
        &mut s,
        &top_hlr,
        layout.top_rect,
        layout.scale_ratio,
        &bores,
        top_proj,
        bounds,
        "TOP VIEW",
        top_cap_off,
        opts.paper,
    );
    render_ortho_view(
        &mut s,
        &side_hlr,
        layout.side_rect,
        layout.scale_ratio,
        &bores,
        side_proj,
        bounds,
        side_label,
        side_cap_off,
        opts.paper,
    );

    // 4. Overall Linear Dimension Chains (W, H, D) placed strictly in outer margins (zero collisions)
    draw_overall_dimensions(&mut s, &layout, outer_dims_mm, opts);

    // 5. Cylindrical Bore Leader Callouts + GD&T Datum Symbols & Feature Control Frame
    let datum_count = draw_bore_callouts_and_gdt(
        &mut s,
        &layout,
        &bore_groups,
        bounds,
        opts.projection,
        opts.paper,
    );

    // 6. Isometric 3D View (upper-right quadrant, shaded front faces + crisp HLR visible edges)
    if opts.show_isometric {
        let iso_visible = render_isometric_view(
            &mut s,
            mesh,
            &bvh,
            &edge_map,
            bounds,
            layout.iso_rect,
            opts.paper,
        );
        total_visible += iso_visible;
    }

    // 7. Compact BOM Table (stacked cleanly above Title Block)
    if opts.include_bom && !fab.bom.is_empty() {
        draw_bom_table(&mut s, fab, layout.bom_rect, opts.paper);
    }

    // 8. Classic ISO 7200 / ASME Y14.1 Title Block + Vector Projection Cone Symbol
    let total_mass_g = if mesh.total_mass_g > 0.01 {
        mesh.total_mass_g
    } else {
        fab.bom.iter().map(|r| r.mass_g).sum()
    };
    draw_title_block(
        &mut s,
        doc,
        opts,
        &layout.scale_label,
        total_mass_g,
        layout.title_rect,
    );

    let pdf_bytes_vec = assemble_pdf_1_4(&[s], page_w_mm * PT_PER_MM, page_h_mm * PT_PER_MM);
    let report = DrawingReport {
        page_width_mm: page_w_mm,
        page_height_mm: page_h_mm,
        scale_label: layout.scale_label,
        scale_ratio: layout.scale_ratio,
        visible_edges: total_visible,
        hidden_edges: total_hidden,
        bore_callouts,
        outer_dims_mm,
        datum_count,
        bom_rows,
        pdf_bytes: pdf_bytes_vec.len(),
    };

    (pdf_bytes_vec, report)
}

/// Write a dimensioned ISO 128 / ASME Y14.5 engineering shop drawing PDF to disk.
pub fn write_engineering_drawing_pdf(
    path: &Path,
    doc: &PartDoc,
    mesh: &SceneMesh,
    fab: &FabReport,
    opts: &DrawingOptions,
) -> Result<DrawingReport, String> {
    let (bytes, report) = export_engineering_drawing_pdf(doc, mesh, fab, opts);
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create drawing PDF directory: {e}"))?;
    }
    fs::write(path, &bytes)
        .map_err(|e| format!("failed to write drawing PDF '{}': {e}", path.display()))?;
    Ok(report)
}

// ============================================================================
// Geometry Helpers & Bore Extraction
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum AxisDir {
    X,
    Y,
    Z,
}

impl AxisDir {
    fn from_vec(v: Vec3) -> Self {
        let ax = v.x.abs();
        let ay = v.y.abs();
        let az = v.z.abs();
        if az >= ax && az >= ay {
            Self::Z
        } else if ay >= ax {
            Self::Y
        } else {
            Self::X
        }
    }

    fn unit(self) -> Vec3 {
        match self {
            Self::X => Vec3::X,
            Self::Y => Vec3::Y,
            Self::Z => Vec3::Z,
        }
    }

    fn ortho_basis(self) -> (Vec3, Vec3) {
        match self {
            Self::X => (Vec3::Y, Vec3::Z),
            Self::Y => (Vec3::X, Vec3::Z),
            Self::Z => (Vec3::X, Vec3::Y),
        }
    }
}

#[derive(Debug, Clone)]
struct DetectedBore {
    face_path: String,
    axis: AxisDir,
    radius_mm: f32,
    center: Vec3,
    axial_min: f32,
    axial_max: f32,
    is_thru: bool,
    tolerance: Option<String>,
    fit_code: Option<String>,
}

#[derive(Debug, Clone)]
struct BoreGroup {
    axis: AxisDir,
    diameter_mm: f32,
    count: usize,
    tolerance: Option<String>,
    fit_code: Option<String>,
    callout_text: String,
    primary_bore: DetectedBore,
    is_primary_bearing: bool,
}

fn valid_scene_bounds(mesh: &SceneMesh) -> Aabb {
    if mesh.bounds.is_valid() {
        return mesh.bounds;
    }
    let mut b = Aabb::EMPTY;
    for v in &mesh.vertices {
        b.include_point(Vec3::from_array(v.pos));
    }
    if b.is_valid() {
        b
    } else {
        Aabb {
            min: Vec3::ZERO,
            max: Vec3::new(10.0, 10.0, 10.0),
        }
    }
}

fn extract_inward_bores(doc: &PartDoc, mesh: &SceneMesh, bvh: &MeshBvh) -> Vec<DetectedBore> {
    let all_bought = !mesh.parts.is_empty()
        && mesh
            .parts
            .iter()
            .all(|p| matches!(p.kind, PartKind::Bought { .. }));

    // Index triangle indices by face_id in one linear pass
    let mut face_tris: HashMap<u32, Vec<[u32; 3]>> = HashMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let fid = mesh.vertices[tri[0] as usize].face_id;
        face_tris.entry(fid).or_default().push(*tri);
    }

    struct RawCandidate {
        part_id: u32,
        face_path: String,
        axis: AxisDir,
        radius: f32,
        u_center: f32,
        v_center: f32,
        z_min: f32,
        z_max: f32,
        angle_mask: u16,
    }

    let mut candidates: Vec<RawCandidate> = Vec::new();

    for face in &mesh.faces {
        if !all_bought && face.is_bought {
            continue;
        }
        let SurfaceKind::Cylinder { radius, axis } = face.kind else {
            continue;
        };
        if !radius.is_finite() || radius < 0.4 {
            continue;
        }
        let Some(tris) = face_tris.get(&face.face_id) else {
            continue;
        };
        if tris.len() < 4 {
            continue;
        }

        let axis_dir = AxisDir::from_vec(axis);
        let a = axis_dir.unit();
        let (e1, e2) = axis_dir.ortho_basis();

        let mut in_pts: Vec<(f32, f32)> = Vec::with_capacity(tris.len());
        let mut out_pts: Vec<(f32, f32)> = Vec::with_capacity(tris.len());
        let mut raw_uv: Vec<(f32, f32)> = Vec::with_capacity(tris.len());
        let mut z_min = f32::INFINITY;
        let mut z_max = f32::NEG_INFINITY;

        for &[i0, i1, i2] in tris {
            let p0 = Vec3::from_array(mesh.vertices[i0 as usize].pos);
            let p1 = Vec3::from_array(mesh.vertices[i1 as usize].pos);
            let p2 = Vec3::from_array(mesh.vertices[i2 as usize].pos);
            let cross = p1.sub(p0).cross(p2.sub(p0));
            let area2 = cross.len();
            if area2 < 1e-7 {
                continue;
            }
            let n = cross.scale(1.0 / area2);
            let n_perp_raw = n.sub(a.scale(n.dot(a)));
            let n_perp_len = n_perp_raw.len();
            if n_perp_len < 0.25 {
                continue;
            }
            let n_perp = n_perp_raw.scale(1.0 / n_perp_len);
            let c = p0.add(p1).add(p2).scale(1.0 / 3.0);

            for p in [p0, p1, p2] {
                let zp = p.dot(a);
                z_min = z_min.min(zp);
                z_max = z_max.max(zp);
            }

            let pu = c.dot(e1);
            let pv = c.dot(e2);
            let nu = n_perp.dot(e1);
            let nv = n_perp.dot(e2);

            raw_uv.push((pu, pv));
            in_pts.push((pu + nu * radius, pv + nv * radius));
            out_pts.push((pu - nu * radius, pv - nv * radius));
        }

        if in_pts.len() < 4 || !z_min.is_finite() || (z_max - z_min) < 0.2 {
            continue;
        }

        let (in_u, in_v, in_rms) = mean_and_rms_2d(&in_pts);
        let (_, _, out_rms) = mean_and_rms_2d(&out_pts);

        // Inward bore: `P + R * N_perp` collapses tightly to the bore axis centerline
        if in_rms >= out_rms || in_rms > radius * 0.38 + 0.30 {
            continue;
        }

        let mut angle_mask: u16 = 0;
        for &(pu, pv) in &raw_uv {
            let ang = (pv - in_v).atan2(pu - in_u);
            let norm = if ang < 0.0 {
                ang + std::f32::consts::TAU
            } else {
                ang
            };
            let bin = ((norm / std::f32::consts::TAU) * 16.0).floor() as usize % 16;
            angle_mask |= 1u16 << bin;
        }

        candidates.push(RawCandidate {
            part_id: face.part_id,
            face_path: face.path.clone(),
            axis: axis_dir,
            radius,
            u_center: in_u,
            v_center: in_v,
            z_min,
            z_max,
            angle_mask,
        });
    }

    // Merge co-axial split cylindrical bore faces on the same part before checking angular coverage
    let mut merged: Vec<RawCandidate> = Vec::new();
    for cand in candidates {
        if let Some(existing) = merged.iter_mut().find(|m| {
            m.part_id == cand.part_id
                && m.axis == cand.axis
                && (m.radius - cand.radius).abs() < 0.08
                && (m.u_center - cand.u_center).hypot(m.v_center - cand.v_center) < 0.35
        }) {
            existing.z_min = existing.z_min.min(cand.z_min);
            existing.z_max = existing.z_max.max(cand.z_max);
            existing.angle_mask |= cand.angle_mask;
            if cand.face_path.len() < existing.face_path.len() {
                existing.face_path = cand.face_path;
            }
        } else {
            merged.push(cand);
        }
    }

    let mut bores: Vec<DetectedBore> = Vec::new();
    for cand in merged {
        // Require >= 200 degrees angular coverage (9/16 bins) to exclude 90 deg concave pocket fillets!
        if cand.angle_mask.count_ones() < 9 {
            continue;
        }

        let a = cand.axis.unit();
        let (e1, e2) = cand.axis.ortho_basis();
        let z_mid = 0.5 * (cand.z_min + cand.z_max);
        let center = e1
            .scale(cand.u_center)
            .add(e2.scale(cand.v_center))
            .add(a.scale(z_mid));

        // Physically probe THRU vs BLIND along bore centerline against own part in BVH
        let is_thru = probe_bore_is_thru(
            bvh,
            cand.part_id,
            center,
            a,
            cand.z_min,
            cand.z_max,
            z_mid,
        );

        let diameter_mm = cand.radius * 2.0;
        let (fit_code, tolerance) = detect_bore_tolerance(doc, &cand.face_path, diameter_mm);

        bores.push(DetectedBore {
            face_path: cand.face_path,
            axis: cand.axis,
            radius_mm: cand.radius,
            center,
            axial_min: cand.z_min,
            axial_max: cand.z_max,
            is_thru,
            tolerance,
            fit_code,
        });
    }

    bores
}

fn mean_and_rms_2d(pts: &[(f32, f32)]) -> (f32, f32, f32) {
    let n = pts.len().max(1) as f64;
    let mut su = 0.0_f64;
    let mut sv = 0.0_f64;
    for &(u, v) in pts {
        su += u as f64;
        sv += v as f64;
    }
    let mu = su / n;
    let mv = sv / n;
    let mut var = 0.0_f64;
    for &(u, v) in pts {
        let du = u as f64 - mu;
        let dv = v as f64 - mv;
        var += du * du + dv * dv;
    }
    (mu as f32, mv as f32, (var / n).sqrt() as f32)
}

fn probe_bore_is_thru(
    bvh: &MeshBvh,
    part_id: u32,
    center: Vec3,
    axis: Vec3,
    z_min: f32,
    z_max: f32,
    _z_mid: f32,
) -> bool {
    let half_span = ((z_max - z_min) * 0.5).max(0.2);
    // A genuine blind hole has a solid floor of the same part closing the bore right at
    // `z_min` or `z_max` (within ~1.2 mm past the cylinder end). A through-wall aperture into a
    // hollow enclosure (e.g. fan intake wall) is open immediately past both ends.
    let t_lo = (half_span - 0.15).max(0.05);
    let t_hi = half_span + 1.25;

    let floor_pos = bvh
        .ray_hits_all(center, axis, t_lo, t_hi)
        .iter()
        .any(|h| h.part_id == part_id);
    let floor_neg = bvh
        .ray_hits_all(center, axis.scale(-1.0), t_lo, t_hi)
        .iter()
        .any(|h| h.part_id == part_id);

    !(floor_pos || floor_neg)
}

fn detect_bore_tolerance(
    doc: &PartDoc,
    face_path: &str,
    diameter_mm: f32,
) -> (Option<String>, Option<String>) {
    let path_l = face_path.to_ascii_lowercase();
    let short_name = path_l.rsplit('.').next().unwrap_or(&path_l);

    // 1. Check params & source lines for explicit ISO 286 fit codes (e.g. `H7/g6`, `H7/h6`, `H7`)
    let iso_codes = [
        "H7/g6", "H7/h6", "H7/k6", "H7/p6", "H7/js6", "H8/f7", "H7/f7", "H7", "H8", "H6",
    ];

    // Check matching parameter label first (most specific: e.g. `param bore_d = 20.0 mm ... "H7/g6 bearing bore Ø"`)
    for p in &doc.params {
        if (p.value - diameter_mm).abs() <= 0.15 {
            for code in iso_codes {
                if p.label.contains(code) {
                    return (
                        Some(code.to_string()),
                        iso286_hole_deviation(code, diameter_mm),
                    );
                }
            }
        }
    }

    // Check source lines mentioning this face_path or short_name for ISO 286 codes
    for line in doc.source.lines() {
        let line_l = line.to_ascii_lowercase();
        let mentions_face = line_l.contains(&path_l)
            || (short_name.len() >= 4 && line_l.contains(short_name));
        if mentions_face {
            for code in iso_codes {
                if line.contains(code) {
                    return (
                        Some(code.to_string()),
                        iso286_hole_deviation(code, diameter_mm),
                    );
                }
            }
        }
    }

    // Check `must_rules` for `fit(... in <face>, gap: lo..hi mm)`
    for rule in &doc.must_rules {
        let raw_l = rule.raw.to_ascii_lowercase();
        if (raw_l.contains(&path_l) || (short_name.len() >= 4 && raw_l.contains(short_name)))
            && let Some(gap_idx) = raw_l.find("gap:")
        {
            let rest = &rule.raw[gap_idx + 4..];
            if let Some((lo, hi)) = parse_range_mm(rest) {
                return (None, Some(format!("(+{hi:.2} / +{lo:.2})")));
            }
        }
    }

    (None, None)
}

fn parse_range_mm(s: &str) -> Option<(f32, f32)> {
    let trimmed = s.trim();
    let dots = trimmed.find("..")?;
    let a = trimmed[..dots].trim().parse::<f32>().ok()?;
    let after = trimmed[dots + 2..].trim();
    let end = after
        .find(|c: char| !c.is_ascii_digit() && c != '.' && c != '-' && c != '+')
        .unwrap_or(after.len());
    let b = after[..end].trim().parse::<f32>().ok()?;
    Some((a.min(b), a.max(b)))
}

/// ISO 286-2 hole fundamental/upper-lower deviation string for standard H6/H7/H8 grades.
fn iso286_hole_deviation(code: &str, d_mm: f32) -> Option<String> {
    let upper_mm = if code.starts_with("H7") {
        if d_mm <= 3.0 {
            0.010
        } else if d_mm <= 6.0 {
            0.012
        } else if d_mm <= 10.0 {
            0.015
        } else if d_mm <= 18.0 {
            0.018
        } else if d_mm <= 30.0 {
            0.021
        } else if d_mm <= 50.0 {
            0.025
        } else if d_mm <= 80.0 {
            0.030
        } else {
            0.035
        }
    } else if code.starts_with("H8") {
        if d_mm <= 6.0 {
            0.018
        } else if d_mm <= 10.0 {
            0.022
        } else if d_mm <= 18.0 {
            0.027
        } else if d_mm <= 30.0 {
            0.033
        } else if d_mm <= 50.0 {
            0.039
        } else {
            0.046
        }
    } else if code.starts_with("H6") {
        if d_mm <= 6.0 {
            0.008
        } else if d_mm <= 10.0 {
            0.009
        } else if d_mm <= 18.0 {
            0.011
        } else if d_mm <= 30.0 {
            0.013
        } else {
            0.016
        }
    } else {
        return None;
    };
    Some(format!("(+{upper_mm:.3} / 0.000)"))
}

fn group_bores(bores: &[DetectedBore]) -> Vec<BoreGroup> {
    #[derive(PartialEq, Eq, Hash)]
    struct GroupKey {
        axis: AxisDir,
        dia_q: i32,
        is_thru: bool,
        fit_code: Option<String>,
        tolerance: Option<String>,
    }

    let mut buckets: HashMap<GroupKey, Vec<DetectedBore>> = HashMap::new();
    for b in bores {
        let dia = b.radius_mm * 2.0;
        let key = GroupKey {
            axis: b.axis,
            dia_q: (dia * 20.0).round() as i32, // 0.05 mm quantization
            is_thru: b.is_thru,
            fit_code: b.fit_code.clone(),
            tolerance: b.tolerance.clone(),
        };
        buckets.entry(key).or_default().push(b.clone());
    }

    let mut groups: Vec<BoreGroup> = Vec::with_capacity(buckets.len());
    for (_, mut list) in buckets {
        // Pick deterministic representative bore (prefer upper-rightmost for crisp outward leader)
        list.sort_by(|a, b| {
            b.center
                .x
                .total_cmp(&a.center.x)
                .then_with(|| b.center.y.total_cmp(&a.center.y))
                .then_with(|| b.center.z.total_cmp(&a.center.z))
        });

        // Deduplicate nearly co-axial bores belonging to stacked parts (e.g. sheet flange hole aligned over CNC mount hole)
        let mut distinct: Vec<DetectedBore> = Vec::new();
        for b in list {
            let (e1, e2) = b.axis.ortho_basis();
            let bu = b.center.dot(e1);
            let bv = b.center.dot(e2);
            let already = distinct.iter().any(|d| {
                let du = d.center.dot(e1);
                let dv = d.center.dot(e2);
                (bu - du).hypot(bv - dv) < 0.5
            });
            if !already {
                distinct.push(b);
            }
        }

        let count = distinct.len();
        let rep = distinct[0].clone();
        let dia = rep.radius_mm * 2.0;
        let depth_mm = (rep.axial_max - rep.axial_min).max(0.1);
        let path_l = rep.face_path.to_ascii_lowercase();
        let is_primary_bearing = rep.fit_code.is_some()
            || path_l.contains("bearing")
            || path_l.contains("seat")
            || path_l.contains("pivot")
            || path_l.contains("intake");

        let qty_prefix = if count > 1 {
            format!("{count}x ")
        } else {
            String::new()
        };
        let depth_suffix = if rep.is_thru {
            " THRU".to_string()
        } else {
            format!(" DEPTH {depth_mm:.1}")
        };

        let callout_text = match (&rep.fit_code, &rep.tolerance) {
            (Some(code), Some(tol)) => format!("{qty_prefix}Dia {dia:.2} {code} {tol}"),
            (Some(code), None) => format!("{qty_prefix}Dia {dia:.2} {code}{depth_suffix}"),
            (None, Some(tol)) => format!("{qty_prefix}Dia {dia:.2} {tol}{depth_suffix}"),
            (None, None) => format!("{qty_prefix}Dia {dia:.2}{depth_suffix}"),
        };

        groups.push(BoreGroup {
            axis: rep.axis,
            diameter_mm: dia,
            count,
            tolerance: rep.tolerance.clone(),
            fit_code: rep.fit_code.clone(),
            callout_text,
            primary_bore: rep,
            is_primary_bearing,
        });
    }

    // Rank primary precision/bearing bore first, then by largest diameter, then by quantity
    groups.sort_by(|a, b| {
        b.fit_code
            .is_some()
            .cmp(&a.fit_code.is_some())
            .then_with(|| b.is_primary_bearing.cmp(&a.is_primary_bearing))
            .then_with(|| b.diameter_mm.total_cmp(&a.diameter_mm))
            .then_with(|| b.count.cmp(&a.count))
            .then_with(|| a.callout_text.cmp(&b.callout_text))
    });

    groups
}

// ============================================================================
// Hidden-Line Removal (HLR) via MeshBvh Raycasting
// ============================================================================

#[derive(Debug, Clone, Copy)]
enum ViewProjection {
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
    fn project_local(self, p: Vec3, bounds: Aabb) -> [f64; 2] {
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

struct TriEdgeMap {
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

fn build_tri_edge_map(mesh: &SceneMesh) -> TriEdgeMap {
    let mut map: HashMap<EdgeKey3, usize> =
        HashMap::with_capacity(mesh.indices.len() / 2);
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

struct HlrResult {
    visible: Vec<Seg2>,
    hidden: Vec<Seg2>,
}

fn compute_view_hlr(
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
    let mut seen_3d: HashSet<EdgeKey3> =
        HashSet::with_capacity(mesh.edges.len() + 512);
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
            let mut run_vis = is_point_visible(
                bvh,
                lerp3(a3, b3, 0.5 / steps as f32),
                to_cam,
                max_ray_t,
            );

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
    let quant2 = |p: [f64; 2]| -> (i32, i32) { ((p[0] * 10.0).round() as i32, (p[1] * 10.0).round() as i32) };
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

// ============================================================================
// Automatic ISO 5455 Scale Selection & Sheet Layout Engine
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct RectMm {
    x: f64,
    y: f64,
    w: f64,
    h: f64,
}

impl RectMm {
    #[inline]
    fn x1(self) -> f64 {
        self.x + self.w
    }
    #[inline]
    fn y1(self) -> f64 {
        self.y + self.h
    }
    #[inline]
    fn padded(self, pad: f64) -> Self {
        Self {
            x: self.x - pad,
            y: self.y - pad,
            w: self.w + 2.0 * pad,
            h: self.h + 2.0 * pad,
        }
    }
    #[inline]
    fn intersects(self, other: Self) -> bool {
        self.x < other.x1() && self.x1() > other.x && self.y < other.y1() && self.y1() > other.y
    }
}

struct SheetLayout {
    scale_label: String,
    scale_ratio: f64,
    front_rect: RectMm,
    top_rect: RectMm,
    side_rect: RectMm,
    iso_rect: RectMm,
    bom_rect: RectMm,
    title_rect: RectMm,
}

fn compute_sheet_layout(
    page_w_mm: f64,
    page_h_mm: f64,
    bounds: Aabb,
    opts: &DrawingOptions,
    bom_rows: usize,
) -> SheetLayout {
    let inner_m = 10.0;
    let inner_x0 = inner_m;
    let inner_y0 = inner_m;
    let inner_x1 = page_w_mm - inner_m;
    let inner_y1 = page_h_mm - inner_m;

    let is_a3 = matches!(opts.paper, DrawingPaperSize::A3Landscape);

    // Classic ISO/ASME Title Block: 180 x 44 mm on A3, scaled cleanly to 126 x 34 mm on A4
    let (tb_w, tb_h) = if is_a3 { (180.0, 44.0) } else { (126.0, 34.0) };
    let title_rect = RectMm {
        x: inner_x1 - tb_w,
        y: inner_y0,
        w: tb_w,
        h: tb_h,
    };

    // Compact BOM stacked directly above Title Block (capped at 8 rows on A3 / 6 on A4)
    let max_bom_disp = if is_a3 { 8usize } else { 6usize };
    let disp_rows = bom_rows.min(max_bom_disp);
    let bom_h = if disp_rows > 0 {
        let hdr = if is_a3 { 11.2 } else { 9.2 };
        let rh = if is_a3 { 5.2 } else { 4.2 };
        hdr + disp_rows as f64 * rh
    } else {
        0.0
    };
    let bom_rect = RectMm {
        x: title_rect.x,
        y: title_rect.y1(),
        w: tb_w,
        h: bom_h,
    };

    // Isometric 3D View in upper-right quadrant directly above BOM/Title Block
    let iso_gap = if is_a3 { 6.0 } else { 4.0 };
    let iso_y0 = bom_rect.y1() + iso_gap;
    let iso_rect = RectMm {
        x: title_rect.x + 2.0,
        y: iso_y0,
        w: tb_w - 4.0,
        h: (inner_y1 - 4.0 - iso_y0).max(32.0),
    };

    // Orthographic 3-view safe zone (strictly left of right-hand title/BOM/iso column -> zero collisions!)
    let ortho_x0 = inner_x0;
    let ortho_x1 = title_rect.x - 4.0;
    let ortho_y0 = inner_y0;
    let ortho_y1 = inner_y1;
    let ortho_w = (ortho_x1 - ortho_x0).max(40.0);
    let ortho_h = (ortho_y1 - ortho_y0).max(40.0);

    // Generous dimension-line margins (>= 16 mm around every view!)
    let margin_l = if is_a3 { 20.0 } else { 15.5 };
    let margin_r = if is_a3 { 20.0 } else { 15.5 };
    let margin_b = if is_a3 { 22.0 } else { 16.5 };
    let margin_t = if is_a3 { 22.0 } else { 16.5 };
    let gap_x = if is_a3 { 24.0 } else { 18.0 };
    let gap_y = if is_a3 { 28.0 } else { 20.0 };

    let avail_w = (ortho_w - margin_l - margin_r - gap_x).max(10.0);
    let avail_h = (ortho_h - margin_b - margin_t - gap_y).max(10.0);

    let sz = bounds.size();
    let w_mm = (sz.x as f64).max(1.0);
    let d_mm = (sz.y as f64).max(1.0);
    let h_mm = (sz.z as f64).max(1.0);

    // ISO 5455 standard engineering scales
    let scales: &[(&str, f64)] = &[
        ("2:1", 2.0),
        ("1:1", 1.0),
        ("1:2", 0.5),
        ("1:5", 0.2),
        ("1:10", 0.1),
        ("1:20", 0.05),
        ("1:50", 0.02),
        ("1:100", 0.01),
    ];

    let mut chosen = scales[scales.len() - 1];
    for &cand in scales {
        let s = cand.1;
        if (w_mm + d_mm) * s <= avail_w + 1e-6 && (h_mm + d_mm) * s <= avail_h + 1e-6 {
            chosen = cand;
            break;
        }
    }

    let (scale_label, scale_ratio) = (chosen.0.to_string(), chosen.1);
    let front_w = w_mm * scale_ratio;
    let front_h = h_mm * scale_ratio;
    let top_w = w_mm * scale_ratio;
    let top_h = d_mm * scale_ratio;
    let side_w = d_mm * scale_ratio;
    let side_h = h_mm * scale_ratio;

    let block_w = front_w + gap_x + side_w;
    let block_h = front_h + gap_y + top_h;
    let left_x = ortho_x0 + margin_l + (avail_w + gap_x - block_w) * 0.5;
    let bot_y = ortho_y0 + margin_b + (avail_h + gap_y - block_h) * 0.5;

    let (front_rect, top_rect, side_rect) = match opts.projection {
        ProjectionAngle::ThirdAngle => {
            // ASME Y14.5: Top directly ABOVE Front (X-aligned), Right directly RIGHT of Front (Z-aligned)
            let front = RectMm {
                x: left_x,
                y: bot_y,
                w: front_w,
                h: front_h,
            };
            let top = RectMm {
                x: left_x,
                y: bot_y + front_h + gap_y,
                w: top_w,
                h: top_h,
            };
            let side = RectMm {
                x: left_x + front_w + gap_x,
                y: bot_y,
                w: side_w,
                h: side_h,
            };
            (front, top, side)
        }
        ProjectionAngle::FirstAngle => {
            // ISO 128: Top directly BELOW Front (X-aligned), Left directly RIGHT of Front (Z-aligned)
            let top = RectMm {
                x: left_x,
                y: bot_y,
                w: top_w,
                h: top_h,
            };
            let front = RectMm {
                x: left_x,
                y: bot_y + top_h + gap_y,
                w: front_w,
                h: front_h,
            };
            let side = RectMm {
                x: left_x + front_w + gap_x,
                y: bot_y + top_h + gap_y,
                w: side_w,
                h: side_h,
            };
            (front, top, side)
        }
    };

    SheetLayout {
        scale_label,
        scale_ratio,
        front_rect,
        top_rect,
        side_rect,
        iso_rect,
        bom_rect,
        title_rect,
    }
}

// ============================================================================
// Sheet Border, Alphanumeric Zones & Alignment Ticks
// ============================================================================

fn draw_sheet_frame(buf: &mut String, page_w_mm: f64, page_h_mm: f64) {
    let outer_m = 5.0;
    let inner_m = 10.0;

    // Clean white engineering sheet background
    pdf_rect_fill_mm(buf, 0.0, 0.0, page_w_mm, page_h_mm, [1.0, 1.0, 1.0]);

    // Outer thin border (0.35 pt) + inner heavy border (0.90 pt at 10 mm margin)
    pdf_rect_stroke_mm(
        buf,
        outer_m,
        outer_m,
        page_w_mm - 2.0 * outer_m,
        page_h_mm - 2.0 * outer_m,
        0.35,
        INK_BORDER_THIN,
    );
    pdf_rect_stroke_mm(
        buf,
        inner_m,
        inner_m,
        page_w_mm - 2.0 * inner_m,
        page_h_mm - 2.0 * inner_m,
        0.90,
        INK_PRIMARY,
    );

    // Alphanumeric zone grid: columns 1..6 across top/bottom
    let inner_w = page_w_mm - 2.0 * inner_m;
    let inner_h = page_h_mm - 2.0 * inner_m;
    let col_w = inner_w / 6.0;
    let zone_font = if page_w_mm > 350.0 { 6.5 } else { 5.8 };

    for c in 0..6 {
        let cx0 = inner_m + c as f64 * col_w;
        if c > 0 {
            pdf_line_mm(buf, cx0, outer_m, cx0, inner_m, 0.35, INK_BORDER_THIN);
            pdf_line_mm(
                buf,
                cx0,
                page_h_mm - inner_m,
                cx0,
                page_h_mm - outer_m,
                0.35,
                INK_BORDER_THIN,
            );
        }
        let label = format!("{}", c + 1);
        let mid_x = cx0 + col_w * 0.5;
        set_fill_rgb(buf, INK_MUTED);
        pdf_text_centered_mm(buf, "F2", zone_font, mid_x, outer_m + 1.4, &label);
        pdf_text_centered_mm(
            buf,
            "F2",
            zone_font,
            mid_x,
            page_h_mm - inner_m + 1.4,
            &label,
        );
    }

    // Alphanumeric zone grid: rows A..D top-to-bottom along left/right borders
    let row_labels = ["A", "B", "C", "D"];
    let row_h = inner_h / 4.0;
    for (r, &lbl) in row_labels.iter().enumerate() {
        // Row A at top, Row D at bottom (ISO 5457)
        let ry_top = page_h_mm - inner_m - r as f64 * row_h;
        if r > 0 {
            pdf_line_mm(buf, outer_m, ry_top, inner_m, ry_top, 0.35, INK_BORDER_THIN);
            pdf_line_mm(
                buf,
                page_w_mm - inner_m,
                ry_top,
                page_w_mm - outer_m,
                ry_top,
                0.35,
                INK_BORDER_THIN,
            );
        }
        let mid_y = ry_top - row_h * 0.5 - 1.0;
        set_fill_rgb(buf, INK_MUTED);
        pdf_text_centered_mm(buf, "F2", zone_font, outer_m + 2.5, mid_y, lbl);
        pdf_text_centered_mm(buf, "F2", zone_font, page_w_mm - outer_m - 2.5, mid_y, lbl);
    }

    // Center fold / alignment ticks at midpoints of all 4 inner edges
    let mid_x = page_w_mm * 0.5;
    let mid_y = page_h_mm * 0.5;
    let tick = 3.5;
    pdf_line_mm(buf, mid_x, inner_m, mid_x, inner_m + tick, 0.75, INK_PRIMARY);
    pdf_line_mm(
        buf,
        mid_x,
        page_h_mm - inner_m,
        mid_x,
        page_h_mm - inner_m - tick,
        0.75,
        INK_PRIMARY,
    );
    pdf_line_mm(buf, inner_m, mid_y, inner_m + tick, mid_y, 0.75, INK_PRIMARY);
    pdf_line_mm(
        buf,
        page_w_mm - inner_m,
        mid_y,
        page_w_mm - inner_m - tick,
        mid_y,
        0.75,
        INK_PRIMARY,
    );
}

// ============================================================================
// Orthographic & Isometric View Rendering
// ============================================================================

#[allow(clippy::too_many_arguments)]
fn render_ortho_view(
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

    // 4. Crisp view caption positioned cleanly above the view (or subtly offset)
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

fn render_isometric_view(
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
    pdf_rect_fill_mm(
        buf,
        rect.x,
        rect.y1() - hdr_h,
        rect.w,
        hdr_h,
        FILL_HEADER,
    );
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

// ============================================================================
// Linear Dimension Chains (W, H, D)
// ============================================================================

fn draw_overall_dimensions(
    buf: &mut String,
    layout: &SheetLayout,
    outer_dims_mm: [f32; 3],
    opts: &DrawingOptions,
) {
    let [w_val, d_val, h_val] = outer_dims_mm;
    let dim_offset = if matches!(opts.paper, DrawingPaperSize::A3Landscape) {
        9.5
    } else {
        8.0
    };
    let font_sz = if matches!(opts.paper, DrawingPaperSize::A3Landscape) {
        7.5
    } else {
        6.5
    };

    match opts.projection {
        ProjectionAngle::ThirdAngle => {
            // Overall Width (W) cleanly below Front View
            draw_linear_dim_h(
                buf,
                layout.front_rect.x,
                layout.front_rect.x1(),
                layout.front_rect.y,
                layout.front_rect.y - dim_offset - 2.0,
                &format!("{w_val:.1}"),
                font_sz,
            );
            // Overall Height (H) cleanly left of Front View
            draw_linear_dim_v(
                buf,
                layout.front_rect.y,
                layout.front_rect.y1(),
                layout.front_rect.x,
                layout.front_rect.x - dim_offset,
                &format!("{h_val:.1}"),
                font_sz,
            );
            // Overall Depth (D) cleanly below Right View (or left of Top View; below Right View is horizontal & super clean!)
            draw_linear_dim_h(
                buf,
                layout.side_rect.x,
                layout.side_rect.x1(),
                layout.side_rect.y,
                layout.side_rect.y - dim_offset - 2.0,
                &format!("{d_val:.1}"),
                font_sz,
            );
        }
        ProjectionAngle::FirstAngle => {
            // Overall Width (W) cleanly above Front View
            draw_linear_dim_h(
                buf,
                layout.front_rect.x,
                layout.front_rect.x1(),
                layout.front_rect.y1(),
                layout.front_rect.y1() + dim_offset,
                &format!("{w_val:.1}"),
                font_sz,
            );
            // Overall Height (H) cleanly left of Front View
            draw_linear_dim_v(
                buf,
                layout.front_rect.y,
                layout.front_rect.y1(),
                layout.front_rect.x,
                layout.front_rect.x - dim_offset,
                &format!("{h_val:.1}"),
                font_sz,
            );
            // Overall Depth (D) cleanly above Left View
            draw_linear_dim_h(
                buf,
                layout.side_rect.x,
                layout.side_rect.x1(),
                layout.side_rect.y1(),
                layout.side_rect.y1() + dim_offset,
                &format!("{d_val:.1}"),
                font_sz,
            );
        }
    }
}

/// Horizontal linear dimension with 1.5 mm extension gap, 2.0 mm overshoot, filled arrowheads, centered value.
fn draw_linear_dim_h(
    buf: &mut String,
    x0: f64,
    x1: f64,
    y_part: f64,
    y_dim: f64,
    label: &str,
    font_sz: f64,
) {
    let dir = if y_dim >= y_part { 1.0 } else { -1.0 };
    let gap = 1.5;
    let overshoot = 2.0;

    // Extension lines
    pdf_line_mm(
        buf,
        x0,
        y_part + dir * gap,
        x0,
        y_dim + dir * overshoot,
        0.25,
        INK_DIM,
    );
    pdf_line_mm(
        buf,
        x1,
        y_part + dir * gap,
        x1,
        y_dim + dir * overshoot,
        0.25,
        INK_DIM,
    );

    // Dimension line + arrowheads
    let span = (x1 - x0).abs();
    let arrow_len = 2.4;
    let arrow_hw = 0.52;
    if span >= 10.0 {
        pdf_line_mm(buf, x0, y_dim, x1, y_dim, 0.28, INK_DIM);
        draw_arrowhead_mm(buf, x0, y_dim, 1.0, 0.0, arrow_len, arrow_hw, INK_DIM);
        draw_arrowhead_mm(buf, x1, y_dim, -1.0, 0.0, arrow_len, arrow_hw, INK_DIM);
    } else {
        // Narrow span: outside arrows pointing inward
        pdf_line_mm(buf, x0 - 4.5, y_dim, x1 + 4.5, y_dim, 0.28, INK_DIM);
        draw_arrowhead_mm(buf, x0, y_dim, -1.0, 0.0, arrow_len, arrow_hw, INK_DIM);
        draw_arrowhead_mm(buf, x1, y_dim, 1.0, 0.0, arrow_len, arrow_hw, INK_DIM);
    }

    // White knockout halo + centered crisp dimension value
    let mid_x = 0.5 * (x0 + x1);
    let est_w = (label.len() as f64) * font_sz * 0.56 / PT_PER_MM + 2.2;
    let box_h = font_sz / PT_PER_MM + 1.0;
    pdf_rect_fill_mm(
        buf,
        mid_x - est_w * 0.5,
        y_dim - box_h * 0.45,
        est_w,
        box_h,
        [1.0, 1.0, 1.0],
    );
    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_centered_mm(
        buf,
        "F1",
        font_sz,
        mid_x,
        y_dim - (font_sz * 0.32) / PT_PER_MM,
        label,
    );
}

/// Vertical linear dimension with 1.5 mm extension gap, 2.0 mm overshoot, filled arrowheads, rotated 90 deg CCW label.
fn draw_linear_dim_v(
    buf: &mut String,
    y0: f64,
    y1: f64,
    x_part: f64,
    x_dim: f64,
    label: &str,
    font_sz: f64,
) {
    let dir = if x_dim >= x_part { 1.0 } else { -1.0 };
    let gap = 1.5;
    let overshoot = 2.0;

    // Extension lines
    pdf_line_mm(
        buf,
        x_part + dir * gap,
        y0,
        x_dim + dir * overshoot,
        y0,
        0.25,
        INK_DIM,
    );
    pdf_line_mm(
        buf,
        x_part + dir * gap,
        y1,
        x_dim + dir * overshoot,
        y1,
        0.25,
        INK_DIM,
    );

    let span = (y1 - y0).abs();
    let arrow_len = 2.4;
    let arrow_hw = 0.52;
    if span >= 10.0 {
        pdf_line_mm(buf, x_dim, y0, x_dim, y1, 0.28, INK_DIM);
        draw_arrowhead_mm(buf, x_dim, y0, 0.0, 1.0, arrow_len, arrow_hw, INK_DIM);
        draw_arrowhead_mm(buf, x_dim, y1, 0.0, -1.0, arrow_len, arrow_hw, INK_DIM);
    } else {
        pdf_line_mm(buf, x_dim, y0 - 4.5, x_dim, y1 + 4.5, 0.28, INK_DIM);
        draw_arrowhead_mm(buf, x_dim, y0, 0.0, -1.0, arrow_len, arrow_hw, INK_DIM);
        draw_arrowhead_mm(buf, x_dim, y1, 0.0, 1.0, arrow_len, arrow_hw, INK_DIM);
    }

    // White knockout halo + rotated vertical label (readable from right per ISO 128)
    let mid_y = 0.5 * (y0 + y1);
    let est_h = (label.len() as f64) * font_sz * 0.56 / PT_PER_MM + 2.2;
    let box_w = font_sz / PT_PER_MM + 1.0;
    pdf_rect_fill_mm(
        buf,
        x_dim - box_w * 0.45,
        mid_y - est_h * 0.5,
        box_w,
        est_h,
        [1.0, 1.0, 1.0],
    );
    set_fill_rgb(buf, INK_PRIMARY);
    let text_x = x_dim + (font_sz * 0.34) / PT_PER_MM;
    let text_y = mid_y - (est_h - 2.2) * 0.5;
    let _ = writeln!(
        buf,
        "BT /F1 {font_sz:.1} Tf 0 1 -1 0 {:.2} {:.2} Tm ({}) Tj ET",
        text_x * PT_PER_MM,
        text_y * PT_PER_MM,
        pdf_escape(label)
    );
}

// ============================================================================
// Cylindrical Bore Callouts & GD&T Datum / Feature Control Frames
// ============================================================================

fn draw_bore_callouts_and_gdt(
    buf: &mut String,
    layout: &SheetLayout,
    bore_groups: &[BoreGroup],
    bounds: Aabb,
    projection: ProjectionAngle,
    paper: DrawingPaperSize,
) -> usize {
    let mut datum_count = 0usize;
    let font_sz = if matches!(paper, DrawingPaperSize::A3Landscape) {
        6.5
    } else {
        5.6
    };

    // 1. Primary Datum A on bottom mounting plane (`z = bounds.min.z`) of Front View
    let datum_a_x = layout.front_rect.x1() + 5.0;
    let datum_a_y = layout.front_rect.y;
    pdf_line_mm(
        buf,
        layout.front_rect.x1() + 1.0,
        datum_a_y,
        datum_a_x + 3.0,
        datum_a_y,
        0.30,
        INK_DIM,
    );
    draw_datum_symbol_down(buf, datum_a_x, datum_a_y, "A", paper);
    datum_count += 1;

    if bore_groups.is_empty() {
        // Attach a flatness FCF to Datum A when no cylindrical bores exist
        draw_flatness_fcf(buf, datum_a_x + 4.5, datum_a_y - 7.8, "0.05", paper);
        return datum_count;
    }

    // Track 2D obstacle rectangles across the entire orthographic region for provably collision-free callouts!
    let is_a3 = matches!(paper, DrawingPaperSize::A3Landscape);
    let dim_band = if is_a3 { 15.0 } else { 13.0 };
    let view_obstacles: [RectMm; 3] = [
        layout.front_rect.padded(3.0),
        layout.top_rect.padded(3.0),
        layout.side_rect.padded(3.0),
    ];
    // Text/dimension/FCF obstacles that leader stems must ALSO never cross!
    let mut stem_obstacles: Vec<RectMm> = vec![
        // Datum A square + triangle
        RectMm {
            x: datum_a_x - 3.5,
            y: datum_a_y - 10.5,
            w: 7.0,
            h: 11.0,
        },
        // Overall H vertical dimension zone left of Front view
        RectMm {
            x: layout.front_rect.x - dim_band,
            y: layout.front_rect.y - 2.0,
            w: dim_band,
            h: layout.front_rect.h + 4.0,
        },
    ];
    match projection {
        ProjectionAngle::ThirdAngle => {
            // W & D horizontal dimensions + captions below Front & Right views
            stem_obstacles.push(RectMm {
                x: layout.front_rect.x - 2.0,
                y: layout.front_rect.y - 19.0,
                w: layout.front_rect.w + 4.0,
                h: 19.0,
            });
            stem_obstacles.push(RectMm {
                x: layout.side_rect.x - 2.0,
                y: layout.side_rect.y - 19.0,
                w: layout.side_rect.w + 4.0,
                h: 19.0,
            });
            // TOP VIEW caption
            stem_obstacles.push(RectMm {
                x: layout.top_rect.x,
                y: layout.top_rect.y - 7.5,
                w: layout.top_rect.w,
                h: 7.5,
            });
        }
        ProjectionAngle::FirstAngle => {
            // W & D horizontal dimensions above Front & Left views
            stem_obstacles.push(RectMm {
                x: layout.front_rect.x - 2.0,
                y: layout.front_rect.y1(),
                w: layout.front_rect.w + 4.0,
                h: 14.0,
            });
            stem_obstacles.push(RectMm {
                x: layout.side_rect.x - 2.0,
                y: layout.side_rect.y1(),
                w: layout.side_rect.w + 4.0,
                h: 14.0,
            });
            // View captions below all 3 views
            for r in [layout.front_rect, layout.top_rect, layout.side_rect] {
                stem_obstacles.push(RectMm {
                    x: r.x,
                    y: r.y - 7.5,
                    w: r.w,
                    h: 7.5,
                });
            }
        }
    }
    let mut obstacles: Vec<RectMm> = Vec::with_capacity(view_obstacles.len() + stem_obstacles.len() + 8);
    obstacles.extend_from_slice(&view_obstacles);
    obstacles.extend_from_slice(&stem_obstacles);

    let safe_x0 = 11.5;
    let safe_x1 = layout.title_rect.x - 3.5;
    let safe_y0 = 12.5;
    let safe_y1 = layout.iso_rect.y1() - 2.5;

    let max_leaders = 5usize;
    let mut placed_datum_b = false;

    for group in bore_groups.iter().take(max_leaders) {
        let bore = &group.primary_bore;
        let (own_view_idx, view_rect, proj) = match bore.axis {
            AxisDir::Z => (
                1usize,
                layout.top_rect,
                ViewProjection::TopXY {
                    flip_y: matches!(projection, ProjectionAngle::FirstAngle),
                },
            ),
            AxisDir::Y => (0usize, layout.front_rect, ViewProjection::FrontXZ),
            AxisDir::X => (
                2usize,
                layout.side_rect,
                ViewProjection::SideYZ {
                    look_from_pos_x: matches!(projection, ProjectionAngle::ThirdAngle),
                },
            ),
        };

        let c_loc = proj.project_local(bore.center, bounds);
        let cx = view_rect.x + c_loc[0] * layout.scale_ratio;
        let cy = view_rect.y + c_loc[1] * layout.scale_ratio;
        let r_sheet = (bore.radius_mm as f64 * layout.scale_ratio).max(0.6);

        let attach_fcf = !placed_datum_b;
        let text_w_mm = (group.callout_text.len() as f64) * font_sz * 0.56 / PT_PER_MM + 1.5;
        let fcf_block_w = if attach_fcf {
            if is_a3 { 29.5 } else { 25.5 }
        } else {
            0.0
        };
        let block_w = text_w_mm.max(fcf_block_w);
        let block_below = if attach_fcf { 7.4 } else { 1.6 };
        let block_above = 3.0;
        let shoulder_len = 4.2;

        // Generate prioritized candidate landing points `(go_right, knee_x, knee_y)` around the view
        let mut candidates: Vec<(bool, f64, f64)> = Vec::with_capacity(64);
        let rx_right = view_rect.x1() + 5.5;
        let rx_left = view_rect.x - 5.5;
        let max_tx_right = (safe_x1 - shoulder_len - 1.2 - block_w).max(safe_x0 + 1.0);
        let clamped_cx = (cx + 4.0).clamp(safe_x0 + 1.0, max_tx_right);

        // 1. Directly to the right of view (stepping up & down in 6.5 mm increments)
        for step in 0..8 {
            let dy = step as f64 * 6.5;
            candidates.push((true, rx_right, view_rect.y1() + 4.0 + dy));
            candidates.push((true, rx_right, cy + 5.0 + dy));
            candidates.push((true, rx_right, cy - 5.0 - dy));
        }
        // 2. Directly above or below view (ideal for Side view or wide views)
        for step in 0..8 {
            let dy = step as f64 * 6.5;
            candidates.push((true, clamped_cx, view_rect.y1() + 7.5 + dy));
            candidates.push((true, clamped_cx, view_rect.y - 7.5 - dy));
        }
        // 3. Directly to the left of view
        for step in 0..6 {
            let dy = step as f64 * 6.5;
            candidates.push((false, rx_left, view_rect.y1() + 4.0 + dy));
            candidates.push((false, rx_left, cy + 5.0 + dy));
            candidates.push((false, rx_left, cy - 5.0 - dy));
        }
        // 4. Open quadrant above Side view (ThirdAngle) or below Side view (FirstAngle)
        let open_y = match projection {
            ProjectionAngle::ThirdAngle => layout.side_rect.y1() + 14.0,
            ProjectionAngle::FirstAngle => layout.side_rect.y - 16.0,
        };
        let open_x = (layout.side_rect.x).clamp(safe_x0 + 1.0, max_tx_right);
        for step in 0..10 {
            let dy = step as f64 * 7.0;
            candidates.push((true, open_x, open_y + dy));
            candidates.push((true, open_x, open_y - dy));
        }

        let eval_candidate = |go_right: bool, kx: f64, ky: f64| -> Option<(f64, RectMm, bool)> {
            let sh_x1 = if go_right {
                kx + shoulder_len
            } else {
                kx - shoulder_len
            };
            let tx = if go_right {
                sh_x1 + 1.2
            } else {
                sh_x1 - block_w - 1.2
            };
            let bbox = RectMm {
                x: tx.min(kx) - 0.8,
                y: ky - block_below,
                w: (tx + block_w).max(kx) - tx.min(kx) + 1.6,
                h: block_below + block_above,
            };
            if bbox.x < safe_x0 || bbox.x1() > safe_x1 || bbox.y < safe_y0 || bbox.y1() > safe_y1 {
                return None;
            }
            if obstacles.iter().any(|ob| ob.intersects(bbox)) {
                return None;
            }
            // Check whether the angled leader stem crosses any text/dimension obstacle or another view
            let to_kx = kx - cx;
            let to_ky = ky - cy;
            let to_len = to_kx.hypot(to_ky).max(0.1);
            let rx = cx + r_sheet * (to_kx / to_len);
            let ry = cy + r_sheet * (to_ky / to_len);
            let stem_crosses = stem_obstacles
                .iter()
                .any(|ob| seg_intersects_rect(rx, ry, kx, ky, *ob))
                || view_obstacles
                    .iter()
                    .enumerate()
                    .any(|(vi, ob)| vi != own_view_idx && seg_intersects_rect(rx, ry, kx, ky, *ob));
            Some((tx, bbox, stem_crosses))
        };

        let chosen = candidates
            .iter()
            .filter_map(|&(gr, kx, ky)| {
                let (tx, bbox, stem_crosses) = eval_candidate(gr, kx, ky)?;
                let dist = (kx - cx).hypot(ky - cy);
                // Strictly prefer zero-crossing stems (+500 mm penalty if a stem crosses text/dims)
                let score = dist + if stem_crosses { 500.0 } else { 0.0 };
                Some((score, gr, kx, ky, tx, bbox))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));

        let (go_right, mut target_x, target_y, tx, placed_bbox) =
            if let Some((_, gr, kx, ky, tx, bbox)) = chosen {
                (gr, kx, ky, tx, bbox)
            } else {
                // Safe clamped fallback inside orthographic bounds
                let ky = (view_rect.y1() + 8.0).clamp(safe_y0 + block_below, safe_y1 - block_above);
                let kx = clamped_cx;
                let tx = (kx + shoulder_len + 1.2).min((safe_x1 - block_w).max(safe_x0));
                let bbox = RectMm {
                    x: kx - 0.8,
                    y: ky - block_below,
                    w: block_w + shoulder_len + 2.8,
                    h: block_below + block_above,
                };
                (true, kx, ky, tx, bbox)
            };

        let padded_placed = placed_bbox.padded(0.8);
        obstacles.push(padded_placed);
        stem_obstacles.push(padded_placed);

        // Compute rim anchor directly along direction from bore center toward landing knee
        let to_knee_x = target_x - cx;
        let to_knee_y = target_y - cy;
        let to_knee_len = to_knee_x.hypot(to_knee_y).max(0.1);
        let rim_x = cx + r_sheet * (to_knee_x / to_knee_len);
        let rim_y = cy + r_sheet * (to_knee_y / to_knee_len);

        if (target_x - rim_x).hypot(target_y - rim_y) < 3.0 {
            target_x = if go_right {
                (rim_x + 3.5).min(max_tx_right)
            } else {
                (rim_x - 3.5).max(safe_x0 + shoulder_len + 1.2 + block_w)
            };
        }

        // Leader arrow + angled stem + horizontal landing shoulder
        let stem_dx = target_x - rim_x;
        let stem_dy = target_y - rim_y;
        let stem_len = stem_dx.hypot(stem_dy).max(0.1);
        let dir_x = stem_dx / stem_len;
        let dir_y = stem_dy / stem_len;

        pdf_line_mm(buf, rim_x, rim_y, target_x, target_y, 0.28, INK_DIM);
        draw_arrowhead_mm(buf, rim_x, rim_y, dir_x, dir_y, 2.3, 0.50, INK_DIM);

        let sh_x1 = if go_right {
            target_x + shoulder_len
        } else {
            target_x - shoulder_len
        };
        pdf_line_mm(buf, target_x, target_y, sh_x1, target_y, 0.28, INK_DIM);

        // Callout text placed cleanly past shoulder
        set_fill_rgb(buf, INK_PRIMARY);
        pdf_text_mm(
            buf,
            "F2",
            font_sz,
            tx,
            target_y - 0.8,
            &group.callout_text,
        );

        // Attach Datum B + Perpendicularity Feature Control Frame to the primary precision/bearing bore!
        if attach_fcf {
            placed_datum_b = true;
            datum_count += 1;

            let fcf_x = tx.clamp(safe_x0, (safe_x1 - fcf_block_w).max(safe_x0));
            let fcf_y = target_y - 6.6;
            let fcf_w = draw_perp_fcf(buf, fcf_x, fcf_y, "0.02", "A", paper);

            let db_x = fcf_x + fcf_w + 2.8;
            let db_y = fcf_y + 2.2;
            pdf_line_mm(buf, fcf_x + fcf_w, db_y, db_x, db_y, 0.28, INK_DIM);
            draw_datum_flag_right(buf, db_x, db_y, "B", paper);
        }
    }

    datum_count
}

/// Liang–Barsky 2D segment-vs-AABB intersection check for collision-free leader stems.
fn seg_intersects_rect(x0: f64, y0: f64, x1: f64, y1: f64, r: RectMm) -> bool {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    let checks = [
        (-dx, x0 - r.x),
        (dx, r.x1() - x0),
        (-dy, y0 - r.y),
        (dy, r.y1() - y0),
    ];
    for (p, q) in checks {
        if p.abs() < 1e-9 {
            if q < 0.0 {
                return false;
            }
        } else {
            let t = q / p;
            if p < 0.0 {
                if t > t1 {
                    return false;
                }
                if t > t0 {
                    t0 = t;
                }
            } else {
                if t < t0 {
                    return false;
                }
                if t < t1 {
                    t1 = t;
                }
            }
        }
    }
    t0 <= t1
}

fn draw_datum_symbol_down(
    buf: &mut String,
    x: f64,
    y_plane: f64,
    letter: &str,
    paper: DrawingPaperSize,
) {
    let tri_h = 2.2;
    let tri_hw = 1.6;
    let stem = 2.6;
    let box_sz = if matches!(paper, DrawingPaperSize::A3Landscape) {
        4.6
    } else {
        4.0
    };

    // Filled dark datum triangle sitting flat on the datum plane
    set_fill_rgb(buf, INK_PRIMARY);
    let _ = writeln!(
        buf,
        "{:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l f",
        (x - tri_hw) * PT_PER_MM,
        y_plane * PT_PER_MM,
        (x + tri_hw) * PT_PER_MM,
        y_plane * PT_PER_MM,
        x * PT_PER_MM,
        (y_plane - tri_h) * PT_PER_MM
    );
    // Vertical stem to datum square box
    let box_top = y_plane - tri_h - stem;
    pdf_line_mm(buf, x, y_plane - tri_h, x, box_top, 0.35, INK_PRIMARY);
    pdf_rect_fill_mm(buf, x - box_sz * 0.5, box_top - box_sz, box_sz, box_sz, [1.0, 1.0, 1.0]);
    pdf_rect_stroke_mm(
        buf,
        x - box_sz * 0.5,
        box_top - box_sz,
        box_sz,
        box_sz,
        0.45,
        INK_PRIMARY,
    );
    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_centered_mm(
        buf,
        "F2",
        if matches!(paper, DrawingPaperSize::A3Landscape) {
            7.2
        } else {
            6.2
        },
        x,
        box_top - box_sz + 1.2,
        letter,
    );
}

fn draw_datum_flag_right(
    buf: &mut String,
    x_tip: f64,
    y_mid: f64,
    letter: &str,
    paper: DrawingPaperSize,
) {
    let box_sz = if matches!(paper, DrawingPaperSize::A3Landscape) {
        4.4
    } else {
        3.8
    };
    pdf_rect_fill_mm(buf, x_tip, y_mid - box_sz * 0.5, box_sz, box_sz, [1.0, 1.0, 1.0]);
    pdf_rect_stroke_mm(
        buf,
        x_tip,
        y_mid - box_sz * 0.5,
        box_sz,
        box_sz,
        0.45,
        INK_PRIMARY,
    );
    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_centered_mm(
        buf,
        "F2",
        if matches!(paper, DrawingPaperSize::A3Landscape) {
            7.0
        } else {
            6.0
        },
        x_tip + box_sz * 0.5,
        y_mid - 1.0,
        letter,
    );
}

/// Draw crisp ISO 1101 / ASME Y14.5 perpendicularity Feature Control Frame: `[ _|_ | tol | datum ]`.
/// Returns total width in mm.
fn draw_perp_fcf(
    buf: &mut String,
    x: f64,
    y: f64,
    tol_val: &str,
    datum: &str,
    paper: DrawingPaperSize,
) -> f64 {
    let h = if matches!(paper, DrawingPaperSize::A3Landscape) {
        4.6
    } else {
        4.0
    };
    let w1 = h + 0.6;
    let w2 = if matches!(paper, DrawingPaperSize::A3Landscape) {
        11.0
    } else {
        9.5
    };
    let w3 = h + 0.4;
    let total_w = w1 + w2 + w3;
    let fsz = if matches!(paper, DrawingPaperSize::A3Landscape) {
        6.4
    } else {
        5.5
    };

    pdf_rect_fill_mm(buf, x, y, total_w, h, [1.0, 1.0, 1.0]);
    pdf_rect_stroke_mm(buf, x, y, total_w, h, 0.40, INK_PRIMARY);
    pdf_line_mm(buf, x + w1, y, x + w1, y + h, 0.35, INK_PRIMARY);
    pdf_line_mm(buf, x + w1 + w2, y, x + w1 + w2, y + h, 0.35, INK_PRIMARY);

    // Real vector perpendicularity symbol inside compartment 1
    let sym_cx = x + w1 * 0.5;
    let sym_y0 = y + 1.0;
    let sym_y1 = y + h - 1.0;
    let sym_hw = (w1 - 2.0) * 0.5;
    pdf_line_mm(buf, sym_cx - sym_hw, sym_y0, sym_cx + sym_hw, sym_y0, 0.45, INK_PRIMARY);
    pdf_line_mm(buf, sym_cx, sym_y0, sym_cx, sym_y1, 0.45, INK_PRIMARY);

    // Tolerance zone & primary datum reference
    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_centered_mm(buf, "F1", fsz, x + w1 + w2 * 0.5, y + 1.2, tol_val);
    pdf_text_centered_mm(buf, "F2", fsz, x + w1 + w2 + w3 * 0.5, y + 1.2, datum);

    total_w
}

fn draw_flatness_fcf(
    buf: &mut String,
    x: f64,
    y: f64,
    tol_val: &str,
    paper: DrawingPaperSize,
) {
    let h = if matches!(paper, DrawingPaperSize::A3Landscape) {
        4.6
    } else {
        4.0
    };
    let w1 = h + 1.2;
    let w2 = 10.0;
    let total_w = w1 + w2;
    let fsz = if matches!(paper, DrawingPaperSize::A3Landscape) {
        6.4
    } else {
        5.5
    };

    pdf_rect_fill_mm(buf, x, y, total_w, h, [1.0, 1.0, 1.0]);
    pdf_rect_stroke_mm(buf, x, y, total_w, h, 0.40, INK_PRIMARY);
    pdf_line_mm(buf, x + w1, y, x + w1, y + h, 0.35, INK_PRIMARY);

    // Vector flatness parallelogram symbol
    let px0 = x + 1.0;
    let py0 = y + 1.1;
    let pw = w1 - 2.6;
    let ph = h - 2.2;
    let _ = writeln!(
        buf,
        "0.45 w {:.3} {:.3} {:.3} RG {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l {:.2} {:.2} l h S",
        INK_PRIMARY[0],
        INK_PRIMARY[1],
        INK_PRIMARY[2],
        px0 * PT_PER_MM,
        py0 * PT_PER_MM,
        (px0 + pw) * PT_PER_MM,
        py0 * PT_PER_MM,
        (px0 + pw + 0.9) * PT_PER_MM,
        (py0 + ph) * PT_PER_MM,
        (px0 + 0.9) * PT_PER_MM,
        (py0 + ph) * PT_PER_MM
    );

    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_centered_mm(buf, "F1", fsz, x + w1 + w2 * 0.5, y + 1.2, tol_val);
}

// ============================================================================
// Compact BOM Table & Classic ISO 7200 / ASME Y14.1 Title Block
// ============================================================================

fn draw_bom_table(buf: &mut String, fab: &FabReport, rect: RectMm, paper: DrawingPaperSize) {
    if rect.h <= 1.0 || fab.bom.is_empty() {
        return;
    }
    let is_a3 = matches!(paper, DrawingPaperSize::A3Landscape);
    let max_rows = if is_a3 { 8usize } else { 6usize };
    let title_h = if is_a3 { 5.4 } else { 4.4 };
    let hdr_h = if is_a3 { 5.8 } else { 4.8 };
    let row_h = if is_a3 { 5.2 } else { 4.2 };
    let f_hdr = if is_a3 { 6.2 } else { 5.3 };
    let f_row = if is_a3 { 6.0 } else { 5.1 };

    // Outer table background & crisp frame
    pdf_rect_fill_mm(buf, rect.x, rect.y, rect.w, rect.h, [1.0, 1.0, 1.0]);
    pdf_rect_stroke_mm(buf, rect.x, rect.y, rect.w, rect.h, 0.70, INK_PRIMARY);

    // Top BOM banner
    let title_y = rect.y1() - title_h;
    pdf_rect_fill_mm(buf, rect.x, title_y, rect.w, title_h, FILL_HEADER);
    pdf_line_mm(buf, rect.x, title_y, rect.x1(), title_y, 0.45, INK_PRIMARY);
    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_mm(buf, "F2", f_hdr + 0.4, rect.x + 2.5, title_y + 1.5, "BILL OF MATERIALS");

    // Column fractions: ITEM | PART | PROCESS / MATERIAL | QTY | MASS
    let col_fracs = [0.0, 0.08, 0.43, 0.77, 0.86, 1.0];
    let col_x = |i: usize| rect.x + rect.w * col_fracs[i];

    // Header row
    let hdr_y = title_y - hdr_h;
    pdf_rect_fill_mm(buf, rect.x, hdr_y, rect.w, hdr_h, [0.14, 0.20, 0.30]);
    set_fill_rgb(buf, [1.0, 1.0, 1.0]);
    let headers = ["ITEM", "PART", "PROCESS / MATERIAL", "QTY", "MASS"];
    for (i, &h_lbl) in headers.iter().enumerate() {
        pdf_text_mm(buf, "F2", f_hdr, col_x(i) + 1.5, hdr_y + 1.7, h_lbl);
    }

    let overflow = fab.bom.len() > max_rows;
    let show_count = if overflow {
        max_rows - 1
    } else {
        fab.bom.len()
    };

    let part_chars = if is_a3 { 44 } else { 32 };
    let spec_chars = if is_a3 { 40 } else { 28 };

    let mut cur_y = hdr_y - row_h;
    for (idx, row) in fab.bom.iter().take(show_count).enumerate() {
        if idx % 2 == 1 {
            pdf_rect_fill_mm(buf, rect.x, cur_y, rect.w, row_h, FILL_STRIPE);
        }
        pdf_line_mm(buf, rect.x, cur_y, rect.x1(), cur_y, 0.25, INK_BORDER_THIN);
        set_fill_rgb(buf, INK_PRIMARY);

        let proc_mat = format!("{} | {}", row.kind, row.spec);
        pdf_text_mm(buf, "F3", f_row, col_x(0) + 1.6, cur_y + 1.5, &format!("{:02}", idx + 1));
        pdf_text_mm(
            buf,
            "F1",
            f_row,
            col_x(1) + 1.5,
            cur_y + 1.5,
            &truncate_clean(&row.part_name, part_chars),
        );
        pdf_text_mm(
            buf,
            "F1",
            f_row - 0.3,
            col_x(2) + 1.5,
            cur_y + 1.5,
            &truncate_clean(&proc_mat, spec_chars),
        );
        pdf_text_mm(buf, "F1", f_row, col_x(3) + 1.8, cur_y + 1.5, &format!("{}", row.qty));
        pdf_text_mm(
            buf,
            "F3",
            f_row - 0.2,
            col_x(4) + 1.2,
            cur_y + 1.5,
            &format!("{:.1}g", row.mass_g),
        );

        cur_y -= row_h;
    }

    if overflow {
        let extra = fab.bom.len() - show_count;
        pdf_rect_fill_mm(buf, rect.x, cur_y, rect.w, row_h, FILL_HEADER);
        set_fill_rgb(buf, INK_MUTED);
        pdf_text_mm(buf, "F2", f_row, col_x(0) + 1.6, cur_y + 1.5, "...");
        pdf_text_mm(
            buf,
            "F2",
            f_row,
            col_x(1) + 1.5,
            cur_y + 1.5,
            &format!("+{extra} more BOM items"),
        );
    }

    // Vertical column dividers spanning data & header rows
    for i in 1..5 {
        pdf_line_mm(buf, col_x(i), rect.y, col_x(i), title_y, 0.30, INK_BORDER_THIN);
    }
}

fn draw_title_block(
    buf: &mut String,
    doc: &PartDoc,
    opts: &DrawingOptions,
    scale_label: &str,
    total_mass_g: f32,
    rect: RectMm,
) {
    let is_a3 = matches!(opts.paper, DrawingPaperSize::A3Landscape);
    let f_cap = if is_a3 { 5.2 } else { 4.5 };
    let f_val = if is_a3 { 7.6 } else { 6.3 };
    let f_title = if is_a3 { 10.5 } else { 8.4 };

    // Crisp white background & heavy ISO outer frame
    pdf_rect_fill_mm(buf, rect.x, rect.y, rect.w, rect.h, [1.0, 1.0, 1.0]);

    // 3 horizontal bands (top: Title/Rev/Sheet, mid: Material/Mass/Scale/Projection, bot: Units/Tol/Drawn/Date)
    let h_bot = rect.h * 0.30;
    let h_mid = rect.h * 0.32;
    let y_mid = rect.y + h_bot;
    let y_top = y_mid + h_mid;
    let h_top = rect.y1() - y_top;

    // Subtle shaded header band behind Drawing Title
    pdf_rect_fill_mm(buf, rect.x, y_top, rect.w, h_top, FILL_HEADER);

    // Outer border & horizontal dividers
    pdf_rect_stroke_mm(buf, rect.x, rect.y, rect.w, rect.h, 0.90, INK_PRIMARY);
    pdf_line_mm(buf, rect.x, y_top, rect.x1(), y_top, 0.65, INK_PRIMARY);
    pdf_line_mm(buf, rect.x, y_mid, rect.x1(), y_mid, 0.45, INK_PRIMARY);

    // --- TOP BAND: TITLE | REV | SHEET ---
    let x_rev = rect.x + rect.w * 0.75;
    let x_sheet = rect.x + rect.w * 0.87;
    pdf_line_mm(buf, x_rev, y_top, x_rev, rect.y1(), 0.45, INK_PRIMARY);
    pdf_line_mm(buf, x_sheet, y_top, x_sheet, rect.y1(), 0.45, INK_PRIMARY);

    draw_tb_field(
        buf,
        rect.x,
        y_top,
        h_top,
        "TITLE",
        &truncate_clean(&doc.title, if is_a3 { 36 } else { 26 }),
        f_cap,
        f_title,
        true,
    );
    draw_tb_field(
        buf,
        x_rev,
        y_top,
        h_top,
        "REV",
        &format!("REV {}", opts.revision),
        f_cap,
        f_val,
        true,
    );
    draw_tb_field(
        buf,
        x_sheet,
        y_top,
        h_top,
        "SHEET",
        "1 OF 1",
        f_cap,
        f_val,
        true,
    );

    // --- MIDDLE BAND: MATERIAL | MASS | SCALE | PROJECTION SYMBOL ---
    let x_mass = rect.x + rect.w * 0.38;
    let x_scale = rect.x + rect.w * 0.58;
    let x_proj = rect.x + rect.w * 0.75;
    pdf_line_mm(buf, x_mass, y_mid, x_mass, y_top, 0.40, INK_PRIMARY);
    pdf_line_mm(buf, x_scale, y_mid, x_scale, y_top, 0.40, INK_PRIMARY);
    pdf_line_mm(buf, x_proj, y_mid, x_proj, y_top, 0.40, INK_PRIMARY);

    draw_tb_field(
        buf,
        rect.x,
        y_mid,
        h_mid,
        "MATERIAL",
        &truncate_clean(&doc.material, if is_a3 { 24 } else { 18 }),
        f_cap,
        f_val,
        true,
    );
    draw_tb_field(
        buf,
        x_mass,
        y_mid,
        h_mid,
        "MASS",
        &format!("{total_mass_g:.1} g"),
        f_cap,
        f_val,
        false,
    );
    draw_tb_field(
        buf,
        x_scale,
        y_mid,
        h_mid,
        "SCALE",
        scale_label,
        f_cap,
        f_val + 0.5,
        true,
    );

    // Projection cell caption + authentic ISO 128 / ASME Y14.5 vector projection cone symbol
    set_fill_rgb(buf, INK_MUTED);
    pdf_text_mm(
        buf,
        "F2",
        f_cap,
        x_proj + 1.8,
        y_top - 2.6,
        opts.projection.label(),
    );
    draw_projection_symbol(
        buf,
        x_proj + 3.0,
        y_mid + 1.2,
        (rect.x1() - x_proj) - 6.0,
        h_mid - 4.2,
        opts.projection,
    );

    // --- BOTTOM BAND: UNITS | GENERAL TOLERANCE | DRAWN BY | DATE / SIZE ---
    let x_tol = rect.x + rect.w * 0.25;
    let x_drawn = rect.x + rect.w * 0.58;
    let x_date = rect.x + rect.w * 0.78;
    pdf_line_mm(buf, x_tol, rect.y, x_tol, y_mid, 0.40, INK_PRIMARY);
    pdf_line_mm(buf, x_drawn, rect.y, x_drawn, y_mid, 0.40, INK_PRIMARY);
    pdf_line_mm(buf, x_date, rect.y, x_date, y_mid, 0.40, INK_PRIMARY);

    draw_tb_field(
        buf,
        rect.x,
        rect.y,
        h_bot,
        "UNITS",
        "MILLIMETERS",
        f_cap,
        f_val - 0.5,
        false,
    );
    draw_tb_field(
        buf,
        x_tol,
        rect.y,
        h_bot,
        "GENERAL TOLERANCES",
        &truncate_clean(&opts.general_tolerance, 22),
        f_cap,
        f_val - 0.4,
        false,
    );
    draw_tb_field(
        buf,
        x_drawn,
        rect.y,
        h_bot,
        "DRAWN BY",
        &truncate_clean(&opts.drawn_by, 14),
        f_cap,
        f_val - 0.4,
        false,
    );
    draw_tb_field(
        buf,
        x_date,
        rect.y,
        h_bot,
        &format!("SIZE {} | DATE", opts.paper.code()),
        &current_utc_date_iso(),
        f_cap,
        f_val - 0.6,
        false,
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_tb_field(
    buf: &mut String,
    x: f64,
    y: f64,
    h: f64,
    caption: &str,
    value: &str,
    f_cap: f64,
    f_val: f64,
    bold_val: bool,
) {
    set_fill_rgb(buf, INK_MUTED);
    pdf_text_mm(buf, "F2", f_cap, x + 1.8, y + h - 2.6, caption);
    set_fill_rgb(buf, INK_PRIMARY);
    let font = if bold_val { "F2" } else { "F1" };
    pdf_text_mm(buf, font, f_val, x + 1.8, y + 2.2, value);
}

/// Draw exact ISO 128-30 / ASME Y14.5 vector Third-Angle or First-Angle Projection Cone Symbol.
fn draw_projection_symbol(
    buf: &mut String,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
    projection: ProjectionAngle,
) {
    let cy = y + h * 0.5;
    let r_big = (h * 0.44).min(w * 0.16);
    let r_small = r_big * 0.52;
    let cone_w = r_big * 2.2;
    let gap = r_big * 0.9;
    let total = r_big * 2.0 + gap + cone_w;
    let start_x = x + (w - total) * 0.5;

    // Horizontal & vertical chain-dash centerlines
    let _ = writeln!(
        buf,
        "q [4 1.5 1 1.5] 0 d 0.22 w {:.3} {:.3} {:.3} RG",
        INK_CENTERLINE[0], INK_CENTERLINE[1], INK_CENTERLINE[2]
    );
    let _ = writeln!(
        buf,
        "{:.2} {:.2} m {:.2} {:.2} l S",
        (start_x - 1.5) * PT_PER_MM,
        cy * PT_PER_MM,
        (start_x + total + 1.5) * PT_PER_MM,
        cy * PT_PER_MM
    );

    let (circ_cx, trap_x0, small_on_left) = match projection {
        // Third-Angle: concentric circles on LEFT, trapezoid on RIGHT with SMALL end facing circles
        ProjectionAngle::ThirdAngle => (start_x + r_big, start_x + r_big * 2.0 + gap, true),
        // First-Angle: trapezoid on LEFT with BIG end facing circles, concentric circles on RIGHT
        ProjectionAngle::FirstAngle => (start_x + cone_w + gap + r_big, start_x, true),
    };

    let _ = writeln!(
        buf,
        "{:.2} {:.2} m {:.2} {:.2} l S",
        circ_cx * PT_PER_MM,
        (cy - r_big - 1.2) * PT_PER_MM,
        circ_cx * PT_PER_MM,
        (cy + r_big + 1.2) * PT_PER_MM
    );
    buf.push_str("Q\n");

    // Concentric circles (exact 4-segment cubic Bezier)
    pdf_circle_bezier_mm(buf, circ_cx, cy, r_big, 0.45, INK_PRIMARY);
    pdf_circle_bezier_mm(buf, circ_cx, cy, r_small, 0.45, INK_PRIMARY);

    // Truncated cone trapezoid
    let (h_left, h_right) = if small_on_left {
        (r_small, r_big)
    } else {
        (r_big, r_small)
    };
    let x0 = trap_x0 * PT_PER_MM;
    let x1 = (trap_x0 + cone_w) * PT_PER_MM;
    let _ = writeln!(
        buf,
        "0.45 w {:.3} {:.3} {:.3} RG {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l {:.2} {:.2} l h S",
        INK_PRIMARY[0],
        INK_PRIMARY[1],
        INK_PRIMARY[2],
        x0,
        (cy - h_left) * PT_PER_MM,
        x1,
        (cy - h_right) * PT_PER_MM,
        x1,
        (cy + h_right) * PT_PER_MM,
        x0,
        (cy + h_left) * PT_PER_MM
    );
}

/// Pure-Rust UTC `YYYY-MM-DD` date via Howard Hinnant's civil-from-days algorithm (zero deps).
fn current_utc_date_iso() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let z = secs.div_euclid(86_400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };
    format!("{year:04}-{m:02}-{d:02}")
}

// ============================================================================
// Pure-Rust Vector PDF Primitives & `%PDF-1.4` Assembler
// ============================================================================

fn set_fill_rgb(buf: &mut String, rgb: [f64; 3]) {
    let _ = writeln!(buf, "{:.3} {:.3} {:.3} rg", rgb[0], rgb[1], rgb[2]);
}

fn pdf_rect_fill_mm(buf: &mut String, x: f64, y: f64, w: f64, h: f64, rgb: [f64; 3]) {
    let _ = writeln!(
        buf,
        "{:.3} {:.3} {:.3} rg {:.2} {:.2} {:.2} {:.2} re f",
        rgb[0],
        rgb[1],
        rgb[2],
        x * PT_PER_MM,
        y * PT_PER_MM,
        w * PT_PER_MM,
        h * PT_PER_MM
    );
}

fn pdf_rect_stroke_mm(buf: &mut String, x: f64, y: f64, w: f64, h: f64, lw: f64, rgb: [f64; 3]) {
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG {:.2} {:.2} {:.2} {:.2} re S",
        rgb[0],
        rgb[1],
        rgb[2],
        x * PT_PER_MM,
        y * PT_PER_MM,
        w * PT_PER_MM,
        h * PT_PER_MM
    );
}

fn pdf_line_mm(
    buf: &mut String,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    lw: f64,
    rgb: [f64; 3],
) {
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG {:.2} {:.2} m {:.2} {:.2} l S",
        rgb[0],
        rgb[1],
        rgb[2],
        x0 * PT_PER_MM,
        y0 * PT_PER_MM,
        x1 * PT_PER_MM,
        y1 * PT_PER_MM
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_arrowhead_mm(
    buf: &mut String,
    tip_x: f64,
    tip_y: f64,
    back_dx: f64,
    back_dy: f64,
    len_mm: f64,
    half_w_mm: f64,
    rgb: [f64; 3],
) {
    let px = -back_dy;
    let py = back_dx;
    let bx = tip_x + back_dx * len_mm;
    let by = tip_y + back_dy * len_mm;
    let l_x = bx + px * half_w_mm;
    let l_y = by + py * half_w_mm;
    let r_x = bx - px * half_w_mm;
    let r_y = by - py * half_w_mm;
    set_fill_rgb(buf, rgb);
    let _ = writeln!(
        buf,
        "{:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l f",
        tip_x * PT_PER_MM,
        tip_y * PT_PER_MM,
        l_x * PT_PER_MM,
        l_y * PT_PER_MM,
        r_x * PT_PER_MM,
        r_y * PT_PER_MM
    );
}

fn pdf_circle_bezier_mm(buf: &mut String, cx: f64, cy: f64, r: f64, lw: f64, rgb: [f64; 3]) {
    let cx = cx * PT_PER_MM;
    let cy = cy * PT_PER_MM;
    let r = r * PT_PER_MM;
    let k = r * BEZIER_CIRCLE_KAPPA;
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG",
        rgb[0], rgb[1], rgb[2]
    );
    let _ = writeln!(buf, "{:.2} {:.2} m", cx + r, cy);
    let _ = writeln!(
        buf,
        "{:.2} {:.2} {:.2} {:.2} {:.2} {:.2} c",
        cx + r,
        cy + k,
        cx + k,
        cy + r,
        cx,
        cy + r
    );
    let _ = writeln!(
        buf,
        "{:.2} {:.2} {:.2} {:.2} {:.2} {:.2} c",
        cx - k,
        cy + r,
        cx - r,
        cy + k,
        cx - r,
        cy
    );
    let _ = writeln!(
        buf,
        "{:.2} {:.2} {:.2} {:.2} {:.2} {:.2} c",
        cx - r,
        cy - k,
        cx - k,
        cy - r,
        cx,
        cy - r
    );
    let _ = writeln!(
        buf,
        "{:.2} {:.2} {:.2} {:.2} {:.2} {:.2} c h S",
        cx + k,
        cy - r,
        cx + r,
        cy - k,
        cx + r,
        cy
    );
}

fn pdf_text_mm(buf: &mut String, font: &str, size: f64, x_mm: f64, y_mm: f64, text: &str) {
    let _ = writeln!(
        buf,
        "BT /{font} {size:.1} Tf {:.2} {:.2} Td ({}) Tj ET",
        x_mm * PT_PER_MM,
        y_mm * PT_PER_MM,
        pdf_escape(text)
    );
}

fn pdf_text_centered_mm(
    buf: &mut String,
    font: &str,
    size: f64,
    cx_mm: f64,
    y_mm: f64,
    text: &str,
) {
    let clean = sanitize_winansi(text);
    let char_factor = match font {
        "F3" => 0.60,
        "F2" => 0.56,
        _ => 0.53,
    };
    let est_w_mm = (clean.len() as f64 * size * char_factor) / PT_PER_MM;
    pdf_text_mm(buf, font, size, cx_mm - est_w_mm * 0.5, y_mm, &clean);
}

fn truncate_clean(s: &str, max_chars: usize) -> String {
    let clean = sanitize_winansi(s);
    if clean.len() <= max_chars {
        return clean;
    }
    let keep = max_chars.saturating_sub(3);
    format!("{}...", &clean[..keep])
}

/// Sanitize Unicode engineering glyphs to clean PDF WinAnsi / ASCII text with zero tofu glyphs.
fn sanitize_winansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 8);
    for ch in s.chars() {
        match ch {
            'Ø' | 'ø' => out.push_str("Dia "),
            '±' => out.push_str("+/-"),
            '×' => out.push('x'),
            '°' => out.push_str("deg"),
            '·' => out.push('|'),
            '²' => out.push_str("^2"),
            '³' => out.push_str("^3"),
            'µ' | 'μ' => out.push('u'),
            '≥' => out.push_str(">="),
            '≤' => out.push_str("<="),
            '—' | '–' => out.push('-'),
            '\n' | '\r' | '\t' => out.push(' '),
            c if c.is_ascii() && (0x20..=0x7E).contains(&(c as u8)) => out.push(c),
            _ => out.push(' '),
        }
    }
    out
}

fn pdf_escape(s: &str) -> String {
    let clean = sanitize_winansi(s);
    let mut out = String::with_capacity(clean.len() + 8);
    for ch in clean.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '(' => out.push_str("\\("),
            ')' => out.push_str("\\)"),
            c => out.push(c),
        }
    }
    out
}

/// Assemble valid `%PDF-1.4` bytes with exact 20-byte `xref` table, `trailer`, `startxref`, `%%EOF`.
fn assemble_pdf_1_4(page_streams: &[String], page_w_pt: f64, page_h_pt: f64) -> Vec<u8> {
    let n_pages = page_streams.len();
    let total_objs = 5 + 2 * n_pages;
    let mut offsets: Vec<usize> = vec![0; total_objs + 1];
    let mut out: Vec<u8> = Vec::with_capacity(32768);

    out.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");

    let push_obj = |out: &mut Vec<u8>, offsets: &mut [usize], id: usize, body: &[u8]| {
        offsets[id] = out.len();
        out.extend_from_slice(format!("{id} 0 obj\n").as_bytes());
        out.extend_from_slice(body);
        if !body.ends_with(b"\n") {
            out.push(b'\n');
        }
        out.extend_from_slice(b"endobj\n");
    };

    // 1: Catalog
    push_obj(
        &mut out,
        &mut offsets,
        1,
        b"<< /Type /Catalog /Pages 2 0 R >>",
    );

    // 2: Pages
    let kids: Vec<String> = (0..n_pages).map(|i| format!("{} 0 R", 7 + 2 * i)).collect();
    let pages_dict = format!(
        "<< /Type /Pages /Kids [ {} ] /Count {} >>",
        kids.join(" "),
        n_pages
    );
    push_obj(&mut out, &mut offsets, 2, pages_dict.as_bytes());

    // 3..5: Standard Type1 Base-14 fonts
    push_obj(
        &mut out,
        &mut offsets,
        3,
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
    );
    push_obj(
        &mut out,
        &mut offsets,
        4,
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>",
    );
    push_obj(
        &mut out,
        &mut offsets,
        5,
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Courier >>",
    );

    for (i, stream_str) in page_streams.iter().enumerate() {
        let content_id = 6 + 2 * i;
        let page_id = 7 + 2 * i;
        let trimmed = stream_str.trim_end_matches(['\r', '\n']);
        let stream_bytes = trimmed.as_bytes();

        let mut content_obj = Vec::with_capacity(stream_bytes.len() + 64);
        content_obj.extend_from_slice(
            format!("<< /Length {} >>\nstream\n", stream_bytes.len()).as_bytes(),
        );
        content_obj.extend_from_slice(stream_bytes);
        content_obj.extend_from_slice(b"\nendstream");
        push_obj(&mut out, &mut offsets, content_id, &content_obj);

        let page_dict = format!(
            "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {page_w_pt:.2} {page_h_pt:.2}] /Resources << /Font << /F1 3 0 R /F2 4 0 R /F3 5 0 R >> >> /Contents {content_id} 0 R >>"
        );
        push_obj(&mut out, &mut offsets, page_id, page_dict.as_bytes());
    }

    let xref_offset = out.len();
    out.extend_from_slice(format!("xref\n0 {}\n", total_objs + 1).as_bytes());
    out.extend_from_slice(b"0000000000 65535 f \n");
    for &off in offsets.iter().skip(1) {
        out.extend_from_slice(format!("{off:010} 00000 n \n").as_bytes());
    }

    out.extend_from_slice(
        format!(
            "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref_offset}\n%%EOF\n",
            total_objs + 1
        )
        .as_bytes(),
    );

    out
}
