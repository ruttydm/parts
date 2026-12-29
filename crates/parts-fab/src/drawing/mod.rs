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

mod annotate;
mod bores;
mod hlr;
mod layout;
mod pdf;

use crate::FabReport;
use annotate::{draw_bore_callouts_and_gdt, draw_overall_dimensions};
use bores::{AxisDir, extract_inward_bores, group_bores};
use hlr::{
    ViewProjection, build_tri_edge_map, compute_view_hlr, render_isometric_view, render_ortho_view,
};
use layout::{compute_sheet_layout, draw_bom_table, draw_sheet_frame, draw_title_block};
use parts_geom::{Aabb, MeshBvh, SceneMesh, Vec3};
use parts_lang::PartDoc;
use pdf::{PT_PER_MM, assemble_pdf_1_4};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;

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
            label: g.callout_text,
            value_mm: g.diameter_mm,
            tolerance: g.tolerance,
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
    let bore_callouts: Vec<String> = bore_groups.iter().map(|g| g.callout_text.clone()).collect();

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
        front_hlr.visible_count() + top_hlr.visible_count() + side_hlr.visible_count();
    let total_hidden = front_hlr.hidden_count() + top_hlr.hidden_count() + side_hlr.hidden_count();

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

    // 4. Place width, height and depth dimensions in the view margins.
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
