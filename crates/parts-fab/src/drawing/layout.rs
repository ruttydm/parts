//! Select an ISO 5455 scale, position the views and draw the sheet frame, BOM and title block.

use super::pdf::{
    PT_PER_MM, pdf_circle_bezier_mm, pdf_line_mm, pdf_rect_fill_mm, pdf_rect_stroke_mm,
    pdf_text_centered_mm, pdf_text_mm, set_fill_rgb, truncate_clean,
};
use super::{
    DrawingOptions, DrawingPaperSize, FILL_HEADER, FILL_STRIPE, INK_BORDER_THIN, INK_CENTERLINE,
    INK_MUTED, INK_PRIMARY, ProjectionAngle,
};
use crate::FabReport;
use parts_geom::Aabb;
use parts_lang::PartDoc;
use std::fmt::Write as _;
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Copy)]
pub(super) struct RectMm {
    pub(super) x: f64,
    pub(super) y: f64,
    pub(super) w: f64,
    pub(super) h: f64,
}

impl RectMm {
    #[inline]
    pub(super) fn x1(self) -> f64 {
        self.x + self.w
    }
    #[inline]
    pub(super) fn y1(self) -> f64 {
        self.y + self.h
    }
    #[inline]
    pub(super) fn padded(self, pad: f64) -> Self {
        Self {
            x: self.x - pad,
            y: self.y - pad,
            w: self.w + 2.0 * pad,
            h: self.h + 2.0 * pad,
        }
    }
    #[inline]
    pub(super) fn intersects(self, other: Self) -> bool {
        self.x < other.x1() && self.x1() > other.x && self.y < other.y1() && self.y1() > other.y
    }
}

pub(super) struct SheetLayout {
    pub(super) scale_label: String,
    pub(super) scale_ratio: f64,
    pub(super) front_rect: RectMm,
    pub(super) top_rect: RectMm,
    pub(super) side_rect: RectMm,
    pub(super) iso_rect: RectMm,
    pub(super) bom_rect: RectMm,
    pub(super) title_rect: RectMm,
}

pub(super) fn compute_sheet_layout(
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

    // Reserve the area left of the title block for the three orthographic views.
    let ortho_x0 = inner_x0;
    let ortho_x1 = title_rect.x - 4.0;
    let ortho_y0 = inner_y0;
    let ortho_y1 = inner_y1;
    let ortho_w = (ortho_x1 - ortho_x0).max(40.0);
    let ortho_h = (ortho_y1 - ortho_y0).max(40.0);

    // Reserve space for dimensions and gaps between views.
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

pub(super) fn draw_sheet_frame(buf: &mut String, page_w_mm: f64, page_h_mm: f64) {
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
    pdf_line_mm(
        buf,
        mid_x,
        inner_m,
        mid_x,
        inner_m + tick,
        0.75,
        INK_PRIMARY,
    );
    pdf_line_mm(
        buf,
        mid_x,
        page_h_mm - inner_m,
        mid_x,
        page_h_mm - inner_m - tick,
        0.75,
        INK_PRIMARY,
    );
    pdf_line_mm(
        buf,
        inner_m,
        mid_y,
        inner_m + tick,
        mid_y,
        0.75,
        INK_PRIMARY,
    );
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

pub(super) fn draw_bom_table(
    buf: &mut String,
    fab: &FabReport,
    rect: RectMm,
    paper: DrawingPaperSize,
) {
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
    pdf_text_mm(
        buf,
        "F2",
        f_hdr + 0.4,
        rect.x + 2.5,
        title_y + 1.5,
        "BILL OF MATERIALS",
    );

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
        pdf_text_mm(
            buf,
            "F3",
            f_row,
            col_x(0) + 1.6,
            cur_y + 1.5,
            &format!("{:02}", idx + 1),
        );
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
        pdf_text_mm(
            buf,
            "F1",
            f_row,
            col_x(3) + 1.8,
            cur_y + 1.5,
            &format!("{}", row.qty),
        );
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
        pdf_line_mm(
            buf,
            col_x(i),
            rect.y,
            col_x(i),
            title_y,
            0.30,
            INK_BORDER_THIN,
        );
    }
}

pub(super) fn draw_title_block(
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
        buf, x_sheet, y_top, h_top, "SHEET", "1 OF 1", f_cap, f_val, true,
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
