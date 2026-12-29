//! Draw dimension chains, route bore leaders around obstacles and place GD&T symbols.

use super::bores::{AxisDir, BoreGroup};
use super::hlr::ViewProjection;
use super::layout::{RectMm, SheetLayout};
use super::pdf::{
    PT_PER_MM, draw_arrowhead_mm, pdf_escape, pdf_line_mm, pdf_rect_fill_mm, pdf_rect_stroke_mm,
    pdf_text_centered_mm, pdf_text_mm, set_fill_rgb,
};
use super::{DrawingOptions, DrawingPaperSize, INK_DIM, INK_PRIMARY, ProjectionAngle};
use parts_geom::Aabb;
use std::fmt::Write as _;

pub(super) fn draw_overall_dimensions(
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
            // Overall Width (W) below Front View
            draw_linear_dim_h(
                buf,
                layout.front_rect.x,
                layout.front_rect.x1(),
                layout.front_rect.y,
                layout.front_rect.y - dim_offset - 2.0,
                &format!("{w_val:.1}"),
                font_sz,
            );
            // Overall Height (H) left of Front View
            draw_linear_dim_v(
                buf,
                layout.front_rect.y,
                layout.front_rect.y1(),
                layout.front_rect.x,
                layout.front_rect.x - dim_offset,
                &format!("{h_val:.1}"),
                font_sz,
            );
            // Overall Depth (D) below Right View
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
            // Overall Width (W) above Front View
            draw_linear_dim_h(
                buf,
                layout.front_rect.x,
                layout.front_rect.x1(),
                layout.front_rect.y1(),
                layout.front_rect.y1() + dim_offset,
                &format!("{w_val:.1}"),
                font_sz,
            );
            // Overall Height (H) left of Front View
            draw_linear_dim_v(
                buf,
                layout.front_rect.y,
                layout.front_rect.y1(),
                layout.front_rect.x,
                layout.front_rect.x - dim_offset,
                &format!("{h_val:.1}"),
                font_sz,
            );
            // Overall Depth (D) above Left View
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

pub(super) fn draw_bore_callouts_and_gdt(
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

    // Reject callout boxes that overlap a padded view or an earlier callout.
    let is_a3 = matches!(paper, DrawingPaperSize::A3Landscape);
    let dim_band = if is_a3 { 15.0 } else { 13.0 };
    let view_obstacles: [RectMm; 3] = [
        layout.front_rect.padded(3.0),
        layout.top_rect.padded(3.0),
        layout.side_rect.padded(3.0),
    ];
    // Penalize leader stems that cross dimensions, text or feature control frames.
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
    let mut obstacles: Vec<RectMm> =
        Vec::with_capacity(view_obstacles.len() + stem_obstacles.len() + 8);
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

        // Callout text placed past shoulder
        set_fill_rgb(buf, INK_PRIMARY);
        pdf_text_mm(buf, "F2", font_sz, tx, target_y - 0.8, &group.callout_text);

        // Attach datum B and the perpendicularity frame to the highest-ranked bore.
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
    pdf_rect_fill_mm(
        buf,
        x - box_sz * 0.5,
        box_top - box_sz,
        box_sz,
        box_sz,
        [1.0, 1.0, 1.0],
    );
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
    pdf_rect_fill_mm(
        buf,
        x_tip,
        y_mid - box_sz * 0.5,
        box_sz,
        box_sz,
        [1.0, 1.0, 1.0],
    );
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
    pdf_line_mm(
        buf,
        sym_cx - sym_hw,
        sym_y0,
        sym_cx + sym_hw,
        sym_y0,
        0.45,
        INK_PRIMARY,
    );
    pdf_line_mm(buf, sym_cx, sym_y0, sym_cx, sym_y1, 0.45, INK_PRIMARY);

    // Tolerance zone & primary datum reference
    set_fill_rgb(buf, INK_PRIMARY);
    pdf_text_centered_mm(buf, "F1", fsz, x + w1 + w2 * 0.5, y + 1.2, tol_val);
    pdf_text_centered_mm(buf, "F2", fsz, x + w1 + w2 + w3 * 0.5, y + 1.2, datum);

    total_w
}

fn draw_flatness_fcf(buf: &mut String, x: f64, y: f64, tol_val: &str, paper: DrawingPaperSize) {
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
