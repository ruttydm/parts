//! Vector drawing primitives in millimeters, WinAnsi text encoding and PDF 1.4 assembly.

use std::fmt::Write as _;

/// Exact typographical PostScript points per millimeter (`72 / 25.4`).
pub(super) const PT_PER_MM: f64 = 72.0 / 25.4;

/// Exact 4-segment cubic Bezier circle constant `4/3 * (sqrt(2) - 1)`.
const BEZIER_CIRCLE_KAPPA: f64 = 0.552_284_749_8;

pub(super) fn set_fill_rgb(buf: &mut String, rgb: [f64; 3]) {
    let _ = writeln!(buf, "{:.3} {:.3} {:.3} rg", rgb[0], rgb[1], rgb[2]);
}

pub(super) fn pdf_rect_fill_mm(buf: &mut String, x: f64, y: f64, w: f64, h: f64, rgb: [f64; 3]) {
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

pub(super) fn pdf_rect_stroke_mm(
    buf: &mut String,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
    lw: f64,
    rgb: [f64; 3],
) {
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

pub(super) fn pdf_line_mm(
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
pub(super) fn draw_arrowhead_mm(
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

pub(super) fn pdf_circle_bezier_mm(
    buf: &mut String,
    cx: f64,
    cy: f64,
    r: f64,
    lw: f64,
    rgb: [f64; 3],
) {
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

pub(super) fn pdf_text_mm(
    buf: &mut String,
    font: &str,
    size: f64,
    x_mm: f64,
    y_mm: f64,
    text: &str,
) {
    let _ = writeln!(
        buf,
        "BT /{font} {size:.1} Tf {:.2} {:.2} Td ({}) Tj ET",
        x_mm * PT_PER_MM,
        y_mm * PT_PER_MM,
        pdf_escape(text)
    );
}

pub(super) fn pdf_text_centered_mm(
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

pub(super) fn truncate_clean(s: &str, max_chars: usize) -> String {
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

pub(super) fn pdf_escape(s: &str) -> String {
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
pub(super) fn assemble_pdf_1_4(page_streams: &[String], page_w_pt: f64, page_h_pt: f64) -> Vec<u8> {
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
