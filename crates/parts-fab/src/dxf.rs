use crate::sheet_metal::{BendDirection, SheetUnfoldReport};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::Path;

/// Exact PostScript / PDF points per millimeter (`72 pt / 25.4 mm`).
pub const PT_PER_MM: f64 = 72.0 / 25.4;

/// A4 short side in millimeters (`210 mm`).
pub const A4_SHORT_MM: f64 = 210.0;
/// A4 long side in millimeters (`297 mm`).
pub const A4_LONG_MM: f64 = 297.0;
/// Printable A4 margin on all four edges (`12 mm`), leaving `186 x 273 mm` printable area.
pub const A4_MARGIN_MM: f64 = 12.0;
/// Printable A4 short span (`210 - 2 * 12 = 186 mm`).
pub const A4_PRINTABLE_SHORT_MM: f64 = A4_SHORT_MM - 2.0 * A4_MARGIN_MM;
/// Printable A4 long span (`297 - 2 * 12 = 273 mm`).
pub const A4_PRINTABLE_LONG_MM: f64 = A4_LONG_MM - 2.0 * A4_MARGIN_MM;

/// Cubic Bezier circle quarter-arc handle ratio (`4/3 * (sqrt(2) - 1)`).
const BEZIER_CIRCLE_KAPPA: f64 = 0.55228475;

// ============================================================================
// AutoCAD DXF R12 (AC1009) Flat-Pattern Exporter & Strict Validator
// ============================================================================

/// Export a sheet-metal flat pattern as a clean AutoCAD DXF R12 (`AC1009`) ASCII document
/// in millimeters (`$INSUNITS = 4`), with dedicated shop layers:
/// - `OUTER_CUT` (color 7, `CONTINUOUS`): closed outer laser-cut perimeter `LINE` loop
/// - `INNER_CUT` (color 4, `CONTINUOUS`): exact circular hole `CIRCLE` entities
/// - `BEND_UP` (color 1, `DASHED`): upward bend centerlines
/// - `BEND_DOWN` (color 3, `DASHED`): downward bend centerlines
/// - `ETCH_TEXT` (color 2, `CONTINUOUS`): bend callouts and part identification label
pub fn export_flat_pattern_dxf(report: &SheetUnfoldReport) -> String {
    let mut out = String::with_capacity(4096);

    // 1. HEADER section
    dxf_pair(&mut out, 0, "SECTION");
    dxf_pair(&mut out, 2, "HEADER");
    dxf_pair(&mut out, 9, "$ACADVER");
    dxf_pair(&mut out, 1, "AC1009");
    dxf_pair(&mut out, 9, "$INSUNITS");
    dxf_pair(&mut out, 70, "4");
    dxf_pair(&mut out, 9, "$MEASUREMENT");
    dxf_pair(&mut out, 70, "1");
    dxf_pair(&mut out, 9, "$EXTMIN");
    dxf_f64(&mut out, 10, 0.0);
    dxf_f64(&mut out, 20, 0.0);
    dxf_f64(&mut out, 30, 0.0);
    dxf_pair(&mut out, 9, "$EXTMAX");
    dxf_f64(&mut out, 10, report.flat_width_mm);
    dxf_f64(&mut out, 20, report.flat_length_mm);
    dxf_f64(&mut out, 30, 0.0);
    dxf_pair(&mut out, 0, "ENDSEC");

    // 2. TABLES section (LTYPE + LAYER)
    dxf_pair(&mut out, 0, "SECTION");
    dxf_pair(&mut out, 2, "TABLES");

    // LTYPE table
    dxf_pair(&mut out, 0, "TABLE");
    dxf_pair(&mut out, 2, "LTYPE");
    dxf_pair(&mut out, 70, "2");

    // CONTINUOUS
    dxf_pair(&mut out, 0, "LTYPE");
    dxf_pair(&mut out, 2, "CONTINUOUS");
    dxf_pair(&mut out, 70, "0");
    dxf_pair(&mut out, 3, "Solid line");
    dxf_pair(&mut out, 72, "65");
    dxf_pair(&mut out, 73, "0");
    dxf_f64(&mut out, 40, 0.0);

    // DASHED
    dxf_pair(&mut out, 0, "LTYPE");
    dxf_pair(&mut out, 2, "DASHED");
    dxf_pair(&mut out, 70, "0");
    dxf_pair(&mut out, 3, "Dashed __ __ __");
    dxf_pair(&mut out, 72, "65");
    dxf_pair(&mut out, 73, "2");
    dxf_f64(&mut out, 40, 6.0);
    dxf_f64(&mut out, 49, 4.0);
    dxf_f64(&mut out, 49, -2.0);

    dxf_pair(&mut out, 0, "ENDTAB");

    // LAYER table
    dxf_pair(&mut out, 0, "TABLE");
    dxf_pair(&mut out, 2, "LAYER");
    dxf_pair(&mut out, 70, "5");

    let layers: [(&str, i32, &str); 5] = [
        ("OUTER_CUT", 7, "CONTINUOUS"),
        ("INNER_CUT", 4, "CONTINUOUS"),
        ("BEND_UP", 1, "DASHED"),
        ("BEND_DOWN", 3, "DASHED"),
        ("ETCH_TEXT", 2, "CONTINUOUS"),
    ];
    for (name, color, ltype) in layers {
        dxf_pair(&mut out, 0, "LAYER");
        dxf_pair(&mut out, 2, name);
        dxf_pair(&mut out, 70, "0");
        let _ = writeln!(out, "62\n{color}");
        dxf_pair(&mut out, 6, ltype);
    }

    dxf_pair(&mut out, 0, "ENDTAB");
    dxf_pair(&mut out, 0, "ENDSEC");

    // 3. ENTITIES section
    dxf_pair(&mut out, 0, "SECTION");
    dxf_pair(&mut out, 2, "ENTITIES");

    // Outer perimeter closed loop on OUTER_CUT
    let n = report.outer_contour.len();
    for i in 0..n {
        let a = report.outer_contour[i];
        let b = report.outer_contour[(i + 1) % n];
        if (b[0] - a[0]).hypot(b[1] - a[1]) < 1e-7 {
            continue;
        }
        emit_dxf_line(&mut out, "OUTER_CUT", "CONTINUOUS", a, b);
    }

    // Circular holes on INNER_CUT
    for hole in &report.holes {
        let r = hole.diameter_mm * 0.5;
        if r <= 1e-6 {
            continue;
        }
        dxf_pair(&mut out, 0, "CIRCLE");
        dxf_pair(&mut out, 8, "INNER_CUT");
        dxf_pair(&mut out, 6, "CONTINUOUS");
        dxf_f64(&mut out, 10, hole.center_xy[0]);
        dxf_f64(&mut out, 20, hole.center_xy[1]);
        dxf_f64(&mut out, 30, 0.0);
        dxf_f64(&mut out, 40, r);
    }

    // Bend lines + bend etch callouts
    for bend in &report.bend_lines {
        let layer = match bend.direction {
            BendDirection::Up => "BEND_UP",
            BendDirection::Down => "BEND_DOWN",
        };
        emit_dxf_line(&mut out, layer, "DASHED", bend.start_xy, bend.end_xy);

        let mid_x = 0.5 * (bend.start_xy[0] + bend.end_xy[0]);
        let mid_y = 0.5 * (bend.start_xy[1] + bend.end_xy[1]);
        let dx = bend.end_xy[0] - bend.start_xy[0];
        let dy = bend.end_xy[1] - bend.start_xy[1];
        let mut angle_deg = dy.atan2(dx).to_degrees();
        if angle_deg > 90.0 {
            angle_deg -= 180.0;
        } else if angle_deg < -90.0 {
            angle_deg += 180.0;
        }
        let label = format!(
            "{} {:.0}deg R{:.1} K{:.2}",
            bend.direction.as_str(),
            bend.angle_deg,
            bend.inner_radius_mm,
            bend.k_factor
        );
        emit_dxf_text(
            &mut out,
            "ETCH_TEXT",
            [mid_x, mid_y],
            2.5,
            angle_deg,
            &label,
        );
    }

    // Part identification etch label near flat-pattern center
    let id_label = format!(
        "{} | {} T={:.2}mm K={:.2}",
        sanitize_ascii(&report.name),
        report.material.short_code(),
        report.thickness_mm,
        report.k_factor
    );
    emit_dxf_text(
        &mut out,
        "ETCH_TEXT",
        [report.flat_width_mm * 0.25, report.flat_length_mm * 0.5],
        3.0,
        0.0,
        &id_label,
    );

    dxf_pair(&mut out, 0, "ENDSEC");
    dxf_pair(&mut out, 0, "EOF");

    out
}

/// Write an AutoCAD DXF R12 flat-pattern file to disk.
pub fn write_flat_pattern_dxf(report: &SheetUnfoldReport, path: &Path) -> Result<(), String> {
    let dxf = export_flat_pattern_dxf(report);
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create DXF parent directory: {e}"))?;
    }
    fs::write(path, dxf.as_bytes())
        .map_err(|e| format!("failed to write DXF '{}': {e}", path.display()))
}

fn dxf_pair(buf: &mut String, code: i32, val: &str) {
    let _ = writeln!(buf, "{code}\n{val}");
}

fn dxf_f64(buf: &mut String, code: i32, val: f64) {
    let _ = writeln!(buf, "{code}\n{val:.6}");
}

fn emit_dxf_line(buf: &mut String, layer: &str, ltype: &str, a: [f64; 2], b: [f64; 2]) {
    dxf_pair(buf, 0, "LINE");
    dxf_pair(buf, 8, layer);
    dxf_pair(buf, 6, ltype);
    dxf_f64(buf, 10, a[0]);
    dxf_f64(buf, 20, a[1]);
    dxf_f64(buf, 30, 0.0);
    dxf_f64(buf, 11, b[0]);
    dxf_f64(buf, 21, b[1]);
    dxf_f64(buf, 31, 0.0);
}

fn emit_dxf_text(
    buf: &mut String,
    layer: &str,
    pos: [f64; 2],
    height: f64,
    rot_deg: f64,
    text: &str,
) {
    dxf_pair(buf, 0, "TEXT");
    dxf_pair(buf, 8, layer);
    dxf_f64(buf, 10, pos[0]);
    dxf_f64(buf, 20, pos[1]);
    dxf_f64(buf, 30, 0.0);
    dxf_f64(buf, 40, height);
    dxf_pair(buf, 1, &sanitize_ascii(text));
    if rot_deg.abs() > 1e-4 {
        dxf_f64(buf, 50, rot_deg);
    }
}

/// Structural verification summary returned by `parse_and_verify_dxf`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DxfVerification {
    pub acad_version: String,
    pub insunits: Option<i32>,
    pub ltypes: Vec<String>,
    pub layers: Vec<String>,
    pub outer_cut_segments: usize,
    pub outer_contour_closed: bool,
    pub max_endpoint_gap_mm: f64,
    pub circle_count: usize,
    pub circle_diameters_mm: Vec<f64>,
    pub bend_up_count: usize,
    pub bend_down_count: usize,
    pub text_count: usize,
    pub ext_min: [f64; 2],
    pub ext_max: [f64; 2],
}

/// Clean-room strict AutoCAD DXF R12 parser & validator.
/// Verifies group-code pairing, `HEADER`/`TABLES`/`ENTITIES`/`EOF` structure, `AC1009` version,
/// layer & linetype tables, closed `OUTER_CUT` contour loop (`max_endpoint_gap < 1e-4 mm`),
/// exact `CIRCLE` hole diameters, and bend-line counts.
pub fn parse_and_verify_dxf(dxf: &str) -> Result<DxfVerification, String> {
    let raw_lines: Vec<&str> = dxf.lines().collect();
    if raw_lines.len() < 4 || !raw_lines.len().is_multiple_of(2) {
        return Err(format!(
            "DXF must contain an even number of group-code/value lines, got {}",
            raw_lines.len()
        ));
    }

    let mut pairs: Vec<(i32, &str)> = Vec::with_capacity(raw_lines.len() / 2);
    for (idx, chunk) in raw_lines.as_chunks::<2>().0.iter().enumerate() {
        let code = chunk[0].trim().parse::<i32>().map_err(|_| {
            format!(
                "invalid DXF group code `{}` at line {}",
                chunk[0],
                idx * 2 + 1
            )
        })?;
        pairs.push((code, chunk[1].trim()));
    }

    let Some(&(last_code, last_val)) = pairs.last() else {
        return Err("empty DXF payload".into());
    };
    if last_code != 0 || last_val != "EOF" {
        return Err(format!(
            "DXF must terminate with (0, EOF), found ({last_code}, {last_val})"
        ));
    }

    let mut saw_header = false;
    let mut saw_tables = false;
    let mut saw_entities = false;

    let mut acad_version = String::new();
    let mut insunits: Option<i32> = None;
    let mut ext_min = [0.0_f64; 2];
    let mut ext_max = [0.0_f64; 2];
    let mut ltypes: Vec<String> = Vec::new();
    let mut layers: Vec<String> = Vec::new();
    let mut outer_segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
    let mut circle_diameters_mm: Vec<f64> = Vec::new();
    let mut bend_up_count = 0usize;
    let mut bend_down_count = 0usize;
    let mut text_count = 0usize;

    let mut i = 0usize;
    let len = pairs.len();
    while i < len {
        let (code, val) = pairs[i];
        if code == 0 && val == "EOF" {
            break;
        }
        if code != 0 || val != "SECTION" {
            return Err(format!(
                "expected (0, SECTION) at pair {i}, got ({code}, {val})"
            ));
        }
        i += 1;
        if i >= len || pairs[i].0 != 2 {
            return Err(format!(
                "missing section name (code 2) after SECTION at pair {i}"
            ));
        }
        let sec_name = pairs[i].1;
        i += 1;

        match sec_name {
            "HEADER" => {
                saw_header = true;
                let mut cur_var = "";
                while i < len && !(pairs[i].0 == 0 && pairs[i].1 == "ENDSEC") {
                    let (c, v) = pairs[i];
                    if c == 9 {
                        cur_var = v;
                    } else {
                        match (cur_var, c) {
                            ("$ACADVER", 1) => acad_version = v.to_string(),
                            ("$INSUNITS", 70) => {
                                insunits = Some(
                                    v.parse::<i32>()
                                        .map_err(|_| format!("invalid $INSUNITS integer `{v}`"))?,
                                );
                            }
                            ("$EXTMIN", 10) => {
                                ext_min[0] = v
                                    .parse::<f64>()
                                    .map_err(|_| format!("invalid $EXTMIN X `{v}`"))?;
                            }
                            ("$EXTMIN", 20) => {
                                ext_min[1] = v
                                    .parse::<f64>()
                                    .map_err(|_| format!("invalid $EXTMIN Y `{v}`"))?;
                            }
                            ("$EXTMAX", 10) => {
                                ext_max[0] = v
                                    .parse::<f64>()
                                    .map_err(|_| format!("invalid $EXTMAX X `{v}`"))?;
                            }
                            ("$EXTMAX", 20) => {
                                ext_max[1] = v
                                    .parse::<f64>()
                                    .map_err(|_| format!("invalid $EXTMAX Y `{v}`"))?;
                            }
                            _ => {}
                        }
                    }
                    i += 1;
                }
            }
            "TABLES" => {
                saw_tables = true;
                while i < len && !(pairs[i].0 == 0 && pairs[i].1 == "ENDSEC") {
                    if pairs[i].0 == 0 && pairs[i].1 == "TABLE" {
                        i += 1;
                        if i >= len || pairs[i].0 != 2 {
                            return Err("missing TABLE name (code 2)".into());
                        }
                        let tab_kind = pairs[i].1;
                        i += 1;
                        let mut in_entry = false;
                        while i < len && !(pairs[i].0 == 0 && pairs[i].1 == "ENDTAB") {
                            let (c, v) = pairs[i];
                            if c == 0 && v == tab_kind {
                                in_entry = true;
                            } else if in_entry && c == 2 {
                                match tab_kind {
                                    "LTYPE" => ltypes.push(v.to_string()),
                                    "LAYER" => layers.push(v.to_string()),
                                    _ => {}
                                }
                            }
                            i += 1;
                        }
                        if i >= len || pairs[i].1 != "ENDTAB" {
                            return Err(format!("unclosed TABLE `{tab_kind}`"));
                        }
                        i += 1;
                    } else {
                        i += 1;
                    }
                }
            }
            "ENTITIES" => {
                saw_entities = true;
                while i < len && !(pairs[i].0 == 0 && pairs[i].1 == "ENDSEC") {
                    if pairs[i].0 != 0 {
                        return Err(format!(
                            "expected entity type (code 0) in ENTITIES at pair {i}, got ({}, {})",
                            pairs[i].0, pairs[i].1
                        ));
                    }
                    let ent_type = pairs[i].1;
                    i += 1;
                    let mut layer = "";
                    let mut x0 = 0.0_f64;
                    let mut y0 = 0.0_f64;
                    let mut x1 = 0.0_f64;
                    let mut y1 = 0.0_f64;
                    let mut rad = 0.0_f64;

                    while i < len && pairs[i].0 != 0 {
                        let (c, v) = pairs[i];
                        match c {
                            8 => layer = v,
                            10 => {
                                x0 = v.parse::<f64>().map_err(|_| {
                                    format!("invalid X coordinate `{v}` in {ent_type}")
                                })?;
                            }
                            20 => {
                                y0 = v.parse::<f64>().map_err(|_| {
                                    format!("invalid Y coordinate `{v}` in {ent_type}")
                                })?;
                            }
                            11 => {
                                x1 = v.parse::<f64>().map_err(|_| {
                                    format!("invalid X1 coordinate `{v}` in {ent_type}")
                                })?;
                            }
                            21 => {
                                y1 = v.parse::<f64>().map_err(|_| {
                                    format!("invalid Y1 coordinate `{v}` in {ent_type}")
                                })?;
                            }
                            40 => {
                                rad = v.parse::<f64>().map_err(|_| {
                                    format!("invalid code 40 float `{v}` in {ent_type}")
                                })?;
                            }
                            _ => {}
                        }
                        i += 1;
                    }

                    match ent_type {
                        "LINE" => match layer {
                            "OUTER_CUT" => outer_segs.push(([x0, y0], [x1, y1])),
                            "BEND_UP" => bend_up_count += 1,
                            "BEND_DOWN" => bend_down_count += 1,
                            _ => {}
                        },
                        "CIRCLE" => {
                            if rad <= 0.0 || !rad.is_finite() {
                                return Err(format!(
                                    "invalid CIRCLE radius {rad} on layer {layer}"
                                ));
                            }
                            circle_diameters_mm.push(2.0 * rad);
                        }
                        "TEXT" => {
                            text_count += 1;
                        }
                        _ => {}
                    }
                }
            }
            _ => {
                while i < len && !(pairs[i].0 == 0 && pairs[i].1 == "ENDSEC") {
                    i += 1;
                }
            }
        }

        if i >= len || !(pairs[i].0 == 0 && pairs[i].1 == "ENDSEC") {
            return Err(format!("section `{sec_name}` missing closing ENDSEC"));
        }
        i += 1;
    }

    if !saw_header || !saw_tables || !saw_entities {
        return Err(format!(
            "DXF missing mandatory section(s): header={saw_header} tables={saw_tables} entities={saw_entities}"
        ));
    }
    if acad_version != "AC1009" {
        return Err(format!(
            "expected DXF R12 $ACADVER = AC1009, found `{acad_version}`"
        ));
    }
    if outer_segs.len() < 3 {
        return Err(format!(
            "OUTER_CUT contour requires >= 3 LINE segments, found {}",
            outer_segs.len()
        ));
    }

    // Verify closed outer contour loop & exact endpoint gap (< 1e-4 mm)
    let (outer_contour_closed, max_endpoint_gap_mm) = verify_closed_loop(&outer_segs);
    if !outer_contour_closed || max_endpoint_gap_mm >= 1e-4 {
        return Err(format!(
            "OUTER_CUT contour is not cleanly closed (closed={outer_contour_closed}, max_gap={max_endpoint_gap_mm:.6} mm)"
        ));
    }

    Ok(DxfVerification {
        acad_version,
        insunits,
        ltypes,
        layers,
        outer_cut_segments: outer_segs.len(),
        outer_contour_closed,
        max_endpoint_gap_mm,
        circle_count: circle_diameters_mm.len(),
        circle_diameters_mm,
        bend_up_count,
        bend_down_count,
        text_count,
        ext_min,
        ext_max,
    })
}

fn verify_closed_loop(segs: &[([f64; 2], [f64; 2])]) -> (bool, f64) {
    // Quantize endpoints at 1e-4 mm resolution to check degree == 2 at every vertex,
    // and compute exact max gap between paired endpoints.
    let quant = |p: [f64; 2]| -> (i64, i64) {
        (
            (p[0] * 10_000.0).round() as i64,
            (p[1] * 10_000.0).round() as i64,
        )
    };
    let mut buckets: HashMap<(i64, i64), Vec<[f64; 2]>> = HashMap::new();
    for &(a, b) in segs {
        buckets.entry(quant(a)).or_default().push(a);
        buckets.entry(quant(b)).or_default().push(b);
    }

    let mut all_even_paired = true;
    let mut max_gap = 0.0_f64;
    for pts in buckets.values() {
        if pts.len() < 2 || !pts.len().is_multiple_of(2) {
            all_even_paired = false;
        }
        for i in 0..pts.len() {
            for j in (i + 1)..pts.len() {
                let d = (pts[i][0] - pts[j][0]).hypot(pts[i][1] - pts[j][1]);
                if d > max_gap {
                    max_gap = d;
                }
            }
        }
    }

    if !all_even_paired {
        // Compute worst nearest-other-endpoint distance so callers see the exact gap
        let mut endpoints: Vec<(usize, [f64; 2])> = Vec::with_capacity(segs.len() * 2);
        for (si, &(a, b)) in segs.iter().enumerate() {
            endpoints.push((si, a));
            endpoints.push((si, b));
        }
        for (idx, &(si, p)) in endpoints.iter().enumerate() {
            let mut best = f64::INFINITY;
            for (jdx, &(sj, q)) in endpoints.iter().enumerate() {
                if idx == jdx || si == sj {
                    continue;
                }
                let d = (p[0] - q[0]).hypot(p[1] - q[1]);
                if d < best {
                    best = d;
                }
            }
            if best.is_finite() && best > max_gap {
                max_gap = best;
            }
        }
    }

    (all_even_paired && max_gap < 1e-4, max_gap)
}

// ============================================================================
// Pure-Rust 1:1 Printable Vector %PDF-1.4 Cut Template Exporter
// ============================================================================

/// Selected A4 page orientation for a 1:1 printable cut template.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PdfOrientation {
    A4Portrait,
    A4Landscape,
}

/// Multi-page tiling plan computed for `export_cut_template_pdf`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PdfTileLayout {
    pub orientation: PdfOrientation,
    pub page_width_mm: f64,
    pub page_height_mm: f64,
    pub cols: usize,
    pub rows: usize,
    pub total_pages: usize,
    pub is_tiled: bool,
    pub overlap_mm: f64,
    pub tile_draw_w_mm: f64,
    pub tile_draw_h_mm: f64,
}

/// Compute whether a sheet flat pattern fits on 1 A4 Portrait (`210 x 297 mm`),
/// 1 A4 Landscape (`297 x 210 mm`), or requires a tiled multi-page A4 grid.
pub fn compute_pdf_tile_layout(report: &SheetUnfoldReport) -> PdfTileLayout {
    let fw = report.flat_width_mm.max(1.0);
    let fh = report.flat_length_mm.max(1.0);

    // Single-page checks against printable A4 area (186 x 273 mm)
    let fits_portrait = fw <= A4_PRINTABLE_SHORT_MM + 1e-6 && fh <= A4_PRINTABLE_LONG_MM + 1e-6;
    let fits_landscape = fw <= A4_PRINTABLE_LONG_MM + 1e-6 && fh <= A4_PRINTABLE_SHORT_MM + 1e-6;

    if fits_portrait && (!fits_landscape || fh >= fw) {
        return PdfTileLayout {
            orientation: PdfOrientation::A4Portrait,
            page_width_mm: A4_SHORT_MM,
            page_height_mm: A4_LONG_MM,
            cols: 1,
            rows: 1,
            total_pages: 1,
            is_tiled: false,
            overlap_mm: 0.0,
            tile_draw_w_mm: A4_PRINTABLE_SHORT_MM,
            tile_draw_h_mm: A4_PRINTABLE_LONG_MM,
        };
    }
    if fits_landscape {
        return PdfTileLayout {
            orientation: PdfOrientation::A4Landscape,
            page_width_mm: A4_LONG_MM,
            page_height_mm: A4_SHORT_MM,
            cols: 1,
            rows: 1,
            total_pages: 1,
            is_tiled: false,
            overlap_mm: 0.0,
            tile_draw_w_mm: A4_PRINTABLE_LONG_MM,
            tile_draw_h_mm: A4_PRINTABLE_SHORT_MM,
        };
    }

    // Multi-page tiled A4 grid with 10 mm overlap and registration crosshairs.
    // Reserve header (22 mm) + calibration bar footer (22 mm) cleanly on every tile.
    let overlap_mm = 10.0;
    let port_w = A4_PRINTABLE_SHORT_MM; // 186 mm
    let port_h = A4_PRINTABLE_LONG_MM - 44.0; // 229 mm
    let land_w = A4_PRINTABLE_LONG_MM; // 273 mm
    let land_h = A4_PRINTABLE_SHORT_MM - 44.0; // 142 mm

    let tile_count = |span: f64, win: f64, ov: f64| -> usize {
        if span <= win {
            1
        } else {
            let pitch = (win - ov).max(20.0);
            (((span - ov) / pitch).ceil() as usize).max(1)
        }
    };

    let p_cols = tile_count(fw, port_w, overlap_mm);
    let p_rows = tile_count(fh, port_h, overlap_mm);
    let l_cols = tile_count(fw, land_w, overlap_mm);
    let l_rows = tile_count(fh, land_h, overlap_mm);

    if l_cols * l_rows < p_cols * p_rows {
        PdfTileLayout {
            orientation: PdfOrientation::A4Landscape,
            page_width_mm: A4_LONG_MM,
            page_height_mm: A4_SHORT_MM,
            cols: l_cols,
            rows: l_rows,
            total_pages: l_cols * l_rows,
            is_tiled: true,
            overlap_mm,
            tile_draw_w_mm: land_w,
            tile_draw_h_mm: land_h,
        }
    } else {
        PdfTileLayout {
            orientation: PdfOrientation::A4Portrait,
            page_width_mm: A4_SHORT_MM,
            page_height_mm: A4_LONG_MM,
            cols: p_cols,
            rows: p_rows,
            total_pages: p_cols * p_rows,
            is_tiled: true,
            overlap_mm,
            tile_draw_w_mm: port_w,
            tile_draw_h_mm: port_h,
        }
    }
}

/// Export an exact **1:1 scale** printable `%PDF-1.4` vector cut template (`PT_PER_MM = 72/25.4`).
///
/// Includes:
/// - Auto-selected A4 Portrait, A4 Landscape, or tiled multi-page A4 grid with registration crosshairs
/// - Exact `100.0 mm x 8.0 mm` (`283.46 x 22.68 pt`) calibration scale bar with `10 mm` ticks
/// - `0.35 pt` solid 1:1 outer cut profile
/// - Exact 4-segment cubic Bezier circular holes (`k = 0.55228475`) with drill center crosshairs
/// - Dashed red (`UP`) / teal (`DOWN`) bend centerlines with angle/radius/K annotations
/// - Engineering title block with material, thickness, K-factor, flat bbox, bend count & DFM badge
pub fn export_cut_template_pdf(report: &SheetUnfoldReport) -> Vec<u8> {
    let layout = compute_pdf_tile_layout(report);
    let page_w_pt = layout.page_width_mm * PT_PER_MM;
    let page_h_pt = layout.page_height_mm * PT_PER_MM;

    let mut page_streams: Vec<String> = Vec::with_capacity(layout.total_pages);

    for row in 0..layout.rows {
        for col in 0..layout.cols {
            let page_num = row * layout.cols + col + 1;
            let stream = render_cut_template_page(report, &layout, col, row, page_num);
            page_streams.push(stream);
        }
    }

    assemble_pdf_1_4(&page_streams, page_w_pt, page_h_pt)
}

/// Write a 1:1 printable `%PDF-1.4` cut template to disk.
pub fn write_cut_template_pdf(report: &SheetUnfoldReport, path: &Path) -> Result<(), String> {
    let bytes = export_cut_template_pdf(report);
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create PDF parent directory: {e}"))?;
    }
    fs::write(path, &bytes).map_err(|e| format!("failed to write PDF '{}': {e}", path.display()))
}

fn render_cut_template_page(
    report: &SheetUnfoldReport,
    layout: &PdfTileLayout,
    col: usize,
    row: usize,
    page_num: usize,
) -> String {
    let mut s = String::with_capacity(8192);
    let page_w_pt = layout.page_width_mm * PT_PER_MM;
    let page_h_pt = layout.page_height_mm * PT_PER_MM;
    let margin_pt = A4_MARGIN_MM * PT_PER_MM;
    let content_w_pt = page_w_pt - 2.0 * margin_pt;

    // 1. Engineering Title Block (top strip)
    let hdr_h_pt = 46.0;
    let hdr_y_pt = page_h_pt - margin_pt - hdr_h_pt;
    pdf_rect_fill(
        &mut s,
        margin_pt,
        hdr_y_pt,
        content_w_pt,
        hdr_h_pt,
        [0.10, 0.15, 0.23],
    );
    s.push_str("1 1 1 rg\n");
    let tile_tag = if layout.is_tiled {
        format!(
            "  [TILE R{}C{} - Page {}/{}]",
            row + 1,
            col + 1,
            page_num,
            layout.total_pages
        )
    } else {
        format!("  [1:1 TRUE SCALE - Page 1/{}]", layout.total_pages)
    };
    pdf_text(
        &mut s,
        "F2",
        11.0,
        margin_pt + 10.0,
        hdr_y_pt + 29.0,
        &format!("{} - FLAT PATTERN CUT TEMPLATE{}", report.name, tile_tag),
    );
    s.push_str("0.80 0.87 0.95 rg\n");
    let spec_line = format!(
        "{} ({}) | T={:.2} mm | K={:.2} | Flat: {:.1} x {:.1} mm | Bends: {} | Holes: {} | Mass: {:.1} g",
        report.material.name(),
        report.material.short_code(),
        report.thickness_mm,
        report.k_factor,
        report.flat_width_mm,
        report.flat_length_mm,
        report.bend_lines.len(),
        report.holes.len(),
        report.mass_g
    );
    pdf_text(
        &mut s,
        "F3",
        7.4,
        margin_pt + 10.0,
        hdr_y_pt + 11.0,
        &spec_line,
    );

    // DFM Status Badge on top-right of title block
    let badge_w = 88.0;
    let badge_h = 20.0;
    let badge_x = page_w_pt - margin_pt - badge_w - 8.0;
    let badge_y = hdr_y_pt + 21.0;
    let (badge_rgb, badge_text) = if !report.dfm_passed {
        (
            [0.78, 0.16, 0.16],
            format!("DFM FAIL ({})", report.dfm_fail_count),
        )
    } else if report.dfm_warn_count > 0 {
        (
            [0.80, 0.52, 0.08],
            format!("DFM WARN ({})", report.dfm_warn_count),
        )
    } else {
        ([0.11, 0.55, 0.28], "DFM PASS".to_string())
    };
    pdf_rect_fill(&mut s, badge_x, badge_y, badge_w, badge_h, badge_rgb);
    s.push_str("1 1 1 rg\n");
    pdf_text(
        &mut s,
        "F2",
        8.5,
        badge_x + 12.0,
        badge_y + 6.5,
        &badge_text,
    );

    // 2. Exact 100.0 mm x 8.0 mm Calibration Scale Bar (bottom strip)
    let bar_w_pt = 100.0 * PT_PER_MM; // 283.464567 pt -> 283.46 pt
    let bar_h_pt = 8.0 * PT_PER_MM; // 22.677165 pt -> 22.68 pt
    let bar_x_pt = margin_pt;
    let bar_y_pt = margin_pt + 12.0;

    // Alternating 10 mm calibration blocks (10 blocks x 10.0 mm = 100.0 mm)
    let tick_w_pt = 10.0 * PT_PER_MM;
    for step in 0..10 {
        let bx = bar_x_pt + (step as f64) * tick_w_pt;
        if step % 2 == 0 {
            pdf_rect_fill(
                &mut s,
                bx,
                bar_y_pt,
                tick_w_pt,
                bar_h_pt * 0.45,
                [0.10, 0.14, 0.20],
            );
        } else {
            pdf_rect_fill(
                &mut s,
                bx,
                bar_y_pt + bar_h_pt * 0.45,
                tick_w_pt,
                bar_h_pt * 0.55,
                [0.10, 0.14, 0.20],
            );
        }
        // Vertical 10 mm graduation tick
        pdf_line(
            &mut s,
            bx,
            bar_y_pt,
            bx,
            bar_y_pt + bar_h_pt,
            0.35,
            [0.10, 0.14, 0.20],
        );
        s.push_str("0.15 0.18 0.24 rg\n");
        pdf_text(
            &mut s,
            "F3",
            6.5,
            bx - 2.0,
            bar_y_pt - 8.5,
            &format!("{}", step * 10),
        );
    }
    pdf_text(
        &mut s,
        "F3",
        6.5,
        bar_x_pt + bar_w_pt - 10.0,
        bar_y_pt - 8.5,
        "100mm",
    );
    // Exact 100.0 mm x 8.0 mm outer calibration rectangle (`283.46 22.68 re S`)
    pdf_rect_stroke(
        &mut s,
        bar_x_pt,
        bar_y_pt,
        bar_w_pt,
        bar_h_pt,
        0.65,
        [0.08, 0.10, 0.14],
    );
    s.push_str("0.72 0.10 0.10 rg\n");
    pdf_text(
        &mut s,
        "F2",
        8.2,
        bar_x_pt + bar_w_pt + 12.0,
        bar_y_pt + 13.0,
        "VERIFY 1:1 SCALE = 100.0 mm BEFORE CUTTING",
    );
    s.push_str("0.32 0.38 0.46 rg\n");
    pdf_text(
        &mut s,
        "F1",
        7.0,
        bar_x_pt + bar_w_pt + 12.0,
        bar_y_pt + 2.0,
        "Print at 100% / Actual Size (disable Fit-to-Page). Red = BEND UP, Teal = BEND DOWN.",
    );

    // 3. Compute 1:1 viewport placement in points
    let draw_bot_pt = bar_y_pt + bar_h_pt + 12.0;
    let draw_top_pt = hdr_y_pt - 8.0;
    let avail_w_pt = content_w_pt;
    let avail_h_pt = (draw_top_pt - draw_bot_pt).max(10.0);

    let (tile_min_x_mm, tile_min_y_mm, origin_x_pt, origin_y_pt, clip_rect_pt) = if !layout.is_tiled
    {
        let part_w_pt = report.flat_width_mm * PT_PER_MM;
        let part_h_pt = report.flat_length_mm * PT_PER_MM;
        // Center within full printable area if part is very tall, otherwise center nicely between header & scale bar
        let oy = if part_h_pt <= avail_h_pt {
            draw_bot_pt + (avail_h_pt - part_h_pt) * 0.5
        } else {
            margin_pt + (page_h_pt - 2.0 * margin_pt - part_h_pt) * 0.5
        };
        let ox = margin_pt + (avail_w_pt - part_w_pt) * 0.5;
        (
            0.0,
            0.0,
            ox,
            oy,
            [
                margin_pt - 4.0,
                margin_pt - 4.0,
                content_w_pt + 8.0,
                page_h_pt - 2.0 * margin_pt + 8.0,
            ],
        )
    } else {
        let pitch_x = (layout.tile_draw_w_mm - layout.overlap_mm).max(20.0);
        let pitch_y = (layout.tile_draw_h_mm - layout.overlap_mm).max(20.0);
        let tx = (col as f64) * pitch_x;
        let ty = (row as f64) * pitch_y;
        let tile_w_pt = layout.tile_draw_w_mm * PT_PER_MM;
        let tile_h_pt = layout.tile_draw_h_mm * PT_PER_MM;
        let ox = margin_pt + (avail_w_pt - tile_w_pt) * 0.5;
        let oy = draw_bot_pt + (avail_h_pt - tile_h_pt) * 0.5;
        (tx, ty, ox, oy, [ox, oy, tile_w_pt, tile_h_pt])
    };

    // Draw tile frame + registration crosshairs & overlap guide marks when tiled
    if layout.is_tiled {
        let [cx, cy, cw, ch] = clip_rect_pt;
        // Faint dashed tile boundary
        s.push_str("[3 3] 0 d\n");
        pdf_rect_stroke(&mut s, cx, cy, cw, ch, 0.35, [0.55, 0.62, 0.72]);
        s.push_str("[] 0 d\n");

        // Overlap seam guides
        let ov_pt = layout.overlap_mm * PT_PER_MM;
        if col > 0 {
            s.push_str("[2 4] 0 d\n");
            pdf_line(
                &mut s,
                cx + ov_pt,
                cy,
                cx + ov_pt,
                cy + ch,
                0.25,
                [0.65, 0.72, 0.80],
            );
            s.push_str("[] 0 d\n");
        }
        if row > 0 {
            s.push_str("[2 4] 0 d\n");
            pdf_line(
                &mut s,
                cx,
                cy + ov_pt,
                cx + cw,
                cy + ov_pt,
                0.25,
                [0.65, 0.72, 0.80],
            );
            s.push_str("[] 0 d\n");
        }

        // 4 corner registration crosshairs (target circle + cross)
        let reg_corners = [
            (
                cx + 8.0,
                cy + 8.0,
                format!("REG C{}R{} BL", col + 1, row + 1),
            ),
            (
                cx + cw - 8.0,
                cy + 8.0,
                format!("REG C{}R{} BR", col + 1, row + 1),
            ),
            (
                cx + 8.0,
                cy + ch - 8.0,
                format!("REG C{}R{} TL", col + 1, row + 1),
            ),
            (
                cx + cw - 8.0,
                cy + ch - 8.0,
                format!("REG C{}R{} TR", col + 1, row + 1),
            ),
        ];
        for (rx, ry, rlabel) in reg_corners {
            draw_registration_target(&mut s, rx, ry, 5.5);
            s.push_str("0.35 0.42 0.52 rg\n");
            pdf_text(&mut s, "F3", 5.8, rx + 7.5, ry - 2.0, &rlabel);
        }
    }

    // Helper: convert flat-pattern mm -> exact 1:1 PDF points on this page
    let to_pt = |p_mm: [f64; 2]| -> [f64; 2] {
        [
            origin_x_pt + (p_mm[0] - tile_min_x_mm) * PT_PER_MM,
            origin_y_pt + (p_mm[1] - tile_min_y_mm) * PT_PER_MM,
        ]
    };

    // 4. Clipped 1:1 Vector Geometry Layer
    let _ = writeln!(
        s,
        "q {:.2} {:.2} {:.2} {:.2} re W n",
        clip_rect_pt[0], clip_rect_pt[1], clip_rect_pt[2], clip_rect_pt[3]
    );

    // 4a. Crisp 1:1 outer cut profile (`0.35 pt` solid dark stroke)
    if report.outer_contour.len() >= 3 {
        s.push_str("0.35 w 0.06 0.08 0.12 RG\n");
        let p0 = to_pt(report.outer_contour[0]);
        let _ = writeln!(s, "{:.2} {:.2} m", p0[0], p0[1]);
        for &p in report.outer_contour.iter().skip(1) {
            let q = to_pt(p);
            let _ = writeln!(s, "{:.2} {:.2} l", q[0], q[1]);
        }
        s.push_str("h S\n");
    }

    // 4b. Exact 1:1 circular holes (4-segment cubic Bezier exact circle) + center drill crosshairs
    for hole in &report.holes {
        let c = to_pt(hole.center_xy);
        let r_pt = (hole.diameter_mm * 0.5) * PT_PER_MM;
        if r_pt <= 0.1 {
            continue;
        }
        // Exact circular cut stroke
        pdf_circle_bezier(&mut s, c[0], c[1], r_pt, 0.35, [0.06, 0.08, 0.12]);
        // Drill center crosshair (+)
        let arm = r_pt + 4.5;
        pdf_line(
            &mut s,
            c[0] - arm,
            c[1],
            c[0] + arm,
            c[1],
            0.25,
            [0.42, 0.48, 0.56],
        );
        pdf_line(
            &mut s,
            c[0],
            c[1] - arm,
            c[0],
            c[1] + arm,
            0.25,
            [0.42, 0.48, 0.56],
        );
        s.push_str("0.22 0.28 0.36 rg\n");
        // Place hole diameter label cleanly centered below the crosshair so it never crosses edges
        pdf_text(
            &mut s,
            "F3",
            6.0,
            c[0] - 12.0,
            c[1] - r_pt - 10.5,
            &format!("Dia {:.1}", hole.diameter_mm),
        );
    }

    // 4c. Dashed bend centerlines (Red = UP, Teal = DOWN) + angle/radius/K annotations
    for bend in &report.bend_lines {
        let a = to_pt(bend.start_xy);
        let b = to_pt(bend.end_xy);
        let rgb = match bend.direction {
            BendDirection::Up => [0.82, 0.14, 0.14],
            BendDirection::Down => [0.05, 0.52, 0.54],
        };
        s.push_str("[5 3] 0 d\n");
        pdf_line(&mut s, a[0], a[1], b[0], b[1], 0.70, rgb);
        s.push_str("[] 0 d\n");

        let mid_x = 0.5 * (a[0] + b[0]);
        let mid_y = 0.5 * (a[1] + b[1]);
        let _ = writeln!(s, "{:.3} {:.3} {:.3} rg", rgb[0], rgb[1], rgb[2]);
        let callout = format!(
            "{} {:.0}deg R{:.1} K{:.2}",
            bend.direction.as_str(),
            bend.angle_deg,
            bend.inner_radius_mm,
            bend.k_factor
        );
        let is_vertical = (b[1] - a[1]).abs() > (b[0] - a[0]).abs();
        let (tx, ty) = if is_vertical {
            // Place cleanly near the lower portion of the vertical bend line away from center holes
            (mid_x + 4.0, a[1].min(b[1]) + 8.0)
        } else {
            // Center above horizontal bend line away from corner relief notches
            (mid_x - 36.0, mid_y + 4.5)
        };
        pdf_text(&mut s, "F2", 6.8, tx, ty, &callout);
    }

    // Restore unclipped graphics state
    s.push_str("Q\n");

    s
}

fn draw_registration_target(buf: &mut String, cx: f64, cy: f64, r: f64) {
    pdf_circle_bezier(buf, cx, cy, r, 0.45, [0.20, 0.28, 0.40]);
    pdf_line(
        buf,
        cx - r - 3.0,
        cy,
        cx + r + 3.0,
        cy,
        0.35,
        [0.20, 0.28, 0.40],
    );
    pdf_line(
        buf,
        cx,
        cy - r - 3.0,
        cx,
        cy + r + 3.0,
        0.35,
        [0.20, 0.28, 0.40],
    );
}

fn pdf_circle_bezier(buf: &mut String, cx: f64, cy: f64, r: f64, lw: f64, rgb: [f64; 3]) {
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

fn pdf_rect_fill(buf: &mut String, x: f64, y: f64, w: f64, h: f64, rgb: [f64; 3]) {
    let _ = writeln!(
        buf,
        "{:.3} {:.3} {:.3} rg {x:.2} {y:.2} {w:.2} {h:.2} re f",
        rgb[0], rgb[1], rgb[2]
    );
}

fn pdf_rect_stroke(buf: &mut String, x: f64, y: f64, w: f64, h: f64, lw: f64, rgb: [f64; 3]) {
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG {x:.2} {y:.2} {w:.2} {h:.2} re S",
        rgb[0], rgb[1], rgb[2]
    );
}

fn pdf_line(buf: &mut String, x0: f64, y0: f64, x1: f64, y1: f64, lw: f64, rgb: [f64; 3]) {
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG {x0:.2} {y0:.2} m {x1:.2} {y1:.2} l S",
        rgb[0], rgb[1], rgb[2]
    );
}

fn pdf_text(buf: &mut String, font: &str, size: f64, x: f64, y: f64, text: &str) {
    let _ = writeln!(
        buf,
        "BT /{font} {size:.1} Tf {x:.2} {y:.2} Td ({}) Tj ET",
        pdf_escape(text)
    );
}

fn sanitize_ascii(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '°' => out.push_str(" deg"),
            '×' => out.push('x'),
            'Ø' | 'ø' => out.push_str("Dia "),
            '²' => out.push_str("^2"),
            '³' => out.push_str("^3"),
            '—' | '–' => out.push('-'),
            '\n' | '\r' | '\t' => out.push(' '),
            c if c.is_ascii() && (0x20..=0x7E).contains(&(c as u8)) => out.push(c),
            _ => out.push(' '),
        }
    }
    out
}

fn pdf_escape(s: &str) -> String {
    let clean = sanitize_ascii(s);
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

/// Assemble valid `%PDF-1.4` bytes with exact 20-byte `xref` entries, `trailer`, `startxref`, `%%EOF`.
fn assemble_pdf_1_4(page_streams: &[String], page_w_pt: f64, page_h_pt: f64) -> Vec<u8> {
    let n_pages = page_streams.len();
    let total_objs = 5 + 2 * n_pages;
    let mut offsets: Vec<usize> = vec![0; total_objs + 1];
    let mut out: Vec<u8> = Vec::with_capacity(16384);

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
