use parts_fab::{
    DrawingOptions, DrawingPaperSize, ProjectionAngle, export_engineering_drawing_pdf,
    extract_drawing_dimensions, plan_build, write_engineering_drawing_pdf,
};
use parts_lang::{
    build_scene_for_doc, parse_parts, sample_actuator_pod_source, sample_bearing_block_source,
    sample_geared_latch_source, sample_servo_bracket_source,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

fn tmp_path(name: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    std::env::temp_dir().join(format!("parts_fab_drawing_{nanos}_{name}"))
}

/// Strictly verify `%PDF-1.4` syntax, exact `xref` byte offsets, `trailer`, `startxref`, `%%EOF`,
/// `/MediaBox`, and WinAnsi ASCII cleanliness (zero raw Unicode tofu glyphs in content streams).
fn verify_pdf_structure(bytes: &[u8], expected_w_mm: f64, expected_h_mm: f64) -> String {
    assert!(
        bytes.starts_with(b"%PDF-1.4\n"),
        "PDF must begin with %PDF-1.4 header"
    );
    let text = String::from_utf8_lossy(bytes).into_owned();
    assert!(
        text.trim_end().ends_with("%%EOF"),
        "PDF must terminate cleanly with %%EOF"
    );
    assert!(text.contains("\nxref\n"), "PDF must contain xref table");
    assert!(text.contains("\ntrailer\n"), "PDF must contain trailer");
    assert!(text.contains("\nstartxref\n"), "PDF must contain startxref");

    // Verify exact `startxref` offset points literally at `xref\n`
    let sx_idx = text.rfind("\nstartxref\n").expect("startxref marker");
    let after_sx = &text[sx_idx + "\nstartxref\n".len()..];
    let xref_off: usize = after_sx
        .lines()
        .next()
        .expect("startxref offset line")
        .trim()
        .parse()
        .expect("valid startxref integer offset");
    assert!(
        bytes.get(xref_off..xref_off + 5) == Some(b"xref\n"),
        "startxref offset {xref_off} must point directly to 'xref\\n'"
    );

    // Parse every in-use xref entry directly from raw byte offsets and verify `<id> 0 obj\n`
    let xref_text = std::str::from_utf8(&bytes[xref_off..])
        .expect("xref + trailer section must be pure ASCII UTF-8");
    let mut lines = xref_text.lines();
    assert_eq!(lines.next(), Some("xref"));
    let header = lines.next().expect("xref subsection header");
    let parts: Vec<&str> = header.split_whitespace().collect();
    assert_eq!(parts.len(), 2);
    let obj_count: usize = parts[1].parse().expect("xref object count");
    assert!(
        obj_count >= 8,
        "expected at least 8 PDF objects, got {obj_count}"
    );

    let entry0 = lines.next().expect("free object 0 entry");
    assert_eq!(entry0, "0000000000 65535 f ");
    for obj_id in 1..obj_count {
        let entry = lines
            .next()
            .unwrap_or_else(|| panic!("missing xref entry for obj {obj_id}"));
        assert_eq!(
            entry.len(),
            19,
            "xref line (without LF) must be 19 chars: '{entry}'"
        );
        let off: usize = entry[0..10].parse().expect("10-digit xref byte offset");
        let expected_hdr = format!("{obj_id} 0 obj\n");
        let slice = bytes
            .get(off..off + expected_hdr.len())
            .unwrap_or_else(|| panic!("xref offset {off} out of bounds for obj {obj_id}"));
        assert_eq!(
            slice,
            expected_hdr.as_bytes(),
            "xref offset {off} did not point to '{expected_hdr}'"
        );
    }

    // Verify exact MediaBox matches paper size in PostScript points (72 / 25.4)
    let pt_per_mm = 72.0 / 25.4;
    let expected_mb = format!(
        "/MediaBox [0 0 {:.2} {:.2}]",
        expected_w_mm * pt_per_mm,
        expected_h_mm * pt_per_mm
    );
    assert!(
        text.contains(&expected_mb),
        "expected exact MediaBox '{expected_mb}'"
    );

    // Verify zero unsafe WinAnsi / tofu Unicode glyphs appear inside PDF content stream
    if let Some(s_start) = text.find("\nstream\n")
        && let Some(s_end) = text[s_start..].find("\nendstream")
    {
        let content = &text[s_start + 8..s_start + s_end];
        for forbidden in ['Ø', 'ø', '±', '×', '°', '·'] {
            assert!(
                !content.contains(forbidden),
                "PDF content stream contains unsanitized glyph '{forbidden}'"
            );
        }
        return content.to_string();
    }
    panic!("PDF missing content stream");
}

#[test]
fn drawing_oracle_flagship_models_a3_third_angle_and_a4_first_angle() {
    struct Case {
        slug: &'static str,
        source: &'static str,
        expected_bore_fragments: &'static [&'static str],
    }

    let cases = [
        Case {
            slug: "bearing-block",
            source: sample_bearing_block_source(),
            expected_bore_fragments: &["Dia 22.2"],
        },
        Case {
            slug: "servo-bracket",
            source: sample_servo_bracket_source(),
            expected_bore_fragments: &["Dia 20.00", "H7/g6", "+0.021 / 0.000"],
        },
        Case {
            slug: "geared-latch",
            source: sample_geared_latch_source(),
            expected_bore_fragments: &["Dia "],
        },
        Case {
            slug: "actuator-pod",
            source: sample_actuator_pod_source(),
            expected_bore_fragments: &["Dia 29.00 THRU", "Dia 6.24 DEPTH", "4x Dia 3.40 THRU"],
        },
    ];

    let configs = [
        DrawingOptions {
            paper: DrawingPaperSize::A3Landscape,
            projection: ProjectionAngle::ThirdAngle,
            revision: "A".into(),
            drawn_by: "parts-fab".into(),
            general_tolerance: "ISO 2768-mK".into(),
            include_hidden_lines: true,
            include_bom: true,
            show_isometric: true,
        },
        DrawingOptions {
            paper: DrawingPaperSize::A4Landscape,
            projection: ProjectionAngle::FirstAngle,
            revision: "B".into(),
            drawn_by: "Rutger".into(),
            general_tolerance: "ISO 2768-fH".into(),
            include_hidden_lines: true,
            include_bom: true,
            show_isometric: true,
        },
    ];

    for case in &cases {
        let doc = parse_parts(case.source, None).expect("parse sample model");
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build scene mesh");
        let fab = plan_build(&doc, &mesh, 0.50);

        let extracted = extract_drawing_dimensions(&doc, &mesh);
        assert!(
            extracted.len() >= 4,
            "{}: expected overall W/H/D + >=1 bore dimension, got {}",
            case.slug,
            extracted.len()
        );

        for opts in &configs {
            let (pdf_bytes, report) = export_engineering_drawing_pdf(&doc, &mesh, &fab, opts);
            let (exp_w, exp_h) = opts.paper.dimensions_mm();
            assert!((report.page_width_mm - exp_w).abs() < 1e-6);
            assert!((report.page_height_mm - exp_h).abs() < 1e-6);
            assert_eq!(report.pdf_bytes, pdf_bytes.len());

            let content = verify_pdf_structure(&pdf_bytes, exp_w, exp_h);

            println!(
                "[{slug} | {paper:?} | {proj:?}] scale={scale} ({ratio}) vis={vis} hid={hid} dims=[{w:.1}, {d:.1}, {h:.1}] datums={dat} bom={bom} bytes={bytes} bores={bores:?}",
                slug = case.slug,
                paper = opts.paper,
                proj = opts.projection,
                scale = report.scale_label,
                ratio = report.scale_ratio,
                vis = report.visible_edges,
                hid = report.hidden_edges,
                w = report.outer_dims_mm[0],
                d = report.outer_dims_mm[1],
                h = report.outer_dims_mm[2],
                dat = report.datum_count,
                bom = report.bom_rows,
                bytes = report.pdf_bytes,
                bores = report.bore_callouts,
            );

            // Real HLR raycasting proof: both visible and occluded hidden edges detected & drawn
            assert!(
                report.visible_edges > 20,
                "{}: expected >20 visible edges, got {}",
                case.slug,
                report.visible_edges
            );
            assert!(
                report.hidden_edges > 0,
                "{}: expected >0 hidden edges from MeshBvh HLR, got 0",
                case.slug
            );
            assert!(
                content.contains("[3 2] 0 d"),
                "{}: expected ISO dashed hidden-line pattern in PDF stream",
                case.slug
            );
            assert!(
                content.contains("[6 2 1.5 2] 0 d"),
                "{}: expected chain-dash bore centerline pattern in PDF stream",
                case.slug
            );

            // Standard ISO scale selected
            assert!(
                ["2:1", "1:1", "1:2", "1:5", "1:10"].contains(&report.scale_label.as_str()),
                "{}: unexpected scale label '{}'",
                case.slug,
                report.scale_label
            );

            // Exact outer envelope dimensions W, D, H present in PDF vector stream
            for dim_val in report.outer_dims_mm {
                let dim_str = format!("({dim_val:.1})");
                assert!(
                    content.contains(&dim_str),
                    "{}: expected outer dimension {dim_str} in PDF stream",
                    case.slug
                );
            }

            // Expected cylindrical bore callouts present in report AND rendered in PDF stream
            let joined_bores = report.bore_callouts.join(" | ");
            for frag in case.expected_bore_fragments {
                assert!(
                    joined_bores.contains(frag),
                    "{}: expected bore fragment '{frag}' in report bores: {:?}",
                    case.slug,
                    report.bore_callouts
                );
                assert!(
                    content.contains(frag),
                    "{}: expected bore fragment '{frag}' in PDF stream",
                    case.slug
                );
            }

            // GD&T datums A & B + perpendicularity tolerance
            assert!(
                report.datum_count >= 2,
                "{}: expected at least 2 datums (A + B), got {}",
                case.slug,
                report.datum_count
            );
            assert!(
                content.contains("(0.02)"),
                "{}: expected GD&T FCF tolerance",
                case.slug
            );

            // BOM rows and title block metadata
            assert_eq!(report.bom_rows, fab.bom.len());
            assert!(report.bom_rows >= 3, "{}: expected >=3 BOM rows", case.slug);
            assert!(content.contains("BILL OF MATERIALS"));
            assert!(content.contains(&format!("REV {}", opts.revision)));
            assert!(content.contains(&opts.general_tolerance));
            assert!(content.contains(&opts.drawn_by));
            assert!(content.contains("MILLIMETERS"));
            assert!(content.contains("1 OF 1"));
            assert!(content.contains(opts.projection.label()));
            assert!(content.contains(&report.scale_label));
            assert!(content.contains("ISOMETRIC VIEW \\(NTS\\)"));

            match opts.projection {
                ProjectionAngle::ThirdAngle => assert!(content.contains("(RIGHT VIEW)")),
                ProjectionAngle::FirstAngle => assert!(content.contains("(LEFT VIEW)")),
            }

            // Geometric layout audit: verify every single PDF text origin lies cleanly within sheet outer frame [5..W-5, 5..H-5]
            let pt_per_mm = 72.0 / 25.4;
            let mut text_count = 0usize;
            for line in content.lines() {
                if !line.starts_with("BT ") {
                    continue;
                }
                let toks: Vec<&str> = line.split_whitespace().collect();
                let coords = if let Some(td_pos) = toks.iter().position(|&t| t == "Td") {
                    if td_pos >= 2 {
                        Some((toks[td_pos - 2], toks[td_pos - 1]))
                    } else {
                        None
                    }
                } else if let Some(tm_pos) = toks.iter().position(|&t| t == "Tm") {
                    if tm_pos >= 2 {
                        Some((toks[tm_pos - 2], toks[tm_pos - 1]))
                    } else {
                        None
                    }
                } else {
                    None
                };
                if let Some((xs, ys)) = coords {
                    let x_mm = xs.parse::<f64>().expect("valid text x pt") / pt_per_mm;
                    let y_mm = ys.parse::<f64>().expect("valid text y pt") / pt_per_mm;
                    assert!(
                        x_mm >= 4.5 && x_mm <= exp_w - 4.5 && y_mm >= 4.5 && y_mm <= exp_h - 4.5,
                        "{} ({:?}): text origin ({x_mm:.2}, {y_mm:.2}) mm outside sheet frame: {line}",
                        case.slug,
                        opts.paper
                    );
                    text_count += 1;
                }
            }
            assert!(
                text_count >= 35,
                "{}: expected >=35 text annotations (zones, dims, callouts, BOM, title block), got {text_count}",
                case.slug
            );
        }
    }
}

#[test]
fn drawing_options_hidden_lines_toggle_and_disk_export_and_bom_overflow() {
    let doc = parse_parts(sample_servo_bracket_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();
    let mut fab = plan_build(&doc, &mesh, 0.50);

    // 1. Disabling hidden lines sets hidden_edges == 0
    let no_hid_opts = DrawingOptions {
        include_hidden_lines: false,
        ..Default::default()
    };
    let (bytes_no_hid, rep_no_hid) =
        export_engineering_drawing_pdf(&doc, &mesh, &fab, &no_hid_opts);
    assert_eq!(rep_no_hid.hidden_edges, 0);
    assert!(rep_no_hid.visible_edges > 20);
    let content_no_hid = verify_pdf_structure(&bytes_no_hid, 420.0, 297.0);
    assert!(!content_no_hid.contains("[3 2] 0 d"));

    // 2. Overflow BOM (> 8 rows) truncates cleanly with `+N more` without overflowing
    for i in 0..8 {
        fab.bom.push(parts_fab::BomRow {
            part_name: format!("Extra Hardware Item {i}"),
            kind: "Bought".into(),
            spec: format!("din912/m3x{}", 6 + i),
            qty: 2,
            mass_g: 1.5,
            est_cost_eur: 0.15,
        });
    }
    let out_path = tmp_path("servo_bracket_overflow.pdf");
    let rep_disk =
        write_engineering_drawing_pdf(&out_path, &doc, &mesh, &fab, &DrawingOptions::default())
            .expect("write drawing PDF to disk");

    let disk_bytes = fs::read(&out_path).expect("read written PDF");
    assert_eq!(disk_bytes.len(), rep_disk.pdf_bytes);
    let content_disk = verify_pdf_structure(&disk_bytes, 420.0, 297.0);
    assert!(
        content_disk.contains("more BOM items"),
        "overflow BOM must show '+N more' truncation notice"
    );
    let _ = fs::remove_file(&out_path);
}

#[test]
fn drawing_handles_simple_box_without_bores_and_large_scale_down() {
    let box_b = parts_geom::box_solid(30.0, 20.0, 10.0, "test_block").unwrap();
    let mesh = parts_geom::BRepAssembly::to_scene_mesh("Small Gauge Block", &[box_b], 0.1);
    let doc = parse_parts(
        r#"parts 1
name = "Small Gauge Block"
material = "316L Stainless Steel"
"#,
        None,
    )
    .unwrap();
    let fab = plan_build(&doc, &mesh, 0.50);

    let (pdf, rep) = export_engineering_drawing_pdf(&doc, &mesh, &fab, &DrawingOptions::default());
    let content = verify_pdf_structure(&pdf, 420.0, 297.0);
    // Small 30 x 20 x 10 mm block auto-selects enlarged 2:1 scale on A3!
    assert_eq!(rep.scale_label, "2:1");
    assert!((rep.scale_ratio - 2.0).abs() < 1e-6);
    assert!(rep.bore_callouts.is_empty());
    assert_eq!(rep.datum_count, 1); // Datum A + flatness FCF
    assert!(content.contains("(0.05)"));
    assert!(content.contains("(30.0)"));
    assert!(content.contains("(20.0)"));
    assert!(content.contains("(10.0)"));
}
