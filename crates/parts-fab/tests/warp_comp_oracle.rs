#![forbid(unsafe_code)]

//! Oracle verification suite for Phase 5 Wave 1 (`GIN-5846` Inverse Pre-Warp Compensation,
//! Anti-Warp Mouse Ears, and Toolpath Road Field Extraction).

use parts_fab::{
    ExportedRoadKind, GcodeOracleSpec, SeamStyle, SliceOptions, WarpDisplacementSample,
    apply_inverse_prewarp_to_mesh, build_warp_compensation_plan, extract_toolpath_field,
    generate_anti_warp_mouse_ears, interpolate_warp_idw, mouse_ears_to_gcode, slice_model,
    verify_gcode,
};
use parts_geom::{BRepAssembly, box_solid, cylinder_solid, translate};
use parts_lang::{build_scene_for_doc, parse_parts, sample_bearing_block_source};
use std::collections::BTreeMap;

#[test]
fn inverse_prewarp_cancels_040mm_corner_curl_under_001mm_residual() {
    // 60 x 40 x 10 mm ABS plate sitting on Z = 0..10 mm (x in [-30, 30], y in [-20, 20])
    let solid = box_solid(60.0, 40.0, 10.0, "abs_plate").unwrap();
    let mesh = BRepAssembly::to_scene_mesh("ABS Plate", &[solid], 0.08);

    // Synthetic cooling warp field:
    // - 0.40 mm upward curl at all 4 corners `(±30, ±20)`
    // - 0.00 mm lift at center `(0, 0)` and axes
    // - 0.5% XY shrinkage inward (`-0.15 mm` at x=±30, `-0.10 mm` at y=±20)
    let samples = vec![
        WarpDisplacementSample {
            pos_xy: [0.0, 0.0],
            lift_z_mm: 0.0,
            shrink_xy_mm: [0.0, 0.0],
        },
        WarpDisplacementSample {
            pos_xy: [-30.0, -20.0],
            lift_z_mm: 0.40,
            shrink_xy_mm: [0.15, 0.10],
        },
        WarpDisplacementSample {
            pos_xy: [30.0, -20.0],
            lift_z_mm: 0.40,
            shrink_xy_mm: [-0.15, 0.10],
        },
        WarpDisplacementSample {
            pos_xy: [30.0, 20.0],
            lift_z_mm: 0.40,
            shrink_xy_mm: [-0.15, -0.10],
        },
        WarpDisplacementSample {
            pos_xy: [-30.0, 20.0],
            lift_z_mm: 0.40,
            shrink_xy_mm: [0.15, -0.10],
        },
        WarpDisplacementSample {
            pos_xy: [0.0, -20.0],
            lift_z_mm: 0.10,
            shrink_xy_mm: [0.0, 0.10],
        },
        WarpDisplacementSample {
            pos_xy: [0.0, 20.0],
            lift_z_mm: 0.10,
            shrink_xy_mm: [0.0, -0.10],
        },
        WarpDisplacementSample {
            pos_xy: [-30.0, 0.0],
            lift_z_mm: 0.12,
            shrink_xy_mm: [0.15, 0.0],
        },
        WarpDisplacementSample {
            pos_xy: [30.0, 0.0],
            lift_z_mm: 0.12,
            shrink_xy_mm: [-0.15, 0.0],
        },
    ];

    let (prewarped, rep) = apply_inverse_prewarp_to_mesh(&mesh, &samples, 1.0);
    assert!(
        (rep.max_applied_z_comp_mm - 0.40).abs() < 1e-4,
        "expected max Z compensation = 0.40 mm, got {:.6}",
        rep.max_applied_z_comp_mm
    );
    assert!(
        rep.max_applied_xy_comp_mm > 0.15,
        "expected XY shrink pre-comp > 0.15 mm, got {:.6}",
        rep.max_applied_xy_comp_mm
    );
    assert!(rep.compensated_vertices > 0);
    assert!(
        prewarped.bounds.min.z >= -1e-5,
        "pre-warped mesh must sit cleanly on/above bed Z=0, got min.z = {}",
        prewarped.bounds.min.z
    );

    // Simulate physical cooling on every vertex of the pre-warped mesh:
    // cooled_pos = prewarped_pos + warp_field(nominal_xy)
    let mut bottom_cooled_z = Vec::new();
    let mut top_cooled_z = Vec::new();
    let mut max_pointwise_z_residual = 0.0_f32;
    let mut max_xy_residual = 0.0_f32;

    for (orig, pw) in mesh.vertices.iter().zip(prewarped.vertices.iter()) {
        let warp = interpolate_warp_idw([orig.pos[0], orig.pos[1]], &samples);
        let cooled_x = pw.pos[0] + warp[0];
        let cooled_y = pw.pos[1] + warp[1];
        let cooled_z = pw.pos[2] + warp[2];

        max_xy_residual = max_xy_residual
            .max((cooled_x - orig.pos[0]).abs())
            .max((cooled_y - orig.pos[1]).abs());
        max_pointwise_z_residual =
            max_pointwise_z_residual.max((cooled_z - rep.bed_reseat_z_mm - orig.pos[2]).abs());

        if orig.pos[2] < 0.01 {
            bottom_cooled_z.push(cooled_z);
        } else if orig.pos[2] > 9.99 {
            top_cooled_z.push(cooled_z);
        }
    }

    let bot_min = bottom_cooled_z
        .iter()
        .copied()
        .fold(f32::INFINITY, f32::min);
    let bot_max = bottom_cooled_z
        .iter()
        .copied()
        .fold(f32::NEG_INFINITY, f32::max);
    let bot_flatness_residual = bot_max - bot_min;

    let top_min = top_cooled_z.iter().copied().fold(f32::INFINITY, f32::min);
    let top_max = top_cooled_z
        .iter()
        .copied()
        .fold(f32::NEG_INFINITY, f32::max);
    let top_flatness_residual = top_max - top_min;

    assert!(
        bot_flatness_residual < 0.01,
        "cooled bottom flatness residual {bot_flatness_residual:.6} mm exceeded 0.01 mm"
    );
    assert!(
        top_flatness_residual < 0.01,
        "cooled top flatness residual {top_flatness_residual:.6} mm exceeded 0.01 mm"
    );
    assert!(
        max_pointwise_z_residual < 0.01,
        "cooled pointwise Z residual {max_pointwise_z_residual:.6} mm exceeded 0.01 mm"
    );
    assert!(
        max_xy_residual < 0.01,
        "cooled XY residual {max_xy_residual:.6} mm exceeded 0.01 mm"
    );

    // Verify clamp ceiling is respected strictly when max_comp_mm < predicted warp
    let (_clamped_mesh, clamped_rep) = apply_inverse_prewarp_to_mesh(&mesh, &samples, 0.25);
    assert!(
        (clamped_rep.max_applied_z_comp_mm - 0.25).abs() < 1e-4,
        "max_comp_mm=0.25 must clamp Z comp to 0.25 mm, got {}",
        clamped_rep.max_applied_z_comp_mm
    );

    println!(
        "[Pre-Warp Oracle] max_z_comp={:.3}mm max_xy_comp={:.3}mm bot_flatness_res={:.6}mm top_flatness_res={:.6}mm xy_res={:.6}mm",
        rep.max_applied_z_comp_mm,
        rep.max_applied_xy_comp_mm,
        bot_flatness_residual,
        top_flatness_residual,
        max_xy_residual
    );
}

#[test]
fn mouse_ear_detector_places_4_corner_disks_and_emits_valid_bed_gcode() {
    // Place a 60 x 40 x 10 mm ABS block centered on a 256 x 256 plate at (128, 128)
    let raw = box_solid(60.0, 40.0, 10.0, "abs_box").unwrap();
    let placed = translate(&raw, 128.0, 128.0, 0.0);
    let mesh = BRepAssembly::to_scene_mesh("ABS Plate", &[placed], 0.08);

    let ears = generate_anti_warp_mouse_ears(&mesh, 110.0, 8.0, 0.20);
    assert_eq!(
        ears.len(),
        4,
        "expected exactly 4 corner mouse ears on rectangular ABS footprint, got {}",
        ears.len()
    );

    let expected_corners = [
        [98.0_f32, 108.0_f32],
        [158.0, 108.0],
        [98.0, 148.0],
        [158.0, 148.0],
    ];
    for exp in expected_corners {
        let matched = ears.iter().any(|e| {
            (e.center_xy[0] - exp[0]).hypot(e.center_xy[1] - exp[1]) < 0.05
                && (e.radius_mm - 8.0).abs() < 1e-4
                && (e.layer_height_mm - 0.20).abs() < 1e-4
                && (e.corner_angle_deg - 90.0).abs() < 1.0
        });
        assert!(
            matched,
            "missing mouse ear at expected corner {exp:?}; generated: {ears:?}"
        );
    }

    // Emit spiral first-layer G-code and validate through the independent G-code oracle!
    let ear_gcode = mouse_ears_to_gcode(&ears, 0.4, 1500.0);
    let g1_count = ear_gcode
        .lines()
        .filter(|l| l.starts_with("G1 ") && l.contains(" E"))
        .count();
    assert!(
        g1_count >= 400,
        "expected rich concentric spiral G1 extrusion moves across 4 mouse ears, got {g1_count}"
    );
    assert!(ear_gcode.contains("G0 Z0.200"));
    assert!(
        !ear_gcode.contains("G0 Z0.400"),
        "mouse ears must stay strictly on the single first bed layer"
    );

    let full_gcode = format!("G21\nG90\nM83\nG28\n{ear_gcode}");
    let oracle_rep = verify_gcode(&full_gcode, &GcodeOracleSpec::default());
    assert!(
        oracle_rep.passed,
        "mouse-ear G-code failed kinematic/bounds/flow oracle: {:?}",
        oracle_rep.errors
    );
    assert_eq!(oracle_rep.bed_bounds_violations, 0);
    assert_eq!(oracle_rep.exclusion_zone_violations, 0);
    assert_eq!(oracle_rep.flow_violations, 0);

    // Round cylindrical footprint must emit 0 sharp-corner mouse ears!
    let cyl = translate(
        &cylinder_solid(20.0, 12.0, "round_puck").unwrap(),
        128.0,
        128.0,
        0.0,
    );
    let cyl_mesh = BRepAssembly::to_scene_mesh("Round Puck", &[cyl], 0.08);
    let cyl_ears = generate_anti_warp_mouse_ears(&cyl_mesh, 110.0, 8.0, 0.20);
    assert!(
        cyl_ears.is_empty(),
        "smooth cylindrical footprint should produce 0 sharp-corner mouse ears, got {}",
        cyl_ears.len()
    );

    // Also smoke-test combined plan helper
    let (_comp, plan) = build_warp_compensation_plan(&mesh, &[], 0.5, 110.0, 8.0, 0.20);
    assert_eq!(plan.mouse_ears.len(), 4);

    println!(
        "[Mouse-Ear Oracle] ears={} g1_moves={} peak_flow={:.2}mm3/s oracle_passed={}",
        ears.len(),
        g1_count,
        oracle_rep.peak_flow_mm3_s,
        oracle_rep.passed
    );
}

#[test]
fn extract_toolpath_field_from_real_sliced_bearing_block() {
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).unwrap();

    // 1. Standard aligned-seam build
    let mut opts = SliceOptions::for_doc(&doc);
    opts.protected_seam_faces = vec!["housing.front".into()];
    opts.supports = true;
    opts.seam_style = SeamStyle::Aligned;

    let build = slice_model(&doc, &mesh, &opts);
    assert!(
        build.oracle.passed,
        "bearing-block slice failed oracle: {:?}",
        build.oracle.errors
    );

    let field = extract_toolpath_field(&build);
    assert_eq!(field.layer_count, build.layers.len());
    assert!(field.layer_count > 200);
    assert!((field.layer_height_mm - opts.layer_height_mm).abs() < 0.02);
    assert!(
        field.outer_perimeter_count > 500,
        "expected abundant outer perimeter roads, got {}",
        field.outer_perimeter_count
    );
    assert!(
        field.inner_perimeter_count > 500,
        "expected abundant inner perimeter roads, got {}",
        field.inner_perimeter_count
    );
    assert!(
        field.infill_count > 500,
        "expected abundant infill roads, got {}",
        field.infill_count
    );
    assert!(
        field.seam_segment_count > 100 && !field.seams.is_empty(),
        "expected exported Z-seam roads and seam points"
    );
    assert!(
        field.bridge_count > 0,
        "bearing-block horizontal bore crown should emit bridge road segments"
    );

    let total_categorized = field.outer_perimeter_count
        + field.inner_perimeter_count
        + field.infill_count
        + field.bridge_count
        + field.seam_segment_count
        + field.scarf_seam_count;
    assert_eq!(total_categorized, field.segments.len());

    // Every exported road segment must have exact unit XY tangent, positive length/width, finite XYZ
    for seg in &field.segments {
        let t_len = seg.tangent_xy[0].hypot(seg.tangent_xy[1]);
        assert!(
            (t_len - 1.0).abs() < 1e-4,
            "non-unit tangent_xy {:?} (len={t_len}) on {:?}",
            seg.tangent_xy,
            seg.kind
        );
        assert!(seg.length_mm > 0.0 && seg.length_mm.is_finite());
        assert!(seg.width_mm > 0.0 && seg.width_mm.is_finite());
        assert!(seg.center.iter().all(|c| c.is_finite()));
        assert!(seg.z_mm.is_finite() && seg.z_mm >= 0.0);
    }

    // 2. Scarf-seam build verifies ExportedRoadKind::ScarfSeam extraction
    let mut scarf_opts = opts.clone();
    scarf_opts.seam_style = SeamStyle::Scarf;
    let scarf_build = slice_model(&doc, &mesh, &scarf_opts);
    assert!(scarf_build.oracle.passed);
    let scarf_field = extract_toolpath_field(&scarf_build);
    assert!(
        scarf_field.scarf_seam_count > 100,
        "expected ScarfSeam segments in scarf build, got {}",
        scarf_field.scarf_seam_count
    );
    assert!(
        scarf_field
            .segments
            .iter()
            .any(|s| s.kind == ExportedRoadKind::ScarfSeam)
    );
    assert!(scarf_field.seams.iter().any(|s| s.is_scarf));

    println!(
        "[Toolpath Field Oracle] layers={} total_segs={} outer={} inner={} infill={} bridge={} seam={} scarf={} seams_pts={}",
        field.layer_count,
        field.segments.len(),
        field.outer_perimeter_count,
        field.inner_perimeter_count,
        field.infill_count,
        field.bridge_count,
        field.seam_segment_count,
        scarf_field.scarf_seam_count,
        field.seams.len()
    );
}
