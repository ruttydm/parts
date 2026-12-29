use parts_geom::{
    NurbsCurve, NurbsSurface, PmiKind, RadiusLaw, ServoBracketParams, StepPmiAnnotation,
    StepStyleColor, TrimLoop2D, TrimmedNurbsFace, Vec3d, brep_to_ap242_string, build_servo_bracket,
    build_servo_bracket_ap242, build_servo_bracket_brep, check_part_interference,
    corner_blend_patch, export_ap242_step, import_ap242_step, intersect_surfaces,
    rolling_ball_variable_fillet,
};
use std::f64::consts::FRAC_PI_2;
use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

fn tmp_dir(tag: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("parts_nurbs_ap242_{tag}_{nanos}"));
    fs::create_dir_all(&dir).expect("create temp test dir");
    dir
}

// ============================================================================
// 1. NURBS Exact Primitives, Derivatives, Knot Insertion & Trimmed Tessellation
// ============================================================================

#[test]
fn nurbs_exact_conics_quadrics_knot_insertion_and_trimmed_cutout() {
    // 1a. Exact rational circular arc & full circle (< 1e-12 mm radial error)
    let arc = NurbsCurve::circular_arc(
        [2.0, -3.0, 4.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        15.0,
        0.2,
        2.7,
    );
    for k in 0..=80 {
        let u = k as f64 / 80.0;
        let p = arc.eval(u);
        let r = (p[0] - 2.0).hypot(p[1] + 3.0);
        assert!(
            (r - 15.0).abs() < 1e-12,
            "circular_arc radial error = {:.3e}",
            (r - 15.0).abs()
        );
        assert!((p[2] - 4.0).abs() < 1e-12);
        // Check deriv1 is orthogonal to radial vector and deriv2 points inward toward center
        let d1 = Vec3d::from_array(arc.deriv1(u));
        let rad = Vec3d::new(p[0] - 2.0, p[1] + 3.0, 0.0).normalize();
        assert!(
            d1.normalize().dot(rad).abs() < 1e-11,
            "tangent not orthogonal to radius at u={u}"
        );
        let d2 = Vec3d::from_array(arc.deriv2(u));
        assert!(d2.dot(rad) < 0.0, "second derivative must point inward");
    }
    let expected_arc_len = 15.0 * (2.7 - 0.2);
    assert!(
        (arc.arc_length(64) - expected_arc_len).abs() < 1e-9,
        "arc_length error"
    );

    // 1b. Boehm knot insertion invariance (< 1e-11 mm)
    let circle = NurbsCurve::full_circle([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 10.0);
    let refined = circle
        .knot_insert(0.13)
        .unwrap()
        .knot_insert(0.41)
        .unwrap()
        .knot_insert(0.87)
        .unwrap();
    for k in 0..=100 {
        let u = k as f64 / 100.0;
        let drift = Vec3d::from_array(circle.eval(u)).dist(Vec3d::from_array(refined.eval(u)));
        assert!(drift < 1e-11, "knot insertion drift = {drift:.3e}");
    }

    // 1c. Exact rational cylinder, sphere, and torus (< 1e-10 mm error)
    let cyl = NurbsSurface::cylinder([1.0, 2.0, 0.0], [0.0, 0.0, 1.0], 10.0, 25.0);
    let sph = NurbsSurface::sphere([-3.0, 4.0, 5.0], 14.0);
    let tor = NurbsSurface::torus([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 20.0, 6.0);
    for iu in 0..=20 {
        let u = iu as f64 / 20.0;
        for iv in 1..20 {
            let v = iv as f64 / 20.0;
            let pc = cyl.eval(u, v);
            let rc = (pc[0] - 1.0).hypot(pc[1] - 2.0);
            assert!(
                (rc - 10.0).abs() < 1e-10,
                "cylinder radial err = {}",
                (rc - 10.0).abs()
            );

            let ps = sph.eval(u, v);
            let rs = Vec3d::from_array(ps).dist(Vec3d::new(-3.0, 4.0, 5.0));
            assert!(
                (rs - 14.0).abs() < 1e-10,
                "sphere radial err = {}",
                (rs - 14.0).abs()
            );

            let pt = tor.eval(u, v);
            let rho = pt[0].hypot(pt[1]);
            let rt = (rho - 20.0).hypot(pt[2]);
            assert!(
                (rt - 6.0).abs() < 1e-10,
                "torus minor err = {}",
                (rt - 6.0).abs()
            );
        }
    }

    // 1d. Trimmed curved NURBS loft face with circular cutout hole exclusion
    let c0 =
        NurbsCurve::interpolate_points(&[[-20.0, 0.0, 0.0], [0.0, 0.0, 8.0], [20.0, 0.0, 0.0]], 2)
            .unwrap();
    let c1 = NurbsCurve::interpolate_points(
        &[[-20.0, 15.0, 2.0], [0.0, 15.0, 11.0], [20.0, 15.0, 2.0]],
        2,
    )
    .unwrap();
    let c2 = NurbsCurve::interpolate_points(
        &[[-20.0, 30.0, 0.0], [0.0, 30.0, 8.0], [20.0, 30.0, 0.0]],
        2,
    )
    .unwrap();
    let lofted = NurbsSurface::loft_curves(&[c0, c1, c2]).unwrap();
    let hole = TrimLoop2D::circle(0.5, 0.5, 0.18, 0.18, 28, false);
    let trimmed = TrimmedNurbsFace {
        face_path: "shroud.skin".into(),
        surface: lofted.clone(),
        outer_loop: TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true),
        inner_loops: vec![hole.clone()],
        color_rgb: [0.9, 0.44, 0.18],
        is_inward: false,
    };
    assert!(
        !trimmed.contains_uv(0.5, 0.5),
        "center of circular cutout must be excluded"
    );
    assert!(
        trimmed.contains_uv(0.15, 0.15),
        "outer corner must be included"
    );

    let (verts, norms, tris) = trimmed.tessellate(0.1);
    assert_eq!(verts.len(), norms.len());
    assert!(
        tris.len() >= 40,
        "expected rich trimmed mesh, got {} tris",
        tris.len()
    );
    let hole_center = Vec3d::from_array(lofted.eval(0.5, 0.5));
    for &[a, b, c] in &tris {
        let pa = Vec3d::from_vec3(verts[a as usize]);
        let pb = Vec3d::from_vec3(verts[b as usize]);
        let pc = Vec3d::from_vec3(verts[c as usize]);
        let cen = pa.add(pb).add(pc).scale(1.0 / 3.0);
        // Project centroid back to UV and confirm zero triangles inside the hole
        let (uv, _, _) = lofted.closest_point(cen.to_array(), None);
        assert!(
            !hole.strictly_contains_point(uv[0], uv[1], 1e-3),
            "triangle centroid ({:.3}, {:.3}) leaked inside trimmed hole! dist_to_center={:.3}",
            uv[0],
            uv[1],
            cen.dist(hole_center)
        );
    }
}

// ============================================================================
// 2. General Surface–Surface Marching Intersections (SSI) (< 1e-4 mm residual)
// ============================================================================

fn verify_ssi_residuals(
    label: &str,
    s1: &NurbsSurface,
    s2: &NurbsSurface,
    curves: &[parts_geom::IntersectionCurve],
    max_tol: f64,
) -> f64 {
    assert!(
        !curves.is_empty(),
        "{label}: expected at least 1 intersection curve"
    );
    let mut worst = 0.0f64;
    for (ci, c) in curves.iter().enumerate() {
        assert!(
            c.points_3d.len() >= 6,
            "{label} curve[{ci}] too short ({} pts)",
            c.points_3d.len()
        );
        assert_eq!(c.points_3d.len(), c.uv1.len());
        assert_eq!(c.points_3d.len(), c.uv2.len());
        for i in 0..c.points_3d.len() {
            let p1 = Vec3d::from_array(s1.eval(c.uv1[i][0], c.uv1[i][1]));
            let p2 = Vec3d::from_array(s2.eval(c.uv2[i][0], c.uv2[i][1]));
            let res = p1.dist(p2);
            worst = worst.max(res);
            assert!(
                res < max_tol,
                "{label} curve[{ci}] pt[{i}] residual {res:.3e} >= {max_tol:.3e}"
            );
        }
    }
    worst
}

#[test]
fn ssi_marching_sphere_plane_torus_plane_cyl_cyl_and_freeform_nurbs() {
    // 2a. Sphere (R=15) ∩ Plane (z = 5) -> exact closed circle of radius sqrt(200) ≈ 14.142136
    let sph = NurbsSurface::sphere([0.0, 0.0, 0.0], 15.0);
    let pl_sph = NurbsSurface::plane(
        [-22.0, -22.0, 5.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        44.0,
        44.0,
    );
    let curves_sp = intersect_surfaces(&sph, &pl_sph, 1e-5);
    let res_sp = verify_ssi_residuals("sphere-plane", &sph, &pl_sph, &curves_sp, 1e-4);
    assert!(
        curves_sp.iter().any(|c| c.is_closed),
        "sphere-plane must close into a loop"
    );
    let expected_r = (15.0f64 * 15.0 - 25.0).sqrt();
    for p in &curves_sp[0].points_3d {
        assert!((p[0].hypot(p[1]) - expected_r).abs() < 1e-4);
        assert!((p[2] - 5.0).abs() < 1e-4);
    }

    // 2b. Torus (R=20, r=6) ∩ Horizontal Plane (z = 2) -> TWO concentric closed circles!
    let tor = NurbsSurface::torus([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 20.0, 6.0);
    let pl_tor = NurbsSurface::plane(
        [-30.0, -30.0, 2.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        60.0,
        60.0,
    );
    let curves_tp = intersect_surfaces(&tor, &pl_tor, 1e-5);
    let res_tp = verify_ssi_residuals("torus-plane", &tor, &pl_tor, &curves_tp, 1e-4);
    assert!(
        curves_tp.len() >= 2,
        "torus-plane at z=2 should find both outer & inner circles, got {}",
        curves_tp.len()
    );
    assert!(
        curves_tp.iter().all(|c| c.is_closed),
        "torus-plane branches must be closed loops"
    );
    let r_out_exp = 20.0 + (36.0f64 - 4.0).sqrt();
    let r_in_exp = 20.0 - (36.0f64 - 4.0).sqrt();
    let radii: Vec<f64> = curves_tp
        .iter()
        .map(|c| c.points_3d[0][0].hypot(c.points_3d[0][1]))
        .collect();
    assert!(
        radii.iter().any(|&r| (r - r_out_exp).abs() < 1e-3),
        "missing outer torus cut circle"
    );
    assert!(
        radii.iter().any(|&r| (r - r_in_exp).abs() < 1e-3),
        "missing inner torus cut circle"
    );

    // 2c. Cylinder (R=12 along Z) ∩ Cylinder (R=7 along X at z=15) -> 2 closed 3D saddle curves
    let cyl_z = NurbsSurface::cylinder([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 12.0, 30.0);
    let cyl_x = NurbsSurface::cylinder([-18.0, 0.0, 15.0], [1.0, 0.0, 0.0], 7.0, 36.0);
    let curves_cc = intersect_surfaces(&cyl_z, &cyl_x, 1e-5);
    let res_cc = verify_ssi_residuals("cylinder-cylinder", &cyl_z, &cyl_x, &curves_cc, 1e-4);
    assert!(
        curves_cc.len() >= 2,
        "perpendicular intersecting cylinders should yield 2 saddle loops, got {}",
        curves_cc.len()
    );
    assert!(
        curves_cc.iter().any(|c| c.is_closed),
        "cylinder-cylinder saddle curve must close"
    );

    // 2d. Freeform NURBS dome ∩ tilted curved NURBS wave surface
    let dome_c0 = NurbsCurve::interpolate_points(
        &[[-15.0, -15.0, 0.0], [0.0, -15.0, 6.0], [15.0, -15.0, 0.0]],
        2,
    )
    .unwrap();
    let dome_c1 =
        NurbsCurve::interpolate_points(&[[-15.0, 0.0, 6.0], [0.0, 0.0, 14.0], [15.0, 0.0, 6.0]], 2)
            .unwrap();
    let dome_c2 = NurbsCurve::interpolate_points(
        &[[-15.0, 15.0, 0.0], [0.0, 15.0, 6.0], [15.0, 15.0, 0.0]],
        2,
    )
    .unwrap();
    let s_dome = NurbsSurface::loft_curves(&[dome_c0, dome_c1, dome_c2]).unwrap();

    let wave_c0 = NurbsCurve::interpolate_points(
        &[[-15.0, -15.0, 5.0], [0.0, -15.0, 7.5], [15.0, -15.0, 5.0]],
        2,
    )
    .unwrap();
    let wave_c1 =
        NurbsCurve::interpolate_points(&[[-15.0, 0.0, 6.0], [0.0, 0.0, 8.5], [15.0, 0.0, 6.0]], 2)
            .unwrap();
    let wave_c2 = NurbsCurve::interpolate_points(
        &[[-15.0, 15.0, 7.0], [0.0, 15.0, 9.5], [15.0, 15.0, 7.0]],
        2,
    )
    .unwrap();
    let s_wave = NurbsSurface::loft_curves(&[wave_c0, wave_c1, wave_c2]).unwrap();

    let curves_ff = intersect_surfaces(&s_dome, &s_wave, 1e-5);
    let res_ff = verify_ssi_residuals("freeform-nurbs", &s_dome, &s_wave, &curves_ff, 1e-4);

    assert!(res_sp < 1e-4 && res_tp < 1e-4 && res_cc < 1e-4 && res_ff < 1e-4);
}

// ============================================================================
// 3. Variable-Radius Rolling-Ball Fillet (G1 < 0.5°) + 3-Edge Corner Patch
// ============================================================================

#[test]
fn variable_rolling_ball_fillet_g1_tangency_and_three_edge_corner_patch() {
    // Two orthogonal planes meeting along X axis (`y = 0, z = 0`)
    let s1 = NurbsSurface::plane(
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        40.0,
        20.0,
    );
    let s2 = NurbsSurface::plane(
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        40.0,
        20.0,
    );
    let spine = [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [40.0, 0.0, 0.0]];
    let law = RadiusLaw::CubicSmooth {
        start_r: 1.5,
        end_r: 4.5,
    };

    let fillet = rolling_ball_variable_fillet(&s1, &s2, &spine, &law, 13)
        .expect("rolling_ball_variable_fillet must succeed");

    assert!(
        fillet.max_tangency_err_deg < 0.5,
        "variable fillet G1 tangency error {:.4} deg >= 0.5 deg",
        fillet.max_tangency_err_deg
    );
    assert!(
        fillet.surface.is_rational(),
        "rolling-ball fillet must be exact rational NURBS"
    );

    // Verify start radius ≈ 1.5 mm and end radius ≈ 4.5 mm directly from the NURBS surface!
    let c_start = Vec3d::from_array(fillet.spine_points[0]);
    let c_end = Vec3d::from_array(*fillet.spine_points.last().unwrap());
    for k in 0..=10 {
        let v = k as f64 / 10.0;
        let ps = Vec3d::from_array(fillet.surface.eval(0.0, v));
        let pe = Vec3d::from_array(fillet.surface.eval(1.0, v));
        assert!(
            (ps.dist(c_start) - 1.5).abs() < 1e-4,
            "start arc radius mismatch: {:.6}",
            ps.dist(c_start)
        );
        assert!(
            (pe.dist(c_end) - 4.5).abs() < 1e-4,
            "end arc radius mismatch: {:.6}",
            pe.dist(c_end)
        );
    }

    // Multi-edge 3-rail suitcase corner blend patch joining 3 converging R3.0 quarter-circle fillet arcs
    let r = 3.0f64;
    let apex = [0.0, 0.0, 0.0];
    // 3 quarter-circle arcs around sphere center (r, r, r) meeting cleanly at (r, 0, 0), (0, r, 0), (0, 0, r)
    // Wait: on a corner sphere centered at (r, r, r) of radius r, tangency points on the 3 coordinate planes are:
    //   A = (r, r, 0) on XY plane
    //   B = (0, r, r) on YZ plane
    //   C = (r, 0, r) on XZ plane
    let rail1 = NurbsCurve::circular_arc(
        [r, r, r],
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        r,
        0.0,
        FRAC_PI_2,
    ); // A -> B
    let rail2 = NurbsCurve::circular_arc(
        [r, r, r],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        r,
        0.0,
        FRAC_PI_2,
    ); // B -> C
    let rail3 = NurbsCurve::circular_arc(
        [r, r, r],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        r,
        0.0,
        FRAC_PI_2,
    ); // C -> A

    let patch = corner_blend_patch(&rail1, &rail2, &rail3, apex, [r, r, r]);
    // Verify boundary continuity (zero gaps) against all 3 fillet rails!
    let mut max_gap = 0.0f64;
    for k in 0..=20 {
        let t = k as f64 / 20.0;
        let g1 = Vec3d::from_array(patch.eval(t, 0.0)).dist(Vec3d::from_array(rail1.eval(t)));
        let g2 = Vec3d::from_array(patch.eval(1.0, t)).dist(Vec3d::from_array(rail2.eval(t)));
        // rail3 runs C -> A, so patch u=0 runs A -> C = rail3(1 - t)
        let g3 = Vec3d::from_array(patch.eval(0.0, t)).dist(Vec3d::from_array(rail3.eval(1.0 - t)));
        max_gap = max_gap.max(g1).max(g2).max(g3);
    }
    assert!(
        max_gap < 1e-3,
        "corner_blend_patch boundary gap {:.5} mm >= 1e-3 mm",
        max_gap
    );
    // Verify finite smooth normals everywhere on patch interior
    for iu in 1..6 {
        for iv in 1..6 {
            let n = Vec3d::from_array(patch.normal(iu as f64 / 6.0, iv as f64 / 6.0));
            assert!((n.len() - 1.0).abs() < 1e-6 && n.x.is_finite());
        }
    }
}

// ============================================================================
// 4. Flagship v1.0 Servo Bracket Assembly + STEP AP242 Round-Trip & Python Oracle
// ============================================================================

#[test]
fn servo_bracket_watertight_clash_free_ap242_roundtrip_and_oracle() {
    let params = ServoBracketParams::default();

    // 4a. Build full watertight SceneMesh & verify all parts, faces, and zero clashes
    let mesh = build_servo_bracket(&params);
    assert_eq!(
        mesh.parts.len(),
        8,
        "expected cnc_base, sheet_gusset, bearing, 4 bolts, nurbs_shroud"
    );
    for p in &mesh.parts {
        assert!(
            p.watertight,
            "servo-bracket part '{}' must be watertight (vol={:.2})",
            p.name, p.volume_mm3
        );
        assert!(p.volume_mm3 > 50.0, "part '{}' volume too small", p.name);
    }
    assert!(
        mesh.watertight,
        "entire servo-bracket assembly must be watertight"
    );

    // Verify all required semantic face paths exist with positive area
    for path in [
        "cnc_base.bearing_bore",
        "cnc_base.pocket_left",
        "cnc_base.pocket_right",
        "cnc_base.rib_fillet",
        "cnc_base.bottom",
        "sheet_gusset.flange_top",
        "sheet_gusset.bend_line",
        "nurbs_shroud.skin",
        "nurbs_shroud.port",
        "bearing.outer_race",
    ] {
        let f = mesh
            .face_by_path(path)
            .unwrap_or_else(|| panic!("missing required servo-bracket face '{path}'"));
        assert!(
            f.area_mm2 > 0.1,
            "face '{path}' has tiny area {}",
            f.area_mm2
        );
        let group_area: f32 = mesh
            .faces
            .iter()
            .filter(|fm| fm.path == path || fm.path.starts_with(&format!("{path}[")))
            .map(|fm| fm.area_mm2)
            .sum();
        assert!(
            group_area > 5.0,
            "face group '{path}' has tiny total area {group_area}"
        );
    }

    // Verify zero pairwise part clashes via BVH interference checker
    let clashes = check_part_interference(&mesh);
    assert!(
        clashes.is_empty(),
        "servo-bracket assembly has unexpected clashes: {clashes:?}"
    );

    // 4b. Verify build_servo_bracket_brep and build_servo_bracket_ap242 topology
    let (brep_solids, brep_nurbs, brep_pmi) = build_servo_bracket_brep(&params);
    assert_eq!(brep_solids.len(), 7);
    assert_eq!(brep_nurbs.len(), 3);
    assert!(brep_pmi.len() >= 8);
    for s in &brep_solids {
        let topo = s.validate_topology();
        assert!(
            topo.valid && topo.watertight && topo.open_edges == 0 && topo.non_manifold_edges == 0,
            "servo-bracket BRepSolid '{}' failed topology check: {:?}",
            s.name,
            topo.errors
        );
    }

    let (solids, nurbs_faces, pmi, colors) = build_servo_bracket_ap242(&params);

    // 4c. Export STEP AP242 and prove lossless pure-Rust round-trip!
    let step_text = brep_to_ap242_string(&solids, &nurbs_faces, &pmi, &colors, "servo_bracket")
        .expect("brep_to_ap242_string");
    assert!(step_text.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"));
    assert!(step_text.contains("B_SPLINE_SURFACE_WITH_KNOTS"));
    assert!(step_text.contains("RATIONAL_B_SPLINE_SURFACE"));
    assert!(step_text.contains("COLOUR_RGB"));
    assert!(step_text.contains("STYLED_ITEM"));
    assert!(step_text.contains("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION"));
    assert!(step_text.contains("DIMENSIONAL_SIZE"));
    assert!(step_text.contains("DATUM_FEATURE"));

    let doc = import_ap242_step(&step_text).expect("import_ap242_step");
    assert!(
        doc.schema
            .contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING")
    );
    assert_eq!(doc.solid_count, solids.len());
    assert_eq!(doc.open_shell_count, 1);
    assert_eq!(doc.nurbs_surfaces.len(), nurbs_faces.len());

    // Verify exact NURBS surface evaluation round-trip (< 1e-6 mm across all NURBS faces!)
    for (orig, parsed) in nurbs_faces.iter().zip(doc.nurbs_surfaces.iter()) {
        assert_eq!(orig.surface.degree_u, parsed.degree_u);
        assert_eq!(orig.surface.degree_v, parsed.degree_v);
        assert_eq!(orig.surface.nu, parsed.nu);
        assert_eq!(orig.surface.nv, parsed.nv);
        for iu in 0..=8 {
            let u = iu as f64 / 8.0;
            for iv in 0..=8 {
                let v = iv as f64 / 8.0;
                let d = Vec3d::from_array(orig.surface.eval(u, v))
                    .dist(Vec3d::from_array(parsed.eval(u, v)));
                assert!(
                    d < 1e-6,
                    "NURBS '{}' AP242 round-trip eval drift = {d:.3e}",
                    orig.face_path
                );
            }
        }
    }

    // Verify semantic face names, RGB colors, and PMI annotations survived 100% losslessly!
    for req_face in [
        "cnc_base.bearing_bore",
        "cnc_base.pocket_left",
        "sheet_gusset.flange_top",
    ] {
        assert!(
            doc.analytic_face_names.iter().any(|n| n == req_face),
            "missing analytic face '{req_face}' in parsed AP242"
        );
    }
    for req_nurbs in [
        "nurbs_shroud.skin",
        "nurbs_shroud.inner_skin",
        "cnc_base.rib_fillet_nurbs",
    ] {
        assert!(
            doc.nurbs_face_names.iter().any(|n| n == req_nurbs),
            "missing NURBS face '{req_nurbs}' in parsed AP242"
        );
    }
    for exp_c in &colors {
        let got = doc
            .colors
            .iter()
            .find(|c| c.face_or_part == exp_c.face_or_part)
            .unwrap_or_else(|| panic!("missing AP242 color for '{}'", exp_c.face_or_part));
        for k in 0..3 {
            assert!((got.rgb[k] - exp_c.rgb[k]).abs() < 1e-5);
        }
    }
    assert_eq!(
        doc.pmi.len(),
        pmi.len(),
        "PMI annotation count must round-trip losslessly"
    );
    for (orig, got) in pmi.iter().zip(doc.pmi.iter()) {
        assert_eq!(orig.id, got.id);
        assert_eq!(orig.kind, got.kind);
        assert_eq!(orig.target_face, got.target_face);
        assert_eq!(orig.label, got.label);
        assert_eq!(orig.datum_ref, got.datum_ref);
        if let (Some(a), Some(b)) = (orig.nominal_mm, got.nominal_mm) {
            assert!((a - b).abs() < 1e-6);
        }
        if let (Some(a), Some(b)) = (orig.upper_tol_mm, got.upper_tol_mm) {
            assert!((a - b).abs() < 1e-6);
        }
    }

    // 4d. Invoke external Python STEP Oracle (`tests/oracles/step_occt_oracle.py`) on exported AP242!
    let dir = tmp_dir("servo_ap242");
    let step_path = dir.join("servo_bracket_ap242.step");
    export_ap242_step(&solids, &nurbs_faces, &pmi, &colors, &step_path).expect("export_ap242_step");

    // Also export a standalone pure-NURBS rational sphere + PMI AP242 file to validate pure-NURBS path
    let rat_sphere = TrimmedNurbsFace {
        face_path: "ball.surface".into(),
        surface: NurbsSurface::sphere([0.0, 0.0, 0.0], 10.0),
        outer_loop: TrimLoop2D::rect(0.0, 1.0, 0.0, 1.0, true),
        inner_loops: Vec::new(),
        color_rgb: [0.2, 0.7, 0.9],
        is_inward: false,
    };
    let sphere_pmi = vec![StepPmiAnnotation {
        id: "PMI-SPH".into(),
        kind: PmiKind::DimensionalSize,
        target_face: "ball.surface".into(),
        label: "SØ20.00 ±0.01 mm".into(),
        nominal_mm: Some(20.0),
        lower_tol_mm: Some(-0.01),
        upper_tol_mm: Some(0.01),
        datum_ref: None,
    }];
    let sphere_colors = vec![StepStyleColor {
        face_or_part: "ball.surface".into(),
        rgb: [0.2, 0.7, 0.9],
    }];
    let sphere_path = dir.join("rational_sphere_ap242.step");
    export_ap242_step(
        &[],
        &[rat_sphere],
        &sphere_pmi,
        &sphere_colors,
        &sphere_path,
    )
    .expect("export rational sphere AP242");

    let (bb_min, bb_max) = doc.bbox_mm.expect("servo bracket AP242 bbox");
    let manifest = format!(
        r#"{{
  "parts": [
    {{
      "name": "servo_bracket_ap242",
      "file": "servo_bracket_ap242.step",
      "require_schema": "AP242",
      "bbox_min": [{:.5}, {:.5}, {:.5}],
      "bbox_max": [{:.5}, {:.5}, {:.5}],
      "bore_diameters_mm": [20.0, 4.5],
      "surface_types": ["PLANE", "CYLINDRICAL_SURFACE", "B_SPLINE_SURFACE_WITH_KNOTS", "RATIONAL_B_SPLINE_SURFACE"],
      "min_nurbs_surfaces": 3,
      "min_rational_nurbs": 1,
      "min_colors": 6,
      "min_pmi": 8,
      "expected_face_names": [
        "cnc_base.bearing_bore",
        "cnc_base.pocket_left",
        "sheet_gusset.flange_top",
        "nurbs_shroud.skin",
        "cnc_base.rib_fillet_nurbs"
      ]
    }},
    {{
      "name": "rational_sphere_ap242",
      "file": "rational_sphere_ap242.step",
      "require_schema": "AP242",
      "bbox_min": [-10.0, -10.0, -10.0],
      "bbox_max": [10.0, 10.0, 10.0],
      "surface_types": ["B_SPLINE_SURFACE_WITH_KNOTS", "RATIONAL_B_SPLINE_SURFACE"],
      "min_nurbs_surfaces": 1,
      "min_rational_nurbs": 1,
      "min_colors": 1,
      "min_pmi": 1,
      "expected_face_names": ["ball.surface"]
    }}
  ]
}}"#,
        bb_min[0], bb_min[1], bb_min[2], bb_max[0], bb_max[1], bb_max[2]
    );
    let manifest_path = dir.join("ap242_manifest.json");
    fs::write(&manifest_path, manifest).expect("write ap242 manifest");

    let oracle_script =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/oracles/step_occt_oracle.py");
    let out = Command::new("python3")
        .arg(&oracle_script)
        .arg(&dir)
        .arg("--manifest")
        .arg(&manifest_path)
        .arg("--json")
        .output()
        .expect("execute python3 step_occt_oracle.py");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success(),
        "step_occt_oracle.py AP242 failed (exit {:?}):\nSTDOUT:\n{stdout}\nSTDERR:\n{stderr}",
        out.status.code()
    );
    assert!(
        stdout.contains("\"passed\": 2") && stdout.contains("\"failed\": 0"),
        "expected 2/2 AP242 oracle passes, got:\n{stdout}"
    );

    let _ = fs::remove_dir_all(&dir);
}
