#![forbid(unsafe_code)]
use parts_sim::iga::*;
use std::f64::consts::FRAC_PI_2;

#[test]
fn kirsch_uniform_tension_converges() {
    let mut previous = f64::INFINITY;
    for n in [8, 12, 16, 24] {
        let m = kirsch_problem(1., 25., 10., n, 210000., 0.3).unwrap();
        let u = m.solve().unwrap();
        let crown = m.stress(&u, &[1., 0.]).unwrap();
        let kt = hoop_stress(&crown) / 10.;
        let maximum = (0..=256)
            .map(|i| {
                let s = m.stress(&u, &[i as f64 / 256., 0.]).unwrap();
                hoop_stress(&s) / 10.
            })
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((maximum - kt).abs() < 1e-8, "peak={maximum}, crown={kt}");
        let error = (kt - 3.).abs() / 3.;
        println!("Kirsch n={n}, Kt={kt:.10}, relative error={error:.8}");
        assert!(error < previous);
        previous = error;
    }
    assert!(previous < 0.02);
}

#[test]
fn lame_pressurized_annulus() {
    let (a, b, p) = (10., 20., 12.);
    let m = lame_problem(a, b, p, 10, 70000., 0.28).unwrap();
    let u = m.solve().unwrap();
    for r in [a, (a + b) * 0.5, b] {
        let s = m.stress(&u, &[0.5, (r - a) / (b - a)]).unwrap();
        let hoop = hoop_stress(&s);
        let radial = s.cauchy[0][0] + s.cauchy[1][1] - hoop;
        let c = p * a * a / (b * b - a * a);
        let exact_r = c * (1. - b * b / (r * r));
        let exact_h = c * (1. + b * b / (r * r));
        println!("Lamé r={r}, radial={radial:.10}, hoop={hoop:.10}");
        let scale = if r == b { p } else { exact_r.abs() };
        assert!((radial - exact_r).abs() < 0.01 * scale);
        assert!((hoop - exact_h).abs() < 0.01 * exact_h);
    }
}

#[test]
fn compliance_gradient_fixed_load() {
    let mut m = lame_problem(2., 4., 5., 4, 3000., 0.29).unwrap();
    m.forces[24][0] += 2.;
    let u = m.solve().unwrap();
    let grad = compute_iga_shape_gradients(&m, &u).unwrap();
    let mut worst = 0_f64;
    for i in [0, 8, 18, 24] {
        for d in 0..2 {
            let x = m.patch.points[i][d];
            let h = 1e-5;
            m.patch.points[i][d] = x + h;
            let plus = m.solve().unwrap().compliance;
            m.patch.points[i][d] = x - h;
            let minus = m.solve().unwrap().compliance;
            m.patch.points[i][d] = x;
            let fd = (plus - minus) / (2. * h);
            let error = (grad[i][d] - fd).abs() / fd.abs();
            println!(
                "Gradient P[{i}][{d}] exact={:.10e} FD={fd:.10e} error={error:.3e}",
                grad[i][d]
            );
            assert!(error < 1e-5);
            worst = worst.max(error);
        }
    }
    println!("Worst gradient error {worst:.5e}");
}

#[test]
fn exact_quarter_circle_k_refinement() {
    let mut arc = NurbsPatch::arc(12.5, FRAC_PI_2);
    arc.elevate_degree(0);
    arc.refine(0, 8);
    assert_eq!(arc.axes[0].spans().count(), 8);
    let mut worst = 0_f64;
    for i in 0..=1024 {
        let [x, y, _] = arc.point(&[i as f64 / 1024.]);
        worst = worst.max((x.hypot(y) - 12.5).abs());
    }
    println!("Quarter-circle radius error={worst:.5e} mm");
    assert!(worst < 1e-12);
}

#[test]
fn curved_bend() {
    let result = evaluate_fillet_kt_iga(5., 5., 20., 6).unwrap();
    println!("Fillet {result:?}");
    assert!(result.kt_factor > 1.);
}

#[test]
fn bearing_block_integration() {
    use parts_lang::{build_scene_for_doc, parse_parts, sample_bearing_block_source};
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let report = analyze_nurbs_iga(&doc, &mesh, &IgaSpec::default());
    println!(
        "Bearing block, vertices={}, Kt={:.9}, VM={:.9} MPa, {}",
        report.vertex_stress_01.len(),
        report.kt_factor,
        report.peak_von_mises_mpa,
        report.diagnostic
    );
    assert_eq!(report.face_path.as_deref(), Some("housing.seat"));
    assert_eq!(report.vertex_stress_01.len(), mesh.vertices.len());
    assert!(
        report
            .vertex_stress_01
            .iter()
            .all(|v| v.is_finite() && (0.0..=1.0).contains(v))
    );
    assert!(report.vertex_stress_01.iter().any(|&v| v > 0.8));
    assert!(report.kt_factor >= 1. && report.peak_von_mises_mpa > 0.);
}

#[test]
fn extraction_derivatives_and_nonuniform_elevation() {
    let mut p = NurbsPatch::arc(2., 1.3);
    for t in [0.12, 0.28, 0.28, 0.57, 0.81] {
        p.insert_knot(0, t);
    }
    let old = p.clone();
    p.elevate_degree(0);
    p.elevate_degree(0);
    for e in extraction(&p.axes[0]) {
        for (x, _) in gauss_legendre(6) {
            let t = e.range[0] + x * (e.range[1] - e.range[0]);
            let direct = p.axes[0].basis(t);
            let extracted = e.basis(t);
            assert_eq!(direct.first, extracted.first);
            for (a, b) in direct.values.into_iter().zip(extracted.values) {
                for (u, v) in a.into_iter().zip(b) {
                    assert!((u - v).abs() < 1e-10);
                }
            }
            for (a, b) in p.point(&[t]).into_iter().zip(old.point(&[t])) {
                assert!((a - b).abs() < 1e-12);
            }
            let h = 1e-6;
            for ((q, plus), minus) in p
                .basis(&[t])
                .iter()
                .zip(p.basis(&[t + h]))
                .zip(p.basis(&[t - h]))
            {
                let fd = (plus.derivative[0] - minus.derivative[0]) / (2. * h);
                assert!((q.second[0][0] - fd).abs() < 1e-6);
            }
        }
    }
}

fn square() -> NurbsPatch {
    NurbsPatch::new(
        vec![Axis::bezier(1); 2],
        vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]],
        vec![1.; 4],
    )
}

#[test]
fn trimmed_face_diamond_hole_patch_test() {
    use parts_geom::{NurbsSurface, TrimLoop2D, TrimmedNurbsFace};
    let p = square();
    let face = TrimmedNurbsFace {
        face_path: "plate".into(),
        surface: NurbsSurface::new(
            1,
            1,
            p.axes[0].knots.clone(),
            p.axes[1].knots.clone(),
            2,
            2,
            p.points,
            p.weights,
        )
        .unwrap(),
        outer_loop: TrimLoop2D::rect(0., 1., 0., 1., true),
        inner_loops: vec![TrimLoop2D {
            points_uv: vec![[0.25, 0.5], [0.5, 0.25], [0.75, 0.5], [0.5, 0.75]],
            is_outer: false,
        }],
        color_rgb: [1.; 3],
        is_inward: false,
    };
    let mut p = NurbsPatch::from_trimmed_face(&face);
    p.elevate_degree(0);
    p.elevate_degree(1);
    p.refine(0, 3);
    p.refine(1, 3);
    let mut m = IgaProblem::new(p, Formulation::PlaneStress, 1000., 0.3);
    m.fix_boundary(0, false, 0);
    m.fix_boundary(1, false, 1);
    // Exact constant uniaxial stress, applied to all retained edges.
    for ring in [0, 1] {
        m.trim_traction(ring, |_, normal| [10. * normal[0], 0., 0.])
            .unwrap();
    }
    let u = m.solve().unwrap();
    assert!(m.stress(&u, &[0.5, 0.5]).is_err());
    assert!((u.compliance - 0.875 * 100. / 1000.).abs() < 1e-11);
    for s in m.gauss_stresses(&u).unwrap() {
        assert!((s.von_mises - 10.).abs() < 1e-9);
    }
}

#[test]
fn solid_and_continuum_shell_uniaxial() {
    let mut p = square().continuum_shell(&[[0., 0., 0.1]; 4]);
    p.elevate_degree(2);
    p.refine(0, 2);
    let mut m = IgaProblem::new(p, Formulation::Solid, 2000., 0.23);
    for i in 0..3 {
        m.fix_boundary(i, false, i);
    }
    m.traction(0, true, |_, n| n.map(|v| v * 25.)).unwrap();
    let u = m.solve().unwrap();
    assert!((u.compliance - 0.1 * 625. / 2000.).abs() < 1e-11);
    for s in m.gauss_stresses(&u).unwrap() {
        assert!((s.von_mises - 25.).abs() < 1e-9);
    }
    let g = compute_iga_shape_gradients(&m, &u).unwrap();
    let h = 1e-6;
    m.patch.points[0][2] += h;
    let plus = m.solve().unwrap().compliance;
    m.patch.points[0][2] -= 2. * h;
    let minus = m.solve().unwrap().compliance;
    assert!((g[0][2] - (plus - minus) / (2. * h)).abs() < 1e-8);
}

#[test]
fn curved_continuum_shell_axial_tension() {
    let arc = NurbsPatch::arc(2., FRAC_PI_2);
    let mut directors = vec![];
    let mut points = vec![];
    let mut weights = vec![];
    for (p, w) in arc.points.iter().zip(&arc.weights) {
        for z in [0., 3.] {
            points.push([p[0], p[1], z]);
            directors.push([p[0] * 0.1, p[1] * 0.1, 0.]);
            weights.push(*w);
        }
    }
    let surface = NurbsPatch::new(vec![Axis::bezier(2), Axis::bezier(1)], points, weights);
    let mut m = IgaProblem::new(
        surface.continuum_shell(&directors),
        Formulation::Solid,
        2000.,
        0.3,
    );
    m.order = 8;
    m.fix_boundary(0, false, 1);
    m.fix_boundary(0, true, 0);
    m.fix_boundary(1, false, 2);
    m.traction(1, true, |_, n| n.map(|v| v * 12.)).unwrap();
    let u = m.solve().unwrap();
    let volume = 3. * FRAC_PI_2 * 2. * 0.2;
    assert!((u.compliance - volume * 144. / 2000.).abs() < 1e-10);
    for s in m.greville_stresses(&u).unwrap() {
        assert!((s.cauchy[2][2] - 12.).abs() < 1e-8);
    }
}

#[test]
fn rejects_missing_supports_and_invalid_inputs() {
    let mut m = IgaProblem::new(square(), Formulation::PlaneStress, 2000., 0.25);
    m.forces[3][0] = 1.;
    assert!(m.solve().is_err());
    assert!(lame_problem(2., 1., 1., 4, 1000., 0.3).is_err());
    assert!(kirsch_problem(2., 4., 1., 0, 1000., 0.3).is_err());
}
