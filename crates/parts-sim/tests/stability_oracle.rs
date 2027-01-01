//! Independent equilibrium, bifurcation, critical speed and CAD oracles.
#![forbid(unsafe_code)]

use parts_lang::{build_scene, build_scene_from_path, parse_parts};
use parts_sim::stability::*;
use std::f64::consts::{PI, TAU};
use std::path::Path;

fn verify_mode(m: &BucklingMatrices, mode: &BucklingMode) {
    let x = &mode.shape;
    let norm = x.iter().map(|v| v * v).sum::<f64>();
    assert!((norm - 1.).abs() < 1e-10);
    let mut residual = 0.;
    let mut scale = 0.;
    for (a, b) in m.elastic.iter().zip(&m.geometric) {
        let product = |r: &[f64]| r.iter().zip(x).map(|(a, b)| a * b).sum::<f64>();
        let k = product(a);
        residual += (k + mode.load_factor * product(b)).powi(2);
        scale += k * k;
    }
    assert!(
        (residual / scale).sqrt() < 1e-7,
        "relative residual {}",
        (residual / scale).sqrt()
    );
}

#[test]
fn four_euler_restraints_and_higher_modes() {
    use BoundaryCondition::*;
    for (boundary, beta) in [
        (PinnedPinned, PI),
        (FixedFree, PI / 2.),
        (FixedPinned, 4.493409457909064),
        (FixedFixed, TAU),
    ] {
        let column = ColumnSpec {
            length_mm: 1000.,
            e_mpa: 210000.,
            inertia_mm4: 8000.,
            compression_n: 2000.,
            elements: 16,
            boundary,
        };
        let m = column.assemble().unwrap();
        let modes = m.modes(3).unwrap();
        assert_eq!(modes.len(), 3);
        assert!(
            modes
                .windows(2)
                .all(|p| p[0].load_factor < p[1].load_factor)
        );
        let exact = column.e_mpa * column.inertia_mm4 * (beta / column.length_mm).powi(2);
        let measured = modes[0].load_factor * column.compression_n;
        let err = (measured / exact - 1.).abs();
        println!(
            "{boundary:?}: FE={measured:.8} N exact={exact:.8} N error={:.8}%",
            err * 100.
        );
        assert!(err < 0.005);
        for (i, mode) in modes.iter().enumerate() {
            verify_mode(&m, mode);
            if boundary == PinnedPinned {
                let ratio = mode.load_factor * column.compression_n / exact;
                assert!((ratio / (i + 1).pow(2) as f64 - 1.).abs() < 0.005);
            }
        }
    }
}

#[test]
fn portal_frame_transformation_and_prestress() {
    let node = |x, y, fixed| FrameNode {
        xy_mm: [x, y],
        fixed: [fixed; 3],
    };
    let nodes = [
        node(0., 0., true),
        node(0., 500., false),
        node(300., 500., false),
        node(300., 0., true),
    ];
    let member = |nodes, compression_n| FrameMember {
        nodes,
        e_mpa: 70000.,
        area_mm2: 100.,
        inertia_mm4: 1000.,
        compression_n,
    };
    let members = [
        member([0, 1], 100.),
        member([1, 2], 0.),
        member([2, 3], 100.),
    ];
    let matrix = assemble_frame(&nodes, &members).unwrap();
    let modes = matrix.modes(2).unwrap();
    for mode in &modes {
        verify_mode(&matrix, mode);
    }
    let rotated = nodes.map(|mut n| {
        let [x, y] = n.xy_mm;
        n.xy_mm = [0.6 * x - 0.8 * y, 0.8 * x + 0.6 * y];
        n
    });
    let other = assemble_frame(&rotated, &members)
        .unwrap()
        .modes(2)
        .unwrap();
    println!(
        "Portal λ1={:.9} λ2={:.9}",
        modes[0].load_factor, modes[1].load_factor
    );
    for (a, b) in modes.iter().zip(other) {
        assert!((a.load_factor / b.load_factor - 1.).abs() < 1e-9);
    }
    let mut tension = members;
    for m in &mut tension {
        m.compression_n *= -1.;
    }
    assert!(assemble_frame(&nodes, &tension).unwrap().modes(1).is_err());
}

#[test]
fn plate_and_cylindrical_wave_eigenvalues() {
    let mut panel = PanelSpec {
        geometry: PanelGeometry::Plate { width_mm: 100. },
        length_mm: 300.,
        thickness_mm: 1.,
        e_mpa: 70000.,
        poisson: 0.3,
        compression_n: 100.,
    };
    let m = panel.assemble(6, 3).unwrap();
    let mode = &m.modes(2).unwrap()[0];
    verify_mode(&m, mode);
    let d = panel.e_mpa / (12. * (1. - panel.poisson.powi(2)));
    let exact = 4. * PI * PI * d / 100.;
    assert!((mode.load_factor * panel.compression_n / exact - 1.).abs() < 1e-10);
    assert!(mode.shape[6].abs() > 0.99999);
    // Set L to fit four half-waves of the optimum axisymmetric mode.
    let radius_mm = 100.;
    panel.geometry = PanelGeometry::Cylinder { radius_mm };
    panel.length_mm = 4. * PI * (d * radius_mm * radius_mm / panel.e_mpa).powf(0.25);
    let m = panel.assemble(8, 6).unwrap();
    let mode = &m.modes(1).unwrap()[0];
    verify_mode(&m, mode);
    let stress = mode.load_factor * panel.compression_n / (TAU * radius_mm);
    println!("Plate critical {exact:.8} N, cylinder mode stress {stress:.8} MPa");
    assert!((stress - 700. / 2.73_f64.sqrt()).abs() < 1e-8);
}

#[test]
fn sp8007_imperfection_knockdown_and_failure() {
    let mut shell = ShellSpec {
        radius_mm: 100.,
        thickness_mm: 1.,
        e_mpa: 70000.,
        poisson: 0.3,
        compression_n: 1000.,
    };
    let mut gamma = 1.;
    for ratio in [20., 50., 100., 200., 500., 1000., 1500.] {
        shell.radius_mm = ratio;
        let r = shell.solve().unwrap();
        assert!((r.classical_stress_mpa - 70000. / (ratio * 2.73_f64.sqrt())).abs() < 1e-9);
        assert!((r.knockdown - (0.099 + 0.901 * (-ratio.sqrt() / 16.).exp())).abs() < 1e-12);
        assert!(r.knockdown < gamma && r.diagnostics.is_empty());
        gamma = r.knockdown;
        println!(
            "R/t={ratio} γ={gamma:.9} adjusted={:.8} MPa",
            r.adjusted_stress_mpa
        );
    }
    shell.radius_mm = 100.;
    shell.compression_n = 200000.;
    let r = shell.solve().unwrap();
    assert!(r.load_factor < 1. && r.load_factor / r.knockdown > 1.);
    assert_eq!(r.diagnostics[0].code, "#BUCKLE!");
}

#[test]
fn spherical_arc_length_crosses_both_folds() {
    let arch = ArchSpec {
        half_span_mm: 100.,
        rise_mm: 10.2,
        w0_mm: 0.2,
        axial_rigidity_n: 100000.,
        reference_load_n: 40.,
        load_scale_mm: 3.,
        arc_length_mm: 0.1,
        steps: 270,
    };
    let path = arch.trace().unwrap();
    assert_eq!(path.len(), arch.steps + 1);
    let mut error = 0_f64;
    let mut turns = 0;
    for p in path.windows(2) {
        let (a, b) = (p[0], p[1]);
        let du = b.displacement_mm - a.displacement_mm;
        assert!(du > 0.);
        assert!(
            (du.hypot((b.load_factor - a.load_factor) * arch.load_scale_mm) - arch.arc_length_mm)
                .abs()
                < 1e-9
        );
        if a.tangent_det * b.tangent_det < 0. {
            turns += 1;
        }
        let y = 10. - b.displacement_mm;
        let f = 200000. * y * (1. / y.hypot(100.) - 1. / 10_f64.hypot(100.));
        error = error.max((f - b.load_factor * 40.).abs());
    }
    let peak = path
        .iter()
        .filter(|p| p.displacement_mm < 10.)
        .max_by(|a, b| a.load_factor.total_cmp(&b.load_factor))
        .unwrap();
    let valley = path
        .iter()
        .min_by(|a, b| a.load_factor.total_cmp(&b.load_factor))
        .unwrap();
    let end = path.last().unwrap();
    println!("Arch peak={peak:?} valley={valley:?} end={end:?} max residual {error:e} N");
    assert_eq!(turns, 2);
    assert!(
        peak.load_factor > 0.95
            && valley.load_factor < -0.95
            && end.tangent_det > 0.
            && end.load_factor > 0.
    );
    assert!(error < 1e-7);
}

#[test]
fn disk_gyroscopic_split_and_critical_speed() {
    // At Ip=Id the synchronous tilt inertia cancels exactly. Only the
    // translational tip compliance enters the critical speed.
    let default = RotorSpec::default();
    let rotor = RotorSpec {
        polar_inertia_kg_m2: default.diametral_inertia_kg_m2,
        ..default
    };
    let compliance = 0.2_f64.powi(3) / (3. * 210e9 * (PI * 0.016_f64.powi(4) / 64.)) + 1e-7;
    let exact = 60. / TAU / (2. * compliance).sqrt();
    let m = rotor.assemble().unwrap();
    assert_eq!(m.gyro[2][3], -m.gyro[3][2]);
    let r = rotor.sweep(&[0., exact, 6000.], exact).unwrap();
    assert_eq!(r.critical_speeds_rpm.len(), 1);
    assert!((r.critical_speeds_rpm[0] / exact - 1.).abs() < 0.01);
    let p = &r.campbell;
    println!(
        "Rotor critical={:.9} rpm exact={exact:.9} rpm Campbell={p:?}",
        r.critical_speeds_rpm[0]
    );
    assert!((p[1].forward_whirl_hz - p[1].excitation_1x_hz).abs() < 1e-9);
    assert_eq!(p[0].forward_whirl_hz, p[0].backward_whirl_hz);
    assert!(
        p.windows(2)
            .all(|w| w[1].forward_whirl_hz > w[0].forward_whirl_hz
                && w[1].backward_whirl_hz < w[0].backward_whirl_hz)
    );
    let half = RotorSpec {
        polar_inertia_kg_m2: rotor.polar_inertia_kg_m2 / 2.,
        ..rotor
    }
    .sweep(&[], 12000.)
    .unwrap();
    assert_eq!(half.operating.forward_whirl_hz, p[2].forward_whirl_hz);
    assert_eq!(half.operating.backward_whirl_hz, p[2].backward_whirl_hz);
    assert_eq!(half.critical_speeds_rpm.len(), 2);
}

#[test]
fn whirl_separation_and_iso_residual_response() {
    let rotor = RotorSpec::default();
    let critical = rotor.sweep(&[], 0.).unwrap().critical_speeds_rpm[0];
    let rpm = [0.8 * critical, critical, 1.2 * critical];
    let r = rotor.sweep(&rpm, 1.149 * critical).unwrap();
    assert_eq!(r.diagnostics[0].code, "#WHIRL!");
    assert!(
        rotor
            .sweep(&[], 0.849 * critical)
            .unwrap()
            .diagnostics
            .is_empty()
    );
    let [low, peak, high] = [r.campbell[0], r.campbell[1], r.campbell[2]];
    assert!((peak.forward_whirl_hz - peak.excitation_1x_hz).abs() < 1e-9);
    assert!(
        peak.amplitude_mm > 20. * low.amplitude_mm && peak.amplitude_mm > 20. * high.amplitude_mm
    );
    let exact = 2. * (2.5 / (TAU * 100.)) * (critical * TAU / 60.) / 8.;
    assert!((peak.amplitude_mm / exact - 1.).abs() < 1e-9);
    let coarse = RotorSpec {
        grade: BalanceGrade::G6_3,
        ..rotor
    }
    .sweep(&[], critical)
    .unwrap();
    assert!((coarse.operating.amplitude_mm / peak.amplitude_mm - 6.3 / 2.5).abs() < 1e-10);
    let stiff = RotorSpec {
        shaft_diameter_mm: 24.,
        ..rotor
    }
    .sweep(&[], critical)
    .unwrap();
    println!(
        "Critical={critical:.8} rpm G2.5 amplitudes={:?} mm G6.3={:.9} mm stiff margin={:.6}%",
        r.campbell
            .iter()
            .map(|p| p.amplitude_mm)
            .collect::<Vec<_>>(),
        coarse.operating.amplitude_mm,
        stiff.separation_margin * 100.
    );
    assert!(stiff.diagnostics.is_empty() && stiff.separation_margin > 0.15);
}

#[test]
fn real_fan_pod_scene_maps_member_and_rotor_risk() {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples/frontiers/vtol-fan-pod.parts");
    let mesh = build_scene_from_path(&path).unwrap();
    let spec = StabilitySpec {
        rpm: 4200.,
        ..Default::default()
    };
    let r = analyze_stability(&mesh, &spec);
    let field = &r.vertex_risk_01;
    println!(
        "Fan pod {} vertices, {} simulated, members={}, λ_min={:.9}, disk={:?}, separation={:?}, diagnostics={:?}",
        field.len(),
        field.iter().filter(|x| **x >= 0.).count(),
        r.members.len(),
        r.lambda_min.unwrap(),
        r.disk_part_id,
        r.whirl_margin_pct,
        r.diagnostics
    );
    assert_eq!(field.len(), mesh.vertices.len());
    assert!(field.iter().all(|v| *v == -1. || (0.0..=1.).contains(v)));
    assert!(field.contains(&-1.) && field.iter().any(|v| *v > 0.));
    assert!(r.lambda_min.unwrap().is_finite() && r.safety_margin.unwrap().is_finite());
    assert!(r.whirl_margin_pct.unwrap().is_finite() && r.disk_part_id.is_some());
    assert!(r.members.iter().any(|m| m.kind == MemberKind::Shell));
}

#[test]
fn scene_shaft_buckling_and_invalid_input() {
    let doc = parse_parts("parts 4\npart shaft {\n cylinder(12 mm, 300 mm)\n}\n", None).unwrap();
    let mesh = build_scene(&doc).unwrap();
    let mut spec = StabilitySpec {
        rpm: 1000.,
        axial_load_n: 10000.,
        ..Default::default()
    };
    let r = analyze_stability(&mesh, &spec);
    assert_eq!(r.members[0].kind, MemberKind::Shaft);
    assert_eq!(r.rotor_model.unwrap().shaft_length_mm, 300.);
    let exact = PI.powi(3) * 70000. * 12_f64.powi(4) / (64. * 300_f64.powi(2));
    assert!((r.lambda_min.unwrap() * spec.axial_load_n / exact - 1.).abs() < 0.005);
    assert!(r.diagnostics.iter().any(|d| d.code == BUCKLE));
    spec.rpm = r.rotor.unwrap().critical_speeds_rpm[0];
    assert!(
        analyze_stability(&mesh, &spec)
            .diagnostics
            .iter()
            .any(|d| d.code == WHIRL)
    );
    spec.axial_load_n = f64::NAN;
    let bad = analyze_stability(&mesh, &spec);
    assert!(bad.lambda_min.is_none() && !bad.diagnostics.is_empty());
    assert!(bad.vertex_risk_01.iter().all(|x| *x == -1.));
}

#[test]
fn shell_scene_knockdown_controls_diagnostic() {
    let source = "parts 4\npart sleeve {\n extrude(circle(201 mm) - circle(199 mm), 400 mm)\n}\n";
    let mesh = build_scene(&parse_parts(source, None).unwrap()).unwrap();
    let mut spec = StabilitySpec {
        poisson: 0.3,
        axial_load_n: 200000.,
        ..Default::default()
    };
    let r = analyze_stability(&mesh, &spec);
    let factor = r.buckle_sf.unwrap();
    let raw = r.lambda_min.unwrap();
    println!("Sleeve λ={raw:.9} knocked down SF={factor:.9}");
    assert!(raw > 1. && factor < 1.);
    assert!((factor / raw - 0.581270547).abs() < 1e-5);
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code == BUCKLE && d.part_id == Some(mesh.parts[0].part_id))
    );
    assert!(r.vertex_risk_01.iter().all(|v| *v == 1.));
    spec.shell_knockdown = false;
    let perfect = analyze_stability(&mesh, &spec);
    assert!(perfect.diagnostics.is_empty());
    assert_eq!(perfect.buckle_sf, Some(raw));
}

#[test]
fn repeated_compressive_modes_exclude_tension_and_null_space() {
    let diagonal = |d: [f64; 4]| {
        let mut a = vec![vec![0.; 4]; 4];
        for (i, x) in d.into_iter().enumerate() {
            a[i][i] = x;
        }
        a
    };
    let m = BucklingMatrices {
        elastic: diagonal([4., 4., 2., 1.]),
        geometric: diagonal([-2., -2., 100., 0.]),
        free_dofs: (0..4).collect(),
    };
    let modes = m.modes(4).unwrap();
    assert_eq!(modes.len(), 2);
    for mode in &modes {
        verify_mode(&m, mode);
        assert!((mode.load_factor - 2.).abs() < 1e-10);
    }
    let dot: f64 = modes[0]
        .shape
        .iter()
        .zip(&modes[1].shape)
        .map(|(x, y)| x * y)
        .sum();
    assert!(dot.abs() < 1e-10);
}
