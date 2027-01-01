#![forbid(unsafe_code)]
use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::dem::*;
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn floor() -> Boundary {
    Boundary::Plane {
        unit_normal: [0., 0., 1.],
        offset_m: 0.,
    }
}

#[test]
fn hertz_plane_restitution_and_elastic_energy() {
    for e in [0.5, 0.85, 1.] {
        let mut p = Particle::sphere([0., 0., 0.01], 0.01, 0.01);
        p.velocity_m_s[2] = -1.;
        let mut world = DemWorld::new(
            vec![p],
            vec![floor()],
            ContactMaterial {
                restitution: e,
                ..Default::default()
            },
            [0.; 3],
        )
        .unwrap();
        let dt = world.timestep_limit_s() / 100.;
        for _ in 0..5000 {
            world.step(dt).unwrap();
            if world.particles()[0].position_m[2] >= 0.01 {
                break;
            }
        }
        let b = world.particles()[0];
        assert!(b.position_m[2] >= 0.01);
        let rebound = b.velocity_m_s[2];
        println!(
            "e={e}, measured={rebound:.9}, energy ratio={:.9}",
            rebound.powi(2)
        );
        assert!((rebound / e - 1.).abs() < 0.02);
        if e == 1. {
            assert!((rebound.powi(2) - 1.).abs() < 0.005)
        }
    }
}

#[test]
fn jkr_tensile_branch_and_detachment() {
    let gamma = 0.25;
    let mut p = Particle::sphere([0., 0., 0.], 0.012, 0.02);
    let mut q = Particle::sphere([0.018 - 1e-6, 0., 0.], 0.006, 0.01);
    p.velocity_m_s[0] = -0.01;
    q.velocity_m_s[0] = 0.02;
    let mut world = DemWorld::new(
        vec![p, q],
        vec![],
        ContactMaterial {
            gamma_j_m2: gamma,
            restitution: 1.,
            ..Default::default()
        },
        [0.; 3],
    )
    .unwrap();
    let dt = world.timestep_limit_s() * 0.001;
    let expected = 1.5 * PI * gamma * 0.004;
    let mut peak = 0_f64;
    for _ in 0..10000 {
        world.step(dt).unwrap();
        peak = peak.max(world.force_n(0)[0]);
        if !world.touching(0, 1) {
            break;
        }
    }
    println!("JKR tensile peak {peak:.10} N, analytical {expected:.10}");
    assert!(!world.touching(0, 1));
    assert!((peak / expected - 1.).abs() < 0.01);
}

#[test]
fn oblique_impact_history_rolling_and_momentum() {
    let mut p = Particle::sphere([-0.0099, 0., 0.], 0.01, 0.01);
    let mut q = Particle::sphere([0.0099, 0., 0.], 0.01, 0.01);
    p.velocity_m_s = [0.1, 1., 0.];
    q.velocity_m_s = [-0.1, -1., 0.];
    p.spin_rad_s[1] = 5.;
    let mat = ContactMaterial {
        friction: 0.35,
        rolling_friction: 0.02,
        ..Default::default()
    };
    let mut world = DemWorld::new(vec![p, q], vec![], mat, [0.; 3]).unwrap();
    let [fx, fy, fz] = world.force_n(0);
    assert!((fy.hypot(fz) / fx.abs() - mat.friction).abs() < 1e-10);
    assert!(
        (world.torque_nm(0)[1] + 0.0099 * fz + mat.rolling_friction * 0.005 * fx.abs()).abs()
            < 1e-12
    );
    let limit = world.timestep_limit_s();
    assert_eq!(world.step(limit), Err("#TIMESTEP!"));
    let mut worst = 0_f64;
    for _ in 0..500 {
        world.step(limit / 25.).unwrap();
        let [a, b] = [world.particles()[0], world.particles()[1]];
        for k in 0..3 {
            worst =
                worst.max((a.velocity_m_s[k] * a.mass_kg + b.velocity_m_s[k] * b.mass_kg).abs());
        }
        let angular = |s: Particle| {
            s.mass_kg * (s.position_m[0] * s.velocity_m_s[1] - s.position_m[1] * s.velocity_m_s[0])
                + s.inertia() * s.spin_rad_s[2]
        };
        assert!((angular(a) + angular(b) - angular(p) - angular(q)).abs() < 1e-12);
    }
    println!("isolated impact max momentum error {worst:e} kg m/s");
    assert!(worst < 1e-12);
    assert_ne!(world.particles()[0].orientation, [1., 0., 0., 0.]);
}

#[test]
fn settling_column_repose() {
    let mut last = -1.;
    for (friction, rolling_friction) in [(0.35, 0.10), (0.60, 0.20), (0.90, 0.35)] {
        let d = 0.01;
        let mut particles = vec![];
        for layer in 0..4 {
            for x in -2..=1 {
                for y in -2..=1 {
                    let a = (layer * 13 + x * 5 + y * 3) as f64;
                    particles.push(Particle::sphere(
                        [
                            d * ((x as f64 + 0.25 + 0.5 * (layer % 2) as f64) * 1.04
                                + 0.016 * a.cos()),
                            d * ((y as f64 + 0.25 + 0.5 * (layer % 2) as f64) * 1.04
                                + 0.016 * a.sin()),
                            d * (0.505 + 0.75 * layer as f64),
                        ],
                        d / 2.,
                        0.001,
                    ));
                }
            }
        }
        let mat = ContactMaterial {
            friction,
            rolling_friction,
            restitution: 0.4,
            young_pa: 2e5,
            ..Default::default()
        };
        let mut world = DemWorld::new(particles, vec![floor()], mat, [0., 0., -9.81]).unwrap();
        let dt = world.timestep_limit_s() * 0.36;
        // Internal forces cancel. Check the net impulse including the
        // weight and floor reaction over both halves of each Verlet step.
        let resultant = |w: &DemWorld| {
            (0..w.particles().len()).fold([0.; 3], |a, i| {
                let f = w.force_n(i);
                std::array::from_fn(|k| a[k] + f[k])
            })
        };
        let mut force = resultant(&world);
        let mut impulse = [0.; 3];
        for _ in 0..(0.85 / dt).ceil() as usize {
            world.step(dt).unwrap();
            let next = resultant(&world);
            for k in 0..3 {
                impulse[k] += dt * 0.5 * (force[k] + next[k]);
            }
            force = next;
        }
        let mut radii = Vec::new();
        let mut height = 0_f64;
        let mut mass = 0.;
        let mut v2 = 0.;
        for p in world.particles() {
            let [x, y, z] = p.position_m;
            radii.push(x.hypot(y));
            height = height.max(z - d / 2.);
            mass += p.mass_kg;
            for (residual, v) in impulse.iter_mut().zip(p.velocity_m_s) {
                *residual -= p.mass_kg * v;
            }
            v2 += p.velocity_m_s.iter().map(|x| x * x).sum::<f64>();
        }
        // Apex above bottom-layer centres and a robust toe (90th percentile).
        radii.sort_by(f64::total_cmp);
        let radius = radii[9 * radii.len() / 10];
        let angle = height.atan2(radius).to_degrees();
        let rms = (v2 / radii.len() as f64).sqrt();
        println!(
            "mu={friction}, rolling={rolling_friction}, repose={angle:.5}°, mass={mass:.5}, RMS={rms:.6} m/s"
        );
        let residual = impulse.into_iter().map(f64::abs).fold(0., f64::max);
        println!("impulse residual {residual:e} kg m/s");
        assert!(residual < 1e-12);
        assert!(rms < 0.001);
        assert!((mass - 0.064).abs() < 1e-12);
        assert!(angle.is_finite() && angle > last);
        last = angle;
    }
}

#[test]
fn lunar_and_terrestrial_width_sweep() {
    for (soil, gravity_m_s2, radius_mm, load_n) in [
        (SoilPreset::LunarRegolithSimulant, 1.62, 50., 17.5),
        (SoilPreset::DryQuartzSand, 9.81, 100., 70.),
    ] {
        let w = WheelSpec {
            radius_mm,
            width_mm: 10.,
            load_n,
            slip_ratio: 0.5,
            soil: soil.parameters(),
            gravity_m_s2,
            ..Default::default()
        };
        let thin = analyze_wheel(&w).unwrap();
        let wide = analyze_wheel(&WheelSpec {
            width_mm: 210.,
            ..w
        })
        .unwrap();
        println!("{soil:?} narrow {thin:?} wide {wide:?}");
        assert!(thin.drawbar_pull_n <= 0. && thin.diagnostics == [SINKAGE]);
        assert!(
            wide.drawbar_pull_n > 0. && wide.sinkage_ratio < 0.15 && wide.diagnostics.is_empty()
        );
        assert!(wide.sinkage_mm > wide.static_sinkage_mm);
        for r in [thin, wide] {
            assert!((r.supported_load_n / w.load_n - 1.).abs() < 1e-8);
            assert!(
                (r.drawbar_pull_n - r.thrust_n + r.compaction_n + r.bulldozing_n).abs() < 1e-10
            );
            assert!(r.static_sinkage_mm > 0.);
        }
    }
}

#[test]
fn analytic_bekker_load_and_flexible_slip_curve() {
    let w = WheelSpec::default();
    let r = analyze_wheel(&w).unwrap();
    let z = r.static_sinkage_mm / 1000.;
    let radius = w.radius_mm / 1000.;
    let b = w.width_mm / 1000.;
    let theta = (1. - z / radius).acos();
    // For n=1 the projected pressure integral is a half circular segment.
    let exact =
        (w.soil.k_c + b * w.soil.k_phi) * radius.powi(2) * (theta - theta.sin() * theta.cos()) / 2.;
    println!("static z={z:.9} m, analytic load={exact:.10} N");
    assert!((exact / w.load_n - 1.).abs() < 1e-8);
    let sweep = slip_sweep(
        &WheelSpec {
            flat_length_mm: 25.,
            ..w
        },
        &[0., 0.3, 0.6, 1.],
    )
    .unwrap();
    assert!(sweep[0].static_sinkage_mm < r.static_sinkage_mm);
    assert!(sweep[0].diagnostics.contains(&SINKAGE.into()));
    assert!(
        sweep
            .windows(2)
            .all(|p| p[1].driving_torque_nm > p[0].driving_torque_nm)
    );
}

#[test]
fn cohesive_arch_and_beverloo_discharge() {
    let mut h = HopperSpec {
        outlet_mm: 24.,
        critical_strength_pa: 220.,
        ..Default::default()
    };
    h.material.gamma_j_m2 = 2.;
    let small = analyze_hopper(&h).unwrap();
    println!("small {small:?}");
    assert_eq!(small.diagnostics, [ARCHING]);
    assert!(small.stalled && small.spanning_bridge);
    assert!((small.critical_outlet_mm - 1000. * 2.4 * 220. / (1550. * 9.81)).abs() < 1e-10);
    let a = analyze_hopper(&HopperSpec {
        outlet_mm: 65.,
        ..h
    })
    .unwrap();
    let b = analyze_hopper(&HopperSpec {
        outlet_mm: 90.,
        ..h
    })
    .unwrap();
    println!("wide {a:?} larger {b:?}");
    assert!(a.diagnostics.is_empty() && b.diagnostics.is_empty());
    assert!(a.discharged == a.particles && b.discharged == b.particles);
    assert!((b.beverloo_kg_s / a.beverloo_kg_s - 1.5_f64.powf(2.5)).abs() < 1e-10);
}

#[test]
fn selene_real_cad() {
    let doc = parse_parts(
        include_str!("../../../samples/frontiers/lunar-wheel.parts"),
        None,
    )
    .unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let result = analyze_granular_terramechanics(&mesh, &DemSpec::default());
    println!(
        "Selene {:?} {:?} vertices {}",
        result.part_name,
        result.wheel,
        mesh.vertices.len()
    );
    let w = result.wheel.unwrap();
    assert_eq!((w.radius_mm, w.width_mm), (90., 46.));
    assert!(w.drawbar_pull_n > 0. && w.sinkage_mm > 0. && result.diagnostics.is_empty());
    let risk = result.vertex_risk_01;
    assert_eq!(risk.len(), mesh.vertices.len());
    assert!(risk.iter().all(|&x| x == -1. || (0.0..=1.).contains(&x)));
    assert!(risk.contains(&-1.) && risk.contains(&1.) && risk.contains(&0.));
}

#[test]
fn cad_hopper_bore_and_explicit_overrides() {
    let source = r#"parts 4
part "Hopper"
material = "Ti-6Al-4V Titanium"
part throat {
    extrude(circle(120 mm) - circle(70 mm), 12 mm)
    |> translate(13 mm, 17 mm, -9 mm)
}
"#;
    let doc = parse_parts(source, None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let spec = DemSpec {
        hopper: Some(HopperSpec::default()),
        ..Default::default()
    };
    let result = analyze_granular_terramechanics(&mesh, &spec);
    let measured = result.hopper.unwrap();
    println!(
        "CAD throat {} mm, flow {} kg/s",
        measured.outlet_mm, measured.beverloo_kg_s
    );
    assert_eq!(measured.outlet_mm, 70.);
    assert!(result.vertex_risk_01.contains(&1.) && result.vertex_risk_01.contains(&0.));
    let missing = analyze_granular_terramechanics(
        &mesh,
        &DemSpec {
            part_name: Some("missing".into()),
            ..spec.clone()
        },
    );
    assert_eq!(missing.diagnostics, ["#REF!"]);
    assert!(missing.vertex_risk_01.iter().all(|&x| x == -1.));
    let explicit = analyze_granular_terramechanics(
        &mesh,
        &DemSpec {
            use_spec_dimensions: true,
            ..spec
        },
    );
    assert_eq!(explicit.hopper.unwrap().outlet_mm, 60.);
}

#[test]
fn invalid_units_and_overload_never_pass() {
    let mut w = WheelSpec {
        load_n: f64::NAN,
        ..Default::default()
    };
    assert_eq!(analyze_wheel(&w).unwrap_err(), "#UNIT!");
    w.load_n = 1e6;
    let report = analyze_wheel(&w).unwrap();
    assert_eq!(report.diagnostics, [SINKAGE, "#OVERLOAD!"]);
    assert!(report.supported_load_n < w.load_n);
    let invalid = DemSpec {
        wheel: WheelSpec { radius_mm: 0., ..w },
        use_spec_dimensions: true,
        ..Default::default()
    };
    let result = analyze_granular_terramechanics(&Default::default(), &invalid);
    assert_eq!(result.diagnostics, ["#UNIT!"]);
    assert!(result.wheel.is_none());
}
