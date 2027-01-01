#![forbid(unsafe_code)]
use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::plasma::*;

fn norm2(v: Vector) -> f64 {
    v.iter().map(|x| x * x).sum()
}
fn relative(a: f64, b: f64) -> f64 {
    (a / b - 1.).abs()
}

#[test]
fn cyclotron_and_relativistic_work() {
    for rel in [false, true] {
        let speed = if rel { 4e8 } else { 8e4 };
        let mut p = Particle {
            position_m: [0.; 3],
            u_m_s: [speed, 0., 0.],
            mass_kg: AMU,
            charge_c: E_CHARGE,
        };
        let radius = p.mass_kg * speed / (p.charge_c * 2.);
        let dt = 0.07 * radius / p.velocity(rel)[0];
        let mut worst_r: f64 = 0.;
        let mut worst_e: f64 = 0.;
        for _ in 0..5000 {
            boris_push(&mut p, dt, rel, |_| ([0.; 3], [0., 0., 2.]));
            let [x, y, _] = p.position_m;
            worst_r = worst_r.max(relative(x.hypot(y + radius), radius));
            worst_e = worst_e.max(relative(norm2(p.u_m_s), speed * speed));
        }
        println!("rel={rel}, radius {radius:.12e} m, max dr/r {worst_r:e}, max du²/u² {worst_e:e}");
        assert!(worst_r < 1e-3 && worst_e < 1e-12);
        boris_push(&mut p, dt, rel, |_| ([0., 0., 1e5], [0., 0., 2.]));
        assert!(relative(p.u_m_s[2], E_CHARGE * dt * 1e5 / AMU) < 1e-14);
    }
}

#[test]
fn mirror_loss_cone() {
    let mirror = Mirror {
        midplane_t: 1.,
        ratio: 4.,
        half_length_m: 1.,
    };
    assert!((mirror.loss_cone_deg() - 30.).abs() < 1e-12);
    for angle in [35_f64, 25.] {
        let (sin, cos) = angle.to_radians().sin_cos();
        let p = Particle {
            position_m: [0.; 3],
            u_m_s: [sin * 1e5, 0., cos * 1e5],
            mass_kg: AMU,
            charge_c: E_CHARGE,
        };
        let r = trace_orbit(p, Bottle::Mirror(mirror), 5e-10, 120000).unwrap();
        println!(
            "pitch {angle}°, t={} s, max dμ/μ={:e}, bounces={}, z={}",
            r.elapsed_s,
            r.max_relative_mu_error,
            r.parallel_reversals,
            r.final_particle.position_m[2]
        );
        assert!(r.max_relative_mu_error < 0.01);
        assert_eq!(r.wall_hit, angle < 30.);
        if r.wall_hit {
            assert!(r.final_particle.position_m[2] >= 1. && r.parallel_reversals == 0);
        } else {
            assert!(r.parallel_reversals >= 2);
        }
    }
}

#[test]
fn space_charge_limited_beam() {
    let mut baseline = 0.;
    for (dv, d) in [(1200., 0.001), (2400., 0.001), (1200., 0.002)] {
        let r = solve_diode(Ion::Xe, dv - 200., -200., d, 256).unwrap();
        let exact = child_langmuir_a_m2(Ion::Xe, dv, d);
        let j = r.current_density_a_m2;
        println!(
            "Xe+ gap {d} m, drop {dv} V, PIC {j:.10} A/m², CL {exact:.10}, relative error {:.6}, iterations {}",
            relative(j, exact),
            r.iterations
        );
        assert!(relative(j, exact) < 0.05);
        if baseline == 0. {
            baseline = j;
        }
        assert!(relative(j, baseline * (dv / 1200.).powf(1.5) * (0.001 / d).powi(2)) < 1e-9);
        assert!(r.potential_v.windows(2).all(|p| p[0] > p[1]));
        let expected = dv * (1. - 0.5_f64.powf(4. / 3.)) - 200.;
        assert!(relative(r.potential_v[128], expected) < 0.02);
        assert_eq!(r.interpolate(0.), Some(0.));
        let sample = 128.5_f64 / 256.;
        let expected_e = (4. / 3.) * dv / d * sample.cbrt();
        assert!(relative(r.interpolate(d * sample).unwrap(), expected_e) < 0.02);
        assert!(r.interpolate(-d).is_none());
        let rho = &r.charge_density_c_m3;
        let charge = (rho.iter().sum::<f64>() - 0.5 * (rho[0] + rho[256])) * d / 256.;
        assert!(relative(charge, j * r.transit_s) < 1e-12);
    }
    for ion in [Ion::Ar, Ion::Kr] {
        let j = solve_diode(ion, 1000., -200., 0.001, 128)
            .unwrap()
            .current_density_a_m2;
        assert!(relative(j, child_langmuir_a_m2(ion, 1200., 0.001)) < 0.05);
    }
}

#[test]
fn planar_cic_poisson() {
    let grid = Grid2d {
        gap_m: 1e-3,
        width_m: 0.5e-3,
        nx: 16,
        ny: 8,
        screen_v: 900.,
        accel_v: -100.,
    };
    let ion = MacroIon {
        particle: Particle {
            position_m: [0.00036, 0.00049, 0.],
            u_m_s: [0.; 3],
            mass_kg: Ion::Xe.mass_kg(),
            charge_c: E_CHARGE,
        },
        weight_per_m: 1e10,
    };
    let mut ions = vec![ion];
    let field = grid.advance(&mut ions, 1e-10).unwrap();
    let dx = grid.gap_m / 16.;
    let phi = &field.potential_v;
    let rho = &field.charge_density_c_m3;
    assert!(
        relative(
            rho.iter().sum::<f64>() * dx * dx,
            ion.weight_per_m * E_CHARGE
        ) < 1e-12
    );
    assert_eq!(rho.iter().filter(|&&x| x > 0.).count(), 4);
    for k in 8..128 {
        let lap =
            phi[k + 8] + phi[k - 8] + phi[k / 8 * 8 + (k + 1) % 8] + phi[k / 8 * 8 + (k + 7) % 8]
                - 4. * phi[k];
        assert!((lap + rho[k] * dx * dx / EPSILON_0).abs() < 2e-6);
    }
    assert!(ions[0].particle.u_m_s[0] > 0.);
    let e = field.interpolate(0.00036, 0.00049);
    assert!((e[0] - field.interpolate(0.00036, -0.00001)[0]).abs() < 1e-7);
    assert!(
        relative(
            ions[0].particle.u_m_s[0],
            e[0] * E_CHARGE * 1e-10 / ion.particle.mass_kg
        ) < 1e-12
    );
}

#[test]
fn cex_grid_breakthrough() {
    let s = ThrusterSpec {
        neutral_pressure_pa: 0.02,
        grid_thickness_m: 0.0002,
        accel_v: -300.,
        ..Default::default()
    };
    let mo = analyze_thruster(&s).unwrap();
    let carbon = analyze_thruster(&ThrusterSpec {
        grid: GridMaterial::PyrolyticCarbon,
        accel_v: -250.,
        ..s
    })
    .unwrap();
    println!(
        "Mo Y={} life={} h, C Y={} life={} h",
        mo.yield_atoms_per_ion,
        mo.sputter_life_hours.unwrap(),
        carbon.yield_atoms_per_ion,
        carbon.sputter_life_hours.unwrap()
    );
    assert!(mo.sputter_life_hours.unwrap() < 10000.);
    assert_eq!(mo.diagnostics, [SPUTTER_LIFE]);
    assert!(carbon.sputter_life_hours.unwrap() > 20000.);
    assert!(carbon.diagnostics.is_empty());
    assert!(
        analyze_thruster(&ThrusterSpec {
            neutral_pressure_pa: 0.,
            ..s
        })
        .unwrap()
        .sputter_life_hours
        .is_none()
    );
}

#[test]
fn toroidal_drift_and_bananas() {
    let spec = ConfinementSpec::default();
    let conf = confinement(&spec).unwrap();
    println!(
        "q=3 contained {} trapped {} passing {} max minor radii {:?}",
        conf.contained_fraction,
        conf.trapped_fraction,
        conf.passing_fraction,
        conf.orbits
            .iter()
            .map(|r| r.max_minor_radius_m)
            .collect::<Vec<_>>()
    );
    assert_eq!(conf.contained_fraction, 1.);
    assert!(conf.trapped_fraction > 0. && conf.passing_fraction > 0.);
    assert_eq!(conf.orbits[0].parallel_reversals, 0);
    assert!(
        conf.orbits
            .iter()
            .all(|o| o.max_minor_radius_m < spec.field.minor_radius_m)
    );
    let pure = confinement(&ConfinementSpec {
        field: Tokamak {
            safety_factor: None,
            ..spec.field
        },
        pitch_deg: vec![30.],
        ..spec.clone()
    })
    .unwrap();
    let orbit = &pure.orbits[0];
    let drift = orbit.vertical_gc_drift_m / orbit.elapsed_s;
    let expected = spec.speed_m_s.powi(2) * (0.75 + 0.25 / 2.) * spec.mass_kg
        / (spec.charge_c * spec.field.axis_field_t * spec.field.major_radius_m);
    println!(
        "Bphi drift {drift} m/s expected {expected} m/s, hit at {} s",
        orbit.elapsed_s
    );
    assert!(relative(drift, expected) < 0.02 && orbit.wall_hit);
}

#[test]
fn ntc_thermalization() {
    let count = 4096;
    let gas = Gas::Ar;
    let n = 1e21;
    let l = 0.064;
    let mut d = Dsmc {
        gas,
        length_m: l,
        cells: 64,
        weight_m2: n * l / count as f64,
        seed: 42,
        particles: (0..count)
            .map(|i| Molecule {
                x_m: l * (i as f64 + 0.5) / count as f64,
                velocity_m_s: {
                    let u = if i % 2 == 0 { 300. } else { -300. };
                    [u + 50., u + 30., u + 10.]
                },
                internal_j: 0.,
            })
            .collect(),
    };
    let before = gas_moments(gas, &d.particles).unwrap();
    assert!(relative(before.kurtosis, 1.) < 1e-12);
    let mut collisions = 0;
    for _ in 0..200 {
        collisions += d.step_periodic(3e-7).unwrap();
    }
    let after = gas_moments(gas, &d.particles).unwrap();
    let de = relative(after.kinetic_j, before.kinetic_j);
    let dp = (norm2(std::array::from_fn(|i| {
        after.momentum_kg_m_s[i] - before.momentum_kg_m_s[i]
    })) / norm2(before.momentum_kg_m_s))
    .sqrt();
    println!(
        "{collisions} collisions T={} -> {} K, kurtosis={}, dE/E={de:e}, dp/p={dp:e}",
        before.temperature_k, after.temperature_k, after.kurtosis
    );
    assert!(de < 1e-10 && dp < 1e-10);
    assert!(relative(after.temperature_k, gas.mass_kg() * 300_f64.powi(2) / KB) < 1e-10);
    assert!((after.kurtosis - 3.).abs() < 0.15);
    let variance = KB * after.temperature_k / gas.mass_kg();
    for axis in 0..3 {
        let v2 = d
            .particles
            .iter()
            .map(|p| (p.velocity_m_s[axis] - after.mean_m_s[axis]).powi(2))
            .sum::<f64>()
            / count as f64;
        assert!(relative(v2, variance) < 0.08);
    }
}

#[test]
fn hypersonic_wall_flux() {
    // Representative 100 km density and temperature with a pure N2 surrogate.
    let s = FlowSpec::default();
    let free = simulate_plate(&FlowSpec {
        density_m3: 1.2e15,
        ..s
    })
    .unwrap();
    let flow = simulate_plate(&s).unwrap();
    for r in [&free, &flow] {
        println!(
            "Kn={} q={} vs FM {} W/m² CD={} vs FM {}, {} hits {} collisions",
            r.knudsen,
            r.sampled.heat_w_m2,
            r.free_molecular.heat_w_m2,
            r.sampled.drag_coefficient,
            r.free_molecular.drag_coefficient,
            r.impacts,
            r.collisions
        );
        assert!(
            r.local_knudsen
                .iter()
                .flatten()
                .all(|x| x.is_finite() && *x > 0.)
        );
    }
    assert!(free.knudsen > 1000.);
    assert!(relative(free.sampled.heat_w_m2, free.free_molecular.heat_w_m2) < 0.04);
    assert!(
        relative(
            free.sampled.drag_coefficient,
            free.free_molecular.drag_coefficient
        ) < 0.04
    );
    let kinetic = 0.5 * s.density_m3 * s.gas.mass_kg() * s.speed_m_s.powi(3);
    assert!(relative(flow.free_molecular.heat_w_m2, kinetic) < 0.02);
    assert!(flow.collisions > flow.impacts);
    assert!((0.1..1.1).contains(&(flow.sampled.heat_w_m2 / kinetic)));
    assert_eq!(flow.diagnostics, [KNUDSEN_HEAT]);
}

#[test]
fn mistral_mesh() {
    let doc = parse_parts(
        include_str!("../../../samples/frontiers/ion-thruster.parts"),
        None,
    )
    .unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let report = analyze_plasma_and_rarefied(&mesh, &PlasmaSpec::default());
    assert!(report.diagnostics.is_empty());
    let stressed = analyze_plasma_and_rarefied(
        &mesh,
        &PlasmaSpec {
            thruster: Some(ThrusterSpec {
                neutral_pressure_pa: 0.02,
                grid_thickness_m: 0.0002,
                accel_v: -300.,
                ..Default::default()
            }),
            flow: Some(FlowSpec {
                density_m3: 1.2e15,
                heat_limit_w_m2: 5.,
                ..Default::default()
            }),
            tokamak: None,
        },
    );
    assert_eq!(stressed.diagnostics, [SPUTTER_LIFE, KNUDSEN_HEAT]);
    assert!(
        stressed
            .vertex_risk_01
            .iter()
            .all(|x| (0.0..=1.0).contains(x))
    );
    let t = report.thruster.unwrap();
    let risk = report.vertex_risk_01;
    println!(
        "Mistral {} vertices, thrust {} N, Isp {} s, life {} h",
        risk.len(),
        t.thrust_n,
        t.isp_s,
        t.sputter_life_hours.unwrap()
    );
    assert!(t.thrust_n > 0. && t.isp_s > 0. && t.sputter_life_hours.unwrap() > 0.);
    assert!(relative(t.thrust_n, t.mass_flow_kg_s * t.isp_s * 9.80665) < 1e-12);
    assert_eq!(risk.len(), mesh.vertices.len());
    assert!(risk.iter().all(|x| (0.0..=1.0).contains(x)));
    assert!(risk.windows(2).any(|p| p[0] != p[1]));
}
