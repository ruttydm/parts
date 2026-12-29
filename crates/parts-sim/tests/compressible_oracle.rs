#![forbid(unsafe_code)]
use parts_sim::compressible::*;

fn rel(value: f64, reference: f64) -> f64 {
    (value / reference - 1.).abs()
}

#[test]
fn sod_dg_p1() {
    let t = 0.2;
    let gas = Gas::AIR;
    let exact = sod_exact();
    let sol = solve_sod(240, Degree::P1, t).unwrap();
    let q = &sol.averages;
    assert!(sol.nodes.iter().chain(q).all(|s| s.physical(gas)));
    let mut l1 = [0.; 3];
    let mut norm = [0.; 3];
    for (i, s) in q.iter().enumerate() {
        let r = exact.sample((i as f64 + 0.5) * sol.dx, t);
        for (k, (a, b)) in [
            (s.rho, r.rho),
            (s.u(), r.u()),
            (s.pressure(gas), r.pressure(gas)),
        ]
        .into_iter()
        .enumerate()
        {
            l1[k] += (a - b).abs();
            norm[k] += b.abs();
        }
    }
    for i in 0..3 {
        l1[i] /= norm[i];
    }
    let speed = |threshold: f64, field: fn(State) -> f64| {
        let i = q
            .windows(2)
            .rposition(|pair| field(pair[0]) >= threshold && field(pair[1]) < threshold)
            .unwrap();
        let frac = (field(q[i]) - threshold) / (field(q[i]) - field(q[i + 1]));
        ((i as f64 + 0.5 + frac) * sol.dx - 0.5) / t
    };
    let shock = speed(0.5 * (exact.pressure + 0.1), |s| s.pressure(Gas::AIR));
    let contact = speed(0.5 * (exact.left_density + exact.right_density), |s| s.rho);
    let plateau = &q[177..194];
    let p = plateau.iter().map(|s| s.pressure(gas)).sum::<f64>() / plateau.len() as f64;
    let rho = plateau.iter().map(|s| s.rho).sum::<f64>() / plateau.len() as f64;
    println!(
        "Sod {exact:?} vs shock {shock}, contact {contact}, p {p}, rho {rho}, relative L1 {l1:?}"
    );
    assert!(l1.iter().all(|err| *err < 0.03));
    assert!(rel(shock, exact.shock_speed) < 0.03 && rel(contact, exact.contact_speed) < 0.03);
    assert!(rel(p, exact.pressure) < 0.03 && rel(rho, exact.right_density) < 0.03);
}
#[test]
fn de_laval_dg() {
    let spec = NozzleSpec::default();
    let result = solve_nozzle(&spec).unwrap();
    let target = mach_from_area(2., 1.4, true).unwrap();
    println!(
        "De Laval throat {} exit {} (ref {target}) mdot {} (ref {}) spread {} {:?}",
        result.throat_mach,
        result.exit_mach,
        result.mass_flow_kg_s,
        spec.choked_mass_flow(),
        result.mass_flow_spread,
        result.diagnostics
    );
    assert!((result.throat_mach - 1.).abs() < 0.05 && result.choked);
    assert!(rel(result.exit_mach, target) < 0.025);
    assert!(rel(result.mass_flow_kg_s, spec.choked_mass_flow()) < 0.025);
    assert!(result.mass_flow_spread < 0.025);
}

#[test]
fn wedge_oblique_shock() {
    let theta = 10_f64.to_radians();
    let theory = oblique_shock(2., theta, 1.4, false).unwrap();
    let s = FlowSpec::wedge(2., theta, 56, 36);
    let sol = solve_flow_2d(&s).unwrap();
    let mut m = 0.;
    let mut p = 0.;
    let mut count = 0.;
    // Interior patch 60–90% downstream and 5–17% above the wedge.
    for j in 2..6 {
        for i in 34..50 {
            let q = sol.states[j * sol.nx + i];
            m += q.mach(s.gas);
            p += q.pressure(s.gas) / s.inlet.pressure(s.gas);
            count += 1.;
        }
    }
    m /= count;
    p /= count;
    println!(
        "Wedge {theory:?} vs M {m} ratio {p} jump {} Pa steps {}",
        sol.shock_pressure_jump_pa, sol.steps
    );
    assert!(rel(m, theory.downstream_mach) < 0.06);
    assert!(rel(p, theory.pressure_ratio) < 0.06);
    assert!(sol.diagnostics.iter().any(|d| d == "#SHOCK!"));
    assert!(sol.states.iter().all(|q| q.physical(s.gas)));
}

#[test]
fn viscous_duct() {
    let mut s = FlowSpec::wedge(0.65, 0., 20, 12);
    s.open_top = false;
    s.kinematic_viscosity = 0.01;
    s.inlet_nu_tilde = 0.03;
    let sol = solve_flow_2d(&s).unwrap();
    assert!(sol.nu_tilde.iter().all(|v| v.is_finite() && *v >= 0.));
    assert!(sol.nu_tilde[10] < sol.nu_tilde[6 * sol.nx + 10]);
    assert!(sol.states[10].u() < sol.states[6 * sol.nx + 10].u());
    assert!(sol.diagnostics.is_empty());
}

#[test]
fn aerospike_frontier() {
    use parts_lang::{build_scene_for_doc, parse_parts};
    let text = include_str!("../../../samples/frontiers/aerospike-thruster.parts");
    let doc = parse_parts(text, None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    assert!(!mesh.vertices.is_empty());
    let spec = CompressibleSpec::Nozzle(NozzleSpec {
        kind: NozzleKind::Aerospike,
        gas: Gas::EXHAUST,
        chamber_pressure_pa: 4e6,
        chamber_temperature_k: 3300.,
        ambient_pressure_pa: 101325.,
        exit_area_ratio: 3.,
        ..Default::default()
    });
    let report = analyze_compressible_flow(&doc, &mesh, &spec);
    println!(
        "Aerospike Mach {}, thrust {} N, Isp {} s, flow {} kg/s vertices {} diagnostics {:?}",
        report.exit_mach,
        report.thrust_n,
        report.isp_s,
        report.mass_flow_kg_s,
        mesh.vertices.len(),
        report.diagnostics
    );
    assert!(report.exit_mach > 1. && report.thrust_n > 0. && report.isp_s > 0.);
    assert!(report.choked_mass_flow_kg_s > 0.);
    for field in [&report.vertex_mach_01, &report.vertex_pressure_01] {
        assert_eq!(field.len(), mesh.vertices.len());
        assert!(
            field
                .iter()
                .all(|v| v.is_finite() && (0. ..=1.).contains(v))
        );
        assert!(field.iter().any(|v| *v != field[0]));
    }
    for entry in ["compute_hllc_fluxes", "rk_update_state"] {
        assert!(
            COMPRESSIBLE_DG_WGSL.contains(&format!("@compute @workgroup_size(64)\nfn {entry}("))
        );
    }
}

#[test]
fn gas_contacts_and_references() {
    for gas in [Gas::AIR, Gas::EXHAUST, Gas::XENON] {
        let q = gas.isentropic(1e6, 900., 2.);
        let (p0, t0) = q.stagnation(gas);
        assert!(rel(p0, 1e6) < 1e-12 && rel(t0, 900.) < 1e-12 && rel(q.mach(gas), 2.) < 1e-12);
        let l = gas.state(1., 8., 0., 1.);
        let r = gas.state(0.5, -4., 0., 1.);
        let f = hllc_flux(l, r, gas, [0., 1.]);
        assert!(
            f.rho.abs() < 1e-12
                && f.mx.abs() < 1e-12
                && rel(f.my, 1.) < 1e-12
                && f.energy.abs() < 1e-12
        );
        for m in [0.2, 1., 2.5] {
            let ratio = area_mach(m, gas.gamma);
            assert!(rel(mach_from_area(ratio, gas.gamma, m > 1.).unwrap(), m) < 1e-12);
        }
    }
    assert!(oblique_shock(2., 40_f64.to_radians(), 1.4, false).is_none());
    assert!(rel(sod_exact().pressure, 0.303130178) < 1e-8);
}

#[test]
fn p2_and_back_pressure() {
    let result = solve_sod(80, Degree::P2, 0.2).unwrap();
    assert_eq!(result.nodes.len(), 240);
    assert!(result.nodes.iter().all(|v| v.physical(Gas::AIR)));
    assert!(
        rel(
            result.averages.iter().map(|q| q.rho).sum::<f64>() * result.dx,
            0.5625
        ) < 1e-7
    );
    let s = NozzleSpec {
        ambient_pressure_pa: 150000.,
        degree: Degree::P2,
        cells: 40,
        ..Default::default()
    };
    let result = solve_nozzle(&s).unwrap();
    println!(
        "P2 throat {}, exit {}, spread {}, diagnostics {:?}",
        result.throat_mach, result.exit_mach, result.mass_flow_spread, result.diagnostics
    );
    assert!(result.overexpanded && result.shock_pressure_jump_pa > 0.);
    assert!(result.diagnostics.iter().any(|v| v == "#SHOCK!"));
}

#[test]
fn normal_shock_and_unchoked_discharge() {
    let mut s = NozzleSpec {
        ambient_pressure_pa: 800000.,
        cells: 48,
        crossings: 14.,
        ..Default::default()
    };
    let shocked = solve_nozzle(&s).unwrap();
    assert!(shocked.choked && !shocked.overexpanded && shocked.exit_mach < 1.);
    assert!(shocked.states.iter().any(|q| q.mach(s.gas) > 1.2));
    assert!(
        shocked.shock_pressure_jump_pa > 0. && shocked.diagnostics.iter().any(|d| d == "#SHOCK!")
    );
    assert!(rel(shocked.mass_flow_kg_s, s.choked_mass_flow()) < 0.025);
    s.ambient_pressure_pa = 970000.;
    let sub = solve_nozzle(&s).unwrap();
    assert!(!sub.choked && sub.shock_pressure_jump_pa == 0.);
    assert!(sub.mass_flow_kg_s < s.choked_mass_flow());
}

#[test]
fn symmetric_expansion_stays_positive() {
    let gas = Gas::AIR;
    let sol = solve_dg_1d(gas, Degree::P1, 100, 1., 0.08, |x| {
        gas.state(1., if x < 0.5 { -2. } else { 2. }, 0., 0.4)
    })
    .unwrap();
    assert!(sol.nodes.iter().all(|q| q.physical(gas)));
    assert!(sol.averages[50].pressure(gas) < 0.05);
    for (a, b) in sol.averages.iter().zip(sol.averages.iter().rev()) {
        assert!((a.rho - b.rho).abs() < 1e-10 && (a.mx + b.mx).abs() < 1e-10);
    }
}
