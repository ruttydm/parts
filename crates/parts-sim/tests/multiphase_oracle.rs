#![forbid(unsafe_code)]
//! GIN-5890. Independent pressure, volume, energy and seating checks.
use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::multiphase::*;
use std::f64::consts::PI;

fn relative(actual: f64, reference: f64, tolerance: f64) {
    assert!(
        (actual - reference).abs() <= reference.abs() * tolerance,
        "{actual} vs {reference} with tolerance {tolerance}"
    );
}

#[test]
fn young_laplace_from_relaxed_bulk_pressures() {
    let spec = ShanChenSpec::default();
    let mut previous = f64::INFINITY;
    let mut gammas = Vec::new();
    for r in [12, 16, 20] {
        let d = simulate_inclusion(spec, Inclusion::Droplet, 2, r, 5000).unwrap();
        println!("Seed R={r} {d:?}");
        assert!(d.steps < 5000 && d.residual < 0.001);
        assert!(d.rho_l > d.rho_v && d.rho_v > 0.);
        relative(d.radius, r as f64, 0.02);
        // No Laplace-law helper in the measurement.
        let pressure = |rho: f64| (rho - 2.5 * (1. - (-rho).exp()).powi(2)) / 3.;
        let dp = pressure(d.rho_l) - pressure(d.rho_v);
        relative(d.pressure_jump, dp, 1e-10);
        assert!(dp > 0. && dp < previous);
        previous = dp;
        gammas.push(dp * d.radius);
    }
    let min = gammas.iter().copied().fold(f64::INFINITY, f64::min);
    let max = gammas.iter().copied().fold(0., f64::max);
    assert!(max / min - 1. < 0.05);
    let (liquid, vapor, gamma) = planar_coexistence(spec).unwrap();
    relative(spec.pressure(liquid), spec.pressure(vapor), 1e-5);
    for value in gammas {
        relative(value, gamma, 0.08);
    }
    let bubble = equilibrium_inclusion(spec, Inclusion::Bubble, 3, 32., liquid).unwrap();
    relative(
        spec.pressure(bubble.rho_v) - spec.pressure(liquid),
        2. * gamma / 32.,
        1e-10,
    );
}

#[test]
fn d3q19_wall_wetting_and_mass_conservation() {
    let run = |angle| {
        let spec = ShanChenSpec {
            contact_angle_deg: angle,
            ..Default::default()
        };
        let mut grid = ShanChenLattice::new(
            [6, 6, 6],
            vec![1.; 216],
            (0..216).map(|i| i < 36).collect(),
            spec,
        )
        .unwrap();
        for _ in 0..4 {
            grid.step().unwrap();
        }
        relative(grid.densities()[36..].iter().sum(), 180., 1e-12);
        grid.densities()[36]
    };
    assert!(run(30.) > run(130.));
}

#[test]
fn jurin_from_advected_volume() {
    for angle in [30., 130.] {
        let spec = CapillarySpec {
            contact_angle_deg: angle,
            ..Default::default()
        };
        let early = fill_capillary(&spec, 0.001, 1).unwrap();
        let state = fill_capillary(&spec, 0.001, 5000).unwrap();
        let jurin = 2. * 0.072 * angle.to_radians().cos() / (1000. * 9.81 * 0.0005);
        println!("theta={angle} h={} m Jurin={jurin} m", state.height_m);
        assert!(early.height_m.abs() < state.height_m.abs());
        assert_eq!(state.height_m < 0., angle > 90.);
        assert!(!state.reached_end);
        assert!(state.fractions.iter().all(|v| (0.0..=1.).contains(v)));
        relative(state.height_m, jurin, 0.08);
    }
}

#[test]
fn vof_flux_csf_and_wall_normal() {
    let alpha = (0..41 * 41)
        .map(|i| {
            let r = (f64::from(i % 41) - 20.).hypot(f64::from(i / 41) - 20.);
            0.5 * (1. + ((10. - r) / 2.).tanh())
        })
        .collect::<Vec<_>>();
    let volume: f64 = alpha.iter().sum();
    let mut grid = VofGrid::new(41, 41, 0.001, alpha).unwrap();
    let cell = grid.csf(0.072, None).unwrap()[20 * 41 + 30];
    relative(cell.curvature_m_inv, 100., 0.06);
    assert!(cell.force_n_m3[0] < 0. && cell.force_n_m3[1].abs() < 1e-9);
    grid.advect([0.3, -0.5], 0.001).unwrap();
    relative(grid.fractions().iter().sum(), volume, 1e-12);
    assert!(grid.fractions().iter().all(|v| (0.0..=1.).contains(v)));
    assert!(grid.advect([1., 1.], 0.001).is_err());
    let strip = VofGrid::new(
        5,
        5,
        0.001,
        (0..25).map(|i| if i < 10 { 1. } else { 0. }).collect(),
    )
    .unwrap();
    let angle = strip.csf(0.072, Some(30.)).unwrap();
    relative(angle[10].normal[0], -30_f64.to_radians().cos(), 1e-12);
}

#[test]
fn thermal_balance_and_channel_friction() {
    let s = ColdPlateSpec::default();
    let solve = |mode| solve_cold_plate(&ColdPlateSpec { mode, ..s }).unwrap();
    let liquid = solve(CoolingMode::SinglePhase);
    let boiling = solve(CoolingMode::BoilingPlate);
    let chamber = solve(CoolingMode::VaporChamber);
    println!("single {liquid:?}\nboiling {boiling:?}\nchamber {chamber:?}");
    assert_eq!(s.heat_w, 150.);
    assert!(boiling.delta_t_k < liquid.delta_t_k && chamber.delta_t_k < liquid.delta_t_k);
    assert!(
        chamber.max_wall_k < liquid.max_wall_k && chamber.dryout_margin > 0. && !chamber.dryout
    );
    relative(
        chamber.thermal_resistance_k_w,
        chamber.delta_t_k / 150.,
        1e-12,
    );
    relative(chamber.evaporation_kg_s * 2_257_000., 150., 1e-9);
    relative(chamber.condensation_kg_s, chamber.evaporation_kg_s, 1e-9);
    assert!(chamber.chf_ratio > 0. && chamber.chf_ratio < 1.);
    let velocity =
        s.mass_flow_kg_s / (958.4 * s.channel_count as f64 * PI * s.diameter_m.powi(2) / 4.);
    let re = 958.4 * velocity * s.diameter_m / 0.000282;
    assert!(re < 2300.);
    let darcy = (64. / re) * (s.length_m / s.diameter_m) * 958.4 * velocity.powi(2) / 2.;
    relative(liquid.pressure_drop_pa, darcy, 0.02);
    // Both phases laminar here. Integrate the multiplier using much finer
    // subintervals and Hagen-Poiseuille pressure losses for each phase.
    let x_end = 150. / (s.mass_flow_kg_s * 2_257_000.);
    let reference = (0..4096)
        .map(|i| {
            let x = x_end * (i as f64 + 0.5) / 4096.;
            let l = darcy * (1. - x);
            let v = darcy * x * (1.23e-5 / 2.82e-4) * (958.4 / 0.597);
            let inv_x = (v / l).sqrt();
            l * (1. + 5. * inv_x + inv_x.powi(2))
        })
        .sum::<f64>()
        / 4096.;
    relative(chamber.pressure_drop_pa, reference, 0.02);
    let overload = solve_cold_plate(&ColdPlateSpec { heat_w: 3000., ..s }).unwrap();
    assert!(overload.dryout && overload.dryout_margin < 0.);
    let lee = LeeModel::default();
    assert_eq!(lee.mass_source(0.3, 373.15), 0.);
    relative(
        lee.mass_source(0.3, 374.15),
        2000. * 0.3 * 958.4 / 373.15,
        1e-12,
    );
    relative(
        lee.mass_source(0.3, 372.15),
        -20000. * 0.7 * 0.597 / 373.15,
        1e-12,
    );
}

#[test]
fn seal_breach_and_repair() {
    let deep = Immersion::Ip68 { depth_m: 3. };
    for (immersion, pressure) in [(Immersion::Ip67, 9810.), (deep, 29430.)] {
        let r = analyze_seal(&SealSpec {
            immersion,
            ..Default::default()
        })
        .unwrap();
        println!("tight {r:?}");
        assert_eq!(r.nominal_squeeze, 0.25);
        relative(r.water_pa, pressure, 1e-12);
        assert!(r.diagnostic.is_none() && r.min_contact_pa > 1.5 * pressure);
    }
    let weak = SealSpec {
        immersion: deep,
        gap_mm: 1.8,
        bolt_count: 6,
        ..Default::default()
    };
    let r = analyze_seal(&weak).unwrap();
    println!("wide {r:?}");
    assert!(r.open_gap_mm > 0. && r.diagnostic.unwrap().starts_with("#IP_LEAK!"));
    assert_eq!(r.breach_at_mm, Some(20.));
    assert_eq!(r.required_bolt_count, Some(8));
    for (count, leak) in [(7, true), (8, false)] {
        let repaired = analyze_seal(&SealSpec {
            bolt_count: count,
            ..weak
        })
        .unwrap();
        assert_eq!(repaired.diagnostic.is_some(), leak);
    }
    for delta in [-1e-6, 1e-6] {
        let gap = weak.free_height_mm * (1. - r.required_squeeze - delta);
        let repaired = analyze_seal(&SealSpec {
            gap_mm: gap,
            ..weak
        })
        .unwrap();
        assert_eq!(repaired.open_gap_mm, 0.);
        assert_eq!(repaired.diagnostic.is_some(), delta < 0.);
    }
    let dynamic = analyze_seal(&SealSpec {
        velocity_m_s: 2.,
        contact_angle_deg: 60.,
        gasket: GasketKind::Flat,
        ..Default::default()
    })
    .unwrap();
    relative(dynamic.water_pa, 11810., 1e-12);
    relative(dynamic.capillary_pa, 3600., 1e-12);
}

fn sample_enclosure_source() -> &'static str {
    include_str!("../../../samples/electronics-enclosure.parts")
}
#[test]
fn enclosure_projection_and_compute_entries() {
    let doc = parse_parts(sample_enclosure_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let mut spec = MultiphaseSpec::default();
    let report = analyze_multiphase_and_seal(&doc, &mesh, &spec);
    assert!(report.diagnostics.is_empty(), "{:?}", report.diagnostics);
    assert!(!mesh.vertices.is_empty());
    assert_eq!(report.vertex_field_01.len(), mesh.vertices.len());
    println!("enclosure vertices {}", mesh.vertices.len());
    assert!(
        report
            .vertex_field_01
            .iter()
            .all(|v| v.is_finite() && (0.0..=1.).contains(v))
    );
    assert!(report.vertex_field_01.iter().any(|v| *v > 0.));
    assert!(
        report
            .vertex_field_01
            .iter()
            .any(|v| *v != report.vertex_field_01[0])
    );
    spec.seal.gap_mm = 2.1;
    spec.waterline_z_mm = f64::from(mesh.bounds.max.z);
    let flooded = analyze_multiphase_and_seal(&doc, &mesh, &spec);
    assert!(flooded.diagnostics.iter().any(|d| d.starts_with(IP_LEAK)));
    assert!(flooded.vertex_field_01.iter().all(|v| *v == 0.));
    spec.seal.gap_mm = f64::NAN;
    let invalid = analyze_multiphase_and_seal(&doc, &mesh, &spec);
    assert!(invalid.seal.is_none() && !invalid.diagnostics.is_empty());
    for name in ["shan_chen_step", "vof_csf_step"] {
        assert!(
            MULTIPHASE_VOF_WGSL.contains(&format!("@compute @workgroup_size(8,8,1)\nfn {name}("))
        );
    }
}
