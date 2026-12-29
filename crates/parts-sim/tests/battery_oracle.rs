#![forbid(unsafe_code)]

use parts_lang::{build_scene_for_doc, parse_parts, sample_actuator_pod_source};
use parts_sim::battery::*;
use std::collections::BTreeMap;

const NMC: CellChemistry = CellChemistry::Nmc811Cyl21700;

#[test]
fn discharge_and_bernardi_balance() {
    let op = OperatingPoint::default();
    let one = simulate_discharge(NMC, 1., op).unwrap();
    let three = simulate_discharge(NMC, 3., op).unwrap();
    let p = NMC.properties();
    let mut at_half = Vec::new();
    for run in [&one, &three] {
        let mut time = 0.;
        let mut energy = 0.;
        let mut wh = 0.;
        for s in &run.samples {
            let dt = s.time_s - time;
            let heat = s.current_a * (s.ocv_v - s.terminal_v)
                - s.current_a * (273.15 + s.start_c) * NMC.dudt_v_k(s.soc);
            assert!((heat - s.heat_w).abs() < 1e-10);
            energy += dt * (heat - op.cooling_w_k * (s.start_c - op.ambient_c));
            wh += dt * s.current_a * s.terminal_v / 3600.;
            time = s.time_s;
        }
        let last = run.samples.last().unwrap();
        let delta = last.temp_c - op.ambient_c;
        let error = (energy / (p.mass_kg * p.cp_j_kg_k * delta) - 1.).abs();
        let mid = run.samples.iter().find(|s| s.soc <= 0.5).unwrap();
        let sag = mid.ocv_v - mid.terminal_v;
        println!(
            "{}A {:?} t={time} s Wh={wh:.8} sag50={sag:.8} V heat50={:.8} W gen={:.8} J loss={:.8} J rise={delta:.8} K balance={error:e}",
            mid.current_a, run.stop, mid.heat_w, run.generated_j, run.lost_j
        );
        assert!(error < 0.01 && (energy - run.generated_j + run.lost_j).abs() < 1e-7);
        assert!((wh - run.delivered_wh).abs() < 1e-9);
        assert!(run.delivered_ah > 3.5 && run.delivered_ah <= 5.001);
        at_half.push((sag, mid.heat_w));
    }
    assert!(at_half[1].0 > at_half[0].0 && at_half[1].1 > at_half[0].1);
    assert!(three.delivered_wh < one.delivered_wh && three.generated_j > one.generated_j);
    assert!(
        three.peak_c > one.peak_c
            && three.samples.last().unwrap().temp_c > one.samples.last().unwrap().temp_c
    );
}

#[test]
fn adiabatic_oven_chemistry() {
    let nmc = simulate_oven(NMC, 2.).unwrap();
    let lfp = simulate_oven(CellChemistry::Lfp21700, 2.).unwrap();
    println!("NMC {nmc:?}\nLFP {lfp:?}");
    assert!((130.0..=170.).contains(&nmc.onset_c.unwrap()) && nmc.peak_c > 650.);
    assert!(lfp.onset_c.unwrap() > 200. && lfp.peak_c < nmc.peak_c);
    for (chem, run) in [(NMC, nmc), (CellChemistry::Lfp21700, lfp)] {
        let inventory = chem
            .runaway_stages()
            .iter()
            .map(|stage| stage.loading * stage.reaction.heat_j_kg)
            .sum::<f64>()
            * chem.properties().mass_kg;
        assert!(run.conversion.iter().all(|&x| (0.99..=1.).contains(&x)));
        assert!((run.reaction_j / inventory - 1.).abs() < 1e-6);
    }
}

#[test]
fn firewall_propagation_and_sizing() {
    let thick = FirewallSpec::default();
    let thin = FirewallSpec {
        barrier: Barrier::AirGap,
        thickness_mm: 0.5,
        ..thick
    };
    let air = simulate_propagation(NMC, &thin).unwrap();
    let aerogel = simulate_propagation(NMC, &thick).unwrap();
    let mm = minimum_firewall_mm(NMC, &thick).unwrap().unwrap();
    println!("air {air:?}\naerogel {aerogel:?} minimum={mm}");
    assert!(!air.contained && air.diagnostic.as_deref() == Some("#RUNAWAY!"));
    assert_eq!(air.cells[1].onset_s, air.propagation_delay_s);
    assert!((0.0..900.).contains(&air.propagation_delay_s.unwrap()));
    assert!(aerogel.contained && aerogel.window_s >= 900. && aerogel.diagnostic.is_none());
    assert!(aerogel.neighbor_peak_c.unwrap() < simulate_oven(NMC, 2.).unwrap().onset_c.unwrap());
    assert!(mm > 0.05 && mm <= 3.);
    for (thickness_mm, passes) in [(mm, true), (mm - 0.05, false)] {
        let test = FirewallSpec {
            thickness_mm,
            ..thick
        };
        assert_eq!(simulate_propagation(NMC, &test).unwrap().contained, passes);
    }
}

#[test]
fn constrained_pouch_stack() {
    let cell = CellChemistry::Nmc811Pouch;
    let petg = SwellingSpec {
        housing: HousingMaterial::Petg,
        wall_mm: 2.,
        ..SwellingSpec::default()
    };
    let run = analyze_swelling(cell, 4, &petg).unwrap();
    let rigid = analyze_swelling(cell, 4, &SwellingSpec::default()).unwrap();
    println!("PETG {run:?}\naluminum {rigid:?}");
    assert!((run.stack_expansion_mm - 2.88).abs() < 1e-10);
    assert!((run.residual_gap_mm + 2.38).abs() < 1e-10);
    assert!(run.wall_safety_factor.unwrap() < 1.5 && run.diagnostic.as_deref() == Some("#SWELL!"));
    assert!(
        rigid.wall_deflection_mm < run.wall_deflection_mm && rigid.pressure_mpa > run.pressure_mpa
    );
    assert!(
        rigid.pressure_mpa > cell.properties().pressure_limit_mpa && rigid.diagnostic.is_some()
    );
    let roomy = analyze_swelling(
        cell,
        4,
        &SwellingSpec {
            gap_mm: run.required_free_gap_mm,
            ..SwellingSpec::default()
        },
    )
    .unwrap();
    assert!(roomy.diagnostic.is_none() && roomy.preload_kn == 0.);
    assert!((run.required_foam_mm - 1.4289706034193523).abs() < 1e-9);
    assert!((run.minimum_safe_gap_mm - 1.2144853017096762).abs() < 1e-9);
    assert!((run.preload_kn - run.pressure_mpa * 90. * 135. / 1000.).abs() < 1e-10);
    for delta in [-1e-5, 1e-5] {
        let pad = SwellingSpec {
            foam_mm: run.required_foam_mm + delta,
            ..petg
        };
        let gap = SwellingSpec {
            gap_mm: run.minimum_safe_gap_mm + delta,
            ..petg
        };
        for design in [pad, gap] {
            assert_eq!(
                analyze_swelling(cell, 4, &design)
                    .unwrap()
                    .diagnostic
                    .is_none(),
                delta > 0.
            );
        }
    }
}

#[test]
fn actuator_pod_mesh_field() {
    let doc = parse_parts(sample_actuator_pod_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let report = analyze_battery_pack(&doc, &mesh, &BatteryPackSpec::default());
    let field = &report.vertex_field_01;
    println!(
        "vertices={} range={:?}..{:?} diagnostics={:?}",
        field.len(),
        field.iter().copied().reduce(f32::min),
        field.iter().copied().reduce(f32::max),
        report.diagnostics
    );
    assert!(!field.is_empty() && field.len() == mesh.vertices.len());
    assert!(
        field
            .iter()
            .all(|&v| v.is_finite() && (0.0..=1.).contains(&v))
    );
    assert!(field.iter().any(|&v| v < 0.9) && field.contains(&1.));
    assert!(report.propagation.unwrap().contained && report.minimum_firewall_mm.is_some());
}

#[test]
fn pulse_relaxation_fade_and_cold_charge() {
    let point = OperatingPoint {
        initial_soc: 0.80,
        cycles: 1000,
        ..OperatingPoint::default()
    };
    let pulse = [
        LoadStep {
            c_rate: 5.,
            duration_s: 30.,
        },
        LoadStep {
            c_rate: 0.,
            duration_s: 180.,
        },
        LoadStep {
            c_rate: 0.5,
            duration_s: 10.,
        },
    ];
    let report = simulate_profile(NMC, &pulse, point).unwrap();
    assert_eq!(report.stop, StopReason::ProfileEnd);
    assert!((report.available_ah - 4.25).abs() < 1e-8);
    let load = report.samples[29];
    let rest = report.samples[209];
    assert_eq!(load.soc, rest.soc);
    assert!(rest.terminal_v > load.terminal_v && rest.electrolyte_v < load.electrolyte_v);
    assert!(
        rest.surface_mol_m3[0] > load.surface_mol_m3[0]
            && rest.surface_mol_m3[1] < load.surface_mol_m3[1]
    );
    for i in 0..2 {
        assert!(rest.polarization_v[i] < load.polarization_v[i]);
    }
    let charge = [LoadStep {
        c_rate: -2.,
        duration_s: 10.,
    }];
    for ambient_c in [-20., 25.] {
        let run = simulate_profile(NMC, &charge, OperatingPoint { ambient_c, ..point }).unwrap();
        assert_eq!(run.plating_risk, ambient_c < 0.);
    }
}

#[test]
fn all_presets_and_rate_endpoints() {
    use CellChemistry::*;
    for cell in [
        NMC,
        Nmc811Pouch,
        Nca18650,
        LfpPrismatic,
        Lfp21700,
        LiPoDrone,
    ] {
        assert!(cell.r0_ohm(0.5, -10.) > cell.r0_ohm(0.5, 25.));
        assert!(cell.ocv_v(1., 25.) > cell.ocv_v(0., 25.));
        for rate in [0.5, 5.] {
            let run = simulate_discharge(cell, rate, OperatingPoint::default()).unwrap();
            assert!(
                run.delivered_wh > 0.
                    && run
                        .samples
                        .iter()
                        .all(|s| s.heat_w.is_finite() && s.terminal_v.is_finite())
            );
        }
    }
}

#[test]
fn three_dimensional_conservation_and_input_guards() {
    let p = NMC.properties();
    let spec = FirewallSpec {
        grid: [2, 2, 2],
        trigger: 7,
        plate_w_k_per_cell: 0.,
        window_s: 90.,
        ..FirewallSpec::default()
    };
    for barrier in [
        Barrier::AirGap,
        Barrier::Fr4,
        Barrier::SiliconePad,
        Barrier::Mica,
        Barrier::SilicaAerogel,
        Barrier::PhaseChangeWax,
    ] {
        let report = simulate_propagation(NMC, &FirewallSpec { barrier, ..spec }).unwrap();
        let cells = report.cells;
        assert!(cells[3].peak_c > 25. && cells[5].peak_c > 25. && cells[6].peak_c > 25.);
        assert!((cells[5].final_c - cells[6].final_c).abs() < 1e-9);
        let excess_heat = cells
            .iter()
            .enumerate()
            .map(|(i, c)| {
                (c.final_c - if i == 7 { 180. } else { 25. }) * p.cp_j_kg_k * p.mass_kg
                    - c.reaction_j
            })
            .sum::<f64>();
        if barrier == Barrier::PhaseChangeWax {
            assert!(excess_heat < 0.);
        } else {
            assert!(excess_heat.abs() < 1e-6);
        }
    }
    assert!(
        simulate_propagation(
            NMC,
            &FirewallSpec {
                grid: [usize::MAX, 2, 1],
                ..spec
            }
        )
        .is_err()
    );
    assert!(simulate_discharge(NMC, f64::NAN, OperatingPoint::default()).is_err());
    assert!(analyze_swelling(NMC, 0, &SwellingSpec::default()).is_err());
}
