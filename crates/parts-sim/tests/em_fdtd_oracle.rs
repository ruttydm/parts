#![forbid(unsafe_code)]
use parts_sim::em_fdtd::*;
use std::f64::consts::{PI, TAU};

// In-place radix-2 FFT on a real probe history.
fn dominant_hz(trace: &[f64], dt: f64) -> f64 {
    let n = trace.len();
    assert!(n.is_power_of_two());
    let mut bins = vec![(0., 0.); n];
    for (i, &sample) in trace.iter().enumerate() {
        bins[i.reverse_bits() >> (usize::BITS - n.trailing_zeros())] = (sample, 0.);
    }
    for level in 1..=n.trailing_zeros() {
        let m = 1 << level;
        for chunk in bins.chunks_exact_mut(m) {
            for k in 0..m / 2 {
                let (s, c) = (-TAU * k as f64 / m as f64).sin_cos();
                let (re, im) = chunk[k + m / 2];
                let (u, v) = (c * re - s * im, s * re + c * im);
                let (a, b) = chunk[k];
                chunk[k] = (a + u, b + v);
                chunk[k + m / 2] = (a - u, b - v);
            }
        }
    }
    let peak = (1..n / 2)
        .max_by(|&a, &b| {
            let power = |i: usize| bins[i].0.hypot(bins[i].1);
            power(a).total_cmp(&power(b))
        })
        .unwrap();
    peak as f64 / (n as f64 * dt)
}

fn impulse(n: usize) -> f64 {
    let x = (n as f64 - 24.) / 5.;
    x * (-x * x).exp()
}

#[test]
fn te101() {
    let mut grid = YeeGrid::new([16, 6, 12], [0.01, 0.009, 0.011], 0.96, Boundary::Pec);
    let mut trace = vec![];
    for n in 0..4096 {
        grid.step();
        let x = (n as f64 - 48.) / 9.;
        grid.inject_current([8, 3, 6], 1, x * (-x * x).exp());
        trace.push(grid.electric([8, 3, 6])[1]);
    }
    let exact = C_0 / 2. * (0.16_f64.powi(-2) + 0.132_f64.powi(-2)).sqrt();
    let measured = dominant_hz(&trace, grid.dt_s());
    eprintln!("TE101 measured {measured} Hz exact {exact} Hz");
    assert!((measured / exact - 1.).abs() < 0.02);
}

#[test]
fn cpml_pulse() {
    let run = |boundary| {
        let mut grid = YeeGrid::new([26; 3], [0.01; 3], 0.95, boundary);
        let mut peak: f64 = 0.;
        let mut late: f64 = 0.;
        for n in 0..200 {
            grid.step();
            grid.inject_current([13; 3], 2, impulse(n));
            if n < 50 {
                peak = peak.max(grid.vacuum_energy_j());
            }
            if n >= 170 {
                late = late.max(grid.vacuum_energy_j());
            }
        }
        (late, peak)
    };
    let (pec, _) = run(Boundary::Pec);
    let (open, peak) = run(Boundary::Open(Cpml::new(8)));
    eprintln!(
        "CPML late/PEC {} dB late/peak {} dB",
        10. * (open / pec).log10(),
        10. * (open / peak).log10()
    );
    assert!(open / pec < 3e-4 && open / peak < 3e-4);
}

#[test]
fn dipole() {
    let mut grid = YeeGrid::new([24, 24, 54], [0.01; 3], 0.95, Boundary::Open(Cpml::new(6)));
    let edge = [12, 12, 27];
    for z in 12..43 {
        if z != 27 {
            grid.set_edge([12, 12, z], 2, Material::Pec);
        }
    }
    let source = GapSource {
        edge,
        axis: 2,
        impedance_ohm: 50.,
        voltage_v: 1.,
        width_s: 1.9e-10,
        carrier_hz: 0.,
    };
    let frequencies: Vec<_> = (350..=600).step_by(2).map(|f| f as f64 * 1e6).collect();
    let sweep = sweep_port(&mut grid.clone(), source, 1150, &frequencies).unwrap();
    let f = sweep.resonance.frequency_hz;
    let length = 0.31 * f / C_0;
    let pattern = radiation_pattern(&mut grid, source, 1150, f).unwrap();
    eprintln!(
        "dipole {:#?}, L/lambda {length}, BW {} Hz, D {} dBi, gain {} dBi, efficiency {}",
        sweep.resonance,
        sweep.bandwidth_10db_hz,
        pattern.peak_directivity_dbi,
        pattern.peak_gain_dbi,
        pattern.radiation_efficiency
    );
    assert!((0.45..=0.50).contains(&length));
    assert!(sweep.resonance.s11_db < -10. && sweep.bandwidth_10db_hz > 0.);
    assert!((1.5..2.8).contains(&pattern.peak_directivity_dbi));
}

#[test]
fn slot_sensitivity() {
    let mut cage = YeeGrid::new([30; 3], [0.01; 3], 0.94, Boundary::Open(Cpml::new(6)));
    // Six contiguous PEC sheets with a single slot in the top.
    for normal in 0..3 {
        for coord in [9, 21] {
            let a = (normal + 1) % 3;
            let b = (normal + 2) % 3;
            let mut p = [0; 3];
            p[normal] = coord;
            for x in 9..=21 {
                for y in 9..=21 {
                    p[a] = x;
                    p[b] = y;
                    if x < 21 {
                        cage.set_edge(p, a, Material::Pec);
                    }
                    if y < 21 {
                        cage.set_edge(p, b, Material::Pec);
                    }
                }
            }
        }
    }
    let run = |width_m, contact_s, bridge_h| {
        let mut grid = cage.clone();
        let seam = SlotSeam {
            start: [10, 15, 21],
            along: 0,
            across: 1,
            segments: 11,
            width_m,
            wall_m: 0.001,
            contact_s,
            bridge_h,
        };
        grid.open_seam(seam).unwrap();
        let source = GapSource {
            edge: [15, 15, 18],
            axis: 1,
            impedance_ohm: 50.,
            voltage_v: 5.,
            width_s: 2.5e-10,
            carrier_hz: 900e6,
        };
        radiation_pattern(&mut grid, source, 700, 900e6).unwrap()
    };
    let tight = run(0.00005, 1., Some(0.5e-9));
    let wide = run(0.01, 0., None);
    eprintln!(
        "seam tight {} wide {} dBµV/m {:?}",
        tight.peak_3m_dbuv_m, wide.peak_3m_dbuv_m, wide.diagnostics
    );
    eprintln!("power {} {}", wide.accepted_w, wide.radiated_w);
    assert!(wide.peak_3m_dbuv_m > tight.peak_3m_dbuv_m + 6.);
    assert!(
        wide.diagnostics
            .iter()
            .any(|d| d.starts_with("#EMI_LEAK! FCC"))
    );
    assert!(
        !tight
            .diagnostics
            .iter()
            .any(|d| d.starts_with("#EMI_LEAK!"))
    );
}

#[test]
fn qi_neumann() {
    let coil = Coil {
        inner_radius_m: 0.02,
        turns: 1,
        pitch_m: 0.,
        wire_radius_m: 0.0003,
        resistance_ohm: 0.08,
    };
    let run = |gap_m, offset| {
        qi_coupling(
            coil,
            coil,
            QiSpec {
                gap_m,
                offset_m: [offset, 0.],
                frequency_hz: 150e3,
                load_ohm: 2.,
                shield_factor: 1.,
                panels_per_turn: 512,
            },
        )
        .unwrap()
    };
    // Maxwell's expression via independent complete elliptic integrals.
    let radius = coil.inner_radius_m;
    let m = 4. * radius * radius / (4. * radius * radius + 0.006_f64.powi(2));
    let du = 0.5 * PI / 4096.;
    let (mut k, mut e) = (0., 0.);
    for n in 0..4096 {
        let term = (1. - m * ((n as f64 + 0.5) * du).sin().powi(2)).sqrt();
        k += du / term;
        e += du * term;
    }
    let exact = MU_0 * radius * ((2. - m) * k - 2. * e) / m.sqrt();
    let result = run(0.006, 0.);
    let gaps = [0.003, 0.006, 0.012].map(|gap| run(gap, 0.).coupling);
    let offsets = [0., 0.005, 0.01].map(|offset| run(0.006, offset).coupling);
    eprintln!("Qi {result:?} exact {exact} H, k gap {gaps:?}, k offset {offsets:?}");
    assert!((result.mutual_h / exact - 1.).abs() < 0.02);
    for values in [gaps, offsets] {
        assert!(values.windows(2).all(|p| p[0] > p[1] && p[1] > 0.));
    }
    assert!(result.efficiency > 0. && result.efficiency < 1.);
}

#[test]
fn actuator_mesh_and_wgsl() {
    use parts_lang::{build_scene, parse_parts, sample_actuator_pod_source};
    let doc = parse_parts(sample_actuator_pod_source(), None).unwrap();
    let mesh = build_scene(&doc).unwrap();
    let report = analyze_enclosure_emi(&doc, &mesh, &EmFdtdSpec::default());
    eprintln!(
        "mesh {} vertices, {:?} cells, gap {:?}, warnings {:?}",
        mesh.vertices.len(),
        report.grid_cells,
        report.feed_edge,
        report.diagnostics
    );
    assert!(report.sweep.is_some() && report.radiation.is_some());
    assert_eq!(report.vertex_field_01.len(), mesh.vertices.len());
    assert!(
        report
            .vertex_field_01
            .iter()
            .all(|x| (0.0..=1.0).contains(x))
    );
    assert!(report.vertex_field_01.contains(&1.));
    assert_eq!(MAXWELL_FDTD_WGSL.matches("@compute").count(), 2);
    for name in ["fn update_e(", "fn update_h(", "psi_h", "psi_e"] {
        assert!(MAXWELL_FDTD_WGSL.contains(name));
    }
}

#[test]
fn material_cfl_and_limits() {
    let spacing = [0.002, 0.003, 0.005];
    let mut faces = [[Boundary::Pec; 2]; 3];
    faces[0][1] = Boundary::Open(Cpml::new(4));
    let mut grid = YeeGrid::with_faces([12; 3], spacing, 0.98, faces);
    let expected =
        0.98 / (C_0 * (spacing[0].powi(-2) + spacing[1].powi(-2) + spacing[2].powi(-2)).sqrt());
    assert!((grid.dt_s() / expected - 1.).abs() < 1e-12);
    let p = [4; 3];
    grid.set_edge(p, 0, Material::from_label("FR-4").unwrap());
    grid.set_edge(p, 1, Material::from_label("Copper").unwrap());
    grid.set_edge(
        p,
        2,
        Material::Medium {
            eps_r: 1.,
            sigma_s_m: 0.25,
        },
    );
    grid.step();
    for a in 0..3 {
        grid.inject_current(p, a, 1.);
    }
    let [x, y, z] = grid.electric(p);
    assert!((x + expected / (4.4 * EPS_0)).abs() < 1e-12);
    assert_eq!(y, 0.);
    assert!((z + expected / (EPS_0 + 0.125 * expected)).abs() < 1e-12);
    assert_eq!(class_b_limits_dbuv_m(88e6), Some([40., 40.]));
    assert_eq!(class_b_limits_dbuv_m(230e6).unwrap()[1], 40.);
    assert_eq!(emi_diagnostics(900e6, 46.5).len(), 1);
    assert!(emi_diagnostics(1e6, 0.)[0].starts_with("#APPROX!"));
}

#[test]
fn shielded_spiral() {
    let a = Coil {
        inner_radius_m: 0.012,
        turns: 4,
        pitch_m: 0.001,
        wire_radius_m: 0.0003,
        resistance_ohm: 0.12,
    };
    let b = Coil { turns: 3, ..a };
    let spec = QiSpec {
        gap_m: 0.005,
        offset_m: [0.002, -0.001],
        frequency_hz: 150e3,
        load_ohm: 4.,
        shield_factor: 1.,
        panels_per_turn: 160,
    };
    let air = qi_coupling(a, b, spec).unwrap();
    let shielded = qi_coupling(
        a,
        b,
        QiSpec {
            shield_factor: 0.5,
            ..spec
        },
    )
    .unwrap();
    let reverse = qi_coupling(
        b,
        a,
        QiSpec {
            offset_m: [-0.002, 0.001],
            ..spec
        },
    )
    .unwrap();
    assert!((air.mutual_h / reverse.mutual_h - 1.).abs() < 1e-10);
    assert_eq!(shielded.mutual_h, air.mutual_h * 0.5);
    assert!(shielded.efficiency < air.efficiency);
}
