#![forbid(unsafe_code)]
use parts_lang::{build_scene, parse_parts};
use parts_sim::magneto::*;
use std::f64::consts::{PI, TAU};

fn close(actual: f64, expected: f64, relative: f64) {
    assert!(
        (actual - expected).abs() <= relative * expected.abs(),
        "{actual} vs {expected}"
    );
}

#[test]
fn material_incremental_reluctivity() {
    use MagneticMaterial::*;
    for material in [
        SiliconSteelM19,
        LowCarbonSteel1018,
        Permendur49,
        FerriteMnZn,
        Air,
    ] {
        let bs = material.properties().0.unwrap_or(1.);
        let mut last_h = 0.;
        for i in 1..=1600 {
            let b = i as f64 * bs / 1000.;
            let q = b * b;
            let (nu, dnu) = material.reluctivity(q);
            assert!(nu * b > last_h && nu + 2. * q * dnu > 0.);
            assert!((nu + 2. * q * dnu) * MU_0 <= 1. + 1e-12);
            last_h = nu * b;
            let eps = 1e-6 * q;
            let fd =
                (material.reluctivity(q + eps).0 - material.reluctivity(q - eps).0) / (2. * eps);
            close(nu + 2. * q * dnu, nu + 2. * q * fd, 1e-4);
        }
        let (nu, dnu) = material.reluctivity(4. * bs * bs);
        close(nu + 8. * bs * bs * dnu, 1. / MU_0, 1e-12);
    }
}

#[test]
fn split_c_core_low_field_and_saturation() {
    let core = MagneticMaterial::SiliconSteelM19;
    let (radius, gap, width) = (0.05, 0.001, 0.005);
    let mut previous = 0.;
    for ni in [200., 1400., 1800., 3000., 6000.] {
        let mesh = c_core_mesh(core, radius, width, gap, ni, 64, 3).unwrap();
        let solution = solve_magnetostatic(&mesh).unwrap();
        let linear = MU_0 * ni / (gap + (TAU * radius - gap) / 4000.);
        let mean = solution.flux_t[..6]
            .iter()
            .map(|[x, y]| x.hypot(*y))
            .sum::<f64>()
            / 6.;
        println!(
            "C-core NI={ni} Bgap={mean:.9} linear={linear:.9} peak={} steps={} residual={:e} {:?}",
            solution.peak_b_t,
            solution.iterations,
            solution.relative_residual,
            solution.diagnostics
        );
        assert!(solution.relative_residual < 1e-8 && mean > previous);
        if ni == 200. {
            close(mean, linear, 0.02);
            assert!(solution.diagnostics.is_empty());
        }
        if ni >= 3000. {
            assert!(mean > 1.665 && mean < 0.7 * linear && solution.iterations > 1);
            assert_eq!(solution.diagnostics, [SATURATION]);
        }
        previous = mean;
    }
}

#[test]
fn planar_current_and_axisymmetric_uniform_bore() {
    let air = |nodes| MagneticTriangle {
        nodes,
        material: MagneticMaterial::Air,
        current_density_a_m2: 1e6,
    };
    let mut mesh = MagneticMesh {
        points_m: vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.], [0.5, 0.5]],
        dofs: vec![0, 0, 0, 0, 1],
        triangles: (0..4).map(|i| air([i, (i + 1) % 4, 4])).collect(),
        loads: vec![],
        axisymmetric: false,
    };
    let planar = solve_magnetostatic(&mesh).unwrap();
    close(planar.potential_tm[4], MU_0 * 1e6 / 12., 1e-12);
    assert!(planar.flux_t[0][0] > 0. && planar.flux_t[1][1] > 0.);
    mesh.points_m.pop();
    mesh.dofs = vec![0, 1, 2, 0];
    mesh.triangles = [[0, 1, 2], [0, 2, 3]]
        .map(|nodes| MagneticTriangle {
            current_density_a_m2: 0.,
            ..air(nodes)
        })
        .to_vec();
    mesh.axisymmetric = true;
    mesh.loads = vec![(1, PI * 1e6), (2, PI * 1e6)];
    for [br, bz] in solve_magnetostatic(&mesh).unwrap().flux_t {
        assert!(br.abs() < 1e-12);
        close(bz, MU_0 * 1e6, 1e-12);
    }
    mesh.dofs[0] = 1;
    assert!(solve_magnetostatic(&mesh).is_err());
}

#[test]
fn maxwell_virtual_work_and_cogging_harmonics() {
    let rotor = PmRotor {
        radius_m: 0.05,
        length_m: 0.08,
        gap_m: 0.001,
        pole_pairs: 4,
        slots: 12,
        slot_depth: 0.3,
        magnet_t: 1.1,
        stator_t: 0.45,
    };
    let load = |a| rotor.load(a, 1024).unwrap();
    let angle = 0.21;
    let h = 1e-6;
    let virtual_work = (load(angle - h).potential_j - load(angle + h).potential_j) / (2. * h);
    close(load(angle).torque_nm, virtual_work, 0.02);
    assert!(virtual_work.abs() > 1.);
    for (slots, order) in [(12, 24), (8, 8)] {
        let motor = PmRotor {
            slots,
            stator_t: 0.,
            ..rotor
        };
        let cog = |a| motor.load(a, 1024).unwrap().cogging_nm;
        let mut mean = 0.;
        let mut peak = 0_f64;
        for i in 0..96 {
            let a = TAU * (i as f64 + 0.13) / (96. * slots as f64);
            let torque = cog(a);
            mean += torque / 96.;
            peak = peak.max(torque.abs());
            assert!((torque - cog(a + TAU / order as f64)).abs() < 1e-10);
        }
        println!(
            "MST={} virtual={virtual_work} slots={slots} cycles={order} cog peak={peak} mean={mean:e}",
            load(angle).torque_nm
        );
        assert!(peak > 1e-3 && mean.abs() < 1e-10);
        assert!((cog(0.03) - cog(0.03 + PI / order as f64)).abs() > 0.001);
    }
    let patches = [StressPatch {
        normal_t: 1.,
        tangent_t: 0.5,
        area_m2: 0.002,
    }; 4];
    close(keeper_force_n(&patches), 0.008 * 0.75 / (2. * MU_0), 1e-12);
}

#[test]
fn copper_skin_depth_and_braking_peak() {
    let plate = EddyPlate {
        thickness_m: 0.0003,
        volume_m3: 1e-5,
        conductivity_s_m: COPPER_S_M,
        mu_r: 1.,
    };
    for (hz, mm) in [(50., 9.22), (10000., 0.652)] {
        let skin = skin_depth_m(hz, 1., COPPER_S_M) * 1000.;
        println!("Cu {hz} Hz delta={skin} mm");
        close(skin, mm, 0.001);
    }
    let drag = |rpm| plate.brake(rpm, 0.1, 0.02, 0.5);
    assert_eq!(drag(0.).torque_nm, 0.);
    close(drag(0.2).torque_nm, 2. * drag(0.1).torque_nm, 0.001);
    let peak = (1..=500)
        .map(|i| drag(i as f64))
        .max_by(|a, b| b.torque_nm.total_cmp(&a.torque_nm))
        .unwrap();
    println!("brake peak {peak:?}");
    close(peak.reynolds, 1., 0.05);
    assert!(drag(10000.).torque_nm.abs() < peak.torque_nm.abs() * 0.1);
    close(drag(-50.).torque_nm, -drag(50.).torque_nm, 1e-12);
    close(
        drag(50.).joule_w,
        -drag(50.).torque_nm * TAU * 50. / 60.,
        1e-12,
    );
}

#[test]
fn diffusion_limits_and_thermal_budget() {
    let foil = EddyPlate {
        thickness_m: 0.0001,
        volume_m3: 1e-5,
        conductivity_s_m: COPPER_S_M,
        mu_r: 1.,
    };
    let thin = foil.joule_w(50., 0.5);
    close(
        thin,
        PI * PI * 50. * 50. * 0.25 * 1e-8 * COPPER_S_M * 1e-5 / 6.,
        1e-6,
    );
    close(foil.core_loss_w(50., 0.5, 200., 2.) - thin, 0.025, 1e-10);
    assert_eq!(foil.joule_w(0., 2.), 0.);
    let slab = EddyPlate {
        thickness_m: 0.02,
        ..foil
    };
    let thick = slab.joule_w(1e4, 0.5);
    close(slab.joule_w(4e4, 0.5), 2. * thick, 1e-8);
    let heat = check_eddy_heat(thick, 0.1, 30.);
    println!("thin={thin} W thick={thick} W heat={heat:?}");
    assert_eq!(heat.diagnostics, [EDDY_HEAT]);
    assert!(check_eddy_heat(thin, 0.1, 30.).diagnostics.is_empty());
}

#[test]
fn circular_helmholtz_and_toroidal_fields() {
    let (r, ni) = (0.3, 1e6);
    let ring = Coil::circle(r, 0., ni, 128);
    assert!(biot_savart_t(std::slice::from_ref(&ring), ring.points_m[0]).is_err());
    let bz = biot_savart_t(&[ring], [0.; 3]).unwrap()[2];
    close(bz, MU_0 * ni / (2. * r), 0.002);
    let pair = biot_savart_t(&Coil::helmholtz(r, ni, 128), [0.; 3]).unwrap()[2];
    close(pair, 0.8_f64.powf(1.5) * MU_0 * ni / r, 0.002);
    let coils = Coil::toroidal(1., 0.55, 0.55, 12, ni, 128, false);
    let expected = MU_0 * 12. * ni / TAU;
    let mut avg = 0.;
    for i in 0..48 {
        let (s, c) = (TAU * i as f64 / 48.).sin_cos();
        let [bx, by, _] = biot_savart_t(&coils, [c, s, 0.]).unwrap();
        avg += (by * c - bx * s) / 48.;
    }
    let bore = biot_savart_t(&coils, [1., 0., 0.]).unwrap()[1];
    println!("ring B={bz} helmholtz={pair} TF bore={bore} avg={avg} exact={expected}");
    close(bore, expected, 0.02);
    close(avg, expected, 0.0001);
}

#[test]
fn tf_lorentz_pressure_and_hoop() {
    for (b, mpa) in [(5., 9.95), (12., 57.3)] {
        let p = magnetic_pressure_pa(b);
        let hoop = hoop_stress_pa(b, 1.5, 0.05);
        let force = lorentz_force_density([0., 2e8, 0.], [0., 0., b]);
        println!("B={b} T p={p} Pa hoop={hoop} Pa f={force:?}");
        close(p * 1e-6, mpa, 0.001);
        close(hoop, 30. * p, 1e-12);
        assert_eq!(force, [2e8 * b, 0., 0.]);
        // A thin solenoid with surface current B/μ₀ sees the mean
        // field B/2. Check the integrated radial load per metre of height.
        let coil = Coil::circle(1.5, 0., b / MU_0, 256);
        let forces = coil.segment_forces_n(&[[0., 0., b * 0.5]; 256]).unwrap();
        let mut radial = 0.;
        let mut net = [0.; 2];
        for (i, [x, y, _]) in forces.into_iter().enumerate() {
            let (s, c) = (TAU * (i as f64 + 0.5) / 256.).sin_cos();
            radial += x * c + y * s;
            net[0] += x;
            net[1] += y;
        }
        println!("integrated radial load={radial} N/m");
        close(radial, TAU * 1.5 * p, 0.0001);
        assert!(net[0].hypot(net[1]) < radial * 1e-12);
    }
}

#[test]
fn cad_magnetic_assemblies() {
    for source in [
        include_str!("../../../samples/frontiers/tokamak-sector.parts"),
        include_str!("../../../samples/frontiers/exo-actuator.parts"),
        include_str!("../../../samples/actuator-pod.parts"),
    ] {
        let mesh = build_scene(&parse_parts(source, None).unwrap()).unwrap();
        let spec = MagnetoSpec::default();
        let report = analyze_nonlinear_magnetics(&mesh, &spec);
        let risk = &report.vertex_risk_01;
        println!(
            "{} model={} peak={} T hoop={} Pa loss={} W active={}/{} {:?}",
            mesh.name,
            report.model,
            report.peak_b_t,
            report.hoop_stress_pa,
            report.eddy_power_w,
            risk.iter().filter(|v| **v >= 0.).count(),
            risk.len(),
            report.diagnostics
        );
        assert!(report.peak_b_t.is_finite() && report.peak_b_t > 0.);
        assert_eq!(risk.len(), mesh.vertices.len());
        assert!(risk.contains(&-1.) && risk.iter().any(|v| *v > 0.));
        assert!(risk.iter().all(|v| *v == -1. || (0.0..=1.0).contains(v)));
        if source.contains("tf_pack") {
            assert!(report.hoop_stress_pa.is_finite() && report.hoop_stress_pa > 0.);
            let hot = analyze_nonlinear_magnetics(
                &mesh,
                &MagnetoSpec {
                    ampere_turns: 1e5,
                    frequency_hz: 10000.,
                    ..spec
                },
            );
            assert!(hot.diagnostics.iter().any(|s| s == EDDY_HEAT));
            close(hot.peak_b_t, 100. * report.peak_b_t, 1e-9);
        } else if source.contains("part rotor") {
            assert!(report.diagnostics.iter().any(|s| s == SATURATION));
        }
    }
}
