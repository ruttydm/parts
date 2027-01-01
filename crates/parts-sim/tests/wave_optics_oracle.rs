#![forbid(unsafe_code)]

use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::wave_optics::*;
use std::f64::consts::{PI, TAU};

#[test]
fn rectangular_parseval_and_round_trip() {
    let source: Vec<_> = (0..128 * 64)
        .map(|i| Complex::new((0.71 * i as f64).sin(), (0.33 * i as f64).cos()))
        .collect();
    let mut field = source.clone();
    let energy = |data: &[Complex]| data.iter().map(|z| z.norm_sq()).sum::<f64>();
    fft_2d(&mut field, 128, 64, false).unwrap();
    let relative = (energy(&field) / (field.len() as f64 * energy(&source)) - 1.).abs();
    fft_2d(&mut field, 128, 64, true).unwrap();
    let max_error = field
        .iter()
        .zip(source)
        .map(|(a, b)| (*a - b).norm_sq().sqrt())
        .fold(0., f64::max);
    println!("Parseval relative {relative:e}, round trip max {max_error:e}");
    assert!(relative < 1e-12 && max_error < 1e-12);
    let mut impulse = [Complex::default(); 4];
    impulse[1].re = 1.;
    fft_1d(&mut impulse, false).unwrap();
    assert!((impulse[1].im + 1.).abs() < 1e-15);
    assert!(fft_1d(&mut impulse[..3], false).is_err());
}

#[test]
fn plane_wave_phase_and_evanescent_decay() {
    let lambda = 1e-6;
    let pitch = lambda / 4.;
    let z = lambda / 3.;
    for (cycles, method) in [
        (1, Propagation::AngularSpectrum),
        (1, Propagation::Fresnel),
        (4, Propagation::AngularSpectrum),
    ] {
        let mut wave: Vec<_> = (0..64)
            .map(|i| Complex::cis(TAU * (i % 8 * cycles) as f64 / 8.))
            .collect();
        let initial = wave.clone();
        propagate(&mut wave, 8, 8, pitch, lambda, z, method).unwrap();
        let kz = TAU * z / lambda;
        let h = match (cycles, method) {
            (4, _) => Complex::new((-3_f64.sqrt() * kz).exp(), 0.),
            (_, Propagation::AngularSpectrum) => Complex::cis(0.75_f64.sqrt() * kz),
            _ => Complex::cis(0.875 * kz),
        };
        let error = wave
            .iter()
            .zip(initial)
            .map(|(a, b)| (*a - b * h).norm_sq().sqrt())
            .fold(0., f64::max);
        println!("{method:?} cycles {cycles}, transfer error {error:e}");
        assert!(error < 1e-12);
    }
}

#[test]
fn first_dark_ring_and_encircled_power_from_fft_pixels() {
    let spec = PupilSpec {
        grid_size: 1024,
        pupil_samples: 100,
        ..Default::default()
    };
    let f = circular_pupil(&spec).unwrap().focal_plane;
    let n = f.grid_size;
    let axis = &f.psf[n / 2 * n + n / 2..(n / 2 + 1) * n];
    let i = (1..axis.len() - 1)
        .find(|&i| axis[i] < axis[i - 1] && axis[i] <= axis[i + 1])
        .unwrap();
    // Subpixel minimum of a local quadratic, without using the theoretical zero.
    let correction = 0.5 * (axis[i - 1] - axis[i + 1]) / (axis[i - 1] - 2. * axis[i] + axis[i + 1]);
    let measured = (i as f64 + correction) * f.pixel_m;
    let airy = 1.22 * spec.wavelength_m * spec.focal_length_m / spec.diameter_m;
    let ee = f.encircled_energy(airy);
    println!(
        "Airy {measured:e} m vs {airy:e}, encircled {ee:.10}, central Strehl {:.12}",
        f.on_axis_strehl
    );
    assert!((measured / airy - 1.).abs() < 0.02);
    assert!((f.airy_radius_m / airy - 1.).abs() < 1e-12);
    assert!((ee - 0.8378).abs() < 0.005);
    assert!((f.on_axis_strehl - 1.).abs() < 1e-6);
    assert!((f.psf.iter().sum::<f64>() - 1.).abs() < 1e-12);
}

#[test]
fn circular_incoherent_mtf_half_cutoff() {
    let spec = PupilSpec::default();
    let f = circular_pupil(&spec).unwrap().focal_plane;
    let fc = spec.diameter_m / (spec.wavelength_m * spec.focal_length_m);
    let origin = f.grid_size / 2 * (f.grid_size + 1);
    let index = (0.5 * fc / f.frequency_step_per_m).round() as usize;
    let theory = 2. / PI * (0.5_f64.acos() - 0.5 * 0.75_f64.sqrt());
    let measured = f.mtf[origin + index];
    println!(
        "MTF {measured:.12} vs {theory:.12} at {:.6} cycles/m",
        fc / 2.
    );
    assert!((measured / theory - 1.).abs() < 0.03);
    assert!((f.mtf[origin + index * f.grid_size] - measured).abs() < 1e-12);
    assert!(f.mtf[origin + 2 * index] < 1e-12);
}

#[test]
fn noll_orthonormality_and_orientation() {
    let mut gram = [[0.; 15]; 15];
    for i in 0..512 {
        let rho = ((i as f64 + 0.5) / 512.).sqrt();
        for j in 0..32 {
            let theta = TAU * j as f64 / 32.;
            let z = zernike_modes(rho * theta.cos(), rho * theta.sin());
            for (a, row) in gram.iter_mut().enumerate() {
                for (b, dot) in row.iter_mut().enumerate() {
                    *dot += z[a] * z[b] / (32. * 512.);
                }
            }
        }
    }
    let mut error = 0_f64;
    for (i, row) in gram.iter().enumerate() {
        for (j, &dot) in row.iter().enumerate() {
            error = error.max((dot - f64::from(i == j)).abs());
        }
    }
    println!("Noll Gram matrix max error {error:e}");
    assert!(error < 5e-5);
    assert_eq!(zernike(2, 1., 0.), Some(2.));
    assert_eq!(zernike(11, 0., 0.), Some(5_f64.sqrt()));
    assert_eq!(zernike(16, 0., 0.), None);
}

#[test]
fn spherical_strehl_against_radial_integral_and_marechal() {
    for sigma in [0.075, 0.15] {
        let mut p = PupilSpec {
            grid_size: 512,
            pupil_samples: 240,
            ..Default::default()
        };
        p.zernike_waves[0] = 9.;
        p.zernike_waves[10] = sigma;
        let d = circular_pupil(&p).unwrap();
        let measured = d.focal_plane.strehl;
        // Direct disk integral in u=rho², independent of the Cartesian pupil.
        let exact = (0..16384)
            .map(|i| {
                let u = (i as f64 + 0.5) / 16384.;
                Complex::cis(TAU * sigma * 5_f64.sqrt() * (6. * u * u - 6. * u + 1.))
                    * (1. / 16384.)
            })
            .fold(Complex::default(), |a, b| a + b)
            .norm_sq();
        let approx = (-(TAU * sigma).powi(2)).exp();
        println!(
            "Z11 {sigma} waves, FFT {measured:.10}, integral {exact:.10}, Marechal {:.10}",
            d.marechal_strehl
        );
        assert_eq!(d.rms_waves, sigma);
        assert!((measured - exact).abs() < 0.003);
        assert!((d.marechal_strehl - approx).abs() < 1e-12);
        if sigma == 0.075 {
            assert!((measured - approx).abs() < 0.005);
        } else {
            assert!(measured < 0.8);
        }
        assert_eq!(
            d.diagnostics.iter().any(|s| s == DIFFRACTION),
            measured < 0.8
        );
    }
}

fn bare_glass(n: f64) -> Coating {
    Coating {
        incident_index: 1.,
        substrate: OpticalMaterial::Custom(Complex::new(n, 0.)),
        angle_rad: 0.,
        polarization: Polarization::TE,
        layers: vec![],
    }
}

#[test]
fn ar_and_nine_pair_bragg() {
    let lambda = 550e-9;
    let mut ar = bare_glass(1.9044);
    ar.layers
        .push(Film::quarter_wave(OpticalMaterial::MgF2, lambda));
    let a = thin_film(&ar, lambda).unwrap();
    assert!(a.reflectance < 1e-10);
    assert!((a.transmittance - 1.).abs() < 1e-12);
    let mut mirror = bare_glass(1.517);
    mirror.layers = [OpticalMaterial::TiO2, OpticalMaterial::SiO2]
        .map(|m| Film::quarter_wave(m, lambda))
        .repeat(9);
    let b = thin_film(&mirror, lambda).unwrap();
    let balance = (b.reflectance + b.transmittance - 1.).abs();
    println!(
        "AR R {:e}, Bragg R {:.12} T {:.12} balance {balance:e}",
        a.reflectance, b.reflectance, b.transmittance
    );
    assert!(b.reflectance > 0.995 && balance < 1e-12);
    for pol in [Polarization::TE, Polarization::TM] {
        mirror.polarization = pol;
        mirror.angle_rad = 0.63;
        let v = thin_film(&mirror, 770e-9).unwrap();
        assert!((v.reflectance + v.transmittance - 1.).abs() < 1e-12);
    }
}

#[test]
fn brewster_total_internal_reflection_and_absorbing_metal() {
    let mut glass = bare_glass(1.5);
    glass.angle_rad = 1.5_f64.atan();
    glass.polarization = Polarization::TM;
    let r = thin_film(&glass, 550e-9).unwrap().reflectance;
    println!("Brewster TM R {r:e}");
    assert!(r < 1e-12);
    let mut tir = bare_glass(1.);
    tir.incident_index = 1.5;
    tir.angle_rad = PI / 4.;
    for pol in [Polarization::TE, Polarization::TM] {
        tir.polarization = pol;
        let s = thin_film(&tir, 550e-9).unwrap();
        assert!((s.reflectance - 1.).abs() < 1e-12 && s.transmittance == 0.);
    }
    let mut metal = bare_glass(1.5);
    metal.layers.push(Film {
        material: OpticalMaterial::Custom(Complex::new(0.3, 3.)),
        thickness_m: 1e-3,
    });
    let opaque = thin_film(&metal, 550e-9).unwrap();
    let fresnel = (0.7_f64.powi(2) + 9.) / (1.3_f64.powi(2) + 9.);
    assert!((opaque.reflectance - fresnel).abs() < 1e-12 && opaque.transmittance == 0.);
    assert!(opaque.absorptance > 0.);
}

fn znse() -> LaserSpec {
    LaserSpec {
        material: WindowMaterial::ZnSe,
        power_w: 2000.,
        absorption_per_m: 1.,
        waist_m: 0.002,
        thickness_m: 0.005,
        window_radius_m: 0.01,
    }
}

#[test]
fn gaussian_thermal_lens_and_radial_heat_balance() {
    let hot = thermal_lens(znse(), 10.6e-6, 0.15).unwrap();
    let cold = thermal_lens(
        LaserSpec {
            material: WindowMaterial::FusedSilica,
            absorption_per_m: 1e-4,
            ..znse()
        },
        1064e-9,
        0.15,
    )
    .unwrap();
    for t in [&hot, &cold] {
        let f = t.thermal_focal_length_m.unwrap();
        println!(
            "{:?} absorbed {:.10} W, rise {:.10} K, f_th {f:.10} m, shift {:.12e} m, z_R {:.12e} m, Strehl {:.10}",
            t.laser.material,
            t.absorbed_power_w,
            t.center_rise_k,
            t.focus_shift_m,
            t.rayleigh_range_m,
            t.strehl
        );
        let r = t.laser.waist_m * 1e-4;
        assert!((t.opd_m(r) / (-r * r / (2. * f)) - 1.).abs() < 1e-7);
        let r = t.laser.waist_m * 2.;
        let dr = r * 1e-5;
        let gradient = (t.temperature_rise_k(r + dr) - t.temperature_rise_k(r - dr)) / (2. * dr);
        let heat = -TAU
            * r
            * t.laser.thickness_m
            * t.laser.material.properties().conductivity_w_m_k
            * gradient;
        assert!((heat / t.absorbed_power_w - (1. - (-8_f64).exp())).abs() < 1e-8);
        assert_eq!(t.temperature_rise_k(t.laser.window_radius_m), 0.);
    }
    assert!(hot.focus_shift_m.abs() > hot.rayleigh_range_m && hot.strehl < 0.8);
    assert_eq!(hot.diagnostics, [THERMAL_LENS]);
    let long_focus = thermal_lens(znse(), 10.6e-6, 1.).unwrap();
    assert!(long_focus.focus_shift_m.abs() < long_focus.rayleigh_range_m);
    assert!(long_focus.strehl < 0.8);
    assert_eq!(long_focus.diagnostics, [THERMAL_LENS]);
    assert!(cold.focus_shift_m.abs() < cold.rayleigh_range_m && cold.strehl > 0.99);
    assert!(cold.diagnostics.is_empty());
    let off = thermal_lens(
        LaserSpec {
            power_w: 0.,
            ..znse()
        },
        10.6e-6,
        0.15,
    )
    .unwrap();
    assert_eq!(off.thermal_focal_length_m, None);
    assert_eq!(off.strehl, 1.);
}

#[test]
fn real_cad_window_clips_pupil_and_projects_both_diagnostics() {
    let doc = parse_parts("parts 1\nname = \"Window\"\nmaterial = \"PETG\"\npart optic {\n box(8 mm, 6 mm, 5 mm)\n}\n",None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let spec = WaveOpticsSpec {
        pupil: PupilSpec {
            wavelength_m: 10.6e-6,
            focal_length_m: 0.15,
            pupil_samples: 160,
            grid_size: 512,
            ..Default::default()
        },
        laser: Some(znse()),
        coating: Some(bare_glass(2.403)),
        ..Default::default()
    };
    let report = analyze_wave_optics(&mesh, &spec);
    let risk = &report.vertex_risk_01;
    println!(
        "CAD {} vertices, {:.6} mm², hot Strehl {:.10}, {:?}",
        risk.len(),
        report.sampled_clear_area_mm2,
        report.diffraction.as_ref().unwrap().focal_plane.strehl,
        report.diagnostics
    );
    assert!((report.sampled_clear_area_mm2 - 48.).abs() < 1e-9);
    assert_eq!(risk.len(), mesh.vertices.len());
    assert!(
        risk.iter()
            .all(|v| v.is_finite() && (0.0..=1.0).contains(v))
    );
    assert!(risk.iter().any(|v| *v > 0.));
    assert!(report.coating.unwrap().transmittance > 0.);
    for code in [THERMAL_LENS, DIFFRACTION] {
        assert!(report.diagnostics.iter().any(|s| s == code));
    }
    let missing = analyze_wave_optics(
        &mesh,
        &WaveOpticsSpec {
            part_id: Some(u32::MAX),
            ..spec
        },
    );
    assert!(missing.diffraction.is_none() && !missing.diagnostics.is_empty());
}
