//! Independent frequency-domain, time-domain, radiation and scene checks.
#![forbid(unsafe_code)]
use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::vibro::*;
use std::f64::consts::{PI, TAU};

fn mode(hz: f64, q: f64, gain: f64) -> VibroMode {
    VibroMode {
        frequency_hz: hz,
        q,
        participation: 1.,
        stress_mpa_per_g: gain,
    }
}

#[test]
fn qualification_profiles_and_inverse_frequency_segment() {
    for (profile, expected) in [
        (PsdProfile::NasaGevs, 14.1),
        (PsdProfile::Falcon9Payload, 6.8),
        (PsdProfile::Falcon9Mpe, 5.13),
        (PsdProfile::MilStd810HTruck, 2.24),
    ] {
        let rms = profile.rms_g().unwrap();
        println!("{profile:?} = {rms:.10} g RMS");
        assert!((rms - expected).abs() < 0.05);
    }
    let inverse = PsdProfile::Custom(vec![(10., 2.), (100., 0.2)]);
    assert!((inverse.rms_g().unwrap().powi(2) - 20. * 10_f64.ln()).abs() < 1e-12);
}

#[test]
fn miles_and_coherent_modal_cross_terms() {
    let white = PsdProfile::Custom(vec![(1., 0.02), (2000., 0.02)]);
    let m = mode(200., 50., 0.5);
    let single = solve_psd(&white, &[m], Default::default()).unwrap();
    let miles = (PI / 2. * 200. * 50. * 0.02).sqrt();
    println!("white response={} Miles={miles}", single.response_rms_g);
    assert!((single.miles_rms_g[0] - miles).abs() < 1e-12);
    assert!((single.response_rms_g / miles - 1.).abs() < 0.005);
    let double = solve_psd(&white, &[m, m], Default::default()).unwrap();
    assert!((double.acceleration.m4 / single.acceleration.m4 - 4.).abs() < 1e-10);
    let cancelled = solve_psd(&white, &[m, mode(200., 50., -0.5)], Default::default()).unwrap();
    assert_eq!(cancelled.stress.m0, 0.);
    assert_eq!(cancelled.fatigue.dirlik_damage, 0.);
}

#[test]
fn rayleigh_limit_and_bimodal_pdf_integral() {
    let sn = FatigueSpec {
        exponent: 4.,
        ..Default::default()
    };
    let narrow = solve_psd(
        &PsdProfile::Custom(vec![(95., 0.01), (105., 0.01)]),
        &[mode(100., 1000., 0.2)],
        sn,
    )
    .unwrap();
    let s = narrow.stress;
    let rayleigh = sn.duration_s * (s.m2 / s.m0).sqrt() * 8. * s.m0.powi(2) / sn.c;
    println!(
        "gamma={} Dirlik={} Rayleigh={rayleigh}",
        s.gamma(),
        narrow.fatigue.dirlik_damage
    );
    assert!(s.gamma() > 0.999);
    assert!((narrow.fatigue.dirlik_damage / rayleigh - 1.).abs() < 0.001);

    let wide = solve_psd(
        &PsdProfile::NasaGevs,
        &[mode(75., 20., 1.), mode(780., 30., 0.25)],
        sn,
    )
    .unwrap();
    let s = wide.stress;
    assert!(s.gamma() < 0.85);
    let pdf = wide.fatigue.dirlik.unwrap();
    let dx = s.m0.sqrt() / 10000.;
    let (mut prob, mut fourth) = (0., 0.);
    for i in 0..200000 {
        let a = (f64::from(i) + 0.5) * dx;
        let p = pdf.amplitude_pdf(a) * dx;
        prob += p;
        fourth += p * a.powi(4);
    }
    let damage = sn.duration_s * (s.m4 / s.m2).sqrt() * fourth / sn.c;
    println!(
        "two modes gamma={} PDF area={prob} damage={damage} analytical={}",
        s.gamma(),
        wide.fatigue.dirlik_damage
    );
    assert!((prob - 1.).abs() < 1e-7);
    assert!((wide.fatigue.dirlik_damage / damage - 1.).abs() < 1e-7);
}

#[test]
fn bracket_miner_and_yield_thresholds() {
    let sn = FatigueSpec {
        duration_s: 48. * 3600.,
        exponent: 5.,
        c: 1e16,
        allowable_mpa: 500.,
    };
    for (m, fail) in [(mode(180., 20., 1.), true), (mode(1200., 10., 0.05), false)] {
        let r = solve_psd(&PsdProfile::NasaGevs, &[m], sn).unwrap();
        println!(
            "{} Hz bracket 3sigma={} MPa fatigue={:?}",
            m.frequency_hz, r.peak_von_mises_mpa, r.fatigue
        );
        assert!(r.peak_von_mises_mpa < sn.allowable_mpa);
        assert_eq!(r.fatigue.dirlik_damage > 1., fail);
        let short = solve_psd(
            &PsdProfile::NasaGevs,
            &[m],
            FatigueSpec {
                duration_s: 10. * 3600.,
                ..sn
            },
        )
        .unwrap();
        assert!(short.diagnostics.is_empty());
        assert!((r.fatigue.dirlik_damage / short.fatigue.dirlik_damage - 4.8).abs() < 1e-12);
        assert_eq!(r.diagnostics.contains(&VIBE_PSD.to_string()), fail);
        assert!(
            (r.fatigue.dirlik_life_s.unwrap() * r.fatigue.dirlik_damage - sn.duration_s).abs()
                < 1e-8
        );
        let yield_only = solve_psd(
            &PsdProfile::NasaGevs,
            &[m],
            FatigueSpec {
                allowable_mpa: 1.,
                duration_s: 0.01,
                ..sn
            },
        )
        .unwrap();
        assert_eq!(yield_only.diagnostics, [VIBE_PSD]);
    }
}

#[test]
fn steinberg_three_amplitude_bands() {
    let sn = FatigueSpec {
        exponent: 5.,
        duration_s: 600.,
        c: 1e12,
        ..Default::default()
    };
    let exact =
        600. * 120. * (0.6831 * 10_f64.powi(5) + 0.271 * 20_f64.powi(5) + 0.0433 * 30_f64.powi(5))
            / 1e12;
    let actual = steinberg_damage(10., 120., sn);
    println!("Steinberg={actual:.12} expected={exact:.12}");
    assert!((actual - exact).abs() < 1e-12);
}

// Exact steady sinusoid plus a homogeneous transient chosen for zero initial
// output and derivative. Evaluated during the positive half-cycle only.
fn forced_peak(f: f64, tau: f64, q: f64) -> f64 {
    let w = TAU * f;
    let a = w / (2. * q);
    let b = (w * w - a * a).sqrt();
    let p = PI / tau;
    let d = (w * w - p * p).powi(2) + (2. * a * p).powi(2);
    let re = (w * w * (w * w - p * p) + (2. * a * p).powi(2)) / d;
    let im = -2. * a * p.powi(3) / d;
    (0..=10000)
        .map(|i| {
            let t = tau * f64::from(i) / 10000.;
            re * (p * t).sin() + im * (p * t).cos()
                - (-a * t).exp() * (im * (b * t).cos() + (p * re + a * im) / b * (b * t).sin())
        })
        .fold(0., f64::max)
}

#[test]
fn half_sine_smallwood_matches_continuous_oscillator() {
    let tau = 0.011;
    let pulse = ShockPulse::HalfSine {
        peak_g: 100.,
        duration_s: tau,
    }
    .sample(100000.)
    .unwrap();
    let spec = SrsSpec {
        sample_rate_hz: 100000.,
        min_hz: 0.5,
        max_hz: 5000.,
        bins_per_octave: 24,
        ..Default::default()
    };
    let r = smallwood_srs(&pulse, &spec).unwrap();
    let peak = r
        .bins
        .iter()
        .max_by(|a, b| a.max_abs_g.total_cmp(&b.max_abs_g))
        .unwrap();
    let high = r.bins.last().unwrap().max_abs_g;
    let ratio = r.bins[24].max_abs_g / r.bins[0].max_abs_g;
    let exact = forced_peak(peak.frequency_hz, tau, 10.) * 100.;
    println!("SRS peak={peak:?} analytical={exact} high={high} low octave ratio={ratio}");
    assert!((high - 100.).abs() < 1.);
    assert!((ratio - 2.).abs() < 0.005);
    assert!((peak.frequency_hz * tau - 0.8).abs() < 0.06);
    assert!((peak.max_abs_g - exact).abs() < 0.005);
    assert!((1.62..1.68).contains(&(peak.max_abs_g / 100.)));
    let near_free = smallwood_srs(&pulse, &SrsSpec { q: 1e6, ..spec }).unwrap();
    let amplification = near_free
        .bins
        .iter()
        .map(|b| b.max_abs_g)
        .fold(0., f64::max)
        / 100.;
    println!("undamped amplification={amplification}");
    assert!((1.7..1.8).contains(&amplification));
}

#[test]
fn pyroshock_limit_and_haversine() {
    let spec = SrsSpec {
        sample_rate_hz: 50000.,
        min_hz: 100.,
        max_hz: 4000.,
        limit_g: vec![(100., 100.), (4000., 1000.)],
        ..Default::default()
    };
    let pulse = ShockPulse::DampedSine {
        amplitude_g: 500.,
        frequency_hz: 1000.,
        decay_per_s: 500.,
        duration_s: 0.02,
    };
    let r = smallwood_srs(&pulse.sample(spec.sample_rate_hz).unwrap(), &spec).unwrap();
    println!("pyroshock worst ratio={:?}", r.max_limit_ratio);
    assert_eq!(r.diagnostics, [SRS_EXCEED]);
    let small = ShockPulse::Haversine {
        peak_g: 1.,
        duration_s: 0.005,
    };
    assert!(
        smallwood_srs(&small.sample(spec.sample_rate_hz).unwrap(), &spec)
            .unwrap()
            .diagnostics
            .is_empty()
    );
}

#[test]
fn finite_panel_coincidence_and_compact_limit() {
    let panel = RadiatingPanel {
        length_m: 0.8,
        width_m: 0.4,
        ..Default::default()
    };
    let fc = panel.coincidence_hz();
    let below = panel.radiation_efficiency(0.8 * fc).unwrap();
    let above = panel.radiation_efficiency(1.2 * fc).unwrap();
    let r = radiated_sound(&panel, &[(fc * 1.2, 0.001)]).unwrap();
    println!("fc={fc} sigma below={below} above={above} acoustic={r:?}");
    assert!(above > 5. * below);
    assert!(r.lw_db.is_finite() && r.lw_db > 0.);
    assert!(
        (r.power_w / (panel.air_density_kg_m3 * panel.sound_speed_m_s * 0.32 * 1e-6 * above) - 1.)
            .abs()
            < 1e-10
    );
    let tiny = RadiatingPanel {
        length_m: 0.001,
        width_m: 0.001,
        ..panel
    };
    let compact = (TAU * 100. / panel.sound_speed_m_s).powi(2) * 1e-6 / TAU;
    assert!((tiny.radiation_efficiency(100.).unwrap() / compact - 1.).abs() < 0.001);
    let one_k = radiated_sound(&panel, &[(1000., 0.001)]).unwrap();
    assert!((one_k.lwa_db - one_k.lw_db).abs() < 0.01);
}

#[test]
fn cubesat_qualification_and_invalid_inputs() {
    let doc = parse_parts(
        include_str!("../../../samples/frontiers/cubesat-3u.parts"),
        None,
    )
    .unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let mut spec = VibroSpec::default();
    let r = analyze_vibro_qualification(&mesh, &spec);
    println!(
        "{} mass={} kg vertices={} diagnostics={:?}",
        r.summary,
        r.mass_kg,
        mesh.vertices.len(),
        r.diagnostics
    );
    assert!(r.psd.is_some() && r.srs.is_some() && r.sound.is_some());
    assert!(r.passed);
    println!(
        "CubeSat f1={} Hz, RMS={} g, peak={} MPa, LWA={} dB",
        r.modes[0].frequency_hz,
        r.psd.as_ref().unwrap().response_rms_g,
        r.psd.as_ref().unwrap().peak_von_mises_mpa,
        r.sound.unwrap().lwa_db
    );
    assert_eq!(r.modes.len(), 10);
    assert_eq!(r.mass_kg, f64::from(mesh.total_mass_g) * 0.001);
    assert!(!mesh.vertices.is_empty());
    assert_eq!(r.vertex_risk_01.len(), mesh.vertices.len());
    assert!(r.vertex_risk_01.iter().all(|v| (0.0..=1.0).contains(v)));
    assert!(r.vertex_risk_01.iter().any(|&v| v > 0.));
    spec.modes = vec![mode(180., 20., 1.)];
    spec.srs.limit_g = vec![(1., 1.), (100000., 1.)];
    spec.fatigue.allowable_mpa = 1.;
    let failed = analyze_vibro_qualification(&mesh, &spec);
    assert!(!failed.passed);
    assert_eq!(failed.diagnostics, [VIBE_PSD, SRS_EXCEED]);
    spec.profile = PsdProfile::Custom(vec![(10., 1.), (10., 2.)]);
    let invalid = analyze_vibro_qualification(&mesh, &spec);
    assert!(!invalid.passed);
    assert_eq!(invalid.diagnostics, [SRS_EXCEED, "#UNIT!"]);
    assert!(!analyze_vibro_qualification(&Default::default(), &Default::default()).passed);
    assert!(smallwood_srs(&[0., f64::NAN], &Default::default()).is_err());
}

#[test]
fn exact_spectral_line_and_invalid_curves() {
    // At a single spectral line the Dirlik fit is 0/0. Its limiting PDF
    // has E[A³] = 3 sqrt(pi/2) sigma³, and the two cycle rates coincide.
    let s = SpectralMoments {
        m0: 4.,
        m1: 40.,
        m2: 400.,
        m4: 40000.,
    };
    let sn = FatigueSpec {
        exponent: 3.,
        c: 1e6,
        duration_s: 60.,
        ..Default::default()
    };
    let r = spectral_fatigue(s, sn).unwrap();
    let exact = 600. * 3. * (PI / 2.).sqrt() * 8. / sn.c;
    assert!((r.dirlik_damage / exact - 1.).abs() < 1e-12);
    assert_eq!(r.upcrossings_hz, r.peaks_hz);
    assert_eq!(r.dirlik.unwrap().amplitude_pdf(-1.), 0.);
    assert!(
        PsdProfile::Custom(vec![(1., 0.), (2., 1.)])
            .rms_g()
            .is_err()
    );
    let invalid = SrsSpec {
        limit_g: vec![(20., 100.), (10000., 500.)],
        ..Default::default()
    };
    assert!(smallwood_srs(&[0., 1., 0.], &invalid).is_err());
    assert!(smallwood_coefficients(500., 1000., 10.).is_err());
    assert!(radiated_sound(&RadiatingPanel::default(), &[(100., 0.)]).is_err());
}
