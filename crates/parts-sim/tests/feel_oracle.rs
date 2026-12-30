//! Analytical switch, independent PCM spectrum and mesh coupling oracles.
#![forbid(unsafe_code)]

use parts_lang::{
    build_scene_for_doc, parse_parts, sample_cable_clip_source, sample_geared_latch_source,
};
use parts_sim::feel::*;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

#[test]
fn snap_dome_stationary_points_and_targets() {
    let mut spec = FeelSpec {
        target: Some(FeelClass::CrispClick),
        ..Default::default()
    };
    let s = spec.snap_dome;
    let (curve, m) = compile_force_travel(&spec).unwrap();
    // h/t=2 and C1=C2=1 give 1.5u² - 6u + 5 = 0. Evaluating the
    // dimensionless force at both roots gives 2 ± (2/3)^(3/2).
    assert_eq!(s.height_mm / s.thickness_mm, 2.);
    let scale = s.e_mpa * s.thickness_mm.powi(3) / (s.radius_mm.powi(2) * (1. - s.poisson.powi(2)));
    let offset = (2_f64 / 3.).powf(1.5);
    let exact = scale * (2. + offset);
    assert!((m.peak_force_n / exact - 1.).abs() < 0.01);
    assert!((m.valley_force_n - scale * (2. - offset)).abs() < 1e-12);
    assert!((m.pre_travel_mm - s.thickness_mm * (2. - (2_f64 / 3.).sqrt())).abs() < 1e-12);
    assert!(m.snap_ratio > 0.35);
    assert!(m.check_targets(&spec).is_empty());
    assert!(curve.windows(2).any(|p| p[1].force_n < p[0].force_n));
    assert!(curve.last().unwrap().force_n > m.peak_force_n);
    assert!(m.click_sharpness_n_per_mm2 > 0.);
    println!("dome exact={exact:.12} N, metrics={m:?}");

    spec.snap_dome.height_mm = 0.5 * s.thickness_mm;
    let (curve, low) = compile_force_travel(&spec).unwrap();
    assert!(curve.windows(2).all(|p| p[1].force_n > p[0].force_n));
    assert_eq!(low.snap_ratio, 0.);
    assert_eq!(low.classification, FeelClass::LinearSmooth);
    let diagnostics = low.check_targets(&spec);
    assert_eq!(diagnostics.len(), 1);
    assert_eq!(diagnostics[0].code, "#FEEL!");
    println!("shallow dome metrics={low:?}");
    spec.peak_range_n = Some([2., 4.]);
    spec.min_snap_ratio = Some(0.35);
    spec.max_travel_mm = Some(0.01);
    assert_eq!(low.check_targets(&spec).len(), 4);
}

#[test]
fn ball_detent_preload_symmetry_and_friction() {
    let mut spec = FeelSpec {
        kind: MechanismFeelKind::BallDetent,
        ..Default::default()
    };
    let s = spec.ball_detent;
    let (curve, m) = compile_force_travel(&spec).unwrap();
    let tan = s.ramp_angle_deg.to_radians().tan();
    let expected = |mu: f64| s.preload_n * (tan + mu) / (1. - mu * tan);
    let peak = curve[curve.len() / 2];
    assert!((m.peak_force_n - expected(s.friction_mu)).abs() < 1e-6);
    assert!((peak.return_force_n - expected(-s.friction_mu)).abs() < 1e-6);
    assert!(curve.iter().all(|p| p.return_force_n < p.force_n));
    assert!(
        curve
            .iter()
            .zip(curve.iter().rev())
            .all(|(a, b)| (a.force_n - b.force_n).abs() < 1e-12)
    );
    assert!(m.hysteresis_energy_mj > 0.);
    spec.ball_detent.preload_n *= 2.;
    let (_, twice) = compile_force_travel(&spec).unwrap();
    assert!((twice.peak_force_n - 2. * m.peak_force_n).abs() < 1e-12);
    println!(
        "detent peak={peak:?}, doubled={} N, work={} mJ",
        twice.peak_force_n, m.hysteresis_energy_mj
    );
    spec.ball_detent.friction_mu = 0.;
    let (_, frictionless) = compile_force_travel(&spec).unwrap();
    assert_eq!(frictionless.hysteresis_energy_mj, 0.);
    spec.ball_detent.friction_mu = 2.;
    assert!(compile_force_travel(&spec).is_err());
}

#[test]
fn cantilever_tip_stiffness_and_loop_area() {
    let spec = FeelSpec {
        kind: MechanismFeelKind::CantileverButton,
        ..Default::default()
    };
    let s = spec.cantilever;
    let (curve, m) = compile_force_travel(&spec).unwrap();
    let inertia = s.width_mm * s.thickness_mm.powi(3) / 12.;
    let k = 3. * s.e_mpa * inertia / s.length_mm.powi(3);
    assert!((m.peak_force_n - k * s.travel_mm * (1. + s.friction_mu)).abs() < 1e-12);
    assert!(curve.iter().skip(1).all(|p| p.force_n > p.return_force_n));
    assert!((m.hysteresis_energy_mj - k * s.travel_mm.powi(2) * s.friction_mu).abs() < 1e-12);
    println!("cantilever metrics={m:?}");
}

fn pcm(bytes: &[u8]) -> Vec<i16> {
    bytes[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .copied()
        .map(i16::from_le_bytes)
        .collect()
}

// Goertzel's recurrence evaluates each positive-frequency DFT bin directly.
// Pick local maxima over the entire band without seeding expected frequencies.
fn top_three(data: &[i16]) -> Vec<f64> {
    let n = data.len();
    let mut powers = Vec::new();
    for bin in 0..=n / 2 {
        let c = 2. * (TAU * bin as f64 / n as f64).cos();
        let (mut prev, mut older) = (0., 0.);
        for &v in data {
            (prev, older) = (f64::from(v) + c * prev - older, prev);
        }
        powers.push(prev * prev + older * older - c * prev * older);
    }
    let mut peaks: Vec<_> = powers
        .windows(3)
        .enumerate()
        .filter(|(_, p)| p[1] > p[0] && p[1] > p[2])
        .map(|(i, p)| (p[1], (i + 1) as f64 * 44100. / n as f64))
        .collect();
    peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut result: Vec<_> = peaks.iter().take(3).map(|p| p.1).collect();
    result.sort_by(f64::total_cmp);
    result
}

#[test]
fn rendered_pcm_spectral_parity_and_material_loss() {
    let modes = [440., 1200., 2800.];
    let al = synthesize_modal_impulse(&modes, SoundMaterial::Aluminum6061, 0.25).unwrap();
    let tpu = synthesize_modal_impulse(&modes, SoundMaterial::Tpu, 0.25).unwrap();
    let bytes = encode_wav_pcm16(&al.samples, SAMPLE_RATE_HZ);
    let peaks = top_three(&pcm(&bytes));
    println!(
        "DFT={peaks:?}, aluminum={:?}, TPU={:?}",
        al.sound, tpu.sound
    );
    assert_eq!(peaks.len(), 3);
    for (f, expected) in peaks.into_iter().zip(modes) {
        assert!((f / expected - 1.).abs() < 0.015);
    }
    assert!(al.sound.t60_ms > tpu.sound.t60_ms);
    assert!(al.sound.spectral_centroid_hz > tpu.sound.spectral_centroid_hz);
    assert!(al.sound.sharpness_acum > tpu.sound.sharpness_acum);
    assert_eq!(al.sound.character, SoundCharacter::MetallicRing);
    assert_eq!(tpu.sound.character, SoundCharacter::DampedThud);
    assert!((al.sound.dominant_ring_hz / modes[0] - 1.).abs() < 0.015);
}

#[test]
fn riff_pcm_binary_layout_and_headroom() {
    let render = synthesize_modal_impulse(&[440., 1200., 2800.], SoundMaterial::Abs, 0.25).unwrap();
    assert_eq!(render.samples.len(), 11025);
    assert!(
        render
            .samples
            .iter()
            .all(|x| x.is_finite() && x.abs() <= 1.)
    );
    let bytes = encode_wav_pcm16(&render.samples, SAMPLE_RATE_HZ);
    let u32_at = |i| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
    let u16_at = |i| u16::from_le_bytes(bytes[i..i + 2].try_into().unwrap());
    assert_eq!(&bytes[..4], b"RIFF");
    assert_eq!(bytes.len(), 22094);
    assert_eq!(u32_at(4), 22086);
    assert_eq!(&bytes[8..16], b"WAVEfmt ");
    assert_eq!(u32_at(16), 16);
    assert_eq!(u16_at(20), 1);
    assert_eq!(u16_at(22), 1);
    assert_eq!(u32_at(24), 44100);
    assert_eq!(u32_at(28), 88200);
    assert_eq!(u16_at(32), 2);
    assert_eq!(u16_at(34), 16);
    assert_eq!(&bytes[36..40], b"data");
    assert_eq!(u32_at(40), 22050);
    assert_eq!(
        pcm(&bytes).iter().map(|x| x.unsigned_abs()).max(),
        Some(32766)
    );
    assert_eq!(
        pcm(&encode_wav_pcm16(
            &[f32::NAN, f32::INFINITY, 0., 0.1, -0.1],
            44100
        )),
        [0, 0, 0, 32766, -32766]
    );
    assert_eq!(pcm(&encode_wav_pcm16(&[0.; 3], 44100)), [0; 3]);
    assert!(encode_wav_pcm16(&[], 0).is_empty());
}

#[test]
fn sample_meshes_and_unknown_inputs() {
    for source in [sample_cable_clip_source(), sample_geared_latch_source()] {
        let mut doc = parse_parts(source, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
        let mut spec = FeelSpec::default();
        let report = analyze_tactile_and_sound(&doc, &mesh, &spec);
        assert!(report.passed, "{:?}", report.diagnostics);
        assert!(!report.curve.is_empty());
        assert!(report.curve.iter().all(|p| p.travel_mm.is_finite()
            && p.force_n.is_finite()
            && p.return_force_n.is_finite()));
        assert_eq!(report.wav_bytes.len(), 22094);
        assert!(pcm(&report.wav_bytes).iter().any(|&v| v != 0));
        assert_eq!(report.vertex_field_01.len(), mesh.vertices.len());
        assert!(
            report
                .vertex_field_01
                .iter()
                .all(|x| (0.0..=1.0).contains(x))
        );
        assert!(report.vertex_field_01.iter().any(|&x| x > 0.99));
        let sound = report.sound.unwrap();
        assert_eq!(sound.frequencies_hz.len(), 12);
        assert!(sound.frequencies_hz.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(sound.material, SoundMaterial::Petg);
        println!(
            "vertices={}, WAV={}, sound={sound:?}",
            mesh.vertices.len(),
            report.wav_bytes.len()
        );
        doc.material = "unknown".into();
        spec.snap_dome.thickness_mm = f64::NAN;
        let invalid = analyze_tactile_and_sound(&doc, &mesh, &spec);
        assert!(!invalid.passed);
        assert!(invalid.tactile.is_none() && invalid.sound.is_none());
        assert_eq!(invalid.diagnostics.len(), 2);
        assert!(invalid.diagnostics.iter().all(|d| d.code == "#FEEL!"));
    }
}

#[test]
fn material_presets_and_nyquist_rejection() {
    use SoundCharacter::*;
    use SoundMaterial::*;
    for (name, material, loss, character) in [
        ("6061-T6 Aluminum", Aluminum6061, 0.0025, MetallicRing),
        ("Steel", Steel, 0.0018, MetallicRing),
        ("ABS", Abs, 0.022, CrispClack),
        ("PETG", Petg, 0.036, WarmThock),
        ("PA12-CF", Pa12Cf, 0.018, CrispClack),
        ("TPU 95A", Tpu, 0.14, DampedThud),
    ] {
        assert_eq!(SoundMaterial::from_name(name), Some(material));
        assert_eq!(material.damping_ratio(), loss);
        let ring = synthesize_modal_impulse(&[1000.], material, 0.02).unwrap();
        assert_eq!(ring.sound.character, character);
        let envelope = (-TAU * loss * ring.sound.t60_ms).exp();
        assert!((envelope - 0.001).abs() < 1e-12);
        let wide = synthesize_modal_impulse(&[1000., 22050., 43000.], material, 0.02).unwrap();
        assert_eq!(wide.samples, ring.samples);
    }
    assert!(synthesize_modal_impulse(&[22050.], Abs, 0.25).is_err());
    assert!(synthesize_modal_impulse(&[f64::NAN], Abs, 0.25).is_err());
    assert!(synthesize_modal_impulse(&[440.], Abs, f64::INFINITY).is_err());
}
