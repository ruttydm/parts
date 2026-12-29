#![forbid(unsafe_code)]
use parts_lang::{PartDoc, build_scene_for_doc, parse_parts, sample_bearing_block_source};
use parts_sim::surrogate::{
    Fno, SURROGATE_OOD, SurrogateTrainSpec, TrainedSurrogate, distill_surrogate_for_doc,
    tensor::SplitMix64,
};
use parts_sim::{SimInputs, simulate};
use std::{f32::consts::TAU, hint::black_box, sync::OnceLock, time::Instant};

fn poisson(alpha: f32) -> (Vec<f32>, Vec<f32>) {
    // Zero-mean periodic solution of -u''=f on the unit interval.
    (0..32)
        .map(|i| {
            let x = TAU * i as f32 / 32.0;
            let a = (x + alpha).sin();
            let b = (2.0 * x - 1.7 * alpha).cos() * alpha;
            let c = (3.0 * x + alpha).sin() * (1.0 - alpha);
            (a + b + c, (a + b / 4.0 + c / 9.0) / (TAU * TAU))
        })
        .unzip()
}

#[test]
fn periodic_poisson_operator() {
    let mut model = Fno::new(32, 1, 4, 42).unwrap();
    let train: Vec<_> = (0..9).map(|i| poisson(i as f32 / 4.0 - 1.0)).collect();
    model.fit(&train, 900, 0.025).unwrap();
    let mut err = 0.0;
    let mut denom = 0.0;
    for i in 0..8 {
        let (x, y) = poisson((i as f32 + 0.5) / 4.0 - 1.0);
        for (u, v) in model.predict(&x).unwrap().iter().zip(y) {
            err += (u - v).powi(2);
            denom += v * v;
        }
    }
    let rel = (err / denom).sqrt();
    eprintln!("Poisson relative L2 {rel:.6}");
    assert!(rel < 0.05);
}

fn bearing() -> &'static (PartDoc, TrainedSurrogate) {
    static DATA: OnceLock<(PartDoc, TrainedSurrogate)> = OnceLock::new();
    DATA.get_or_init(|| {
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let m = distill_surrogate_for_doc(&doc, &SurrogateTrainSpec::default()).unwrap();
        (doc, m)
    })
}

fn vertices(doc: &PartDoc) -> Vec<[f32; 3]> {
    let mesh = build_scene_for_doc(doc, &doc.current_params(), 0.0).unwrap();
    let lo = mesh.bounds.min.to_array();
    let size = mesh.bounds.size().to_array();
    (0..256)
        .map(|k| {
            let p = mesh.vertices[k * mesh.vertices.len() / 256].pos;
            std::array::from_fn(|i| 2.0 * ((p[i] - lo[i]) / size[i]) - 1.0)
        })
        .collect()
}

#[test]
fn bearing_accuracy_and_latency() {
    let (doc, m) = bearing();
    eprintln!("train {:?}, validation {:?}", m.train, m.validation);
    eprintln!("all validation coverage {:?}", m.validation_coverage_90);
    assert!(
        m.validation_coverage_90
            .as_array()
            .iter()
            .all(|&v| v >= 0.8)
    );
    let rel = m.validation.globals;
    assert!(rel.safety_factor_xy < 0.05 && rel.safety_factor_z < 0.05 && rel.mass_g < 0.05);
    assert_eq!(m.validation.designs, 32);
    let p = doc.current_params();
    let xyz = vertices(doc);
    let warmup = m.predict_fast(&p, &xyz);
    assert!(!warmup.ood_triggered);
    assert_eq!(warmup.field.len(), 256);
    assert!(warmup.field.iter().all(|v| (0.0..=1.0).contains(v)));
    assert_eq!(warmup.field_bands_90.len(), 256);
    for (&v, &[lo, hi]) in warmup.field.iter().zip(&warmup.field_bands_90) {
        assert!((lo..=hi).contains(&v));
    }
    assert!(warmup.field.windows(2).any(|w| (w[0] - w[1]).abs() > 0.01));
    // Wall-clock median, excluding the warm-up, input generation and checks.
    let mut times = [0u128; 51];
    for dt in &mut times {
        let start = Instant::now();
        let result = black_box(m.predict_fast(black_box(&p), black_box(&xyz)));
        *dt = start.elapsed().as_nanos();
        assert!(!result.ood_triggered);
        assert_eq!(result.field.len(), 256);
    }
    times.sort_unstable();
    eprintln!("256 vertices median {} ns", times[25]);
    assert!(times[25] < 1_000_000);
}

#[test]
fn conformal_coverage_and_abstention() {
    let (doc, m) = bearing();
    let mut rng = SplitMix64(0x5ca1e);
    let mut covered = [0usize; 5];
    let mut accepted = 0;
    for _ in 0..128 {
        let p = doc
            .params
            .iter()
            .map(|d| (d.name.clone(), d.min + rng.uniform() * (d.max - d.min)))
            .collect();
        let pred = m.predict_fast(&p, &[]);
        if pred.ood_triggered {
            assert!(pred.requires_exact_verify && pred.globals.is_none());
            continue;
        }
        let mesh = build_scene_for_doc(doc, &p, 0.0).unwrap();
        let truth = simulate(doc, &mesh, &p, &SimInputs::default());
        let y = [
            truth.safety_factor_xy,
            truth.safety_factor_z,
            truth.deflection_mm,
            mesh.total_mass_g,
            25.0,
        ];
        let [lo, hi] = pred.bands_90.unwrap().map(|v| v.as_array());
        for i in 0..5 {
            covered[i] += usize::from((lo[i]..=hi[i]).contains(&y[i]));
        }
        accepted += 1;
    }
    eprintln!("coverage {covered:?} of {accepted} accepted out of 128");
    assert!((80..128).contains(&accepted));
    assert!(covered.iter().all(|&n| n * 5 >= accepted * 4));
    let mut p = doc.current_params();
    assert!(!m.predict_fast(&p, &[]).ood_triggered);
    for v in [25.0, 9.0001, 1.3999, f32::NAN, f32::INFINITY] {
        p.insert("wall".into(), v);
        let pred = m.predict_with_fallback(&p, &[]);
        assert!(pred.ood_triggered && pred.ood && pred.requires_exact_verify);
        assert_eq!(pred.diagnostic, Some(SURROGATE_OOD));
        assert_eq!(SURROGATE_OOD, "#SURROGATE_OOD!");
        assert!(pred.globals.is_none() && pred.bands_90.is_none());
    }
    p.remove("wall");
    assert!(m.predict_fast(&p, &[]).ood);
    assert!(m.predict_fast(&doc.current_params(), &[[f32::NAN; 3]]).ood);
}

#[test]
fn cache_is_exact_and_checked() {
    let (doc, m) = bearing();
    let mut bytes = m.to_bytes();
    assert!(bytes.starts_with(b"PSRG\x01"));
    let loaded = TrainedSurrogate::from_bytes(&bytes).unwrap();
    assert_eq!(loaded.to_bytes(), bytes);
    assert_eq!(loaded.train, m.train);
    assert_eq!(loaded.validation, m.validation);
    assert_eq!(loaded.validation_coverage_90, m.validation_coverage_90);
    eprintln!("sidecar {} bytes", bytes.len());
    let p = doc.current_params();
    let xyz = vertices(doc);
    let a = m.predict_fast(&p, &xyz);
    let b = loaded.predict_fast(&p, &xyz);
    assert!(!a.ood && !b.ood);
    assert_eq!(
        a.globals.unwrap().as_array().map(f32::to_bits),
        b.globals.unwrap().as_array().map(f32::to_bits)
    );
    assert!(
        a.field
            .iter()
            .zip(&b.field)
            .all(|(x, y)| x.to_bits() == y.to_bits())
    );
    assert_eq!(a.bands_90, b.bands_90);
    assert_eq!(a.field_bands_90, b.field_bands_90);
    for n in [0, 1, 4, 8, bytes.len() - 1] {
        assert!(TrainedSurrogate::from_bytes(&bytes[..n]).is_err());
    }
    let i = bytes.len() / 2;
    bytes[i] ^= 1;
    assert!(
        TrainedSurrogate::from_bytes(&bytes)
            .unwrap_err()
            .contains("checksum")
    );
}

#[test]
fn mixed_sign_2d_modes() {
    // Translation forces an imaginary multiplier on (-1, 1). The other
    // diagonal sees a different gain so a pointwise map cannot fit both.
    let pair = |phase: f32| -> (Vec<f32>, Vec<f32>) {
        (0..64)
            .map(|i| {
                let x = (i % 8) as f32 * TAU / 8.0;
                let y = (i / 8) as f32 * TAU / 8.0;
                let a = y - x + phase;
                let b = (y + x - phase * 0.4).sin();
                (a.sin() + b, a.cos() + 0.2 * b)
            })
            .unzip()
    };
    let mut model = Fno::new(8, 8, 1, 21).unwrap();
    let train: Vec<_> = (0..4).map(|i| pair(i as f32)).collect();
    model.fit(&train, 600, 0.03).unwrap();
    let (x, y) = pair(1.45);
    let err = model
        .predict(&x)
        .unwrap()
        .iter()
        .zip(y)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f32>();
    let rms = (err / 64.0).sqrt();
    eprintln!("2D mixed-mode RMS {rms}");
    assert!(rms < 0.05);
}

#[test]
fn rejects_invalid_training_inputs() {
    assert!(Fno::new(8, 8, 4, 0).is_err());
    let mut f = Fno::new(8, 1, 2, 0).unwrap();
    assert!(f.predict(&[0.0; 7]).is_err());
    assert!(
        f.fit(&[(vec![0.0; 8], vec![f32::NAN; 8])], 1, 0.01)
            .is_err()
    );
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let spec = SurrogateTrainSpec {
        calibration_samples: 8,
        ..Default::default()
    };
    assert!(distill_surrogate_for_doc(&doc, &spec).is_err());
}
