#![forbid(unsafe_code)]
use parts_lang::{build_scene_for_doc, parse_parts, sample_bearing_block_source};
use parts_sim::durability::*;
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn relative(actual: f64, expected: f64, tol: f64) {
    assert!(
        (actual - expected).abs() <= tol * expected.abs(),
        "{actual} vs {expected} at tolerance {tol}"
    );
}

#[test]
fn paris_integral_and_fdm_seam_orientation() {
    let y = 1.12;
    let s = ParisSpec {
        geometry: CrackGeometry::Constant(y),
        stress_ratio: 0.,
        m: 3.2,
        ..Default::default()
    };
    let ac = (s.toughness_mpa_sqrt_m / (y * s.sigma_max_mpa)).powi(2) / PI;
    let p = 1. - s.m / 2.;
    let exact = (ac.powf(p) - s.initial_flaw_m.powf(p))
        / (s.c * p * (y * s.sigma_max_mpa * PI.sqrt()).powf(s.m));
    let r = analyze_paris(&s).unwrap();
    relative(r.critical_length_m, ac, 1e-12);
    relative(
        paris_closed_form(s.initial_flaw_m, ac, s.c, s.m, y, s.sigma_max_mpa).unwrap(),
        exact,
        1e-12,
    );
    relative(r.cycles_to_failure.unwrap(), exact, 0.005);
    assert!(
        r.curve
            .windows(2)
            .all(|w| w[1].cycles > w[0].cycles && w[1].length_m > w[0].length_m)
    );
    assert_eq!(r.curve.last().unwrap().length_m, r.critical_length_m);
    let seam = |angle_deg, h| {
        analyze_paris(&ParisSpec {
            geometry: CrackGeometry::FdmSeam {
                layer_mm: Some(h),
                angle_deg,
            },
            cycles_per_year: 2e6,
            target_cycles: 2e7,
            ..s
        })
        .unwrap()
    };
    let xy = seam(0., 0.2);
    let z = seam(90., 0.2);
    println!(
        "Paris ac={ac:.12} m exact={exact:.6} RK4={:.6} XY={:.6} Z={:.6}",
        r.cycles_to_failure.unwrap(),
        xy.cycles_to_failure.unwrap(),
        z.cycles_to_failure.unwrap()
    );
    relative(z.initial_flaw_m, 2. * seam(90., 0.1).initial_flaw_m, 1e-14);
    assert!(z.initial_flaw_m > xy.initial_flaw_m);
    assert!(z.cycles_to_failure.unwrap() < xy.cycles_to_failure.unwrap());
    assert!(z.diagnostics.iter().any(|d| d.code == "#FATIGUE_LIFE!"));
    assert!(xy.diagnostics.is_empty());
    assert!(z.remaining_life_years.unwrap() < 10. && xy.remaining_life_years.unwrap() > 10.);
}

#[test]
fn paris_walker_threshold_instability_and_log_limit() {
    let s = ParisSpec {
        geometry: CrackGeometry::Constant(1.),
        m: 2.,
        stress_ratio: 0.5,
        walker_gamma: 0.5,
        ..Default::default()
    };
    let r = analyze_paris(&s).unwrap();
    let delta = s.sigma_max_mpa * 0.5_f64.sqrt();
    let exact = (r.critical_length_m / s.initial_flaw_m).ln() / (s.c * PI * delta.powi(2));
    relative(r.cycles_to_failure.unwrap(), exact, 1e-10);
    relative(
        paris_closed_form(s.initial_flaw_m, r.critical_length_m, s.c, 2., 1., delta).unwrap(),
        exact,
        1e-12,
    );
    let arrested = analyze_paris(&ParisSpec {
        threshold_mpa_sqrt_m: 10.,
        ..s
    })
    .unwrap();
    assert!(arrested.cycles_to_failure.is_none() && arrested.diagnostics.is_empty());
    let broken = analyze_paris(&ParisSpec {
        initial_flaw_m: 0.01,
        threshold_mpa_sqrt_m: 10.,
        ..s
    })
    .unwrap();
    assert_eq!(broken.cycles_to_failure, Some(0.));
    for geometry in [
        CrackGeometry::Edge,
        CrackGeometry::Center,
        CrackGeometry::Surface { aspect_ratio: 0.5 },
    ] {
        let v = analyze_paris(&ParisSpec { geometry, ..s }).unwrap();
        assert!(v.critical_length_m > s.initial_flaw_m && v.critical_length_m < s.width_m);
        assert!(v.cycles_to_failure.unwrap() > 0.);
    }
}

#[test]
fn symmetric_carbon_laminate_first_ply_and_delamination() {
    let mut s = LaminateSpec::quasi_isotropic(Lamina::CARBON_EPOXY, 0.125);
    let r = analyze_laminate(&s).unwrap();
    let bmax = r.abd.b.iter().flatten().map(|b| b.abs()).fold(0., f64::max);
    assert!(bmax < 1e-10);
    relative(r.abd.a[0][0], r.abd.a[1][1], 1e-12);
    relative(r.abd.a[2][2], (r.abd.a[0][0] - r.abd.a[0][1]) / 2., 1e-12);
    let factor = r.first_ply_load_factor.unwrap();
    assert!(factor > 1. && r.diagnostics.is_empty());
    assert!(matches!(r.critical_ply, Some(3 | 4)));
    assert!(matches!(
        r.critical_mode,
        Some(FailureMode::MatrixTension | FailureMode::TsaiWu)
    ));
    let hashin = r.hashin_first_ply.as_ref().unwrap();
    assert_eq!(hashin.mode, FailureMode::MatrixTension);
    assert!(matches!(hashin.ply, 3 | 4));
    println!(
        "Hashin FPF={:.10} ply={} mode={:?}",
        hashin.load_factor, hashin.ply, hashin.mode
    );
    // Rescale to actual failure. Tsai-Wu contains a linear term.
    s.membrane_n_per_mm[0] = 100. * factor;
    let onset = analyze_laminate(&s).unwrap();
    relative(onset.first_ply_load_factor.unwrap(), 1., 1e-12);
    s.membrane_n_per_mm[0] = 300.;
    let overloaded = analyze_laminate(&s).unwrap();
    let transverse = &overloaded.stresses[6];
    let longitudinal = &overloaded.stresses[0];
    println!(
        "CLT Bmax={bmax:.12e}, FPF={factor:.10} ply={:?} mode={:?} at Nx=300 Hashin90={:.8} TsaiWu90={:.8} fiber0={:.8}",
        r.critical_ply,
        r.critical_mode,
        transverse.hashin[2],
        transverse.tsai_wu,
        longitudinal.hashin[0]
    );
    assert!(transverse.hashin[2] > 1. && transverse.tsai_wu > 1.);
    assert!(longitudinal.hashin[0] < 1. && longitudinal.tsai_wu < 1.);
    assert!(overloaded.diagnostics.iter().any(|d| d.code == "#DELAM!"));
    s.membrane_n_per_mm = [0.; 3];
    s.transverse_n_per_mm = [50., 0.];
    let shear = analyze_laminate(&s).unwrap();
    assert_eq!(shear.critical_mode, Some(FailureMode::Delamination));
    relative(shear.first_ply_load_factor.unwrap(), 50. / 75., 1e-12);
    relative(shear.stresses[7].delamination.unwrap(), 2.25, 1e-12);
    assert!(shear.diagnostics.iter().any(|d| d.code == DELAM));
}

#[test]
fn coupled_bending_and_compression_modes() {
    let mut s = LaminateSpec::quasi_isotropic(Lamina::CARBON_EPOXY, 0.125);
    s.plies.truncate(4);
    s.moments_n = [1., 2., 3.];
    let coupled = analyze_laminate(&s).unwrap();
    assert!(coupled.abd.b[0][0].abs() > 1.);
    assert!(coupled.curvature_per_mm.iter().any(|v| v.abs() > 1e-5));
    s.plies.truncate(1);
    s.plies[0].thickness_mm = 1.;
    s.moments_n = [0.; 3];
    for (loads, index) in [([-1200., 0., 0.], 1), ([0., -200., 0.], 3)] {
        s.membrane_n_per_mm = loads;
        let r = analyze_laminate(&s).unwrap();
        relative(r.stresses[0].hashin[index], 1., 1e-12);
        relative(r.stresses[0].tsai_wu, 1., 1e-12);
        relative(r.first_ply_load_factor.unwrap(), 1., 1e-12);
    }
}

#[test]
fn crank_series_vs_finite_difference_pa6() {
    let d = MoistureMaterial::Pa6.diffusivity_m2_s(40.).unwrap();
    let l = 0.004;
    // The normalized concentration is independent of RH. Scale both by
    // the 85% boundary activity for comparison in kg/kg dry polymer.
    let sat = MoistureMaterial::Pa6.properties().saturation_fraction * 0.85;
    for fo in [0.002, 0.05, 0.5] {
        let t = fo * l * l / d;
        let exact = 1.
            - (0..500)
                .map(|k| {
                    let w = (2 * k + 1) as f64 * PI;
                    8. * (-d * w * w * t / (l * l)).exp() / (w * w)
                })
                .sum::<f64>();
        let series = slab_uptake_series(d, t, l).unwrap();
        let cn = slab_uptake_cn(d, t, l, 256, 512).unwrap();
        println!("PA6 D={d:.10e} Fo={fo} t={t:.4} s series={series:.10} CN={cn:.10}");
        relative(series, exact, 1e-12);
        relative(cn * sat, exact * sat, 0.01);
    }
    assert_eq!(slab_uptake_cn(d, 0., l, 32, 8).unwrap(), 0.);
}

#[test]
fn restrained_bore_seizure_and_free_expansion() {
    use MoistureMaterial::*;
    let mut s = MoistureSpec {
        bore: Some(BoreFit {
            diameter_mm: 22.08,
            dry_diametral_gap_mm: 0.08,
            restraint: BoreRestraint::FixedExterior { wall_mm: 5. },
        }),
        ..Default::default()
    };
    let [pa, petg, al] = [Pa6, Petg, Aluminum6061T6].map(|m| analyze_slab_10yr(m, 5., &s).unwrap());
    for r in [&pa, &petg, &al] {
        println!(
            "{:?} uptake={:.10} loss={:.10} E={:.6} Tg={:?} drift={:.10} mm gap={:.10} mm",
            r.material,
            r.moisture_fraction_10yr,
            r.modulus_loss,
            r.modulus_mpa,
            r.tg_c,
            r.bore_drift_mm_10yr.unwrap(),
            r.remaining_gap_mm.unwrap()
        );
    }
    assert!(pa.moisture_fraction_10yr > 0.03 && pa.modulus_loss > 0.35);
    assert!(pa.seized && pa.remaining_gap_mm.unwrap() < 0.);
    assert!(
        pa.diagnostics
            .iter()
            .any(|d| d.code == "#MOISTURE!" && d.message.contains("#FIT!"))
    );
    assert!(!petg.seized && petg.diagnostics.is_empty());
    assert!(petg.moisture_fraction_10yr > 0. && petg.bore_drift_mm_10yr.unwrap() < 0.);
    assert_eq!(al.bore_drift_mm_10yr, Some(0.));
    assert_eq!(al.modulus_loss, 0.);
    assert!(al.diagnostics.is_empty() && !al.seized);
    s.bore.as_mut().unwrap().restraint = BoreRestraint::Free;
    let free = analyze_slab_10yr(Pa6, 5., &s).unwrap();
    assert!(!free.seized && free.bore_drift_mm_10yr.unwrap() > 0.);
}

#[test]
fn mesh_transient_against_separable_box() {
    let doc = parse_parts(
        "parts 1\nname = \"Box\"\nmaterial = \"PETG\"\npart body {\n box(12 mm, 10 mm, 8 mm)\n}\n",
        None,
    )
    .unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let d = 1e-12;
    let t = 1e6;
    let exact = 1.
        - [0.012, 0.010, 0.008]
            .map(|l| 1. - slab_uptake_series(d, t, l).unwrap())
            .into_iter()
            .product::<f64>();
    let grid = solve_mesh_moisture(&mesh, d, t, 36).unwrap();
    println!(
        "3D uptake expected={exact:.10} voxel={:.10}",
        grid.mean_uptake_01
    );
    relative(grid.mean_uptake_01, exact, 0.02);
    assert!(grid.uptake_01[0].unwrap() > grid.mean_uptake_01);
    assert!(grid.sample(mesh.bounds.center().to_array()).unwrap() < grid.mean_uptake_01);
}

#[test]
fn bearing_mesh_risk_and_document_inputs() {
    let mut doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let mut s = DurabilitySpec::default();
    let r = analyze_durability_10yr(&doc, &mesh, &s);
    assert_eq!(r.vertex_risk_01.len(), mesh.vertices.len());
    assert!(
        r.vertex_risk_01
            .iter()
            .all(|v| v.is_finite() && (0.0..=1.0).contains(v))
    );
    assert!(r.vertex_risk_01.iter().any(|&v| v > 0. && v < 1.));
    assert!(r.fatigue.is_some() && r.laminate.is_none());
    assert_eq!(
        r.moisture.as_ref().unwrap().material,
        MoistureMaterial::Petg
    );
    assert!(r.moisture.as_ref().unwrap().bore_drift_mm_10yr.is_some());
    println!(
        "bearing vertices={} cells={:?} mean uptake={:.10} risk max={:.8}",
        mesh.vertices.len(),
        r.field.as_ref().unwrap().shape,
        r.field.as_ref().unwrap().mean_uptake_01,
        r.vertex_risk_01.iter().copied().fold(0., f32::max)
    );
    doc.material = "PA12-CF".into();
    s.paris.geometry = CrackGeometry::FdmSeam {
        layer_mm: None,
        angle_deg: 90.,
    };
    let cf = analyze_durability_10yr(&doc, &mesh, &s);
    assert!(cf.laminate.is_some());
    relative(
        cf.fatigue.unwrap().initial_flaw_m,
        f64::from(doc.layer_mm) * 1e-3,
        1e-12,
    );
    doc.material = "unknown".into();
    let invalid = analyze_durability_10yr(&doc, &mesh, &s);
    assert!(invalid.moisture.is_none() && invalid.diagnostics.iter().any(|d| d.code == "#APPROX!"));
}

#[test]
fn unified_report_propagates_failures_and_rejects_bad_inputs() {
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let mut laminate = LaminateSpec::quasi_isotropic(Lamina::SHORT_PA12_CF, 0.2);
    laminate.transverse_n_per_mm = [80., 0.];
    let s = DurabilitySpec {
        material: Some(MoistureMaterial::Pa12Cf),
        laminate: Some(laminate),
        paris: ParisSpec {
            toughness_mpa_sqrt_m: 0.1,
            ..Default::default()
        },
        moisture: MoistureSpec {
            max_modulus_loss: 0.05,
            ..Default::default()
        },
        ..Default::default()
    };
    let report = analyze_durability_10yr(&doc, &mesh, &s);
    for code in [FATIGUE_LIFE, DELAM, MOISTURE] {
        assert!(
            report.diagnostics.iter().any(|d| d.code == code),
            "{code} missing"
        );
    }
    assert!(report.vertex_risk_01.contains(&1.));
    assert!(report.vertex_risk_01.contains(&0.));
    assert!(analyze_paris(&ParisSpec { c: 0., ..s.paris }).is_err());
    assert!(assemble_abd(&[]).is_err());
    assert!(slab_uptake_cn(-1., 1., 1., 32, 20).is_err());
    assert!(
        analyze_slab_10yr(
            MoistureMaterial::Pa6,
            5.,
            &MoistureSpec {
                rh_percent: 101.,
                ..s.moisture
            }
        )
        .is_err()
    );
    assert!(solve_mesh_moisture(&Default::default(), 1e-12, TEN_YEARS_S, 16).is_err());
}
