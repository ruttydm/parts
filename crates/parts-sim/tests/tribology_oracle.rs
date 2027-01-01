#![forbid(unsafe_code)]
//! GIN-5971. Analytical contact, duty-law and CAD integration oracles.
use parts_geom::SceneMesh;
use parts_lang::{
    build_scene, build_scene_from_path, parse_parts, sample_bearing_block_source,
    sample_geared_latch_source,
};
use parts_sim::tribology::*;
use std::path::Path;
use std::sync::OnceLock;

fn near(value: f64, reference: f64, tol: f64) {
    assert!(
        (value / reference - 1.).abs() < tol,
        "got {value}, expected {reference} within {tol} relative"
    );
}
fn steel(shape: ContactGeometry) -> HertzReport {
    hertz_contact(&HertzSpec {
        geometry: shape,
        load_n: 1000.,
        solids: [Elastic::STEEL; 2],
    })
    .unwrap()
}
fn line() -> HertzReport {
    steel(ContactGeometry::Line {
        radius_m: 0.01,
        length_m: 0.02,
    })
}
fn sphere() -> HertzReport {
    steel(ContactGeometry::Point {
        rx_m: 0.01,
        ry_m: 0.01,
    })
}

#[test]
fn johnson_steel_line_and_sphere() {
    // E*=115.384615 GPa. Independent closed-form cylinder and sphere values.
    for (h, b, p, depth, shear) in [
        (line(), 74.279010228e-6, 428.532751e6, 0.786, 0.300),
        (sphere(), 402.072576e-6, 2953.469443e6, 0.48, 0.310),
    ] {
        let peak = h.max_shear;
        println!(
            "Hertz b={:.6} um p0={:.6} MPa z={:.6} um z/b={:.8} tau/p0={:.8}",
            h.b_m * 1e6,
            h.p0_pa / 1e6,
            peak.z_m * 1e6,
            peak.z_m / h.b_m,
            peak.tau_max_pa / h.p0_pa
        );
        near(h.b_m, b, 1e-7);
        near(h.p0_pa, p, 1e-7);
        near(peak.z_m / b, depth, 0.01);
        near(peak.tau_max_pa / p, shear, 0.01);
        assert!(h.profile.windows(2).all(|s| s[1].z_m > s[0].z_m));
        for s in &h.profile {
            assert!(s.tau_max_pa <= peak.tau_max_pa);
            let sum = s.sigma_x_pa + s.sigma_y_pa + s.sigma_z_pa;
            near(
                s.von_mises_pa,
                (1.5 * (s.sigma_x_pa.powi(2) + s.sigma_y_pa.powi(2) + s.sigma_z_pa.powi(2))
                    - 0.5 * sum * sum)
                    .sqrt(),
                1e-10,
            );
        }
    }
    let surface = line().profile[0];
    near(surface.sigma_y_pa / surface.sigma_z_pa, 0.6, 1e-12);
    let point = sphere();
    near(point.a_m, point.b_m, 1e-12);
    near(point.profile[0].sigma_x_pa / point.p0_pa, -0.8, 1e-12);
}

#[test]
fn elliptic_integrals_and_boussinesq_axis() {
    // a/b=2, parameter m=3/4, K=2.156515647499643, E=1.21105602756846.
    // Relative curvature ratio (E-(1-m)K)/((1-m)(K-E)).
    let h = steel(ContactGeometry::Point {
        rx_m: 0.01,
        ry_m: 0.02842753308671,
    });
    near(h.b_m, 333.44033061e-6, 1e-8);
    let far = h.stress_at(10. * h.b_m).unwrap();
    near(far.sigma_z_pa / h.p0_pa, -1. / (101_f64 * 26.).sqrt(), 1e-8);
    assert!(h.stress_at(-1.).is_err());
    near(h.a_m / h.b_m, 2., 1e-8);
    for s in &h.profile {
        let exact = -h.p0_pa
            / (1. + (s.z_m / h.a_m).powi(2)).sqrt()
            / (1. + (s.z_m / h.b_m).powi(2)).sqrt();
        near(s.sigma_z_pa, exact, 1e-7);
    }
    near(h.profile[0].sigma_x_pa / h.p0_pa, -(2. + 0.6) / 3., 1e-8);
    near(h.profile[0].sigma_y_pa / h.p0_pa, -(1. + 1.2) / 3., 1e-8);
    println!(
        "Ellipse a={:.5} b={:.5} um, p0={:.4} MPa, z/b={:.6}",
        h.a_m * 1e6,
        h.b_m * 1e6,
        h.p0_pa / 1e6,
        h.max_shear.z_m / h.b_m
    );
}

#[test]
fn film_speed_powers_regimes_and_stribeck() {
    for (h, model, expected) in [
        (line(), PointFilm::Speed067, 0.70),
        (sphere(), PointFilm::Speed067, 0.67),
        (sphere(), PointFilm::HamrockDowson, 0.68),
    ] {
        let at = |v| {
            ehl_film(
                &h,
                &FilmSpec {
                    speeds_m_s: [v; 2],
                    bulk_c: 40.,
                    point_model: model,
                    ..Default::default()
                },
            )
            .unwrap()
        };
        let slope = (at(10.).h_min_m / at(1.).h_min_m).log10();
        near(slope, expected, 1e-12);
        println!(
            "EHL U^{slope:.5}, h_min(1 m/s)={:.7} um",
            at(1.).h_min_m * 1e6
        );
        if expected == 0.70 {
            near(at(1.).h_min_m, 0.40679627255e-6, 1e-9);
            let points = [0.1, 1., 2., 16.].map(at);
            assert_eq!(
                points.map(|f| f.regime),
                [
                    Regime::Boundary,
                    Regime::Mixed,
                    Regime::FullFilmEhl,
                    Regime::FullFilmEhl
                ]
            );
            let mu = points.map(|f| f.mu);
            assert!(mu[0] > mu[1] && mu[1] > mu[2] && mu[2] < mu[3]);
            println!("Stribeck lambda {:?} mu {:?}", points.map(|f| f.lambda), mu);
        }
    }
    assert_eq!(stribeck(1., 0.1).unwrap().0, Regime::Mixed);
    assert_eq!(stribeck(3., 0.1).unwrap().0, Regime::FullFilmEhl);
    for (grade, v) in [
        (Lubricant::IsoVg32, 32.),
        (Lubricant::IsoVg68, 68.),
        (Lubricant::IsoVg220, 220.),
        (Lubricant::SyntheticPao46, 46.),
    ] {
        let oil = grade.properties(40.).unwrap();
        near(oil.kinematic_cst, v, 1e-12);
        let hot = grade.properties(100.).unwrap();
        assert!(hot.dynamic_pa_s < oil.dynamic_pa_s && hot.alpha_per_pa < oil.alpha_per_pa);
    }
}

fn latch() -> &'static SceneMesh {
    static MESH: OnceLock<SceneMesh> = OnceLock::new();
    MESH.get_or_init(|| {
        build_scene(&parse_parts(sample_geared_latch_source(), None).unwrap()).unwrap()
    })
}
fn block() -> &'static SceneMesh {
    static MESH: OnceLock<SceneMesh> = OnceLock::new();
    MESH.get_or_init(|| {
        build_scene(&parse_parts(sample_bearing_block_source(), None).unwrap()).unwrap()
    })
}
fn has(r: &TribologyReport, code: &str) -> bool {
    r.diagnostics.iter().any(|d| d.code == code)
}

#[test]
fn blok_scuff_and_recovery() {
    let mut s = TribologySpec::default();
    s.film.lubricant = Lubricant::DryUnlubricated;
    s.film.speeds_m_s = [30., 0.];
    let dry = analyze_tribology(latch(), &s);
    assert!(has(&dry, SCUFF));
    let c = dry.gear_contact.unwrap();
    let line_load = c.hertz.input.load_n / s.gear.face_width_m;
    let rise = 1.11 * 0.45 * line_load * 30. / (2. * c.hertz.b_m * 46. * 7850. * 470. * 30.).sqrt();
    near(c.flash.rise_k, rise, 1e-12);
    s.film.lubricant = Lubricant::SyntheticPao46;
    let wet = analyze_tribology(latch(), &s);
    assert!(!has(&wet, SCUFF));
    s.film.speeds_m_s = [0., 0.];
    let stopped = analyze_tribology(latch(), &s);
    assert_eq!(stopped.gear_contact.unwrap().flash.rise_k, 0.);
    println!(
        "Blok dry {:.5} C vs PAO {:.5} C",
        c.flash.contact_c,
        wet.gear_contact.unwrap().flash.contact_c
    );
}

#[test]
fn radial_life_and_viscosity() {
    for (kind, factor) in [(BearingKind::Ball, 8.), (BearingKind::Roller, 10.079368399)] {
        let mut b = BearingSpec {
            kind,
            ..Default::default()
        };
        let base = iso281_life(&b, 30., 1000.).unwrap();
        near(base.reference_cst, 30., 1e-12);
        b.equivalent_load_n *= 2.;
        let heavy = iso281_life(&b, 30., 1000.).unwrap();
        near(base.l10_rev / heavy.l10_rev, factor, 1e-9);
        near(base.l10h / heavy.l10h, factor, 1e-9);
        println!(
            "{kind:?} L10h {:.4} -> {:.4}, ratio {:.8}, aISO {:.6}",
            base.l10h,
            heavy.l10h,
            base.l10h / heavy.l10h,
            base.a_iso.unwrap()
        );
    }
    near(
        a_iso(BearingKind::Ball, 1., 0.1368).unwrap(),
        3.7319181511292494,
        1e-10,
    );
    assert!(a_iso(BearingKind::Ball, 0.09, 0.1).is_err());
    assert_eq!(a_iso(BearingKind::Ball, 10., 2.).unwrap(), 50.);
    let mut s = TribologySpec {
        target_hours: 10000.,
        ..Default::default()
    };
    s.wear.k = 0.;
    let normal = analyze_tribology(block(), &s);
    assert!(!has(&normal, WEAR_LIFE));
    s.film.lubricant = Lubricant::IsoVg32;
    s.film.bulk_c = 100.;
    let hot = analyze_tribology(block(), &s);
    assert!(has(&hot, WEAR_LIFE));
    let b = hot.bearing.unwrap();
    near(b.kappa, 0.18, 1e-12);
    near(b.a_iso.unwrap(), 0.18475161457, 1e-9);
    assert!(
        b.a_iso < normal.bearing.unwrap().a_iso
            && b.l10h > s.target_hours
            && b.modified_hours.unwrap() < s.target_hours
    );
    println!(
        "Hot kappa {:.4} aISO {:.6} L10mh {:.5}",
        b.kappa,
        b.a_iso.unwrap(),
        b.modified_hours.unwrap()
    );
}

#[test]
fn agma_pitting_and_bending() {
    let steel = TribologySpec::default();
    let mut plastic = steel.clone();
    plastic.gear.solids = [Elastic {
        young_pa: 2.4e9,
        poisson: 0.38,
    }; 2];
    plastic.gear.face_width_m = 0.002;
    plastic.gear.allowable_bending_pa = 25e6;
    plastic.gear.allowable_contact_pa = 45e6;
    let bad = analyze_tribology(latch(), &plastic);
    let good = analyze_tribology(latch(), &steel);
    assert!(has(&bad, PITTING) && !has(&good, PITTING));
    let g = good.gear.unwrap();
    let p = bad.gear.unwrap();
    assert!(p.s_h < 1.1 && p.s_f < 1.);
    assert!(g.s_h >= 1.25 && g.s_f >= 1.5);
    near(g.contact_pa, good.gear_contact.unwrap().hertz.p0_pa, 1e-12);
    near(g.bending_pa, 52.708333333e6, 1e-9);
    let wider = agma_2001(&GearSpec {
        face_width_m: 0.04,
        ..steel.gear
    })
    .unwrap();
    near(wider.s_h / g.s_h, 2., 1e-12);
    near(wider.s_f / g.s_f, 4., 1e-12);
    println!(
        "AGMA plastic SH {:.5} SF {:.5}, steel SH {:.5} SF {:.5} bending {:.6} contact {:.6} MPa",
        p.s_h,
        p.s_f,
        g.s_h,
        g.s_f,
        g.bending_pa / 1e6,
        g.contact_pa / 1e6
    );
}

#[test]
fn archard_linearity_and_duty() {
    let s = WearSpec {
        k: 2e-6,
        hardness_pa: 2e9,
        allowable_depth_m: 15e-6,
        duty: SlidingDuty::Cycles {
            count: 10000,
            sliding_m_per_cycle: 0.01,
        },
    };
    let base = archard_wear(&s, 100e6, 1., 1.).unwrap();
    near(base.depth_m, 10e-6, 1e-12);
    let heavy = archard_wear(&s, 200e6, 1., 1.).unwrap();
    let hard = archard_wear(
        &WearSpec {
            hardness_pa: 4e9,
            ..s
        },
        100e6,
        1.,
        1.,
    )
    .unwrap();
    let long = archard_wear(
        &WearSpec {
            duty: SlidingDuty::Hours { fraction: 0.5 },
            ..s
        },
        100e6,
        1. / 9.,
        1.,
    )
    .unwrap();
    near(heavy.depth_m / base.depth_m, 2., 1e-12);
    near(long.depth_m / base.depth_m, 2., 1e-12);
    near(hard.depth_m / base.depth_m, 0.5, 1e-12);
    assert!(!base.failed && heavy.failed);
    let report = analyze_tribology(
        latch(),
        &TribologySpec {
            wear: s,
            ..Default::default()
        },
    );
    assert!(has(&report, WEAR_LIFE));
    println!(
        "Archard base/load/distance/hardness um {:?}",
        [base, heavy, long, hard].map(|r| r.depth_m * 1e6)
    );
}

#[test]
fn real_cad_contact_projection() {
    let exo = build_scene_from_path(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples/frontiers/exo-actuator.parts"),
    )
    .unwrap();
    for (mesh, gear, bearing) in [
        (block(), false, true),
        (latch(), true, false),
        (&exo, true, true),
    ] {
        let r = analyze_tribology(mesh, &Default::default());
        let risk = &r.vertex_risk_01;
        assert_eq!(risk.len(), mesh.vertices.len());
        assert!(
            risk.iter()
                .all(|v| v.is_finite() && (*v == -1. || (0.0..=1.).contains(v)))
        );
        let active = risk.iter().filter(|v| **v >= 0.).count();
        let mut names = Vec::new();
        for p in &mesh.parts {
            if mesh
                .vertices
                .iter()
                .zip(risk)
                .any(|(v, x)| v.part_id == p.part_id && *x >= 0.)
            {
                names.push(&p.name);
            }
        }
        println!(
            "{}: {active}/{} {:?}, {:?}",
            mesh.name,
            risk.len(),
            names,
            r.diagnostics
        );
        assert!(active > 0 && active < risk.len());
        assert_eq!(r.gear_contact.is_some(), gear);
        assert_eq!(r.bearing_contact.is_some(), bearing);
        assert!(!has(&r, "#REF!") && !has(&r, "#APPROX!"));
        for (v, x) in mesh.vertices.iter().zip(risk) {
            if std::ptr::eq(mesh, latch()) {
                assert_eq!(
                    *x >= 0.,
                    mesh.face_by_id(v.face_id).unwrap().path.contains(".teeth")
                );
            } else if std::ptr::eq(mesh, block()) {
                assert_eq!(
                    *x >= 0.,
                    mesh.face_by_id(v.face_id).unwrap().path.contains("_race")
                );
            }
        }
    }
}

#[test]
fn invalid_inputs_and_unknowns_are_diagnostic() {
    let mut s = TribologySpec {
        gear_part_ids: Some(vec![u32::MAX]),
        ..Default::default()
    };
    let unknown = analyze_tribology(latch(), &s);
    assert!(has(&unknown, "#REF!"));
    assert!(unknown.vertex_risk_01.iter().all(|&v| v == -1.));
    s.gear_part_ids = None;
    s.film.rq_m = [0.; 2];
    assert!(has(&analyze_tribology(latch(), &s), "#APPROX!"));
    assert!(
        hertz_contact(&HertzSpec {
            load_n: f64::NAN,
            ..line().input
        })
        .is_err()
    );
    let dry = iso281_life(&BearingSpec::default(), 0., 1.).unwrap();
    assert!(dry.failed && dry.modified_hours.is_none());
}
