#![forbid(unsafe_code)]

use parts_geom::{SceneMesh, Vertex};
use parts_lang::{build_scene_for_doc, parse_parts};
use parts_sim::radiation::*;
use std::f64::consts::PI;

fn cad(src: &str) -> SceneMesh {
    let doc = parse_parts(src, None).unwrap();
    build_scene_for_doc(&doc, &Default::default(), 0.).unwrap()
}

fn cube() -> SceneMesh {
    cad(r#"parts 4
part "1U"
material = "7075-T6 Aluminum"
part bus {
    box(100 mm, 100 mm, 100 mm)
}
"#)
}

fn plate(mesh: &mut SceneMesh, id: u32, z: f32, sign: f32, side: f32) {
    let i = mesh.vertices.len() as u32;
    for [x, y] in [[0., 0.], [side, 0.], [side, side], [0., side]] {
        mesh.vertices.push(Vertex {
            pos: [x, y, z],
            normal: [0., 0., sign],
            color: [0.; 3],
            face_id: id,
            part_id: id,
            overhang_deg: 0.,
            diff_tag: 0.,
        });
    }
    mesh.indices.extend([i, i + 1, i + 2, i, i + 2, i + 3]);
}

fn node(emissivity: f64) -> ThermalNode {
    ThermalNode {
        emissivity,
        capacity_j_k: 100.,
        internal_w: 0.,
    }
}

fn isolated(area: f64, e: f64) -> ThermalNetwork {
    ThermalNetwork::new(
        &ViewFactors {
            part_ids: vec![0],
            areas_m2: vec![area],
            f: vec![vec![0.]],
            space: vec![1.],
        },
        &[node(e)],
        &[],
        SPACE_K,
    )
    .unwrap()
}

#[test]
fn howell_square_plates_and_reciprocity() {
    let mut mesh = SceneMesh::default();
    plate(&mut mesh, 2, 0., 1., 1000.);
    plate(&mut mesh, 9, 1000., -1., 1000.);
    let spec = TraceSpec {
        rays_per_part: 65536,
        ..Default::default()
    };
    let view = trace_view_factors(&mesh, spec).unwrap();
    let exact = parallel_rectangles(1., 1., 1.);
    let estimated = view.f[0][1];
    let reciprocity = (view.areas_m2[0] * estimated - view.areas_m2[1] * view.f[1][0]).abs();
    println!(
        "plates analytic={exact:.10} ray={estimated:.10} error={:.6}% reciprocity={reciprocity:e} space={:.10}",
        100. * (estimated / exact - 1.).abs(),
        view.space[0]
    );
    assert!((exact - 0.199825).abs() < 5e-7);
    assert!((estimated / exact - 1.).abs() < 0.015);
    assert!(reciprocity < 1e-12 && (estimated + view.space[0] - 1.).abs() < 1e-12);
    assert_eq!(trace_view_factors(&mesh, spec).unwrap(), view);
    // Opposite and four adjacent faces of the unit cube close exactly.
    let adjacent = perpendicular_rectangles(1., 1., 1.);
    assert!((4. * adjacent + exact - 1.).abs() < 1e-12);
    assert!((coaxial_disks(1., 1., 1.) - (3. - 5_f64.sqrt()) / 2.).abs() < 1e-12);
    assert_eq!(concentric_cylinders(0.5, 1.), [[0., 1.], [0.5, 0.5]]);
}

#[test]
fn concentric_gray_spheres() {
    let view = ViewFactors {
        part_ids: vec![1, 2],
        areas_m2: vec![PI, 4. * PI],
        f: concentric_spheres(0.5, 1.).map(Vec::from).to_vec(),
        space: vec![0., 0.],
    };
    let model = ThermalNetwork::new(&view, &[node(0.8), node(0.5)], &[], SPACE_K).unwrap();
    let r = model.radiosity(&[600., 300.]).unwrap();
    let exact = SIGMA * PI * (600_f64.powi(4) - 300_f64.powi(4)) / (1. / 0.8 + 0.25);
    println!(
        "concentric exact={exact:.10} W solved={:.10} W balance={:e} W",
        r.net_out_w[0],
        r.net_out_w.iter().sum::<f64>()
    );
    assert!((r.net_out_w[0] / exact - 1.).abs() < 0.001);
    assert!(r.net_out_w.iter().sum::<f64>().abs() < 1e-10);
    assert!((r.j_w_m2[0] - 0.8 * SIGMA * 600_f64.powi(4) - 0.2 * r.j_w_m2[1]).abs() < 1e-10);
}

#[test]
fn solar_sphere_equilibrium() {
    for coating in [Coating::WhiteThermalPaint, Coating::BareAluminum] {
        let p = coating.properties();
        let exact = (p.alpha * SOLAR_W_M2 / (4. * p.emissivity * SIGMA)).powf(0.25);
        let model = isolated(4. * PI, p.emissivity);
        let t = model.steady(&[300.], &[p.alpha * SOLAR_W_M2 * PI]).unwrap()[0];
        println!("{coating:?} equilibrium={t:.9} K exact={exact:.9} K");
        assert!((t - exact).abs() < 0.05);
    }
}

#[test]
fn twenty_layer_heat_leak() {
    let leak = |e| isolated(1., e).radiosity(&[300.]).unwrap().net_out_w[0];
    let bare = leak(0.88);
    let insulated = leak(mli_emissivity(0.88, 20));
    println!(
        "bare={bare:.8} W blanket={insulated:.8} W ratio={:.8}",
        bare / insulated
    );
    assert!(bare / insulated > 35.);
    assert!((bare / insulated - 41.).abs() < 1e-12);
}

#[test]
fn eclipse_geometry() {
    let leo = Orbit::Leo { altitude_km: 400. };
    let f = leo.eclipse_fraction(0.);
    let period = leo.period_s() / 60.;
    println!(
        "LEO eclipse={f:.10} period={period:.8} min shadow={:.8} min beta75={}",
        period * f,
        leo.eclipse_fraction(75.)
    );
    assert!((f - (EARTH_RADIUS_KM / (EARTH_RADIUS_KM + 400.)).asin() / PI).abs() < 1e-14);
    assert!(
        (f - 0.386).abs() < 0.005 && (period - 92.6).abs() < 0.1 && (period * f - 35.7).abs() < 0.5
    );
    assert_eq!(leo.eclipse_fraction(75.), 0.);
    assert_eq!(leo.eclipse_fraction(-75.), 0.);
    assert!((Orbit::Geo.period_s() - 86164.).abs() < 2.);
}

#[test]
fn survival_heater_and_limits() {
    let mesh = cube();
    let run = |coating, layers, heater_w| {
        let spec = RadiationSpec {
            coating,
            mli_layers: layers,
            mli_coverage: 0.6,
            heater_w,
            capacity_j_m2_k: Some(2500.),
            orbits: 6,
            ..Default::default()
        };
        let r = analyze_orbital_radiation(&mesh, &spec);
        println!(
            "{coating:?} layers={layers} heater={heater_w} W beta75=[{:.6},{:.6}] beta0=[{:.6},{:.6}] C {:?}",
            r.hot.t_min_c, r.hot.t_max_c, r.cold.t_min_c, r.cold.t_max_c, r.diagnostics
        );
        assert!(r.view_factors.is_some(), "{:?}", r.diagnostics);
        r
    };
    let hot = run(Coating::BareAluminum, 0, 0.);
    assert!(hot.hot.t_max_c > 60. && hot.diagnostics.iter().any(|d| d == RAD_HOT));
    let cold = run(Coating::BlackAnodize, 0, 0.);
    assert!(
        cold.cold
            .samples
            .iter()
            .any(|s| s.eclipsed && s.temperatures_c[0] < 0.)
    );
    assert!(cold.diagnostics.iter().any(|d| d == RAD_COLD));
    let protected = run(Coating::WhiteThermalPaint, 20, 10.);
    assert!(
        protected.diagnostics.is_empty() && protected.t_min_c >= 0. && protected.t_max_c <= 60.
    );
    let cycle = protected.cold;
    let shadow: f64 = cycle
        .samples
        .windows(2)
        .filter(|s| s[1].eclipsed)
        .map(|s| s[1].time_s - s[0].time_s)
        .sum();
    assert!((shadow - 6. * cycle.period_s * cycle.eclipse_fraction).abs() < 1e-8);
}

#[test]
fn real_3u_cubesat() {
    let mesh = cad(include_str!("../../../samples/frontiers/cubesat-3u.parts"));
    let spec = RadiationSpec {
        orbits: 2,
        steps_per_orbit: 32,
        trace: TraceSpec {
            rays_per_part: 1024,
            sun_samples: 24,
            ..Default::default()
        },
        ..Default::default()
    };
    let r = analyze_orbital_radiation(&mesh, &spec);
    let view = r
        .view_factors
        .as_ref()
        .unwrap_or_else(|| panic!("{:?}", r.diagnostics));
    println!(
        "3U nodes={} vertices={} hot=[{:.6},{:.6}] cold=[{:.6},{:.6}] C {:?}",
        view.f.len(),
        mesh.vertices.len(),
        r.hot.t_min_c,
        r.hot.t_max_c,
        r.cold.t_min_c,
        r.cold.t_max_c,
        r.diagnostics
    );
    assert!(view.f.len() > 5 && view.f.iter().flatten().any(|&v| v > 0.));
    view.validate().unwrap();
    assert!(r.t_min_c.is_finite() && r.t_max_c.is_finite() && r.t_min_c < r.t_max_c);
    assert_eq!(r.vertex_risk_01.len(), mesh.vertices.len());
    assert!(r.vertex_risk_01.iter().all(|v| (0. ..=1.).contains(v)));
    for (i, &id) in view.part_ids.iter().enumerate() {
        let peak = r
            .hot
            .samples
            .iter()
            .chain(&r.cold.samples)
            .map(|s| s.temperatures_c[i])
            .fold(f64::NEG_INFINITY, f64::max);
        let v = mesh.vertices.iter().position(|v| v.part_id == id).unwrap();
        assert_eq!(
            r.vertex_risk_01[v],
            ((peak + 273.15 - 120.) / 300.).clamp(0., 1.) as f32
        );
    }
}

#[test]
fn closed_black_cavity_bdf_energy_balance() {
    let view = ViewFactors {
        part_ids: vec![1, 2],
        areas_m2: vec![1.; 2],
        f: vec![vec![0., 1.], vec![1., 0.]],
        space: vec![0.; 2],
    };
    let model = ThermalNetwork::new(
        &view,
        &[node(1.), node(1.)],
        &[Conductance {
            i: 0,
            j: 1,
            w_k: 2.,
        }],
        SPACE_K,
    )
    .unwrap();
    let t = model.step(&[400., 200.], &[10., 0.], 5.).unwrap();
    assert!((t[0] + t[1] - 600.5).abs() < 1e-9);
    let flux = SIGMA * (t[0].powi(4) - t[1].powi(4)) + 2. * (t[0] - t[1]);
    assert!((flux - 100. * (t[1] - 200.) / 5.).abs() < 1e-9);
    assert!(t[0] > t[1] && t[0] < 400.);
}

#[test]
fn invalid_inputs_do_not_pass() {
    let r = analyze_orbital_radiation(&SceneMesh::default(), &RadiationSpec::default());
    assert!(!r.diagnostics.is_empty() && r.hot.samples.is_empty());
    assert!(isolated(1., 0.8).step(&[300.], &[0.], 0.).is_err());
}

#[test]
fn planetary_disk_and_lunar_night() {
    // A flat nadir-facing plate sees the entire projected disk.
    let mut mesh = SceneMesh::default();
    plate(&mut mesh, 1, 0., -1., 1000.);
    let run = |orbit| {
        analyze_orbital_radiation(
            &mesh,
            &RadiationSpec {
                orbit,
                hot_beta_deg: 0.,
                cold_beta_deg: 0.,
                capacity_j_m2_k: Some(5000.),
                orbits: 1,
                steps_per_orbit: 48,
                ..Default::default()
            },
        )
    };
    let geo = run(Orbit::Geo);
    let expected = (EARTH_RADIUS_KM / (EARTH_RADIUS_KM + 35786.)).powi(2);
    assert!((geo.planet_view[0] - expected).abs() < 0.001);
    let lunar = run(Orbit::LunarSurface);
    assert_eq!(lunar.planet_view, vec![1.]);
    assert_eq!(lunar.cold.eclipse_fraction, 0.5);
    println!(
        "GEO disk={:.8} expected={expected:.8} lunar=[{:.6},{:.6}] C",
        geo.planet_view[0], lunar.t_min_c, lunar.t_max_c
    );
    assert!(lunar.t_max_c > 100. && lunar.t_min_c < -140.);
}

#[test]
fn blocker_removes_direct_sun_at_noon() {
    let mut mesh = SceneMesh::default();
    plate(&mut mesh, 1, 0., 1., 100.);
    let spec = RadiationSpec {
        orbit: Orbit::DeepSpace { rotation_s: 600. },
        orbits: 1,
        hot_beta_deg: 0.,
        cold_beta_deg: 0.,
        steps_per_orbit: 12,
        capacity_j_m2_k: Some(5000.),
        initial_c: -173.15,
        coating: Coating::BlackAnodize,
        ..Default::default()
    };
    let lit = analyze_orbital_radiation(&mesh, &spec);
    // Upper, downward-facing opaque baffle shadows the whole lower plate
    // over the first interval. Both radiators start at the same 100 K.
    plate(&mut mesh, 2, 100., -1., 200.);
    let shaded = analyze_orbital_radiation(&mesh, &spec);
    let a = lit.hot.samples[1].temperatures_c[0];
    let b = shaded.hot.samples[1].temperatures_c[0];
    assert!(a - b > 10. && b < spec.initial_c);
    let view = shaded.view_factors.unwrap();
    assert!((view.f[0][1] - 4. * view.f[1][0]).abs() < 1e-12 && view.f[0][1] > 0.);
}

#[test]
fn coupled_steady_radiation_and_conduction() {
    // Manufacture the required loads from independent black-surface
    // balances for two plates exchanging 25% of their emission.
    let view = ViewFactors {
        part_ids: vec![0, 1],
        areas_m2: vec![1., 1.],
        f: vec![vec![0., 0.25], vec![0.25, 0.]],
        space: vec![0.75; 2],
    };
    let model = ThermalNetwork::new(
        &view,
        &[node(1.), node(1.)],
        &[Conductance {
            i: 0,
            j: 1,
            w_k: 2.,
        }],
        SPACE_K,
    )
    .unwrap();
    let load = |a: f64, b: f64| {
        SIGMA * (a.powi(4) - 0.25 * b.powi(4) - 0.75 * SPACE_K.powi(4)) + 2. * (a - b)
    };
    let t = model
        .steady(&[200., 400.], &[load(340., 320.), load(320., 340.)])
        .unwrap();
    assert!((t[0] - 340.).abs() < 1e-8 && (t[1] - 320.).abs() < 1e-8);
}
