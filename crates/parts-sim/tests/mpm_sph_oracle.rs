#![forbid(unsafe_code)]
use parts_lang::{build_scene_for_doc, parse_parts, sample_bearing_block_source};
use parts_sim::mpm_sph::*;
use std::collections::BTreeMap;

#[test]
fn neo_hookean_stretch() {
    let mu = 1.2e6;
    let lambda = 35e6;
    let mut worst = 0f64;
    for i in 0..=30 {
        let l = 1. + i as f64 / 10.;
        let t = 1. / l.sqrt();
        let s = neo_hookean(diagonal([l, t, t]), mu, lambda).unwrap();
        // Eliminate the lateral pressure for incompressible uniaxial tension.
        let expected = mu * (l * l - 1. / l);
        worst = worst.max((s.cauchy[0][0] - s.cauchy[1][1] - expected).abs() / expected.max(1.));
        let constrained = neo_hookean(diagonal([l, 1., 1.]), mu, lambda).unwrap();
        let exact = (mu * (l * l - 1.) + lambda * l.ln()) / l;
        worst = worst.max((constrained.cauchy[0][0] - exact).abs() / exact.max(1.));
        assert!((constrained.first_piola[0][0] - exact).abs() < 1e-6);
        if i == 20 {
            println!(
                "stretch={l} uniaxial={} compressible={}",
                s.cauchy[0][0] - s.cauchy[1][1],
                constrained.cauchy[0][0]
            );
        }
    }
    println!("worst relative {worst:e}");
    assert!(worst < 1e-4);
}

#[test]
fn brittle_and_ductile_drop() {
    let s = MpmSpec {
        initial_velocity_m_s: [0., 0., -15.],
        grid_spacing_m: 0.004,
        gap_m: 0.004,
        duration_s: 0.0015,
        ..Default::default()
    };
    let resin = MpmMaterial {
        density_kg_m3: 1200.,
        mu_pa: 8e8,
        lambda_pa: 1.2e9,
        model: SolidModel::NeoHookean,
        damage: DamageLaw::Rankine {
            tensile_pa: 12e6,
            fracture_j_m2: 40.,
        },
    };
    let brittle = simulate_mpm_block(
        [5, 5, 6],
        0.003,
        &MpmSpec {
            material: resin,
            ..s
        },
    );
    let tough = simulate_mpm_block([5, 5, 6], 0.003, &s);
    for r in [&brittle, &tough] {
        println!(
            "drop peak={} fractured={} fraction={} rebound={} steps={} {:?}",
            r.peak_damage,
            r.fractured_particles,
            r.fractured_fraction,
            r.peak_upward_com_m_s,
            r.steps,
            r.diagnostics
        );
    }
    assert_eq!(brittle.diagnostics, ["#SHATTER!"]);
    assert!(brittle.peak_damage > 0.85 && brittle.fractured_particles > 0);
    assert!(
        tough.diagnostics.is_empty() && tough.peak_damage == 0. && tough.peak_upward_com_m_s > 0.
    );
}

#[test]
fn granular_collapse() {
    let mut angles = vec![];
    for phi in [20., 32., 40.] {
        let material = MpmMaterial {
            density_kg_m3: 1500.,
            mu_pa: 15000.,
            lambda_pa: 20000.,
            model: SolidModel::DruckerPrager {
                friction_deg: phi,
                cohesion_pa: 0.,
            },
            damage: DamageLaw::None,
        };
        let s = MpmSpec {
            material,
            initial_velocity_m_s: [0.; 3],
            floor: Contact::Sticky,
            grid_spacing_m: 0.012,
            gap_m: 0.,
            max_dt_s: 0.001,
            duration_s: 0.4,
            ..Default::default()
        };
        let r = simulate_mpm_block([5, 5, 6], 0.01, &s);
        let mut profile = [0f64; 24];
        for p in &r.particles {
            let [x, y, z] = p.position_m;
            let i = (x.hypot(y) / 0.01) as usize;
            profile[i] = profile[i].max(z);
        }
        let end = profile.iter().rposition(|&x| x > 0.).unwrap();
        // Fit the outer flank of the radial envelope, excluding the top plateau.
        assert!(end >= 4);
        let start = end / 2;
        let mid = (start + end) as f64 * 0.5;
        let mut cov = 0.;
        let mut var = 0.;
        for (i, z) in profile.iter().enumerate().take(end + 1).skip(start) {
            let x = (i as f64 - mid) * 0.01;
            cov += x * z;
            var += x * x;
        }
        let angle = (-cov / var).atan().to_degrees();
        println!(
            "phi={phi} angle={angle} rms={} steps={} {:?} {:?}",
            r.final_rms_speed_m_s,
            r.steps,
            r.diagnostics,
            &profile[..=end]
        );
        assert!(r.diagnostics.is_empty());
        assert!(r.final_rms_speed_m_s < 0.01);
        angles.push(angle);
    }
    assert!((18.0..42.).contains(&angles[1]));
    assert!(angles.windows(2).all(|a| a[0] < a[1]));
}

#[test]
fn bearing_projection() {
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.).unwrap();
    let r = simulate_mpm_impact(&doc, &mesh, &MpmSpec::default());
    println!(
        "bearing n={} vertices={} peak={} {:?}",
        r.particles.len(),
        mesh.vertices.len(),
        r.vertex_damage_01.iter().copied().fold(0., f32::max),
        r.diagnostics
    );
    assert!(r.diagnostics.is_empty() && !r.particles.is_empty());
    assert_eq!(r.vertex_damage_01.len(), mesh.vertices.len());
    assert!(r.vertex_damage_01.iter().all(|v| (0.0..=1.).contains(v)));
    assert!(r.vertex_damage_01.iter().any(|&v| v > 0.));
}

#[test]
fn dam_break() {
    let s = SphSloshSpec {
        tank_m: [0.40, 1., 0.4],
        duration_s: 0.28,
        ..Default::default()
    };
    let r = simulate_sph_slosh(&s);
    let h = s.spacing_m * s.counts[2] as f64;
    let l = s.spacing_m * s.counts[0] as f64;
    println!(
        "sph {:?} n={} mass={} impulse={} right={} force={:?}",
        r.diagnostics,
        r.positions_m.len(),
        r.final_mass_kg,
        r.wall_impulse_ns,
        r.right_wall_impulse_ns,
        r.tank_force_n
    );
    let surge: Vec<_> = r.front_history.iter().filter(|a| a[0] <= 0.24).collect();
    assert!(surge.windows(2).all(|p| p[1][1] >= p[0][1]));
    let speed = (2. * 9.81 * h).sqrt();
    let mut worst = 0f64;
    for &&[t, x] in surge.iter().filter(|p| p[0] >= 0.14) {
        worst = worst.max((x / (speed * t) - 1.).abs());
    }
    let [t, x] = *surge.last().unwrap();
    let [t0, x0] = *surge.iter().find(|p| p[0] >= 0.16).copied().unwrap();
    let observed = (x - x0) / (t - t0);
    println!(
        "front at {t} s = {x} m (advance {} m), speed={observed} vs {speed}, worst relative error={worst}",
        x - l
    );
    assert!(worst < 0.15 && (observed / speed - 1.).abs() < 0.15);
    assert!(r.diagnostics.is_empty());
    assert_eq!(r.initial_mass_kg, r.final_mass_kg);
    assert!(r.right_wall_impulse_ns > 0. && r.wall_impulse_ns.is_finite());
}

fn near(a: Mat3, b: Mat3, tol: f64) {
    for (x, y) in a.iter().flatten().zip(b.iter().flatten()) {
        assert!((x - y).abs() < tol, "{a:?} != {b:?}");
    }
}
#[test]
fn signed_svd_polar_and_ogden() {
    let shear = [[4., 1.7, -0.2], [0.2, 0.65, 0.1], [0., 0.4, 0.95]];
    for f in [
        shear,
        diagonal([4., 0.5, 0.5]),
        diagonal([1., 1., -1.]),
        [[1., 2., 3.], [2., 4., 6.], [0., 0., 0.]],
        [[0.; 3]; 3],
    ] {
        let sv = svd3(f);
        near(sv.reconstruct(), f, 1e-12);
        let (r, s) = polar_decomposition(f);
        near(mat_mul(r, s), f, 1e-12);
        near(s, transpose(s), 1e-12);
        near(mat_mul(transpose(r), r), IDENTITY, 1e-12);
        assert!((determinant(r) - 1.).abs() < 1e-12);
    }
    let mat = MpmMaterial {
        model: SolidModel::Ogden { alpha: 2. },
        damage: DamageLaw::None,
        ..Default::default()
    };
    let ogden = constitutive_update(shear, mat, 0., 0.01).unwrap();
    let neo = neo_hookean(shear, mat.mu_pa, mat.lambda_pa).unwrap();
    near(ogden.cauchy, neo.cauchy, 1e-6);
    let pf = mat_mul(ogden.first_piola, transpose(shear));
    near(
        pf,
        ogden.cauchy.map(|row| row.map(|x| x * determinant(shear))),
        1e-6,
    );
    let nonlinear = constitutive_update(
        diagonal([4., 0.5, 0.5]),
        MpmMaterial {
            model: SolidModel::Ogden { alpha: 3. },
            ..mat
        },
        0.,
        0.01,
    )
    .unwrap();
    assert!((nonlinear.cauchy[0][0] - 42. * mat.mu_pa).abs() < 1e-6);
    assert!(neo_hookean(diagonal([1., 1., -1.]), 1., 1.).is_none());
}
#[test]
fn damage_history_preserves_compression_and_plasticity_caps_tension() {
    let m = MpmMaterial {
        damage: DamageLaw::Ductile {
            onset: 0.1,
            failure: 0.5,
        },
        ..Default::default()
    };
    let load = diagonal([1.4, 1. / 1.4, 1.]);
    let a = constitutive_update(load, m, 0., 0.01).unwrap();
    assert!(a.damage > 0. && a.damage < 1.);
    let b = constitutive_update(diagonal([0.98; 3]), m, a.damage, 0.01).unwrap();
    let intact = neo_hookean(diagonal([0.98; 3]), m.mu_pa, m.lambda_pa).unwrap();
    assert_eq!(a.damage, b.damage);
    near(b.cauchy, intact.cauchy, 1e-6);
    let dry = drucker_prager_return([1.1; 3], 15000., 20000., 32., 0.);
    let cohesive = drucker_prager_return([1.1; 3], 15000., 20000., 32., 500.);
    assert_eq!(dry, [1.; 3]);
    assert!(cohesive[0] > 1. && cohesive[0] < 1.1);
}

#[test]
fn pressure_inflation_preserves_linear_momentum() {
    let s = MpmSpec {
        gravity_m_s2: [0.; 3],
        initial_velocity_m_s: [0.; 3],
        inflation_pa: 3e5,
        gap_m: 0.1,
        duration_s: 0.00005,
        ..Default::default()
    };
    let r = simulate_mpm_block([4; 3], 0.003, &s);
    assert!(r.diagnostics.is_empty());
    assert!(r.particles.iter().any(|p| determinant(p.elastic_f) > 1.001));
    for d in 0..3 {
        assert!(
            r.particles
                .iter()
                .map(|p| p.velocity_m_s[d])
                .sum::<f64>()
                .abs()
                < 1e-9
        );
    }
}
#[test]
fn liquid_3d_momentum_balance() {
    for iterations in [0, 2] {
        let s = SphSloshSpec {
            counts: [5, 4, 5],
            tank_m: [0.08; 3],
            initial_velocity_m_s: [0.1, -0.5, 0.],
            duration_s: 0.008,
            projection_iterations: iterations,
            ..Default::default()
        };
        let r = simulate_sph_slosh(&s);
        assert!(r.diagnostics.is_empty() && r.wall_impulse_ns > 0.);
        for d in 0..3 {
            let v = r.velocities_m_s.iter().map(|u| u[d]).sum::<f64>() / r.positions_m.len() as f64;
            let balance = r.final_mass_kg
                * (v - s.initial_velocity_m_s[d] - s.gravity_m_s2[d] * s.duration_s)
                + r.tank_force_n[d] * s.duration_s;
            assert!(balance.abs() < 1e-10);
        }
    }
}
#[test]
fn shader_contracts() {
    for (src, names) in [
        (MLS_MPM_WGSL, &["p2g", "grid_op", "g2p"][..]),
        (
            DFSPH_SLOSH_WGSL,
            &[
                "density_pressure",
                "force_integrate",
                "projection_coeff",
                "projection_apply",
                "advect",
            ][..],
        ),
    ] {
        for name in names {
            assert!(src.contains(&format!("@compute @workgroup_size(64)\nfn {name}(")));
        }
    }
}

#[test]
fn hopper_gate_controls_discharge() {
    let count_below = |radius| {
        let s = MpmSpec {
            material: MpmMaterial {
                density_kg_m3: 1500.,
                mu_pa: 15000.,
                lambda_pa: 20000.,
                model: SolidModel::DruckerPrager {
                    friction_deg: 32.,
                    cohesion_pa: 0.,
                },
                damage: DamageLaw::None,
            },
            gap_m: 0.06,
            initial_velocity_m_s: [0.; 3],
            hopper_m: Some((0.06, radius)),
            grid_spacing_m: 0.01,
            walls: Some((0.03, Contact::Separating)),
            max_dt_s: 0.001,
            duration_s: 0.15,
            ..Default::default()
        };
        let report = simulate_mpm_block([5, 5, 3], 0.01, &s);
        assert!(report.diagnostics.is_empty());
        report
            .particles
            .iter()
            .filter(|p| p.position_m[2] < 0.04)
            .count()
    };
    let closed = count_below(0.);
    let open = count_below(0.023);
    println!("hopper below plate closed={closed}, open={open}");
    assert_eq!(closed, 0);
    assert!(open > 0 && open < 75);
}
