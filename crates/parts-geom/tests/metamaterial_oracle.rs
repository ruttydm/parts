#![forbid(unsafe_code)]
use parts_geom::{SceneMesh, Vec3, metamaterial::*};
use std::collections::HashSet;

/// Check the exported geometry independently of the reported topology flags.
fn closed(mesh: &SceneMesh) -> f64 {
    assert!(mesh.watertight && mesh.parts.len() == 1 && mesh.parts[0].watertight);
    let mut edges = HashSet::new();
    let mut volume = 0.;
    let mut points = HashSet::new();
    for v in &mesh.vertices {
        assert!(points.insert(v.pos.map(|x| if x == 0. { 0 } else { x.to_bits() })));
    }
    for &[a, b, c] in mesh.indices.as_chunks::<3>().0 {
        for edge in [(a, b), (b, c), (c, a)] {
            assert!(edges.insert(edge));
        }
        let [p, q, r] = [a, b, c].map(|i| Vec3::from_array(mesh.vertices[i as usize].pos));
        let n = q.sub(p).cross(r.sub(p));
        assert!(n.len() > 0.);
        volume += p.dot(n) as f64 / 6.;
    }
    assert!(edges.iter().all(|&(i, j)| edges.contains(&(j, i))));
    assert!(volume > 0. && (volume / mesh.parts[0].volume_mm3 as f64 - 1.).abs() < 1e-4);
    volume
}

#[test]
fn negative_poisson_homogenization() {
    for theta in [-25_f64, 30.] {
        let s = AuxeticSpec {
            angle_deg: theta,
            height_mm: if theta > 0. { 10. } else { 30. },
            ..Default::default()
        };
        let r = generate_auxetic_pad(&s).unwrap();
        let (sin, cos) = theta.to_radians().sin_cos();
        let ratio = (s.wall_thickness_mm / s.strut_length_mm).powi(2);
        let bending = cos * cos / ((s.height_mm / s.strut_length_mm + sin) * sin);
        let expected = bending * (1. - ratio) / (1. + ratio * (cos / sin).powi(2));
        println!(
            "theta {theta} FE {} theory {expected} E {} density {} indentation {:?} V {}",
            r.nu_xy,
            r.effective_modulus_mpa,
            r.relative_density,
            r.indentation_factor,
            closed(&r.mesh)
        );
        assert!((r.nu_xy / expected - 1.).abs() < 0.05);
        assert!((r.nu_xy / r.analytical_nu_xy - 1.).abs() < 1e-9);
        assert!((r.effective_modulus_mpa / r.analytical_modulus_mpa - 1.).abs() < 1e-9);
        assert!((r.bending_nu_xy.unwrap() - bending).abs() < 1e-10);
        if theta < 0. {
            assert!(r.nu_xy < -0.35);
            assert!(r.transverse_strain(-0.01) < 0.);
            assert!(r.indentation_factor.unwrap() > 1.);
        } else {
            assert!(r.nu_xy > 0.35);
            assert!(r.transverse_strain(-0.01) > 0.);
        }
    }
}

#[test]
fn counter_rotating_disks() {
    let r = generate_auxetic_pad(&AuxeticSpec {
        kind: AuxeticKind::AntiTetrachiral,
        ..Default::default()
    })
    .unwrap();
    println!(
        "anti FE {} theory {} E {} V {}",
        r.nu_xy,
        r.analytical_nu_xy,
        r.effective_modulus_mpa,
        closed(&r.mesh)
    );
    assert!(r.nu_xy < -0.35);
    assert!((r.nu_xy - r.analytical_nu_xy).abs() < 1e-9);
    assert!((r.effective_modulus_mpa / r.analytical_modulus_mpa - 1.).abs() < 1e-9);
}

#[test]
fn phononic_band_gap_transmission_loss() {
    for (kind, lanes) in [
        (PhononicKind::Bragg, 1),
        (PhononicKind::Helmholtz, 1),
        (PhononicKind::Bragg, 3),
    ] {
        let s = PhononicSpec {
            kind,
            lanes,
            transverse_phase_rad: if lanes > 1 { 0.25 } else { 0. },
            ..Default::default()
        };
        let r = generate_phononic_muffler(&s).unwrap();
        let [lo, hi] = r.band_gap_hz;
        let pass = r.sample(900.).unwrap();
        println!(
            "{kind:?} lanes={lanes} gap {lo}..{hi} trace {} TL {} pass {} V {}",
            r.target.half_trace,
            r.target.transmission_loss_db,
            pass.transmission_loss_db,
            closed(&r.mesh)
        );
        assert!(lo < 1800. && hi > 1800.);
        assert!(r.target.half_trace.abs() > 1. && pass.half_trace.abs() < 1.);
        assert!(
            r.target.transmission_loss_db > 15.
                && r.target.transmission_loss_db > pass.transmission_loss_db
        );
        for edge in [lo, hi] {
            assert!((r.sample(edge).unwrap().half_trace.abs() - 1.).abs() < 1e-10);
        }
        if kind == PhononicKind::Bragg {
            assert!((r.lattice_constant_mm - 343000. / 3600.).abs() < 1e-10);
        } else {
            assert!(r.lattice_constant_mm < 343000. / 7200.);
        }
        assert!(r.sample(r.helmholtz_hz).is_err());
        // Account for every air region independently of the CSG grid.
        let b = r.mesh.bounds.size();
        let d = s.duct_side_mm;
        let duct = r.lattice_constant_mm
            * d
            * d
            * if kind == PhononicKind::Bragg {
                0.75
            } else {
                1.
            };
        let neck = s.neck_length_mm * s.neck_side_mm.powi(2);
        let link = 2. * s.wall_mm * s.neck_side_mm * d / 2.;
        let air = s.periods as f64
            * (lanes as f64 * (duct + neck + r.cavity_volume_mm3) + (lanes - 1) as f64 * link);
        let solid = (b.x * b.y * b.z) as f64 - air;
        assert!((solid / r.mesh.parts[0].volume_mm3 as f64 - 1.).abs() < 1e-5);
    }
}

#[test]
fn single_shunt_matches_closed_form() {
    let s = PhononicSpec {
        kind: PhononicKind::Helmholtz,
        periods: 1,
        target_hz: 1500.,
        ..Default::default()
    };
    let r = generate_phononic_muffler(&s).unwrap();
    for f in [650., 1350., 1500., 2150.] {
        let k = std::f64::consts::TAU * f / (1000. * s.sound_speed_m_s);
        let admittance =
            k * r.cavity_volume_mm3 / s.duct_side_mm.powi(2) / (1. - (f / r.helmholtz_hz).powi(2));
        let phase = k * r.lattice_constant_mm;
        let trace = phase.cos() - 0.5 * admittance * phase.sin();
        let loss = 10. * (1. + 0.25 * admittance.powi(2)).log10();
        let sample = r.sample(f).unwrap();
        assert!((sample.half_trace - trace).abs() < 1e-10);
        assert!((sample.transmission_loss_db - loss).abs() < 1e-10);
    }
}

#[test]
fn directional_thermal_anisotropy() {
    for kind in [
        ThermalLatticeKind::FinStrut,
        ThermalLatticeKind::Gyroid,
        ThermalLatticeKind::SchwarzP,
    ] {
        let r = generate_thermal_lattice(&ThermalLatticeSpec {
            kind,
            cells: [1; 3],
            ..Default::default()
        })
        .unwrap();
        let k = r.conductivity_w_mk;
        let v = closed(&r.mesh);
        let b = r.mesh.bounds.size();
        let density = v / (b.x * b.y * b.z) as f64;
        println!(
            "{kind:?} kx {} ky {} ratio {} density {} measured {density} V {v}",
            k[0][0], k[1][1], r.anisotropy_ratio, r.relative_density
        );
        assert!((density / r.relative_density - 1.).abs() < 0.05);
        assert!(k[0][0] / k[1][1] > 1.8);
    }
}

#[test]
fn rotated_thermal_tensor() {
    let r = generate_thermal_lattice(&ThermalLatticeSpec {
        flux_axis: Vec3::new(1., 1., 0.),
        ..Default::default()
    })
    .unwrap();
    closed(&r.mesh);
    let k = r.conductivity_w_mk;
    assert!(((k[0][0] + k[0][1]) / r.k_parallel_w_mk - 1.).abs() < 1e-6);
    assert!(((k[0][0] - k[0][1]) / r.k_perpendicular_w_mk - 1.).abs() < 1e-6);
}

#[test]
fn rejects_impossible_cells() {
    assert!(
        generate_auxetic_pad(&AuxeticSpec {
            height_mm: 1.,
            ..Default::default()
        })
        .is_err()
    );
    assert!(
        generate_phononic_muffler(&PhononicSpec {
            neck_side_mm: 20.,
            ..Default::default()
        })
        .is_err()
    );
    assert!(
        generate_thermal_lattice(&ThermalLatticeSpec {
            flux_axis: Vec3::ZERO,
            ..Default::default()
        })
        .is_err()
    );
}
