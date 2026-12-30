#![forbid(unsafe_code)]
use parts_sim::linkage::*;
use std::f64::consts::{PI, TAU};

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} != {b} within {tol}")
}

// Independent cosine-rule fixture: O2=(0,0), O4=(60,0), moving links
// 15,55,45. Datum 22 along AB, 9 to its left, axes rotated by 0.31 rad.
// Crank positions 12°, 83°, 167°, 278°. No seed pivots passed to solver.
const TARGETS: [Pose; 4] = [
    (22.60793939676187, 25.524573304591467, 1.1520836461770396),
    (15.905313526767406, 34.041008629038416, 0.8586474009449736),
    (-1.4823283368427997, 23.18634453550461, 0.9070943982923638),
    (5.164727326446654, 8.71568974278199, 1.362657400022476),
];

fn options() -> SynthesisOptions {
    SynthesisOptions {
        classification: Some(Grashof::CrankRocker),
        workspace: Some((Point(-120., -120.), Point(120., 120.))),
        ..Default::default()
    }
}

#[test]
fn three_and_four_precision_poses() {
    for count in [3, 4] {
        let fit = synthesize_burmester(&TARGETS[..count], options()).unwrap();
        let bar = fit.mechanism;
        assert_eq!(fit.classification, Grashof::CrankRocker);
        assert!(fit.transmission.full_rotation && fit.transmission.margin_deg() > 40.);
        let mut lengths = bar.lengths();
        lengths.sort_by(f64::total_cmp);
        assert!(lengths[3] <= 6. * lengths[0]);
        assert!(lengths[0] + lengths[3] < lengths[1] + lengths[2]);
        assert_eq!(fit.input_angles.len(), count);
        let mut worst_mm: f64 = 0.;
        let mut worst_deg: f64 = 0.;
        for (&angle, &(x, y, t)) in fit.input_angles.iter().zip(&TARGETS) {
            let (xx, yy, tt) = bar.forward(angle).unwrap().pose;
            worst_mm = worst_mm.max((xx - x).hypot(yy - y));
            worst_deg = worst_deg.max((tt - t).sin().atan2((tt - t).cos()).abs().to_degrees());
        }
        let sweep = bar.sweep(1440).unwrap();
        for state in sweep {
            let Point(x, y) = bar.o4 - state.a;
            let Point(u, v) = state.b - state.a;
            assert_eq!(x * v - y * u > 0., bar.branch == Branch::Left);
            assert!(state.mu_deg > 40. && state.mu_deg < 140.);
            close((state.b - bar.o4).norm(), bar.rocker, 1e-8);
        }
        println!(
            "{count} poses: {worst_mm:e} mm, {worst_deg:e} deg, {:?}, {bar:?}",
            fit.transmission
        );
        assert!(worst_mm < 0.15 && worst_deg < 0.5);
        assert!(worst_mm < 1e-6 && worst_deg < 1e-6);
    }
}

fn balanced() -> FourBar {
    FourBar {
        o2: Point(0., 0.),
        o4: Point(60., 0.),
        crank: 15.,
        a_local: Point(0., 0.),
        b_local: Point(55., 0.),
        rocker: 45.,
        branch: Branch::Left,
    }
}

#[test]
fn toggles_and_branch_defects() {
    let good = balanced();
    let audit = good.audit().unwrap();
    assert!(audit.margin_deg() > 45.);
    assert_eq!(audit.diagnostic(), None);
    let toggle = FourBar {
        o4: Point(15. + 100. * 9f64.to_radians().sin(), 0.),
        rocker: 50.,
        b_local: Point(50., 0.),
        ..good
    };
    let bad = toggle.audit().unwrap();
    println!("balanced {audit:?}, toggle {bad:?}");
    close(bad.min_deg, 18., 1e-10);
    assert_eq!(bad.diagnostic(), Some("#BINDING!"));
    let high = FourBar {
        o4: Point(100. * 9f64.to_radians().cos() - 15., 0.),
        ..toggle
    };
    close(high.audit().unwrap().max_deg, 162., 1e-10);
    assert_eq!(high.audit().unwrap().diagnostic(), Some("#BINDING!"));
    let reversed = FourBar {
        branch: Branch::Right,
        ..good
    };
    assert!(
        good.check_poses(&[
            good.forward(0.).unwrap().pose,
            reversed.forward(1.).unwrap().pose
        ])
        .is_err()
    );
    let split = FourBar {
        crank: 55.,
        b_local: Point(30., 0.),
        rocker: 45.,
        ..good
    };
    let poses = [
        split.forward(1.).unwrap().pose,
        split.forward(-1.).unwrap().pose,
    ];
    assert!(split.check_poses(&poses).is_err());
    assert!(split.sweep(100).is_err());
    assert!(synthesize_burmester(&[TARGETS[0]; 4], options()).is_err());
    assert!(
        synthesize_burmester(
            &TARGETS,
            SynthesisOptions {
                workspace: Some((Point(0., 0.), Point(1., 1.))),
                ..options()
            }
        )
        .is_err()
    );
}

fn stage() -> Flexure {
    synthesize_flexure(FlexureSpec::new(
        FlexureKind::ParallelStage,
        FlexureMaterial::Pa12,
        4.,
        1.,
        10.,
    ))
    .unwrap()
}

#[test]
fn guided_stage() {
    let f = stage();
    let l = f.length_mm;
    let t = f.thickness_mm;
    let ei = 1700. * 10. * t.powi(3) / 12.;
    close(f.stiffness, 24. * ei / l.powi(3), 1e-10);
    close(f.stiffness, 1., 0.005);
    close(f.peak_stress_mpa, 3. * 1700. * t * 4. / l.powi(2), 1e-10);
    assert!(f.safety_factor >= 2. && f.peak_stress_mpa <= 9.);
    close(f.parasitic_shift_mm, 0.6 * 16. / l, 1e-10);
    let prbm = f.prbm.unwrap();
    close(prbm.rigid_length_mm * prbm.angle_rad.sin(), 4., 1e-10);
    close(prbm.stage_force_n, 4., 0.3);
    println!("stage {f:?}");
    assert!(
        synthesize_flexure(FlexureSpec {
            max_length_mm: l / 2.,
            ..f.spec
        })
        .is_err()
    );
}

fn rotary(kind: FlexureKind, deg: f64) -> Flexure {
    synthesize_flexure(FlexureSpec::new(
        kind,
        FlexureMaterial::Ti6Al4V,
        deg.to_radians(),
        1000.,
        8.,
    ))
    .unwrap()
}

#[test]
fn rotary_flexures() {
    let f = rotary(FlexureKind::CircularNotch, 1.);
    let k = 2. * 114000. * 8. * f.thickness_mm.powf(2.5) / (9. * PI * (f.length_mm / 2.).sqrt());
    close(f.stiffness, k, 1e-8);
    close(k, 1000., 0.01);
    assert!(f.safety_factor >= 2. && f.stress_concentration > 1.);
    println!("notch {f:?}");
    for angle in [-10., 10.] {
        let cross = rotary(FlexureKind::CrossAxis, angle);
        println!("cross {cross:?}");
        assert!(cross.safety_factor >= 2.);
        close(cross.stiffness, 1000., 1e-8);
        let h = angle.to_radians() / 2.;
        let axial = cross.length_mm * h.cos() / 2f64.sqrt();
        close(
            (axial + cross.parasitic_shift_mm).hypot(axial),
            cross.length_mm * h.sin() / h,
            1e-9,
        );
        assert!(
            synthesize_flexure(FlexureSpec {
                travel: 16f64.to_radians(),
                ..cross.spec
            })
            .is_err()
        );
    }
    let wheel = rotary(FlexureKind::Cartwheel, 2.);
    close(wheel.stiffness, 1000., 1e-8);
    assert!(wheel.safety_factor >= 2.);
    assert_eq!(wheel.parasitic_shift_mm, 0.);
}

#[test]
fn straight_line_and_dwell_presets() {
    let cheb = FourBar::chebyshev(10.);
    for (cos_input, expected_x) in [(0_f64, 0.), (0.6, 20.), (0.8, 40.)] {
        let (x, y, _) = cheb.forward(cos_input.acos()).unwrap().pose;
        close(x, expected_x, 1e-6);
        close(y, 40., 1e-6);
    }
    for i in 0..=100 {
        let (_, y, _) = cheb.forward((0.008 * i as f64).acos()).unwrap().pose;
        close(y, 40., 0.11);
    }
    let watt = FourBar::watt(10.);
    let (x, y, _) = watt.forward((31_f64 / 32.).acos()).unwrap().pose;
    close(x, 20., 1e-8);
    close(y, 0., 1e-8);
    let six = SixBar::dwell(1.).unwrap();
    let pin = six.forward(0.).unwrap().pin;
    for angle in [-25_f64, 25.] {
        close(
            (six.forward(angle.to_radians()).unwrap().pin - pin).norm(),
            0.,
            1e-9,
        );
    }
    let mut drift: f64 = 0.;
    for i in -25..=25 {
        drift = drift.max((six.forward((i as f64).to_radians()).unwrap().pin - pin).norm());
    }
    println!("dwell drift = {drift} mm, {:?}", six.audit(720).unwrap());
    assert!(drift < 0.2);
    let watt_six = SixBar {
        drive: SixBarDrive::Watt(Point(25., 0.)),
        ground: Point(90., 0.),
        connecting: 45.,
        output: 40.,
        ..six
    };
    for i in 0..360 {
        let s = watt_six.forward(i as f64 * TAU / 360.).unwrap();
        close((s.pin - s.pickup).norm(), 45., 1e-9);
        close((s.pin - watt_six.ground).norm(), 40., 1e-9);
    }
}

fn compile(s: String, joints: usize, parts: usize) -> f64 {
    let doc = parts_lang::parse_parts(&s, None).unwrap();
    assert_eq!(doc.joints.len(), joints);
    assert_eq!(doc.params.len(), 2);
    assert!(
        doc.params
            .iter()
            .all(|p| p.min > 0. && p.min < p.default && p.default < p.max && p.step > 0.)
    );
    assert!(doc.unit_errors.is_empty() && doc.ref_errors.is_empty());
    let mesh = parts_lang::build_scene(&doc).unwrap();
    assert_eq!(mesh.parts.len(), parts);
    assert!(mesh.watertight && mesh.parts.iter().all(|p| p.watertight && p.volume_mm3 > 0.));
    for upper in [false, true] {
        let limits = doc
            .params
            .iter()
            .map(|p| (p.name.clone(), if upper { p.max } else { p.min }))
            .collect();
        let limit_mesh = parts_lang::build_scene_for_doc(&doc, &limits, 0.).unwrap();
        assert!(limit_mesh.watertight && limit_mesh.parts.iter().all(|p| p.volume_mm3 > 0.));
    }
    let volume = mesh
        .parts
        .iter()
        .map(|p| f64::from(p.volume_mm3))
        .sum::<f64>();
    println!("{}: {volume} mm³", doc.title);
    volume
}

#[test]
fn watertight_source() {
    let fit = synthesize_burmester(&TARGETS, options()).unwrap();
    let volume = compile(
        emit_linkage_parts(&fit.mechanism, fit.input_angles[0]).unwrap(),
        4,
        4,
    );
    let lengths = fit.mechanism.lengths();
    let w = 0.45 * lengths.into_iter().fold(f64::INFINITY, f64::min);
    let links = lengths.map(|l| {
        ((l + w) * w - (4. - PI) * (0.45 * w).powi(2) - 2. * PI * (0.2 * w).powi(2)) * w / 3.
    });
    close(volume / links.into_iter().sum::<f64>(), 1., 0.005);
    for f in [
        stage(),
        rotary(FlexureKind::CircularNotch, 1.),
        rotary(FlexureKind::Cartwheel, 2.),
        rotary(FlexureKind::CrossAxis, 10.),
    ] {
        let volume = compile(emit_flexure_parts(&f).unwrap(), 1, 2);
        // Independent material balance including the flush locating pin.
        let (l, t, b) = (f.length_mm, f.thickness_mm, f.spec.width_mm);
        let pad = (0.2 * l).clamp(2., 15.);
        let expected = match f.spec.kind {
            FlexureKind::ParallelStage => {
                (2. * l * t + 2. * pad * ((0.5 * l).max(2. * pad) + 2. * t)) * b
            }
            FlexureKind::CircularNotch => ((l + t) * (l + 2. * pad) - PI * l * l / 4.) * b,
            FlexureKind::Cartwheel => (4. * pad * (2.5 * l + pad) + 0.25 * l * l + 4. * l * t) * b,
            FlexureKind::CrossAxis => {
                let pads = 2. * (l / 2f64.sqrt() + 2. * pad) * pad * (2. * b + 1.);
                pads + 2. * l * t * b - PI * (0.225 * pad).powi(2) * (b + 1.)
            }
        };
        close(volume / expected, 1., 0.01);
    }
}

#[test]
fn classification_inversions_and_bounds() {
    let drag_link = FourBar {
        o4: Point(15., 0.),
        crank: 60.,
        ..balanced()
    };
    assert_eq!(drag_link.classify(), Ok(Grashof::DoubleCrank));
    assert!(drag_link.audit().unwrap().full_rotation);
    assert_eq!(FourBar::chebyshev(1.).classify(), Ok(Grashof::DoubleRocker));
    let change = FourBar {
        crank: 40.,
        ..balanced()
    };
    assert_eq!(change.classify(), Ok(Grashof::ChangePoint));
    assert_eq!(change.audit().unwrap().diagnostic(), Some("#BINDING!"));
    assert!(
        FourBar {
            crank: f64::NAN,
            ..balanced()
        }
        .forward(0.)
        .is_err()
    );

    for material in [FlexureMaterial::Petg, FlexureMaterial::Al7075T6] {
        let design = synthesize_flexure(FlexureSpec {
            material,
            min_safety_factor: 3.,
            ..stage().spec
        })
        .unwrap();
        assert!(design.safety_factor >= 3.);
        assert!(design.thickness_mm >= material.properties().2);
    }
    let more_conservative = synthesize_flexure(FlexureSpec {
        fatigue_strength_mpa: Some(12.),
        ..stage().spec
    })
    .unwrap();
    assert!(more_conservative.length_mm > stage().length_mm);
    assert!(more_conservative.peak_stress_mpa <= 6.);
}
