#![forbid(unsafe_code)]
use parts_fab::metal_fab::*;
use parts_geom::{
    BRepAssembly, Profile2D, SceneMesh, Vec3, box_solid, extrude, rotate_xyz, translate,
};
use parts_lang::{build_scene_for_doc, parse_parts, sample_servo_bracket_source};

fn analyze(mesh: &SceneMesh, spec: MetalFabSpec) -> MetalFabReport {
    let doc = parse_parts(sample_servo_bracket_source(), None).unwrap();
    analyze_metal_fab(&doc, mesh, &spec)
}

fn has(report: &MetalFabReport, code: &str) -> bool {
    report.diagnostics.iter().any(|d| d.code == code)
}

#[test]
fn boss_freezes_after_web_and_before_feeder() {
    // A 14 mm cube on the middle of a 2 mm web, no buried cooling area.
    let web = box_solid(70., 40., 2., "web").unwrap();
    let boss = translate(&box_solid(14., 14., 14., "boss").unwrap(), 0., 0., 2.);
    let mesh = BRepAssembly::to_scene_mesh("T", &[web, boss], 0.01);
    let r = analyze(
        &mesh,
        MetalFabSpec {
            lpbf: None,
            ..Default::default()
        },
    );
    assert!(has(&r, "#HOTSPOT!"), "{r:?}");
    let c = r.casting.unwrap();
    let b = CastingAlloy::A356.mold_constant(Mold::Sand);
    let v = 70. * 40. * 2. + 14_f64.powi(3);
    let a = 2. * (70. * 40. + 70. * 2. + 40. * 2.) + 4. * 14. * 14.;
    assert_eq!((c.volume_mm3, c.cooling_area_mm2), (v, a));
    assert!((c.freeze_s - b * (v / a).powi(2)).abs() < 1e-6);
    assert_eq!(c.hotspots.len(), 1);
    let h = &c.hotspots[0];
    let web_m = Section::Plate.modulus_mm(2. / 2.);
    assert!(h.modulus_mm > web_m && h.freeze_s > b * web_m * web_m);
    assert!((h.freeze_s - b * h.modulus_mm.powi(2)).abs() < 1e-6);
    let f = &h.riser;
    assert!(f.modulus_mm >= 1.2 * h.modulus_mm && f.freeze_s > h.freeze_s);
    assert_eq!(f.diameter_mm, f.height_mm);
    assert_eq!(f.base_mm.z, 16.);
    let area = 1.5 * std::f64::consts::PI * f.diameter_mm.powi(2);
    assert!((f.volume_mm3 / area - f.modulus_mm).abs() < 1e-6);
    assert!((f.freeze_s - b * (f.volume_mm3 / area).powi(2)).abs() < 1e-6);
    assert!((c.yield_percent - 100. * v / (v + f.volume_mm3)).abs() < 1e-6);
    println!(
        "boss {h:?}, web freeze {b}, overall {} s, yield {}%",
        c.freeze_s, c.yield_percent
    );
}

#[test]
fn opposed_t_joint_passes_reduce_warp_at_equal_heat() {
    let bead = |side, y| WeldBead {
        start_mm: Vec3::new(-60., y, 0.),
        end_mm: Vec3::new(60., y, 0.),
        side,
        process: WeldProcess::Mig,
        volts: 20.,
        amps: 125.,
        travel_mm_s: 5.,
    };
    let mut w = WeldingSpec {
        alloy: WeldAlloy::MildSteel,
        thickness_mm: 6.,
        width_mm: 80.,
        length_mm: 120.,
        tolerance_mm: 0.5,
        beads: vec![bead(WeldSide::Positive, 2.), bead(WeldSide::Negative, -2.)],
        sequence: WeldSequence::Sequential,
    };
    let seq = w.evaluate(WeldSequence::Sequential).unwrap();
    assert_eq!(seq.schedule[0].heat_input_j_mm(), 400.);
    assert_eq!(seq.total_heat_j, 96000.);
    assert!(seq.bow_mm > 0. && seq.angle_rad > 0. && seq.transverse_shrinkage_mm > 0.);
    for s in [WeldSequence::Balanced, WeldSequence::Backstep] {
        let r = w.evaluate(s).unwrap();
        assert_eq!(r.total_heat_j, seq.total_heat_j);
        assert_eq!(r.transverse_shrinkage_mm, seq.transverse_shrinkage_mm);
        let reduction = 1. - r.warpage_mm / seq.warpage_mm;
        assert!(reduction > 0.35 && reduction <= 0.750001);
        println!(
            "{s:?} {} -> {} mm, reduction {}%",
            seq.warpage_mm,
            r.warpage_mm,
            100. * reduction
        );
    }
    // Replaying the actual ordered runs must reproduce the reduction.
    let mut replay = w.clone();
    replay.beads = w.schedule(WeldSequence::Balanced);
    assert_eq!(
        replay
            .evaluate(WeldSequence::Sequential)
            .unwrap()
            .warpage_mm,
        w.evaluate(WeldSequence::Balanced).unwrap().warpage_mm
    );
    w.thickness_mm = 2.;
    w.beads[0].amps = 220.;
    let r = analyze(
        &SceneMesh::default(),
        MetalFabSpec {
            welding: Some(w),
            casting: None,
            lpbf: None,
            ..Default::default()
        },
    );
    assert!(has(&r, "#WELD_WARP!"));
    println!("thin plate {} mm", r.welding.unwrap().warpage_mm);
}

#[test]
fn inclined_titanium_free_edge_faces_blade() {
    let flange = rotate_xyz(&box_solid(12., 24., 0.8, "flange").unwrap(), 0., -22., 0.);
    let mesh = BRepAssembly::to_scene_mesh("angled", &[flange], 0.01);
    let spec = MetalFabSpec {
        casting: None,
        voxel_mm: 0.25,
        lpbf: Some(LpbfSpec {
            sweep_deg: 180.,
            ..Default::default()
        }),
        ..Default::default()
    };
    let r = analyze(&mesh, spec.clone());
    assert!(has(&r, "#RECOATER!"), "{:?}", r.lpbf);
    let l = r.lpbf.unwrap();
    let edge = l.edges.iter().find(|e| e.recoater_crash).unwrap();
    assert!(edge.below_critical_angle && (edge.edge.angle_deg - 22.).abs() < 1e-3);
    assert!((edge.edge.thickness_mm - 0.8).abs() < 1e-4);
    assert!(edge.curl_um > 40. && (edge.curl_um - 139.32).abs() < 0.01);
    assert!(edge.max_anchor_spacing_mm < 12.);
    assert!((l.yaw_deg - 90.).abs() < 1e-3);
    assert!(l.rotated_leading_width_mm < l.leading_width_mm * 0.01);
    println!(
        "edge {edge:?}, yaw {}°, width {} -> {}",
        l.yaw_deg, l.leading_width_mm, l.rotated_leading_width_mm
    );
    let reverse = analyze(
        &mesh,
        MetalFabSpec {
            lpbf: Some(LpbfSpec::default()),
            ..spec
        },
    );
    assert!(!has(&reverse, "#RECOATER!"));
}

fn hollow_box(drain: f32) -> SceneMesh {
    let bottom = box_solid(20., 20., 2., "floor").unwrap();
    let wall = Profile2D::rect(20., 20.).subtract_2d(&Profile2D::rect(16., 16.));
    let walls = translate(&extrude(&wall, 16., "walls").unwrap(), 0., 0., 2.);
    let mut lid = Profile2D::rect(20., 20.);
    if drain > 0. {
        lid = lid.subtract_2d(&Profile2D::circle(drain));
    }
    let top = translate(&extrude(&lid, 2., "lid").unwrap(), 0., 0., 18.);
    BRepAssembly::to_scene_mesh("box", &[bottom, walls, top], 0.01)
}

#[test]
fn powder_requires_a_clear_escape_path() {
    for diameter in [0., 2., 2.9, 3., 5.] {
        let r = analyze(
            &hollow_box(diameter),
            MetalFabSpec {
                casting: None,
                ..Default::default()
            },
        );
        assert_eq!(has(&r, "#POWDER_TRAP!"), diameter < 3.);
        let l = r.lpbf.unwrap();
        println!("drain {diameter} mm, traps {:?}", l.traps);
        if diameter < 3. {
            assert_eq!(l.traps.len(), 1);
            let trap = &l.traps[0];
            assert_eq!(trap.enclosed, diameter == 0.);
            assert!(trap.mass_g > 0.);
            assert_eq!(trap.escape_port_mm.z, 0.);
            if diameter == 0. {
                assert_eq!(trap.volume_mm3, 4096.);
                assert!((trap.mass_g - 4.096 * 4.43 * 0.55).abs() < 1e-6);
            }
        } else {
            assert!(l.traps.is_empty());
            assert_eq!(l.trapped_powder_g, 0.);
        }
    }
}

#[test]
fn servo_bracket_vertex_risk() {
    let doc = parse_parts(sample_servo_bracket_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let r = analyze_metal_fab(&doc, &mesh, &MetalFabSpec::default());
    assert!(
        r.casting.is_some() && r.lpbf.is_some(),
        "{:?}",
        r.diagnostics
    );
    assert_eq!(r.vertex_risk_01.len(), mesh.vertices.len());
    assert!(r.vertex_risk_01.iter().all(|v| (0.0..=1.0).contains(v)));
    let max = r.vertex_risk_01.iter().copied().fold(0., f32::max);
    assert!(max > 0.);
    println!("{} vertices, maximum risk {max}", mesh.vertices.len());
}

#[test]
fn process_inputs_and_calibration() {
    for alloy in [
        CastingAlloy::A356,
        CastingAlloy::GrayIron,
        CastingAlloy::Cast316L,
        CastingAlloy::Bronze,
    ] {
        assert!(alloy.mold_constant(Mold::Sand) > alloy.mold_constant(Mold::PermanentDie));
    }
    let coupon = CastingSpec::default()
        .calibrated(4000., 1000., 32.)
        .unwrap();
    assert_eq!(coupon.mold_constant(), 2.);
    assert_eq!(
        chvorinov_seconds(8000., 1000., coupon.mold_constant(), 2.),
        128.
    );
    assert!(coupon.calibrated(0., 1000., 32.).is_err());
    let edge = Cantilever {
        tip_mm: Vec3::ZERO,
        outward_deg: 180.,
        angle_deg: 42.,
        length_mm: 12.,
        width_mm: 24.,
        thickness_mm: 0.8,
    };
    for alloy in [
        LpbfAlloy::Ti6Al4V,
        LpbfAlloy::Inconel718,
        LpbfAlloy::Stainless316L,
        LpbfAlloy::AlSi10Mg,
    ] {
        let mut spec = LpbfSpec {
            alloy,
            ..Default::default()
        };
        let e = spec.evaluate_edge(edge).unwrap();
        assert_eq!(e.below_critical_angle, !matches!(alloy, LpbfAlloy::Ti6Al4V));
        let short = spec
            .evaluate_edge(Cantilever {
                length_mm: 3.,
                ..edge
            })
            .unwrap();
        assert!(!short.recoater_crash);
        assert_eq!(short.curl_um * 16., e.curl_um);
        spec.layer_um = 61.;
        assert!(spec.evaluate_edge(edge).is_err());
    }
}
