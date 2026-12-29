#![forbid(unsafe_code)]
use parts_fab::*;
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use parts_lang::{build_scene_for_doc, parse_parts};
fn sample(src: &str) -> SceneMesh {
    let doc = parse_parts(src, None).unwrap();
    build_scene_for_doc(&doc, &Default::default(), 0.).unwrap()
}
#[test]
fn mold_samples() {
    for src in [
        include_str!("../../../samples/cable-clip.parts"),
        include_str!("../../../samples/electronics-enclosure.parts"),
    ] {
        let scene = sample(src);
        let line = find_optimal_parting_plane(&scene, None).unwrap();
        let result = compile_injection_mold(&scene, &MoldBlockSpec::default()).unwrap();
        assert_eq!(line.pull, result.parting.pull);
        let tree = MeshBvh::from_part(&scene, result.parting.part_id);
        assert!(
            result
                .parting
                .loops
                .iter()
                .all(|l| l.len() >= 4 && l.first() == l.last())
        );
        assert!(
            result
                .audit
                .diagnostics
                .iter()
                .any(|d| d.contains("#DRAFT!"))
        );
        assert!(result.core_block.watertight && result.cavity_block.watertight);
        assert_eq!(result.guide_pins.len(), 4);
        assert!(!result.ejector_pins.is_empty());
        let core = MeshBvh::from_scene(&result.core_block);
        let cavity = MeshBvh::from_scene(&result.cavity_block);
        let axis = line.pull;
        for &pin in &result.guide_pins {
            assert!(core.ray_cast(pin, axis.scale(-1.), 0.01, 1000.).is_none());
            assert!(cavity.ray_cast(pin, axis, 0.01, 1000.).is_none());
        }
        assert!(cavity.ray_cast(result.sprue, axis, 0.01, 1000.).is_none());
        for i in 0..=20 {
            let p = result
                .sprue
                .add(result.gate.sub(result.sprue).scale(i as f32 / 20.))
                .sub(axis.scale(0.5));
            assert!(!core.point_inside(p), "blocked runner at {p:?}");
        }
        for &p in result.fill.positions.iter().step_by(113) {
            if tree.point_inside(p) {
                assert!(
                    !core.point_inside(p) && !cavity.point_inside(p),
                    "steel overlaps polymer at {p:?}"
                )
            }
        }
        for p in result.cooling.channels.iter().flatten() {
            assert!(!tree.point_inside(*p))
        }
        assert!(result.cooling.cooling_time_s > 0.);
        for channel in &result.cooling.channels {
            for segment in channel.windows(2) {
                for i in 0..=4 {
                    let p = segment[0].add(segment[1].sub(segment[0]).scale(i as f32 / 4.));
                    for dir in [axis, axis.scale(-1.)] {
                        assert!(
                            tree.ray_cast(p, dir, 0., 2. * result.cooling.diameter_mm - 0.001)
                                .is_none()
                        );
                    }
                }
            }
        }
        assert!(result.cooling.min_wall_clearance_mm >= 1.5 * result.cooling.diameter_mm);
        let f = result.fill;
        assert_eq!(f.fill_fraction, 1.);
        assert!((0.05..10.).contains(&f.fill_time_s) && f.clamping_tonnes > 0.);
        assert!(!f.air_traps.is_empty());
        assert_eq!(f.arrival_s.len(), f.positions.len());
    }
}
#[test]
fn servo_bracket() {
    let mesh = sample(include_str!("../../../samples/servo-bracket.parts"));
    for (name, strategy) in [
        ("cnc_base", FiveAxisStrategy::Swarf),
        ("nurbs_shroud", FiveAxisStrategy::Flowline),
    ] {
        let part_id = Some(mesh.parts.iter().find(|p| p.name == name).unwrap().part_id);
        let opts = Cam5xOptions {
            strategy,
            part_id,
            ..Default::default()
        };
        let path = plan_5axis_cam(&mesh, &opts).unwrap();
        assert!(path.collisions.is_empty());
        assert!(path.gcode.contains("G43.4"));
        assert!(path.points.iter().filter(|p| p.contact.is_some()).count() > 20);
        for p in &path.points {
            assert!(p.axis.sub(path.layout.axis(p.rotary_deg)).len() < 1e-4);
            if let Some(q) = p.contact {
                match strategy {
                    FiveAxisStrategy::Swarf => assert!(p.axis.dot(p.normal).abs() < 1e-4),
                    FiveAxisStrategy::Flowline => {
                        assert!(p.axis.dot(p.normal) < 0.99999);
                        assert!(
                            (p.tip.add(p.axis.scale(opts.radius_mm)).sub(q).len() - opts.radius_mm)
                                .abs()
                                < 1e-4
                        )
                    }
                }
            }
        }
        for pair in path.points.windows(2) {
            for i in [0, 1] {
                assert!((pair[0].rotary_deg[i] - pair[1].rotary_deg[i]).abs() < 15.)
            }
        }
        let holder = SpindleHolderEnvelope {
            stages: vec![HolderStage {
                start_mm: 0.,
                end_mm: 75.,
                start_radius_mm: 100.,
                end_radius_mm: 110.,
            }],
        };
        let hits = check_5axis_holder_collisions(&mesh, &path.points, &holder).unwrap();
        assert!(hits.iter().any(|h| h.diagnostic.contains("#COLLISION!")));
    }
}
#[test]
fn metric_turning() {
    use parts_geom::{ThreadSpec, helical_thread, revolve};
    let shaft = revolve(
        &[
            (0., 0.),
            (11., 0.),
            (11., 9.),
            (10., 10.),
            (10., 17.),
            (7., 17.),
            (7., 20.),
            (8., 20.),
            (8., 40.),
            (0., 40.),
        ],
        360.,
        "shaft",
    )
    .unwrap()
    .tessellate(0.03);
    let thread = ThreadSpec::external_metric(16., 2., 16.);
    for post in [
        CncPostProcessor::Fanuc,
        CncPostProcessor::HaasNgc,
        CncPostProcessor::LinuxCnc,
    ] {
        let opt = LatheOptions {
            post,
            threads: vec![thread],
            part_off: true,
            ..Default::default()
        };
        let p = plan_cnc_lathe(&shaft, &opt).unwrap();
        assert!(p.cycle_time_s > 0.);
        for s in ["G71 ", "G70 ", "G76 ", "G96 "] {
            assert!(p.gcode.contains(s), "{s}")
        }
        if post != CncPostProcessor::LinuxCnc {
            assert!(p.gcode.contains("G75 ") && p.gcode.contains("G50 S3500"))
        } else {
            assert!(
                p.gcode.contains("G7 G90 G95")
                    && p.gcode.contains("H2")
                    && !p.gcode.contains("G75 ")
            )
        }
        assert!(
            p.features
                .iter()
                .any(|f| matches!(f, LatheFeature::Chamfer { .. }))
        );
        assert!(p.features.iter().any(
            |f| matches!(f,LatheFeature::Groove{diameter_mm,..} if (*diameter_mm-14.).abs()<1e-4)
        ));
        let LatheFeature::Thread(t) = p.features.last().unwrap() else {
            panic!()
        };
        assert!((t.pitch_diameter_mm - 14.700962).abs() < 0.00001);
        assert!((t.minor_mm - 13.54626).abs() < 0.00001);
    }
    let bushing = revolve(
        &[(4., 0.), (10., 0.), (10., 20.), (4., 20.)],
        360.,
        "bushing",
    )
    .unwrap()
    .tessellate(0.05);
    let p = plan_cnc_lathe(&bushing, &LatheOptions::default()).unwrap();
    assert!((p.inner_rz[0][1] - 4.).abs() < 0.0001);
    assert!(p.gcode.contains("T0202"));
    for spec in [
        ThreadSpec::internal_metric(10., 1.5, 15.),
        ThreadSpec::external_metric(10., 1.5, 15.),
    ] {
        let mesh = helical_thread(&spec, "thread").unwrap().tessellate(0.03);
        let p = plan_cnc_lathe(&mesh, &Default::default()).unwrap();
        let LatheFeature::Thread(t) = p.features.last().unwrap() else {
            panic!()
        };
        assert_eq!(t.external, spec.external);
        assert_eq!(t.pitch_mm, 1.5);
        assert!((t.minor_mm - if spec.external { 8.159696 } else { 8.376202 }).abs() < 1e-5);
        assert!(p.gcode.contains("G76 P020060"));
    }
}

#[test]
fn mold_undercuts_and_multiple_fronts() {
    let block = parts_geom::box_solid(30., 16., 3., "slab")
        .unwrap()
        .tessellate(0.02);
    let line = find_optimal_parting_plane(&block, Some(Vec3::Z)).unwrap();
    assert!(
        audit_moldability(&block, &line, 3.)
            .unwrap()
            .undercuts
            .is_empty()
    );
    let f = simulate_mold_fill(
        &block,
        &[Vec3::new(-15., 0., 1.5), Vec3::new(15., 0., 1.5)],
        MoldPolymer::PC,
        1.,
        Vec3::Z,
    )
    .unwrap();
    assert!((f.projected_area_mm2 - 480.).abs() < 1e-4);
    assert!(!f.weld_lines.is_empty() && f.weld_lines.iter().all(|p| p.x.abs() < 1.));
    assert!(find_optimal_parting_plane(&block, Some(Vec3::ZERO)).is_err());
}
#[test]
fn tilted_holder_recovery_and_bc_posts() {
    let slab = parts_geom::box_solid(20., 20., 5., "slab")
        .unwrap()
        .tessellate(0.05);
    let mut opt = Cam5xOptions {
        layout: RotaryLayout::BcHeadTable,
        lead_deg: 20.,
        tilt_deg: 0.,
        stepover_mm: 4.,
        auto_tilt: false,
        holder: SpindleHolderEnvelope {
            stages: vec![HolderStage {
                start_mm: 3.,
                end_mm: 10.,
                start_radius_mm: 9.5,
                end_radius_mm: 9.5,
            }],
        },
        ..Default::default()
    };
    let blocked = plan_5axis_cam(&slab, &opt).unwrap();
    assert!(!blocked.collisions.is_empty() && blocked.gcode.is_empty());
    opt.auto_tilt = true;
    for (post, enable) in [
        (TcpPost::Haas, "G234"),
        (TcpPost::Siemens, "TRAORI"),
        (TcpPost::Heidenhain, "M128"),
        (TcpPost::LinuxCnc, "G43 H1"),
    ] {
        opt.post = post;
        let corrected = plan_5axis_cam(&slab, &opt).unwrap();
        assert!(corrected.points.iter().any(|p| p.adjusted));
        assert!(
            corrected.collisions.is_empty()
                && corrected.gcode.contains(enable)
                && corrected.gcode.contains(" B")
        );
        for p in &corrected.points {
            assert!(p.axis.sub(opt.layout.axis(p.rotary_deg)).len() < 1e-4)
        }
    }
    for layout in [RotaryLayout::AcTrunnion, RotaryLayout::BcHeadTable] {
        let mut prev = [30., 170.];
        for c in 171..550 {
            let axis = layout.axis([30., c as f32]);
            let r = layout.inverse(axis, prev);
            assert!((r[1] - prev[1] - 1.).abs() < 1e-3);
            prev = r;
        }
    }
}
#[test]
fn reject_non_rotational_stock_and_plan_live_tooling() {
    let slab = parts_geom::box_solid(20., 20., 5., "slab")
        .unwrap()
        .tessellate(0.05);
    assert!(plan_cnc_lathe(&slab, &Default::default()).is_err());
    let bar = parts_geom::cylinder_solid(20., 45., "bar")
        .unwrap()
        .tessellate(0.05);
    let opts = LatheOptions {
        post: CncPostProcessor::HaasNgc,
        cross_drills: vec![CrossDrill {
            z_mm: -5.,
            c_deg: 90.,
            depth_mm: 4.,
        }],
        ..Default::default()
    };
    let p = plan_cnc_lathe(&bar, &opts).unwrap();
    for s in ["G98", "M19", "C90.000", "G1 X12.0000"] {
        assert!(p.gcode.contains(s), "{s}")
    }
}
#[test]
fn disconnected_cavity_reports_short_shot() {
    let left = parts_geom::box_solid(6., 6., 4., "left").unwrap();
    let right = left.translate(12., 0., 0.);
    let mesh = parts_geom::boolean_union(&left, &right, "pair")
        .unwrap()
        .tessellate(0.05);
    let gate = Vec3::new(0., 0., 2.);
    let f = simulate_mold_fill(&mesh, &[gate], MoldPolymer::PA66, 1., Vec3::Z).unwrap();
    assert_eq!(f.fill_fraction, 0.5);
    assert_eq!(f.positions.len(), 144);
    assert!(f.positions.iter().all(|p| p.x < 3.));
    let full = simulate_mold_fill(
        &mesh,
        &[gate, gate.add(Vec3::X.scale(12.))],
        MoldPolymer::PA66,
        1.,
        Vec3::Z,
    )
    .unwrap();
    assert_eq!(full.fill_fraction, 1.);
    assert!(full.weld_lines.is_empty());
}
#[test]
fn drafted_flank_and_true_undercut() {
    let drafted = parts_geom::cone_solid(24., 20., 10., "drafted")
        .unwrap()
        .tessellate(0.03);
    let path = plan_5axis_cam(
        &drafted,
        &Cam5xOptions {
            strategy: FiveAxisStrategy::Swarf,
            ..Default::default()
        },
    )
    .unwrap();
    let cuts: Vec<_> = path.points.iter().filter(|p| p.contact.is_some()).collect();
    assert!(cuts.len() > 20 && path.collisions.is_empty());
    assert!(
        cuts.iter()
            .all(|p| p.axis.dot(p.normal).abs() < 1e-4 && p.axis.z < 0.99)
    );
    let spool = parts_geom::revolve(
        &[
            (0., 0.),
            (10., 0.),
            (10., 3.),
            (5., 3.),
            (5., 7.),
            (10., 7.),
            (10., 10.),
            (0., 10.),
        ],
        360.,
        "spool",
    )
    .unwrap()
    .tessellate(0.03);
    let line = find_optimal_parting_plane(&spool, Some(Vec3::Z)).unwrap();
    let audit = audit_moldability(&spool, &line, 1.5).unwrap();
    assert!(line.undercut_area_mm2 > 400.);
    assert!(!audit.undercuts.is_empty());
    assert!(audit.diagnostics.iter().any(|d| d.contains("#UNDERCUT!")));
}
