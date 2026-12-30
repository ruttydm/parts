#![forbid(unsafe_code)]

use parts_geom::{BRepAssembly, BRepSolid, SceneMesh, Vec3, box_solid};
use parts_lang::{
    build_scene_for_doc, lookup_sku, parse_parts, sample_bearing_block_source,
    sample_servo_bracket_source,
};
use parts_proof::{DiagnosticCode, Severity, ergo::*};

fn block(name: &str, center: Vec3, size: Vec3) -> BRepSolid {
    box_solid(size.x, size.y, size.z, name).unwrap().translate(
        center.x,
        center.y,
        center.z - size.z * 0.5,
    )
}

fn scene(solids: &[BRepSolid]) -> SceneMesh {
    BRepAssembly::to_scene_mesh("workstation", solids, 0.05)
}

fn bolt() -> BRepSolid {
    lookup_sku("din912/m4x12")
        .unwrap()
        .build_brep_solid("M4", Vec3::new(0., 0., -4.05), Vec3::Z)
}

fn audit(mesh: &SceneMesh, spec: &ErgoSpec) -> ErgoReport {
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let report = audit_ergo_and_tools(&doc, mesh, spec);
    assert_eq!(report.vertex_risk_01.len(), mesh.vertices.len());
    assert!(
        report
            .vertex_risk_01
            .iter()
            .all(|v| (0.0..=1.0).contains(v))
    );
    report
}

fn fails(report: &ErgoReport, code: DiagnosticCode) -> bool {
    report
        .checks
        .iter()
        .any(|c| c.code == code && c.severity == Severity::Fail)
}

#[test]
fn din911_continuous_swing_across_zero() {
    // Open toward +X. The only usable sector straddles the 0/360 seam.
    let channel = |gap: f32| {
        scene(&[
            bolt(),
            block(
                "north",
                Vec3::new(26., gap + 1., 12.),
                Vec3::new(100., 2., 32.),
            ),
            block(
                "south",
                Vec3::new(26., -gap - 1., 12.),
                Vec3::new(100., 2., 32.),
            ),
            block(
                "back",
                Vec3::new(-8., 0., 12.),
                Vec3::new(2., 2. * gap, 32.),
            ),
        ])
    };
    let tight = audit(&channel(20.), &ErgoSpec::default());
    let f = &tight.fasteners[0];
    assert!(f.max_swing_deg > 25. && f.max_swing_deg < 45.);
    assert_eq!(f.swing_obstacle.as_deref(), Some("north"));
    assert!(!tight.passed);
    assert!(
        tight
            .checks
            .iter()
            .any(|c| c.code.as_str() == "#WRENCH_SWING!" && c.detail.contains("north"))
    );
    assert!(fails(&tight, DiagnosticCode::WrenchSwing));
    assert!(tight.vertex_risk_01.contains(&1.));
    let wide = audit(&channel(50.), &ErgoSpec::default());
    assert!(wide.fasteners[0].max_swing_deg >= 90. && wide.passed);
    assert!(wide.checks.is_empty(), "{:?}", wide.checks);
    println!(
        "U channel {}° vs {}°, obstacle {:?}",
        f.max_swing_deg, wide.fasteners[0].max_swing_deg, f.swing_obstacle
    );
}

#[test]
fn driver_insertion_and_handle() {
    let ledge = block("ledge", Vec3::new(0., 0., 35.), Vec3::new(15., 10., 0.2));
    let blocked = audit(&scene(&[bolt(), ledge]), &ErgoSpec::default());
    assert!(fails(&blocked, DiagnosticCode::ToolAccess));
    assert_eq!(
        blocked.fasteners[0].driver_obstacle.as_deref(),
        Some("ledge")
    );
    assert!(!blocked.fasteners[0].key_axial_clear);
    let offset = block(
        "handle_stop",
        Vec3::new(10., 0., 120.),
        Vec3::new(1., 1., 1.),
    );
    let handle = audit(&scene(&[bolt(), offset]), &ErgoSpec::default());
    assert_eq!(
        handle.fasteners[0].driver_obstacle.as_deref(),
        Some("handle_stop")
    );
    let free = audit(&scene(&[bolt()]), &ErgoSpec::default());
    assert!(free.checks.is_empty());
    assert_eq!(free.fasteners[0].max_swing_deg, 360.);
    assert!(free.fasteners[0].driver_clear && free.fasteners[0].key_axial_clear);
}

#[test]
fn iron_approach_from_service_side() {
    let mut spec = ErgoSpec {
        solder_sites: vec![SolderSite {
            name: "J1.1".into(),
            position_mm: Vec3::ZERO,
            normal: Vec3::Z,
            approach_side: Some(Vec3::X),
        }],
        ..Default::default()
    };
    let wall = |height: f32| {
        scene(&[
            block(
                "plastic",
                Vec3::new(3., 0., height * 0.5),
                Vec3::new(2., 20., height),
            ),
            block("board", Vec3::new(0., 0., -0.8), Vec3::new(30., 30., 1.6)),
        ])
    };
    let blocked = audit(&wall(25.), &spec);
    assert!(fails(&blocked, DiagnosticCode::ToolAccess));
    assert_eq!(blocked.solder_sites[0].obstacle.as_deref(), Some("plastic"));
    assert_eq!(blocked.solder_sites[0].clear_approaches, 0);
    let clear = audit(&wall(0.2), &spec);
    assert!(clear.checks.is_empty());
    println!(
        "iron clear directions 0 vs {} of {}",
        clear.solder_sites[0].clear_approaches, clear.solder_sites[0].tested_approaches
    );
    spec.solder_sites[0].approach_side = None;
    assert!(audit(&wall(25.), &spec).checks.is_empty());
}

#[test]
fn wrist_gravity_moment_and_duty_cycle() {
    let measure = |mass_g: f32, offset: f32, duty| {
        let grip = GripSpec {
            mass_g: Some(mass_g),
            center_of_mass_mm: Some(Vec3::new(offset, 0., 125.)),
            duty,
            ..Default::default()
        };
        audit(
            &SceneMesh::default(),
            &ErgoSpec {
                grip: Some(grip),
                ..Default::default()
            },
        )
    };
    let balanced = measure(400., 25., DutyCycle::Continuous);
    let heavy = measure(500., 260., DutyCycle::Continuous);
    let low = balanced.grip.unwrap().wrist_torque_nm;
    let high = heavy.grip.as_ref().unwrap().wrist_torque_nm;
    assert!((low - 0.0980665).abs() < 1e-6);
    assert!((high - 1.2748645).abs() < 1e-6);
    assert!(balanced.checks.is_empty());
    assert!(fails(&heavy, DiagnosticCode::ErgoTorque));
    assert!(
        measure(500., 260., DutyCycle::Intermittent)
            .checks
            .is_empty()
    );
    println!("wrist {low:.7} vs {high:.7} N m");
}

#[test]
fn integrated_socket_discovery() {
    for (source, count) in [
        (sample_bearing_block_source(), 2),
        (sample_servo_bracket_source(), 4),
    ] {
        let doc = parse_parts(source, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
        let r = audit_ergo_and_tools(&doc, &mesh, &ErgoSpec::default());
        assert_eq!(r.fasteners.len(), count);
        assert!(
            r.fasteners
                .iter()
                .all(|f| f.key.hex_mm == 3. && f.axis.z > 0.99)
        );
        assert_eq!(r.vertex_risk_01.len(), mesh.vertices.len());
        assert!(r.vertex_risk_01.iter().all(|v| (0.0..=1.0).contains(v)));
        println!(
            "{} vertices {} swings {:?}",
            doc.title,
            mesh.vertices.len(),
            r.fasteners
                .iter()
                .map(|f| (&f.name, f.max_swing_deg))
                .collect::<Vec<_>>()
        );
    }
}

#[test]
fn grip_envelope_and_mesh_centroid() {
    let mesh = scene(&[
        block("body", Vec3::new(10., 0., 12.), Vec3::new(10., 10., 10.)),
        block("nose", Vec3::new(40., 0., 12.), Vec3::new(20., 10., 10.)),
    ]);
    let evaluate = |grip| {
        audit(
            &mesh,
            &ErgoSpec {
                grip: Some(grip),
                ..Default::default()
            },
        )
    };
    let mut grip = GripSpec {
        diameter_mm: 30.,
        finger_clearance_mm: 28.,
        usable_length_mm: 97.,
        thumb_target_mm: Some([50., 0.]),
        recess_width_mm: Some(28.),
        ..Default::default()
    };
    let result = evaluate(grip.clone());
    assert!(result.checks.is_empty(), "{:?}", result.checks);
    let load = result.grip.unwrap();
    assert!((load.moment_arm_mm - 30.).abs() < 1e-3);
    assert!(load.hands.iter().all(|h| h.thumb_flexion_deg.is_some()));
    grip.gloved = true;
    assert!(fails(&evaluate(grip.clone()), DiagnosticCode::ToolAccess));
    grip.finger_clearance_mm = 36.;
    assert!(fails(&evaluate(grip.clone()), DiagnosticCode::ToolAccess));
    grip.recess_width_mm = Some(36.);
    grip.diameter_mm = 45.;
    assert!(evaluate(grip.clone()).checks.is_empty());
    grip.diameter_mm = 46.;
    assert!(fails(&evaluate(grip.clone()), DiagnosticCode::ToolAccess));
    grip.diameter_mm = 40.;
    grip.thumb_target_mm = Some([65., 0.]);
    let hands = evaluate(grip).grip.unwrap().hands;
    assert!(!hands[0].thumb_reachable && hands[1].thumb_reachable && hands[2].thumb_reachable);
}

#[test]
fn internal_helical_bore_and_side_driver() {
    let sleeve = parts_geom::helical_thread(
        &parts_geom::ThreadSpec::internal_metric(4., 0.7, 6.),
        "socket",
    )
    .unwrap();
    let bore = audit(&scene(&[sleeve]), &ErgoSpec::default());
    assert_eq!(bore.fasteners.len(), 1, "{:?}", bore.checks);
    assert_eq!(bore.fasteners[0].key.hex_mm, 3.);
    assert!(bore.checks.is_empty(), "{:?}", bore.checks);
    let screw = lookup_sku("din912/m4x12").unwrap().build_brep_solid(
        "side",
        Vec3::ZERO,
        Vec3::X.scale(-1.),
    );
    let ledge = block("rib", Vec3::new(-16., 2.8, 0.), Vec3::new(0.1, 0.2, 0.2));
    let report = audit(&scene(&[screw, ledge]), &ErgoSpec::default());
    let f = &report.fasteners[0];
    assert!(
        (f.head_mm.x + 4.05).abs() < 0.01 && f.axis.x < -0.99,
        "{f:?}"
    );
    assert_eq!(f.driver_obstacle.as_deref(), Some("rib"));
    assert!(f.key_axial_clear);
}

#[test]
fn kicad_and_wire_sites() {
    let mut doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    doc.boards.push(parts_lang::BoardDecl {
        path: "builtin:foc-controller.kicad_pcb".into(),
        alias: "board".into(),
        at_mm: [1., 2., 3.],
        heat_w: 0.,
        auto_cutouts: false,
        line: 1,
    });
    let boards = parts_lang::load_doc_boards(&doc, None);
    let count = boards[0].1.pads.len();
    assert!(count > 0);
    let mesh = scene(&[block(
        "wire",
        Vec3::new(0., 0., -50.),
        Vec3::new(1., 1., 1.),
    )]);
    doc.wires.push(parts_lang::WireRouteDecl {
        name: "lead".into(),
        from: "wire.top".into(),
        to: "wire.bottom".into(),
        gauge_awg: 22,
        min_bend_mm: 2.,
        color: "black".into(),
        line: 2,
    });
    let report = audit_ergo_and_tools(&doc, &mesh, &ErgoSpec::default());
    assert_eq!(report.solder_sites.len(), count + 2, "{:?}", report.checks);
    assert!(
        report
            .solder_sites
            .iter()
            .any(|s| s.site.name == "wire.top")
    );
    assert!(
        report
            .solder_sites
            .iter()
            .filter(|s| s.site.name.starts_with("board."))
            .all(|s| s.site.position_mm.z >= 3.)
    );
}

#[test]
fn unknowns_are_explicit() {
    let spec = ErgoSpec {
        grip: Some(GripSpec::default()),
        solder_sites: vec![SolderSite {
            name: "unresolved".into(),
            position_mm: Vec3::ZERO,
            normal: Vec3::ZERO,
            approach_side: None,
        }],
        ..Default::default()
    };
    let r = audit(&SceneMesh::default(), &spec);
    assert_eq!(
        r.checks
            .iter()
            .filter(|c| c.code == DiagnosticCode::Ref)
            .count(),
        2
    );
    assert!(r.grip.is_none() && r.solder_sites.is_empty());
}

#[test]
fn iron_well_and_overhead_key_extraction() {
    let walls = |height: f32, z: f32| {
        [
            block("east", Vec3::new(3., 0., z), Vec3::new(2., 8., height)),
            block("west", Vec3::new(-3., 0., z), Vec3::new(2., 8., height)),
            block("north", Vec3::new(0., 3., z), Vec3::new(4., 2., height)),
            block("south", Vec3::new(0., -3., z), Vec3::new(4., 2., height)),
        ]
    };
    let spec = ErgoSpec {
        solder_sites: vec![SolderSite {
            name: "well".into(),
            position_mm: Vec3::ZERO,
            normal: Vec3::Z,
            approach_side: None,
        }],
        ..Default::default()
    };
    let enclosed = audit(&scene(&walls(25., 12.5)), &spec);
    assert!(fails(&enclosed, DiagnosticCode::ToolAccess));
    assert_eq!(enclosed.solder_sites[0].tested_approaches, 792);
    assert_eq!(enclosed.solder_sites[0].clear_approaches, 0);
    let mut ceiling = walls(0.5, 35.).to_vec();
    ceiling.push(bolt());
    let r = audit(
        &scene(&ceiling),
        &ErgoSpec {
            driver: DriverSpec {
                shaft_diameter_mm: 3.5,
                ..Default::default()
            },
            ..Default::default()
        },
    );
    let result = &r.fasteners[0];
    assert_eq!(result.max_swing_deg, 360.);
    assert!(result.driver_clear && !result.key_axial_clear);
    assert!(fails(&r, DiagnosticCode::ToolAccess));
    assert!(!fails(&r, DiagnosticCode::WrenchSwing));
}

#[test]
fn tagged_m25_tapped_bore() {
    let stock = box_solid(20., 20., 10., "plate").unwrap();
    let part = parts_geom::add_bore(
        &stock,
        parts_geom::BoreSpec::through("tapped_m2.5", [0., 0.], 2.05),
    )
    .unwrap();
    let report = audit(&scene(&[part]), &ErgoSpec::default());
    assert_eq!(report.fasteners.len(), 1, "{:?}", report.checks);
    assert_eq!(report.fasteners[0].key.hex_mm, 2.);
    assert!(report.passed, "{:?}", report.checks);
}
