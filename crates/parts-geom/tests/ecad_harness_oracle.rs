use parts_geom::bvh::{MeshBvh, check_part_interference};
use parts_geom::harness::{
    WireGauge, WireSpec, harness_to_scene_mesh, route_single_wire, route_wire_harness,
    wire_to_scene_mesh,
};
use parts_geom::kicad::{
    BoardEdge, PortKind, build_kicad_board_scene, check_pcb_creepage, parse_kicad_pcb,
    sample_foc_controller_kicad_pcb,
};
use parts_geom::{Vec3, ops};

#[test]
fn kicad_foc_board_parse_ports_thermal_creepage_and_3d_scene() {
    let pcb_src = sample_foc_controller_kicad_pcb();
    let board = parse_kicad_pcb(&pcb_src).expect("sample FOC controller .kicad_pcb must parse");

    // 1. Exact 52 × 38 mm outline & 1.6 mm FR4 thickness
    assert!(
        (board.width_mm - 52.0).abs() < 1e-3,
        "width={}",
        board.width_mm
    );
    assert!(
        (board.height_mm - 38.0).abs() < 1e-3,
        "height={}",
        board.height_mm
    );
    assert!(
        (board.thickness_mm - 1.6).abs() < 1e-3,
        "thickness={}",
        board.thickness_mm
    );
    assert_eq!(board.outline_xy.len(), 4);

    // 2. 4× M3 mounting holes (3.2 mm drill) symmetric around board center
    assert_eq!(
        board.mounting_holes.len(),
        4,
        "expected 4 M3 mounting holes"
    );
    for mh in &board.mounting_holes {
        assert!(
            (mh.drill_diameter_mm - 3.2).abs() < 0.05,
            "hole {} drill={} mm",
            mh.name,
            mh.drill_diameter_mm
        );
        assert!((mh.center_xy.x.abs() - 22.5).abs() < 0.1);
        assert!((mh.center_xy.y.abs() - 15.5).abs() < 0.1);
    }

    // 3. External port cutout & plug-overmold clearance envelopes: USB-C (-Y), XT30 (-X), JST (+X)
    let usb_c = board
        .ports
        .iter()
        .find(|p| p.port_kind == PortKind::UsbC)
        .expect("USB-C port envelope missing");
    assert_eq!(usb_c.edge, BoardEdge::NegY);
    assert!(usb_c.outward_dir.y < -0.99);
    assert!(usb_c.cutout_width_mm > 9.5 && usb_c.cutout_height_mm > 3.5);
    assert!(
        usb_c.plug_clearance_aabb.min.y < -19.0 - 15.0,
        "USB-C plug clearance must extend strictly outward past -Y board edge"
    );

    let xt30 = board
        .ports
        .iter()
        .find(|p| p.port_kind == PortKind::Xt30)
        .expect("XT30 port envelope missing");
    assert_eq!(xt30.edge, BoardEdge::NegX);
    assert!(xt30.plug_clearance_aabb.min.x < -26.0 - 15.0);

    let jst = board
        .ports
        .iter()
        .find(|p| p.port_kind == PortKind::Jst)
        .expect("JST port envelope missing");
    assert_eq!(jst.edge, BoardEdge::PosX);
    assert!(jst.plug_clearance_aabb.max.x > 26.0 + 12.0);

    // 4. Thermal IC sources (STM32G4 MCU 1.4 W + DRV8316C FOC driver 4.8 W)
    assert!(
        board.thermal_sources.len() >= 2,
        "expected >= 2 heat-dissipating ICs, got {}",
        board.thermal_sources.len()
    );
    let drv = board
        .thermal_sources
        .iter()
        .find(|t| t.refdes == "U2")
        .expect("U2 DRV8316C thermal site missing");
    assert!((drv.power_watts - 4.8).abs() < 1e-3);
    assert!(drv.footprint_area_mm2 > 20.0);
    assert!(drv.position.z > board.thickness_mm);

    let mcu = board
        .thermal_sources
        .iter()
        .find(|t| t.refdes == "U1")
        .expect("U1 STM32G4 thermal site missing");
    assert!((mcu.power_watts - 1.4).abs() < 1e-3);

    // 5. Nominal creepage verification PASS (>= 2.0 mm HV-to-GND spacing)
    let pass_report = check_pcb_creepage(&board, 2.0);
    assert!(
        pass_report.passed,
        "nominal FOC board should pass 2.0 mm creepage, got {:?}",
        pass_report.diagnostic
    );
    assert!(pass_report.checked_pairs > 0);
    assert!(pass_report.min_measured_mm >= 2.0);
    assert!(pass_report.diagnostic.is_none());

    // 6. Negative creepage test: inject a 48V pad 0.4 mm from GND -> MUST trigger `#CREEPAGE!`
    let hv_short_src = pcb_src.replacen(
        "(pad \"2\" thru_hole circle (at 2.0 0.0) (size 1.6 1.6) (drill 0.9) (layers \"*.Cu\" \"*.Mask\") (net 1 \"GND\"))",
        "(pad \"2\" thru_hole circle (at 0.0 0.0) (size 1.6 1.6) (drill 0.9) (layers \"*.Cu\" \"*.Mask\") (net 1 \"GND\"))",
        1,
    );
    let bad_board = parse_kicad_pcb(&hv_short_src).expect("modified board must parse");
    let fail_report = check_pcb_creepage(&bad_board, 2.0);
    assert!(
        !fail_report.passed,
        "0.4 mm HV-to-GND gap MUST fail 2.0 mm creepage"
    );
    assert!(!fail_report.violations.is_empty());
    assert!(
        (fail_report.min_measured_mm - 0.4).abs() < 0.05,
        "expected ~0.4 mm measured spacing, got {}",
        fail_report.min_measured_mm
    );
    let diag = fail_report
        .diagnostic
        .as_deref()
        .expect("failing creepage must emit diagnostic");
    assert!(
        diag.contains("#CREEPAGE!"),
        "diagnostic must contain #CREEPAGE!, got: {diag}"
    );

    // 7. Build watertight 3D PCB SceneMesh with semantic named faces
    let origin = Vec3::new(0.0, 0.0, 10.0);
    let scene = build_kicad_board_scene(&board, origin);
    assert!(
        scene.watertight,
        "3D KiCad PCB SceneMesh must be watertight"
    );
    assert!(!scene.parts.is_empty());
    for face_path in [
        "pcb.top",
        "pcb.bottom",
        "pcb.mount[0]",
        "pcb.mount[1]",
        "pcb.mount[2]",
        "pcb.mount[3]",
        "pcb.usb_c",
        "pcb.soc",
        "pcb.vin",
        "pcb.jst",
    ] {
        let f = scene
            .face_by_path(face_path)
            .unwrap_or_else(|| panic!("missing semantic PCB face '{face_path}'"));
        assert!(f.area_mm2 > 0.5, "face '{face_path}' area too small");
    }
    let pcb_top = scene.face_by_path("pcb.top").unwrap();
    assert!((pcb_top.centroid.z - (origin.z + 1.6)).abs() < 0.05);
}

#[test]
fn kicad_edge_cuts_gr_line_and_gr_arc_outline_parses_cleanly() {
    // KiCad 7 board using gr_line + gr_arc Edge.Cuts loop and legacy fp_text
    let src = r#"(kicad_pcb
      (version 20221018)
      (general (thickness 2.0))
      (net 0 "")
      (net 1 "GND")
      (gr_line (start 0 0) (end 30 0) (layer "Edge.Cuts"))
      (gr_line (start 30 0) (end 30 15) (layer "Edge.Cuts"))
      (gr_arc (start 30 15) (mid 28.5355 18.5355) (end 25 20) (layer "Edge.Cuts"))
      (gr_line (start 25 20) (end 0 20) (layer "Edge.Cuts"))
      (gr_line (start 0 20) (end 0 0) (layer "Edge.Cuts"))
      (footprint "Package_SO:SOIC-8"
        (layer "F.Cu")
        (at 15 10)
        (fp_text reference "U1" (at 0 -2) (layer "F.SilkS"))
        (fp_text value "STM32G0" (at 0 2) (layer "F.Fab"))
        (fp_rect (start -2.5 -2.5) (end 2.5 2.5) (layer "F.CrtYd"))
      )
    )"#;
    let board = parse_kicad_pcb(src).expect("gr_line + gr_arc board must parse");
    assert!((board.thickness_mm - 2.0).abs() < 1e-3);
    assert!((board.width_mm - 30.0).abs() < 0.1);
    assert!((board.height_mm - 20.0).abs() < 0.1);
    assert!(
        board.outline_xy.len() > 8,
        "arc should be sampled into smooth outline"
    );
    let mesh = build_kicad_board_scene(&board, Vec3::ZERO);
    assert!(mesh.watertight);
}

#[test]
fn harness_three_wire_bulkhead_routing_zero_clashes_and_hairpin_bend_error() {
    // Aluminum bulkhead obstacle centered at X = 0, blocking straight paths from X = -35 to X = +35
    // Bulkhead spans X in [-5, 5], Y in [-18, 18], Z in [0, 26]
    let bulkhead = ops::box_solid(10.0, 36.0, 26.0, "bulkhead").expect("bulkhead solid");
    let bulkhead_mesh = bulkhead.tessellate(0.1);
    let obstacle_bvh = MeshBvh::from_scene(&bulkhead_mesh);

    // 3-wire harness (48V+, GND, CAN_H) leaving PCB on -X side and routing cleanly around/over bulkhead
    let specs = vec![
        WireSpec {
            name: "pwr_48v".into(),
            from_label: "PCB.XT30.1".into(),
            to_label: "MOTOR.V+".into(),
            start: Vec3::new(-32.0, -6.0, 12.0),
            start_tangent: Vec3::new(0.0, 0.0, 1.0),
            end: Vec3::new(32.0, -6.0, 12.0),
            end_tangent: Vec3::new(0.0, 0.0, -1.0),
            awg: 18,
            min_bend_radius_mm: WireGauge::AWG18.min_bend_radius_mm,
            color_rgb: [0.85, 0.14, 0.14],
            connector_start: Some("XT30-F".into()),
            connector_end: Some("RING-M4".into()),
        },
        WireSpec {
            name: "pwr_gnd".into(),
            from_label: "PCB.XT30.2".into(),
            to_label: "MOTOR.GND".into(),
            start: Vec3::new(-32.0, 0.0, 12.0),
            start_tangent: Vec3::new(0.0, 0.0, 1.0),
            end: Vec3::new(32.0, 0.0, 12.0),
            end_tangent: Vec3::new(0.0, 0.0, -1.0),
            awg: 18,
            min_bend_radius_mm: WireGauge::AWG18.min_bend_radius_mm,
            color_rgb: [0.12, 0.12, 0.14],
            connector_start: Some("XT30-F".into()),
            connector_end: Some("RING-M4".into()),
        },
        WireSpec {
            name: "can_sig".into(),
            from_label: "PCB.JST.2".into(),
            to_label: "ENC.CAN_H".into(),
            start: Vec3::new(-32.0, 8.0, 12.0),
            start_tangent: Vec3::new(0.0, 0.0, 1.0),
            end: Vec3::new(32.0, 8.0, 12.0),
            end_tangent: Vec3::new(0.0, 0.0, -1.0),
            awg: 24,
            min_bend_radius_mm: WireGauge::AWG24.min_bend_radius_mm,
            color_rgb: [0.92, 0.78, 0.15],
            connector_start: Some("JST-GH-4P".into()),
            connector_end: Some("JST-GH-4P".into()),
        },
    ];

    let report = route_wire_harness(&specs, Some(&obstacle_bvh), 2.5, 1.2);
    assert_eq!(report.wires.len(), 3);
    assert_eq!(report.bom.len(), 3);
    assert!(
        report.all_ok,
        "all 3 bulkhead-avoiding wires should pass bend & clearance checks: {:?}",
        report
            .wires
            .iter()
            .map(|w| (
                &w.spec.name,
                w.bend_ok,
                w.clearance_ok,
                w.min_achieved_bend_radius_mm,
                w.min_obstacle_clearance_mm,
                &w.diagnostic
            ))
            .collect::<Vec<_>>()
    );

    for w in &report.wires {
        assert!(w.clearance_ok, "wire '{}' hit obstacle", w.spec.name);
        assert!(
            w.min_obstacle_clearance_mm > 0.1,
            "wire '{}' clearance {} mm too tight",
            w.spec.name,
            w.min_obstacle_clearance_mm
        );
        assert!(w.bend_ok, "wire '{}' failed bend radius", w.spec.name);
        let straight = w.spec.end.sub(w.spec.start).len();
        assert!(
            w.cut_length_mm > straight + 5.0,
            "wire '{}' must detour around bulkhead (cut={} vs straight={})",
            w.spec.name,
            w.cut_length_mm,
            straight
        );
        assert!(w.mass_g > 0.05 && w.est_cost_eur > 0.005);
        assert!(w.diagnostic.is_none());
    }
    assert!(report.total_length_mm > 200.0);
    assert!(report.total_mass_g > 0.5);

    // Sweep Bishop-frame 3D tubes & verify watertight geometry + zero clash against bulkhead
    let harness_mesh = harness_to_scene_mesh(&report, "foc_harness");
    assert!(!harness_mesh.vertices.is_empty());
    assert!(!harness_mesh.indices.is_empty());
    assert!(
        harness_mesh.watertight,
        "swept Bishop-frame harness tubes must be watertight"
    );
    for name in ["pwr_48v", "pwr_gnd", "can_sig"] {
        assert!(
            harness_mesh
                .face_by_path(&format!("wire.{name}.sheath"))
                .is_some()
        );
        assert!(
            harness_mesh
                .face_by_path(&format!("wire.{name}.start"))
                .is_some()
        );
        assert!(
            harness_mesh
                .face_by_path(&format!("wire.{name}.end"))
                .is_some()
        );
    }

    // Verify full 3D mesh-vs-mesh interference check reports ZERO clashes between bulkhead and every wire
    let mut combined = bulkhead_mesh.clone();
    let v_off = combined.vertices.len() as u32;
    let p_off = combined.parts.len() as u32;
    let f_off = combined.faces.len() as u32;
    for mut p in harness_mesh.parts.clone() {
        p.part_id += p_off;
        combined.parts.push(p);
    }
    for mut f in harness_mesh.faces.clone() {
        f.part_id += p_off;
        f.face_id += f_off;
        combined.faces.push(f);
    }
    for mut v in harness_mesh.vertices.clone() {
        v.part_id += p_off;
        v.face_id += f_off;
        combined.vertices.push(v);
    }
    for i in &harness_mesh.indices {
        combined.indices.push(*i + v_off);
    }
    let clashes = check_part_interference(&combined);
    let bulkhead_clashes: Vec<_> = clashes
        .iter()
        .filter(|c| c.part_a == "bulkhead" || c.part_b == "bulkhead")
        .collect();
    assert!(
        bulkhead_clashes.is_empty(),
        "expected ZERO bulkhead-to-wire 3D mesh clashes, got: {bulkhead_clashes:?}"
    );

    // Single-wire mesh builder smoke check
    let single_mesh = wire_to_scene_mesh(&report.wires[0]);
    assert!(single_mesh.watertight && !single_mesh.indices.is_empty());

    // Negative test: tight 180-degree hairpin with stiff AWG14 wire (min bend = 11.0 mm) MUST trigger `#BEND!`
    let hairpin_spec = WireSpec {
        name: "tight_hairpin".into(),
        from_label: "J1.1".into(),
        to_label: "J1.2".into(),
        start: Vec3::new(0.0, 0.0, 0.0),
        start_tangent: Vec3::new(1.0, 0.0, 0.0),
        end: Vec3::new(0.0, 3.0, 0.0),
        end_tangent: Vec3::new(-1.0, 0.0, 0.0),
        awg: 14,
        min_bend_radius_mm: WireGauge::AWG14.min_bend_radius_mm, // 11.0 mm
        color_rgb: [0.9, 0.3, 0.1],
        connector_start: None,
        connector_end: None,
    };
    let hairpin = route_single_wire(&hairpin_spec, None, 1.5, 0.5);
    assert!(
        !hairpin.bend_ok,
        "tight 3 mm hairpin MUST fail 11 mm bend radius (achieved={} mm)",
        hairpin.min_achieved_bend_radius_mm
    );
    assert!(hairpin.min_achieved_bend_radius_mm < hairpin_spec.min_bend_radius_mm);
    let diag = hairpin
        .diagnostic
        .as_deref()
        .expect("failing bend check must emit #BEND! diagnostic");
    assert!(
        diag.contains("#BEND!"),
        "diagnostic must contain #BEND!, got: {diag}"
    );

    // Negative test: wire endpoint embedded inside solid bulkhead MUST trigger `#CLASH!`
    let buried_spec = WireSpec {
        name: "buried_clash".into(),
        from_label: "A".into(),
        to_label: "B".into(),
        start: Vec3::new(-25.0, 0.0, 12.0),
        start_tangent: Vec3::new(1.0, 0.0, 0.0),
        end: Vec3::new(0.0, 0.0, 12.0), // strictly inside bulkhead X in [-5, 5]
        end_tangent: Vec3::new(1.0, 0.0, 0.0),
        awg: 22,
        min_bend_radius_mm: WireGauge::AWG22.min_bend_radius_mm,
        color_rgb: [0.5, 0.2, 0.8],
        connector_start: None,
        connector_end: None,
    };
    let clash_wire = route_single_wire(&buried_spec, Some(&obstacle_bvh), 2.5, 0.5);
    assert!(
        !clash_wire.clearance_ok,
        "buried endpoint MUST fail clearance"
    );
    assert!(
        clash_wire
            .diagnostic
            .as_deref()
            .is_some_and(|d| d.contains("#CLASH!")),
        "expected #CLASH! diagnostic, got {:?}",
        clash_wire.diagnostic
    );
}

#[test]
fn kicad_gr_poly_and_gr_circle_and_wire_gauge_table() {
    let poly_pcb = r#"(kicad_pcb
      (version 20240108)
      (general (thickness 1.2))
      (gr_poly (pts (xy 0 0) (xy 40 0) (xy 40 20) (xy 20 30) (xy 0 20)) (layer "Edge.Cuts"))
    )"#;
    let pb = parse_kicad_pcb(poly_pcb).expect("gr_poly board must parse");
    assert_eq!(pb.outline_xy.len(), 5);
    assert!((pb.width_mm - 40.0).abs() < 1e-3 && (pb.height_mm - 30.0).abs() < 1e-3);

    let circle_pcb = r#"(kicad_pcb
      (version 20240108)
      (general (thickness 1.6))
      (gr_circle (center 50 50) (end 70 50) (layer "Edge.Cuts"))
    )"#;
    let cb = parse_kicad_pcb(circle_pcb).expect("gr_circle board must parse");
    assert!((cb.width_mm - 40.0).abs() < 0.2 && (cb.height_mm - 40.0).abs() < 0.2);
    assert!(build_kicad_board_scene(&cb, Vec3::ZERO).watertight);

    // Verify all 8 standard AWG entries exist and scale monotonically
    let table: Vec<WireGauge> = [12u8, 14, 16, 18, 20, 22, 24, 26]
        .into_iter()
        .map(|awg| {
            let g = WireGauge::from_awg(awg).expect("standard AWG missing");
            assert!((g.min_bend_radius_mm - 4.0 * g.outer_diameter_mm).abs() < 1e-3);
            assert!(g.resistance_ohm_per_m > 0.0 && g.ampacity_a > 0.0);
            g
        })
        .collect();
    for pair in table.windows(2) {
        assert!(pair[0].outer_diameter_mm > pair[1].outer_diameter_mm);
        assert!(pair[0].resistance_ohm_per_m < pair[1].resistance_ohm_per_m);
        assert!(pair[0].ampacity_a > pair[1].ampacity_a);
    }
}
