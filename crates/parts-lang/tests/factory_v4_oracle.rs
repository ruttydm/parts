#![forbid(unsafe_code)]
use parts_lang::*;

const V4: &str = r#"parts 4
name = "motor: #1 // mount"
model = "bearing_block"
# factory { quantities: [200] }
mold { pull: +Z, min_draft: 2.0 deg, polymer: "PA66", steel: "P20", cavities: 2, gate: (0, 0, 2) }
circuit { battery: "6S 2200mAh", max_current: 25 A, mosfet_rds: 12 mOhm, bus_v: 22.2 V }
controller { mode: pid, kp: 18.0, ki: 2.0, kd: 1.5, dt: 1 ms, duration: 2.0 s }
optics "front_cam" { kind: camera_fov, origin: (0, 35, 18), dir: (0, 1, 0), fov_h: 90 deg, fov_v: 60 deg }
rf "wifi_ant" { freq_ghz: 2.4, origin: (10, 0, 28), keepout: 12 mm }
factory {
    quantities: [1, 10, 100, 1000], // batch
    region: "EU", provider: "offline"
}
must draft >= 1.5 deg
must keep ampacity
must clear fov "front_cam"
must clear rf "wifi_ant"
must unit_cost <= 45 EUR at 100
"#;

#[test]
fn complete_document_and_typed_v4_extraction() {
    let doc = parse_parts(V4, None).unwrap();
    assert!(doc.unit_errors.is_empty() && doc.ref_errors.is_empty());
    assert_eq!(doc.must_rules.len(), 5);
    let v = parse_v4_declarations(&doc.source);
    assert!(v.errors.is_empty(), "{:?}", v.errors);
    let m = v.mold.unwrap();
    assert_eq!(m.line, 5);
    assert_eq!(m.pull.as_deref(), Some("+Z"));
    assert_eq!(m.min_draft_deg, Some(2.0));
    assert_eq!(m.polymer.as_deref(), Some("PA66"));
    assert_eq!(m.steel.as_deref(), Some("P20"));
    assert_eq!(m.cavities, Some(2));
    assert_eq!(m.gate_mm, Some([0., 0., 2.]));
    let c = v.circuit.unwrap();
    assert_eq!(c.battery.as_deref(), Some("6S 2200mAh"));
    assert_eq!(
        (c.max_current_a, c.mosfet_rds_mohm, c.bus_v),
        (Some(25.), Some(12.), Some(22.2))
    );
    let pid = v.controller.unwrap();
    assert_eq!(pid.mode.as_deref(), Some("pid"));
    assert_eq!((pid.kp, pid.ki, pid.kd), (Some(18.), Some(2.), Some(1.5)));
    assert_eq!((pid.dt_s, pid.duration_s), (Some(0.001), Some(2.)));
    assert_eq!(v.optics[0].name, "front_cam");
    assert_eq!(v.optics[0].origin_mm, Some([0., 35., 18.]));
    assert_eq!(v.optics[0].dir, Some([0., 1., 0.]));
    assert_eq!(
        (v.optics[0].fov_h_deg, v.optics[0].fov_v_deg),
        (Some(90.), Some(60.))
    );
    assert_eq!(v.rf[0].name, "wifi_ant");
    assert_eq!(v.rf[0].freq_ghz, Some(2.4));
    assert_eq!(v.rf[0].origin_mm, Some([10., 0., 28.]));
    assert_eq!(v.rf[0].keepout_mm, Some(12.));
    let factory = v.factory.unwrap();
    assert_eq!(factory.region.as_deref(), Some("EU"));
    assert_eq!(factory.provider.as_deref(), Some("offline"));
    assert_eq!(factory.quantities.unwrap(), [1, 10, 100, 1000]);
    assert_eq!(
        v.must_rules,
        [
            V4MustRule::Draft { min_deg: 1.5 },
            V4MustRule::KeepAmpacity,
            V4MustRule::ClearFov {
                name: "front_cam".into()
            },
            V4MustRule::ClearRf {
                name: "wifi_ant".into()
            },
            V4MustRule::UnitCost {
                max_eur: 45.,
                qty: 100
            }
        ]
    );
    let mesh = build_scene(&doc).unwrap();
    assert_eq!(
        compile_factory_economics(&doc, &mesh, &[], None)
            .batch_curve
            .len(),
        4
    );
}

#[test]
fn dsl_reports_bad_units_duplicates_and_preserves_original_lines() {
    for s in [
        "mold { min_draft: 2 }",
        "rf \"ant\" {keepout: 2 A}",
        "factory {quantities: [0]}",
        "controller {dt: 0 ms}",
        "circuit { bus_v: 1 V, bus_v: 2 V }",
        "must unit_cost <= 45 at 100",
        "mold {} mold {}",
        "optics \"cam\" {} optics \"cam\" {}",
        "factory { region: \"test\"",
    ] {
        let src = format!("parts 4\n{s}");
        assert!(parse_parts(&src, None).is_err(), "{s}");
        assert!(!parse_v4_declarations(&src).errors.is_empty(), "{s}");
    }
    let v =
        parse_v4_declarations("rf \"a,b\" {} rf \"b\" {} // rf \"c\" {}\nname = \"mold { junk }\"");
    assert_eq!(v.rf.len(), 2);
    assert!(v.mold.is_none());
}

#[test]
fn assembly_curves_and_exact_crossings() {
    for (sample, polymer, hardware) in [
        (sample_bearing_block_source(), "housing", 2.76),
        (sample_servo_bracket_source(), "nurbs_shroud", 4.52),
    ] {
        let doc = parse_parts(sample, None).unwrap();
        let mesh = build_scene(&doc).unwrap();
        let report = compile_factory_economics(&doc, &mesh, &DEFAULT_QUANTITIES, None);
        assert!(report.diagnostics.is_empty(), "{:?}", report.diagnostics);
        assert_eq!(report.batch_curve.len(), 5);
        assert!(
            report
                .batch_curve
                .windows(2)
                .all(|p| p[0].unit_cost_eur > p[1].unit_cost_eur)
        );
        for point in &report.batch_curve {
            assert!((point.bought_eur - hardware).abs() < 1e-5);
            assert!(point.total_nre_eur > 0.0 && point.lead_time_days > 0);
            let qty = point.qty;
            let part = point.parts.iter().find(|p| p.part == polymer).unwrap();
            if qty == 1 {
                assert_eq!(part.best_process, FabProcess::Fdm);
            }
            if qty >= 1000 {
                assert_eq!(part.best_process, FabProcess::InjectionMold, "{part:?}");
            }
            for p in &point.parts {
                assert_eq!(p.processes.len(), 8);
                for bid in &p.processes {
                    let unit = bid.nre_eur / f64::from(qty)
                        + bid.machine_eur
                        + bid.finishing_eur
                        + bid.scrap_eur
                        + bid.material_eur;
                    assert!((unit - bid.unit_cost_eur).abs() < 1e-8);
                    assert!(!bid.eligible || p.unit_cost_eur <= bid.unit_cost_eur);
                }
            }
        }
        assert!(!report.top_levers.is_empty());
        assert!(
            report
                .top_levers
                .iter()
                .all(|l| l.savings_eur_per_unit > 0.0 && l.action.contains('€'))
        );
        assert!(report.break_even_crossings.iter().any(|c| c.part == polymer
            && c.optimal
            && c.to == FabProcess::InjectionMold
            && c.qty <= 1000));
        for cross in report.break_even_crossings {
            let g = PartGeometry::from_mesh(
                mesh.parts.iter().find(|p| p.name == cross.part).unwrap(),
                &mesh,
            );
            let estimate = estimate_part_cost_all_processes(&g, cross.qty, None).unwrap();
            let bid = |process| {
                estimate
                    .processes
                    .iter()
                    .find(|r| r.process == process)
                    .unwrap()
            };
            for process in [cross.from, cross.to] {
                let b = bid(process);
                let price = b.recurring_eur + b.nre_eur / cross.exact_qty;
                assert!((price - cross.unit_cost_eur).abs() < 1e-7);
            }
            assert!(bid(cross.to).unit_cost_eur <= bid(cross.from).unit_cost_eur + 1e-8);
            if cross.qty > 1 {
                let prev = estimate_part_cost_all_processes(&g, cross.qty - 1, None).unwrap();
                let cost = |process| {
                    prev.processes
                        .iter()
                        .find(|b| b.process == process)
                        .unwrap()
                        .unit_cost_eur
                };
                assert!(cost(cross.to) >= cost(cross.from) - 1e-8);
            }
        }
    }
}

#[test]
fn offline_manifest_round_trip_and_rate_effects() {
    let cfg = parse_factory_toml(
        r#"
schema = "parts.factory/v1"
region = "BE"
provider = "offline"
quantities = [7, 42]
[vendor]
name = "Local #2"
transit_days = 4
[vendor.hourly_rates_eur]
cnc_3_axis = 52.0
fdm = 12.5
[diymapper_sku_eur]
"din912/m4x12" = 0.11
[quote]
assembly = "Bearing mount"
quantity = 42
abundance_route = "regional/eu"
"#,
    )
    .unwrap();
    assert_eq!(
        parse_factory_toml(&export_factory_manifest_toml(&cfg).unwrap()).unwrap(),
        cfg
    );
    for invalid in [
        "schema = 'v9'",
        "quantities = [0]",
        "[vendor]\nhours_per_day = nan",
        "[vendor.hourly_rates_eur]\nfdm = -1.0",
        "bogus = 1",
    ] {
        assert!(parse_factory_toml(invalid).is_err(), "{invalid}");
    }
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene(&doc).unwrap();
    let r = compile_factory_economics(&doc, &mesh, &[], Some(&cfg));
    assert_eq!(r.batch_curve.len(), 2);
    assert!((r.batch_curve[0].bought_eur - 2.62).abs() < 1e-5);
    let fdm = &r.batch_curve[0].parts[0].processes[0];
    assert!((fdm.machine_eur - fdm.cycle_minutes * 12.5 / 60.).abs() < 1e-9);
    assert!(fdm.lead_time_days >= 5);
}

#[test]
fn interactive_manual_uses_isometric_geometry_and_offline_checklists() {
    let source = format!(
        "{}\nroute wire \"power\" from battery.xt30 to pcb.vin, gauge: 16 AWG, min_bend: 12 mm, color: \"#e03131\"\n",
        sample_electronics_enclosure_source()
    );
    let mut doc = parse_parts(&source, None).unwrap();
    let mesh = build_scene(&doc).unwrap();
    doc.title = "<script>unsafe & title</script>".into();
    let manual = InteractiveManualReport::new(&doc, &mesh);
    assert_eq!(manual.steps.len(), mesh.parts.len());
    for (i, p) in mesh.parts.iter().enumerate() {
        assert_eq!(manual.steps[i].part, p.name);
        assert_eq!(manual.steps[i].number, i + 1);
    }
    assert_eq!(manual.wire_cut_list.len(), 1);
    assert!(manual.wire_cut_list[0].contains("16 AWG"));
    let html = generate_interactive_assembly_manual_html(&doc, &mesh);
    let md = generate_assembly_manual_md(&doc, &mesh);
    for text in [
        "2.5 mm hex key",
        "soldering iron",
        "torque driver 1.2 N·m",
        "din912/m3x10",
        "16 AWG",
        "battery.xt30",
        "pcb.vin",
        "Maintenance",
        "crimp guide",
        "&lt;script&gt;",
    ] {
        assert!(html.contains(text) && md.contains(text), "{text}");
    }
    for text in [
        "http://",
        "https://",
        "<script>unsafe",
        "<link ",
        "src=",
        "fetch(",
    ] {
        assert!(!html.contains(text), "{text}");
    }
    for text in [
        "<svg",
        "class=\"tone0\" d=\"M",
        "type=\"range\"",
        "<progress",
        "<table>",
        "BOM checklist",
        "type=\"checkbox\"",
        "addEventListener",
    ] {
        assert!(html.contains(text), "{text}");
    }
    assert_eq!(html.matches("id=\"step").count(), mesh.parts.len());
    assert_eq!(html.matches("class=\"piece\"").count(), mesh.parts.len());
    assert!(md.contains("- [ ]"));
}

#[test]
fn production_tooling_does_not_create_a_cost_cliff_and_pcb_is_distinct() {
    let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let mesh = build_scene(&doc).unwrap();
    let mut g = PartGeometry::from_mesh(&mesh.parts[0], &mesh);
    g.min_corner_r_mm = Some(1.0);
    g.bore_count = 1;
    let quote = |g: &PartGeometry, q| estimate_part_cost_all_processes(g, q, None).unwrap();
    let small = quote(&g, 1);
    assert!(small.levers.iter().any(|l| l.action.contains("35%")));
    assert!(small.levers.iter().any(|l| l.action.contains("reaming")));
    assert_eq!(small.processes.last().unwrap().nre_eur, 2800.);
    let large = quote(&g, 1_000_000);
    assert_eq!(large.nre_eur, 14500.);
    assert!(large.unit_cost_eur < quote(&g, 10_000).unit_cost_eur);
    assert!(estimate_part_cost_all_processes(&g, 0, None).is_err());
    assert!(
        compile_factory_economics(&doc, &mesh, &[0], None)
            .batch_curve
            .is_empty()
    );
    g.is_pcb = true;
    assert_eq!(quote(&g, 1).best_process, FabProcess::Pcba);
    assert_eq!(quote(&g, 1).nre_eur, 120.);
}
