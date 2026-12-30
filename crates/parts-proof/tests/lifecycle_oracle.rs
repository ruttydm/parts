#![forbid(unsafe_code)]

use parts_geom::{Aabb, PartInstance, PartKind, SceneMesh, Vec3};
use parts_lang::{
    PartDoc, build_scene, parse_parts, sample_actuator_pod_source, sample_bearing_block_source,
    sample_servo_bracket_source,
};
use parts_proof::{DiagnosticCode, lifecycle::*};

fn sample(source: &str) -> (PartDoc, SceneMesh) {
    let doc = parse_parts(source, None).unwrap();
    let mesh = build_scene(&doc).unwrap();
    (doc, mesh)
}

fn block(name: &str, min: [f32; 3], max: [f32; 3]) -> PartInstance {
    PartInstance {
        name: name.into(),
        label: name.into(),
        material: "Carbon steel".into(),
        kind: PartKind::Printed,
        bounds: Aabb {
            min: Vec3::new(min[0], min[1], min[2]),
            max: Vec3::new(max[0], max[1], max[2]),
        },
        part_id: 0,
        color: [0.; 3],
        explode_dir: Vec3::ZERO,
        mass_g: 1000.,
        volume_mm3: 0.,
        watertight: true,
        visible: true,
    }
}

fn scene(mut parts: Vec<PartInstance>) -> SceneMesh {
    for (i, p) in parts.iter_mut().enumerate() {
        p.part_id = i as u32;
    }
    SceneMesh {
        parts,
        ..Default::default()
    }
}

#[test]
fn battery_behind_bolts_or_two_bonded_barriers() {
    // Five fixed chassis faces leave only +Z open.
    let mut parts = vec![
        block("battery", [-10., -10., 0.], [10., 10., 10.]),
        block("left", [-25., -25., -1.], [-21., 25., 19.]),
        block("right", [21., -25., -1.], [25., 25., 19.]),
        block("front", [-21., -25., -1.], [21., -21., 19.]),
        block("back", [-21., 21., -1.], [21., 25., 19.]),
        block("floor", [-21., -21., -1.], [21., 21., 0.]),
        block("lid", [-20., -20., 11.], [20., 20., 14.]),
    ];
    let mut spec = RepairSpec {
        fixed_parts: parts[1..6].iter().map(|p| p.name.clone()).collect(),
        ..Default::default()
    };
    let mut bolted = parts.clone();
    for (i, (x, y)) in [(15., 15.), (15., -15.), (-15., 15.), (-15., -15.)]
        .into_iter()
        .enumerate()
    {
        let mut bolt = block(
            &format!("bolt_{i}"),
            [x - 1., y - 1., 8.],
            [x + 1., y + 1., 16.],
        );
        bolt.kind = PartKind::Bought {
            sku: "din912/m3x10".into(),
        };
        bolted.push(bolt);
    }
    let doc = parse_parts(
        "parts 1\nbuy screws = \"din912/m3x10\" x 4 @ 0.12 \"M3 SHCS\"\n",
        None,
    )
    .unwrap();
    let easy = analyze_repairability(&doc, &scene(bolted), &spec);
    assert!(easy.passed && easy.score >= 7.5, "{easy:?}");
    assert_eq!(easy.total_screws, 4);
    assert_eq!(easy.tools, ["Hex 2.5 mm"]);
    assert_eq!(easy.steps.len(), 6);
    assert_eq!(easy.steps[4].part, "lid");
    assert_eq!(easy.steps[4].prerequisites.len(), 4);
    assert_eq!(easy.steps[5].direction, Some(Direction::PosZ));
    assert_eq!(
        easy.spare_parts
            .iter()
            .find(|p| p.sku.as_deref() == Some("din912/m3x10"))
            .unwrap()
            .qty,
        4
    );
    assert_eq!(easy.paths.iter().filter(|p| p.part == "battery").count(), 6);
    parts.push(block("cover", [-20., -20., 15.], [20., 20., 18.]));
    for name in ["lid", "cover"] {
        spec.attachments
            .insert(name.into(), Attachment::AdhesiveGlue);
    }
    let hard = analyze_repairability(&PartDoc::default(), &scene(parts), &spec);
    assert_eq!(
        hard.steps
            .iter()
            .map(|s| s.part.as_str())
            .collect::<Vec<_>>(),
        ["cover", "lid", "battery"]
    );
    assert!(hard.disassembly_depth > easy.disassembly_depth);
    assert!(hard.total_seconds > easy.total_seconds);
    assert_eq!(hard.tools, ["Heat gun"]);
    assert!(!hard.passed && hard.score < 6.);
    assert!(
        hard.diagnostics
            .iter()
            .any(|d| d.code == DiagnosticCode::RepairScore && d.code.as_str() == "#REPAIR_SCORE!")
    );
    println!(
        "bolts vs glue: {} vs {} s, depth {} vs {}, scores {} vs {}",
        easy.total_seconds,
        hard.total_seconds,
        easy.disassembly_depth,
        hard.disassembly_depth,
        easy.score,
        hard.score
    );
}

#[test]
fn recycled_bracket() {
    let (doc, mesh) = sample(sample_servo_bracket_source());
    let primary = analyze_carbon_lca(&doc, &mesh, &LcaSpec::default());
    let recycled = analyze_carbon_lca(
        &doc,
        &mesh,
        &LcaSpec {
            recycled_aluminum_fraction: 0.8,
            ..Default::default()
        },
    );
    for r in [&primary, &recycled] {
        assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
        assert!((r.rows.iter().map(|row| row.kg_co2e).sum::<f64>() - r.total_kg_co2e).abs() < 1e-5);
        assert_eq!(r.rows.len(), mesh.parts.len());
    }
    assert!(recycled.total_kg_co2e < 0.60 * primary.total_kg_co2e);
    assert_eq!(primary.hotspot.as_deref(), Some("cnc_base"));
    assert!(
        primary
            .reduction_lever
            .as_ref()
            .unwrap()
            .contains("recycled")
    );
    println!(
        "bracket primary {} recycled {} reduction {}% {:?}",
        primary.total_kg_co2e,
        recycled.total_kg_co2e,
        100. * (1. - recycled.total_kg_co2e / primary.total_kg_co2e),
        primary.reduction_lever
    );
}

#[test]
fn freight_per_kg_km() {
    let mesh = scene(vec![block("plate", [0.; 3], [100., 100., 12.74])]);
    let freight = |mode| {
        analyze_carbon_lca(
            &PartDoc::default(),
            &mesh,
            &LcaSpec {
                freight: vec![FreightLeg {
                    mode,
                    distance_km: 10_000.,
                }],
                ..Default::default()
            },
        )
        .transport_kg_co2e
    };
    let ocean = freight(FreightMode::Ocean);
    let air = freight(FreightMode::Air);
    assert!(ocean > 0. && air > 20. * ocean);
    println!(
        "1 kg over 10000 km: ocean {ocean} air {air} ratio {}",
        air / ocean
    );
}

#[test]
fn real_assemblies() {
    for src in [sample_bearing_block_source(), sample_actuator_pod_source()] {
        let (doc, mesh) = sample(src);
        let repair = analyze_repairability(&doc, &mesh, &RepairSpec::default());
        let carbon = analyze_carbon_lca(&doc, &mesh, &LcaSpec::default());
        assert!(
            !repair.steps.is_empty() && !repair.spare_parts.is_empty(),
            "{:?}",
            repair.diagnostics
        );
        assert!(carbon.total_kg_co2e > 0. && carbon.hotspot.is_some());
        assert!(carbon.diagnostics.is_empty(), "{:?}", carbon.diagnostics);
        assert!(carbon.rows.iter().all(|r| r.kg_co2e > 0.));
        println!(
            "{}: steps {:?}, score {}, {} s, kit {:?}, kg CO2e {}, hotspot {:?}, diagnostics {:?}",
            doc.title,
            repair.steps.iter().map(|s| &s.part).collect::<Vec<_>>(),
            repair.score,
            repair.total_seconds,
            repair.spare_parts,
            carbon.total_kg_co2e,
            carbon.hotspot,
            carbon.diagnostics
        );
    }
}

#[test]
fn shared_hardware_fastest_route_and_unreachable_target() {
    // Both targets can exit through either the bonded floor or the common
    // top panel. Two unplaced M4s are an explicit prerequisite of the panel.
    let doc = parse_parts(
        "parts 1\nbuy screws = \"din912/m4x12\" x 2 @ 0.18 \"M4 SHCS\"\n",
        None,
    )
    .unwrap();
    let mesh = scene(vec![
        block("cell_a", [-8., -4., 0.], [-1., 4., 5.]),
        block("cell_b", [1., -4., 0.], [8., 4., 5.]),
        block("panel", [-10., -5., 6.], [10., 5., 8.]),
        block("bottom_cover", [-10., -5., -2.], [10., 5., 0.]),
        block("left", [-15., -10., -2.], [-11., 10., 10.]),
        block("right", [11., -10., -2.], [15., 10., 10.]),
        block("front", [-11., -10., -2.], [11., -6., 10.]),
        block("back", [-11., 6., -2.], [11., 10., 10.]),
    ]);
    let mut spec = RepairSpec {
        targets: vec!["cell_a".into(), "cell_b".into()],
        fixed_parts: mesh.parts[4..].iter().map(|p| p.name.clone()).collect(),
        fastens: [("screws".into(), "panel".into())].into(),
        attachments: [("bottom_cover".into(), Attachment::AdhesiveGlue)].into(),
        ..Default::default()
    };
    let report = analyze_repairability(&doc, &mesh, &spec);
    assert_eq!(report.total_seconds, 31);
    assert_eq!(report.total_screws, 2);
    assert_eq!(report.tools, ["Hex 3.0 mm"]);
    assert_eq!(report.steps.len(), 4);
    assert_eq!(report.steps[0].qty, 2);
    assert_eq!(report.steps[1].part, "panel");
    assert!(report.steps.iter().all(|s| !s.destructive));
    let carbon = analyze_carbon_lca(&doc, &mesh, &LcaSpec::default());
    let row = carbon.rows.last().unwrap();
    assert_eq!(row.qty, 2);
    assert!(row.mass_kg > 0. && row.kg_co2e > 0.);
    spec.fixed_parts
        .extend(["panel".into(), "bottom_cover".into()]);
    let blocked = analyze_repairability(&doc, &mesh, &spec);
    assert!(!blocked.passed && blocked.steps.is_empty());
    assert_eq!(blocked.diagnostics[0].code, DiagnosticCode::Retain);
}

#[test]
fn non_mass_factors_measured_print_energy_and_missing_capacity() {
    let doc = PartDoc::default();
    let mut pcb = block("pcb", [0.; 3], [1.6, 100., 50.]);
    pcb.material = "FR-4".into();
    let mut cell = block("cell", [0.; 3], [20., 30., 50.]);
    cell.material = "Li-ion NMC".into();
    let mut print = block("print", [0.; 3], [30., 40., 50.]);
    print.material = "PA12-CF".into();
    let mesh = scene(vec![pcb, cell, print]);
    let mut spec = LcaSpec {
        grid: Grid::CoalHeavy,
        ..Default::default()
    };
    let incomplete = analyze_carbon_lca(&doc, &mesh, &spec);
    assert_eq!(incomplete.diagnostics[0].code, DiagnosticCode::Unit);
    assert_eq!(incomplete.rows[1].kg_co2e, 0.);
    spec.parts.insert(
        "cell".into(),
        LcaPartInput {
            capacity_kwh: Some(0.1),
            ..Default::default()
        },
    );
    spec.parts.insert(
        "print".into(),
        LcaPartInput {
            electricity_kwh: Some(2.),
            process: Some(Process::Sls),
            ..Default::default()
        },
    );
    let report = analyze_carbon_lca(&doc, &mesh, &spec);
    assert!(report.diagnostics.is_empty());
    assert_eq!(report.rows[0].units, 50.);
    assert_eq!(report.rows[0].kg_co2e, 3.25);
    assert_eq!(report.rows[1].kg_co2e, 7.5);
    assert_eq!(report.rows[2].energy_kg_co2e, 1.4);
    assert_eq!(report.rows[2].material_kg_co2e, 11.5);
    assert!((report.total_kg_co2e - 23.65).abs() < 1e-8);
}
