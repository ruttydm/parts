#![forbid(unsafe_code)]
use parts_geom::{self as geom, FeatureKind};
use parts_lang::*;
use std::fs;

#[test]
fn round_trip_step() {
    for name in ["bearing-block", "servo-bracket"] {
        let path = std::env::temp_dir().join(format!("v30-{}-{name}.step", std::process::id()));
        let src = fs::read_to_string(format!("../../samples/{name}.parts")).unwrap();
        let doc = parse_parts(&src, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
        if name == "servo-bracket" {
            let (s, n, p, c) = geom::build_servo_bracket_ap242(&servo_bracket_params_from_map(
                &doc.current_params(),
            ));
            geom::export_ap242_step(&s, &n, &p, &c, &path).unwrap();
        } else {
            geom::export_scene_step(&mesh, &path).unwrap();
        }
        let imported = geom::load_universal_step_bytes(&fs::read(&path).unwrap(), name).unwrap();
        let report = geom::inspect_step_features(&imported);
        let result = decompile_step_file(&path, &DecompileOptions::default()).unwrap();
        assert!(result.source.contains("param mount_hole_d = 4.5 mm"));
        assert!(result.source.contains("must wall_around(body."));
        assert!(result.source.contains(&path.display().to_string()));
        assert_eq!(result.recognized_features, report.features.len());
        let rebuilt_doc = parse_parts(&result.source, None).unwrap();
        assert!(rebuilt_doc.unit_errors.is_empty() && rebuilt_doc.ref_errors.is_empty());
        let rebuilt = build_scene(&rebuilt_doc).unwrap();
        assert!(rebuilt.watertight);
        for (a, b) in mesh
            .bounds
            .size()
            .to_array()
            .iter()
            .zip(rebuilt.bounds.size().to_array())
        {
            assert!((a - b).abs() / a < 0.02);
        }
        assert!(report.bores >= 3);
        let rebuilt_features = geom::inspect_step_features(&rebuilt);
        let rough = decompile_step_features(&report, &DecompileOptions::default());
        let estimated = build_scene(&parse_parts(&rough.source, None).unwrap()).unwrap();
        assert!(estimated.watertight, "{}", rough.source);
        assert!(
            rough
                .warnings
                .iter()
                .any(|w| w.contains("bounds estimated"))
        );
        assert!(result.source.contains("must fit(sleeve_"));
        if name == "servo-bracket" {
            assert!(result.source.contains(" = pocket("));
        }
        for f in report.features.iter().filter(|f| {
            matches!(
                f.kind,
                FeatureKind::ThroughBore | FeatureKind::BlindBore | FeatureKind::Counterbore
            )
        }) {
            let d = f.diameter_mm.unwrap();
            assert!(
                rebuilt_features.features.iter().any(|g| matches!(
                    g.kind,
                    FeatureKind::ThroughBore | FeatureKind::BlindBore | FeatureKind::Counterbore
                ) && g.axis.dot(f.axis).abs() > 0.999
                    && g.centroid.sub(f.centroid).cross(f.axis).len() < 0.1
                    && g.diameter_mm.is_some_and(|n| (n - d).abs() < 0.001)),
                "missing {d}"
            );
        }
        fs::remove_file(path).unwrap();
    }
}

#[test]
fn standard_hardware() {
    assert_eq!(list_std_parts().len(), 13);
    for name in stdlib::STD_NAMES {
        let (s, spec) = resolve_std_part(name, &Default::default()).unwrap();
        let top = s.validate_topology();
        let mesh = s.tessellate(0.03);
        assert!(
            top.valid && top.watertight && mesh.watertight,
            "{name}: {:?}",
            top.errors
        );
        assert!(top.volume_mm3 > 0. && spec.mass_g > 0. && spec.unit_cost_eur > 0.);
        assert!((mesh.total_mass_g - spec.mass_g).abs() < 0.001, "{name}");
        assert_eq!(
            mesh.parts[0].kind,
            geom::PartKind::Bought {
                sku: spec.sku.clone()
            }
        );
        assert!(spec.frames.iter().any(|f| f.name == "origin"));
        assert!(spec.frames.iter().any(|f| f.name == "axis"));
        let size = s.bounds().size().to_array();
        let expected = match name {
            "std/nema17" => {
                assert_eq!(spec.dimensions["mount_pitch_mm"], 31.);
                assert_eq!(
                    spec.frames
                        .iter()
                        .filter(|f| f.diameter_mm == Some(3.))
                        .count(),
                    4
                );
                assert!(mesh.faces.iter().any(|f| f.diameter_mm() == Some(5.)));
                [42.3, 42.3, 64.]
            }
            "std/nema23" => [57.2, 57.2, 77.],
            "std/mgn12h" => [27., 150., 13.],
            "std/2020-extrusion" => [20., 20., 100.],
            "std/608-2rs" => [22., 22., 7.],
            "std/6804-2rs" => [32., 32., 7.],
            "std/heatset-m3" => {
                assert_eq!(spec.dimensions["pilot_bore_mm"], 4.);
                [4.6, 4.6, 5.7]
            }
            "std/heatset-m4" => {
                assert_eq!(spec.dimensions["pilot_bore_mm"], 5.6);
                [6.3, 6.3, 8.1]
            }
            "std/usb-c" => {
                assert!(spec.clearance_envelope.unwrap().min.z >= s.bounds().max.z);
                [9., 3.26, 7.5]
            }
            "std/gt2-pulley" => {
                assert_eq!(spec.dimensions["teeth"], 20.);
                [16., 16., 16.]
            }
            "std/xt30" | "std/xt60" => {
                assert!(spec.frames.iter().any(|f| f.name == "negative"));
                size
            }
            _ => [5.5, 5.5, 15.],
        };
        for (a, b) in size.into_iter().zip(expected) {
            assert!((a - b).abs() < 0.001, "{name}");
        }
    }
    let (rail, _) =
        resolve_std_part("std/mgn12h", &[("rail_length_mm".into(), 230.)].into()).unwrap();
    assert_eq!(rail.bounds().size().y, 230.);
    for size in [2., 2.5, 3., 4., 5., 6., 8.] {
        let (s, _) = resolve_std_part(
            "std/din912",
            &[("size".into(), size), ("length_mm".into(), 18.)].into(),
        )
        .unwrap();
        assert!(s.validate_topology().valid);
        assert!((s.bounds().size().z - 18. - size).abs() < 0.001);
    }
    for size in [1., 7., f32::NAN] {
        assert!(resolve_std_part("std/din912", &[("size".into(), size)].into()).is_err());
    }
}

#[test]
fn declarations() {
    let source = r##"parts 3
part "Module"
param l = 40 mm
use "std/nema17" as motor, length: l, at: (0, 0, 10)
board "controller.kicad_pcb" as pcb, at: (0, 0, 5), heat: 8 W, auto_cutouts: true
route wire "power" from battery.xt30 to pcb.vin, gauge: 16 AWG, min_bend: 12 mm, color: "#e03131"
lattice gyroid in cover, cell: 8 mm, density: 0.15..0.55, stress_graded: true, skin: 1.2 mm
sketch "arm_profile" {
    point a = (0 mm, 0 mm)
    point b = (5 mm, 0 mm)
    line ab = (a,b)
    circle c = (a, 2 mm)
    arc d = (a,b,90 deg)
    tangent(ab,c); concentric(c,d); parallel(ab,ab); perpendicular(ab,ab)
    equal(c,d); symmetric(a,b,ab); distance(a,b,5 mm)
    radius(c,2 mm); angle(ab,ab,90 deg)
}
cam { post: grbl, stock_margin: 2 mm, vise_jaw: 8 mm }
must keep bend_radius above 12 mm
must keep creepage above 2.5 mm
must pass cam
must avoid gouge
part cover { box(50 mm, 50 mm, 5 mm) }
"##;
    let doc = parse_parts(source, None).unwrap();
    assert!(doc.unit_errors.is_empty() && doc.ref_errors.is_empty());
    assert_eq!(doc.bought.len(), 1);
    assert_eq!(doc.face_source_lines["motor.mounts[0]"], 4);
    assert_eq!(doc.boards[0].heat_w, 8.);
    assert_eq!(doc.boards[0].at_mm, [0., 0., 5.]);
    assert!(doc.boards[0].auto_cutouts);
    assert_eq!(doc.wires[0].color, "#e03131");
    assert_eq!(doc.wires[0].gauge_awg, 16);
    assert_eq!(doc.lattices[0].density_max, 0.55);
    assert_eq!(doc.sketches[0].entities.len(), 5);
    assert_eq!(doc.sketches[0].constraints.len(), 9);
    assert_eq!(doc.cam_setup.as_ref().unwrap().post, "grbl");
    assert_eq!(doc.must_rules.len(), 4);
    let mesh = build_scene(&doc).unwrap();
    assert!(
        mesh.parts.len() >= 4,
        "expected motor + PCB parts + wire tube + TPMS cover, got {} parts",
        mesh.parts.len()
    );
    assert!(mesh.watertight);
    assert!(mesh.face_by_path("pcb.top").is_some());
    assert!(mesh.face_by_path("pcb.soc").is_some());
    assert!(mesh.face_by_path("pcb.vin").is_some());
    assert!(mesh.face_by_path("cover.tpms").is_some());
    assert!(mesh.face_by_path("wire.power.sheath").is_some());
    let m = mesh.parts.iter().find(|p| p.name == "motor").unwrap();
    assert!(matches!(m.kind, geom::PartKind::Bought { .. }));
    assert_eq!(m.bounds.min.z, 10.);
    assert_eq!(m.mass_g, 280.);
    assert!(mesh.face_by_path("motor.mounts[0]").is_some());
    let rebuilt = build_scene_for_doc(&doc, &[("l".into(), 50.)].into(), 0.).unwrap();
    assert_eq!(rebuilt.bounds.max.z, 84.);
    for invalid in [
        "must keep creepage above 4 N",
        "must keep bend_radius above 5",
    ] {
        let doc = parse_parts(&format!("parts 3\n{invalid}"), None).unwrap();
        assert!(!doc.unit_errors.is_empty());
    }
    for bad in [
        "heat: 8 mm",
        "min_bend: 2 deg",
        "density: 0.9..0.1",
        "post: invalid",
    ] {
        let key = bad.split_once(':').unwrap().0;
        let old = source
            .split_once(&format!("{key}: "))
            .unwrap()
            .1
            .split(',')
            .next()
            .unwrap();
        assert!(parse_parts(&source.replace(&format!("{key}: {old}"), bad), None).is_err());
    }
}

#[test]
fn project() {
    let dir = std::env::temp_dir().join(format!("v30-project-{}", std::process::id()));
    fs::create_dir_all(dir.join("packs/diymapper")).unwrap();
    let pack_path = dir.join("packs/diymapper/core@1.0.pack.toml");
    let manifest = r#"[pack]
name = "diymapper/core"
version = "1.0"
[[items]]
name = "bolt"
sku = "custom/bolt"
model = "std/din912"
unit_cost_eur = 0.35
"#;
    let pack = parse_pack_toml(manifest).unwrap();
    assert_eq!(pack.items[0].sku, "custom/bolt");
    fs::write(&pack_path, manifest).unwrap();
    fs::write(
        dir.join("parts.lock"),
        format!(
            "schema = \"parts.lock/v1\"\n[packs]\n\"diymapper/core@1.0\" = \"{}\"",
            pack.content_fnv64
        ),
    )
    .unwrap();
    let root = dir.join("main.parts");
    let sub = dir.join("sub.parts");
    let source = r#"parts 3
use pack "diymapper/core@1.0"
use "diymapper/core/bolt" as bolt, size: M2.5, length: 10 mm
use "./sub.parts" as arm, width: 15 mm, at: (0,0,20), rotate: (0,0,90)
use "./sub.parts" as other, at: (0,0,50)
"#;
    fs::write(&root, source).unwrap();
    fs::write(
        &sub,
        "parts 3\nparam width = 10 mm\npart bar { box(width, 5 mm, 4 mm) }",
    )
    .unwrap();
    let doc = parse_parts(source, Some(&root)).unwrap();
    let project = resolve_project_imports(&root, &doc).unwrap();
    assert_eq!(project.doc.current_params()["arm.width"], 15.);
    assert_eq!(project.doc.current_params()["other.width"], 10.);
    assert_eq!(project.doc.bought[0].unit_cost_eur, 0.35);
    assert!(project.doc.face_source_lines.contains_key("arm.bar.top"));
    let mut cache = DagCache::new();
    let (initial, _) = build_scene_incremental(&doc, &Default::default(), 0., &mut cache).unwrap();
    assert_eq!(initial.parts.len(), 3);
    let mesh = build_scene_from_path(&root).unwrap();
    assert!(mesh.watertight);
    assert_eq!(mesh.parts.len(), 3);
    assert_eq!(mesh.face_by_path("arm.bar.top").unwrap().centroid.z, 24.);
    assert!(
        (mesh
            .parts
            .iter()
            .find(|p| p.name == "arm.bar")
            .unwrap()
            .bounds
            .size()
            .y
            - 15.)
            .abs()
            < 1e-4
    );
    fs::write(
        &sub,
        "parts 3\nparam width = 1 cm\npart bar { box(width, 5 mm, 4 mm) }",
    )
    .unwrap();
    let rebound = resolve_project_imports(&root, &doc).unwrap();
    assert_eq!(rebound.doc.current_params()["arm.width"], 1.5);
    assert_eq!(rebound.doc.current_params()["other.width"], 1.);
    fs::write(
        &sub,
        "parts 3\nparam width = 3 mm\npart bar { box(width, 5 mm, 8 mm) }",
    )
    .unwrap();
    let (changed, _) = build_scene_incremental(&doc, &Default::default(), 0., &mut cache).unwrap();
    assert_eq!(changed.face_by_path("arm.bar.top").unwrap().centroid.z, 28.);
    fs::write(&sub, "parts 3\nparam width = 90 deg").unwrap();
    assert!(build_scene(&doc).unwrap_err().contains("#UNIT!"));
    fs::write(&pack_path, format!("{manifest}# changed")).unwrap();
    assert!(build_scene(&doc).unwrap_err().contains("#STALE!"));
    fs::write(&pack_path, manifest).unwrap();
    fs::write(
        &sub,
        "parts 3\nparam width = 10 mm\nuse \"./main.parts\" as recur",
    )
    .unwrap();
    assert!(build_scene(&doc).unwrap_err().contains("#CYCLE!"));
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn editable_features_and_corner_fillets() {
    let path = std::env::temp_dir().join(format!("v30-machining-{}.step", std::process::id()));
    let plate = geom::extrude(&geom::Profile2D::rounded_rect(64., 40., 3.), 12., "blank").unwrap();
    let mut cb = geom::BoreSpec::through("socket", [-16., 0.], 4.5);
    cb.counterbore = Some((8., 3.));
    let plate = geom::add_bore(&plate, cb).unwrap();
    let plate = geom::add_bore(&plate, geom::BoreSpec::blind("tap", [16., 0.], 3., 7.)).unwrap();
    geom::export_brep_step(&[plate], &path).unwrap();
    let result = decompile_step_file(
        &path,
        &DecompileOptions {
            title: Some("Fixture".into()),
            material: Some("Aluminium".into()),
            ..Default::default()
        },
    )
    .unwrap();
    fs::remove_file(path).unwrap();
    for token in [
        "fillet(corner_radius)",
        "param blind_depth",
        "counterbore: (counterbore_d, counterbore_depth)",
    ] {
        assert!(
            result.source.contains(token),
            "missing {token} in {}",
            result.source
        );
    }
    let doc = parse_parts(&result.source, None).unwrap();
    assert_eq!(doc.title, "Fixture");
    assert_eq!(doc.material, "Aluminium");
    let mesh = build_scene_for_doc(&doc, &[("width".to_string(), 70.)].into(), 0.).unwrap();
    assert!(mesh.watertight);
    assert!((mesh.bounds.size().x - 70.).abs() < 0.01);

    let solid = geom::box_solid(40., 40., 8., "mount").unwrap();
    let solid = geom::add_boss(&solid, "post", [5., 5.], 6., 0., 4.).unwrap();
    let features = geom::inspect_step_features(&solid.tessellate(0.03));
    let result = decompile_step_features(
        &features,
        &DecompileOptions {
            bounds: Some(solid.bounds()),
            ..Default::default()
        },
    );
    assert!(result.source.contains("= boss("), "{}", result.source);
    let mesh = build_scene(&parse_parts(&result.source, None).unwrap()).unwrap();
    assert!(mesh.watertight);
    assert!((mesh.bounds.size().z - 12.).abs() < 0.001);
}

#[test]
fn v30_wave2a_full_mechatronic_assembly_ecad_harness_tpms_and_sketches() {
    let source = r##"parts 3
part "FOC Actuator Module"
param wall = 3.0 mm

part lattice_core {
    material "PETG-CF"
    box(36 mm, 28 mm, 14 mm) |> translate(0 mm, -48 mm, 0 mm)
}

use "std/nema17" as motor, at: (46 mm, 0 mm, 0 mm)
board "foc-controller.kicad_pcb" as ctrl, at: (-24 mm, 0 mm, 4 mm), heat: 6.2 W, auto_cutouts: true
route wire "pwr_48v" from ctrl.vin to battery.xt30, gauge: 16 AWG, min_bend: 10 mm, color: "#e03131"
route wire "can_bus" from ctrl.jst to motor.rear, gauge: 22 AWG, min_bend: 6 mm, color: "#3b82f6"
lattice gyroid in lattice_core, cell: 8 mm, density: 0.18..0.52, stress_graded: true, skin: 1.2 mm

sketch "mounting_plate" {
    point p0 = (0 mm, 0 mm)
    point p1 = (42 mm, 2 mm)
    point p2 = (40 mm, 26 mm)
    point p3 = (-2 mm, 24 mm)
    line bottom = (p0, p1)
    line right = (p1, p2)
    line top = (p2, p3)
    line left = (p3, p0)
    fixed(p0, 0 mm, 0 mm)
    horizontal(p0, p1)
    vertical(p1, p2)
    horizontal(p2, p3)
    vertical(p3, p0)
    distance(p0, p1, 40 mm)
    distance(p1, p2, 24 mm)
}
"##;

    let doc = parse_parts(source, None).expect("parse v3.0 full mechatronic assembly");
    assert!(
        doc.unit_errors.is_empty(),
        "unit errors: {:?}",
        doc.unit_errors
    );
    assert!(
        doc.ref_errors.is_empty(),
        "ref errors: {:?}",
        doc.ref_errors
    );

    // 1. load_doc_boards resolves built-in FOC controller cleanly with exact thermal/port/pad data
    let boards = load_doc_boards(&doc, None);
    assert_eq!(boards.len(), 1);
    let (alias, board, origin) = &boards[0];
    assert_eq!(alias, "ctrl");
    assert_eq!(*origin, geom::Vec3::new(-24.0, 0.0, 4.0));
    assert_eq!(board.mounting_holes.len(), 4);
    assert!(board.thermal_sources.len() >= 2);
    assert!(board.ports.len() >= 3);

    // 2. build_scene merges rigid motor, aliased KiCad PCB, watertight TPMS lattice, and swept wires
    let t0 = std::time::Instant::now();
    let mesh = build_scene(&doc).expect("build rich v3.0 scene");
    let elapsed_ms = t0.elapsed().as_secs_f32() * 1000.0;
    assert!(
        mesh.watertight,
        "full v3.0 assembly (PCB + NEMA17 + TPMS lattice + swept wires) must be watertight"
    );
    assert!(
        mesh.parts.len() >= 6,
        "expected multi-part scene with PCB, motor, TPMS lattice, and 2 wire tubes, got {}",
        mesh.parts.len()
    );

    // Aliased KiCad PCB semantic faces
    for face in [
        "ctrl.top",
        "ctrl.bottom",
        "ctrl.soc",
        "ctrl.usb_c",
        "ctrl.vin",
        "ctrl.jst",
        "ctrl.mount[0]",
        "ctrl.mount[3]",
    ] {
        assert!(
            mesh.face_by_path(face).is_some(),
            "missing aliased PCB semantic face `{face}`"
        );
    }

    // Standard NEMA17 motor
    assert!(mesh.parts.iter().any(|p| p.name == "motor"));
    assert!(mesh.face_by_path("motor.mounts[0]").is_some());

    // Stress-graded watertight TPMS lattice (printed!)
    let lat_part = mesh
        .parts
        .iter()
        .find(|p| p.name == "lattice_core")
        .expect("missing TPMS lattice part");
    assert_eq!(lat_part.kind, geom::PartKind::Printed);
    assert!(lat_part.watertight);
    assert!(mesh.face_by_path("lattice_core.tpms").is_some());

    // Swept 3D wire tubes
    assert!(mesh.parts.iter().any(|p| p.name == "wire_pwr_48v"));
    assert!(mesh.parts.iter().any(|p| p.name == "wire_can_bus"));
    assert!(mesh.face_by_path("wire.pwr_48v.sheath").is_some());
    assert!(mesh.face_by_path("wire.can_bus.sheath").is_some());

    // 3. evaluate_doc_harness returns exact cut-list BOM & passes obstacle/bend checks
    let harness = evaluate_doc_harness(&doc, &mesh).expect("harness report");
    assert_eq!(harness.wires.len(), 2);
    assert_eq!(harness.bom.len(), 2);
    assert!(harness.total_length_mm > 30.0);
    assert!(harness.total_mass_g > 0.0);
    assert!(
        harness.all_ok,
        "routed wires should pass bend & clearance: {:?}",
        harness
            .wires
            .iter()
            .map(|w| (&w.spec.name, w.bend_ok, w.clearance_ok, &w.diagnostic))
            .collect::<Vec<_>>()
    );

    // 4. evaluate_doc_sketches solves the 40x24 mm constrained rectangle to 0 free DOF + Profile2D
    let sketches = evaluate_doc_sketches(&doc);
    assert_eq!(sketches.len(), 1);
    let (sk_name, sk_report, sk_profile) = &sketches[0];
    assert_eq!(sk_name, "mounting_plate");
    assert_eq!(
        sk_report.status,
        geom::SketchStatus::FullyConstrained,
        "expected FullyConstrained rectangle, got {:?} ({:?})",
        sk_report.status,
        sk_report.diagnostic
    );
    let profile = sk_profile
        .as_ref()
        .expect("closed rectangle must yield Profile2D");
    assert!(
        (profile.outer.signed_area().abs() - 960.0).abs() < 2.0,
        "expected 40x24 = 960 mm² profile area, got {}",
        profile.outer.signed_area().abs()
    );
    eprintln!(
        "v3.0 Wave 2A assembly built in {elapsed_ms:.1} ms: {} parts, {} tris, {:.1} mm harness",
        mesh.parts.len(),
        mesh.indices.len() / 3,
        harness.total_length_mm
    );
}
