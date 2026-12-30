#![forbid(unsafe_code)]

use parts_geom::{BRepAssembly, BRepSolid, SceneMesh, Vec3, ops};
use parts_lang::{
    JointDecl, PartDoc, build_scene_for_doc, parse_parts, sample_actuator_pod_source,
};
use parts_proof::{CheckItem, DiagnosticCode as Code, Severity, comply::*, env_audit::*};

fn scene(solids: &[BRepSolid]) -> SceneMesh {
    BRepAssembly::to_scene_mesh("fixture", solids, 0.02)
}

fn block(name: &str, material: &str, size: [f32; 3], offset: [f32; 3]) -> BRepSolid {
    let [x, y, z] = size;
    let [a, b, c] = offset;
    let mut solid = ops::translate(&ops::box_solid(x, y, z, name).unwrap(), a, b, c);
    solid.material = material.into();
    solid
}

fn failed(checks: &[CheckItem], code: Code) -> bool {
    checks
        .iter()
        .any(|c| c.code == code && c.severity == Severity::Fail)
}

fn vent(width: f32, shield: bool) -> SceneMesh {
    let mut solids = vec![
        block("left", "PETG", [20., 60., 2.], [-10. - width / 2., 0., 0.]),
        block("right", "PETG", [20., 60., 2.], [10. + width / 2., 0., 0.]),
        block("pad", "Copper", [4., 4., 1.], [0., 0., 40.]),
    ];
    if shield {
        solids.push(block("shield", "PETG", [60., 60., 2.], [0., 0., 15.]));
    }
    scene(&solids)
}

fn probe_spec(width: f32) -> ComplianceSpec {
    ComplianceSpec {
        apertures: vec![Aperture {
            center_mm: Vec3::ZERO,
            inward: Vec3::Z,
            width_axis: Vec3::X,
            width_mm: width,
            height_mm: 60.,
        }],
        hazards: vec![Hazard {
            part: "pad".into(),
            point_mm: Vec3::new(0., 0., 40.),
            kind: HazardKind::LivePad { volts: 240. },
        }],
        ..Default::default()
    }
}

#[test]
fn finger_probe_slot_and_shield() {
    let check = |w, shield| audit_compliance(&PartDoc::default(), &vent(w, shield), &probe_spec(w));
    let report = check(14., false);
    assert!(failed(&report.checks, Code::FingerProbe));
    assert_eq!(report.probes[0].opening_mm, 14.);
    assert_eq!(report.probes[0].reach_mm, 40.);
    assert!(check(6., false).passed);
    assert!(check(14., true).passed);
    let mut spec = probe_spec(14.);
    spec.hazards[0].kind = HazardKind::LivePad { volts: 60. };
    assert!(audit_compliance(&PartDoc::default(), &vent(14., false), &spec).passed);
}

#[test]
fn pinch_and_choke_cylinder() {
    let mesh = scene(&[
        ops::cylinder_solid(18., 20., "cap").unwrap(),
        ops::translate(
            &ops::cylinder_solid(50., 20., "housing").unwrap(),
            0.,
            0.,
            50.,
        ),
    ]);
    let doc = PartDoc {
        joints: vec![JointDecl {
            name: "latch".into(),
            kind: "prismatic".into(),
            parent: "housing".into(),
            child: "cap".into(),
            axis: [0., 0., 1.],
            origin_mm: [0.; 3],
            range_min: 0.,
            range_max: 18.,
            line: 1,
        }],
        ..Default::default()
    };
    let spec = ComplianceSpec {
        detachable: vec!["cap".into(), "housing".into()],
        ..Default::default()
    };
    let report = audit_compliance(&doc, &mesh, &spec);
    assert!(failed(&report.checks, Code::Pinch));
    assert!((report.pinches[0].min_gap_mm - 12.).abs() < 1e-4);
    assert!(failed(&report.checks, Code::Choke));
    assert!(report.small_parts[0].fits);
    assert!((report.small_parts[0].diameter_mm - 18.).abs() < 0.05);
    assert!((report.small_parts[0].length_mm - 20.).abs() < 0.05);
    assert!(!report.small_parts[1].fits);
}

#[test]
fn thermal_effusivity() {
    let spec = ComplianceSpec {
        touches: vec![Touch {
            face: "case.front".into(),
            temperature_c: 58.,
            duration: TouchDuration::OneSecond,
            reachable: true,
        }],
        ..Default::default()
    };
    let check = |m| {
        audit_compliance(
            &PartDoc::default(),
            &scene(&[block("case", m, [50.; 3], [0.; 3])]),
            &spec,
        )
    };
    let metal = check("6061-T6 Aluminum");
    assert!(failed(&metal.checks, Code::BurnRisk));
    assert!(metal.vertex_risk_01.contains(&1.));
    assert!(metal.vertex_risk_01.contains(&0.));
    assert!((51.0..=55.).contains(&metal.touches[0].limit_c));
    let petg = check("PETG");
    assert!(petg.passed);
    assert!((68.0..=72.).contains(&petg.touches[0].limit_c));
    assert!(!check("unknown").passed);
}

#[test]
fn bom_ul94_rohs_and_food() {
    let check = |m, s: &ComplianceSpec| {
        audit_compliance(
            &PartDoc::default(),
            &scene(&[block("case", m, [50.; 3], [0.; 3])]),
            s,
        )
    };
    let mut spec = ComplianceSpec {
        require_ul94_v0: true,
        ..Default::default()
    };
    assert!(failed(&check("PETG", &spec).checks, Code::Compliance));
    assert!(check("PC-FR / UL94-V0", &spec).passed);
    assert!(!check("PC-FR", &spec).passed);
    spec.require_ul94_v0 = false;
    spec.require_rohs = true;
    assert!(!check("lead solder", &spec).passed);
    spec.declarations.insert(
        "case".into(),
        MaterialDeclaration {
            rohs_ppm: Some([0., 101., 0., 0., 0., 0., 0., 0., 0., 0.]),
            ..Default::default()
        },
    );
    assert!(failed(&check("PETG", &spec).checks, Code::Compliance));
    spec.require_rohs = false;
    spec.require_food_safe = true;
    assert!(!check("PETG", &spec).passed);
    spec.declarations
        .get_mut("case")
        .unwrap()
        .food_contact_qualified = true;
    spec.nozzle_material = Some("brass".into());
    assert!(!check("PETG", &spec).passed);
    spec.nozzle_material = Some("stainless steel".into());
    assert!(check("PETG", &spec).passed);
}

#[test]
fn galvanic_potential_area_and_isolation() {
    let mut spec = EnvAuditSpec {
        environment: Environment::OutdoorHumid,
        ..Default::default()
    };
    for (mat, delta) in [("Copper", 0.55), ("Carbon Fiber", 1.15)] {
        let mesh = scene(&[
            block("plate", "6061-T6", [10., 10., 1.], [0.; 3]),
            block("sheet", mat, [20., 20., 1.], [0., 0., 1.]),
        ]);
        let check = |s: &EnvAuditSpec| audit_environment(&PartDoc::default(), &mesh, s);
        let report = check(&spec);
        assert!(failed(&report.checks, Code::Galvanic));
        let pair = &report.pairs[0];
        assert!((pair.delta_v - delta).abs() < 1e-5);
        assert!((pair.area_ratio - 880. / 240.).abs() < 1e-5);
        assert_eq!(pair.severity, Severity::Fail);
        assert!((pair.area_weighted_score - delta / 0.25 * (880_f64 / 240.).sqrt()).abs() < 1e-5);
        spec.anodized.push("plate".into());
        assert!(check(&spec).passed);
        spec.anodized.clear();
        spec.isolated.push(("sheet".into(), "plate".into()));
        assert!(check(&spec).passed);
        spec.isolated.clear();
    }
}

#[test]
fn chemical_and_uv() {
    let check = |mat, s: &EnvAuditSpec| {
        audit_environment(
            &PartDoc::default(),
            &scene(&[block("seal", mat, [5.; 3], [0.; 3])]),
            s,
        )
    };
    let mut spec = EnvAuditSpec {
        exposures: vec![Exposure::Acetone, Exposure::OutdoorUv],
        ..Default::default()
    };
    assert!(failed(&check("ABS", &spec).checks, Code::Chem));
    assert!(failed(&check("PLA", &spec).checks, Code::UvDegrade));
    let bare = check("ASA", &spec);
    assert!(!failed(&bare.checks, Code::UvDegrade));
    // Bare ASA is acetone soluble. A qualified barrier changes only the covered exposure.
    assert!(failed(&bare.checks, Code::Chem));
    spec.qualified_barriers
        .push(("seal".into(), Exposure::Acetone));
    assert!(check("ASA", &spec).passed);
}

#[test]
fn real_actuator_pod() {
    let doc = parse_parts(sample_actuator_pod_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &doc.default_params(), 0.).unwrap();
    let c = audit_compliance(&doc, &mesh, &ComplianceSpec::default());
    let e = audit_environment(
        &doc,
        &mesh,
        &EnvAuditSpec {
            exposures: vec![Exposure::OutdoorUv],
            ..Default::default()
        },
    );
    assert!(!mesh.vertices.is_empty());
    assert!(!c.small_parts.is_empty() && !e.polymers.is_empty());
    assert!(e.polymers.iter().any(|v| v.polymer == Polymer::Pa12Cf));
    for risk in [&c.vertex_risk_01, &e.vertex_risk_01] {
        assert_eq!(risk.len(), mesh.vertices.len());
        assert!(risk.iter().all(|v| v.is_finite() && (0.0..=1.).contains(v)));
    }
    serde_json::to_string(&(c, e)).unwrap();
}

#[test]
fn knuckles_reach_offset_busbar_and_stop_at_eighty() {
    let mut spec = probe_spec(14.);
    spec.hazards[0].kind = HazardKind::BareBusbar;
    spec.hazards[0].point_mm = Vec3::new(44., 0., 30.);
    let assembly = scene(&[
        block("left", "PETG", [20., 60., 2.], [-17., 0., 0.]),
        block("right", "PETG", [20., 60., 2.], [17., 0., 0.]),
        block("pad", "Copper", [4., 4., 1.], [44., 0., 30.]),
    ]);
    let r = audit_compliance(&PartDoc::default(), &assembly, &spec);
    assert!(r.probes[0].bends_deg.unwrap()[0] > 0.);
    spec.hazards[0].point_mm = Vec3::new(0., 0., 80.1);
    let far = scene(&[block("pad", "Copper", [4., 4., 1.], [0., 0., 80.1])]);
    assert!(audit_compliance(&PartDoc::default(), &far, &spec).passed);
}

#[test]
fn sloped_floor_rejects_wide_plug_but_accepts_offset_pin() {
    let m = scene(&[
        ops::cylinder_solid(30., 45., "plug").unwrap(),
        ops::rotate_xyz(&ops::cylinder_solid(4., 50., "pin").unwrap(), 27., 31., 49.),
    ]);
    let report = audit_compliance(
        &PartDoc::default(),
        &m,
        &ComplianceSpec {
            check_all_small_parts: true,
            ..Default::default()
        },
    );
    assert!(!report.small_parts[0].fits);
    assert!(report.small_parts[1].fits);
}

#[test]
fn clearance_boundary_bolts_and_area_amplification() {
    let fixture = |gap: f32| {
        scene(&[
            block("anode", "304 Stainless", [2.; 3], [0.; 3]),
            block("cathode", "Copper", [20., 20., 2.], [0., 0., 2. + gap]),
        ])
    };
    let mut s = EnvAuditSpec::default();
    let near = audit_environment(&PartDoc::default(), &fixture(0.6), &s);
    assert_eq!(near.pairs[0].severity, Severity::Warn);
    assert!(near.pairs[0].delta_v < near.pairs[0].limit_v);
    assert!(!near.passed);
    let separated = fixture(0.61);
    assert!(
        audit_environment(&PartDoc::default(), &separated, &s)
            .pairs
            .is_empty()
    );
    s.bolted.push(("anode".into(), "cathode".into()));
    let bolted = audit_environment(&PartDoc::default(), &separated, &s);
    assert!(bolted.pairs[0].bolted);
    assert_eq!(bolted.pairs[0].gap_mm, None);
    // Overlapping cylinder AABBs with disjoint circular surfaces.
    let mut left = ops::cylinder_solid(10., 10., "left").unwrap();
    left.material = "magnesium".into();
    let mut right = ops::translate(&ops::cylinder_solid(10., 10., "right").unwrap(), 8., 8., 0.);
    right.material = "brass".into();
    assert!(
        audit_environment(
            &PartDoc::default(),
            &scene(&[left, right]),
            &EnvAuditSpec::default()
        )
        .pairs
        .is_empty()
    );
}

#[test]
fn missing_references_and_corrupt_mesh_do_not_pass() {
    let mut assembly = vent(14., false);
    let s = ComplianceSpec {
        detachable: vec!["missing".into()],
        ..Default::default()
    };
    assert!(failed(
        &audit_compliance(&PartDoc::default(), &assembly, &s).checks,
        Code::Ref
    ));
    assembly.indices[0] = u32::MAX;
    let r = audit_environment(&PartDoc::default(), &assembly, &EnvAuditSpec::default());
    assert!(!r.passed && failed(&r.checks, Code::Solid));
    assert_eq!(r.vertex_risk_01.len(), assembly.vertices.len());
}
