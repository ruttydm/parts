#![forbid(unsafe_code)]
use parts_fab::packaging::*;
use parts_geom::{SceneMesh, Vec3};
use parts_lang::{
    build_scene_for_doc, parse_parts, sample_bearing_block_source,
    sample_electronics_enclosure_source,
};
use std::collections::BTreeMap;

#[test]
fn shock_and_energy_balance() {
    let input = DropSpec {
        mass_kg: 1.2,
        height_mm: 760.,
        cushion_mm: 5.,
        contact_area_mm2: 5000.,
        material: FoamMaterial::Eva33,
        damping_ns_m: 1.5,
        fragility_g: 40.,
    };
    let thin = simulate_drop(input).unwrap();
    assert!(thin.densified && thin.peak_g > 80.);
    assert_eq!(thin.diagnostic.as_deref(), Some(PACK_SHOCK));
    let cushion_mm = thin.recommended_cushion_mm.unwrap();
    let thick = simulate_drop(DropSpec {
        cushion_mm,
        ..input
    })
    .unwrap();
    assert!(thick.peak_g < 40. && thick.max_strain < 0.72 && !thick.densified);
    assert_eq!(thick.diagnostic, None);
    assert!(
        simulate_drop(DropSpec {
            cushion_mm: cushion_mm - 1.,
            ..input
        })
        .unwrap()
        .diagnostic
        .is_some()
    );
    for r in [thin, thick] {
        let target = 1.2 * 9.80665 * (760. + r.compression_mm) / 1000.;
        let work = r.foam_work_j + r.damping_work_j;
        println!(
            "{} mm: {:.6} g, strain {:.8}, work {:.8} J, expected {:.8} J",
            r.input.cushion_mm, r.peak_g, r.max_strain, work, target
        );
        assert!((work / target - 1.).abs() < 0.02);
        // Independent integral of the three constitutive branches.
        let curve = input.material.curve();
        let s = r.max_strain;
        let yield_strain = curve.plateau_pa / curve.modulus_pa;
        let energy_density = 0.5 * curve.modulus_pa * s.min(yield_strain).powi(2)
            + curve.plateau_pa * (s.min(curve.knee) - yield_strain).max(0.)
            + curve.plateau_pa
                * curve.lock.powi(2)
                * (1. / (curve.lock - s.max(curve.knee)) - 1. / (curve.lock - curve.knee));
        let integral = energy_density * input.contact_area_mm2 * r.input.cushion_mm * 1e-9;
        assert!(((integral + r.damping_work_j) / target - 1.).abs() < 0.02);
    }
}

#[test]
fn euro_and_gma() {
    let euro = plan_pallet(
        PalletKind::Euro,
        [200., 150., 120.],
        1.2,
        FreightRates::default(),
    )
    .unwrap();
    assert_eq!(
        (euro.boxes_per_layer, euro.layers, euro.units_per_pallet),
        (32, 13, 416)
    );
    assert_eq!(euro.area_upper_bound, 32);
    let us = plan_pallet(
        PalletKind::UsGma,
        [200., 150., 120.],
        1.2,
        FreightRates::default(),
    )
    .unwrap();
    assert_eq!(
        (us.boxes_per_layer, us.layers, us.units_per_pallet),
        (40, 13, 520)
    );
    for plan in [euro, us] {
        println!("{plan:?}");
        assert_eq!(plan.boxes_per_layer, plan.area_upper_bound);
        assert!(plan.loaded_height_mm <= 1800. && plan.utilization_pct <= 100.);
        assert!(
            (plan.road_eur_per_unit.unwrap() * plan.units_per_pallet as f64 - 95.).abs() < 1e-9
        );
    }
    let mixed = plan_pallet(
        PalletKind::Euro,
        [160., 110., 120.],
        1.,
        FreightRates::default(),
    )
    .unwrap();
    assert_eq!(mixed.boxes_per_layer, 54);
    assert!(mixed.row_counts.iter().all(|n| *n > 0));
}

// Read back the layer and coordinates of actual DXF LINE entities.
fn verify_dxf(dxf: &str, layer: &str) -> Vec<[[f64; 2]; 2]> {
    assert!(dxf.contains("0\nSECTION\n2\nENTITIES\n"));
    assert!(dxf.ends_with("0\nENDSEC\n0\nEOF\n"));
    let fields: Vec<_> = dxf.lines().collect();
    assert!(fields.len().is_multiple_of(2));
    let mut lines = Vec::new();
    for (i, pair) in fields.as_chunks::<2>().0.iter().enumerate() {
        if pair == &["0", "LINE"] && fields[2 * i + 3] == layer {
            let at = |n: usize| fields[2 * i + n].parse::<f64>().unwrap();
            lines.push([[at(5), at(7)], [at(11), at(13)]]);
        }
    }
    assert!(!lines.is_empty());
    lines
}

#[test]
fn carton_blanks() {
    for style in [FefcoStyle::F0201, FefcoStyle::F0427] {
        for flute in [Flute::B, Flute::E] {
            let blank = compile_fefco([200., 150., 120.], style, flute).unwrap();
            let cut = verify_dxf(&blank.dxf, "CUT");
            let creases = verify_dxf(&blank.dxf, "CREASE");
            let mut cursor = 0;
            let mut net_area = 0.;
            for path in std::iter::once(&blank.outline).chain(&blank.slots) {
                let loop_lines = &cut[cursor..cursor + path.len()];
                let mut area = 0.;
                for (i, &[[a, b], [x, y]]) in loop_lines.iter().enumerate() {
                    assert_eq!([x, y], loop_lines[(i + 1) % path.len()][0]);
                    assert_ne!([a, b], [x, y]);
                    area += a * y - x * b;
                }
                net_area += area.abs() * if cursor == 0 { 0.5 } else { -0.5 };
                cursor += path.len();
            }
            assert_eq!(cursor, cut.len());
            assert!((net_area - blank.area_mm2).abs() < 0.001);
            assert!(net_area > 2. * (200. * 150. + 150. * 120. + 120. * 200.));
            println!(
                "{style:?} {flute:?}: {net_area} mm², {} cuts, {} scores",
                cut.len(),
                creases.len()
            );
        }
    }
}

fn verify_cradle(mesh: &SceneMesh) -> f64 {
    let mut volume = 0.;
    let mut edges = BTreeMap::new();
    for t in mesh.indices.as_chunks::<3>().0 {
        let pts = t.map(|i| mesh.vertices[i as usize].pos);
        let [a, b, c] = pts.map(|[x, y, z]| Vec3::new(x, y, z));
        volume += a.dot(b.cross(c)) as f64 / 6.;
        let keys = pts.map(|p| p.map(|v| (v * 10000.).round() as i64));
        for i in 0..3 {
            let (a, b) = (keys[i], keys[(i + 1) % 3]);
            assert_ne!(a, b);
            let edge = edges.entry((a.min(b), a.max(b))).or_insert([0; 2]);
            edge[usize::from(a > b)] += 1;
        }
    }
    assert!(edges.values().all(|count| *count == [1, 1]));
    assert!(volume > 0. && mesh.watertight);
    volume
}

#[test]
fn cnc_samples() {
    for source in [
        sample_bearing_block_source(),
        sample_electronics_enclosure_source(),
    ] {
        let doc = parse_parts(source, None).unwrap();
        let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
        let report = compile_packaging(&doc, &mesh, &PackagingSpec::default());
        assert!(
            report.diagnostics.is_empty(),
            "{:?} {:?}",
            doc.title,
            report.diagnostics
        );
        let cradle = report.cradle.unwrap();
        let volume = verify_cradle(&cradle.mesh);
        println!(
            "{} product {:?}, stock {:?}, cushion {}, volume {:.3}, gross {:.6}, outer {:?}",
            doc.title,
            cradle.product_mm,
            cradle.stock_mm,
            cradle.cushion_mm,
            volume,
            report.gross_kg,
            report.box_outer_mm
        );
        assert!(cradle.solid.validate_topology().valid);
        let [l, w, h] = cradle.product_mm;
        let [x, y, z] = cradle.stock_mm;
        assert!(h <= w && w <= l);
        assert!(
            x > l + 2. * cradle.cushion_mm
                && y > w + 2. * cradle.cushion_mm
                && z > h + cradle.cushion_mm
        );
        assert!(report.box_outer_mm[2] > h + 2. * cradle.cushion_mm);
        assert_eq!(report.drops.len(), 10);
        assert!(report.drops.iter().all(|d| d.result.margin_g >= 0.));
        assert_eq!(report.pallets.len(), 2);
        verify_dxf(&report.foam_dxf, "POCKET");
        verify_dxf(&report.fefco_dxf, "CREASE");
    }
}

#[test]
fn accessory_and_fixed_gauge() {
    let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let mesh = build_scene_for_doc(&doc, &Default::default(), 0.).unwrap();
    let spec = PackagingSpec {
        cushion_mm: 5.,
        auto_size: false,
        accessory_mm: Some([45., 28., 14.]),
        accessory_kg: 0.1,
        style: FefcoStyle::F0427,
        ..Default::default()
    };
    let report = compile_packaging(&doc, &mesh, &spec);
    assert_eq!(report.diagnostics, [PACK_SHOCK]);
    verify_cradle(&report.cradle.unwrap().mesh);
    verify_dxf(&report.foam_dxf, "ACCESSORY");
    assert!(report.recommended_cushion_mm.unwrap() > 5.);
    let invalid = compile_packaging(&doc, &SceneMesh::default(), &spec);
    assert!(invalid.cradle.is_none() && !invalid.diagnostics.is_empty());
}

#[test]
fn clearance_and_opposing_scoops_on_rotated_rectangle() {
    use parts_geom::{BRepAssembly, box_solid, rotate_xyz};
    let product = box_solid(100., 50., 20., "instrument").unwrap();
    let mesh =
        BRepAssembly::to_scene_mesh("instrument", &[rotate_xyz(&product, 0., 0., 31.)], 0.05);
    let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let report = compile_packaging(&doc, &mesh, &PackagingSpec::default());
    assert!(report.diagnostics.is_empty(), "{:?}", report.diagnostics);
    let foam = report.cradle.unwrap();
    for (actual, expected) in foam.product_mm.iter().zip([100., 50., 20.]) {
        assert!((actual - expected).abs() < 0.001);
    }
    for sign in [-1., 1.] {
        for [x, y] in [[51. * sign, 0.], [0., 38. * sign], [35., 26. * sign]] {
            let on_boundary = foam
                .pocket
                .iter()
                .zip(foam.pocket.iter().cycle().skip(1))
                .any(|(&[a, b], &[u, v])| {
                    let len = (u - a).hypot(v - b);
                    ((x - a).hypot(y - b) + (x - u).hypot(y - v) - len).abs() < 1e-5
                });
            assert!(on_boundary, "missing pocket point {x},{y}");
        }
    }
    verify_cradle(&foam.mesh);
}

#[test]
fn material_regimes_and_mass_schedule() {
    for material in [
        FoamMaterial::Eva33,
        FoamMaterial::Eva45,
        FoamMaterial::Epe28,
        FoamMaterial::PuOpenCell,
    ] {
        let c = material.curve();
        assert_eq!(c.stress_pa(0.01), 0.01 * c.modulus_pa);
        assert_eq!(c.stress_pa(0.3), c.plateau_pa);
        assert!(c.stress_pa(c.lock - 0.01) > c.stress_pa(c.knee + 0.01));
        assert!(c.stress_pa(c.lock).is_infinite());
    }
    let input = DropSpec {
        mass_kg: 1.2,
        height_mm: 760.,
        cushion_mm: 100.,
        contact_area_mm2: 5000.,
        material: FoamMaterial::Eva33,
        damping_ns_m: 1.5,
        fragility_g: 40.,
    };
    for (kg, height) in [(2., 910.), (12., 760.), (25., 610.), (40., 460.)] {
        let drops = simulate_ista3a(input, kg).unwrap();
        assert!(drops.iter().all(|d| d.result.input.height_mm == height));
        assert!(drops[0].result.max_strain > drops[1].result.max_strain);
        assert!(drops[1].result.max_strain > drops[4].result.max_strain);
    }
    assert!(simulate_ista3a(input, 71.).is_err());
    let impossible = simulate_drop(DropSpec {
        fragility_g: 1.,
        ..input
    })
    .unwrap();
    assert!(impossible.recommended_cushion_mm.is_none());
}
