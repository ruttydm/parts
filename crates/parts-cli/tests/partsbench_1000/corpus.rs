use parts_geom::SceneMesh;
use parts_lang::{PartDoc, build_scene, parse_parts, parse_v4_declarations};

pub const CATEGORIES: [&str; 20] = [
    "Structural brackets and gussets",
    "Bearing blocks",
    "Sensor enclosures",
    "Planetary gears",
    "Living hinges",
    "Milled housings",
    "Swarf shrouds",
    "Turned spindles",
    "Folded sheet channels",
    "Drafted covers",
    "Graded gyroid frames",
    "Helical springs",
    "Actuator mounts",
    "UAV pods",
    "Forced-air heatsinks",
    "Hall latch plates",
    "KiCad assemblies",
    "Routed harnesses",
    "Optical and RF pods",
    "Constrained jigs",
];

pub fn compile(source: &str) -> (PartDoc, SceneMesh) {
    let d = parse_parts(source, None).unwrap_or_else(|e| panic!("{e}\n{source}"));
    let v = parse_v4_declarations(source);
    for errors in [&d.unit_errors, &d.ref_errors, &v.errors] {
        assert!(errors.is_empty(), "{errors:?}\n{source}");
    }
    let mesh = build_scene(&d).unwrap_or_else(|e| panic!("{e}\n{source}"));
    if source.contains("optics \"") {
        assert_eq!((v.optics.len(), v.rf.len()), (1, 1));
    }
    if source.contains("fan 4010") {
        assert_eq!((d.fans.len(), d.heat_sources.len()), (1, 1));
    }
    if source.contains("magnet \"") {
        assert_eq!(d.magnets.len(), 1);
    }
    if source.contains("mold {") {
        assert!(v.mold.is_some());
    }
    if source.contains("sketch \"") {
        assert_eq!(d.sketches.len(), 1);
    }
    if source.contains("lattice gyroid") {
        assert!(mesh.face_by_path("core.tpms").is_some());
    }
    if source.contains("route wire") {
        assert!(mesh.face_by_path("wire.bus.sheath").is_some());
    }
    if source.contains("board \"") {
        assert!(mesh.face_by_path("ctrl.vin").is_some());
    }
    if source.contains("std/nema17") {
        assert!(mesh.parts.len() > 1);
    }
    for (_, report, profile) in parts_lang::evaluate_doc_sketches(&d) {
        assert!(
            matches!(report.status, parts_geom::SketchStatus::FullyConstrained)
                && profile.is_some(),
            "{report:?}"
        );
    }
    (d, mesh)
}

pub fn check_mesh(m: &SceneMesh) {
    assert!(
        m.watertight
            && !m.parts.is_empty()
            && !m.indices.is_empty()
            && m.total_mass_g.is_finite()
            && m.total_mass_g > 0.,
        "{}",
        m.name
    );
    for p in &m.parts {
        assert!(
            p.watertight
                && p.mass_g.is_finite()
                && p.mass_g > 0.
                && p.volume_mm3.is_finite()
                && p.volume_mm3 > 0.,
            "{} {p:?}",
            m.name
        );
    }
    // Weld the duplicated rendering vertices by position within each component.
    // Every directed half-edge needs exactly one mate with the opposite winding.
    let mut edges = Vec::with_capacity(m.indices.len());
    assert!(m.indices.len().is_multiple_of(3));
    for t in m.indices.as_chunks::<3>().0 {
        let id = m.vertices[t[0] as usize].part_id;
        assert!(t.iter().all(|&i| {
            let v = &m.vertices[i as usize];
            v.part_id == id && v.pos.iter().all(|x| x.is_finite())
        }));
        let [a, b, c] = t.map(|i| {
            m.vertices[i as usize]
                .pos
                .map(|x| (x * 1000.).round() as i32)
        });
        if a == b || b == c || c == a {
            continue;
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            edges.push((id, u.min(v), u.max(v), u < v));
        }
    }
    edges.sort_unstable();
    assert!(!edges.is_empty());
    for part in &m.parts {
        assert!(
            edges.binary_search_by_key(&part.part_id, |e| e.0).is_ok(),
            "missing triangles for {}",
            part.name
        );
    }
    for pair in edges.chunk_by(|a, b| a.0 == b.0 && a.1 == b.1 && a.2 == b.2) {
        assert!(
            pair.len() == 2 && pair[0].3 != pair[1].3,
            "{} bad edge {pair:?}",
            m.name
        );
    }
}

// Cross ten stock sizes with five feature configurations per family.
pub fn design(domain: usize, index: usize) -> String {
    assert!(index < 50);
    let s = index % 10;
    let k = index / 10;
    let w = 18 + k * 2;
    let h = 4 + k;
    let diameter = 3 + k;
    let (span, body) = match domain {
        0 => (
            38 + s,
            format!(
                r#"part gusset {{
 box(span, {w} mm, 4 mm)
 left = bore({diameter} mm, at: (-span / 3, 0 mm), depth: through)
 right = bore({diameter} mm, at: (span / 3, 0 mm), depth: through)
}}"#
            ),
        ),
        1 => (
            46 + s,
            format!(
                r#"part pillow {{
 box(span, 32 mm, {h} mm)
 seat = bore(22.2 mm, at: (0 mm, 0 mm), depth: through)
}}"#
            ),
        ),
        2 => (
            36 + s,
            format!(
                r#"part enclosure {{
 extrude(rect(span, {w} mm), 12 mm) |> pocket(rect(span - 4 mm, {} mm), depth: 10 mm)
}}"#,
                w - 4
            ),
        ),
        3 => (
            3 + s,
            format!(
                r#"part sun {{
 extrude(gear(12, 1 mm, {diameter} mm), span)
}}
part planet {{
 extrude(gear(12, 1 mm, 3 mm), span) |> rotate(0 deg, 0 deg, 15 deg) |> translate(12 mm, 0 mm, 0 mm)
}}"#
            ),
        ),
        4 => (
            20 + s,
            format!(
                r#"part hinge {{
 extrude(polygon([(-12 mm, 0 mm), (12 mm, 0 mm), (12 mm, 3 mm), (2 mm, 3 mm), (1 mm, 0.{h} mm), (-1 mm, 0.{h} mm), (-2 mm, 3 mm), (-12 mm, 3 mm)]), span)
}}"#
            ),
        ),
        5 => (
            32 + s,
            format!(
                r#"part housing {{
 process: cnc
 material "6061-T6"
 box(span, {w} mm, 8 mm)
 register = bore(10 mm, at: (0 mm, 0 mm), depth: through)
}}"#
            ),
        ),
        6 => (
            32 + s,
            format!(
                r#"part shroud {{
 process: cnc
 loft((rect(span, {w} mm), 0 mm), (rect(span - 6 mm, {} mm), 12 mm))
}}"#,
                w - 4
            ),
        ),
        7 => (
            40 + s,
            format!(
                r#"part shaft {{
 process: cnc
 revolve([(0 mm,0 mm),(11 mm,0 mm),(11 mm,{h} mm),(10 mm,{} mm),(10 mm,17 mm),(7 mm,17 mm),(7 mm,20 mm),(8 mm,20 mm),(8 mm,span),(0 mm,span)],360 deg)
}}"#,
                h + 1
            ),
        ),
        8 => (
            24 + s,
            format!(
                r#"part channel {{
 sheet_flange(w: span, base_l: {w} mm, flange_h: 12 mm, thickness: 1.5 mm, bend_r: 2 mm, angle: 90 deg, k_factor: 0.42, material: "6061-T6", u_channel: true)
}}"#
            ),
        ),
        9 => (
            22 + s,
            format!(
                r#"part cap {{
 draft(rect(span, span), {h} mm, -3 deg) |> subtract(draft(rect(span - 3 mm, span - 3 mm), {h} mm, -3 deg) |> translate(0 mm, 0 mm, 1.5 mm))
}}
mold {{ pull: +Z, min_draft: 1.5 deg, polymer: "ABS", steel: "P20" }}"#
            ),
        ),
        10 => (
            10 + s,
            format!(
                r#"part core {{
 box(span, {} mm, 6 mm)
}}
lattice gyroid in core, cell: 6 mm, density: 0.20..0.55, stress_graded: true, skin: 1 mm"#,
                9 + k
            ),
        ),
        11 => (
            5 + s,
            format!(
                r#"part compression {{
 sweep_helix(radius: span, pitch: 4 mm, turns: {diameter}, wire_d: 1.2 mm, segments_per_turn: 12)
}}"#
            ),
        ),
        12 => (
            52 + s,
            format!(
                r#"use "std/nema17" as drive, at: (0, 0, -40 mm)
part plate {{
 box(span, 48 mm, {h} mm)
 pilot = bore(23 mm, at: (0 mm, 0 mm), depth: through)
}}"#
            ),
        ),
        13 => (
            40 + s,
            format!(
                r#"part pod {{
 extrude(rounded_rect(span, {w} mm, 5 mm), 3 mm)
 lens = bore(9 mm, at: (10 mm, 0 mm), depth: through)
 strut_a = bore(3.2 mm, at: (-span / 3, 5 mm), depth: through)
 strut_b = bore(3.2 mm, at: (-span / 3, -5 mm), depth: through)
}}"#
            ),
        ),
        14 => (
            24 + s,
            format!(
                r#"part base {{
 box(span, 20 mm, 2 mm)
}}
part fins {{
 box(span, 1 mm, {h} mm) |> pattern_linear(6, 0 mm, 3 mm, 0 mm) |> translate(0 mm, -7.5 mm, 2 mm)
}}
heat 10 W on base.bottom
fan 4010 on base.top, flow: 6 cfm"#
            ),
        ),
        15 => (
            25 + s,
            format!(
                r#"part latch {{
 box(span, 12 mm, {h} mm)
 magnet = bore(6.1 mm, at: (-6 mm, 0 mm), depth: through)
 hall = bore(3 mm, at: (6 mm, 0 mm), depth: through)
}}
magnet "N52 6x3" in latch.magnet"#
            ),
        ),
        16 => (
            56 + s,
            format!(
                r#"part tray {{
 box(span, 48 mm, {h} mm)
}}
board "foc-controller.kicad_pcb" as ctrl, at: (0, 0, 10 mm), heat: 6 W"#
            ),
        ),
        17 => (
            12 + s,
            format!(
                r#"part supply {{
 box(span, 10 mm, {h} mm) |> translate(-30 mm, 0 mm, 0 mm)
}}
part load {{
 box(10 mm, 10 mm, 8 mm) |> translate(30 mm, 0 mm, 0 mm)
}}
route wire "bus" from supply.right to load.left, gauge: 14 AWG, min_bend: 6 mm
circuit {{ battery: "6S 2200mAh", bus_v: 22.2 V, max_current: 10 A, mosfet_rds: 8 mOhm }}"#
            ),
        ),
        18 => (
            24 + s,
            format!(
                r#"part receiver {{
 box(span, {w} mm, 12 mm)
}}
optics "cam" {{ kind: lidar, origin: (18, 0, 6), dir: (1, 0, 0), fov_h: 70 deg, fov_v: 40 deg }}
rf "radio" {{ freq_ghz: 2.4, origin: (0, 0, 24), keepout: 8 mm }}"#
            ),
        ),
        19 => (
            30 + s,
            format!(
                r#"sketch "outline" {{
 point a = (0 mm, 0 mm)
 point b = (span, 0 mm)
 point c = (span, {w} mm)
 point d = (0 mm, {w} mm)
 line ab = (a,b)
 line bc = (b,c)
 line cd = (c,d)
 line da = (d,a)
 fixed(a, 0 mm, 0 mm)
 horizontal(a,b)
 vertical(b,c)
 horizontal(c,d)
 vertical(d,a)
 distance(a,b,span)
 distance(b,c,{w} mm)
}}
part jig {{
 box(span, {w} mm, 6 mm)
 locator = bore(5 mm, at: (0 mm, 0 mm), depth: through)
}}"#
            ),
        ),
        _ => unreachable!(),
    };
    format!(
        "parts 4\nname = \"{} {index}\"\nparam span = {span} mm in {}..{} step 1 \"Working dimension\"\n{body}\n",
        CATEGORIES[domain],
        span - 1,
        span + 2
    )
}
