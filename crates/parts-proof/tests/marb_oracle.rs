#![forbid(unsafe_code)]

use parts_geom::{BRepSolid, PartKind, Profile2D, SceneMesh, Vec2, Vec3, ops};
use parts_lang::hardware::lookup_hardware;
use parts_lang::{
    BoughtSku, ModelKind, MustRule, PartDoc, build_scene_for_doc, parse_parts,
    sample_bearing_block_source, sample_cable_clip_source, sample_electronics_enclosure_source,
};
use parts_proof::{
    BoreCalibration, CalibrationProfile, DiagnosticCode, Severity, build_calibration_coupon,
    default_calibration, evaluate,
};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ExpectedOutcome {
    Valid,
    Defect(DefectClass),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum DefectClass {
    Clash,
    Fit,
    Cal,
    Retain,
    Wall,
    SolidOrOverhang,
}

impl DefectClass {
    fn label(self) -> &'static str {
        match self {
            Self::Clash => "#CLASH!",
            Self::Fit => "#FIT!",
            Self::Cal => "#CAL!",
            Self::Retain => "#RETAIN!",
            Self::Wall => "#WALL!",
            Self::SolidOrOverhang => "#SOLID!/#OVERHANG!",
        }
    }

    fn matches_code(self, code: DiagnosticCode) -> bool {
        match self {
            Self::Clash => code == DiagnosticCode::Clash,
            Self::Fit => code == DiagnosticCode::Fit,
            Self::Cal => code == DiagnosticCode::Cal,
            Self::Retain => code == DiagnosticCode::Retain,
            Self::Wall => code == DiagnosticCode::Wall,
            Self::SolidOrOverhang => {
                matches!(code, DiagnosticCode::Solid | DiagnosticCode::Overhang)
            }
        }
    }
}

struct MarbCase {
    id: String,
    family: &'static str,
    expected: ExpectedOutcome,
    doc: PartDoc,
    mesh: SceneMesh,
    params: BTreeMap<String, f32>,
    cal: CalibrationProfile,
}

// ============================================================================
// Geometry & Document Builders
// ============================================================================

fn declarative_doc(title: &str, bought: Vec<(&str, &str, u32)>, must_rules: Vec<&str>) -> PartDoc {
    let cal = default_calibration();
    PartDoc {
        source_path: None,
        title: title.to_string(),
        model_kind: ModelKind::Declarative,
        source: String::new(),
        params: Vec::new(),
        bought: bought
            .into_iter()
            .enumerate()
            .map(|(i, (name, sku, qty))| {
                let spec = lookup_hardware(sku).unwrap_or_else(|| panic!("unknown SKU {sku}"));
                BoughtSku {
                    name: name.to_string(),
                    sku: sku.to_string(),
                    label: spec.label.to_string(),
                    qty,
                    unit_cost_eur: spec.unit_cost_eur,
                    line: i + 1,
                }
            })
            .collect(),
        must_rules: must_rules
            .into_iter()
            .enumerate()
            .map(|(i, raw)| MustRule {
                raw: raw.to_string(),
                line: i + 10,
                summary: raw.to_string(),
            })
            .collect(),
        printer_profile: cal.printer,
        material: cal.material,
        nozzle_mm: cal.nozzle_mm,
        layer_mm: cal.layer_mm,
        face_source_lines: BTreeMap::new(),
        unit_errors: Vec::new(),
        ref_errors: Vec::new(),
        heat_sources: Vec::new(),
        fans: Vec::new(),
        magnets: Vec::new(),
        motors: Vec::new(),
        sheet_decls: Vec::new(),
        joints: Vec::new(),
        ..PartDoc::default()
    }
}

fn printed(solid: BRepSolid, label: &str) -> BRepSolid {
    solid.with_meta(
        label,
        "PETG",
        PartKind::Printed,
        [0.86, 0.50, 0.24],
        Vec3::ZERO,
        1.27,
    )
}

fn hw_solid(sku: &str, name: &str, pos: Vec3, axis: Vec3) -> BRepSolid {
    lookup_hardware(sku)
        .unwrap_or_else(|| panic!("missing SKU {sku}"))
        .build_brep_solid(name, pos, axis)
}

fn build_plate_with_bores(
    name: &str,
    w: f32,
    d: f32,
    h: f32,
    bores: &[(&str, [f32; 2], f32, Option<f32>)],
) -> BRepSolid {
    let mut s = printed(ops::box_solid(w, d, h, name).unwrap(), name);
    for &(bname, xy, dia, depth) in bores {
        let mut spec = ops::BoreSpec::through(bname, xy, dia);
        spec.depth = depth;
        s = ops::add_bore(&s, spec).unwrap_or_else(|e| panic!("add_bore {name}.{bname}: {e}"));
    }
    s
}

#[allow(clippy::approx_constant)]
const DOWEL_BORE_D: f32 = 3.14;

/// Build a vertical pillow-block style horizontal-bore housing with exact horizontal bearing bore
/// along `Vec3::Y` and two vertical mounting screw bores along `Vec3::Z`.
#[allow(clippy::too_many_arguments)]
fn build_horizontal_bearing_housing(
    name: &str,
    w: f32,
    depth_y: f32,
    h: f32,
    bore_d: f32,
    bore_z: f32,
    bolt_pitch: f32,
    bolt_d: f32,
) -> BRepSolid {
    let mut s = printed(ops::box_solid(w, depth_y, h, name).unwrap(), name);
    // Horizontal Y bore: `ops::add_bore` with axis = Vec3::Y maps center_xy = [x, -z]
    let mut hspec = ops::BoreSpec::through("seat", [0.0, -bore_z], bore_d);
    hspec.axis = Vec3::Y;
    s = ops::add_bore(&s, hspec).expect("horizontal bearing seat bore");

    if bolt_pitch > 0.0 && bolt_d > 0.0 {
        for (tag, sx) in [
            ("mount_l", -bolt_pitch * 0.5),
            ("mount_r", bolt_pitch * 0.5),
        ] {
            let bspec = ops::BoreSpec::through(tag, [sx, 0.0], bolt_d);
            s = ops::add_bore(&s, bspec).expect("vertical mount bore");
        }
    }
    s
}

/// Build a closed bridge arch with two end piers on `z = 0` and a flat bridge roof spanning
/// `clear_span` mm along X.
fn build_bridge_arch(
    name: &str,
    clear_span: f32,
    pier_w: f32,
    clear_h: f32,
    roof_t: f32,
    depth_y: f32,
) -> BRepSolid {
    let hx = clear_span * 0.5;
    let outer_x = hx + pier_w;
    let top_z = clear_h + roof_t;
    let prof = Profile2D::polygon(&[
        Vec2::new(-outer_x, 0.0),
        Vec2::new(-hx, 0.0),
        Vec2::new(-hx, clear_h),
        Vec2::new(hx, clear_h),
        Vec2::new(hx, 0.0),
        Vec2::new(outer_x, 0.0),
        Vec2::new(outer_x, top_z),
        Vec2::new(-outer_x, top_z),
    ]);
    let ext = ops::extrude(&prof, depth_y, name).expect("bridge extrude");
    let rot = ops::rotate_xyz(&ext, 90.0, 0.0, 0.0);
    printed(ops::translate(&rot, 0.0, depth_y * 0.5, 0.0), name)
}

// ============================================================================
// 51 Valid Reference Assemblies (MARB Reference Taxonomy)
// ============================================================================

fn build_51_valid_assemblies() -> Vec<MarbCase> {
    let cal = default_calibration();
    let mut cases = Vec::with_capacity(51);

    // ------------------------------------------------------------------------
    // Family 1: Pillow-Block Bearing Housings (5 cases)
    // ------------------------------------------------------------------------
    {
        // V01: Flagship 608-2RS Bearing Block (default params)
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        cases.push(MarbCase {
            id: "V01_pillow_block_608_default".into(),
            family: "pillow_block",
            expected: ExpectedOutcome::Valid,
            doc,
            mesh,
            params,
            cal: cal.clone(),
        });

        // V02: Flagship 608-2RS Bearing Block (wider pitch + thicker wall)
        let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("pitch".into(), 62.0);
        params.insert("wall".into(), 6.5);
        params.insert("bore_d".into(), 22.24);
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        cases.push(MarbCase {
            id: "V02_pillow_block_608_heavy".into(),
            family: "pillow_block",
            expected: ExpectedOutcome::Valid,
            doc,
            mesh,
            params,
            cal: cal.clone(),
        });

        // V03..V05: Custom B-rep horizontal bearing blocks (608-2RS & 623-2RS variants)
        let pb_specs = [
            (
                "V03_horiz_housing_608_m4",
                "skf/608-2rs",
                "din912/m4x12",
                56.0,
                14.0,
                32.0,
                22.22,
                16.0,
                42.0,
                4.5,
            ),
            (
                "V04_horiz_housing_623_m3",
                "skf/623-2rs",
                "din912/m3x10",
                36.0,
                10.0,
                18.0,
                10.22,
                9.0,
                24.0,
                3.4,
            ),
            (
                "V05_horiz_housing_623_m4",
                "skf/623-2rs",
                "din912/m4x12",
                42.0,
                12.0,
                20.0,
                10.24,
                10.0,
                28.0,
                4.5,
            ),
        ];
        for (id, b_sku, s_sku, w, dy, h, bore_d, bz, pitch, bolt_d) in pb_specs {
            let housing =
                build_horizontal_bearing_housing("housing", w, dy, h, bore_d, bz, pitch, bolt_d);
            let bspec = lookup_hardware(b_sku).unwrap();
            let bearing = hw_solid(
                b_sku,
                "bearing",
                Vec3::new(0.0, -bspec.length_mm * 0.5, bz),
                Vec3::new(0.0, -1.0, 0.0),
            );
            let s_l = hw_solid(s_sku, "bolt_l", Vec3::new(-pitch * 0.5, 0.0, h), Vec3::Z);
            let s_r = hw_solid(s_sku, "bolt_r", Vec3::new(pitch * 0.5, 0.0, h), Vec3::Z);
            let mesh = ops::combine_solids(id, &[housing, bearing, s_l, s_r], 0.08);
            let doc = declarative_doc(
                id,
                vec![("bearing", b_sku, 1), ("bolts", s_sku, 2)],
                vec!["must fit(bearing in housing.seat, gap: 0.04..0.24 mm)"],
            );
            cases.push(MarbCase {
                id: id.into(),
                family: "pillow_block",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 2: Flanged Bearing Plates (5 cases)
    // ------------------------------------------------------------------------
    {
        let flange_specs = [
            (
                "V06_flange_608_2xm4",
                "skf/608-2rs",
                "din912/m4x12",
                60.0,
                38.0,
                9.0,
                22.22,
                4.5,
                2,
            ),
            (
                "V07_flange_608_4xm3",
                "skf/608-2rs",
                "din912/m3x10",
                52.0,
                52.0,
                9.0,
                22.24,
                3.4,
                4,
            ),
            (
                "V08_flange_623_2xm3",
                "skf/623-2rs",
                "din912/m3x10",
                38.0,
                24.0,
                6.0,
                10.22,
                3.4,
                2,
            ),
            (
                "V09_flange_623_4xm3",
                "skf/623-2rs",
                "din912/m3x10",
                36.0,
                36.0,
                6.0,
                10.20,
                3.4,
                4,
            ),
            (
                "V10_flange_608_2xm5",
                "skf/608-2rs",
                "din912/m5x16",
                68.0,
                42.0,
                10.0,
                22.22,
                5.5,
                2,
            ),
        ];
        for (id, b_sku, s_sku, w, d, h, bore_d, bolt_d, n_bolts) in flange_specs {
            let mut bores: Vec<(&str, [f32; 2], f32, Option<f32>)> =
                vec![("seat", [0.0, 0.0], bore_d, None)];
            let bolt_coords: Vec<(&str, [f32; 2])> = if n_bolts == 2 {
                let bx = w * 0.5 - 8.5;
                vec![("m0", [-bx, 0.0]), ("m1", [bx, 0.0])]
            } else {
                let bx = w * 0.5 - 7.5;
                let by = d * 0.5 - 7.5;
                vec![
                    ("m0", [-bx, -by]),
                    ("m1", [bx, -by]),
                    ("m2", [-bx, by]),
                    ("m3", [bx, by]),
                ]
            };
            for &(bn, xy) in &bolt_coords {
                bores.push((bn, xy, bolt_d, None));
            }
            let plate = build_plate_with_bores("flange", w, d, h, &bores);
            let mut solids = vec![
                plate,
                hw_solid(b_sku, "bearing", Vec3::new(0.0, 0.0, h), Vec3::Z),
            ];
            for &(bn, xy) in &bolt_coords {
                solids.push(hw_solid(s_sku, bn, Vec3::new(xy[0], xy[1], h), Vec3::Z));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(
                id,
                vec![("bearing", b_sku, 1), ("screws", s_sku, n_bolts)],
                vec!["must fit(bearing in flange.seat, gap: 0.04..0.24 mm)"],
            );
            cases.push(MarbCase {
                id: id.into(),
                family: "flanged_bearing_plate",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 3: Electronics Enclosures & Lid Assemblies (5 cases)
    // ------------------------------------------------------------------------
    {
        // V11..V13: Flagship Electronics Enclosure across 3 valid parameter configurations
        let enc_variants = [
            ("V11_enclosure_default", 78.0, 52.0, 26.0, 2.8),
            ("V12_enclosure_compact", 64.0, 44.0, 22.0, 2.6),
            ("V13_enclosure_large", 110.0, 68.0, 34.0, 3.2),
        ];
        for (id, l, w, h, wall) in enc_variants {
            let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("length".into(), l);
            params.insert("width".into(), w);
            params.insert("height".into(), h);
            params.insert("wall".into(), wall);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: id.into(),
                family: "electronics_enclosure",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // V14..V15: Custom 2-piece lidded tray boxes with Ruthex M3/M4 inserts + removable top lid + DIN 912 screws
        let box_variants = [
            (
                "V14_tray_lid_m3",
                "ruthex/rx-m3x5.7",
                "din912/m3x10",
                60.0,
                44.0,
                14.0,
                4.14,
                3.40,
            ),
            (
                "V15_tray_lid_m4",
                "ruthex/rx-m4x8.1",
                "din912/m4x12",
                76.0,
                54.0,
                18.0,
                5.74,
                4.50,
            ),
        ];
        for (id, ins_sku, scr_sku, w, d, bh, ins_d, scr_d) in box_variants {
            let cx = w * 0.5 - 8.0;
            let cy = d * 0.5 - 8.0;
            let corners = [
                ("c0", [-cx, -cy]),
                ("c1", [cx, -cy]),
                ("c2", [-cx, cy]),
                ("c3", [cx, cy]),
            ];
            let ins_bores: Vec<(&str, [f32; 2], f32, Option<f32>)> = corners
                .iter()
                .map(|&(n, xy)| (n, xy, ins_d, Some(9.5_f32.min(bh - 2.0))))
                .collect();
            let body = build_plate_with_bores("body", w, d, bh, &ins_bores);

            let lid_h = 4.0_f32;
            let lid_bores: Vec<(&str, [f32; 2], f32, Option<f32>)> = corners
                .iter()
                .map(|&(n, xy)| (n, xy, scr_d, None))
                .collect();
            let lid_raw = build_plate_with_bores("lid", w, d, lid_h, &lid_bores);
            let lid = ops::translate(&lid_raw, 0.0, 0.0, bh + 0.15).with_meta(
                "Removable Lid",
                "PETG",
                PartKind::Printed,
                [0.45, 0.55, 0.65],
                Vec3::new(0.0, 0.0, 28.0),
                1.27,
            );

            let mut solids = vec![body, lid];
            for &(cn, xy) in &corners {
                solids.push(hw_solid(
                    ins_sku,
                    &format!("ins_{cn}"),
                    Vec3::new(xy[0], xy[1], bh),
                    Vec3::Z,
                ));
                solids.push(hw_solid(
                    scr_sku,
                    &format!("scr_{cn}"),
                    Vec3::new(xy[0], xy[1], bh + 0.15 + lid_h),
                    Vec3::Z,
                ));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(
                id,
                vec![("inserts", ins_sku, 4), ("screws", scr_sku, 4)],
                vec![],
            );
            cases.push(MarbCase {
                id: id.into(),
                family: "electronics_enclosure",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 4: NEMA / Stepper Motor Mount Plates (4 cases)
    // ------------------------------------------------------------------------
    {
        let motor_specs = [
            (
                "V16_nema17_mount_m3",
                46.0,
                6.0,
                22.24,
                31.0,
                "din912/m3x10",
                3.40,
            ),
            (
                "V17_nema17_thick_m3",
                50.0,
                8.0,
                22.24,
                31.0,
                "din912/m3x20",
                3.40,
            ),
            (
                "V18_nema23_mount_m4",
                64.0,
                8.0,
                38.40,
                47.14,
                "din912/m4x12",
                4.50,
            ),
            (
                "V19_nema23_mount_m5",
                68.0,
                10.0,
                38.40,
                47.14,
                "din912/m5x16",
                5.50,
            ),
        ];
        for (id, size, h, pilot_d, pitch, sku, bolt_d) in motor_specs {
            let hp = pitch * 0.5;
            let corners = [
                ("b0", [-hp, -hp]),
                ("b1", [hp, -hp]),
                ("b2", [-hp, hp]),
                ("b3", [hp, hp]),
            ];
            let mut bores: Vec<(&str, [f32; 2], f32, Option<f32>)> =
                vec![("pilot", [0.0, 0.0], pilot_d, None)];
            for &(n, xy) in &corners {
                bores.push((n, xy, bolt_d, None));
            }
            let plate = build_plate_with_bores("mount", size, size, h, &bores);
            let mut solids = vec![plate];
            for &(n, xy) in &corners {
                solids.push(hw_solid(sku, n, Vec3::new(xy[0], xy[1], h), Vec3::Z));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(id, vec![("bolts", sku, 4)], vec![]);
            cases.push(MarbCase {
                id: id.into(),
                family: "motor_mount",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 5: Flanged Shaft Couplings (4 cases)
    // ------------------------------------------------------------------------
    {
        let coup_specs = [
            (
                "V20_coupling_d38_m3",
                38.0,
                8.0,
                8.22,
                13.0,
                "din912/m3x10",
                3.40,
            ),
            (
                "V21_coupling_d44_m4",
                44.0,
                10.0,
                10.22,
                16.0,
                "din912/m4x12",
                4.50,
            ),
            (
                "V22_coupling_d52_m5",
                52.0,
                10.0,
                12.22,
                19.0,
                "din912/m5x16",
                5.50,
            ),
            (
                "V23_coupling_pinned",
                42.0,
                9.0,
                8.22,
                14.0,
                "din912/m3x10",
                3.40,
            ),
        ];
        for (idx, &(id, od, h, shaft_d, r_bolt, sku, bolt_d)) in coup_specs.iter().enumerate() {
            let mut disc = printed(ops::cylinder_solid(od, h, "hub").unwrap(), "hub");
            disc = ops::add_bore(&disc, ops::BoreSpec::through("shaft", [0.0, 0.0], shaft_d))
                .expect("coupling shaft bore");
            let mut solids = Vec::new();
            let mut bought = vec![("bolts", sku, 2)];

            for (tag, sx) in [("bolt_l", -r_bolt), ("bolt_r", r_bolt)] {
                disc = ops::add_bore(&disc, ops::BoreSpec::through(tag, [sx, 0.0], bolt_d))
                    .expect("coupling bolt bore");
                solids.push(hw_solid(sku, tag, Vec3::new(sx, 0.0, h), Vec3::Z));
            }
            if idx == 3 {
                // Add 2 DIN 6325 alignment dowel pins on ±Y
                bought.push(("pins", "din6325/d3x16-steel", 2));
                for (tag, sy) in [("pin_f", -r_bolt), ("pin_b", r_bolt)] {
                    disc =
                        ops::add_bore(&disc, ops::BoreSpec::through(tag, [0.0, sy], DOWEL_BORE_D))
                            .expect("coupling dowel bore");
                    solids.push(hw_solid(
                        "din6325/d3x16-steel",
                        tag,
                        Vec3::new(0.0, sy, h * 0.5),
                        Vec3::Z,
                    ));
                }
            }
            solids.insert(0, disc);
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(id, bought, vec![]);
            cases.push(MarbCase {
                id: id.into(),
                family: "flanged_coupling",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 6: Stacked Gear / Bushing Brackets (4 cases)
    // ------------------------------------------------------------------------
    {
        let gear_specs = [
            (
                "V24_bushing_bracket_608_m3",
                "skf/608-2rs",
                "ruthex/rx-m3x5.7",
                62.0,
                36.0,
                9.0,
                22.22,
                4.14,
            ),
            (
                "V25_bushing_bracket_623_m3",
                "skf/623-2rs",
                "ruthex/rx-m3x5.7",
                44.0,
                26.0,
                8.0,
                10.22,
                4.14,
            ),
            (
                "V26_bushing_bracket_608_m4",
                "skf/608-2rs",
                "ruthex/rx-m4x8.1",
                68.0,
                40.0,
                11.0,
                22.24,
                5.74,
            ),
            (
                "V27_bushing_bracket_623_m25",
                "skf/623-2rs",
                "ruthex/rx-m2.5x4",
                40.0,
                24.0,
                7.0,
                10.20,
                3.34,
            ),
        ];
        for (id, b_sku, ins_sku, w, d, h, bore_d, ins_d) in gear_specs {
            let ix = w * 0.5 - 8.0;
            let plate = build_plate_with_bores(
                "bracket",
                w,
                d,
                h,
                &[
                    ("seat", [0.0, 0.0], bore_d, None),
                    ("ins_l", [-ix, 0.0], ins_d, None),
                    ("ins_r", [ix, 0.0], ins_d, None),
                ],
            );
            let solids = vec![
                plate,
                hw_solid(b_sku, "bearing", Vec3::new(0.0, 0.0, h), Vec3::Z),
                hw_solid(ins_sku, "ins_l", Vec3::new(-ix, 0.0, h), Vec3::Z),
                hw_solid(ins_sku, "ins_r", Vec3::new(ix, 0.0, h), Vec3::Z),
            ];
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(
                id,
                vec![("bearing", b_sku, 1), ("inserts", ins_sku, 2)],
                vec![],
            );
            cases.push(MarbCase {
                id: id.into(),
                family: "bushing_bracket",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 7: Desk & Frame Cable Clamps (4 cases)
    // ------------------------------------------------------------------------
    {
        // V28: Flagship Cable Clip (default)
        let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
        let params = doc.current_params();
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        cases.push(MarbCase {
            id: "V28_cable_clip_default".into(),
            family: "cable_clamp",
            expected: ExpectedOutcome::Valid,
            doc,
            mesh,
            params,
            cal: cal.clone(),
        });

        // V29: Flagship Cable Clip (wider / thicker desk)
        let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
        let mut params = doc.current_params();
        params.insert("desk".into(), 30.0);
        params.insert("width".into(), 22.0);
        let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
        cases.push(MarbCase {
            id: "V29_cable_clip_wide".into(),
            family: "cable_clamp",
            expected: ExpectedOutcome::Valid,
            doc,
            mesh,
            params,
            cal: cal.clone(),
        });

        // V30..V31: 2-piece bolted cable saddle clamps (base with Ruthex inserts + top saddle cap + screws)
        let clamp_specs = [
            (
                "V30_saddle_clamp_m3",
                "ruthex/rx-m3x5.7",
                "din912/m3x10",
                42.0,
                18.0,
                10.0,
                4.14,
                3.40,
            ),
            (
                "V31_saddle_clamp_m4",
                "ruthex/rx-m4x8.1",
                "din912/m4x12",
                52.0,
                22.0,
                12.0,
                5.74,
                4.50,
            ),
        ];
        for (id, ins_sku, scr_sku, w, d, bh, ins_d, scr_d) in clamp_specs {
            let ex = w * 0.5 - 7.0;
            let base = build_plate_with_bores(
                "clamp_base",
                w,
                d,
                bh,
                &[
                    ("ins_l", [-ex, 0.0], ins_d, Some(bh - 2.0)),
                    ("ins_r", [ex, 0.0], ins_d, Some(bh - 2.0)),
                ],
            );
            let cap_h = 4.0_f32;
            let cap_raw = build_plate_with_bores(
                "clamp_cap",
                w,
                d,
                cap_h,
                &[
                    ("s_l", [-ex, 0.0], scr_d, None),
                    ("s_r", [ex, 0.0], scr_d, None),
                ],
            );
            let cap = ops::translate(&cap_raw, 0.0, 0.0, bh + 0.15).with_meta(
                "Clamp Cap",
                "PETG",
                PartKind::Printed,
                [0.40, 0.62, 0.58],
                Vec3::new(0.0, 0.0, 24.0),
                1.27,
            );
            let solids = vec![
                base,
                cap,
                hw_solid(ins_sku, "ins_l", Vec3::new(-ex, 0.0, bh), Vec3::Z),
                hw_solid(ins_sku, "ins_r", Vec3::new(ex, 0.0, bh), Vec3::Z),
                hw_solid(
                    scr_sku,
                    "scr_l",
                    Vec3::new(-ex, 0.0, bh + 0.15 + cap_h),
                    Vec3::Z,
                ),
                hw_solid(
                    scr_sku,
                    "scr_r",
                    Vec3::new(ex, 0.0, bh + 0.15 + cap_h),
                    Vec3::Z,
                ),
            ];
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(
                id,
                vec![("inserts", ins_sku, 2), ("screws", scr_sku, 2)],
                vec![],
            );
            cases.push(MarbCase {
                id: id.into(),
                family: "cable_clamp",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 8: Dual-Bearing Linear Carriages (4 cases)
    // ------------------------------------------------------------------------
    {
        let carriage_specs = [
            (
                "V32_dual_carriage_608_vert",
                "skf/608-2rs",
                "din912/m4x12",
                78.0,
                36.0,
                9.0,
                22.22,
                4.5,
                18.0,
                false,
            ),
            (
                "V33_dual_carriage_623_vert",
                "skf/623-2rs",
                "din912/m3x10",
                58.0,
                24.0,
                6.0,
                10.22,
                3.4,
                11.0,
                false,
            ),
            (
                "V34_dual_carriage_623_horiz",
                "skf/623-2rs",
                "din912/m3x10",
                52.0,
                10.0,
                18.0,
                10.22,
                3.4,
                10.0,
                true,
            ),
            (
                "V35_dual_carriage_608_m5",
                "skf/608-2rs",
                "din912/m5x16",
                84.0,
                40.0,
                10.0,
                22.24,
                5.5,
                20.0,
                false,
            ),
        ];
        for (id, b_sku, s_sku, w, d, h, bore_d, bolt_d, bx_off, is_horiz) in carriage_specs {
            let mut solids = Vec::new();
            if is_horiz {
                let mut block = printed(ops::box_solid(w, d, h, "carriage").unwrap(), "carriage");
                let bspec = lookup_hardware(b_sku).unwrap();
                for (tag, sx) in [("seat_l", -bx_off), ("seat_r", bx_off)] {
                    let mut hs = ops::BoreSpec::through(tag, [sx, -9.0], bore_d);
                    hs.axis = Vec3::Y;
                    block = ops::add_bore(&block, hs).expect("carriage horiz bore");
                    solids.push(hw_solid(
                        b_sku,
                        tag,
                        Vec3::new(sx, -bspec.length_mm * 0.5, 9.0),
                        Vec3::new(0.0, -1.0, 0.0),
                    ));
                }
                let mx = w * 0.5 - 5.5;
                for (tag, sx) in [("bolt_l", -mx), ("bolt_r", mx)] {
                    block = ops::add_bore(&block, ops::BoreSpec::through(tag, [sx, 0.0], bolt_d))
                        .expect("carriage bolt bore");
                    solids.push(hw_solid(s_sku, tag, Vec3::new(sx, 0.0, h), Vec3::Z));
                }
                solids.insert(0, block);
            } else {
                let mx = w * 0.5 - 6.5;
                let plate = build_plate_with_bores(
                    "carriage",
                    w,
                    d,
                    h,
                    &[
                        ("seat_l", [-bx_off, 0.0], bore_d, None),
                        ("seat_r", [bx_off, 0.0], bore_d, None),
                        ("bolt_l", [-mx, 0.0], bolt_d, None),
                        ("bolt_r", [mx, 0.0], bolt_d, None),
                    ],
                );
                solids.push(plate);
                solids.push(hw_solid(
                    b_sku,
                    "bearing_l",
                    Vec3::new(-bx_off, 0.0, h),
                    Vec3::Z,
                ));
                solids.push(hw_solid(
                    b_sku,
                    "bearing_r",
                    Vec3::new(bx_off, 0.0, h),
                    Vec3::Z,
                ));
                solids.push(hw_solid(s_sku, "bolt_l", Vec3::new(-mx, 0.0, h), Vec3::Z));
                solids.push(hw_solid(s_sku, "bolt_r", Vec3::new(mx, 0.0, h), Vec3::Z));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(
                id,
                vec![("bearings", b_sku, 2), ("bolts", s_sku, 2)],
                vec![],
            );
            cases.push(MarbCase {
                id: id.into(),
                family: "dual_bearing_carriage",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 9: Magnetic Lid & Door Latches (4 cases)
    // ------------------------------------------------------------------------
    {
        let mag_specs = [
            (
                "V36_mag_latch_6x3_single",
                "magnet/n52-6x3",
                24.0,
                20.0,
                6.0,
                6.24,
                1,
            ),
            (
                "V37_mag_latch_8x3_single",
                "magnet/n52-8x3",
                28.0,
                22.0,
                6.0,
                8.24,
                1,
            ),
            (
                "V38_mag_latch_6x3_pair",
                "magnet/n52-6x3",
                44.0,
                20.0,
                6.5,
                6.24,
                2,
            ),
            (
                "V39_mag_latch_8x3_pair",
                "magnet/n52-8x3",
                52.0,
                24.0,
                6.5,
                8.24,
                2,
            ),
        ];
        for (id, sku, w, d, h, bore_d, qty) in mag_specs {
            let coords: Vec<(&str, [f32; 2])> = if qty == 1 {
                vec![("mag0", [0.0, 0.0])]
            } else {
                vec![("mag0", [-w * 0.25, 0.0]), ("mag1", [w * 0.25, 0.0])]
            };
            let bores: Vec<(&str, [f32; 2], f32, Option<f32>)> = coords
                .iter()
                .map(|&(n, xy)| (n, xy, bore_d, Some(3.2)))
                .collect();
            let base = build_plate_with_bores("latch_base", w, d, h, &bores);
            let mut solids = vec![base];
            for &(n, xy) in &coords {
                solids.push(hw_solid(sku, n, Vec3::new(xy[0], xy[1], h), Vec3::Z));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(id, vec![("magnets", sku, qty)], vec![]);
            cases.push(MarbCase {
                id: id.into(),
                family: "magnetic_latch",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 10: PCB Standoff & Spacer Stacks (4 cases — covering Ruthex M2/M2.5/M3/M5!)
    // ------------------------------------------------------------------------
    {
        let standoff_specs = [
            (
                "V40_standoff_stack_m2",
                "ruthex/rx-m2x4",
                36.0,
                28.0,
                7.0,
                3.34,
            ),
            (
                "V41_standoff_stack_m25",
                "ruthex/rx-m2.5x4",
                40.0,
                30.0,
                7.0,
                3.34,
            ),
            (
                "V42_standoff_stack_m3",
                "ruthex/rx-m3x5.7",
                48.0,
                36.0,
                9.0,
                4.14,
            ),
            (
                "V43_standoff_stack_m5",
                "ruthex/rx-m5x9.5",
                64.0,
                48.0,
                12.0,
                6.54,
            ),
        ];
        for (id, ins_sku, w, d, h, ins_d) in standoff_specs {
            let cx = w * 0.5 - 8.0;
            let cy = d * 0.5 - 8.0;
            let pts = [
                ("p0", [-cx, -cy]),
                ("p1", [cx, -cy]),
                ("p2", [-cx, cy]),
                ("p3", [cx, cy]),
            ];
            let bores: Vec<(&str, [f32; 2], f32, Option<f32>)> =
                pts.iter().map(|&(n, xy)| (n, xy, ins_d, None)).collect();
            let deck = build_plate_with_bores("standoff_deck", w, d, h, &bores);
            let mut solids = vec![deck];
            for &(n, xy) in &pts {
                solids.push(hw_solid(ins_sku, n, Vec3::new(xy[0], xy[1], h), Vec3::Z));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(id, vec![("inserts", ins_sku, 4)], vec![]);
            cases.push(MarbCase {
                id: id.into(),
                family: "standoff_stack",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 11: Dowel-Pinned Fixture Jigs (4 cases)
    // ------------------------------------------------------------------------
    {
        let jig_specs = [
            ("V44_dowel_jig_2pin", 48.0, 26.0, 10.0, 16.0, false),
            ("V45_dowel_jig_wide", 64.0, 32.0, 12.0, 22.0, false),
            ("V46_dowel_jig_with_m4", 56.0, 30.0, 10.0, 18.0, true),
            ("V47_dowel_jig_compact", 38.0, 22.0, 9.0, 12.0, false),
        ];
        for (id, w, d, h, px, with_bolt) in jig_specs {
            let mut bores: Vec<(&str, [f32; 2], f32, Option<f32>)> = vec![
                ("pin_l", [-px, 0.0], DOWEL_BORE_D, None),
                ("pin_r", [px, 0.0], DOWEL_BORE_D, None),
            ];
            let mut bought = vec![("pins", "din6325/d3x16-steel", 2)];
            if with_bolt {
                bores.push(("clamp_bolt", [0.0, 0.0], 4.50, None));
                bought.push(("bolt", "din912/m4x12", 1));
            }
            let jig = build_plate_with_bores("jig", w, d, h, &bores);
            let mut solids = vec![
                jig,
                hw_solid(
                    "din6325/d3x16-steel",
                    "pin_l",
                    Vec3::new(-px, 0.0, h * 0.5),
                    Vec3::Z,
                ),
                hw_solid(
                    "din6325/d3x16-steel",
                    "pin_r",
                    Vec3::new(px, 0.0, h * 0.5),
                    Vec3::Z,
                ),
            ];
            if with_bolt {
                solids.push(hw_solid(
                    "din912/m4x12",
                    "clamp_bolt",
                    Vec3::new(0.0, 0.0, h),
                    Vec3::Z,
                ));
            }
            let mesh = ops::combine_solids(id, &solids, 0.08);
            let doc = declarative_doc(id, bought, vec![]);
            cases.push(MarbCase {
                id: id.into(),
                family: "dowel_fixture_jig",
                expected: ExpectedOutcome::Valid,
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ------------------------------------------------------------------------
    // Family 12: Sensor Brackets, Supported Bridges & 5-Min Calibration Coupon (4 cases)
    // ------------------------------------------------------------------------
    {
        // V48: 5-Minute Calibration Coupon itself!
        let coupon_mesh = build_calibration_coupon("Bambu Lab P1S", 0.4);
        cases.push(MarbCase {
            id: "V48_calibration_coupon".into(),
            family: "brackets_and_coupon",
            expected: ExpectedOutcome::Valid,
            doc: declarative_doc("V48_calibration_coupon", vec![], vec![]),
            mesh: coupon_mesh,
            params: BTreeMap::new(),
            cal: cal.clone(),
        });

        // V49: Clean 12 mm supported bridge bracket (<= 25 mm bridge limit!)
        let bridge_12 = build_bridge_arch("arch", 12.0, 6.0, 8.0, 3.0, 16.0);
        let mesh_49 = ops::combine_solids("V49_bridged_mount_12mm", &[bridge_12], 0.08);
        cases.push(MarbCase {
            id: "V49_bridged_mount_12mm".into(),
            family: "brackets_and_coupon",
            expected: ExpectedOutcome::Valid,
            doc: declarative_doc("V49_bridged_mount_12mm", vec![], vec![]),
            mesh: mesh_49,
            params: BTreeMap::new(),
            cal: cal.clone(),
        });

        // V50: Open-access sensor bracket with Ruthex M3 insert + M3 screw in separate flange
        let plate50 = build_plate_with_bores(
            "sensor_plate",
            52.0,
            24.0,
            8.0,
            &[
                ("ins", [-14.0, 0.0], 4.14, None),
                ("bolt", [14.0, 0.0], 3.40, None),
            ],
        );
        let mesh_50 = ops::combine_solids(
            "V50_sensor_bracket",
            &[
                plate50,
                hw_solid(
                    "ruthex/rx-m3x5.7",
                    "ins",
                    Vec3::new(-14.0, 0.0, 8.0),
                    Vec3::Z,
                ),
                hw_solid("din912/m3x10", "bolt", Vec3::new(14.0, 0.0, 8.0), Vec3::Z),
            ],
            0.08,
        );
        cases.push(MarbCase {
            id: "V50_sensor_bracket".into(),
            family: "brackets_and_coupon",
            expected: ExpectedOutcome::Valid,
            doc: declarative_doc(
                "V50_sensor_bracket",
                vec![("ins", "ruthex/rx-m3x5.7", 1), ("bolt", "din912/m3x10", 1)],
                vec![],
            ),
            mesh: mesh_50,
            params: BTreeMap::new(),
            cal: cal.clone(),
        });

        // V51: Open-top thick-wall sensor tray (2.8 mm wall, 2.8 mm floor) with 2 Ruthex M4 bosses
        let outer = printed(ops::box_solid(60.0, 40.0, 16.0, "tray").unwrap(), "tray");
        let shelled = ops::shell_open_top(&outer, 2.8, 2.8).expect("shell tray");
        let mesh_51 = ops::combine_solids("V51_shelled_sensor_tray", &[shelled], 0.08);
        cases.push(MarbCase {
            id: "V51_shelled_sensor_tray".into(),
            family: "brackets_and_coupon",
            expected: ExpectedOutcome::Valid,
            doc: declarative_doc("V51_shelled_sensor_tray", vec![], vec![]),
            mesh: mesh_51,
            params: BTreeMap::new(),
            cal,
        });
    }

    assert_eq!(
        cases.len(),
        51,
        "must construct exactly 51 valid reference assemblies"
    );
    cases
}

// ============================================================================
// 50 Controlled Perturbed / Broken Assemblies (6 MARB Defect Classes)
// ============================================================================

fn build_50_perturbed_assemblies() -> Vec<MarbCase> {
    let cal = default_calibration();
    let mut cases = Vec::with_capacity(50);

    // ========================================================================
    // Defect Class 1: 12 Volumetric Solid-to-Solid Clashes (#CLASH!)
    // ========================================================================
    {
        // D01..D04: Printed-to-printed volumetric overlaps
        let pp_overlaps = [
            ("D01_clash_overlapping_blocks", 10.0, 0.0, 0.0),
            ("D02_clash_stacked_plates_z", 0.0, 0.0, 5.0),
            ("D03_clash_corner_intersect", 12.0, 10.0, 0.0),
            ("D04_clash_collar_penetrating_base", 6.0, 0.0, 2.0),
        ];
        for (id, dx, dy, dz) in pp_overlaps {
            let a = printed(
                ops::box_solid(24.0, 24.0, 10.0, "part_a").unwrap(),
                "part_a",
            );
            let b_raw = printed(
                ops::box_solid(24.0, 24.0, 10.0, "part_b").unwrap(),
                "part_b",
            );
            let b = ops::translate(&b_raw, dx, dy, dz);
            let mesh = ops::combine_solids(id, &[a, b], 0.08);
            cases.push(MarbCase {
                id: id.into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc(id, vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D05: Bearing block narrow bolt pitch clashing M4 heads into bearing tower
        {
            let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("pitch".into(), 36.0);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D05_clash_bearing_block_narrow_pitch".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // D06: Screw shank piercing solid unbored plate (with bore offset so it clashes)
        {
            let plate = build_plate_with_bores(
                "plate",
                40.0,
                26.0,
                8.0,
                &[("hole", [-12.0, 0.0], 4.5, None)],
            );
            let screw = hw_solid("din912/m4x12", "bolt", Vec3::new(10.0, 0.0, 8.0), Vec3::Z);
            let mesh = ops::combine_solids("D06_clash_screw_in_solid_wall", &[plate, screw], 0.08);
            cases.push(MarbCase {
                id: "D06_clash_screw_in_solid_wall".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc(
                    "D06_clash_screw_in_solid_wall",
                    vec![("bolt", "din912/m4x12", 1)],
                    vec![],
                ),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D07: Bearing shifted laterally into flange solid wall
        {
            let plate = build_plate_with_bores(
                "flange",
                54.0,
                44.0,
                8.0,
                &[("seat", [0.0, 0.0], 22.22, None)],
            );
            let bearing = hw_solid("skf/608-2rs", "bearing", Vec3::new(6.0, 0.0, 8.0), Vec3::Z);
            let mesh = ops::combine_solids("D07_clash_offset_bearing", &[plate, bearing], 0.08);
            cases.push(MarbCase {
                id: "D07_clash_offset_bearing".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc(
                    "D07_clash_offset_bearing",
                    vec![("bearing", "skf/608-2rs", 1)],
                    vec![],
                ),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D08: Dowel pin shifted into solid block wall
        {
            let jig = build_plate_with_bores(
                "jig",
                44.0,
                26.0,
                10.0,
                &[("pin_hole", [-12.0, 0.0], DOWEL_BORE_D, None)],
            );
            let pin = hw_solid(
                "din6325/d3x16-steel",
                "pin",
                Vec3::new(10.0, 0.0, 5.0),
                Vec3::Z,
            );
            let mesh = ops::combine_solids("D08_clash_offset_dowel_pin", &[jig, pin], 0.08);
            cases.push(MarbCase {
                id: "D08_clash_offset_dowel_pin".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc(
                    "D08_clash_offset_dowel_pin",
                    vec![("pin", "din6325/d3x16-steel", 1)],
                    vec![],
                ),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D09..D12: Bought-to-bought & multi-part interferences
        {
            // D09: Two M4 bolts placed too close (heads collide)
            let plate = build_plate_with_bores(
                "plate",
                36.0,
                24.0,
                8.0,
                &[
                    ("b0", [-2.2, 0.0], 4.5, None),
                    ("b1", [2.2, 0.0], 4.5, None),
                ],
            );
            let s0 = hw_solid("din912/m4x12", "s0", Vec3::new(-2.2, 0.0, 8.0), Vec3::Z);
            let s1 = hw_solid("din912/m4x12", "s1", Vec3::new(2.2, 0.0, 8.0), Vec3::Z);
            let mesh = ops::combine_solids("D09_clash_bolt_heads", &[plate, s0, s1], 0.08);
            cases.push(MarbCase {
                id: "D09_clash_bolt_heads".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc(
                    "D09_clash_bolt_heads",
                    vec![("bolts", "din912/m4x12", 2)],
                    vec![],
                ),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });

            // D10: Two overlapping 608-2RS bearings colliding laterally & axially
            let plate = build_plate_with_bores(
                "plate",
                46.0,
                46.0,
                10.0,
                &[("seat", [0.0, 0.0], 22.22, None)],
            );
            let b0 = hw_solid("skf/608-2rs", "b0", Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
            let b1 = hw_solid("skf/608-2rs", "b1", Vec3::new(3.0, 0.0, 7.0), Vec3::Z);
            let mesh =
                ops::combine_solids("D10_clash_overlapping_bearings", &[plate, b0, b1], 0.08);
            cases.push(MarbCase {
                id: "D10_clash_overlapping_bearings".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc("D10_clash_overlapping_bearings", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });

            // D11: Two overlapping N52 8×3 magnets colliding radially
            let base = build_plate_with_bores(
                "base",
                36.0,
                26.0,
                6.0,
                &[("m0", [0.0, 0.0], 8.24, Some(3.2))],
            );
            let m0 = hw_solid("magnet/n52-8x3", "m0", Vec3::new(0.0, 0.0, 6.0), Vec3::Z);
            let m1 = hw_solid("magnet/n52-8x3", "m1", Vec3::new(3.0, 0.0, 6.0), Vec3::Z);
            let mesh = ops::combine_solids("D11_clash_overlapping_magnets", &[base, m0, m1], 0.08);
            cases.push(MarbCase {
                id: "D11_clash_overlapping_magnets".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc("D11_clash_overlapping_magnets", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });

            // D12: M5 screw colliding with orthogonal horizontal dowel pin inside block
            let mut blk = printed(ops::box_solid(30.0, 24.0, 16.0, "blk").unwrap(), "blk");
            blk = ops::add_bore(&blk, ops::BoreSpec::through("v_bolt", [0.0, 0.0], 5.5)).unwrap();
            let mut hpin = ops::BoreSpec::through("h_pin", [0.0, -8.0], DOWEL_BORE_D);
            hpin.axis = Vec3::Y;
            blk = ops::add_bore(&blk, hpin).unwrap();
            let screw = hw_solid("din912/m5x16", "screw", Vec3::new(0.0, 0.0, 16.0), Vec3::Z);
            let pin = hw_solid(
                "din6325/d3x16-steel",
                "pin",
                Vec3::new(0.0, 0.0, 8.0),
                Vec3::Y,
            );
            let mesh =
                ops::combine_solids("D12_clash_crossing_bolt_and_pin", &[blk, screw, pin], 0.08);
            cases.push(MarbCase {
                id: "D12_clash_crossing_bolt_and_pin".into(),
                family: "defect_clash",
                expected: ExpectedOutcome::Defect(DefectClass::Clash),
                doc: declarative_doc("D12_clash_crossing_bolt_and_pin", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ========================================================================
    // Defect Class 2: 10 Binding or Too-Loose Bore Fits (#FIT!)
    // ========================================================================
    {
        // D13..D15: Tight vertical bores (608-2RS, Ruthex M3 insert, N52 8×3 magnet)
        let tight_vert = [
            ("D13_fit_tight_vert_608", "skf/608-2rs", 44.0, 8.0, 22.05),
            (
                "D14_fit_tight_vert_ruthex_m3",
                "ruthex/rx-m3x5.7",
                24.0,
                8.0,
                3.80,
            ),
            (
                "D15_fit_tight_vert_magnet_8x3",
                "magnet/n52-8x3",
                28.0,
                6.0,
                8.02,
            ),
        ];
        for (id, sku, w, h, bore_d) in tight_vert {
            let plate =
                build_plate_with_bores("plate", w, w, h, &[("seat", [0.0, 0.0], bore_d, None)]);
            let mesh = ops::combine_solids(id, &[plate], 0.08);
            let doc = declarative_doc(id, vec![("hw", sku, 1)], vec!["must fit(hw in plate.seat)"]);
            cases.push(MarbCase {
                id: id.into(),
                family: "defect_fit",
                expected: ExpectedOutcome::Defect(DefectClass::Fit),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D16..D18: Loose vertical bores (623-2RS, DIN 912 M4 screw, Ruthex M4 insert)
        let loose_vert = [
            ("D16_fit_loose_vert_623", "skf/623-2rs", 32.0, 8.0, 10.65),
            (
                "D17_fit_loose_vert_m4_screw",
                "din912/m4x12",
                28.0,
                8.0,
                5.20,
            ),
            (
                "D18_fit_loose_vert_ruthex_m4",
                "ruthex/rx-m4x8.1",
                30.0,
                10.0,
                6.25,
            ),
        ];
        for (id, sku, w, h, bore_d) in loose_vert {
            let plate =
                build_plate_with_bores("plate", w, w, h, &[("seat", [0.0, 0.0], bore_d, None)]);
            let mesh = ops::combine_solids(id, &[plate], 0.08);
            let doc = declarative_doc(id, vec![("hw", sku, 1)], vec!["must fit(hw in plate.seat)"]);
            cases.push(MarbCase {
                id: id.into(),
                family: "defect_fit",
                expected: ExpectedOutcome::Defect(DefectClass::Fit),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D19: Tight horizontal 608-2RS bearing block (`bore_d = 22.05 mm`)
        {
            let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("bore_d".into(), 22.05);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D19_fit_tight_horiz_608".into(),
                family: "defect_fit",
                expected: ExpectedOutcome::Defect(DefectClass::Fit),
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // D20: Tight horizontal 623-2RS bearing block
        {
            let h =
                build_horizontal_bearing_housing("housing", 34.0, 10.0, 18.0, 10.06, 9.0, 0.0, 0.0);
            let mesh = ops::combine_solids("D20_fit_tight_horiz_623", &[h], 0.08);
            let doc = declarative_doc(
                "D20_fit_tight_horiz_623",
                vec![("bearing", "skf/623-2rs", 1)],
                vec!["must fit(bearing in housing.seat, gap: 0.04..0.24 mm)"],
            );
            cases.push(MarbCase {
                id: "D20_fit_tight_horiz_623".into(),
                family: "defect_fit",
                expected: ExpectedOutcome::Defect(DefectClass::Fit),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D21: Loose horizontal 608-2RS bearing block (`bore_d = 22.80 mm`)
        {
            let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("bore_d".into(), 22.80);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D21_fit_loose_horiz_608".into(),
                family: "defect_fit",
                expected: ExpectedOutcome::Defect(DefectClass::Fit),
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // D22: 1-to-1 Bore Metrology defect (2 bearings required, only 1 unique bore cut!)
        {
            let plate = build_plate_with_bores(
                "plate",
                60.0,
                44.0,
                8.0,
                &[("seat", [0.0, 0.0], 22.22, None)],
            );
            let mesh = ops::combine_solids("D22_fit_duplicate_bore_claim", &[plate], 0.08);
            let doc = declarative_doc(
                "D22_fit_duplicate_bore_claim",
                vec![("bearings", "skf/608-2rs", 2)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D22_fit_duplicate_bore_claim".into(),
                family: "defect_fit",
                expected: ExpectedOutcome::Defect(DefectClass::Fit),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ========================================================================
    // Defect Class 3: 8 Missing Horizontal/Vertical Calibration / Stale (#CAL!)
    // ========================================================================
    {
        let mut vert_only_cal = cal.clone();
        vert_only_cal.horizontal_bore = None;
        vert_only_cal.angled_bore = None;

        let mut horiz_only_cal = cal.clone();
        horiz_only_cal.vertical_bore = None;
        horiz_only_cal.angled_bore = None;

        // D23: BearingBlock (horizontal seat) with vertical-only calibration -> MUST NOT inherit!
        {
            let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
            let params = doc.current_params();
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D23_cal_horiz_missing_bearing_block".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params,
                cal: vert_only_cal.clone(),
            });
        }

        // D24: Declarative horizontal 623-2RS block with vertical-only calibration
        {
            let h =
                build_horizontal_bearing_housing("housing", 36.0, 10.0, 18.0, 10.22, 9.0, 0.0, 0.0);
            let mesh = ops::combine_solids("D24_cal_horiz_missing_623", &[h], 0.08);
            let doc = declarative_doc(
                "D24_cal_horiz_missing_623",
                vec![("bearing", "skf/623-2rs", 1)],
                vec!["must fit(bearing in housing.seat)"],
            );
            cases.push(MarbCase {
                id: "D24_cal_horiz_missing_623".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: vert_only_cal.clone(),
            });
        }

        // D25: CableClip (horizontal hinge bore) with vertical-only calibration
        {
            let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
            let params = doc.current_params();
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D25_cal_horiz_missing_cable_clip".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params,
                cal: vert_only_cal.clone(),
            });
        }

        // D26: Horizontal dowel pin block with vertical-only calibration
        {
            let mut blk = printed(ops::box_solid(24.0, 14.0, 16.0, "blk").unwrap(), "blk");
            let mut hs = ops::BoreSpec::through("pin_bore", [0.0, -8.0], DOWEL_BORE_D);
            hs.axis = Vec3::Y;
            blk = ops::add_bore(&blk, hs).unwrap();
            let mesh = ops::combine_solids("D26_cal_horiz_missing_dowel", &[blk], 0.08);
            let doc = declarative_doc(
                "D26_cal_horiz_missing_dowel",
                vec![("pin", "din6325/d3x16-steel", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D26_cal_horiz_missing_dowel".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: vert_only_cal,
            });
        }

        // D27: ElectronicsEnclosure (vertical bores) with horizontal-only calibration
        {
            let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
            let params = doc.current_params();
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D27_cal_vert_missing_enclosure".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params,
                cal: horiz_only_cal.clone(),
            });
        }

        // D28: Declarative vertical flange plate with horizontal-only calibration
        {
            let plate = build_plate_with_bores(
                "flange",
                44.0,
                44.0,
                8.0,
                &[("seat", [0.0, 0.0], 22.22, None)],
            );
            let mesh = ops::combine_solids("D28_cal_vert_missing_flange", &[plate], 0.08);
            let doc = declarative_doc(
                "D28_cal_vert_missing_flange",
                vec![("bearing", "skf/608-2rs", 1)],
                vec!["must fit(bearing in flange.seat)"],
            );
            cases.push(MarbCase {
                id: "D28_cal_vert_missing_flange".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: horiz_only_cal,
            });
        }

        // D29: Missing calibration date (`calibrated_date == ""`)
        {
            let mut no_date_cal = cal.clone();
            no_date_cal.calibrated_date.clear();
            let plate = build_plate_with_bores(
                "plate",
                36.0,
                36.0,
                8.0,
                &[("seat", [0.0, 0.0], 10.22, None)],
            );
            let mesh = ops::combine_solids("D29_cal_missing_date", &[plate], 0.08);
            let doc = declarative_doc(
                "D29_cal_missing_date",
                vec![("b", "skf/623-2rs", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D29_cal_missing_date".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: no_date_cal,
            });
        }

        // D30: Stale calibration coupon (>180 days old) + invalid negative repeatability
        {
            let mut stale_cal = cal.clone();
            stale_cal.calibrated_date = "2025-02-01".into();
            stale_cal.vertical_bore = Some(BoreCalibration::new(0.12, 0.02));
            let plate = build_plate_with_bores(
                "plate",
                36.0,
                36.0,
                8.0,
                &[("seat", [0.0, 0.0], 10.22, None)],
            );
            let mesh = ops::combine_solids("D30_cal_stale_coupon", &[plate], 0.08);
            let doc = declarative_doc(
                "D30_cal_stale_coupon",
                vec![("b", "skf/623-2rs", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D30_cal_stale_coupon".into(),
                family: "defect_cal",
                expected: ExpectedOutcome::Defect(DefectClass::Cal),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: stale_cal,
            });
        }
    }

    // ========================================================================
    // Defect Class 4: 8 Blocked Tool Access / Blocked Insertion / Floating (#RETAIN!)
    // ========================================================================
    {
        // D31..D33: Blocked Allen-key tool access above DIN 912 M3/M4/M5 screw heads (ZERO clash!)
        let tool_block_specs = [
            ("D31_retain_blocked_allen_m3", "din912/m3x10", 3.40, 14.0),
            ("D32_retain_blocked_allen_m4", "din912/m4x12", 4.50, 16.0),
            ("D33_retain_blocked_allen_m5", "din912/m5x16", 5.50, 18.0),
        ];
        for (id, sku, bore_d, roof_z) in tool_block_specs {
            // Bored lower deck (`z in [0, 8]`) + fixed gantry arch whose roof sits at `roof_z`
            // (clears the screw head with 0 clash, but obstructs the 30 mm Allen-key tool cylinder!).
            let base = build_plate_with_bores(
                "base",
                40.0,
                24.0,
                8.0,
                &[("mount", [0.0, 0.0], bore_d, None)],
            );
            let arch_raw = build_bridge_arch("gantry_frame", 16.0, 5.0, roof_z - 8.0, 4.0, 24.0);
            let gantry = ops::translate(&arch_raw, 0.0, 0.0, 8.1);
            let screw = hw_solid(sku, "bolt", Vec3::new(0.0, 0.0, 8.0), Vec3::Z);
            let mesh = ops::combine_solids(id, &[base, gantry, screw], 0.08);
            let doc = declarative_doc(id, vec![("bolt", sku, 1)], vec![]);
            cases.push(MarbCase {
                id: id.into(),
                family: "defect_retain",
                expected: ExpectedOutcome::Defect(DefectClass::Retain),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D34: Trapped horizontal 608-2RS bearing blocked on BOTH -Y and +Y sides (ZERO clash!)
        {
            let housing = build_horizontal_bearing_housing(
                "housing", 44.0, 12.0, 32.0, 22.22, 16.0, 0.0, 0.0,
            );
            let wall_front = ops::translate(
                &printed(
                    ops::box_solid(44.0, 4.0, 32.0, "end_wall_front").unwrap(),
                    "end_wall_front",
                ),
                0.0,
                -14.0,
                0.0,
            );
            let wall_back = ops::translate(
                &printed(
                    ops::box_solid(44.0, 4.0, 32.0, "end_wall_back").unwrap(),
                    "end_wall_back",
                ),
                0.0,
                14.0,
                0.0,
            );
            let bearing = hw_solid(
                "skf/608-2rs",
                "bearing",
                Vec3::new(0.0, -3.5, 16.0),
                Vec3::new(0.0, -1.0, 0.0),
            );
            let mesh = ops::combine_solids(
                "D34_retain_trapped_bearing_both_sides",
                &[housing, wall_front, wall_back, bearing],
                0.08,
            );
            let doc = declarative_doc(
                "D34_retain_trapped_bearing_both_sides",
                vec![("bearing", "skf/608-2rs", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D34_retain_trapped_bearing_both_sides".into(),
                family: "defect_retain",
                expected: ExpectedOutcome::Defect(DefectClass::Retain),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D35: Blocked straight-line insertion for Ruthex M3 heat-set insert under fixed gantry roof
        {
            let base =
                build_plate_with_bores("base", 40.0, 24.0, 8.0, &[("ins", [0.0, 0.0], 4.14, None)]);
            let gantry = ops::translate(
                &build_bridge_arch("gantry_frame", 14.0, 5.0, 8.0, 4.0, 24.0),
                0.0,
                0.0,
                8.1,
            );
            let insert = hw_solid(
                "ruthex/rx-m3x5.7",
                "insert_m3",
                Vec3::new(0.0, 0.0, 8.0),
                Vec3::Z,
            );
            let mesh =
                ops::combine_solids("D35_retain_blocked_insert", &[base, gantry, insert], 0.08);
            let doc = declarative_doc(
                "D35_retain_blocked_insert",
                vec![("insert", "ruthex/rx-m3x5.7", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D35_retain_blocked_insert".into(),
                family: "defect_retain",
                expected: ExpectedOutcome::Defect(DefectClass::Retain),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D36: Blocked straight-line insertion for N52 8×3 magnet under fixed gantry roof
        {
            let base = build_plate_with_bores(
                "base",
                40.0,
                24.0,
                8.0,
                &[("mag", [0.0, 0.0], 8.24, Some(3.2))],
            );
            let gantry = ops::translate(
                &build_bridge_arch("gantry_frame", 14.0, 5.0, 8.0, 4.0, 24.0),
                0.0,
                0.0,
                8.1,
            );
            let mag = hw_solid(
                "magnet/n52-8x3",
                "mag_8x3",
                Vec3::new(0.0, 0.0, 8.0),
                Vec3::Z,
            );
            let mesh = ops::combine_solids("D36_retain_blocked_magnet", &[base, gantry, mag], 0.08);
            let doc = declarative_doc(
                "D36_retain_blocked_magnet",
                vec![("mag", "magnet/n52-8x3", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D36_retain_blocked_magnet".into(),
                family: "defect_retain",
                expected: ExpectedOutcome::Defect(DefectClass::Retain),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D37: Floating loose M4 screw 14 mm away from printed plate
        {
            let plate = build_plate_with_bores(
                "plate",
                30.0,
                24.0,
                8.0,
                &[("mount", [0.0, 0.0], 4.5, None)],
            );
            let loose_bolt = hw_solid(
                "din912/m4x12",
                "loose_bolt",
                Vec3::new(35.0, 0.0, 16.0),
                Vec3::Z,
            );
            let mesh = ops::combine_solids("D37_retain_floating_screw", &[plate, loose_bolt], 0.08);
            let doc = declarative_doc(
                "D37_retain_floating_screw",
                vec![("bolt", "din912/m4x12", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D37_retain_floating_screw".into(),
                family: "defect_retain",
                expected: ExpectedOutcome::Defect(DefectClass::Retain),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D38: Floating loose N52 6×3 magnet suspended 12 mm above printed base
        {
            let plate = build_plate_with_bores(
                "plate",
                28.0,
                22.0,
                6.0,
                &[("pocket", [0.0, 0.0], 6.24, Some(3.2))],
            );
            let loose_mag = hw_solid(
                "magnet/n52-6x3",
                "loose_mag",
                Vec3::new(0.0, 0.0, 24.0),
                Vec3::Z,
            );
            let mesh = ops::combine_solids("D38_retain_floating_magnet", &[plate, loose_mag], 0.08);
            let doc = declarative_doc(
                "D38_retain_floating_magnet",
                vec![("mag", "magnet/n52-6x3", 1)],
                vec![],
            );
            cases.push(MarbCase {
                id: "D38_retain_floating_magnet".into(),
                family: "defect_retain",
                expected: ExpectedOutcome::Defect(DefectClass::Retain),
                doc,
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ========================================================================
    // Defect Class 5: 6 Thin Walls Below Nozzle Minimum (#WALL!)
    // ========================================================================
    {
        // D39: Thin hollow tray shell (1.0 mm wall)
        {
            let raw = printed(ops::box_solid(46.0, 34.0, 16.0, "tray").unwrap(), "tray");
            let thin = ops::shell_open_top(&raw, 1.0, 1.0).unwrap();
            let mesh = ops::combine_solids("D39_wall_thin_tray_1mm", &[thin], 0.08);
            cases.push(MarbCase {
                id: "D39_wall_thin_tray_1mm".into(),
                family: "defect_wall",
                expected: ExpectedOutcome::Defect(DefectClass::Wall),
                doc: declarative_doc("D39_wall_thin_tray_1mm", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D40: Thin ElectronicsEnclosure (`wall = 1.4 mm` < 1.8 mm rule / 1.6 mm cal)
        {
            let doc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("wall".into(), 1.4);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D40_wall_thin_enclosure".into(),
                family: "defect_wall",
                expected: ExpectedOutcome::Defect(DefectClass::Wall),
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // D41: Thin BearingBlock (`wall = 1.2 mm` < 1.6 mm)
        {
            let doc = parse_parts(sample_bearing_block_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("wall".into(), 1.2);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D41_wall_thin_bearing_block".into(),
                family: "defect_wall",
                expected: ExpectedOutcome::Defect(DefectClass::Wall),
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // D42: Paper-thin mounting plate (1.0 mm thick)
        {
            let thin_plate = printed(ops::box_solid(40.0, 30.0, 1.0, "plate").unwrap(), "plate");
            let mesh = ops::combine_solids("D42_wall_thin_plate_1mm", &[thin_plate], 0.08);
            cases.push(MarbCase {
                id: "D42_wall_thin_plate_1mm".into(),
                family: "defect_wall",
                expected: ExpectedOutcome::Defect(DefectClass::Wall),
                doc: declarative_doc("D42_wall_thin_plate_1mm", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D43: Thin CableClip spine (`wall = 1.2 mm` < 1.6 mm)
        {
            let doc = parse_parts(sample_cable_clip_source(), None).unwrap();
            let mut params = doc.current_params();
            params.insert("wall".into(), 1.2);
            let mesh = build_scene_for_doc(&doc, &params, 0.0).unwrap();
            cases.push(MarbCase {
                id: "D43_wall_thin_cable_clip".into(),
                family: "defect_wall",
                expected: ExpectedOutcome::Defect(DefectClass::Wall),
                doc,
                mesh,
                params,
                cal: cal.clone(),
            });
        }

        // D44: Thin-walled hollow cylinder spacer (1.1 mm radial wall)
        {
            let mut cyl = printed(ops::cylinder_solid(24.0, 14.0, "collar").unwrap(), "collar");
            cyl = ops::add_bore(&cyl, ops::BoreSpec::through("bore", [0.0, 0.0], 21.8)).unwrap();
            let mesh = ops::combine_solids("D44_wall_thin_collar", &[cyl], 0.08);
            cases.push(MarbCase {
                id: "D44_wall_thin_collar".into(),
                family: "defect_wall",
                expected: ExpectedOutcome::Defect(DefectClass::Wall),
                doc: declarative_doc("D44_wall_thin_collar", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }
    }

    // ========================================================================
    // Defect Class 6: 6 Floating Islands / Excessive Bridges / Non-Manifold (#SOLID! / #OVERHANG!)
    // ========================================================================
    {
        // D45: Open triangle shell (dropped triangle -> open edges, even with watertight flag lying!)
        {
            let b = printed(
                ops::box_solid(28.0, 24.0, 10.0, "broken_box").unwrap(),
                "broken_box",
            );
            let mut mesh = ops::combine_solids("D45_solid_open_shell", &[b], 0.08);
            mesh.indices.truncate(mesh.indices.len() - 3);
            cases.push(MarbCase {
                id: "D45_solid_open_shell".into(),
                family: "defect_solid_overhang",
                expected: ExpectedOutcome::Defect(DefectClass::SolidOrOverhang),
                doc: declarative_doc("D45_solid_open_shell", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D46: Non-manifold duplicated triangle face
        {
            let b = printed(
                ops::box_solid(28.0, 24.0, 10.0, "nm_box").unwrap(),
                "nm_box",
            );
            let mut mesh = ops::combine_solids("D46_solid_non_manifold", &[b], 0.08);
            let dup = [mesh.indices[0], mesh.indices[1], mesh.indices[2]];
            mesh.indices.extend_from_slice(&dup);
            cases.push(MarbCase {
                id: "D46_solid_non_manifold".into(),
                family: "defect_solid_overhang",
                expected: ExpectedOutcome::Defect(DefectClass::SolidOrOverhang),
                doc: declarative_doc("D46_solid_non_manifold", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D47: Empty zero-solid scene
        {
            cases.push(MarbCase {
                id: "D47_solid_empty_scene".into(),
                family: "defect_solid_overhang",
                expected: ExpectedOutcome::Defect(DefectClass::SolidOrOverhang),
                doc: declarative_doc("D47_solid_empty_scene", vec![], vec![]),
                mesh: SceneMesh::default(),
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D48: Watertight single solid with a downward-hanging unsupported stalactite island at z = 6 mm!
        {
            let prof = Profile2D::polygon(&[
                Vec2::new(-18.0, 0.0),
                Vec2::new(-13.0, 0.0),
                Vec2::new(-13.0, 13.0),
                Vec2::new(-3.0, 13.0),
                Vec2::new(-3.0, 6.0),
                Vec2::new(3.0, 6.0),
                Vec2::new(3.0, 13.0),
                Vec2::new(13.0, 13.0),
                Vec2::new(13.0, 0.0),
                Vec2::new(18.0, 0.0),
                Vec2::new(18.0, 17.0),
                Vec2::new(-18.0, 17.0),
            ]);
            let ext = ops::extrude(&prof, 16.0, "stalactite").unwrap();
            let rot = ops::rotate_xyz(&ext, 90.0, 0.0, 0.0);
            let solid = printed(ops::translate(&rot, 0.0, 8.0, 0.0), "stalactite");
            let mesh = ops::combine_solids("D48_overhang_floating_stalactite", &[solid], 0.08);
            cases.push(MarbCase {
                id: "D48_overhang_floating_stalactite".into(),
                family: "defect_solid_overhang",
                expected: ExpectedOutcome::Defect(DefectClass::SolidOrOverhang),
                doc: declarative_doc("D48_overhang_floating_stalactite", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D49: Disconnected floating unprinted lump merged into a single printed part at z = 12 mm!
        {
            let base = printed(
                ops::box_solid(30.0, 26.0, 6.0, "part_with_island").unwrap(),
                "part_with_island",
            );
            let lump = ops::translate(
                &printed(ops::box_solid(8.0, 8.0, 4.0, "lump").unwrap(), "lump"),
                0.0,
                0.0,
                12.0,
            );
            let mut mesh =
                ops::combine_solids("D49_overhang_floating_island_lump", &[base, lump], 0.08);
            // Collapse both shells into one printed part_id = 0 to model an accidental floating island
            let target_pid = mesh.parts[0].part_id;
            for v in &mut mesh.vertices {
                v.part_id = target_pid;
            }
            for f in &mut mesh.faces {
                f.part_id = target_pid;
            }
            let combined_bounds = mesh.bounds;
            mesh.parts.truncate(1);
            mesh.parts[0].bounds = combined_bounds;
            cases.push(MarbCase {
                id: "D49_overhang_floating_island_lump".into(),
                family: "defect_solid_overhang",
                expected: ExpectedOutcome::Defect(DefectClass::SolidOrOverhang),
                doc: declarative_doc("D49_overhang_floating_island_lump", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal: cal.clone(),
            });
        }

        // D50: Excessive 34 mm unsupported horizontal bridge span (> 25 mm limit!)
        {
            let long_bridge = build_bridge_arch("long_bridge", 34.0, 5.0, 10.0, 3.0, 18.0);
            let mesh =
                ops::combine_solids("D50_overhang_excessive_bridge_34mm", &[long_bridge], 0.08);
            cases.push(MarbCase {
                id: "D50_overhang_excessive_bridge_34mm".into(),
                family: "defect_solid_overhang",
                expected: ExpectedOutcome::Defect(DefectClass::SolidOrOverhang),
                doc: declarative_doc("D50_overhang_excessive_bridge_34mm", vec![], vec![]),
                mesh,
                params: BTreeMap::new(),
                cal,
            });
        }
    }

    assert_eq!(
        cases.len(),
        50,
        "must construct exactly 50 perturbed assemblies"
    );
    cases
}

// ============================================================================
// 101-Case MARB Oracle CI Runner & Confusion Matrix Gate
// ============================================================================

#[test]
fn marb_101_case_mechanical_assembly_ci_oracle() {
    let mut all_cases = build_51_valid_assemblies();
    let perturbed = build_50_perturbed_assemblies();
    all_cases.extend(perturbed);
    assert_eq!(
        all_cases.len(),
        101,
        "MARB oracle must evaluate exactly 101 assemblies"
    );

    // Confusion matrix (Positive = Defective assembly rejected by `parts-proof`)
    let mut tp = 0usize; // Defective assembly correctly rejected (`!passed`)
    let mut fp = 0usize; // Valid assembly falsely rejected (`!passed`)
    let mut tn = 0usize; // Valid assembly correctly passed (`passed`)
    let mut fn_count = 0usize; // Defective assembly falsely passed (`passed`) — MUST BE 0!

    let mut fp_details: Vec<String> = Vec::new();
    let mut fn_details: Vec<String> = Vec::new();
    let mut wrong_code_details: Vec<String> = Vec::new();

    let mut class_stats: BTreeMap<&'static str, (usize, usize)> = BTreeMap::new();

    for case in &all_cases {
        let rep = evaluate(&case.doc, &case.mesh, &case.params, &case.cal);
        let failed_codes: Vec<DiagnosticCode> = rep
            .checks
            .iter()
            .filter(|c| c.severity == Severity::Fail)
            .map(|c| c.code)
            .collect();

        match case.expected {
            ExpectedOutcome::Valid => {
                if rep.passed {
                    tn += 1;
                } else {
                    fp += 1;
                    let fails: Vec<String> = rep
                        .checks
                        .iter()
                        .filter(|c| c.severity == Severity::Fail)
                        .map(|c| format!("{} ({}): {}", c.code.as_str(), c.title, c.detail))
                        .collect();
                    fp_details.push(format!(
                        "{} [{}]: {}",
                        case.id,
                        case.family,
                        fails.join(" | ")
                    ));
                }
            }
            ExpectedOutcome::Defect(cls) => {
                let entry = class_stats.entry(cls.label()).or_insert((0, 0));
                entry.1 += 1;
                if !rep.passed {
                    tp += 1;
                    if failed_codes.iter().any(|&c| cls.matches_code(c)) {
                        entry.0 += 1;
                    } else {
                        let got: Vec<&str> = failed_codes.iter().map(|c| c.as_str()).collect();
                        wrong_code_details.push(format!(
                            "{}: expected {}, got [{}]",
                            case.id,
                            cls.label(),
                            got.join(", ")
                        ));
                    }
                } else {
                    fn_count += 1;
                    fn_details.push(format!("{} (expected {})", case.id, cls.label()));
                }
            }
        }
    }

    let precision = if tp + fp > 0 {
        tp as f64 / (tp + fp) as f64
    } else {
        0.0
    };
    let recall = if tp + fn_count > 0 {
        tp as f64 / (tp + fn_count) as f64
    } else {
        0.0
    };
    let f1 = if precision + recall > 0.0 {
        2.0 * precision * recall / (precision + recall)
    } else {
        0.0
    };

    println!("\n================ MARB 101-Case Mechanical Assembly Oracle ================");
    println!(
        "Total cases : {} (51 valid reference + 50 perturbed defective)",
        all_cases.len()
    );
    println!("TP = {tp:>2}  |  FP = {fp:>2}");
    println!("FN = {fn_count:>2}  |  TN = {tn:>2}");
    println!("Precision   : {:.2}%  (gate >= 95.00%)", precision * 100.0);
    println!(
        "Recall      : {:.2}%  (gate >= 95.00%, FN must be 0)",
        recall * 100.0
    );
    println!("F1 Score    : {:.2}%", f1 * 100.0);
    println!("--- Defect Class Exact-Diagnostic Breakdown ---");
    for (label, (exact_hits, total)) in &class_stats {
        println!("  {label:<20}: {exact_hits}/{total} exact diagnostic hits");
    }
    println!("==========================================================================\n");

    if !fp_details.is_empty() {
        println!("False Positives (valid assemblies rejected):");
        for d in &fp_details {
            println!("  FP: {d}");
        }
    }
    if !fn_details.is_empty() {
        println!("False Negatives (perturbed assemblies falsely passed):");
        for d in &fn_details {
            println!("  FN: {d}");
        }
    }
    if !wrong_code_details.is_empty() {
        println!("Wrong Diagnostic Code Mismatches:");
        for d in &wrong_code_details {
            println!("  CODE: {d}");
        }
    }

    assert_eq!(
        fn_count, 0,
        "ZERO false passes allowed on any of the 50 perturbed assemblies! False passes: {fn_details:?}"
    );
    assert!(
        wrong_code_details.is_empty(),
        "Every perturbed assembly must trigger its expected diagnostic code: {wrong_code_details:?}"
    );
    assert!(
        precision >= 0.95,
        "MARB Precision {:.2}% below 95% gate (FP={fp}): {fp_details:?}",
        precision * 100.0
    );
    assert!(
        recall >= 0.95,
        "MARB Recall {:.2}% below 95% gate (FN={fn_count})",
        recall * 100.0
    );
}
