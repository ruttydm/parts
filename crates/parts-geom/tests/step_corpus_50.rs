use parts_geom::{
    AnalyticSurface, BRepSolid, BoreSpec, MirrorAxis, Profile2D, Vec2, Vec3, add_bore, add_boss,
    box_solid, build_electronics_enclosure_brep, chamfer_top_bottom, cone_solid, cut_pocket,
    cut_pocket_on_face, cylinder_solid, export_brep_step, extrude, fillet_vertical_corners,
    intersect_2d, load_external_cad, mirror, pattern_linear, pattern_radial, revolve, rotate_xyz,
    shell_open_top, sphere_solid, split_face_by_plane, subtract_2d, torus_solid, translate,
    union_2d,
};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

fn build_50_part_corpus() -> Vec<BRepSolid> {
    let mut parts: Vec<BRepSolid> = Vec::with_capacity(50);

    // 01..05: Boxes & prismatic beams
    parts.push(box_solid(40.0, 24.0, 10.0, "01_plate_std").unwrap());
    parts.push(box_solid(60.0, 60.0, 2.0, "02_shim_thin").unwrap());
    parts.push(box_solid(12.0, 12.0, 55.0, "03_column_tall").unwrap());
    parts.push(box_solid(20.0, 20.0, 20.0, "04_cube_20").unwrap());
    parts.push(box_solid(85.0, 14.0, 18.0, "05_beam_long").unwrap());

    // 06..10: Cylinders & cones
    parts.push(cylinder_solid(8.0, 25.0, "06_dowel_pin").unwrap());
    parts.push(cylinder_solid(32.0, 12.0, "07_puck_wide").unwrap());
    parts.push(cone_solid(24.0, 0.0, 22.0, "08_cone_pointed").unwrap());
    parts.push(cone_solid(0.0, 18.0, 16.0, "09_cone_inverted").unwrap());
    parts.push(cone_solid(28.0, 14.0, 20.0, "10_cone_frustum").unwrap());

    // 11..14: Spheres & tori
    parts.push(sphere_solid(10.0, "11_ball_10mm").unwrap());
    parts.push(sphere_solid(26.0, "12_sphere_26mm").unwrap());
    parts.push(torus_solid(24.0, 6.0, "13_oring_24x6").unwrap());
    parts.push(torus_solid(40.0, 12.0, "14_gasket_torus").unwrap());

    // 15..19: Extruded 2D analytic & engineering contours
    parts.push(
        extrude(
            &Profile2D::rounded_rect(50.0, 32.0, 6.0),
            8.0,
            "15_rounded_plate",
        )
        .unwrap(),
    );
    parts.push(extrude(&Profile2D::slot(36.0, 12.0), 6.0, "16_slot_link").unwrap());
    let hex_pts: Vec<Vec2> = (0..6)
        .map(|k| {
            let a = (k as f32) * std::f32::consts::FRAC_PI_3;
            Vec2::new(14.0 * a.cos(), 14.0 * a.sin())
        })
        .collect();
    parts.push(extrude(&Profile2D::polygon(&hex_pts), 10.0, "17_hex_nut_blank").unwrap());
    parts.push(extrude(&Profile2D::c_jaw(24.0, 22.0, 4.5), 14.0, "18_c_clamp_jaw").unwrap());
    parts.push(
        extrude(
            &Profile2D::arch_profile(64.0, 24.0, 16.0),
            16.0,
            "19_pillow_arch",
        )
        .unwrap(),
    );

    // 20..24: Exact 2D Boolean extrusions (analytic circle preservation + general polygon clipping)
    let washer_prof = subtract_2d(&Profile2D::circle(30.0), &Profile2D::circle(12.0));
    parts.push(extrude(&washer_prof, 4.0, "20_washer_ring").unwrap());

    let mut mount_plate = Profile2D::rounded_rect(60.0, 40.0, 5.0);
    for (x, y) in [(-22.0, -12.0), (22.0, -12.0), (-22.0, 12.0), (22.0, 12.0)] {
        mount_plate = subtract_2d(&mount_plate, &Profile2D::circle(4.5).translate(x, y));
    }
    parts.push(extrude(&mount_plate, 6.0, "21_four_hole_plate").unwrap());

    let plate_ear = union_2d(
        &Profile2D::rect(36.0, 24.0),
        &Profile2D::rect(18.0, 12.0).translate(20.0, 0.0),
    );
    parts.push(extrude(&plate_ear, 8.0, "22_union_plate_ear").unwrap());

    let notched = subtract_2d(
        &Profile2D::rect(44.0, 28.0),
        &Profile2D::rect(12.0, 10.0).translate(20.0, 0.0),
    );
    parts.push(extrude(&notched, 7.0, "23_notched_plate").unwrap());

    let overlap = intersect_2d(
        &Profile2D::rect(30.0, 30.0),
        &Profile2D::rect(30.0, 30.0).translate(12.0, 8.0),
    );
    parts.push(extrude(&overlap, 9.0, "24_intersect_block").unwrap());

    // 25..29: 2D profile modifiers (round_corners, chamfer_corners, offset, rotate)
    parts.push(
        extrude(
            &Profile2D::rect(42.0, 28.0).round_corners(5.0),
            6.0,
            "25_rounded_corners",
        )
        .unwrap(),
    );
    parts.push(
        extrude(
            &Profile2D::rect(42.0, 28.0).chamfer_corners(4.0),
            6.0,
            "26_chamfered_corners",
        )
        .unwrap(),
    );
    parts.push(
        extrude(
            &Profile2D::rounded_rect(30.0, 20.0, 3.0).offset(3.0),
            5.0,
            "27_offset_expanded",
        )
        .unwrap(),
    );
    parts.push(
        extrude(
            &Profile2D::slot(34.0, 10.0).rotate(30.0),
            5.0,
            "28_rotated_slot",
        )
        .unwrap(),
    );
    let rot_holed = subtract_2d(
        &Profile2D::rounded_rect(44.0, 26.0, 4.0).rotate(15.0),
        &Profile2D::circle(8.0),
    );
    parts.push(extrude(&rot_holed, 8.0, "29_rotated_holed_bar").unwrap());

    // 30..35: Revolved solids (360° turned parts & partial sweeps)
    let stepped_shaft = [
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 6.0),
        (6.0, 6.0),
        (6.0, 22.0),
        (4.0, 22.0),
        (4.0, 30.0),
        (0.0, 30.0),
    ];
    parts.push(revolve(&stepped_shaft, 360.0, "30_stepped_shaft").unwrap());

    let flanged_bushing = [
        (4.0, 0.0),
        (12.0, 0.0),
        (12.0, 3.0),
        (7.5, 3.0),
        (7.5, 16.0),
        (6.5, 17.0),
        (4.0, 17.0),
    ];
    parts.push(revolve(&flanged_bushing, 360.0, "31_flanged_bushing").unwrap());

    let bearing_race = [
        (9.0, 0.0),
        (10.7, 0.0),
        (11.0, 0.3),
        (11.0, 6.7),
        (10.7, 7.0),
        (9.0, 7.0),
    ];
    parts.push(revolve(&bearing_race, 360.0, "32_bearing_outer_race").unwrap());

    let pulley = [
        (3.0, 0.0),
        (14.0, 0.0),
        (14.0, 2.0),
        (11.0, 4.0),
        (11.0, 8.0),
        (14.0, 10.0),
        (14.0, 12.0),
        (3.0, 12.0),
    ];
    parts.push(revolve(&pulley, 360.0, "33_v_belt_pulley").unwrap());

    let half_ring = [(6.0, 0.0), (14.0, 0.0), (14.0, 10.0), (6.0, 10.0)];
    parts.push(revolve(&half_ring, 180.0, "34_partial_revolve_180").unwrap());
    parts.push(revolve(&half_ring, 270.0, "35_partial_revolve_270").unwrap());

    // 36..40: Precision bore features (through, blind, counterbore+chamfer, multi-bore, horizontal bore)
    let b36 = box_solid(36.0, 28.0, 10.0, "36_through_bore").unwrap();
    parts.push(add_bore(&b36, BoreSpec::through("main_bore", [0.0, 0.0], 10.0)).unwrap());

    let b37 = box_solid(36.0, 28.0, 14.0, "37_blind_bore").unwrap();
    parts.push(add_bore(&b37, BoreSpec::blind("blind_hole", [0.0, 0.0], 8.0, 9.0)).unwrap());

    let b38 = box_solid(40.0, 30.0, 12.0, "38_cbore_chamfer").unwrap();
    let mut s38 = BoreSpec::through("m6_bolt", [0.0, 0.0], 6.4);
    s38.counterbore = Some((11.0, 5.0));
    s38.chamfer = Some(0.6);
    parts.push(add_bore(&b38, s38).unwrap());

    let mut b39 = cylinder_solid(54.0, 10.0, "39_bolt_circle_flange").unwrap();
    b39 = add_bore(&b39, BoreSpec::through("center", [0.0, 0.0], 22.0)).unwrap();
    for k in 0..4 {
        let a = (k as f32) * std::f32::consts::FRAC_PI_2;
        b39 = add_bore(
            &b39,
            BoreSpec::through(format!("m4_{k}"), [20.0 * a.cos(), 20.0 * a.sin()], 4.5),
        )
        .unwrap();
    }
    parts.push(b39);

    let b40 = box_solid(32.0, 20.0, 28.0, "40_horizontal_bore").unwrap();
    let mut s40 = BoreSpec::through("axle", [0.0, -14.0], 12.0);
    s40.axis = Vec3::Y;
    parts.push(add_bore(&b40, s40).unwrap());

    // 41..44: Pockets, shells, chamfers & corner fillets
    let b41 = box_solid(50.0, 36.0, 16.0, "41_blind_pocket").unwrap();
    parts.push(
        cut_pocket(
            &b41,
            "tray",
            &Profile2D::rounded_rect(38.0, 24.0, 4.0),
            10.0,
        )
        .unwrap(),
    );

    let b42 = box_solid(50.0, 30.0, 8.0, "42_through_slot").unwrap();
    parts.push(cut_pocket(&b42, "window", &Profile2D::slot(26.0, 8.0), 8.5).unwrap());

    let b43 = extrude(
        &Profile2D::rounded_rect(54.0, 38.0, 5.0),
        22.0,
        "43_shelled_box",
    )
    .unwrap();
    parts.push(shell_open_top(&b43, 2.5, 2.5).unwrap());

    let b44 = box_solid(42.0, 28.0, 12.0, "44_filleted_chamfered").unwrap();
    let b44_f = fillet_vertical_corners(&b44, 4.0).unwrap();
    parts.push(b44_f);

    // 45..47: Chamfered cylinder, bossed tray, face split, mirror+rotate
    let b45 = cylinder_solid(28.0, 18.0, "45_chamfered_cyl").unwrap();
    parts.push(chamfer_top_bottom(&b45, 2.0).unwrap());

    let b46_base = box_solid(50.0, 40.0, 18.0, "46_bossed_tray").unwrap();
    let b46_sh = shell_open_top(&b46_base, 2.5, 2.5).unwrap();
    let b46_b1 = add_boss(&b46_sh, "post_l", [-12.0, 0.0], 7.0, 3.0, 8.0).unwrap();
    let b46_b2 = add_boss(&b46_b1, "post_r", [12.0, 0.0], 7.0, 3.0, 8.0).unwrap();
    parts.push(b46_b2);

    let b47_box = box_solid(44.0, 24.0, 10.0, "47_split_face_plate").unwrap();
    parts.push(
        split_face_by_plane(&b47_box, "47_split_face_plate.top", Vec3::ZERO, Vec3::X).unwrap(),
    );

    // 48: Mirrored + rotated + side-pocketed bracket (also verifies pattern helpers)
    let b48_raw = box_solid(36.0, 22.0, 20.0, "48_side_cut_bracket").unwrap();
    let b48_side = cut_pocket_on_face(
        &b48_raw,
        "48_side_cut_bracket.front",
        "cable_pass",
        &Profile2D::slot(12.0, 5.0).translate(18.0, 10.0),
        22.5,
    )
    .unwrap();
    let b48_mir = mirror(&b48_side, MirrorAxis::X);
    let b48_rot = rotate_xyz(&b48_mir, 0.0, 0.0, 15.0);
    // Exercise pattern_linear and pattern_radial helpers cleanly as well
    assert_eq!(
        pattern_linear(&b48_rot, 3, Vec3::new(40.0, 0.0, 0.0)).len(),
        3
    );
    assert_eq!(pattern_radial(&b48_rot, 4, 30.0, Vec3::Z).len(), 4);
    parts.push(translate(&b48_rot, 5.0, -3.0, 0.0));

    // 49..50: Flagship Electronics Enclosure Body & Lid (real multi-feature B-rep showcase!)
    let mut enc_solids = build_electronics_enclosure_brep(&BTreeMap::new(), None);
    let mut enc_lid = enc_solids.remove(1);
    let mut enc_body = enc_solids.remove(0);
    enc_body.name = "49_enclosure_body".into();
    enc_lid.name = "50_enclosure_lid".into();
    parts.push(enc_body);
    parts.push(enc_lid);

    assert_eq!(parts.len(), 50);
    parts
}

fn json_escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

#[test]
fn step_ap214_50_part_corpus_roundtrip_and_oracle() {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let out_dir = std::env::temp_dir().join(format!("parts_step_corpus_50_{nanos}"));
    fs::create_dir_all(&out_dir).expect("create corpus temp dir");

    let corpus = build_50_part_corpus();
    let mut manifest_entries = Vec::with_capacity(corpus.len());

    for solid in &corpus {
        // 1. Topology & watertightness invariant check
        let topo = solid.validate_topology();
        assert!(
            topo.valid && topo.watertight && topo.open_edges == 0 && topo.non_manifold_edges == 0,
            "corpus part '{}' failed topology check: {:?}",
            solid.name,
            topo.errors
        );

        let orig_mesh = solid.tessellate(0.05);
        assert!(
            orig_mesh.watertight,
            "corpus part '{}' tessellation not watertight",
            solid.name
        );
        let orig_vol = orig_mesh.parts[0].volume_mm3;
        let orig_bounds = solid.bounds();
        assert!(
            orig_vol > 1.0,
            "corpus part '{}' volume too small",
            solid.name
        );

        // 2. Export true analytic STEP AP214
        let fname = format!("{}.step", solid.name);
        let step_path = out_dir.join(&fname);
        export_brep_step(std::slice::from_ref(solid), &step_path)
            .unwrap_or_else(|e| panic!("export_brep_step('{}') failed: {e}", solid.name));

        // 3. Reimport through `load_external_cad` and verify watertightness, bbox, and volume!
        let reimported = load_external_cad(&step_path)
            .unwrap_or_else(|e| panic!("load_external_cad('{}') failed: {e}", solid.name));
        assert_eq!(
            reimported.parts.len(),
            1,
            "corpus part '{}' reimport part count mismatch",
            solid.name
        );
        assert!(
            reimported.watertight,
            "corpus part '{}' reimported STEP failed watertightness",
            solid.name
        );
        let re_vol = reimported.parts[0].volume_mm3;
        let rel_vol_err = (re_vol - orig_vol).abs() / orig_vol.max(1e-3);
        assert!(
            rel_vol_err < 0.025,
            "corpus part '{}' STEP reimport volume drift {:.3}% (orig={orig_vol:.2}, re={re_vol:.2})",
            solid.name,
            rel_vol_err * 100.0
        );

        // 4. Collect manifest ground-truth (exact analytic bbox, bores, surface types, face count)
        let mut bore_diams: Vec<f32> = Vec::new();
        let mut surf_types: BTreeSet<&'static str> = BTreeSet::new();
        for f in &solid.faces {
            match f.surface {
                AnalyticSurface::Plane { .. } => {
                    surf_types.insert("PLANE");
                }
                AnalyticSurface::Cylinder { radius, .. } => {
                    surf_types.insert("CYLINDRICAL_SURFACE");
                    bore_diams.push(2.0 * radius);
                }
                AnalyticSurface::Cone { .. } => {
                    surf_types.insert("CONICAL_SURFACE");
                }
                AnalyticSurface::Sphere { .. } => {
                    surf_types.insert("SPHERICAL_SURFACE");
                }
                AnalyticSurface::Torus { .. } => {
                    surf_types.insert("TOROIDAL_SURFACE");
                }
            }
        }

        let bore_json: Vec<String> = bore_diams.iter().map(|d| format!("{d:.5}")).collect();
        let surf_json: Vec<String> = surf_types.iter().map(|s| format!("\"{s}\"")).collect();

        manifest_entries.push(format!(
            concat!(
                "    {{\n",
                "      \"name\": \"{}\",\n",
                "      \"file\": \"{}\",\n",
                "      \"volume_mm3\": {:.5},\n",
                "      \"bbox_min\": [{:.5}, {:.5}, {:.5}],\n",
                "      \"bbox_max\": [{:.5}, {:.5}, {:.5}],\n",
                "      \"face_count\": {},\n",
                "      \"bore_diameters_mm\": [{}],\n",
                "      \"surface_types\": [{}]\n",
                "    }}"
            ),
            json_escape(&solid.name),
            json_escape(&fname),
            orig_vol,
            orig_bounds.min.x,
            orig_bounds.min.y,
            orig_bounds.min.z,
            orig_bounds.max.x,
            orig_bounds.max.y,
            orig_bounds.max.z,
            solid.faces.len(),
            bore_json.join(", "),
            surf_json.join(", "),
        ));
    }

    let manifest_path = out_dir.join("manifest.json");
    let manifest_json = format!(
        "{{\n  \"parts\": [\n{}\n  ]\n}}\n",
        manifest_entries.join(",\n")
    );
    fs::write(&manifest_path, &manifest_json).expect("write manifest.json");

    // 5. Invoke the Python OCCT / ISO-10303-21 STEP Oracle on all 50 parts!
    let oracle_script =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/oracles/step_occt_oracle.py");
    assert!(
        oracle_script.exists(),
        "missing oracle script at {}",
        oracle_script.display()
    );

    let output = Command::new("python3")
        .arg(&oracle_script)
        .arg(&out_dir)
        .arg("--manifest")
        .arg(&manifest_path)
        .arg("--json")
        .output()
        .expect("failed to execute python3 step_occt_oracle.py");

    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "step_occt_oracle.py failed (exit {:?}):\nSTDOUT:\n{stdout}\nSTDERR:\n{stderr}",
        output.status.code()
    );
    assert!(
        stdout.contains("\"passed\": 50") && stdout.contains("\"failed\": 0"),
        "expected 50/50 oracle passes, got:\n{stdout}"
    );

    // 6. Negative test: verify the oracle strictly rejects a corrupted STEP file (dangling #99999 ref)
    let bad_step = out_dir.join("bad_dangling.step");
    let bad_manifest = out_dir.join("bad_manifest.json");
    let good_text = fs::read_to_string(out_dir.join("01_plate_std.step")).unwrap();
    let corrupted = good_text.replace(
        "#14 = CARTESIAN_POINT",
        "#99998 = VERTEX_POINT('',#99999);\n#14 = CARTESIAN_POINT",
    );
    fs::write(&bad_step, corrupted).unwrap();
    fs::write(
        &bad_manifest,
        r#"{"parts":[{"name":"bad","file":"bad_dangling.step","bbox_min":[-20,-12,0],"bbox_max":[20,12,10]}]}"#,
    )
    .unwrap();
    let neg_out = Command::new("python3")
        .arg(&oracle_script)
        .arg(&bad_step)
        .arg("--manifest")
        .arg(&bad_manifest)
        .arg("--json")
        .output()
        .expect("run oracle negative test");
    assert!(
        !neg_out.status.success(),
        "oracle must reject corrupted STEP with dangling #99999 reference!"
    );

    let _ = fs::remove_dir_all(&out_dir);
}
