#![forbid(unsafe_code)]
use parts_geom::{SceneMesh, Vec3};
use parts_proof::*;

fn bearing() -> SceneMesh {
    parts_lang::build_scene_from_path(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples/bearing-block.parts"),
    )
    .unwrap()
}

#[test]
fn bearing_pose_and_bore_shrink() {
    let mesh = bearing();
    let mut measured = mesh.clone();
    let seat = mesh.face_by_path("housing.seat").unwrap();
    // Independently displace the seat vertices by a radial 90 microns.
    for v in measured
        .vertices
        .iter_mut()
        .filter(|v| v.face_id == seat.face_id)
    {
        let p = Vec3::from_array(v.pos);
        v.pos = p.add(Vec3::from_array(v.normal).scale(0.09)).to_array();
    }
    let pose =
        RigidTransform::from_axis_angle(Vec3::Z, 8_f32.to_radians(), Vec3::new(3.5, -2.1, 1.8));
    let scan = sample_synthetic_scan(&measured, pose, [1.; 3], 0.015, 5874);
    let opts = ScanDiffOptions {
        tolerance_mm: 0.05,
        datum_a: Some(mesh.face_by_path("housing.base_bottom").unwrap().face_id),
        ..Default::default()
    };
    let diff = run_scan_diff(&mesh, &scan, &opts);
    let pose_rms = (scan
        .points
        .iter()
        .map(|&p| {
            diff.transform
                .apply(p)
                .sub(pose.inverse().apply(p))
                .len_sq()
        })
        .sum::<f32>()
        / scan.points.len() as f32)
        .sqrt();
    assert!(pose_rms < 0.05 && diff.rms_mm < 0.05);
    assert_eq!(diff.points.len(), scan.points.len());
    assert_eq!(diff.vertex_colors.len(), mesh.vertices.len());
    let bore = diff
        .gdt
        .cylinders
        .iter()
        .find(|c| c.face_id == seat.face_id)
        .unwrap();
    assert!((bore.diameter_error_mm + 0.18).abs() < 0.04);
    assert!(
        diff.gdt
            .cylinders
            .iter()
            .any(|c| c.perpendicularity_mm.is_some())
    );
    assert!(
        !diff.passed
            && diff
                .diagnostics
                .iter()
                .any(|d| d.code.as_str() == "#METROLOGY!"
                    && d.face.as_deref() == Some("housing.seat")
                    && d.title == "Diameter")
    );
    let fit = fit_machine_calibration_from_scan(&diff, &default_calibration()).unwrap();
    assert!((fit.profile.horizontal_bore.unwrap().undersize_mm - 0.18).abs() < 0.04);
    assert!(
        fit.parts_lock_patch
            .contains("horizontal_bore_undersize_mm")
    );
}

#[test]
fn load_formats_and_reject_incomplete_data() {
    let expected = PointCloud {
        points: vec![Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.)],
    };
    let header = |fmt: &str| {
        format!(
            "ply\r\nformat {fmt} 1.0\r\nelement vertex 2\r\nproperty float z\r\nproperty uchar red\r\nproperty float x\r\nproperty double y\r\nend_header\r\n"
        )
    };
    let ascii = header("ascii") + "3 255 1 2\n6 128 4 5\n";
    assert_eq!(
        load_point_cloud_bytes(ascii.as_bytes(), "a.ply").unwrap(),
        expected
    );
    for be in [true, false] {
        let mut buf = header(if be {
            "binary_big_endian"
        } else {
            "binary_little_endian"
        })
        .into_bytes();
        for p in &expected.points {
            let bytes = |x: f32| if be { x.to_be_bytes() } else { x.to_le_bytes() };
            buf.extend(bytes(p.z));
            buf.push(42);
            buf.extend(bytes(p.x));
            let y = f64::from(p.y);
            buf.extend(if be { y.to_be_bytes() } else { y.to_le_bytes() });
        }
        assert_eq!(load_point_cloud_bytes(&buf, "ply").unwrap(), expected);
        buf.pop();
        assert!(load_point_cloud_bytes(&buf, "ply").is_err());
    }
    assert_eq!(
        load_point_cloud_bytes(b"1 2 3\n4 5 6", "points.xyz").unwrap(),
        expected
    );
    assert_eq!(
        load_point_cloud_bytes(b"id,Y,Z,X\na,2,3,1\nb,5,6,4", "CMM.CSV").unwrap(),
        expected
    );
    let stl=b"solid a\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid a";
    let mut binary = [0_u8; 134];
    binary[..5].copy_from_slice(b"solid");
    binary[80] = 1;
    binary[108..112].copy_from_slice(&1_f32.to_le_bytes());
    binary[124..128].copy_from_slice(&1_f32.to_le_bytes());
    for bytes in [stl.as_slice(), binary.as_slice()] {
        assert_eq!(
            load_point_cloud_bytes(bytes, "stl").unwrap().points,
            [Vec3::ZERO, Vec3::X, Vec3::Y]
        );
    }
    assert!(load_point_cloud_bytes(b"NaN 1 2", "xyz").is_err());
    assert!(load_point_cloud_bytes(b"1,,2,3", "csv").is_err());
}

#[test]
fn usb_mitutoyo_and_jsonl() {
    let mut reports = Vec::new();
    // Keyboard wedge sends 22.02 and Enter, with key releases.
    for key in [31, 31, 55, 39, 31, 40] {
        reports.extend([0, 0, key, 0, 0, 0, 0, 0]);
        reports.extend([0; 8]);
    }
    let readings = parse_caliper_stream(reports).unwrap();
    assert_eq!(readings[0].value_mm, 22.02);
    assert_eq!(
        reconcile_caliper_against_nominal(&readings[0], 22.2, 0.05)
            .unwrap()
            .code,
        DiagnosticCode::Metrology
    );
    assert!(reconcile_caliper_against_nominal(&readings[0], 22., 0.05).is_none());
    let readings=parse_caliper_stream("No.,Date,Time,Measurement,Unit\r\n001,2026-12-29,10:22,+22.02,mm\r\n002,2026-12-29,10:23,1.00,in\r\n").unwrap();
    assert_eq!(readings[0].value_mm, 22.02);
    assert_eq!(readings[1].value_mm, 25.4);
    let reordered =
        parse_caliper_stream("Feature,Unit,Measurement,timestamp_ms\nseat,in,0.5,50").unwrap();
    assert_eq!(reordered[0].timestamp_ms, Some(50));
    assert_eq!(reordered[0].value_mm, 12.7);
    let readings = parse_caliper_stream(
        r#"{"value_mm":22.02,"feature":"housing.seat","timestamp_ms":5874}
{"feature":"depth","value":0.5,"unit":"in"}"#,
    )
    .unwrap();
    assert_eq!(readings[0].timestamp_ms, Some(5874));
    assert_eq!(readings[1].value_mm, 12.7);
    assert!(parse_caliper_stream(r#"{"value_mm":12, "unit":"in"}"#).is_err());
    assert!(parse_caliper_stream("1.234 furlongs").is_err());
}

#[test]
fn matrix_sweeps_and_junit() {
    let base = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples");
    let source = r#"
suite "Housing & mount <CI>"
target "bearing-block.parts"
matrix temp_c = [-20, 20, 60]
matrix printer = ["bambu-p1s-petg"]
sweep param wall = [2.0 mm, 3.0 mm]
sweep param pitch = [52.0 mm, 54.0 mm]
assert all_checks_pass
assert max_mass_g <= 180.0
assert min_wall_mm >= 2.0
"#;
    let suite = parse_parttest(source).unwrap();
    let report = run_test_suite(&suite, &base).unwrap();
    assert_eq!(report.total_cases, 12);
    // At -20 °C the contracted seat fails the calibrated bearing fit at both wall sizes.
    assert!(
        report.cases[..4]
            .iter()
            .all(|c| c.failures.iter().any(|e| e.contains("#FIT!")))
    );
    assert_eq!(
        (report.passed, report.failed),
        (8, 4),
        "{:?}",
        report.cases.iter().map(|c| &c.failures).collect::<Vec<_>>()
    );
    assert!((report.worst_case_margin.unwrap() + 0.0024).abs() < 1e-6);
    assert!((report.cases[0].min_wall_mm.unwrap() - 1.9952).abs() < 1e-5);
    assert_eq!(report.cases[0].mass_g, report.cases[8].mass_g);
    let xml = to_junit_xml(&report);
    assert!(xml.contains("Housing &amp; mount &lt;CI&gt;"));
    assert!(xml.contains("tests=\"12\" failures=\"4\""));
    assert_eq!(xml.matches("<testcase ").count(), 12);
    assert_eq!(xml.matches("</testcase>").count(), 12);
    assert_eq!(xml.matches("<failure ").count(), 4);
    assert!(xml.ends_with("</testsuite>\n"));
    let mut fail = suite.clone();
    fail.printers.push("unmeasured".into());
    fail.assertions = vec![TestAssertion::MaxMassG(0.1)];
    let report = run_test_suite(&fail, &base).unwrap();
    assert_eq!((report.passed, report.failed), (0, 24));
    assert!(report.cases[0].failures[0].contains("mass"));
    assert!(report.cases[4].failures[0].contains("#CAL!"));
    assert!(parse_parttest(&source.replace("2.0 mm", "2.0")).is_err());
    assert!(parse_parttest(&source.replace("180.0", "NaN")).is_err());
    assert!(parse_parttest(&source.replace("all_checks_pass", "typo")).is_err());
}

#[test]
fn calibration_axis_scale_and_registration_failures() {
    let mesh = bearing();
    let scales = [1.002, 0.997, 1.004];
    let pose = RigidTransform::from_axis_angle(Vec3::new(1., 2., 3.), 0.07, Vec3::new(1., -2., 3.));
    let scan = sample_synthetic_scan(&mesh, pose, scales, 0.001, 18);
    let report = run_scan_diff(
        &mesh,
        &scan,
        &ScanDiffOptions {
            tolerance_mm: 0.5,
            ..Default::default()
        },
    );
    let fit = fit_machine_calibration_from_scan(&report, &default_calibration()).unwrap();
    assert!(report.passed, "{:?}", report.diagnostics);
    for (got, expected) in fit.scale_xyz.into_iter().zip(scales) {
        assert!(
            (got.unwrap() - expected).abs() < 0.0007,
            "{:?}",
            fit.scale_xyz
        );
    }
    let invalid = run_scan_diff(&mesh, &PointCloud::default(), &ScanDiffOptions::default());
    assert!(!invalid.passed);
    assert!(fit_machine_calibration_from_scan(&invalid, &default_calibration()).is_err());
    let mut contaminated = scan.clone();
    contaminated.points.push(Vec3::new(300., -40., 28.));
    let report = run_scan_diff(&mesh, &contaminated, &ScanDiffOptions::default());
    assert!(report.p95_mm < 0.25 && report.max_positive_mm.max(-report.max_negative_mm) > 100.);
    assert!(report.transform.apply(pose.translation).len() < 0.1);
}

#[test]
fn tilted_mount_has_diametric_position_and_perpendicularity_errors() {
    let mesh = bearing();
    let mut measured = mesh.clone();
    let mount = mesh.face_by_path("housing.mounts[left]").unwrap();
    // Offset by 0.10 at bore mid-height and tilt 0.02 mm/mm relative to A.
    for v in measured
        .vertices
        .iter_mut()
        .filter(|v| v.face_id == mount.face_id)
    {
        v.pos[0] += 0.10 + 0.02 * (v.pos[2] - 2.75);
    }
    let scan = sample_synthetic_scan(&measured, RigidTransform::default(), [1.; 3], 0.001, 5875);
    let diff = run_scan_diff(
        &mesh,
        &scan,
        &ScanDiffOptions {
            datum_a: Some(mesh.face_by_path("housing.base_bottom").unwrap().face_id),
            tolerance_mm: 0.05,
            ..Default::default()
        },
    );
    let c = diff
        .gdt
        .cylinders
        .iter()
        .find(|c| c.face_id == mount.face_id)
        .unwrap();
    assert!((c.true_position_mm - 0.20).abs() < 0.025, "{c:?}");
    assert!(
        (c.perpendicularity_mm.unwrap() - 0.11).abs() < 0.025,
        "{c:?}"
    );
    assert!(
        diff.diagnostics
            .iter()
            .any(|d| d.title.contains("True position") && d.face.as_deref() == Some(&mount.path))
    );
    assert!(diff.diagnostics.iter().any(|d|d.title.contains("Perpendicularity") && d.face.as_deref()==Some(&mount.path)));
}

#[test]
fn fit_width_bias_separately_from_axis_scale() {
    let mut scan = ScanDiffReport::default();
    for width in [10., 20., 30.] {
        for sign in [-1., 1.] {
            let x = 0.5 * width * sign;
            scan.points.push(ScanPoint {
                aligned: Vec3::X.scale(x * 0.997 + 0.03 * sign + 0.002),
                nominal: Vec3::X.scale(x),
                normal: Vec3::X.scale(sign),
                face_id: 1,
                signed_dev_mm: 0.03 - 0.003 * x.abs() + 0.002 * sign,
                color: [0.; 3],
            });
        }
    }
    let fit = fit_machine_calibration_from_scan(&scan, &default_calibration()).unwrap();
    assert!((fit.scale_xyz[0].unwrap() - 0.997).abs() < 1e-5);
    assert!((fit.xy_backlash_mm[0].unwrap() - 0.06).abs() < 1e-5);
    assert_eq!(fit.xy_backlash_mm[1], None);
    assert_eq!(fit.scale_xyz[2], None);
}
