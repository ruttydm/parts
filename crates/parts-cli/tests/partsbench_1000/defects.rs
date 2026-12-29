use crate::corpus::{compile, design};
use parts_fab::*;
use parts_geom::{SceneMesh, Vec3, audit_draft_angles};
use parts_lang::{PartDoc, parse_parts};
use parts_proof::{
    CalibrationProfile, CaliperReading, Severity, default_calibration, evaluate,
    reconcile_caliper_against_nominal,
};
use parts_sim::{MillingCutSpec, analyze_milling_cut};
use parts_view::{OpticalSensorSpec, RfAntennaSpec, analyze_optics, analyze_rf_keepout};
use std::{fs, io::Write, process::Command, time::Instant};

const CODES: [&str; 21] = [
    "#UNIT!",
    "#REF!",
    "#RANGE!",
    "#SOLID!",
    "#FIT!",
    "#CAL!",
    "#CLASH!",
    "#WALL!",
    "#OVERHANG!",
    "#RETAIN!",
    "#BEND!",
    "#CREEPAGE!",
    "#SKETCH!",
    "#GOUGE!",
    "#CLAMP!",
    "#CHATTER!",
    "#DRAFT!",
    "#AMPACITY!",
    "#RF_BLOCKED!",
    "#FOV_CLIP!",
    "#METROLOGY!",
];

pub fn run() {
    let start = Instant::now();
    let mut caught = 0;
    for (class, code) in CODES.iter().enumerate() {
        for variant in 0..if class < 8 { 3 } else { 2 } {
            if detect(code, variant) {
                caught += 1;
            } else {
                eprintln!("MISSED {code} variant {variant}");
            }
        }
    }
    assert_eq!(caught, 50);
    println!(
        "Adversarial: {caught}/50, {} classes, {:.3} s",
        CODES.len(),
        start.elapsed().as_secs_f64()
    );
}

fn proof(code: &str, d: &PartDoc, m: &SceneMesh, cal: &CalibrationProfile) -> bool {
    let r = evaluate(d, m, &d.current_params(), cal);
    !r.passed
        && r.checks
            .iter()
            .any(|c| c.severity == Severity::Fail && c.code.as_str() == code)
}

// Range validation lives in the CLI. Keep even a mistakenly accepted write
// isolated from the repository and verify the rejected edit is atomic.
fn range(i: usize) -> bool {
    let source = design(0, i);
    let path = std::env::temp_dir().join(format!("partsbench-{}-{i}.parts", std::process::id()));
    fs::File::create_new(&path)
        .unwrap()
        .write_all(source.as_bytes())
        .unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_parts"))
        .arg("set")
        .arg(&path)
        .arg(["span=99mm", "span=1mm", "span=5cm"][i])
        .arg("--json")
        .output()
        .unwrap();
    let content = fs::read_to_string(&path).unwrap();
    fs::remove_file(path).unwrap();
    let message = String::from_utf8(output.stdout).unwrap();
    output.status.code() == Some(2)
        && source == content
        && message
            .split_whitespace()
            .collect::<String>()
            .contains("\"error_code\":\"#RANGE!\"")
}

fn detect(code: &str, i: usize) -> bool {
    let mut cal = default_calibration();
    let reject = |source: String| {
        let doc = parse_parts(&source, None).unwrap();
        let m = parts_lang::build_scene(&doc).unwrap();
        proof(code, &doc, &m, &default_calibration())
    };
    match code {
        "#UNIT!" => {
            let arg = ["45 deg", "5 N", "10 mm + 1 deg"][i];
            let source = format!("parts 4\npart pad {{\n box(20 mm, 10 mm, {arg})\n}}\n");
            parse_parts(&source, None).is_err_and(|e| e.contains(code))
        }
        "#REF!" => {
            let face = ["topp", "missing", "botom"][i];
            let source =
                format!("parts 4\npart pad {{\n box(20 mm, 10 mm, 5 mm)\n bed on pad.{face}\n}}\n");
            parse_parts(&source, None)
                .unwrap()
                .ref_errors
                .iter()
                .any(|e| e.contains(code) && e.contains(face))
        }
        "#RANGE!" => range(i),
        "#SOLID!" => {
            let (d, mut m) = compile(&design(18, i));
            match i {
                0 => m.indices.truncate(m.indices.len() - 3),
                1 => m.indices.extend_from_within(..3),
                _ => m.indices.swap(0, 1),
            }
            proof(code, &d, &m, &cal)
        }
        "#FIT!" => {
            let seat = design(1, i).replace("22.2 mm", ["21 mm", "23 mm", "21.9 mm"][i]);
            reject(format!(
                "{seat}buy race = \"skf/608-2rs\" x 1 @ 2.40\nmust fit(race in pillow.seat, gap: 0.04..0.24 mm)\n"
            ))
        }
        "#CAL!" => {
            let (d, m) = compile(&design(1, i));
            match i {
                0 => cal.calibrated_date.clear(),
                1 => cal.nozzle_mm = 0.,
                _ => cal.printer.clear(),
            }
            proof(code, &d, &m, &cal)
        }
        "#CLASH!" => reject(format!(
            "{}part boss {{\n box(8 mm, 10 mm, 10 mm) |> translate({} mm, 1 mm, 5 mm)\n}}\n",
            design(18, i),
            10 + i
        )),
        "#WALL!" => reject(format!(
            "parts 4\npart shim {{\n box(22 mm, 16 mm, 0.{} mm)\n}}\nmust wall >= 1.6 mm\n",
            4 + 2 * i
        )),
        "#OVERHANG!" => {
            let (d, mut m) = compile(&format!(
                "{}part island {{\n box(6 mm, 8 mm, 3 mm) |> translate(0 mm, 0 mm, {} mm)\n}}\n",
                design(18, i),
                16 + 6 * i
            ));
            // Both disjoint shells belong to a single print job.
            let pid = m.parts[0].part_id;
            for v in &mut m.vertices {
                v.part_id = pid;
            }
            for f in &mut m.faces {
                f.part_id = pid;
            }
            m.parts.truncate(1);
            m.parts[0].bounds = m.bounds;
            proof(code, &d, &m, &cal)
        }
        "#RETAIN!" => reject(format!(
            "{}use \"std/608-2rs\" as loose, at: ({} mm, 0, 0)\n",
            design(1, i),
            60 + 20 * i
        )),
        "#BEND!" => reject(format!(
            "{}must keep bend_radius above 100 mm\n",
            design(17, i).replace("load.left", ["load.top", "load.bottom"][i])
        )),
        "#CREEPAGE!" => reject(format!(
            "{}must keep creepage above {} mm\n",
            design(16, i),
            20 + 10 * i
        )),
        "#SKETCH!" => reject(design(19, i).replace(
            "distance(a,b,span)",
            ["", "distance(a,b,2 mm)\n distance(a,b,span)"][i],
        )),
        "#GOUGE!" | "#CLAMP!" => {
            let (d, m) = compile(&design(5, i * 11));
            let p = plan_cnc_cam(&d, &m, &Default::default());
            assert!(p.verification.gouge_free && p.verification.clamp_clear);
            let mut grid = simulate_dexel_stock(&p, 0.);
            let (kind, y, z) = if code == "#GOUGE!" {
                (CamMoveKind::CutLinear, 6., 3. + i as f32)
            } else {
                (CamMoveKind::Rapid, m.bounds.max.y + 4., -1. - i as f32)
            };
            grid.apply_move(
                &p.operations[0].tool,
                &CamMove {
                    kind,
                    from: [-20., y, z],
                    to: [20., y, z],
                    arc_ij: None,
                    feed_mm_min: 500.,
                    rpm: 12000,
                    op_index: 0,
                },
            );
            let v = grid.verify();
            v.diagnostics.iter().any(|s| s.starts_with(code))
                && if code == "#GOUGE!" {
                    !v.gouge_free && v.max_gouge_mm > 0.
                } else {
                    !v.clamp_clear && v.clamp_collisions > 0
                }
        }
        "#CHATTER!" => {
            let r = analyze_milling_cut(&MillingCutSpec {
                tool_stickout_mm: 80. + 10. * i as f32,
                axial_doc_ap_mm: 12.,
                radial_woc_ae_mm: 10.,
                natural_freq_hz: Some(2000.),
                ..Default::default()
            });
            r.chatter_risk && r.diagnostic.as_deref() == Some(code)
        }
        "#DRAFT!" => {
            let (_, m) = compile(&design(18, i));
            audit_draft_angles(&m, Vec3::Z, 1.5 + i as f32)
                .violations
                .iter()
                .any(|v| v.code == code)
        }
        "#AMPACITY!" => {
            let (d, m) = compile(&design(17, i).replace("14 AWG", ["26 AWG", "24 AWG"][i]));
            crate::physics::power(&d, &m, 15.)
                .diagnostics
                .iter()
                .any(|s| s.starts_with(code) && s.contains("bus"))
        }
        "#RF_BLOCKED!" | "#FOV_CLIP!" => {
            let (_, m) = compile(&design(5, i * 11));
            let origin = Vec3::new(10., 0., -2.);
            if code == "#RF_BLOCKED!" {
                analyze_rf_keepout(
                    &m,
                    &RfAntennaSpec {
                        feed: origin,
                        frequency_ghz: [2.4, 5.][i],
                        samples: 256,
                        ..Default::default()
                    },
                )
                .unwrap()
                .diagnostic
                    == Some(code)
            } else {
                analyze_optics(
                    &m,
                    &OpticalSensorSpec::CameraFov {
                        origin,
                        axis: Vec3::Z,
                        fov_deg: [60., 90.][i],
                        samples: 256,
                    },
                )
                .unwrap()
                .diagnostic
                    == Some(code)
            }
        }
        "#METROLOGY!" => reconcile_caliper_against_nominal(
            &CaliperReading {
                feature: "pillow.seat".into(),
                value_mm: [22.6, 21.8][i],
                timestamp_ms: None,
            },
            22.2,
            0.05,
        )
        .is_some_and(|c| c.severity == Severity::Fail && c.code.as_str() == code),
        _ => unreachable!(),
    }
}
