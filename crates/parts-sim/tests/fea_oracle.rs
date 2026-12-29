#![forbid(unsafe_code)]

use parts_geom::{Vec3, build_cable_clip};
use parts_lang::{
    build_scene_for_doc, parse_parts, sample_bearing_block_source, sample_cable_clip_source,
    sample_electronics_enclosure_source, sample_geared_latch_source,
};
use parts_sim::{
    FeaConfig, FilamentKind, JointDef, JointKind, PrintOrientation, SimInputs, SnapFitSpec,
    XpbdBody, XpbdConstraint, XpbdWorld, check_joint_sweep, check_tipping_stability,
    compare_orientations_fea, compute_snap_fit_curve, evaluate_declared_load,
    export_calculix_hollow_inp, export_calculix_inp, export_calculix_uniaxial_inp,
    h8_element_stiffness, is_stiffness_spd, orthotropic_stiffness_matrix, run_try_it_suite,
    simulate, solve_h8_box_cantilever, solve_h8_box_uniaxial, solve_h8_hollow_box_cantilever,
    solve_h8_mesh_fea, world_engineering_constants,
};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

#[test]
fn orthotropic_stiffness_matrices_are_spd_and_h8_rigid_modes_vanish() {
    for mat in [
        FilamentKind::Pla,
        FilamentKind::Petg,
        FilamentKind::Asa,
        FilamentKind::Pa12Cf,
    ] {
        let props = mat.props();
        for ori in [
            PrintOrientation::UprightZ,
            PrintOrientation::FlatOnSideX,
            PrintOrientation::FlatOnSideY,
        ] {
            let c = orthotropic_stiffness_matrix(props, ori);
            assert!(
                is_stiffness_spd(&c),
                "{mat} / {ori} stiffness matrix must be SPD"
            );

            let ke = h8_element_stiffness(2.5, 3.0, 2.0, &c);
            // Symmetry check
            for i in 0..24 {
                for j in 0..24 {
                    assert!(
                        (ke[i][j] - ke[j][i]).abs() < 1e-8 * ke[i][i].abs().max(1.0),
                        "K_e not symmetric at ({i},{j})"
                    );
                }
            }
            // Rigid body translation modes must yield K_e * u = 0
            for axis in 0..3 {
                let mut u = [0.0f64; 24];
                for n in 0..8 {
                    u[3 * n + axis] = 1.0;
                }
                let mut max_f = 0.0f64;
                for row in &ke {
                    let f: f64 = row.iter().zip(u.iter()).map(|(a, b)| a * b).sum();
                    max_f = max_f.max(f.abs());
                }
                assert!(
                    max_f < 1e-8,
                    "rigid translation mode {axis} residual {max_f} for {mat}/{ori}"
                );
            }
        }
    }
}

#[test]
fn analytical_uniaxial_bar_tension_within_half_percent() {
    let cases = [
        (
            FilamentKind::Pla,
            PrintOrientation::UprightZ,
            60.0,
            12.0,
            12.0,
            180.0,
        ),
        (
            FilamentKind::Petg,
            PrintOrientation::UprightZ,
            50.0,
            10.0,
            10.0,
            120.0,
        ),
        (
            FilamentKind::Asa,
            PrintOrientation::FlatOnSideX,
            48.0,
            12.0,
            8.0,
            96.0,
        ),
        (
            FilamentKind::Pa12Cf,
            PrintOrientation::FlatOnSideX,
            70.0,
            14.0,
            10.0,
            280.0,
        ),
    ];

    for (mat, ori, l, w, h, load_n) in cases {
        let cfg = FeaConfig {
            material: mat,
            orientation: ori,
            wall_loops: 3,
            infill_density: 1.0,
            creep_hours: 0.0,
            load_n,
            target_voxels_longest: 16,
        };
        let res = solve_h8_box_uniaxial(l, w, h, &cfg);
        let ec = world_engineering_constants(mat.props(), ori);
        let area = f64::from(w) * f64::from(h);
        let expected_defl = (f64::from(load_n) * f64::from(l)) / (ec.e1 * area);
        let expected_stress = f64::from(load_n) / area;

        let defl_err_pct =
            ((f64::from(res.max_deflection_mm) - expected_defl).abs() / expected_defl) * 100.0;
        let stress_err_pct =
            ((f64::from(res.peak_von_mises_mpa) - expected_stress).abs() / expected_stress) * 100.0;

        println!(
            "Uniaxial {mat}/{ori}: sim_d={:.5} ref_d={:.5} ({defl_err_pct:.4}%), sim_s={:.4} ref_s={:.4} ({stress_err_pct:.4}%)",
            res.max_deflection_mm, expected_defl, res.peak_von_mises_mpa, expected_stress
        );
        assert!(
            defl_err_pct < 0.5,
            "uniaxial deflection err {defl_err_pct:.4}% >= 0.5% for {mat}/{ori}"
        );
        assert!(
            stress_err_pct < 0.5,
            "uniaxial stress err {stress_err_pct:.4}% >= 0.5% for {mat}/{ori}"
        );
    }
}

#[test]
fn analytical_cantilever_beam_timoshenko_within_five_percent() {
    let cases = [
        (
            "slender_petg_upright",
            FilamentKind::Petg,
            PrintOrientation::UprightZ,
            80.0,
            12.0,
            8.0,
            12.0,
        ),
        (
            "medium_pla_upright",
            FilamentKind::Pla,
            PrintOrientation::UprightZ,
            50.0,
            14.0,
            10.0,
            25.0,
        ),
        (
            "slender_pa12cf_flat_y",
            FilamentKind::Pa12Cf,
            PrintOrientation::FlatOnSideY,
            96.0,
            14.0,
            10.0,
            30.0,
        ),
        (
            "medium_asa_flat_x",
            FilamentKind::Asa,
            PrintOrientation::FlatOnSideX,
            48.0,
            12.0,
            10.0,
            18.0,
        ),
    ];

    for (label, mat, ori, l, w, h, load_n) in cases {
        let cfg = FeaConfig {
            material: mat,
            orientation: ori,
            wall_loops: 3,
            infill_density: 1.0,
            creep_hours: 0.0,
            load_n,
            target_voxels_longest: 24,
        };
        let res = solve_h8_box_cantilever(l, w, h, &cfg);
        let ec = world_engineering_constants(mat.props(), ori);
        let i_sec = f64::from(w) * f64::from(h).powi(3) / 12.0;
        let area = f64::from(w) * f64::from(h);
        let ref_defl = (f64::from(load_n) * f64::from(l).powi(3)) / (3.0 * ec.e1 * i_sec)
            + (f64::from(load_n) * f64::from(l)) / ((5.0 / 6.0) * ec.g13 * area);
        let ref_stress =
            (6.0 * f64::from(load_n) * f64::from(l)) / (f64::from(w) * f64::from(h).powi(2));

        let defl_err_pct = ((f64::from(res.max_deflection_mm) - ref_defl).abs() / ref_defl) * 100.0;
        let stress_err_pct =
            ((f64::from(res.peak_von_mises_mpa) - ref_stress).abs() / ref_stress) * 100.0;

        println!(
            "Cantilever {label}: elems={} dofs={} iters={} sim_d={:.4} ref_d={:.4} ({defl_err_pct:.2}%), sim_s={:.2} ref_s={:.2} ({stress_err_pct:.2}%)",
            res.element_count,
            res.dof_count,
            res.pcg_iterations,
            res.max_deflection_mm,
            ref_defl,
            res.peak_von_mises_mpa,
            ref_stress
        );
        assert!(
            defl_err_pct < 5.0,
            "{label}: cantilever deflection err {defl_err_pct:.2}% >= 5%"
        );
        assert!(
            stress_err_pct < 5.0,
            "{label}: cantilever stress err {stress_err_pct:.2}% >= 5%"
        );
    }
}

#[test]
fn killer_fdm_anisotropy_upright_fails_flat_on_side_passes() {
    // Standing vertical cantilevered bracket arm: bending tension sigma_zz runs along world Z!
    let src = r#"parts 1
name = "Vertical Break-Bar Bracket"
material = "PETG"
part bracket {
  box(9 mm, 16 mm, 44 mm)
}
"#;
    let doc = parse_parts(src, None).expect("parse vertical bracket");
    let mesh = build_scene_for_doc(&doc, &BTreeMap::new(), 0.0).expect("build vertical bracket");

    let cfg = FeaConfig {
        material: FilamentKind::Petg,
        orientation: PrintOrientation::UprightZ,
        wall_loops: 3,
        infill_density: 1.0,
        creep_hours: 0.0,
        load_n: 85.0,
        target_voxels_longest: 18,
    };

    let results = compare_orientations_fea(&doc, &mesh, &cfg);
    assert_eq!(results.len(), 3);

    let upright = results
        .iter()
        .find(|r| r.orientation == PrintOrientation::UprightZ)
        .unwrap();
    let flat_y = results
        .iter()
        .find(|r| r.orientation == PrintOrientation::FlatOnSideY)
        .unwrap();

    println!(
        "Break-bar UprightZ   : peak_vm={:.2} MPa, interlayer={:.2} MPa, SF_XY={:.2}, SF_Z={:.2}, passed={}",
        upright.peak_von_mises_mpa,
        upright.peak_interlayer_tension_mpa,
        upright.safety_factor_xy,
        upright.safety_factor_z,
        upright.passed
    );
    println!(
        "Break-bar FlatOnSideY: peak_vm={:.2} MPa, interlayer={:.2} MPa, SF_XY={:.2}, SF_Z={:.2}, passed={}",
        flat_y.peak_von_mises_mpa,
        flat_y.peak_interlayer_tension_mpa,
        flat_y.safety_factor_xy,
        flat_y.safety_factor_z,
        flat_y.passed
    );

    assert!(
        upright.safety_factor_z < 1.5 && !upright.passed,
        "UprightZ must FAIL Z-delamination (got SF_Z={:.2}, passed={})",
        upright.safety_factor_z,
        upright.passed
    );
    assert!(
        flat_y.safety_factor_z > 2.2 && flat_y.passed,
        "FlatOnSideY must PASS with high Z-layer SF > 2.2 (got SF_Z={:.2}, SF_XY={:.2}, passed={})",
        flat_y.safety_factor_z,
        flat_y.safety_factor_xy,
        flat_y.passed
    );
    assert_eq!(
        upright.stress_field.vertex_stress_01.len(),
        mesh.vertices.len(),
        "StressField must map smoothly to every scene vertex"
    );
    assert!(
        !upright.stress_field.zones.is_empty(),
        "StressField must identify localized high-stress hotspot zones"
    );
    assert!(
        upright.stress_field.zones[0].z_tension_ratio
            > flat_y.stress_field.zones[0].z_tension_ratio,
        "UprightZ hotspot must show much higher Z-tension delamination ratio than FlatOnSideY"
    );
}

#[test]
fn creep_knockdown_increases_deflection_and_reduces_safety_factor() {
    let base_cfg = FeaConfig {
        material: FilamentKind::Petg,
        orientation: PrintOrientation::FlatOnSideX,
        wall_loops: 3,
        infill_density: 0.35,
        creep_hours: 0.0,
        load_n: 18.0,
        target_voxels_longest: 18,
    };
    let creep_cfg = FeaConfig {
        creep_hours: 1000.0,
        ..base_cfg
    };

    let t0 = solve_h8_box_cantilever(56.0, 12.0, 10.0, &base_cfg);
    let t1000 = solve_h8_box_cantilever(56.0, 12.0, 10.0, &creep_cfg);

    println!(
        "Creep knockdown (0h vs 1000h): defl {:.4} -> {:.4} mm, SF_Z {:.2} -> {:.2}",
        t0.max_deflection_mm, t1000.max_deflection_mm, t0.safety_factor_z, t1000.safety_factor_z
    );
    assert!(
        t1000.max_deflection_mm > t0.max_deflection_mm * 1.15,
        "1000h creep must visibly increase deflection"
    );
    assert!(
        t1000.safety_factor_z < t0.safety_factor_z * 0.92,
        "1000h creep must noticeably lower Z safety factor"
    );
    assert!(
        t1000.safety_factor_xy < t0.safety_factor_xy * 0.92,
        "1000h creep must noticeably lower XY safety factor"
    );
}

#[test]
fn twenty_part_calculix_fea_oracle_corpus() {
    struct CorpusCase {
        name: &'static str,
        kind: &'static str,
        l: f32,
        w: f32,
        h: f32,
        wall: Option<f32>,
        load_n: f32,
        mat: FilamentKind,
        ori: PrintOrientation,
    }

    let cases = [
        // 4 Uniaxial bars across all 4 filaments & orientations
        CorpusCase {
            name: "01_uniaxial_pla_z",
            kind: "uniaxial_bar",
            l: 60.0,
            w: 12.0,
            h: 12.0,
            wall: None,
            load_n: 200.0,
            mat: FilamentKind::Pla,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "02_uniaxial_petg_x",
            kind: "uniaxial_bar",
            l: 50.0,
            w: 10.0,
            h: 10.0,
            wall: None,
            load_n: 120.0,
            mat: FilamentKind::Petg,
            ori: PrintOrientation::FlatOnSideX,
        },
        CorpusCase {
            name: "03_uniaxial_asa_y",
            kind: "uniaxial_bar",
            l: 64.0,
            w: 14.0,
            h: 10.0,
            wall: None,
            load_n: 140.0,
            mat: FilamentKind::Asa,
            ori: PrintOrientation::FlatOnSideY,
        },
        CorpusCase {
            name: "04_uniaxial_pa12cf_x",
            kind: "uniaxial_bar",
            l: 72.0,
            w: 12.0,
            h: 10.0,
            wall: None,
            load_n: 260.0,
            mat: FilamentKind::Pa12Cf,
            ori: PrintOrientation::FlatOnSideX,
        },
        // 12 Solid cantilevers, bracket arms, and enclosure ribs across aspect ratios & orientations
        CorpusCase {
            name: "05_slender_petg_z",
            kind: "cantilever_beam",
            l: 80.0,
            w: 12.0,
            h: 8.0,
            wall: None,
            load_n: 10.0,
            mat: FilamentKind::Petg,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "06_slender_pla_y",
            kind: "cantilever_beam",
            l: 76.0,
            w: 10.0,
            h: 8.0,
            wall: None,
            load_n: 12.0,
            mat: FilamentKind::Pla,
            ori: PrintOrientation::FlatOnSideY,
        },
        CorpusCase {
            name: "07_slender_asa_x",
            kind: "cantilever_beam",
            l: 72.0,
            w: 12.0,
            h: 8.0,
            wall: None,
            load_n: 8.0,
            mat: FilamentKind::Asa,
            ori: PrintOrientation::FlatOnSideX,
        },
        CorpusCase {
            name: "08_slender_pa12cf_z",
            kind: "cantilever_beam",
            l: 96.0,
            w: 14.0,
            h: 10.0,
            wall: None,
            load_n: 30.0,
            mat: FilamentKind::Pa12Cf,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "09_bracket_arm_petg_z",
            kind: "cantilever_beam",
            l: 54.0,
            w: 14.0,
            h: 10.0,
            wall: None,
            load_n: 22.0,
            mat: FilamentKind::Petg,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "10_bracket_arm_pla_x",
            kind: "cantilever_beam",
            l: 52.0,
            w: 16.0,
            h: 10.0,
            wall: None,
            load_n: 20.0,
            mat: FilamentKind::Pla,
            ori: PrintOrientation::FlatOnSideX,
        },
        CorpusCase {
            name: "11_bracket_arm_asa_y",
            kind: "cantilever_beam",
            l: 58.0,
            w: 12.0,
            h: 9.0,
            wall: None,
            load_n: 16.0,
            mat: FilamentKind::Asa,
            ori: PrintOrientation::FlatOnSideY,
        },
        CorpusCase {
            name: "12_bracket_arm_pa12cf_y",
            kind: "cantilever_beam",
            l: 64.0,
            w: 15.0,
            h: 10.0,
            wall: None,
            load_n: 35.0,
            mat: FilamentKind::Pa12Cf,
            ori: PrintOrientation::FlatOnSideY,
        },
        CorpusCase {
            name: "13_enclosure_rib_petg_z",
            kind: "cantilever_beam",
            l: 42.0,
            w: 8.0,
            h: 6.0,
            wall: None,
            load_n: 9.0,
            mat: FilamentKind::Petg,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "14_enclosure_rib_pla_y",
            kind: "cantilever_beam",
            l: 48.0,
            w: 10.0,
            h: 7.0,
            wall: None,
            load_n: 14.0,
            mat: FilamentKind::Pla,
            ori: PrintOrientation::FlatOnSideY,
        },
        CorpusCase {
            name: "15_enclosure_rib_asa_z",
            kind: "cantilever_beam",
            l: 45.0,
            w: 9.0,
            h: 7.0,
            wall: None,
            load_n: 11.0,
            mat: FilamentKind::Asa,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "16_enclosure_rib_pa12cf_x",
            kind: "cantilever_beam",
            l: 50.0,
            w: 10.0,
            h: 8.0,
            wall: None,
            load_n: 18.0,
            mat: FilamentKind::Pa12Cf,
            ori: PrintOrientation::FlatOnSideX,
        },
        // 4 Hollow rectangular box-beams (slender L/W >= 8, wall = W/6 = H/6 for exact voxel section)
        CorpusCase {
            name: "17_hollow_tube_petg_z",
            kind: "hollow_box_beam",
            l: 108.0,
            w: 12.0,
            h: 12.0,
            wall: Some(2.0),
            load_n: 14.0,
            mat: FilamentKind::Petg,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "18_hollow_tube_pla_y",
            kind: "hollow_box_beam",
            l: 120.0,
            w: 15.0,
            h: 15.0,
            wall: Some(2.5),
            load_n: 26.0,
            mat: FilamentKind::Pla,
            ori: PrintOrientation::FlatOnSideY,
        },
        CorpusCase {
            name: "19_hollow_tube_asa_z",
            kind: "hollow_box_beam",
            l: 96.0,
            w: 12.0,
            h: 12.0,
            wall: Some(2.0),
            load_n: 12.0,
            mat: FilamentKind::Asa,
            ori: PrintOrientation::UprightZ,
        },
        CorpusCase {
            name: "20_hollow_tube_pa12cf_y",
            kind: "hollow_box_beam",
            l: 132.0,
            w: 15.0,
            h: 15.0,
            wall: Some(2.5),
            load_n: 36.0,
            mat: FilamentKind::Pa12Cf,
            ori: PrintOrientation::FlatOnSideY,
        },
    ];
    assert_eq!(cases.len(), 20);

    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let deck_dir = std::env::temp_dir().join(format!("parts_sim_fea_oracle_{nanos}"));
    std::fs::create_dir_all(&deck_dir).expect("create temp deck dir");

    let mut manifest_json = String::from("{\n  \"cases\": [\n");
    for (idx, c) in cases.iter().enumerate() {
        let cfg = FeaConfig {
            material: c.mat,
            orientation: c.ori,
            wall_loops: 3,
            infill_density: 1.0,
            creep_hours: 0.0,
            load_n: c.load_n,
            target_voxels_longest: 24,
        };

        let (res, deck_str) = match c.kind {
            "uniaxial_bar" => (
                solve_h8_box_uniaxial(c.l, c.w, c.h, &cfg),
                export_calculix_uniaxial_inp(c.l, c.w, c.h, &cfg),
            ),
            "hollow_box_beam" => {
                let wall = c.wall.unwrap();
                (
                    solve_h8_hollow_box_cantilever(c.l, c.w, c.h, wall, &cfg),
                    export_calculix_hollow_inp(c.l, c.w, c.h, wall, &cfg),
                )
            }
            _ => (
                solve_h8_box_cantilever(c.l, c.w, c.h, &cfg),
                export_calculix_inp(c.l, c.w, c.h, &cfg),
            ),
        };

        let inp_name = format!("{}.inp", c.name);
        std::fs::write(deck_dir.join(&inp_name), deck_str).expect("write .inp deck");

        let comma = if idx + 1 < cases.len() { "," } else { "" };
        let wall_json = match c.wall {
            Some(w) => format!("{w:.4}"),
            None => "null".to_string(),
        };
        let _ = writeln!(
            manifest_json,
            "    {{\"name\": \"{}\", \"inp_file\": \"{}\", \"kind\": \"{}\", \"length_mm\": {:.4}, \"width_mm\": {:.4}, \"height_mm\": {:.4}, \"wall_mm\": {}, \"load_n\": {:.4}, \"material\": \"{}\", \"orientation\": \"{}\", \"sim_deflection_mm\": {:.6}, \"sim_peak_stress_mpa\": {:.6}, \"max_err_pct\": 5.0}}{}",
            c.name,
            inp_name,
            c.kind,
            c.l,
            c.w,
            c.h,
            wall_json,
            c.load_n,
            c.mat.as_str(),
            c.ori.as_str(),
            res.max_deflection_mm,
            res.peak_von_mises_mpa,
            comma
        );
    }
    manifest_json.push_str("  ]\n}\n");
    let manifest_path = deck_dir.join("manifest.json");
    std::fs::write(&manifest_path, manifest_json).expect("write manifest.json");

    let oracle_script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/oracles/calculix_fea_oracle.py");
    assert!(
        oracle_script.is_file(),
        "oracle script missing at {}",
        oracle_script.display()
    );

    let output = Command::new("python3")
        .arg(&oracle_script)
        .arg(&deck_dir)
        .arg("--manifest")
        .arg(&manifest_path)
        .output()
        .expect("run calculix_fea_oracle.py");

    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    println!("{stdout}");
    if !stderr.is_empty() {
        eprintln!("{stderr}");
    }

    let _ = std::fs::remove_dir_all(&deck_dir);
    assert!(
        output.status.success(),
        "calculix_fea_oracle.py failed (exit {:?}):\n{stdout}\n{stderr}",
        output.status.code()
    );
}

#[test]
fn mesh_fea_on_bearing_block_and_enclosure_produces_stress_field() {
    let bdoc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let bmesh = build_scene_for_doc(&bdoc, &BTreeMap::new(), 0.0).unwrap();
    let bres = solve_h8_mesh_fea(
        &bdoc,
        &bmesh,
        &FeaConfig {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            wall_loops: 3,
            infill_density: 0.30,
            creep_hours: 0.0,
            load_n: 35.0,
            target_voxels_longest: 16,
        },
    );
    assert!(
        bres.element_count > 50,
        "expected voxelized housing elements"
    );
    assert!(bres.peak_von_mises_mpa > 0.1);
    assert!(bres.max_deflection_mm > 0.0);
    assert_eq!(
        bres.stress_field.vertex_stress_01.len(),
        bmesh.vertices.len()
    );
    assert!(!bres.stress_field.zones.is_empty());

    let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let emesh = build_scene_for_doc(&edoc, &BTreeMap::new(), 0.0).unwrap();
    let eres = solve_h8_mesh_fea(
        &edoc,
        &emesh,
        &FeaConfig {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            wall_loops: 3,
            infill_density: 0.25,
            creep_hours: 0.0,
            load_n: 20.0,
            target_voxels_longest: 16,
        },
    );
    assert!(eres.element_count > 50);
    assert_eq!(
        eres.stress_field.vertex_stress_01.len(),
        emesh.vertices.len()
    );
}

#[test]
fn kinematics_sweep_tipping_snap_fit_and_xpbd_try_it_suite() {
    // 1. Real BVH swept clearance across Revolute, Prismatic, Helical, and Cylindrical joints
    // 1a. CableClip latch rotating around M3 steel hinge pin (clear across 0..115 deg)
    let clip_mesh = build_cable_clip(&BTreeMap::new(), 0.0, None);
    let hinge_pivot = clip_mesh
        .face_by_path("clamp.hinge_bore")
        .expect("hinge bore")
        .centroid;

    let pin_sweep = check_joint_sweep(
        &clip_mesh,
        &JointDef {
            name: "latch_around_pin".into(),
            moving_part: "latch".into(),
            ground_part: "pin_m3".into(),
            kind: JointKind::Revolute {
                axis: Vec3::Y,
                pivot: hinge_pivot,
                min_deg: 0.0,
                max_deg: 115.0,
            },
        },
        16,
    );
    println!("CableClip latch-vs-pin 0..115 sweep: {}", pin_sweep.note);
    assert!(
        pin_sweep.clear,
        "expected latch-vs-pin 0..115 deg clear: {}",
        pin_sweep.note
    );
    assert!(pin_sweep.min_clearance_mm > 0.05);

    // 1b. Declarative two-part hinged arm & base stop: clear 0..90 deg, collides swinging -25 deg!
    let hinge_doc = parse_parts(
        r#"parts 1
name = "Hinged Arm Test"
part base {
  box(30 mm, 20 mm, 8 mm)
}
part arm {
  box(24 mm, 10 mm, 6 mm) |> translate(16 mm, 0 mm, 12 mm)
}
"#,
        None,
    )
    .unwrap();
    let hinge_mesh = build_scene_for_doc(&hinge_doc, &BTreeMap::new(), 0.0).unwrap();

    let rev_clear = check_joint_sweep(
        &hinge_mesh,
        &JointDef {
            name: "arm_hinge_up".into(),
            moving_part: "arm".into(),
            ground_part: "base".into(),
            kind: JointKind::Revolute {
                axis: Vec3::Y,
                pivot: Vec3::new(0.0, 0.0, 15.0),
                min_deg: 0.0,
                max_deg: -90.0, // swings +X arm upward in +Z away from base!
            },
        },
        14,
    );
    println!("Hinged arm upward sweep: {}", rev_clear.note);
    assert!(
        rev_clear.clear,
        "upward swing must stay collision-free: {}",
        rev_clear.note
    );
    assert!(rev_clear.min_clearance_mm > 1.0);

    let rev_clash = check_joint_sweep(
        &hinge_mesh,
        &JointDef {
            name: "arm_hinge_down".into(),
            moving_part: "arm".into(),
            ground_part: "base".into(),
            kind: JointKind::Revolute {
                axis: Vec3::Y,
                pivot: Vec3::new(0.0, 0.0, 15.0),
                min_deg: 0.0,
                max_deg: 60.0, // swings +X arm downward straight into base!
            },
        },
        14,
    );
    println!("Hinged arm downward sweep: {}", rev_clash.note);
    assert!(!rev_clash.clear, "downward swing into base must collide");
    assert!(rev_clash.first_collision_param.is_some());

    // 1c. Prismatic, Helical, and Cylindrical sweeps on the same two-part scene
    let pris_clear = check_joint_sweep(
        &hinge_mesh,
        &JointDef {
            name: "arm_lift".into(),
            moving_part: "arm".into(),
            ground_part: "base".into(),
            kind: JointKind::Prismatic {
                axis: Vec3::Z,
                min_mm: 0.0,
                max_mm: 15.0,
            },
        },
        8,
    );
    assert!(
        pris_clear.clear,
        "prismatic lift must clear: {}",
        pris_clear.note
    );

    let pris_clash = check_joint_sweep(
        &hinge_mesh,
        &JointDef {
            name: "arm_drop".into(),
            moving_part: "arm".into(),
            ground_part: "base".into(),
            kind: JointKind::Prismatic {
                axis: Vec3::Z,
                min_mm: 0.0,
                max_mm: -10.0,
            },
        },
        10,
    );
    assert!(!pris_clash.clear, "prismatic plunge into base must collide");

    let helical_clear = check_joint_sweep(
        &hinge_mesh,
        &JointDef {
            name: "arm_helix".into(),
            moving_part: "arm".into(),
            ground_part: "base".into(),
            kind: JointKind::Helical {
                axis: Vec3::Z,
                pivot: Vec3::new(0.0, 0.0, 15.0),
                pitch_mm: 6.0,
                max_deg: 180.0,
            },
        },
        10,
    );
    assert!(
        helical_clear.clear,
        "upward helix must clear: {}",
        helical_clear.note
    );

    let cyl_clear = check_joint_sweep(
        &hinge_mesh,
        &JointDef {
            name: "arm_cyl".into(),
            moving_part: "arm".into(),
            ground_part: "base".into(),
            kind: JointKind::Cylindrical {
                axis: Vec3::Z,
                pivot: Vec3::new(0.0, 0.0, 15.0),
                max_deg: 90.0,
                max_mm: 10.0,
            },
        },
        9,
    );
    assert!(
        cyl_clear.clear,
        "cylindrical lift+rotate must clear: {}",
        cyl_clear.note
    );

    // 2. Tipping stability: wide bearing block stable vs narrow tall column under lateral push tips
    let bdoc = parse_parts(sample_bearing_block_source(), None).unwrap();
    let bmesh = build_scene_for_doc(&bdoc, &BTreeMap::new(), 0.0).unwrap();
    let tip_ok = check_tipping_stability(&bmesh, 15.0, None);
    println!("BearingBlock tipping: {}", tip_ok.note);
    assert!(tip_ok.stable_at_tilt);
    assert!((tip_ok.support_margin_mm - 9.0).abs() < 0.2);
    assert!(tip_ok.critical_tilt_deg > 22.0);

    let tall_doc = parse_parts(
        "parts 1\nname = \"Tall Tower\"\npart col { box(10 mm, 10 mm, 80 mm) }\n",
        None,
    )
    .unwrap();
    let tall_mesh = build_scene_for_doc(&tall_doc, &BTreeMap::new(), 0.0).unwrap();
    let tip_tall = check_tipping_stability(&tall_mesh, 15.0, None);
    println!("TallTower tipping: {}", tip_tall.note);
    assert!(
        !tip_tall.stable_at_tilt,
        "80mm tall x 10mm wide tower must tip before 15 deg"
    );
    assert!(tip_tall.critical_tilt_deg < 8.0);

    let tip_pushed = check_tipping_stability(
        &bmesh,
        0.0,
        Some((Vec3::new(0.0, 0.0, 40.0), Vec3::new(20.0, 0.0, 0.0))),
    );
    assert!(
        !tip_pushed.stable_at_tilt,
        "20 N side push at z=40 mm must tip 50g part"
    );

    // 3. Tapered cantilever snap-fit curves: tapered beam reduces strain vs uniform beam
    let uniform_spec = SnapFitSpec {
        beam_length_mm: 20.0,
        base_thickness_mm: 2.5,
        tip_thickness_mm: 2.5,
        width_mm: 10.0,
        undercut_mm: 2.2,
        lead_angle_deg: 30.0,
        return_angle_deg: 65.0,
        friction_mu: 0.25,
        material: FilamentKind::Pla,
    };
    let tapered_spec = SnapFitSpec {
        tip_thickness_mm: 1.25,
        material: FilamentKind::Petg,
        ..uniform_spec
    };
    let rep_uniform = compute_snap_fit_curve(&uniform_spec);
    let rep_tapered = compute_snap_fit_curve(&tapered_spec);
    println!(
        "SnapFit PLA uniform: strain={:.2}% (allow {:.1}%, pass={}), insert={:.1} N, hold={:.1} N",
        rep_uniform.max_strain_pct,
        rep_uniform.allowable_strain_pct,
        rep_uniform.passes_strain,
        rep_uniform.peak_insertion_n,
        rep_uniform.retention_n
    );
    println!(
        "SnapFit PETG tapered: strain={:.2}% (allow {:.1}%, pass={}), insert={:.1} N, hold={:.1} N",
        rep_tapered.max_strain_pct,
        rep_tapered.allowable_strain_pct,
        rep_tapered.passes_strain,
        rep_tapered.peak_insertion_n,
        rep_tapered.retention_n
    );
    assert!(
        !rep_uniform.passes_strain,
        "stiff uniform PLA snap should exceed 2.0% strain"
    );
    assert!(
        rep_tapered.passes_strain,
        "tapered PETG snap should stay safely below 3.5% strain"
    );
    assert!(rep_tapered.max_strain_pct < rep_uniform.max_strain_pct);
    assert!(rep_tapered.retention_n > rep_tapered.peak_insertion_n);
    assert_eq!(rep_tapered.curve.len(), 25);

    // 4. Deterministic 120 Hz XPBD Try-It suite across all 4 model kinds
    let cdoc = parse_parts(sample_cable_clip_source(), None).unwrap();
    let cparams = cdoc.current_params();
    let try_clip_a = run_try_it_suite(
        &cdoc,
        &clip_mesh,
        &cparams,
        &SimInputs {
            latch_angle_deg: 55.0,
            ..SimInputs::default()
        },
    );
    let try_clip_b = run_try_it_suite(
        &cdoc,
        &clip_mesh,
        &cparams,
        &SimInputs {
            latch_angle_deg: 55.0,
            ..SimInputs::default()
        },
    );
    assert_eq!(try_clip_a.dt_hz, 120);
    assert_eq!(try_clip_a.frames_simulated, 120);
    assert!(
        try_clip_a.passed,
        "CableClip Try-It should pass: {:?}",
        try_clip_a.assertions
    );
    // Bit-for-bit determinism check
    assert_eq!(
        try_clip_a.final_angles_deg, try_clip_b.final_angles_deg,
        "120 Hz XPBD solver must be bit-for-bit deterministic"
    );

    let try_bearing =
        run_try_it_suite(&bdoc, &bmesh, &bdoc.current_params(), &SimInputs::default());
    assert!(
        try_bearing.passed,
        "BearingBlock Try-It should pass: {:?}",
        try_bearing.assertions
    );

    let edoc = parse_parts(sample_electronics_enclosure_source(), None).unwrap();
    let emesh = build_scene_for_doc(&edoc, &BTreeMap::new(), 0.0).unwrap();
    let try_enc = run_try_it_suite(&edoc, &emesh, &edoc.current_params(), &SimInputs::default());
    assert!(
        try_enc.passed,
        "ElectronicsEnclosure Try-It should pass: {:?}",
        try_enc.assertions
    );

    let gdoc = parse_parts(
        "parts 1\nname = \"Geared Snap Latch\"\npart housing { box(48 mm, 36 mm, 14 mm) }\n",
        None,
    )
    .unwrap();
    let gmesh = build_scene_for_doc(&gdoc, &BTreeMap::new(), 0.0).unwrap();
    let try_gear = run_try_it_suite(&gdoc, &gmesh, &BTreeMap::new(), &SimInputs::default());
    assert!(
        try_gear.passed,
        "Geared Snap Latch Try-It should pass: {:?}",
        try_gear.assertions
    );
    assert!(
        try_gear
            .assertions
            .iter()
            .any(|a| a.name == "expect_gear_turns_freely" && a.passed)
    );
    assert!(
        try_gear
            .assertions
            .iter()
            .any(|a| a.name == "expect_latch_latches" && a.passed)
    );
    assert!(
        try_gear
            .assertions
            .iter()
            .any(|a| a.name == "expect_snap_strain_safe" && a.passed)
    );
}

#[test]
fn xpbd_featherstone_gear_inertia_detent_and_limits() {
    // Compare uncoupled rotor vs Featherstone geared rotor (ratio 2.0 to heavy flywheel)
    let mut uncoupled = XpbdWorld::new();
    uncoupled.damping = 0.0;
    let r0 = uncoupled.add_body(XpbdBody {
        id: 0,
        name: "rotor".into(),
        inv_mass: 1.0,
        inv_inertia: 1.0 / 0.001,
        pos: Vec3::ZERO,
        vel: Vec3::ZERO,
        angle_rad: 0.0,
        omega: 0.0,
        is_static: false,
        friction: 0.0,
        restitution: 0.0,
    });
    uncoupled.set_external_torque(r0, 0.01);
    let traj_free = uncoupled.simulate_frames(60);

    let mut geared = XpbdWorld::new();
    geared.damping = 0.0;
    let g_drive = geared.add_body(XpbdBody {
        id: 0,
        name: "drive".into(),
        inv_mass: 1.0,
        inv_inertia: 1.0 / 0.001,
        pos: Vec3::ZERO,
        vel: Vec3::ZERO,
        angle_rad: 0.0,
        omega: 0.0,
        is_static: false,
        friction: 0.0,
        restitution: 0.0,
    });
    let g_fly = geared.add_body(XpbdBody {
        id: 1,
        name: "flywheel".into(),
        inv_mass: 1.0,
        inv_inertia: 1.0 / 0.002,
        pos: Vec3::new(20.0, 0.0, 0.0),
        vel: Vec3::ZERO,
        angle_rad: 0.0,
        omega: 0.0,
        is_static: false,
        friction: 0.0,
        restitution: 0.0,
    });
    geared.add_constraint(XpbdConstraint::GearRatio {
        body_a: g_drive,
        body_b: g_fly,
        ratio: 2.0,
        compliance: 1e-8,
    });
    // Reflected Featherstone inertia: I_eff = 0.001 + 2^2 * 0.002 = 0.009 (9x slower accel!)
    let inv_i = geared.articulated_inv_inertias();
    assert!(((1.0 / inv_i[g_drive]) - 0.009).abs() < 1e-5);
    geared.set_external_torque(g_drive, 0.01);
    let traj_geared = geared.simulate_frames(60);

    let free_deg = traj_free.last().unwrap().angles_deg["rotor"];
    let drive_deg = traj_geared.last().unwrap().angles_deg["drive"];
    let fly_deg = traj_geared.last().unwrap().angles_deg["flywheel"];
    assert!(
        drive_deg < free_deg * 0.2,
        "Featherstone reflected flywheel inertia must dramatically slow drive acceleration"
    );
    assert!(
        (fly_deg - 2.0 * drive_deg).abs() < 1.0,
        "gear ratio 2.0 must hold accurately (drive={drive_deg:.2}°, fly={fly_deg:.2}°)"
    );

    // Verify RevoluteLimit clamping & periodic ratchet detent capture
    let mut detent_world = XpbdWorld::new();
    detent_world.damping = 0.004;
    let dial = detent_world.add_body(XpbdBody {
        id: 0,
        name: "dial".into(),
        inv_mass: 1.0,
        inv_inertia: 1.0 / 0.0004,
        pos: Vec3::ZERO,
        vel: Vec3::ZERO,
        angle_rad: 26.0_f32.to_radians(),
        omega: 0.0,
        is_static: false,
        friction: 0.05,
        restitution: 0.0,
    });
    detent_world.add_constraint(XpbdConstraint::RevoluteLimit {
        body: dial,
        min_rad: 0.0,
        max_rad: 90.0_f32.to_radians(),
        compliance: 1e-6,
    });
    detent_world.add_constraint(XpbdConstraint::SpringPawl {
        body: dial,
        rest_rad: 0.0,
        stiffness: 0.0,
        detent_step_rad: 30.0_f32.to_radians(),
        detent_depth_nm: 0.012,
    });
    let det_traj = detent_world.simulate_frames(120);
    let final_dial = det_traj.last().unwrap().angles_deg["dial"];
    assert!(
        (final_dial - 30.0).abs() < 2.0,
        "dial starting at 26° should snap into nearest 30° detent notch (got {final_dial:.2}°)"
    );
}

#[test]
fn adaptive_h8_refinement_on_geared_latch_converges_with_beam_theory_and_declared_load() {
    let gdoc = parse_parts(sample_geared_latch_source(), None).expect("parse geared latch");
    let gparams = gdoc.current_params();
    let mesh45 =
        build_scene_for_doc(&gdoc, &BTreeMap::new(), 45.0).expect("build geared latch 45°");

    // 1. At 35 N overload / 45° latch angle: adaptive L2 H8 FEA must trigger and agree closely
    //    with analytical beam-theory hook-root stress (eliminating the old coarse 6.0x vs 1.2x gap!).
    let fea_35 = solve_h8_mesh_fea(
        &gdoc,
        &mesh45,
        &FeaConfig {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            wall_loops: 3,
            infill_density: 0.30,
            creep_hours: 0.0,
            load_n: 35.0,
            target_voxels_longest: 16,
        },
    );
    let beam_35 = simulate(
        &gdoc,
        &mesh45,
        &gparams,
        &SimInputs {
            load_n: 35.0,
            latch_angle_deg: 45.0,
            snap_force_n: 35.0,
        },
    );

    println!(
        "GearedLatch 35 N / 45° UprightZ: L{} elems={} dofs={} delta={:.1}% peak_vm={:.2} MPa (beam={:.2} MPa, ref={:?}) SF_XY={:.2} SF_Z={:.2} (beam SF_Z={:.2}) crit={} prov={}",
        fea_35.refinement_level,
        fea_35.element_count,
        fea_35.dof_count,
        fea_35.coarse_vs_refined_delta_pct,
        fea_35.peak_von_mises_mpa,
        beam_35.peak_stress_mpa,
        fea_35.analytical_crosscheck_mpa,
        fea_35.safety_factor_xy,
        fea_35.safety_factor_z,
        beam_35.safety_factor_z,
        fea_35.critical_face,
        fea_35.provenance
    );

    assert_eq!(
        fea_35.refinement_level, 2,
        "geared-latch must trigger Pass 2 adaptive local H8 refinement"
    );
    assert!(
        fea_35.element_count >= 600,
        "refined cam_gear H8 mesh should have >= 600 elements (got {})",
        fea_35.element_count
    );
    assert!(
        fea_35.analytical_crosscheck_mpa.is_some(),
        "analytical cross-check metadata should be populated"
    );
    assert!(
        fea_35.safety_factor_z < 1.5 && !fea_35.passed,
        "at 35 N overload on UprightZ, refined H8 FEA must agree with beam theory that SF_Z < 1.5 (got SF_Z={:.2}, beam SF_Z={:.2})",
        fea_35.safety_factor_z,
        beam_35.safety_factor_z
    );
    let sf_ratio = fea_35.safety_factor_z / beam_35.safety_factor_z.max(0.01);
    assert!(
        (0.65..=1.45).contains(&sf_ratio),
        "refined H8 FEA SF_Z ({:.2}) and beam-theory SF_Z ({:.2}) must agree closely (ratio={:.2})",
        fea_35.safety_factor_z,
        beam_35.safety_factor_z,
        sf_ratio
    );

    // 2. At 20 N declared load (`must hold 20 N on cam.hook, safety_factor: 1.8`), linear elastic
    //    scaling holds cleanly and `cam.hook` meets its design intent!
    let fea_20 = solve_h8_mesh_fea(
        &gdoc,
        &mesh45,
        &FeaConfig {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            wall_loops: 3,
            infill_density: 0.30,
            creep_hours: 0.0,
            load_n: 20.0,
            target_voxels_longest: 16,
        },
    );
    println!(
        "GearedLatch 20 N / 45° UprightZ: L{} elems={} peak_vm={:.2} MPa SF_XY={:.2} SF_Z={:.2} passed={}",
        fea_20.refinement_level,
        fea_20.element_count,
        fea_20.peak_von_mises_mpa,
        fea_20.safety_factor_xy,
        fea_20.safety_factor_z,
        fea_20.passed
    );
    assert!(
        fea_20.passed && fea_20.safety_factor_z >= 1.75,
        "at declared 20 N load, geared-latch cam.hook should meet design intent (SF_Z={:.2})",
        fea_20.safety_factor_z
    );
    // Exact linear-elastic load proportionality check (35/20 = 1.75)
    let stress_scale = fea_35.peak_von_mises_mpa / fea_20.peak_von_mises_mpa.max(1e-4);
    assert!(
        (stress_scale - 1.75).abs() < 0.05,
        "H8 FEA stress must scale linearly with load (35/20 = 1.75, got {stress_scale:.4})"
    );

    // 3. FlatOnSideY (cam printed flat on rear face) yields dramatically higher Z-layer SF than UprightZ
    let orient_cmp = compare_orientations_fea(
        &gdoc,
        &mesh45,
        &FeaConfig {
            material: FilamentKind::Petg,
            orientation: PrintOrientation::UprightZ,
            wall_loops: 3,
            infill_density: 0.30,
            creep_hours: 0.0,
            load_n: 35.0,
            target_voxels_longest: 16,
        },
    );
    let up = orient_cmp
        .iter()
        .find(|r| r.orientation == PrintOrientation::UprightZ)
        .unwrap();
    let flat_y = orient_cmp
        .iter()
        .find(|r| r.orientation == PrintOrientation::FlatOnSideY)
        .unwrap();
    assert!(
        flat_y.safety_factor_z > up.safety_factor_z * 1.8,
        "FlatOnSideY SF_Z ({:.2}) should strongly beat UprightZ SF_Z ({:.2})",
        flat_y.safety_factor_z,
        up.safety_factor_z
    );

    // 4. Declared load safety helper: passes at 20 N (SF >= 1.8), warns at 24 N, fails at 35 N
    let v20 = evaluate_declared_load(&gdoc, &mesh45, 20.0, 1.8, 45.0);
    println!("evaluate_declared_load 20 N: {v20:?}");
    assert!(v20.passed && !v20.warn);
    assert!(v20.min_sf >= 1.8);

    let v24 = evaluate_declared_load(&gdoc, &mesh45, 24.0, 1.8, 45.0);
    println!("evaluate_declared_load 24 N: {v24:?}");
    assert!(
        !v24.passed && v24.warn,
        "24 N should warn (above 1.5 floor, below 1.8 target)"
    );

    let v35 = evaluate_declared_load(&gdoc, &mesh45, 35.0, 1.8, 45.0);
    println!("evaluate_declared_load 35 N: {v35:?}");
    assert!(!v35.passed && !v35.warn, "35 N overload should hard-fail");
    assert!(((v20.min_sf / v35.min_sf) - 1.75).abs() < 0.05);
}
