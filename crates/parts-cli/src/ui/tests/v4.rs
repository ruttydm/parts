//! The scan, mold and sensor overlays, and the power and batch cards: what they say, where they
//! stand, and that a model without them never hears of them.

use super::*;
use parts_view::ViewPreset;

/// The three overlays, with the words their colour key has to explain.
const LABS: [(RenderMode, &[&str]); 3] = [
    (RenderMode::MetrologyDev, &["Under", "In tol", "Over"]),
    (RenderMode::MoldFill, &["Gate", "Mid", "Last / Air trap"]),
    (RenderMode::OpticsRf, &["Clear", "Blocked"]),
];

fn labs_stand_clear(sample: usize, modes: &[RenderMode]) {
    let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
    for (mode, words) in LABS.iter().filter(|(mode, _)| modes.contains(mode)) {
        state.set_render_mode(*mode);
        let readout = lab_readout(&state).expect("a readout");
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("sample {sample}, {mode:?}, {}, {size:?}", theme.label());
                let docks = [
                    "viewport_toolbar",
                    "lab_readout",
                    "mode_legend",
                    "camera_dock",
                ];
                assert_floats_apart(&rt, &docks, &context);
                assert_legend_clears_gizmo(&rt, &context);
                assert!(says(&rt, "lab_readout", &readout.figures), "{context}");
                if let Some(note) = &readout.note {
                    assert!(says(&rt, "lab_readout", note), "{context}");
                }
                for word in *words {
                    assert!(says(&rt, "mode_legend", word), "{word}: {context}");
                }
                // One line: the pill never grows into the model.
                let ([_, _, _, tall], _) = rt.presented("lab_readout").expect("the pill");
                assert!(tall <= 34.5, "the pill takes {tall}: {context}");
                state = rt.state;
            }
        }
    }
    state.set_render_mode(RenderMode::Shaded);
    let rt = window(state, (1280.0, 800.0));
    assert!(gone(&rt, "lab_readout") && gone(&rt, "mode_legend"));
}

#[test]
fn the_overlays_stand_clear_on_a_bearing_block() {
    labs_stand_clear(0, &[RenderMode::MetrologyDev, RenderMode::MoldFill]);
}

#[test]
fn the_overlays_stand_clear_on_a_cable_clip() {
    labs_stand_clear(1, &[RenderMode::MetrologyDev, RenderMode::MoldFill]);
}

#[test]
fn the_overlays_stand_clear_on_the_quad_drone() {
    labs_stand_clear(QUAD, &[RenderMode::MoldFill, RenderMode::OpticsRf]);
}

#[test]
fn a_simulated_scan_is_named_and_never_passes() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.run_v4_metrology_preview();
    let read = lab_readout(&state).expect("a readout");
    assert!(read.figures.starts_with("ICP RMS "), "{}", read.figures);
    assert!(read.figures.contains(" · Max dev "), "{}", read.figures);
    assert_eq!(read.note.as_deref(), Some("Simulated scan"));
    assert_eq!(read.severity, None);
}

#[test]
fn a_mold_reads_out_its_fill_and_its_draft() {
    let mut state = AppState::new_with_sample(1, ThemePreset::Graphite);
    state.run_v4_mold_preview();
    let read = lab_readout(&state).expect("a readout");
    assert_eq!(read.severity, Some(Severity::Fail));
    for fact in ["Fill 100%", "Clamp ", " t · Cycle ", "#DRAFT! "] {
        assert!(read.figures.contains(fact), "{fact}: {}", read.figures);
    }
    // The other parts stay on screen, so the readout says which one is molded.
    assert_eq!(read.note.as_deref(), Some("clamp only"));

    // The drone's shell is drafted for its mold.
    let mut state = AppState::new_with_sample(QUAD, ThemePreset::Graphite);
    state.run_v4_mold_preview();
    let read = lab_readout(&state).expect("a readout");
    assert!(read.figures.contains("Draft OK"), "{}", read.figures);
    assert_ne!(read.severity, Some(Severity::Fail));

    // Non-molded parts in an assembly carry the negative sentinel (-1.0) so the shader keeps them
    // neutral instead of painting them in the Gate color.
    let mold_part = state
        .v4_mold_report
        .as_ref()
        .expect("mold report")
        .parting
        .part_id;
    let scalars = state
        .viewport
        .lock()
        .unwrap()
        .stress_values
        .clone()
        .expect("mold scalars");
    let mut saw_molded = false;
    let mut saw_context = false;
    for (v, &s) in state.mesh.vertices.iter().zip(scalars.iter()) {
        if v.part_id == mold_part {
            assert!((0.0..=1.0).contains(&s), "molded scalar out of range: {s}");
            saw_molded = true;
        } else {
            assert!(
                s < -0.5,
                "non-molded part {} should stay neutral (-1.0), got {s}",
                v.part_id
            );
            saw_context = true;
        }
    }
    assert!(saw_molded && saw_context);
}

#[test]
fn a_sibling_scan_file_loads_as_a_measured_scan() {
    let dir = std::env::temp_dir().join(format!("parts_v401_sibling_scan_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    let parts_path = dir.join("block.parts");
    let scan_path = dir.join("block.scan.ply");
    std::fs::write(&parts_path, parts_lang::sample_bearing_block_source()).unwrap();

    let mut state =
        AppState::from_target(parts_path.to_str(), ThemePreset::Graphite).expect("open");
    // Write a clean ASCII PLY scan from the mesh vertices so ICP registers cleanly.
    let cloud = parts_proof::sample_synthetic_scan(
        &state.mesh,
        parts_proof::RigidTransform::from_axis_angle(
            parts_geom::Vec3::Z,
            0.0,
            parts_geom::Vec3::ZERO,
        ),
        [1.0; 3],
        0.002,
        401,
    );
    let mut ply = format!(
        "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nend_header\n",
        cloud.points.len()
    );
    for p in &cloud.points {
        use std::fmt::Write;
        let _ = writeln!(ply, "{:.4} {:.4} {:.4}", p.x, p.y, p.z);
    }
    std::fs::write(&scan_path, ply).unwrap();

    state.run_v4_metrology_preview();
    let read = lab_readout(&state).expect("measured scan readout");
    assert_eq!(read.note.as_deref(), Some("Measured scan · block.scan.ply"));
    assert_eq!(read.severity, Some(Severity::Pass));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_part_that_cannot_be_molded_says_why_once() {
    let mut state = AppState::new_with_sample(3, ThemePreset::Graphite);
    state.run_v4_mold_preview();
    assert!(state.v4_mold_report.is_none());
    every_desk(state, |rt, _, context| {
        assert_floats_apart(
            rt,
            &["viewport_toolbar", "lab_readout", "camera_dock"],
            context,
        );
        let said = ink(rt, "lab_readout");
        assert!(said[0].0.starts_with("#SOLID!"), "{said:?}: {context}");
        assert!(gone(rt, "mode_legend"), "nothing to explain: {context}");
        for (shown, _) in ink(rt, "status_bar") {
            assert!(!shown.contains("#SOLID!"), "said twice: {context}");
        }
    });
}

#[test]
fn an_assumed_antenna_is_not_a_verdict() {
    let mut state = AppState::new_with_sample(QUAD, ThemePreset::Graphite);
    state.run_v4_optics_rf_preview();
    let read = lab_readout(&state).expect("a readout");
    assert_eq!(read.figures, "FOV 0.0% blocked · RF keepout clear");
    assert_eq!((read.severity, read.note), (Some(Severity::Pass), None));

    // The rays reach far past the part: its pins would pile up, and the camera comes back after.
    let rt = window(state, (1280.0, 800.0));
    assert!(gone(&rt, "vp_pin_"));
    let mut state = rt.state;
    state.set_render_mode(RenderMode::Shaded);
    let camera = |st: &AppState| format!("{:?}", st.viewport.lock().expect("viewport").camera);
    let after = camera(&state);
    state.set_view_preset(ViewPreset::Iso);
    assert_eq!(after, camera(&state), "the part fills the stage again");

    // The rover has a board and declares neither.
    let mut state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
    state.run_v4_optics_rf_preview();
    let read = lab_readout(&state).expect("a readout");
    assert_eq!(read.note.as_deref(), Some("Assumed camera and antenna"));
    assert_ne!(read.severity, Some(Severity::Pass));
}

#[test]
fn the_overlay_menu_switches_the_new_lenses_on_and_off() {
    let mut rt = desk(QUAD, (960.0, 640.0), |_| {});
    for (key, label, mode) in [
        ("mode_optics_rf", "Optics & RF", RenderMode::OpticsRf),
        ("mode_mold", "Mold fill", RenderMode::MoldFill),
    ] {
        for lit in [true, false] {
            for control in ["btn_overlay", key] {
                let at = center(&rt, control);
                drag(&mut rt, at, at);
                settle(&mut rt);
            }
            assert_eq!(rt.state.render_mode() == mode, lit, "{label}");
            assert_eq!(gone(&rt, "lab_readout"), !lit, "{label}");
            assert_eq!(says(&rt, "btn_overlay", label), lit);
        }
    }
}

#[test]
fn only_a_model_with_a_circuit_shows_its_power() {
    for sample in 0..=POD {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        assert!(power_reading(&state).is_none(), "sample {sample}");
        state.tab = Tab::TryIt;
        let rt = window(state, (1280.0, 800.0));
        assert!(gone(&rt, "try_power_line"), "sample {sample}");
    }
}

fn the_power_line_fits(sample: usize) {
    let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    let facts = power_reading(&state).expect("a circuit").facts;
    assert!(facts[0].ends_with(" V") && facts[1].ends_with(" min"));
    every_desk(state, |rt, _, context| {
        assert_no_overlap(rt, "try_bench_pane", context);
        let line = ink(rt, "try_power_line");
        assert!(line[1].0.starts_with(&facts[0]), "{line:?}: {context}");
        assert!(inside(rt, "try_power_line", "try_bench_pane"), "{context}");
        // Everything on the bench keeps its margin.
        let ([x, _, w, _], _) = rt.presented("try_bench_pane").expect("the bench");
        for (word, [at, _, wide, _]) in ink(rt, "try_bench_pane") {
            assert!(
                at >= x + 17.5 && at + wide <= x + w - 17.5,
                "{word:?} leaves the bench: {context}"
            );
        }
    });
}

#[test]
fn the_drone_power_line_fits_the_bench() {
    the_power_line_fits(QUAD);
}

#[test]
fn the_rover_power_line_fits_the_bench() {
    the_power_line_fits(ROVER);
}

#[test]
fn an_overloaded_wire_and_a_missing_board_are_never_quiet() {
    let mut state = AppState::new_with_sample(QUAD, ThemePreset::Graphite);
    assert_eq!(power_reading(&state).unwrap().severity, Severity::Pass);
    let source = state.doc.source.clone();
    state.doc.source = source.replace("max_current: 15 A", "max_current: 40 A");
    assert_ne!(state.doc.source, source);
    state.rebuild_geometry();
    let power = power_reading(&state).expect("a circuit");
    assert_eq!(power.severity, Severity::Fail);
    assert_eq!(power.facts[0], "#AMPACITY!");
    state.tab = Tab::TryIt;
    for size in BRACKET_DESKS {
        let rt = window(state, size);
        let line = ink(&rt, "try_power_line");
        assert!(line[1].0.starts_with("#AMPACITY! · "), "{line:?} {size:?}");
        state = rt.state;
    }

    state.doc.boards.clear();
    state.rebuild_geometry();
    let power = power_reading(&state).expect("a declared circuit");
    assert_eq!(power.severity, Severity::Warn);
    assert_eq!(power.facts, ["Not solved"]);
}

#[test]
fn only_a_model_that_several_shops_make_shows_batch_prices() {
    for (sample, shown) in [
        (0, false),
        (1, false),
        (2, false),
        (3, false),
        (4, true),
        (POD, true),
    ] {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.tab = Tab::BuildIt;
        let rt = window(state, (1280.0, 1400.0));
        let card = !gone(&rt, "build_factory_section");
        assert_eq!(card, shown, "sample {sample}");
        if shown {
            assert_no_overlap(&rt, "build_factory_section", &format!("sample {sample}"));
        }
    }
}

#[test]
fn the_drone_batch_card_is_never_clipped() {
    the_batch_card_fits(QUAD);
}

#[test]
fn the_rover_batch_card_is_never_clipped() {
    the_batch_card_fits(ROVER);
}

fn the_batch_card_fits(sample: usize) {
    let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
    state.set_tab(Tab::BuildIt);
    every_desk(state, |rt, size, context| {
        assert_no_overlap(rt, "build_summary_pane", context);
        let ([x, _, w, _], _) = rt.presented("build_factory_section").expect("the card");
        for (word, [at, _, wide, _]) in ink(rt, "build_factory_section") {
            assert!(
                at >= x + 10.5 && at + wide <= x + w - 10.5,
                "{word:?} leaves the card: {context}"
            );
        }
        for words in [
            "Batch economics",
            "Qty 1",
            "Qty 100",
            "Qty 1k",
            "Break-even",
            "Assembly HTML",
            "PR bundle",
        ] {
            assert!(
                says(rt, "build_factory_section", words),
                "{words}: {context}"
            );
        }
        // Hardware without a price is left out of these figures, and the card says so.
        let said = ink(rt, "build_factory_section");
        assert!(said[1].0.starts_with("#APPROX! "), "{said:?}");
        // A file that asks for prices gets them above the bill of materials.
        if sample == QUAD && size.1 >= 800.0 {
            let pane = "build_summary_pane";
            assert!(inside(rt, "build_factory_section", pane), "{context}");
            assert!(inside(rt, "build_harness_section", pane), "{context}");
        }
    });
}

#[test]
fn batch_sizes_come_from_the_curve() {
    let state = AppState::new_with_sample(QUAD, ThemePreset::Graphite);
    let report = state.v4_factory_report().expect("prices");
    let sizes = |curve: &[parts_lang::BatchCurvePoint]| -> Vec<u32> {
        batch_points(curve).iter().map(|point| point.qty).collect()
    };
    let curve = &report.batch_curve;
    assert_eq!(sizes(curve), [1, 100, 1000]);
    assert_eq!(sizes(&curve[1..]), [10, 1000, 10000]);
    assert_eq!(sizes(&curve[..2]), [1, 10]);
    assert_eq!(
        [1, 100, 1000, 2500].map(batch_size),
        ["1", "100", "1k", "2.5k"]
    );

    let turning = turning_point(report).expect("a mold pays off");
    assert!(turning.optimal && turning.to == parts_lang::FabProcess::InjectionMold);
}

#[test]
fn a_long_critical_face_breaks_after_its_part() {
    let mut state = AppState::new_with_sample(QUAD, ThemePreset::Graphite);
    state.tab = Tab::TryIt;
    for (size, name) in [
        ((1280.0, 800.0), "core_frame.outer[5]"),
        ((960.0, 640.0), "core_frame.\nouter[5]"),
    ] {
        state.fea_result = None;
        state.sim.critical_face = "core_frame.outer[5]".to_string();
        let rt = window(state, size);
        let tile = ink(&rt, "crit_face_tile");
        assert_eq!(tile[1].0, name, "{tile:?} {size:?}");
        state = rt.state;
    }
}
