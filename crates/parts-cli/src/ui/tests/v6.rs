//! The battery module and the frontier lenses: where they are offered, what they claim, where they
//! stand, and that a learned preview never passes for a result.

use super::super::frontier::{battery_line, legend_entries, life_line, preview_status, relevance};
use super::super::sidebar::{LONG_LIST, check_rows};
use super::super::viewport::lenses;
use super::*;
use crate::state::V6Preview;
use crate::theme::contrast_ratio;
use parts_sim::surrogate::{
    SURROGATE_OOD, SurrogateTrainSpec, TrainedSurrogate, distill_surrogate_for_doc,
};
use std::sync::OnceLock;

const FRONTIER: [RenderMode; 6] = [
    RenderMode::EmField,
    RenderMode::MpmDamage,
    RenderMode::MultiphaseSeal,
    RenderMode::BatteryThermal,
    RenderMode::CompressibleMach,
    RenderMode::DurabilityRisk,
];

fn press(rt: &mut Runtime<AppState>, key: &str) {
    let at = center(rt, key);
    drag(rt, at, at);
    settle(rt);
}

fn ev() -> AppState {
    AppState::new_with_sample(EV, ThemePreset::Graphite)
}

#[test]
fn the_battery_module_is_picked_from_the_top_bar() {
    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    press(&mut rt, "model_switcher");
    assert!(says(&rt, "model_pick_9", "EV Battery Module v6"));
    assert!(says(&rt, "model_pick_9", "ev-battery-module.parts"));
    press(&mut rt, "model_pick_9");
    assert_eq!(rt.state.active_sample, EV);
    assert!(gone(&rt, "model_menu"));
}

#[test]
fn a_hundred_bodies_leave_the_checks_and_every_pin_in_view() {
    let mut state = ev();
    assert_eq!(state.mesh.parts.len(), 100);
    for theme in THEMES {
        state.apply_theme(theme);
        let rt = window(state, (1280.0, 800.0));
        let context = theme.label();
        for idx in 0..3 {
            let row = format!("pin_row_{idx}");
            assert!(inside(&rt, &row, "sidebar_scroll"), "{row}: {context}");
        }
        assert!(
            inside(&rt, "checks_passed", "sidebar_scroll"),
            "the checks end in view: {context}"
        );
        assert_no_overlap(&rt, "sidebar_scroll", context);
        state = rt.state;
    }
}

#[test]
fn identical_passes_share_a_row_and_none_goes_missing() {
    let state = ev();
    let checks = &state.proof.checks;
    let (rows, folded) = check_rows(checks, LONG_LIST);
    assert!(rows.len() <= 6, "{} rows", rows.len());
    assert!(rows.iter().any(|row| row.label == "M1–M8 fit"));
    // Eight screws in one row, one check in each of the others.
    assert_eq!(rows.len() - 1 + 8 + folded, checks.len());

    // One that fails is never folded, whatever the length of the list.
    let mut failing = checks.clone();
    let last = failing.len() - 1;
    failing[last].severity = Severity::Fail;
    assert_eq!(check_rows(&failing, LONG_LIST).0[0].first, last);

    // A short list stands open.
    let small = AppState::new_with_sample(0, ThemePreset::Graphite);
    let (rows, folded) = check_rows(&small.proof.checks, LONG_LIST);
    assert_eq!((rows.len(), folded), (small.proof.checks.len(), 0));
}

#[test]
fn each_model_is_offered_only_the_frontier_it_has() {
    let offered = |state: &AppState| -> Vec<RenderMode> {
        lenses(state)
            .iter()
            .map(|lens| lens.mode)
            .filter(|mode| V6Preview::supports(*mode))
            .collect()
    };
    use RenderMode::{
        BatteryThermal, CompressibleMach, DurabilityRisk, EmField, MpmDamage, MultiphaseSeal,
    };
    // A printed block: it can be dropped and it can age. Nothing else about it is a question.
    let block = AppState::new_with_sample(0, ThemePreset::Graphite);
    assert_eq!(offered(&block), [MpmDamage, DurabilityRisk]);

    let module = offered(&ev());
    for mode in [BatteryThermal, MultiphaseSeal, EmField, DurabilityRisk] {
        assert!(module.contains(&mode), "{mode:?}: {module:?}");
    }
    assert!(!module.contains(&CompressibleMach), "{module:?}");

    let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples");
    let nozzle = samples.join("frontiers/aerospike-thruster.parts");
    let nozzle = AppState::from_target(nozzle.to_str(), ThemePreset::Graphite).expect("opens");
    let found = offered(&nozzle);
    assert!(found.contains(&CompressibleMach), "{found:?}");
    assert!(!found.contains(&BatteryThermal), "{found:?}");
}

#[test]
fn the_longest_overlay_menu_stays_in_the_window() {
    let mut state = ev();
    state.lens_menu_open = true;
    assert!(relevance(&state).battery);
    every_desk(state, |rt, size, context| {
        let ([x, y, w, h], _) = rt.presented("lens_menu").expect("the menu");
        assert!(
            x >= 0.0 && x + w <= size.0 && y + h <= size.1 - 6.0,
            "the menu leaves the window: {context}"
        );
        assert_no_overlap(rt, "lens_menu", context);
        for lens in lenses(&rt.state) {
            assert!(inside(rt, lens.key, "lens_menu"), "{}", lens.key);
            assert!(says(rt, "lens_menu", lens.label), "{context}");
        }
        for title in [
            "Making it",
            "Strength",
            "Heat and flow",
            "Signals and fields",
        ] {
            let shown = ink(rt, "lens_menu");
            assert!(
                shown
                    .iter()
                    .any(|(t, _)| t.to_uppercase() == title.to_uppercase()),
                "{title}: {context}"
            );
        }
    });

    // A short list needs no headings.
    let rt = desk(1, (1280.0, 800.0), |st| st.lens_menu_open = true);
    assert!(lenses(&rt.state).len() <= 10);
    assert!(
        ink(&rt, "lens_menu")
            .iter()
            .all(|(t, _)| t.to_uppercase() != "STRENGTH")
    );
}

/// Every lens on the battery module, solved once and then drawn in each theme and window.
fn the_lens_stands_clear(mode: RenderMode) {
    let mut state = ev();
    state.run_v6_overlay(mode);
    assert_eq!(state.preview_error, None, "{mode:?}");
    let readout = lab_readout(&state).expect("a readout");
    let keys = legend_entries(&state).expect("a key");
    every_desk(state, |rt, _, context| {
        let context = format!("{mode:?}, {context}");
        assert_floats_apart(
            rt,
            &[
                "viewport_toolbar",
                "lab_readout",
                "mode_legend",
                "camera_dock",
            ],
            &context,
        );
        assert_legend_clears_gizmo(rt, &context);
        assert!(says(rt, "lab_readout", &readout.figures), "{context}");
        if let Some(note) = &readout.note {
            assert!(says(rt, "lab_readout", note), "{note}: {context}");
        }
        for (word, ..) in keys {
            assert!(says(rt, "mode_legend", word), "{word}: {context}");
        }
        let tall = |key: &str| rt.presented(key).expect("on screen").0[3];
        assert!(tall("lab_readout") <= 34.5, "one line: {context}");
        assert!(tall("mode_legend") <= 34.5, "one line: {context}");
    });
}

#[test]
fn the_em_lens_stands_clear() {
    the_lens_stands_clear(RenderMode::EmField);
}

#[test]
fn the_impact_lens_stands_clear() {
    the_lens_stands_clear(RenderMode::MpmDamage);
}

#[test]
fn the_seal_lens_stands_clear() {
    the_lens_stands_clear(RenderMode::MultiphaseSeal);
}

#[test]
fn the_battery_lens_stands_clear() {
    the_lens_stands_clear(RenderMode::BatteryThermal);
}

#[test]
fn the_mach_lens_stands_clear() {
    the_lens_stands_clear(RenderMode::CompressibleMach);
}

#[test]
fn the_life_lens_stands_clear() {
    the_lens_stands_clear(RenderMode::DurabilityRisk);
}

#[test]
fn an_assumed_scenario_is_named_and_never_passes() {
    // A bearing block declares none of this, so every figure stands on a default.
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    for mode in FRONTIER {
        state.run_v6_overlay(mode);
        let read = lab_readout(&state).expect("a readout or its reason");
        assert_ne!(read.severity, Some(Severity::Pass), "{mode:?}");
        if state.preview_error.is_none() {
            let note = read.note.expect("what was assumed");
            assert!(note.starts_with("Assumed"), "{mode:?}: {note}");
        } else {
            assert!(legend_entries(&state).is_none(), "{mode:?}");
        }
    }

    // The module declares its cells and its barrier, so that one is a result.
    let mut state = ev();
    state.run_v6_overlay(RenderMode::BatteryThermal);
    let read = lab_readout(&state).expect("a readout");
    assert_eq!(read.severity, Some(Severity::Pass));
    assert!(
        read.figures.starts_with("Contained 15 min"),
        "{}",
        read.figures
    );
    // Its antenna feed and its layup are the solver's own.
    for mode in [RenderMode::EmField, RenderMode::DurabilityRisk] {
        state.run_v6_overlay(mode);
        let read = lab_readout(&state).expect("a readout");
        assert_ne!(read.severity, Some(Severity::Pass), "{mode:?}");
        assert!(read.note.expect("a note").starts_with("Assumed"));
    }
}

#[test]
fn the_bench_adds_a_line_only_where_there_is_something_to_say() {
    let block = AppState::new_with_sample(0, ThemePreset::Graphite);
    assert!(battery_line(&block).is_none() && life_line(&block).is_none());

    let mut state = ev();
    state.set_tab(Tab::TryIt);
    let line = battery_line(&state).expect("the battery line");
    assert_eq!(line.severity, Some(Severity::Pass));
    every_desk(state, |rt, _, context| {
        assert_no_overlap(rt, "try_bench_pane", context);
        assert_no_overlap(rt, "proof_audit_table", context);
        assert!(
            inside(rt, "try_battery_line", "try_bench_pane"),
            "{context}"
        );
        let said = ink(rt, "try_battery_line");
        assert_eq!(said.len(), 2, "one line: {said:?}");
        assert!(said[1].0.starts_with("Contained 15 min"), "{said:?}");
        let ([x, _, w, _], _) = rt.presented("try_bench_pane").expect("the bench");
        for (word, [at, _, wide, _]) in said {
            assert!(
                at >= x + 9.5 && at + wide <= x + w - 9.5,
                "{word}: {context}"
            );
        }
    });
}

/// A small model of the bearing block, learned once and shared by the tests that need one.
fn trained() -> AppState {
    static MODEL: OnceLock<TrainedSurrogate> = OnceLock::new();
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    let model = MODEL.get_or_init(|| {
        let spec = SurrogateTrainSpec {
            train_samples: 12,
            inputs: state.sim_inputs,
            ..Default::default()
        };
        distill_surrogate_for_doc(&state.doc, &spec).expect("trains")
    });
    state.v6_surrogate = Some(model.clone());
    state.v6_surrogate_enabled = true;
    state.predict_v6_surrogate();
    state
}

/// Drags the first parameter to a value and marks the estimate as outside what was learned.
fn out_of_bounds() -> AppState {
    let mut state = trained();
    state.set_param("pitch", 72.0);
    let pred = state.v6_surrogate_pred.as_mut().expect("an estimate");
    pred.ood_triggered = true;
    pred.requires_exact_verify = true;
    pred.globals = None;
    pred.diagnostic = Some(SURROGATE_OOD);
    state
}

#[test]
fn the_preview_is_offered_trained_and_switched_on_the_bench() {
    // Untrained, it is an offer on the bench and absent from the view.
    let state = AppState::new_with_sample(0, ThemePreset::Graphite);
    let status = preview_status(&state).expect("a bounded parameter");
    assert!(
        status.words.starts_with("Train preview"),
        "{}",
        status.words
    );
    assert!(!status.on && !status.warns);
    let rt = window(state, (1280.0, 800.0));
    assert!(gone(&rt, "surrogate_pill"));

    let mut state = trained();
    state.set_tab(Tab::TryIt);
    let mut rt = window(state, (1280.0, 800.0));
    let words = preview_status(&rt.state).expect("a preview").words;
    assert!(words.starts_with("Fast preview · "), "{words}");
    assert!(says(&rt, "surrogate_pill", &words));
    press(&mut rt, "btn_surrogate");
    assert!(!rt.state.v6_surrogate_enabled && rt.state.v6_surrogate_pred.is_none());
    assert!(says(&rt, "surrogate_pill", "Fast preview · off"));
    press(&mut rt, "btn_surrogate");
    assert!(rt.state.v6_surrogate_enabled && rt.state.v6_surrogate.is_some());

    // Nothing to learn from without a parameter.
    let mut fixed = AppState::new_with_sample(0, ThemePreset::Graphite);
    fixed.doc.params.clear();
    assert!(preview_status(&fixed).is_none());
}

#[test]
fn a_drag_is_a_preview_and_not_a_verdict() {
    let mut state = trained();
    state.set_param("pitch", 55.0);
    assert!(state.v6_drag_pending());
    let status = preview_status(&state).expect("a preview");
    assert!(status.words.starts_with("Previewing…"), "{}", status.words);
    // The checks belong to the solid before the drag, so none of them speaks for this one.
    assert_ne!(bench_verdict(&state, 2.0).1, Severity::Pass);
    let rt = window(state, (1280.0, 800.0));
    assert!(says(&rt, "proof_status_pill", "Previewing…"));
    assert!(says(&rt, "sidebar_scroll", "before this drag"));
}

#[test]
fn a_drag_out_of_bounds_warns_and_never_passes() {
    let state = out_of_bounds();
    let status = preview_status(&state).expect("a preview");
    assert!(status.warns);
    assert_eq!(status.words, "#SURROGATE_OOD! · Verifying exact…");
    assert_ne!(bench_verdict(&state, 2.0).1, Severity::Pass);
    every_desk(state, |rt, _, context| {
        assert!(rt.state.v6_drag_pending(), "{context}");
        assert_floats_apart(
            rt,
            &["viewport_toolbar", "surrogate_pill", "camera_dock"],
            context,
        );
        let said = ink(rt, "surrogate_pill");
        assert_eq!(said.len(), 1, "no estimate beside it: {said:?}");
        assert!(says(rt, "proof_status_pill", "Previewing…"), "{context}");
        for (word, _) in ink(rt, "top_bar") {
            assert!(!word.contains("checks"), "{word}: {context}");
        }
    });

    // On the bench the exact result is in, and the pill says which one that is.
    let mut state = out_of_bounds();
    let pred = state.v6_surrogate_pred.clone();
    state.set_tab(Tab::TryIt);
    assert!(!state.v6_drag_pending());
    state.v6_surrogate_pred = pred;
    let status = preview_status(&state).expect("a preview");
    assert!(status.warns);
    assert_eq!(status.words, "#SURROGATE_OOD! · Exact result shown");
    every_desk(state, |rt, _, context| {
        let ([x, y, w, h], _) = rt.presented("surrogate_pill").expect("the pill");
        let ([vx, vy, vw, vh], _) = rt.presented("cad_viewport").expect("the viewport");
        assert!(
            x >= vx && y >= vy && x + w <= vx + vw && y + h <= vy + vh,
            "{context}"
        );
        assert_no_overlap(rt, "surrogate_pill", context);
    });
}

#[test]
fn the_pill_clears_an_overlay_readout() {
    let mut state = trained();
    state.run_v6_overlay(RenderMode::DurabilityRisk);
    every_desk(state, |rt, _, context| {
        assert_floats_apart(
            rt,
            &[
                "viewport_toolbar",
                "lab_readout",
                "surrogate_pill",
                "mode_legend",
                "camera_dock",
            ],
            context,
        );
    });
}

#[test]
fn the_frontier_reads_in_every_theme() {
    for theme in THEMES {
        let p = theme.resolve();
        for (what, ink, ground) in [
            ("a readout", p.text, p.panel),
            ("its assumption", p.text_muted, p.panel),
            ("a legend word", p.text, p.panel),
            ("a menu heading", p.text_muted, p.panel),
            ("the preview, off", p.text_muted, p.panel),
            ("a check row", p.text_muted, p.sidebar),
            ("a bench line's name", p.text_dim, p.panel),
        ] {
            let ratio = contrast_ratio(ink, ground);
            assert!(ratio >= 4.5, "{}: {what} is {ratio:.2}:1", theme.label());
        }
    }
}
