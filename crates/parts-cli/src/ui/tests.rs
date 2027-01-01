//! The review desk, checked as it is laid out: nothing cut, nothing touching, every control wired.
//! This file holds the shared harness and what every tab has in common.

mod build_it;
mod chrome;
mod code;
mod hand;
mod try_it;
mod v4;
mod v6;
mod v7;
mod v8;
mod view;

use super::build_it::{bom_spec, chatter_words, export_formats, orientation_advice};
use super::code::{
    edited_range, must_result, parse_safety_factor, reveal_code_line, reveal_face_row,
    tokenize_parts_line,
};
use super::controls::{SOLID_ALPHA, step_decimals};
use super::factory::{batch_points, batch_size, turning_point};
use super::overlays::{caliper_figures, change_figures, lab_readout};
use super::plate::{Detail, chain_loops, plate_shape};
use super::sidebar::{Process, check_order, part_row_name, part_rows, pattern_stem};
use super::try_it::{bench_verdict, power_reading, sim_target};
use super::viewport::fit_label;
use super::words::{
    Reading, check_label, face_title, failing_measure, fit_measure, leading_quantity,
    physics_check, typographic,
};
use super::{META, MONO_SMALL, SourceError, view};
use crate::multiphysics;
use crate::state::{AppState, Tab};
use crate::theme::{ThemePreset, blend};
use parts_fab::{InfillPattern, SeamStyle, SliceSegment, SupportStyle, ToolpathKind};
use parts_proof::{CheckItem, DiagnosticCode, Severity};
use parts_sim::PrintOrientation;
use parts_view::{RenderMode, SectionAxis};
use rune::{Color, Env, Runtime};

fn desk(sample: usize, size: (f32, f32), setup: impl Fn(&mut AppState)) -> Runtime<AppState> {
    let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
    setup(&mut state);
    window(state, size)
}

/// Opens a window on `state`. Handing one state from window to window checks many sizes and
/// themes against a single solved stress field.
fn window(state: AppState, size: (f32, f32)) -> Runtime<AppState> {
    let mut rt = Runtime::new(state, view, size, Env::new(true, 1.0));
    rt.frame(0.0);
    if let Some((rect, _)) = rt.presented("cad_viewport") {
        rt.update(|st, tx| {
            st.set_viewport_rect(rect);
            tx.settle();
        });
    }
    rt.frame(0.016);
    rt
}

fn center(rt: &Runtime<AppState>, key: &str) -> [f32; 2] {
    let ([x, y, w, h], _) = rt
        .presented(key)
        .unwrap_or_else(|| panic!("'{key}' is on screen"));
    [x + w * 0.5, y + h * 0.5]
}

fn drag(rt: &mut Runtime<AppState>, from: [f32; 2], to: [f32; 2]) {
    rt.pointer_move(from[0], from[1]);
    rt.pointer_down(from[0], from[1]);
    rt.pointer_move((from[0] + to[0]) * 0.5, (from[1] + to[1]) * 0.5);
    rt.pointer_move(to[0], to[1]);
    rt.pointer_up(to[0], to[1]);
    rt.frame(0.016);
}

/// Ends every running transition, so what is measured is where things come to rest.
fn settle(rt: &mut Runtime<AppState>) {
    rt.update(|_, tx| tx.settle());
    rt.frame(0.016);
}

fn camera(rt: &Runtime<AppState>) -> String {
    format!("{:?}", rt.state.viewport.lock().expect("viewport").camera)
}

/// Every text on screen in `pane` with its box, once its ink is known to fit in there: text
/// that does not wrap runs straight out of a box that is too narrow for it.
fn ink(rt: &Runtime<AppState>, pane: &str) -> Vec<(String, [f32; 4])> {
    let mut out = Vec::new();
    for item in rt.elements() {
        let (Some(shown), Some([w, h])) = (&item.text, item.text_size) else {
            continue;
        };
        if item.exiting || shown.trim().is_empty() || !item.path.contains(pane) {
            continue;
        }
        assert!(!item.text_cut, "{shown:?} is cut off in {pane}");
        let [x, y, box_w, box_h] = item.rect;
        assert!(
            w <= box_w + 0.75,
            "{shown:?} needs {w:.1} points and has {box_w:.1} in {pane}"
        );
        out.push((shown.clone(), [x, y, box_w, box_h.max(h)]));
    }
    assert!(!out.is_empty(), "{pane} has text");
    out
}

fn assert_no_overlap(rt: &Runtime<AppState>, pane: &str, context: &str) {
    let items = ink(rt, pane);
    for (i, (a, [ax, ay, aw, ah])) in items.iter().enumerate() {
        for (b, [bx, by, bw, bh]) in &items[i + 1..] {
            let across = (ax + aw).min(bx + bw) - ax.max(*bx);
            let down = (ay + ah).min(by + bh) - ay.max(*by);
            assert!(
                across <= 0.5 || down <= 0.5,
                "{a:?} runs into {b:?} in {pane}, {context}"
            );
        }
    }
}

const DESKS: [(f32, f32); 4] = [
    (960.0, 640.0),
    (1160.0, 720.0),
    (1280.0, 800.0),
    (1720.0, 1040.0),
];

fn inside(rt: &Runtime<AppState>, key: &str, pane: &str) -> bool {
    let rect = |key: &str| rt.presented(key).map(|(rect, _)| rect);
    let (Some([_, y, _, h]), Some([_, top, _, height])) = (rect(key), rect(pane)) else {
        return false;
    };
    y >= top - 0.5 && y + h <= top + height + 0.5
}

const THEMES: [ThemePreset; 4] = [
    ThemePreset::Graphite,
    ThemePreset::Gruvbox,
    ThemePreset::Latte,
    ThemePreset::RosePine,
];

fn says(rt: &Runtime<AppState>, pane: &str, words: &str) -> bool {
    ink(rt, pane).iter().any(|(shown, _)| shown == words)
}

/// Windows the servo bracket is checked at: the default, a small desktop, the smallest.
const BRACKET_DESKS: [(f32, f32); 3] = [(1280.0, 800.0), (1100.0, 720.0), (960.0, 640.0)];

const POD: usize = 5;
const ROVER: usize = 6;
const QUAD: usize = 8;
const EV: usize = 9;
const SYNTH: usize = 10;

/// Every sample in every theme at the three window sizes, one sample to a test so they run
/// side by side.
fn sidebar_stays_readable(sample: usize) {
    let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("sample {sample}, {}, {size:?}", theme.label());
            assert_no_overlap(&rt, "sidebar_scroll", &context);
            let ([x, _, w, _], _) = rt.presented("sidebar_scroll").expect("the sidebar");
            for (word, [at, _, wide, _]) in ink(&rt, "sidebar_scroll") {
                assert!(
                    at >= x + 7.5 && at + wide <= x + w - 7.5,
                    "{word:?} leaves the sidebar: {context}"
                );
            }
            let shown = ink(&rt, "sidebar_scroll");
            assert!(
                shown.iter().all(|(t, _)| t.to_uppercase() != "MODELS"),
                "the models live in the top bar: {context}"
            );
            for title in ["PARTS", "CHECKS", "PINS"] {
                assert!(
                    shown.iter().any(|(t, _)| t.to_uppercase() == title),
                    "{title} is listed: {context}"
                );
            }
            assert!(rt.presented("model_pick_5").is_none(), "{context}");
            assert!(
                says(&rt, "model_switcher", &rt.state.doc.title),
                "{context}"
            );
            if size.1 >= 800.0 {
                let rect = |key: &str| rt.presented(key).expect("on screen").0;
                let ([_, top, _, h], [_, y, _, _]) = (rect("sidebar_scroll"), rect("pin_row_0"));
                assert!(
                    y + 20.0 <= top + h,
                    "the first pin starts in view: {context}"
                );
            }
            state = rt.state;
        }
    }
}

/// Whether `key` has left the tree. `presented` still answers for what a frame just removed.
fn gone(rt: &Runtime<AppState>, key: &str) -> bool {
    rt.elements()
        .iter()
        .all(|item| item.exiting || !item.path.contains(key))
}

/// Floating controls keep inside the viewport and off each other.
fn assert_floats_apart(rt: &Runtime<AppState>, keys: &[&str], context: &str) {
    let rect = |key: &str| rt.presented(key).map(|(rect, _)| rect);
    let [vx, vy, vw, vh] = rect("cad_viewport").expect("a viewport");
    for (i, a) in keys.iter().enumerate() {
        let [ax, ay, aw, ah] = rect(a).unwrap_or_else(|| panic!("{a} is up: {context}"));
        assert!(
            ax >= vx + 13.5
                && ay >= vy + 13.5
                && ax + aw <= vx + vw - 13.5
                && ay + ah <= vy + vh - 13.5,
            "{a} leaves the viewport: {context}"
        );
        assert_no_overlap(rt, a, context);
        for b in &keys[i + 1..] {
            let [bx, by, bw, bh] = rect(b).unwrap_or_else(|| panic!("{b} is up: {context}"));
            let across = (ax + aw).min(bx + bw) - ax.max(bx);
            let down = (ay + ah).min(by + bh) - ay.max(by);
            assert!(across <= -5.5 || down <= -5.5, "{a} touches {b}: {context}");
        }
    }
}

/// The legend never reaches the axis gizmo the viewport draws in its lower left corner.
fn assert_legend_clears_gizmo(rt: &Runtime<AppState>, context: &str) {
    let left = |key: &str| rt.presented(key).expect("on screen").0[0];
    let inset = left("mode_legend") - left("cad_viewport");
    assert!(inset >= 80.0, "the legend starts at {inset}: {context}");
}

/// The rover, once for every theme and window size, on the tab under test.
fn every_desk(mut state: AppState, look: impl Fn(&Runtime<AppState>, (f32, f32), &str)) {
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            look(&rt, size, &format!("{}, {size:?}", theme.label()));
            state = rt.state;
        }
    }
}

fn labels_stay_inside_the_window(sample: usize) {
    for tab in Tab::ALL {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.set_tab(tab);
        let spec = state.doc.params[0].clone();
        state.set_param(&spec.name, spec.max);
        for size in [(960.0, 640.0), (1160.0, 720.0), (1280.0, 800.0)] {
            let rt = window(state, size);
            for item in rt.elements() {
                let Some(shown) = item.text else { continue };
                let [x, _, w, _] = item.rect;
                assert!(
                    !item.text_cut,
                    "{shown:?} is cut off at {size:?} in {}",
                    tab.label()
                );
                assert!(
                    x >= -0.5 && x + w <= size.0 + 0.5,
                    "{shown:?} leaves the window at {size:?} in {}",
                    tab.label()
                );
            }
            if tab == Tab::View {
                for idx in 0..rt.state.doc.params.len() {
                    let key = format!("param_inc_{idx}");
                    let ([x, y, w, h], _) = rt.presented(&key).expect("stepper");
                    assert!(x + w <= size.0 && y + h <= size.1, "{key} at {size:?}");
                }
            }
            state = rt.state;
        }
    }
}

#[test]
fn bearing_block_labels_stay_inside_the_window() {
    labels_stay_inside_the_window(0);
}

#[test]
fn cable_clip_labels_stay_inside_the_window() {
    labels_stay_inside_the_window(1);
}

#[test]
fn enclosure_labels_stay_inside_the_window() {
    labels_stay_inside_the_window(2);
}

#[test]
fn engine_strings_are_set_properly() {
    assert_eq!(typographic("+0.04..+0.24 mm"), "+0.04 to +0.24 mm");
    assert_eq!(
        typographic("shrink -0.14 mm · 2026-12-20"),
        "shrink −0.14 mm · 20 Dec 2026"
    );
    assert_eq!(typographic("Ø3.85..4.15 mm"), "Ø3.85–4.15 mm");
    assert_eq!(typographic("+7.12 mm · 1 clash(es)"), "+7.12 mm · 1 clash");
    assert_eq!(typographic("12 clash(es)"), "12 clashes");
    assert_eq!(typographic("0 unit error(s)"), "0 unit errors");
    assert_eq!(typographic("608-2RS seat"), "608-2RS seat");
    assert_eq!(typographic("Ø22.06 mm (-0.19 mm)"), "Ø22.06 mm (−0.19 mm)");
}

#[test]
fn measurements_shorten_to_whole_facts() {
    let raw = "Ø22.06 mm (+0.06 mm)";
    assert_eq!(fit_measure(raw, 10.0, 400.0), raw);
    assert_eq!(fit_measure(raw, 10.0, 80.0), "Ø22.06 mm");
    assert_eq!(fit_measure("Ø4.00 mm printed", 10.0, 60.0), "Ø4.00 mm");
    assert_eq!(fit_measure("4 parts · 27.9 cm³", 10.0, 60.0), "4 parts");
    assert_eq!(fit_measure("87° max", 10.0, 20.0), "87°");
    // A range is one quantity: it never stops at "Ø4.00 to".
    let raw = "Ø4.00..4.04 mm printed";
    assert_eq!(fit_measure(raw, 10.0, 100.0), "Ø4.00–4.04 mm");
    assert_eq!(
        leading_quantity("+0.04 to +0.24 mm wide"),
        "+0.04 to +0.24 mm"
    );
}

#[test]
fn a_fit_is_read_as_a_bore_and_its_gap() {
    let read = |raw: &str| {
        let Reading { figure, gap } = Reading::of(raw);
        (figure, gap.unwrap_or_default())
    };
    let pair = |figure: &str, gap: &str| (figure.to_string(), gap.to_string());
    assert_eq!(
        read("Ø21.80..21.83 mm ([-0.205, -0.166] mm)"),
        pair("Ø21.80–21.83 mm", "−0.21 to −0.16 mm"),
    );
    // 0.039 misses a +0.04 limit, so it must not be rounded into meeting it.
    assert_eq!(
        read("Ø22.04..22.08 mm ([+0.039, +0.241] mm)").1,
        "+0.03 to +0.25 mm"
    );
    assert_eq!(
        read("Ø3.29..3.40 mm ([+0.290, +0.400] mm)").1,
        "+0.29 to +0.40 mm"
    );
    assert_eq!(read("Ø6.5 mm (+0.66 mm gap)"), pair("Ø6.5 mm", "+0.66 mm"));
    assert_eq!(
        read("Ø4.00..4.04 mm printed"),
        pair("Ø4.00–4.04 mm printed", "")
    );
    assert_eq!(read("4 parts · 27.9 cm³"), pair("4 parts · 27.9 cm³", ""));
}

/// The longest things the proof engine says, in the states a sample rarely reaches.
#[test]
fn every_failing_check_stays_readable() {
    use DiagnosticCode::{Approx, Cal, Clash, Fit, Overhang, Ref, Retain, Solid, Stale, Unit};
    let said = [
        (Cal, "uncalibrated / stale", "Fresh dated coupon required"),
        (
            Cal,
            "no horizontal coupon data",
            "Calibrated horizontal bore required",
        ),
        (Retain, "blocked at +12.4 mm", "≥ 30 mm clear tool access"),
        (Retain, "blocked at +112.4 mm", "≥ 40 mm clear insertion"),
        (Retain, "12.4 mm gap", "≤ 5.0 mm retention contact"),
        (Clash, "+7.12 mm · 14 clash(es)", "≥ +0.50 mm · 0 clashes"),
        (Clash, "12 pair(s) · 10482 tris", "0 clashes"),
        (
            Solid,
            "128 open / 64 non-manifold",
            "0 open/non-manifold edges",
        ),
        (
            Fit,
            "Ø122.05..122.18 mm ([-1.045, -0.984] mm)",
            "+0.04..+0.24 mm",
        ),
        (Ref, "unresolved / ambiguous", "Unique exact face path"),
        (Unit, "3 unit error(s)", "0 unit mismatches"),
        (Stale, "0x00f3a9c1d2e4b586", "0x10f3a9c1d2e4b586"),
        (
            Approx,
            "12 analytic cyl · 148 freeform",
            "Exact analytic B-rep required",
        ),
        (Overhang, "z = 135.85 mm · 1237.3 mm²", "0 floating islands"),
    ];
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    let proven = state.proof.clone();
    for size in DESKS {
        for (code, measured, limit) in said {
            state.proof = proven.clone();
            let mut chk = proven.checks[0].clone();
            chk.code = code;
            chk.severity = Severity::Fail;
            chk.title = "Missing horizontal bore calibration".into();
            chk.face = Some("housing.mounts[left]".into());
            chk.measured = measured.into();
            chk.limit = limit.into();
            // First in the list, so no window scrolls it away.
            state.proof.checks.insert(0, chk);
            state.proof.fail_count += 1;
            let rt = window(state, size);
            for pane in ["proof_audit_table", "sidebar_scroll"] {
                assert_no_overlap(&rt, pane, &format!("{measured:?} at {size:?}"));
            }
            state = rt.state;
        }
    }
}

#[test]
fn sidebar_values_never_stop_mid_phrase() {
    for sample in 0..3 {
        for size in DESKS {
            let rt = desk(sample, size, |_| {});
            assert_no_overlap(&rt, "sidebar_scroll", &format!("sample {sample}"));
            let shown = ink(&rt, "check_row_");
            for (value, _) in &shown {
                let last = value.split_whitespace().last().unwrap_or_default();
                assert!(
                    !matches!(last, "to" | "·" | "–" | "=" | "≤" | "≥" | "at"),
                    "{value:?} stops mid-phrase in sample {sample} at {size:?}"
                );
            }
            for chk in rt
                .state
                .proof
                .checks
                .iter()
                .filter(|c| c.measured.contains(".."))
            {
                let range = Reading::of(&chk.measured).figure.replace(" printed", "");
                assert!(
                    shown.iter().any(|(value, _)| value.starts_with(&range)),
                    "{range:?} is whole in sample {sample} at {size:?}"
                );
            }
        }
    }
}

#[test]
fn the_whole_sidebar_fits_a_default_window() {
    for sample in 0..3 {
        let rt = desk(sample, (1280.0, 800.0), |_| {});
        let pins = rt.state.sidecar.pins.len();
        assert!(pins > 0);
        for idx in 0..pins {
            assert!(
                inside(&rt, &format!("pin_row_{idx}"), "sidebar_scroll"),
                "pin {idx} of sample {sample} is cut off"
            );
        }
    }
}

#[test]
fn pins_start_above_the_fold_on_every_tab() {
    let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples");
    for name in [
        "cable-clip",
        "geared-latch",
        "rover-actuator/rover-actuator",
    ] {
        let path = samples.join(format!("{name}.parts"));
        let mut state =
            AppState::from_target(path.to_str(), ThemePreset::Graphite).expect("the sample opens");
        for tab in Tab::ALL {
            // Only what is drawn matters here, so nothing is solved for the tab.
            state.tab = tab;
            let rt = window(state, (1280.0, 800.0));
            assert_no_overlap(&rt, "sidebar_scroll", &format!("{name}, {}", tab.label()));
            let rect = |key: &str| rt.presented(key).expect("on screen").0;
            let ([_, top, _, h], [_, y, _, _]) = (rect("sidebar_scroll"), rect("pin_row_0"));
            // The heading, and the face the first pin is on.
            assert!(
                y + 20.0 <= top + h,
                "the first pin of {name} is below the fold in {}",
                tab.label()
            );
            state = rt.state;
        }
    }
}

#[test]
fn identical_hardware_shares_a_row_and_one_switch() {
    let mut rt = desk(2, (1280.0, 800.0), |_| {});
    let rows = part_rows(&rt.state);
    assert_eq!(rows.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1, 4, 4]);
    assert_eq!(part_row_name(&rt.state, &rows[2]), "screws");
    assert_eq!(part_row_name(&rt.state, &rows[0]), "enclosure_body");

    let at = center(&rt, "part_row_2");
    drag(&mut rt, at, at);
    assert!(rows[2].iter().all(|&i| rt.state.is_part_hidden(i)));
    assert!(!rt.state.is_part_hidden(rows[3][0]));
}

#[test]
fn source_errors_are_taken_apart() {
    assert_eq!(
        SourceError::read("#UNIT! line 2: missing unit on `param bore_d`"),
        SourceError {
            code: Some("#UNIT!"),
            line: Some(2),
            message: "missing unit on `param bore_d`",
        }
    );
    assert_eq!(
        SourceError::read("failed to read a.parts: gone"),
        SourceError {
            code: None,
            line: None,
            message: "failed to read a.parts: gone",
        }
    );
}

#[test]
fn hybrid_parts_say_how_they_are_made() {
    let process = |material, name| Process::of_made(material, &[name]);
    assert_eq!(process("6061-T6 Aluminum", "cnc_base"), Process::Cnc);
    assert_eq!(process("5052-H32 Aluminum Sheet", "gusset"), Process::Sheet);
    assert_eq!(process("304 Stainless Steel", "plate"), Process::Cnc);
    assert_eq!(process("PETG", "sheet_holder"), Process::Print);
    assert_eq!(process("Steel-filled PLA", "knob"), Process::Print);
    assert_eq!(process("FR4 PCB / Silicon", "pcb_soc"), Process::Pcb);
    assert_eq!(process("FR-4 laminate", "driver"), Process::Pcb);
    // A printed holder for a board is still printed.
    assert_eq!(process("PETG", "pcb_tray"), Process::Print);

    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    for size in BRACKET_DESKS {
        let rt = window(state, size);
        let made: Vec<String> = part_rows(&rt.state)
            .iter()
            .map(|members| ink(&rt, &format!("part_row_{}", members[0])))
            .map(|words| words[words.len() - 2].0.clone())
            .collect();
        assert_eq!(made, ["CNC", "Sheet", "Buy", "Buy", "Print"], "{size:?}");
        for label in ["CNC 3+2 access", "CNC pocket L/D", "Retention"] {
            assert!(says(&rt, "sidebar_scroll", label), "{label}, {size:?}");
        }
        assert_no_overlap(&rt, "sidebar_scroll", &format!("{size:?}"));
        state = rt.state;
    }
}

#[test]
fn bearing_block_sidebar_stays_readable() {
    sidebar_stays_readable(0);
}

#[test]
fn cable_clip_sidebar_stays_readable() {
    sidebar_stays_readable(1);
}

#[test]
fn enclosure_sidebar_stays_readable() {
    sidebar_stays_readable(2);
}

#[test]
fn geared_latch_sidebar_stays_readable() {
    sidebar_stays_readable(3);
}

#[test]
fn servo_bracket_sidebar_stays_readable() {
    sidebar_stays_readable(4);
}

#[test]
fn actuator_pod_sidebar_stays_readable() {
    sidebar_stays_readable(POD);
}

#[test]
fn quad_drone_sidebar_stays_readable() {
    sidebar_stays_readable(QUAD);
}

#[test]
fn the_pod_names_its_processes_and_its_physics() {
    let mut state = AppState::new_with_sample(POD, ThemePreset::Graphite);
    for size in BRACKET_DESKS {
        let rt = window(state, size);
        let made: Vec<String> = part_rows(&rt.state)
            .iter()
            .map(|members| ink(&rt, &format!("part_row_{}", members[0])))
            .map(|words| words[words.len() - 2].0.clone())
            .collect();
        assert_eq!(
            made,
            ["Print", "CNC", "PCB", "Buy", "Print", "Buy", "Buy"],
            "{size:?}"
        );
        state = rt.state;
    }
    let checks = &state.proof.checks;
    let labels: Vec<String> = checks.iter().map(|c| check_label(c, checks)).collect();
    for label in [
        "Mount fit",
        "Magnet fit",
        "Monte Carlo",
        "SoC thermal",
        "Magnet pull",
    ] {
        let named = labels.iter().filter(|l| *l == label).count();
        assert_eq!(named, 1, "{label} in {labels:?}");
    }

    let board = state.fab.bom.iter().find(|row| row.spec.contains("FR4"));
    assert_eq!(
        bom_spec(board.expect("a board on the bill")),
        "PCB · FR4 / Silicon"
    );
}

#[test]
fn mounts_with_their_own_rows_keep_their_index() {
    let state = AppState::new_with_sample(POD, ThemePreset::Graphite);
    let mut checks = state.proof.checks.clone();
    let at = |face: &str| {
        let is = |c: &CheckItem| c.face.as_deref() == Some(face);
        state.proof.checks.iter().position(is).expect("a check")
    };
    let mut other = checks[at("pod_housing.mount[fl]")].clone();
    other.face = Some("pod_housing.mount[fr]".into());
    checks.push(other);
    let first = &checks[at("pod_housing.mount[fl]")];
    assert_eq!(check_label(first, &checks), "Mount[fl] fit");
}

#[test]
fn a_stackup_reads_as_its_yield_and_its_gap() {
    let raw = "99.98% yield · Cpk 1.21 · [-0.041, +0.340] mm";
    let reading = Reading::of(raw);
    assert_eq!(reading.figure, "99.98% yield · Cpk 1.21");
    assert_eq!(reading.gap.as_deref(), Some("−0.05 to +0.34 mm"));

    // One that fails is shown by the yield its limit is about.
    let state = AppState::new_with_sample(POD, ThemePreset::Graphite);
    let is_stackup = |c: &&CheckItem| physics_check(c) == Some("Monte Carlo");
    let mut chk = state.proof.checks.iter().find(is_stackup).unwrap().clone();
    chk.severity = Severity::Fail;
    chk.measured = raw.into();
    let shown = failing_measure(&chk, MONO_SMALL.size, 100.0);
    assert!(shown.starts_with("99.98%"), "{shown}");
}

#[test]
fn a_pattern_is_named_by_its_stem() {
    for (name, stem) in [
        ("fin_0", Some("fin")),
        ("fin_11", Some("fin")),
        ("spacer_0_1", Some("spacer")),
        ("stage.planet_2", Some("stage.planet")),
        ("cover_rim", None),
        ("pcb_u1", None),
        ("_3", None),
        ("fin_", None),
    ] {
        assert_eq!(pattern_stem(name), stem, "{name}");
    }
}

#[test]
fn the_rover_lists_patterns_and_boards_as_one_row() {
    let mut state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
    let rows = part_rows(&state);
    let mut listed: Vec<usize> = rows.iter().flatten().copied().collect();
    listed.sort_unstable();
    let all: Vec<usize> = (0..state.mesh.parts.len()).collect();
    assert_eq!(listed, all, "every part is in exactly one row");

    let names: Vec<String> = rows.iter().map(|row| part_row_name(&state, row)).collect();
    let named = |name: &str| {
        let at = names.iter().position(|n| n == name);
        rows[at.unwrap_or_else(|| panic!("{name} has a row"))].clone()
    };
    for (name, count) in [
        ("fin", 12),
        ("spacer", 4),
        ("pillar", 4),
        ("stage.planet", 3),
        ("cnc_housing", 1),
    ] {
        assert_eq!(named(name).len(), count, "{name}");
    }
    let (fins, board) = (named("fin"), named("pcb"));
    let on_board = state
        .mesh
        .parts
        .iter()
        .filter(|p| p.name.starts_with("pcb"));
    assert_eq!(board.len(), on_board.count());

    // The list is long, so it starts folded and its last row opens it.
    let shown = |rt: &Runtime<AppState>| {
        let on = |row: &&Vec<usize>| !gone(rt, &format!("part_row_{}", row[0]));
        rows.iter().filter(on).count()
    };
    let mut rt = window(state, (1280.0, 800.0));
    assert_eq!(shown(&rt), 5);
    assert!(says(&rt, "parts_fold", &format!("{} more", rows.len() - 5)));
    for count in [rows.len(), 5] {
        rt.update(|st, _| st.parts_expanded = count > 5);
        rt.frame(0.016);
        assert_eq!(shown(&rt), count);
    }
    let at = center(&rt, "parts_fold");
    drag(&mut rt, at, at);
    settle(&mut rt);
    assert!(rt.state.parts_expanded && says(&rt, "parts_fold", "Show fewer"));
    state = rt.state;
    state.parts_expanded = true;
    every_desk(state, |rt, _, context| {
        assert_no_overlap(rt, "sidebar_scroll", context);
        let words = |row: &[usize]| -> Vec<String> {
            let shown = ink(rt, &format!("part_row_{}", row[0]));
            shown.into_iter().map(|(word, _)| word).collect()
        };
        assert_eq!(words(&fins)[..3], ["fin", "×12", "CNC"], "{context}");
        let mass: f32 = fins.iter().map(|&i| rt.state.mesh.parts[i].mass_g).sum();
        assert_eq!(words(&fins)[3], format!("{mass:.1} g"), "{context}");
        for (name, kind) in [
            ("cnc_housing", "CNC"),
            ("tpms_cover", "TPMS"),
            ("pcb", "PCB"),
            ("power_bus", "Wire"),
            ("can_bus", "Wire"),
            ("stepper", "Std"),
            ("rail", "Std"),
        ] {
            let row = named(name);
            let said = words(&row);
            assert!(
                said[0] == name && said.iter().any(|w| w == kind),
                "{said:?}"
            );
        }
    });
}

#[test]
fn one_press_hides_a_whole_pattern() {
    let state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
    let mut rt = window(state, (1280.0, 800.0));
    let rows = part_rows(&rt.state);
    let fins = rows
        .iter()
        .find(|r| r.len() == 12 && rt.state.mesh.parts[r[0]].name == "fin_0");
    let fins = fins.expect("the fins share a row");
    for hidden in [true, false] {
        let at = center(&rt, &format!("part_row_{}", fins[0]));
        drag(&mut rt, at, at);
        for idx in 0..rt.state.mesh.parts.len() {
            assert_eq!(rt.state.is_part_hidden(idx), hidden && fins.contains(&idx));
        }
    }
}
