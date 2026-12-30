//! The field synth and the lifecycle screens: a hundred bodies in a calm sidebar, three more
//! lenses, the compliance and feel row, the lifecycle card, and that an assumed or half-known
//! screen never passes for a result.

use super::super::lifecycle::{
    Open, card_leads, feel_status, has_controls, lifecycle_keys, lifecycle_tiles, makes_metal,
    plain_summary,
};
use super::super::overlays::looks_away;
use super::super::sidebar::{LONG_LIST, check_rows};
use super::super::viewport::lenses;
use super::*;
use crate::theme::contrast_ratio;
use std::path::Path;

/// The smallest window, the default, and a common laptop.
const SIZES: [(f32, f32); 3] = [(960.0, 640.0), (1280.0, 800.0), (1440.0, 900.0)];

const LIFECYCLE: [RenderMode; 3] = [
    RenderMode::SafetyCompliance,
    RenderMode::EnvCorrosion,
    RenderMode::MetalFabRisk,
];

/// Puts the synth on record as used at sea, appended to its own source.
const DECLARED: &str = "\nenv { environment: \"marine\" }\n";

fn synth() -> AppState {
    AppState::new_with_sample(SYNTH, ThemePreset::Graphite)
}

fn press(rt: &mut Runtime<AppState>, key: &str) {
    let at = center(rt, key);
    drag(rt, at, at);
    settle(rt);
}

/// One state through every theme and size, so its screens are solved once.
fn every_size(mut state: AppState, look: impl Fn(&Runtime<AppState>, (f32, f32), &str)) {
    for theme in THEMES {
        state.apply_theme(theme);
        for size in SIZES {
            let rt = window(state, size);
            look(&rt, size, &format!("{}, {size:?}", theme.label()));
            state = rt.state;
        }
    }
}

/// Every word in `pane` keeps to its margins.
fn assert_within(rt: &Runtime<AppState>, words: &str, pane: &str, margin: f32, context: &str) {
    let ([x, _, w, _], _) = rt.presented(pane).expect("the pane");
    for (word, [at, _, wide, _]) in ink(rt, words) {
        assert!(
            at >= x + margin && at + wide <= x + w - margin,
            "{word:?} leaves {pane}: {context}"
        );
    }
}

#[test]
fn field_synth_sidebar_stays_readable() {
    sidebar_stays_readable(SYNTH);
}

#[test]
fn field_synth_labels_stay_inside_the_window() {
    for tab in Tab::ALL {
        let mut state = synth();
        state.set_tab(tab);
        for size in SIZES {
            let rt = window(state, size);
            for item in rt.elements() {
                let Some(shown) = item.text else { continue };
                let [x, _, w, _] = item.rect;
                let context = format!("{shown:?} at {size:?} in {}", tab.label());
                // A long face path in the narrow directory gives up its middle, as on any model.
                let path = item.path.contains("face_dir_");
                assert!(!item.text_cut || path, "{context} is cut off");
                assert!(x >= -0.5 && x + w <= size.0 + 0.5, "{context} leaves");
            }
            state = rt.state;
        }
    }
}

#[test]
fn the_field_synth_is_picked_from_the_top_bar() {
    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    press(&mut rt, "model_switcher");
    assert!(says(&rt, "model_pick_10", "Field Synth v7"));
    assert!(says(&rt, "model_pick_10", "field-synth.parts"));
    press(&mut rt, "model_pick_10");
    assert_eq!(rt.state.active_sample, SYNTH);
    assert!(gone(&rt, "model_menu"));
}

#[test]
fn the_synth_shows_its_parts_its_checks_and_all_three_pins_at_once() {
    let mut state = synth();
    assert_eq!(state.mesh.parts.len(), 101);
    assert_eq!(state.sidecar.pins.len(), 3);
    for theme in THEMES {
        state.apply_theme(theme);
        for size in [(1280.0, 800.0), (1440.0, 900.0)] {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            for row in [
                "parts_fold",
                "checks_passed",
                "pin_row_0",
                "pin_row_1",
                "pin_row_2",
            ] {
                assert!(inside(&rt, row, "sidebar_scroll"), "{row}: {context}");
            }
            assert_no_overlap(&rt, "sidebar_scroll", &context);
            state = rt.state;
        }
    }

    // The rest is one press away, and one press back.
    let mut rt = window(state, (1280.0, 800.0));
    press(&mut rt, "parts_fold");
    assert!(rt.state.parts_expanded);
    let row = |rt: &Runtime<AppState>, words: &str| {
        let mut items = rt.elements().into_iter();
        items.any(|item| item.text.is_some_and(|shown| shown == words))
    };
    assert!(row(&rt, "keycaps") && row(&rt, "Show fewer"));
}

#[test]
fn copies_named_for_their_corner_share_a_row_and_none_goes_missing() {
    let state = synth();
    let rows = part_rows(&state);
    let mut listed: Vec<usize> = rows.concat();
    listed.sort_unstable();
    assert_eq!(listed, (0..101).collect::<Vec<_>>());
    assert!(rows.len() <= 34, "{} rows", rows.len());

    let named: Vec<(String, usize)> = rows
        .iter()
        .map(|row| (part_row_name(&state, row), row.len()))
        .collect();
    for (name, count) in [
        ("keycaps", 8),
        ("top_snap_domes", 8),
        ("top_knob", 4),
        ("chassis_cap_screw", 4),
        ("top_isolation_washer", 4),
        ("rubber_feet", 4),
        ("pcb", 10),
    ] {
        assert!(
            named.contains(&(name.to_string(), count)),
            "{name} ×{count}: {named:?}"
        );
    }
    // The product comes before its trim.
    assert_eq!(named[0].0, "top_plate");

    // Three cheeks of three sizes are three parts, however alike their names.
    let state = synth();
    let screws = |state: &AppState| {
        let named = |row: &&Vec<usize>| {
            state.mesh.parts[row[0]]
                .name
                .starts_with("chassis_cap_screw")
        };
        part_rows(state).iter().filter(named).count()
    };
    assert_eq!(screws(&state), 1);
    let mut state = state;
    let mesh = std::sync::Arc::make_mut(&mut state.mesh);
    for (idx, part) in mesh.parts.iter_mut().enumerate() {
        if part.name.starts_with("chassis_cap_screw") {
            part.mass_g *= 1.0 + idx as f32;
        }
    }
    assert_eq!(screws(&state), 4);
}

#[test]
fn a_failing_check_is_never_folded_to_make_room() {
    let state = synth();
    let mut checks = state.proof.checks.clone();
    assert_eq!(check_rows(&checks, LONG_LIST).1, 0);
    let (rows, folded) = check_rows(&checks, 8);
    assert_eq!((rows.len(), folded), (6, checks.len() - 6));
    let last = checks.len() - 1;
    checks[last].severity = Severity::Warn;
    let (rows, folded) = check_rows(&checks, 8);
    assert_eq!((rows[0].first, folded), (last, 0));
}

#[test]
fn a_pin_on_the_underside_is_hollow() {
    let mut rt = window(synth(), (1280.0, 800.0));
    let away: Vec<bool> = (0..3)
        .map(|idx| {
            let mesh = &rt.state.mesh;
            let face = mesh
                .face_by_path(&rt.state.sidecar.pins[idx].face)
                .expect("a face");
            looks_away(&rt.state, face, face.centroid)
        })
        .collect();
    assert_eq!(away, [false, false, true]);
    // It still leads to its face.
    press(&mut rt, "vp_pin_2");
    let face = rt.state.selected_face.expect("a selected face");
    assert_eq!(
        rt.state.mesh.face_by_id(face).expect("it exists").path,
        "battery_door.bottom"
    );
}

#[test]
fn metal_fab_is_offered_only_to_those_who_make_metal() {
    let offers = |sample: usize| {
        let state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        let labels: Vec<_> = lenses(&state).into_iter().map(|lens| lens.label).collect();
        assert!(
            labels.contains(&"Safety & compliance"),
            "sample {sample}: {labels:?}"
        );
        assert!(labels.contains(&"Corrosion & UV"), "sample {sample}");
        assert_eq!(labels.contains(&"Metal fab risk"), makes_metal(&state));
        makes_metal(&state)
    };
    // Plastic held together by bought steel screws is still plastic.
    for sample in [0, 1, 2, 3] {
        assert!(!offers(sample), "sample {sample}");
    }
    for sample in [4, POD, ROVER, EV, SYNTH] {
        assert!(offers(sample), "sample {sample}");
    }
}

#[test]
fn every_lens_fits_the_smallest_window() {
    for sample in [EV, SYNTH] {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.lens_menu_open = true;
        every_size(state, |rt, size, context| {
            let ([x, y, w, h], _) = rt.presented("lens_menu").expect("the menu");
            assert!(
                x >= 0.0 && x + w <= size.0 && y + h <= size.1 - 6.0,
                "the menu leaves the window: {context}"
            );
            assert_no_overlap(rt, "lens_menu", context);
            for lens in lenses(&rt.state) {
                assert!(inside(rt, lens.key, "lens_menu"), "{}: {context}", lens.key);
                assert!(says(rt, lens.key, lens.label), "{}: {context}", lens.key);
            }
        });
    }
}

#[test]
fn the_menu_switches_each_lifecycle_lens_on_and_off() {
    let mut rt = window(synth(), (960.0, 640.0));
    for (key, label, mode) in [
        (
            "mode_compliance",
            "Safety & compliance",
            RenderMode::SafetyCompliance,
        ),
        ("mode_corrosion", "Corrosion & UV", RenderMode::EnvCorrosion),
        ("mode_metal_fab", "Metal fab risk", RenderMode::MetalFabRisk),
    ] {
        for lit in [true, false] {
            press(&mut rt, "btn_overlay");
            press(&mut rt, key);
            assert_eq!(rt.state.render_mode() == mode, lit, "{label}");
            assert_eq!(says(&rt, "btn_overlay", label), lit, "{label}");
            assert_eq!(gone(&rt, "lab_readout"), !lit, "{label}");
        }
    }
}

#[test]
fn each_lifecycle_lens_stands_clear() {
    for mode in LIFECYCLE {
        let mut state = synth();
        state.run_v7_overlay(mode);
        assert_eq!(state.preview_error, None, "{mode:?}");
        let readout = lab_readout(&state).expect("a readout");
        assert_eq!(readout.severity, Some(Severity::Warn), "{mode:?}");
        every_size(state, |rt, _, context| {
            let context = format!("{mode:?}, {context}");
            let docks = [
                "viewport_toolbar",
                "lab_readout",
                "mode_legend",
                "camera_dock",
            ];
            assert_floats_apart(rt, &docks, &context);
            assert_legend_clears_gizmo(rt, &context);
            assert!(says(rt, "lab_readout", &readout.figures), "{context}");
            let note = readout.note.as_deref().expect("an assumption");
            assert!(says(rt, "lab_readout", note), "{context}");
            let p = &rt.state.palette;
            let keys = lifecycle_keys(&rt.state, p).expect("a key");
            assert_eq!(keys.len(), 4, "{context}");
            for (word, ..) in keys {
                assert!(says(rt, "mode_legend", word), "{word}: {context}");
            }
            let tall = |key: &str| rt.presented(key).expect("on screen").0[3];
            assert!(tall("lab_readout") <= 34.5, "one line: {context}");
            assert!(tall("mode_legend") <= 34.5, "one line: {context}");
        });
    }
}

#[test]
fn a_lens_without_a_result_shows_no_colour_key() {
    let mut state = synth();
    state.run_v7_overlay(RenderMode::EnvCorrosion);
    state.preview_error = Some("env needs a material".into());
    assert!(lifecycle_keys(&state, &state.palette).is_none());
    let read = lab_readout(&state).expect("it says why");
    assert_eq!(read.severity, Some(Severity::Warn));
    let rt = window(state, (960.0, 640.0));
    assert!(gone(&rt, "mode_legend"), "an empty pill explains nothing");
}

#[test]
fn an_engine_summary_becomes_plain_words() {
    let open = |found, unknown| Open { found, unknown };
    for (raw, open, plain) in [
        (
            "iec62368 · 111 checks at 40 °C · review",
            open(9, 27),
            "IEC 62368 · 111 checks at 40 °C · 9 to review, 27 not assessed",
        ),
        (
            "indoor · 10 pairs · 0 polymer checks · review",
            open(0, 23),
            "Indoor · 10 metal pairs · 23 not assessed",
        ),
        (
            "marine · 1 pairs · 1 polymer checks",
            open(0, 0),
            "Marine · 1 metal pair · 1 polymer check",
        ),
        (
            "indoor · 0 pairs · 0 polymer checks",
            open(0, 0),
            "Indoor · nothing to assess",
        ),
        (
            "casting · top_plate · 1 findings · review",
            open(0, 0),
            "Casting · top_plate · 1 finding to review",
        ),
        (
            "lpbf · bracket · 0 findings",
            open(0, 0),
            "LPBF · bracket · no findings",
        ),
    ] {
        assert_eq!(plain_summary(raw, open), plain);
    }
}

/// An assumed screen may warn. It may not pass, on any model.
#[test]
fn an_assumed_screen_never_passes() {
    for sample in [0, 1, 2, 3, 4, POD, ROVER, QUAD, EV, SYNTH] {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        for mode in LIFECYCLE {
            if mode == RenderMode::MetalFabRisk && !makes_metal(&state) {
                continue;
            }
            state.run_v7_overlay(mode);
            let Some(read) = lab_readout(&state) else {
                panic!("sample {sample}, {mode:?} says nothing");
            };
            assert_ne!(
                read.severity,
                Some(Severity::Pass),
                "sample {sample}, {mode:?}"
            );
            assert!(!read.figures.contains('_') || mode == RenderMode::MetalFabRisk);
        }
    }
}

#[test]
fn a_declared_environment_drops_the_assumption() {
    let mut state = synth();
    state.run_v7_overlay(RenderMode::EnvCorrosion);
    let assumed = lab_readout(&state).expect("a readout");
    assert_eq!(assumed.note.as_deref(), Some("Assumed indoor use"));

    let mut state = synth();
    state.doc.source.push_str(DECLARED);
    state.run_v7_overlay(RenderMode::EnvCorrosion);
    let declared = lab_readout(&state).expect("a readout");
    assert_eq!(declared.note, None);
    assert_ne!(declared.severity, Some(Severity::Pass), "23 are unknown");
}

#[test]
fn the_bench_says_how_it_feels_only_where_there_is_something_to_press() {
    for sample in [0, 1, 4, ROVER, QUAD, EV] {
        let state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        assert!(!has_controls(&state), "sample {sample}");
    }
    let mut state = synth();
    state.set_tab(Tab::TryIt);
    let status = feel_status(&state);
    assert_eq!(status.severity, Some(Severity::Warn));
    assert_eq!(
        status.wordings,
        [
            "36 checks open · assumed click 2.5 N",
            "36 open · assumed click 2.5 N"
        ]
    );
    every_size(state, |rt, size, context| {
        for pane in ["try_bench_pane", "proof_audit_table"] {
            assert_no_overlap(rt, pane, context);
        }
        for key in ["try_feel_row", "btn_click_wav"] {
            assert!(inside(rt, key, "try_bench_pane"), "{key}: {context}");
        }
        assert_within(rt, "try_feel_row", "try_bench_pane", 9.5, context);
        assert!(says(rt, "btn_click_wav", "Click WAV"), "{context}");
        // A short window keeps the facts and leaves out the heading.
        let said = ink(rt, "try_feel_row").len();
        assert_eq!(said, if size.1 > 700.0 { 3 } else { 2 }, "{context}");
    });
}

#[test]
fn click_wav_exports_and_says_where() {
    let mut state = synth();
    state.set_tab(Tab::TryIt);
    let mut rt = window(state, (1280.0, 800.0));
    press(&mut rt, "btn_click_wav");
    let toast = rt.state.status_toast.clone().expect("a toast");
    let path = Path::new(toast.strip_prefix("Exported ").expect("it worked"));
    let wav = std::fs::read(path).expect("the file is there");
    std::fs::remove_file(path).expect("cleaned up");
    let _ = std::fs::remove_dir("exports");
    assert_eq!((&wav[..4], &wav[8..12]), (&b"RIFF"[..], &b"WAVE"[..]));
    assert_no_overlap(&rt, "status_bar", "after an export");
    assert!(says(&rt, "status_bar", &toast), "{toast}");
}

#[test]
fn the_lifecycle_card_is_never_clipped() {
    let mut state = synth();
    state.set_tab(Tab::BuildIt);
    assert!(card_leads(&state), "a long bill would bury it");
    every_size(state, |rt, size, context| {
        assert_no_overlap(rt, "build_summary_pane", context);
        assert_within(
            rt,
            "build_lifecycle_section",
            "build_lifecycle_section",
            10.0,
            context,
        );
        let card = "build_lifecycle_section";
        for word in ["Lifecycle & packaging", "Assumed defaults", "Packaging kit"] {
            assert!(says(rt, card, word), "{word}: {context}");
        }
        for word in ["7.3", "8.04", "31.5", "41 not counted"] {
            assert!(
                ink(rt, card).iter().any(|(shown, _)| shown.contains(word)),
                "{word}: {context}"
            );
        }
        if size.1 >= 800.0 {
            assert!(inside(rt, card, "build_summary_pane"), "{context}");
        }
    });
}

#[test]
fn the_packaging_kit_exports_and_says_where() {
    let mut state = synth();
    state.set_tab(Tab::BuildIt);
    let mut rt = window(state, (1280.0, 800.0));
    press(&mut rt, "btn_packaging_kit");
    let toast = rt.state.status_toast.clone().expect("a toast");
    let dir = Path::new(toast.strip_prefix("Exported ").expect("it worked"));
    for file in ["box.dxf", "foam.dxf", "cradle.step"] {
        let path = dir.join(file);
        assert!(std::fs::metadata(&path).expect(file).len() > 0);
        std::fs::remove_file(path).expect("cleaned up");
    }
    std::fs::remove_dir(dir).expect("nothing else was written");
    let _ = std::fs::remove_dir("exports");
    assert_no_overlap(&rt, "status_bar", "after an export");
}

/// A model that cannot be packed or has nothing to replace shows a dash, not a zero, and a part
/// left out of the carbon total is never a pass.
#[test]
fn the_card_has_no_figure_it_cannot_stand_behind() {
    for sample in [0, 1, 2, 3, 4, POD, ROVER, QUAD, EV, SYNTH] {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        for size in SIZES {
            let rt = window(state, size);
            let context = format!("sample {sample}, {size:?}");
            assert_no_overlap(&rt, "build_summary_pane", &context);
            state = rt.state;
        }
        let frame = super::super::Frame::new(1280.0, 800.0);
        let [repair, carbon, pack] = lifecycle_tiles(&state, frame);
        let report = state.v7_repair_report().expect("a repair screen");
        assert_eq!(repair.value.0 == "–", report.steps.is_empty(), "{sample}");
        let packed = state
            .v7_packaging_report()
            .is_ok_and(|r| r.cradle.is_some());
        assert_eq!(pack.value.0 != "–", packed, "sample {sample}");
        let missing = state.v7_lca_report().map_or(1, |r| r.diagnostics.len());
        assert_eq!(carbon.severity == Severity::Pass, missing == 0, "{sample}");
        let rt = window(state, (1440.0, 900.0));
        let kit = rt
            .elements()
            .iter()
            .any(|e| e.path.contains("btn_packaging_kit"));
        assert_eq!(kit, packed, "a kit needs a cradle: sample {sample}");
    }
}

#[test]
fn the_lifecycle_reads_in_every_theme() {
    for theme in THEMES {
        let p = theme.resolve();
        let amber = super::super::controls::severity_color(Severity::Warn, &p);
        for (what, ink, ground) in [
            ("a readout", p.text, p.panel),
            ("its assumption", p.text_muted, p.panel),
            ("a tile's label", p.text_dim, p.panel),
            ("a tile's note", p.text_muted, p.panel),
            ("a tile's caution", amber, p.panel),
            (
                "the card's button",
                p.text,
                blend(p.panel, p.text, p.on_panel().a),
            ),
            ("a hollow pin", p.text_muted, p.sidebar),
        ] {
            let ratio = contrast_ratio(ink, ground);
            assert!(ratio >= 4.5, "{}: {what} is {ratio:.2}:1", theme.label());
        }
    }
}
