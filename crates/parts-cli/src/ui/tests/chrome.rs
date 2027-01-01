//! The controls that hold the window together: the model switcher, the overlay menu, the hand-off
//! to an agent and the parameter tray's own line.

use super::super::handle_key;
use super::super::viewport::{lenses, params_open, preview_words};
use super::*;
use crate::theme::contrast_ratio;
use rune::{Key, KeyEvent, Mods};

/// Presses the control with this key, where it is drawn.
fn press(rt: &mut Runtime<AppState>, key: &str) {
    let at = center(rt, key);
    drag(rt, at, at);
    settle(rt);
}

/// A menu hangs under its button, inside the window, with nothing in it cut or touching.
fn assert_hangs(rt: &Runtime<AppState>, menu: &str, button: &str, size: (f32, f32), context: &str) {
    let rect = |key: &str| {
        rt.presented(key)
            .unwrap_or_else(|| panic!("{key} is up: {context}"))
            .0
    };
    let ([x, y, w, h], [bx, by, _, bh]) = (rect(menu), rect(button));
    assert!(
        x >= 0.0 && x + w <= size.0 && y + h <= size.1,
        "{menu} leaves the window: {context}"
    );
    assert!(
        y >= by + bh - 0.5 && (x - bx).abs() <= 12.0,
        "{menu} hangs from {button}: {context}"
    );
    assert_no_overlap(rt, menu, context);
}

#[test]
fn the_top_bar_never_crowds() {
    // The longest title, and the widest verdict.
    for sample in [POD, ROVER, QUAD, EV, SYNTH] {
        let state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        every_desk(state, |rt, _, context| {
            assert_no_overlap(rt, "top_bar", context);
            let title = &rt.state.doc.title;
            assert!(says(rt, "model_switcher", title), "{title}: {context}");
            assert!(says(rt, "copy_for_agent", "Copy for agent"), "{context}");
            // The verdict and the hand-off are separate things, so there is air between them.
            let rect = |key: &str| rt.presented(key).expect("on screen").0;
            let ([x, _, w, _], [next, ..]) = (rect("proof_status_pill"), rect("copy_for_agent"));
            assert!(next - (x + w) >= 5.5, "{context}");
            let ([x, _, w, _], [tabs, ..]) = (rect("model_switcher"), rect("tab_strip"));
            assert!(tabs - (x + w) >= 5.5, "{context}");
        });
    }
}

#[test]
fn the_model_switcher_lists_every_model_and_opens_the_one_picked() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.model_menu_open = true;
    every_desk(state, |rt, size, context| {
        assert_hangs(rt, "model_menu", "model_switcher", size, context);
        for idx in (0..7).chain([QUAD, EV, SYNTH]) {
            let row = format!("model_pick_{idx}");
            assert!(inside(rt, &row, "model_menu"), "{row}: {context}");
            assert!(
                ink(rt, &row)[1].0.ends_with(".parts"),
                "{row} names its file"
            );
        }
        assert!(says(rt, "model_pick_8", "Quad Drone Pod v4"), "{context}");
        assert!(
            says(rt, "model_pick_9", "EV Battery Module v6"),
            "{context}"
        );
        assert!(says(rt, "model_pick_10", "Field Synth v7"), "{context}");
        assert!(gone(rt, "model_pick_7"), "no file was opened: {context}");
    });

    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    press(&mut rt, "model_switcher");
    assert!(rt.state.model_menu_open);
    press(&mut rt, "model_pick_3");
    assert_eq!(rt.state.active_sample, 3);
    assert!(!rt.state.model_menu_open && gone(&rt, "model_menu"));
    assert!(says(&rt, "model_switcher", "Geared Compliant Latch"));
    press(&mut rt, "model_switcher");
    press(&mut rt, "model_pick_8");
    assert_eq!(rt.state.active_sample, QUAD);
    assert!(says(&rt, "model_switcher", "Quad drone | 6S sensor pod"));
}

#[test]
fn an_opened_file_has_its_own_row() {
    let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../samples");
    let path = samples.join("cable-clip.parts");
    let mut state = AppState::from_target(path.to_str(), ThemePreset::Graphite).expect("opens");
    state.switch_model(0);
    state.model_menu_open = true;
    let mut rt = window(state, (1280.0, 800.0));
    if rt.state.external_path.is_some() {
        assert!(says(&rt, "model_pick_7", "cable-clip.parts"));
        assert!(says(&rt, "model_pick_7", "Opened file"));
        press(&mut rt, "model_pick_7");
        assert_eq!(rt.state.doc.title, "PETG Desk Cable Clip");
    } else {
        // A sample opened by its path is that sample, and is listed once.
        assert!(gone(&rt, "model_pick_7"));
    }
}

#[test]
fn a_menu_closes_on_escape_on_a_press_outside_and_with_its_tab() {
    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    for (button, menu) in [
        ("model_switcher", "model_menu"),
        ("btn_overlay", "lens_menu"),
    ] {
        press(&mut rt, button);
        assert!(!gone(&rt, menu), "{menu} opens");
        let escape = KeyEvent {
            key: Key::Escape,
            mods: Mods::default(),
        };
        rt.update(|st, tx| assert!(handle_key(st, &escape, tx)));
        rt.frame(0.016);
        assert!(gone(&rt, menu), "Escape closes {menu}");

        press(&mut rt, button);
        let before = camera(&rt);
        let stage = center(&rt, "cad_viewport");
        drag(
            &mut rt,
            [stage[0], stage[1] + 120.0],
            [stage[0] + 60.0, stage[1] + 160.0],
        );
        assert!(gone(&rt, menu), "a press outside closes {menu}");
        assert_eq!(camera(&rt), before, "and does nothing else");

        press(&mut rt, button);
        rt.update(|st, _| st.set_tab(Tab::Code));
        rt.frame(0.016);
        assert!(gone(&rt, menu), "{menu} stays on its tab");
        rt.update(|st, _| st.set_tab(Tab::View));
        rt.frame(0.016);
    }
}

#[test]
fn the_overlay_menu_offers_only_what_applies() {
    let offered = |sample: usize| -> Vec<&'static str> {
        let state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        lenses(&state).into_iter().map(|lens| lens.label).collect()
    };
    let printed = [
        "Overhang",
        "Mold fill",
        "Metrology",
        "FEA",
        "Modal",
        "Topo",
        "Impact (MPM)",
        "10-yr life",
        "Safety & compliance",
        "Corrosion & UV",
    ];
    let with = |extra: &[&'static str]| -> Vec<&'static str> {
        let all = [
            "Overhang",
            "CAM",
            "Mold fill",
            "Metrology",
            "Metal fab risk",
            "FEA",
            "Modal",
            "Topo",
            "Buckling & whirl",
            "Impact (MPM)",
            "10-yr life",
            "Safety & compliance",
            "Corrosion & UV",
            "Tribology & wear",
            "Thermal",
            "Flow",
            "Battery thermal",
            "Seal / IP67",
            "Mach / Shock",
            "Optics & RF",
            "EM field",
            "Magnetics & plasma",
        ];
        let keep = |label: &&str| printed.contains(label) || extra.contains(label);
        all.into_iter().filter(keep).collect()
    };
    assert_eq!(offered(1), printed);
    // A bearing and a gear pair have surfaces that wear.
    for sample in [0, 3] {
        let worn = with(&["Tribology & wear"]);
        assert_eq!(offered(sample), worn, "sample {sample}");
    }
    // An enclosure is a housing around electronics. This one is vented, so it seals nothing.
    assert_eq!(offered(2), with(&["EM field"]));
    assert_eq!(
        offered(4),
        with(&["CAM", "Metal fab risk", "Tribology & wear"])
    );
    // Hot electronics have to stay cool, and a KiCad board also has something to receive.
    let pod = [
        "CAM",
        "Metal fab risk",
        "Thermal",
        "Flow",
        "EM field",
        "Magnetics & plasma",
    ];
    assert_eq!(offered(POD), with(&pod));
    let board = [
        "CAM",
        "Metal fab risk",
        "Thermal",
        "Flow",
        "Optics & RF",
        "EM field",
    ];
    // A gear train on shafts wears, and its slender members can buckle or whirl.
    let driven = [&board[..], &["Buckling & whirl", "Tribology & wear"]].concat();
    for sample in [ROVER, QUAD] {
        assert_eq!(offered(sample), with(&driven), "sample {sample}");
    }
    let module = [&board[..], &["Battery thermal", "Seal / IP67"]].concat();
    assert_eq!(offered(EV), with(&module));
}

#[test]
fn the_overlay_menu_names_the_lens_in_use_and_switches_it_off() {
    // The longest list there is.
    let mut state = AppState::new_with_sample(EV, ThemePreset::Graphite);
    state.lens_menu_open = true;
    every_desk(state, |rt, size, context| {
        assert_hangs(rt, "lens_menu", "btn_overlay", size, context);
        for lens in lenses(&rt.state) {
            assert!(says(rt, "lens_menu", lens.label), "{context}");
        }
    });

    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    assert!(says(&rt, "btn_overlay", "Overlay"));
    press(&mut rt, "btn_overlay");
    press(&mut rt, "mode_dfm");
    assert_eq!(rt.state.render_mode(), RenderMode::DfmOverhang);
    assert!(gone(&rt, "lens_menu") && says(&rt, "btn_overlay", "Overhang"));
    press(&mut rt, "btn_overlay");
    press(&mut rt, "mode_dfm");
    assert_eq!(rt.state.render_mode(), RenderMode::Shaded);
    assert!(says(&rt, "btn_overlay", "Overlay"));
}

#[test]
fn copy_for_agent_confirms_in_place() {
    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    let before = rt.presented("copy_for_agent").expect("the button").0;
    press(&mut rt, "copy_for_agent");
    assert!(says(&rt, "copy_for_agent", "Copied"));
    assert!(says(&rt, "status_bar", "Copied review brief for agent"));
    let after = rt.presented("copy_for_agent").expect("the button").0;
    assert_eq!(before, after, "nothing beside it moves");
    // It is on every tab, because a review ends wherever the reviewer is.
    for tab in Tab::ALL {
        rt.update(|st, _| st.set_tab(tab));
        rt.frame(0.016);
        assert!(!gone(&rt, "copy_for_agent"), "{}", tab.label());
    }
}

#[test]
fn a_short_tray_stands_open_and_a_long_one_is_one_line() {
    for sample in 0..7 {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        let count = state.doc.params.len();
        assert_eq!(params_open(&state), count <= 5, "sample {sample}");
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("sample {sample}, {size:?}");
            let title = format!("Parameters · {count}");
            assert!(says(&rt, "params_toggle", &title), "{context}");
            assert_no_overlap(&rt, "params_dock", &context);
            assert_eq!(gone(&rt, "param_card_0"), count > 5, "{context}");
            let ([_, _, _, tall], _) = rt.presented("params_dock").expect("the tray");
            if count > 5 {
                assert!(tall <= 40.0, "closed, it takes {tall}: {context}");
            }
            state = rt.state;
        }
    }

    // One press opens the long one, and another closes it.
    let mut rt = desk(4, (1280.0, 800.0), |_| {});
    for open in [true, false] {
        press(&mut rt, "params_toggle");
        assert_eq!(params_open(&rt.state), open);
        assert_eq!(gone(&rt, "param_card_0"), !open);
    }
    // Another model decides for itself again.
    rt.update(|st, _| st.switch_model(0));
    rt.frame(0.016);
    assert!(!gone(&rt, "param_card_0"));
}

#[test]
fn a_dragged_value_reads_as_a_preview_with_the_copy_beside_it() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_param("bore_d", 22.4);
    assert_eq!(
        preview_words(&state).0,
        "Preview · Bearing seat Ø 22.20 → 22.40 mm"
    );
    every_desk(state, |rt, _, context| {
        assert_no_overlap(rt, "params_dock", context);
        assert!(
            ink(rt, "param_preview")[0].0.starts_with("Preview"),
            "{context}"
        );
        // Copy edit, Keep, Reset: one group, in that order.
        let rect = |key: &str| rt.presented(key).expect("on screen").0;
        let group = [
            "param_preview",
            "btn_copy_edit",
            "btn_keep_edits",
            "btn_reset_edits",
        ];
        for pair in group.windows(2) {
            let ([x, _, w, _], [next, ..]) = (rect(pair[0]), rect(pair[1]));
            let gap = next - (x + w);
            assert!((3.5..=16.0).contains(&gap), "{pair:?} {gap}: {context}");
        }
    });

    let mut rt = desk(0, (1280.0, 800.0), |st| st.set_param("bore_d", 22.4));
    press(&mut rt, "btn_copy_edit");
    assert!(says(&rt, "status_bar", "Copied parts set command"));
    assert!(
        rt.state.has_unsaved_edits(),
        "copying leaves the file alone"
    );

    // With the tray closed, the preview still says so.
    press(&mut rt, "params_toggle");
    assert!(gone(&rt, "param_card_0") && !gone(&rt, "btn_copy_edit"));
}

#[test]
fn checks_are_read_worst_first_and_a_long_list_folds_its_passes() {
    let state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
    let checks = &state.proof.checks;
    let (order, folded) = check_order(checks);
    assert_eq!(folded, state.proof.pass_count);
    assert_eq!(order.len() + folded, checks.len());
    let rank = |idx: &usize| match checks[*idx].severity {
        Severity::Fail => 0,
        Severity::Warn => 1,
        Severity::Pass => 2,
    };
    assert!(order.is_sorted_by_key(rank), "{order:?}");
    assert!(
        order
            .iter()
            .all(|idx| checks[*idx].severity != Severity::Pass)
    );
    // Nothing is folded when all is well, or when the list is short.
    let pod = AppState::new_with_sample(POD, ThemePreset::Graphite);
    assert_eq!(check_order(&pod.proof.checks).1, 0);

    let rt = window(state, (1280.0, 800.0));
    let words = format!("{folded} more passed");
    assert!(says(&rt, "checks_passed", &words));

    // The folded row leads to the audit. A small model solves its bench in a moment.
    let mut clip = AppState::new_with_sample(1, ThemePreset::Graphite);
    let passed = |c: &&CheckItem| c.severity == Severity::Pass;
    let one = clip.proof.checks.iter().find(passed).unwrap().clone();
    clip.proof.checks.extend(vec![one; 6]);
    let mut rt = window(clip, (1280.0, 800.0));
    press(&mut rt, "checks_passed");
    assert!(rt.state.tab == Tab::TryIt, "the audit lists them all");
}

#[test]
fn menus_and_the_preview_stay_readable_in_every_theme() {
    for theme in THEMES {
        let p = theme.resolve();
        for (what, ink, ground, least) in [
            ("a menu row", p.text, p.panel, 7.0),
            ("a menu note", p.text_muted, p.panel, 4.5),
            ("the model's name", p.text_muted, p.sidebar, 4.5),
            ("the preview", p.accent_ink, p.sidebar, 4.5),
            ("Copy edit", p.on_accent, p.accent, 4.5),
            ("the tray's title", p.text_muted, p.sidebar, 4.5),
        ] {
            let ratio = contrast_ratio(ink, ground);
            assert!(ratio >= least, "{}: {what} is {ratio:.2}:1", theme.label());
        }
    }
}
