//! The View tab: floating controls, readouts and the parameter tray.

use super::*;

#[test]
fn floating_controls_work_and_shield_the_model_behind_them() {
    let mut rt = desk(0, (1280.0, 800.0), |st| {
        st.select_face_by_path("housing.seat");
    });

    for key in ["btn_overlay", "mode_dfm"] {
        let at = center(&rt, key);
        drag(&mut rt, at, at);
    }
    assert!(rt.state.render_mode() == RenderMode::DfmOverhang);
    let at = center(&rt, "toggle_section");
    drag(&mut rt, at, at);
    assert!(rt.state.section_axis() != SectionAxis::None);

    let before = camera(&rt);
    let sheet = center(&rt, "selected_face_card");
    drag(&mut rt, sheet, [sheet[0] - 60.0, sheet[1] + 20.0]);
    rt.wheel(sheet[0], sheet[1], 40.0);
    rt.frame(0.016);
    assert_eq!(camera(&rt), before, "the sheet keeps input to itself");

    let stage = center(&rt, "cad_viewport");
    drag(&mut rt, stage, [stage[0] + 60.0, stage[1] + 20.0]);
    assert_ne!(camera(&rt), before, "the open stage still orbits");
}

#[test]
fn dragging_a_parameter_offers_keep_and_reset_withdraws_it() {
    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    assert!(rt.presented("btn_keep_edits").is_none());

    let ([x, y, w, h], _) = rt.presented("param_slider_1").expect("slider");
    let mid = y + h * 0.5;
    drag(&mut rt, [x + w * 0.5, mid], [x + w - 1.0, mid]);
    let spec = rt.state.doc.params[1].clone();
    assert!((rt.state.param_value(&spec.name) - spec.max).abs() < 1e-3);
    assert!(rt.presented("btn_keep_edits").is_some());

    let at = center(&rt, "btn_reset_edits");
    drag(&mut rt, at, at);
    assert!(!rt.state.has_unsaved_edits());
    // The button may still be fading out, but it is no longer part of the rail.
    let offered = rt
        .elements()
        .iter()
        .any(|e| e.key.as_deref() == Some("btn_keep_edits") && !e.exiting);
    assert!(!offered);
}

#[test]
fn changes_are_summed_up_in_words() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_render_mode(RenderMode::SpatialDiff);
    assert_eq!(change_figures(&state), "Matches the kept file");
    state.set_param("pitch", 62.0);
    assert_eq!(change_figures(&state), "IoU 93.7% · 2 bores shifted");
}

#[test]
fn eleven_parameters_never_touch() {
    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    assert_eq!(state.doc.params.len(), 11);
    state.params_expanded = Some(true);
    for edited in [false, true] {
        if edited {
            // The widest values, and `Keep` and `Reset` on screen.
            for spec in state.doc.params.clone() {
                state.overrides.insert(spec.name, spec.max);
            }
        }
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("edited {edited}, {size:?}");
            assert_no_overlap(&rt, "params_dock", &context);

            let mut boxes = Vec::new();
            for idx in 0..11 {
                // Label and value keep a clear gap inside the tile, and stay inside it.
                let card = format!("param_card_{idx}");
                let ([x, y, w, h], _) = rt.presented(&card).expect("a tile");
                let mut words = ink(&rt, "params_dock");
                words.retain(|(_, [tx, ty, _, _])| {
                    (x..x + w).contains(tx) && (y..y + h).contains(ty)
                });
                let [(label, [lx, _, lw, _]), (value, [vx, _, vw, _])] = &words[..] else {
                    panic!("{card} shows a label and a value: {words:?}");
                };
                assert!(!label.contains('…'), "{label:?} is cut, {context}");
                assert!(
                    vx - (lx + lw) >= 6.0,
                    "{label:?} meets {value:?}, {context}"
                );
                assert!(*lx >= x && vx + vw <= x + w + 0.5, "{card}, {context}");
                boxes.push([x, y, w, h]);
            }
            for pair in boxes.windows(2) {
                let ([ax, ay, aw, _], [bx, by, _, _]) = (pair[0], pair[1]);
                assert!((ay - by).abs() > 1.0 || bx - (ax + aw) >= 16.0, "{context}");
            }

            // Its line and two rows at most, so the model keeps its height.
            let ([_, _, _, tall], _) = rt.presented("params_dock").expect("the tray");
            assert!(tall <= 154.0, "the tray takes {tall}, {context}");
            if size.0 >= 1280.0 {
                assert!(
                    inside(&rt, "param_card_10", "params_dock"),
                    "a default window shows every parameter at once"
                );
            }
            let actions = if edited {
                "param_actions"
            } else {
                "param_synced"
            };
            assert!(inside(&rt, actions, "params_dock"), "{context}");
            state = rt.state;
        }
    }
}

#[test]
fn long_parameter_labels_drop_their_qualifiers_first() {
    let size = META.size;
    assert_eq!(
        fit_label("5052-H32 sheet thickness", size, 95.0),
        "Sheet thickness"
    );
    assert_eq!(
        fit_label("H7/g6 bearing bore Ø", size, 90.0),
        "Bearing bore Ø"
    );
    assert_eq!(
        fit_label("Compression of 2 mm EPDM", size, 95.0),
        "Compression"
    );
    assert_eq!(fit_label("Base length", size, 200.0), "Base length");
    assert_eq!(fit_label("wall", size, 1.0), "wall");
    assert_eq!(
        [0.05, 0.25, 0.2, 0.5, 1.0].map(step_decimals),
        [2, 2, 1, 1, 0]
    );
}

#[test]
fn a_measurement_is_taken_apart_by_rank() {
    let read = |summary| {
        let (figure, label, specs) = caliper_figures(summary);
        (figure.to_string(), label.to_string(), specs)
    };
    let said = |a: &str, b: &str, c: &str| (a.to_string(), b.to_string(), c.to_string());
    assert_eq!(
        read("Center pitch: 54.000 mm · Ø4.50 / Ø4.50 mm · wall 49.50 mm"),
        said(
            "54.000 mm",
            "Center pitch",
            "Ø4.50 / Ø4.50 mm · wall 49.50 mm"
        )
    );
    assert_eq!(
        read("Parallel distance: 18.000 mm (180.0°)"),
        said("18.000 mm", "Parallel distance", "180.0°")
    );
    assert_eq!(
        read("Plane angle: 90.0° · gap 3.000 mm"),
        said("90.0°", "Plane angle", "gap 3.000 mm")
    );
}

#[test]
fn the_caliper_pill_stands_clear_and_the_footer_stays_quiet() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    // The second click of a measurement leaves its face selected.
    state.select_face_by_path("housing.mounts[right]");
    state
        .measure_face_paths("housing.mounts[left]", "housing.mounts[right]")
        .expect("a measurement");
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            for tab in [Tab::View, Tab::TryIt] {
                state.tab = tab;
                let rt = window(state, size);
                let context = format!("{tab:?}, {}, {size:?}", theme.label());
                let docks: &[&str] = if tab == Tab::View {
                    &["viewport_toolbar", "caliper_pill", "camera_dock"]
                } else {
                    &["try_actions_dock", "caliper_pill"]
                };
                assert_floats_apart(&rt, docks, &context);
                assert!(rt.presented("selected_face_card").is_none(), "{context}");
                for words in [
                    "54.000 mm",
                    "Center pitch",
                    "Ø4.50 / Ø4.50 mm · wall 49.50 mm",
                    "Copy",
                ] {
                    assert!(says(&rt, "caliper_pill", words), "{words}: {context}");
                }
                for (shown, _) in ink(&rt, "status_bar") {
                    assert!(
                        !shown.contains("54.0") && !shown.contains("pitch"),
                        "the footer repeats {shown:?}: {context}"
                    );
                }
                state = rt.state;
            }
        }
    }

    state.tab = Tab::View;
    let mut rt = window(state, (1280.0, 800.0));
    let at = center(&rt, "btn_caliper_copy");
    drag(&mut rt, at, at);
    assert!(says(&rt, "status_bar", "Copied to clipboard"));
    // The empty part of the control stack belongs to the model.
    let ([x, y, w, h], _) = rt.presented("caliper_pill").expect("the pill");
    let before = camera(&rt);
    let beside = [x + w + 24.0, y + h * 0.5];
    drag(&mut rt, beside, [beside[0] + 40.0, beside[1] + 30.0]);
    assert_ne!(camera(&rt), before, "a drag beside the pill orbits");
    let at = center(&rt, "btn_caliper_clear");
    drag(&mut rt, at, at);
    assert!(gone(&rt, "caliper_pill") && !rt.state.caliper_mode);
}

#[test]
fn the_face_sheet_leaves_the_toolbar_alone() {
    for size in BRACKET_DESKS {
        let rt = desk(0, size, |st| st.select_face_by_path("housing.seat"));
        let docks = ["viewport_toolbar", "selected_face_card", "camera_dock"];
        assert_floats_apart(&rt, &docks, &format!("{size:?}"));
    }
}

#[test]
fn the_stock_simulation_keeps_its_controls_apart_and_its_pins_away() {
    for sample in [4, ROVER] {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.set_tab(Tab::View);
        let rt = window(state, (1280.0, 800.0));
        let pinned = |rt: &Runtime<AppState>| !gone(rt, "vp_pin_");
        assert!(pinned(&rt), "sample {sample} has pins to hide");
        let mut state = rt.state;
        state.enter_cam_stock_preview(Some(0.85));
        every_desk(state, |rt, _, context| {
            let docks = [
                "viewport_toolbar",
                "cam_sim_pill",
                "mode_legend",
                "camera_dock",
            ];
            assert_floats_apart(rt, &docks, context);
            assert_legend_clears_gizmo(rt, context);
            assert!(says(rt, "cam_sim_pill", "85%"), "{context}");
            for word in ["Billet", "Machined", "Rest", "Gouge"] {
                assert!(says(rt, "mode_legend", word), "{word}: {context}");
            }
            assert!(!pinned(rt), "a pin floats over the billet: {context}");
        });
    }
}

#[test]
fn small_print_over_the_model_stays_readable() {
    // What the stock simulation and the bearing block put behind these sheets.
    let behind = [
        Color::srgb_u8(245, 156, 43),
        Color::srgb_u8(41, 214, 235),
        Color::srgb_u8(191, 212, 222),
        Color::srgb_u8(224, 112, 58),
        Color::srgb_u8(20, 20, 22),
    ];
    for theme in THEMES {
        let p = theme.resolve();
        for ground in behind {
            let sheet = blend(ground, p.panel, SOLID_ALPHA);
            for (what, ink) in [("text", p.text), ("muted text", p.text_muted)] {
                let ratio = crate::theme::contrast_ratio(ink, sheet);
                assert!(ratio >= 4.5, "{}: {what} is {ratio:.2}:1", theme.label());
            }
        }
    }
}
