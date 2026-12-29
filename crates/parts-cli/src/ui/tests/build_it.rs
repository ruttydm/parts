//! The Build It tab: the plate, the slicer settings, the exports and the shop cards.

use super::*;

#[test]
fn build_it_labels_never_collide() {
    for sample in 0..3 {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        state.toggle_gcode_travel();
        for frac in [0.03, 0.2, 0.58, 0.97] {
            state.set_layer_frac(frac);
            for size in DESKS {
                let rt = window(state, size);
                let context = format!("sample {sample}, layer at {frac}, {size:?}");
                assert_no_overlap(&rt, "build_plate_pane", &context);
                assert_no_overlap(&rt, "build_summary_pane", &context);
                state = rt.state;
            }
        }
    }
}

#[test]
fn the_plate_counts_the_layers_it_shows() {
    // The lid prints beside the box, so the plate is lower than the closed enclosure.
    let mut rt = desk(2, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
    let layer = rt.state.plate_layer();
    let drawn = rt.state.layer_toolpath.as_ref().expect("a toolpath");
    assert_eq!((layer.index, layer.z_mm), (drawn.layer_index, drawn.z_mm));
    assert!(layer.total < rt.state.fab.total_layers);
    let header = format!("Layer {} of {}", layer.index + 1, layer.total);
    let shown = ink(&rt, "build_plate_pane");
    assert!(shown.iter().any(|(t, _)| *t == header), "{header}");
    assert!(shown.iter().any(|(t, _)| t == "enclosure_lid"));

    for step in [1_isize, -1, 10, -10] {
        let before = rt.state.plate_layer().index as isize;
        rt.update(|st, _| st.step_layer(step));
        assert_eq!(rt.state.plate_layer().index as isize, before + step);
    }
}

#[test]
fn the_lens_finds_something_worth_magnifying_on_every_sample() {
    for (sample, frac, bore) in [
        (0, 0.03, false),
        (0, 0.58, false),
        (1, 0.58, false),
        (2, 0.03, true),
        (2, 0.58, true),
    ] {
        let rt = desk(sample, (1280.0, 800.0), |st| {
            st.set_tab(Tab::BuildIt);
            st.set_layer_frac(frac);
        });
        let st = &rt.state;
        assert!(rt.presented("layer_loupe").is_some(), "sample {sample}");
        let (tp, plate) = (st.layer_toolpath.as_ref(), st.plate_layout.as_ref());
        let (tp, plate) = (tp.expect("toolpath"), plate.expect("plate"));
        let detail = Detail::choose(tp, &plate.placements, 2.0, [480.0, 140.0]);
        let detail = detail.expect("a detail");
        assert!(detail.scale >= 2.0 * 2.4, "walls come apart");
        assert_eq!(detail.face.is_some(), bore, "sample {sample} at {frac}");
        if bore {
            // The whole bore is in the picture, not a slice of it.
            let [x0, y0, x1, y1] = detail.window;
            let whole = tp.moves.iter().any(|m| {
                m.kind == ToolpathKind::AnalyticBoreArc
                    && m.face_path == detail.face
                    && [m.from, m.to]
                        .iter()
                        .all(|p| p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1)
            });
            assert!(whole);
        }
    }
}

#[test]
fn a_checked_layer_is_not_called_a_checked_build() {
    let verdict = |rt: &Runtime<AppState>| {
        let words = ink(rt, "gcode_oracle_summary");
        words.into_iter().map(|(t, _)| t).collect::<Vec<_>>()
    };
    let mut rt = desk(0, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
    assert_eq!(verdict(&rt), ["Layer 140", "0 errors"]);

    rt.update(|st, _| {
        st.build_oracle = st.gcode_oracle.clone();
        st.step_layer(1);
    });
    rt.frame(0.016);
    assert_eq!(
        verdict(&rt)[0],
        "Build",
        "scrubbing changes nothing in the build"
    );
    rt.update(|st, _| st.set_infill_pattern(InfillPattern::Grid));
    rt.frame(0.016);
    assert_eq!(
        verdict(&rt)[0],
        "Layer 141",
        "other infill is another build"
    );
}

#[test]
fn slice_segments_chain_into_closed_loops() {
    let corners = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [0.0, 5.0]];
    // Shuffled and partly reversed, as a slicer emits them.
    let seg = |a: usize, b: usize| SliceSegment {
        a: corners[a],
        b: corners[b],
    };
    let loops = chain_loops(&[seg(0, 1), seg(3, 2), seg(1, 2), seg(3, 0)]);
    assert_eq!(loops.len(), 1);
    assert!(loops[0].1, "the four sides close");
    assert_eq!(loops[0].0.len(), 4);
}

#[test]
fn slicer_settings_stay_readable_in_every_theme() {
    let mut state = AppState::new_with_sample(1, ThemePreset::Graphite);
    state.set_tab(Tab::BuildIt);
    state.set_supports(Some(SupportStyle::Tree));
    state.set_seam_style(SeamStyle::Scarf);
    state.toggle_fea_reinforce();
    for theme in THEMES {
        for size in DESKS {
            for travel in [false, true] {
                state.apply_theme(theme);
                state.gcode_show_travel = travel;
                let rt = window(state, size);
                let context = format!("{}, travel {travel}, {size:?}", theme.label());
                for pane in ["build_summary_pane", "build_plate_pane"] {
                    assert_no_overlap(&rt, pane, &context);
                }
                let shown = ink(&rt, "slicer_controls");
                let words: Vec<&str> = shown.iter().map(|(t, _)| t.as_str()).collect();
                for label in ["Infill", "Supports", "Seam", "Travel", "FEA reinforce"] {
                    assert!(words.contains(&label), "{label}: {context}");
                }
                assert!(says(&rt, "toolpath_legend", "Reinforced"), "{context}");
                for key in [
                    "auto_orient_row",
                    "export_gcode_btn",
                    "export_guide_pdf_btn",
                ] {
                    assert!(inside(&rt, key, "build_summary_pane"), "{key}: {context}");
                }
                // Everything in the summary keeps to its column, side to side.
                let ([x, _, w, _], _) = rt.presented("build_summary_pane").expect("summary");
                for (word, [at, _, wide, _]) in ink(&rt, "build_summary_pane") {
                    assert!(
                        at >= x && at + wide <= x + w - 17.5,
                        "{word:?} leaves its column: {context}"
                    );
                }
                state = rt.state;
            }
        }
    }
}

#[test]
fn supports_are_one_choice_of_three() {
    let mut rt = desk(1, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
    for (key, on, style) in [
        ("support_tree_btn", true, SupportStyle::Tree),
        // Switching off remembers the style.
        ("support_off_btn", false, SupportStyle::Tree),
        ("support_grid_btn", true, SupportStyle::Grid),
    ] {
        let at = center(&rt, key);
        rt.update(|st, _| st.build_oracle = st.gcode_oracle.clone());
        drag(&mut rt, at, at);
        let opts = &rt.state.slice_options;
        assert_eq!((opts.supports, opts.support_style), (on, style), "{key}");
        assert!(rt.state.build_oracle.is_none(), "{key} is another build");
        let moves = &rt.state.layer_toolpath.as_ref().expect("a layer").moves;
        let drawn = moves.iter().any(|m| m.kind == ToolpathKind::Support);
        assert!(on || !drawn, "no supports are drawn when they are off");
    }
}

#[test]
fn orientation_advice_names_its_price() {
    let state = AppState::new_with_sample(1, ThemePreset::Graphite);
    let mut rec = parts_fab::recommend_orientation(&state.mesh, &[]);
    rec.should_reorient = true;
    rec.recommended.orientation = parts_fab::BuildOrientation::SidePosY;
    let mut advise = |overhangs: [f32; 2], strength: [f32; 2], has_fea: bool| {
        (
            rec.current.overhang_area_mm2,
            rec.recommended.overhang_area_mm2,
        ) = (overhangs[0], overhangs[1]);
        (
            rec.current.z_strength_score,
            rec.recommended.z_strength_score,
        ) = (strength[0], strength[1]);
        let (advice, trade) = orientation_advice(&rec, has_fea);
        (advice, trade.unwrap_or_default())
    };
    let cut = "Side +Y cuts overhangs 1033 → 119 mm²";
    let pair = |a: &str, b: &str| (a.to_string(), b.to_string());
    assert_eq!(
        advise([1033.0, 119.0], [1.0, 0.85], true),
        pair(cut, "−15% strength")
    );
    assert_eq!(advise([1033.0, 119.0], [1.0, 0.85], false), pair(cut, ""));
    assert_eq!(
        advise([20.0, 140.0], [0.6, 0.9], true),
        pair("Side +Y gives +50% strength", "overhangs 20 → 140 mm²")
    );
    rec.should_reorient = false;
    rec.recommended = rec.candidates[0].clone();
    rec.recommended.orientation = parts_fab::BuildOrientation::UprightPosZ;
    assert_eq!(
        orientation_advice(&rec, true),
        ("Keep upright +Z".to_string(), None)
    );
}

#[test]
fn the_servo_build_summary_is_never_clipped() {
    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    state.set_tab(Tab::BuildIt);
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            assert_no_overlap(&rt, "build_summary_pane", &context);
            let ([x, _, w, _], _) = rt.presented("build_summary_pane").expect("summary");
            for (word, [at, _, wide, _]) in ink(&rt, "build_summary_pane") {
                assert!(
                    at >= x && at + wide <= x + w - 17.5,
                    "{word:?} leaves its column: {context}"
                );
            }
            for format in [
                "STEP",
                "AP242",
                "3MF",
                "STL",
                "DXF",
                "1:1 PDF",
                "BOM",
                "Guide PDF",
            ] {
                assert!(
                    says(&rt, "build_summary_pane", format),
                    "{format}: {context}"
                );
            }
            for spec in [
                "CNC · 6061-T6 Aluminum",
                "Sheet · 5052-H32 Aluminum",
                "Print · PA12-CF · 0.20 mm",
            ] {
                assert!(says(&rt, "bom_table", spec), "{spec}: {context}");
            }
            assert!(inside(&rt, "export_guide_pdf_btn", "build_summary_pane"));
            if size.1 >= 800.0 {
                // Every line of the bill is on screen without a scroll.
                assert!(inside(&rt, "bom_row_4", "build_summary_pane"), "{context}");
            }
            state = rt.state;
        }
    }
    // A model that is only printed has no shop facts to show.
    let rt = desk(0, (1280.0, 800.0), |st| st.set_tab(Tab::BuildIt));
    assert!(rt.presented("shop_summary").is_none());
}

#[test]
fn the_v22_build_controls_are_never_clipped() {
    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    state.set_tab(Tab::BuildIt);
    state.toggle_pre_warp();
    state.toggle_mouse_ears();
    assert!(!state.mouse_ear_disks.is_empty());
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            for pane in ["build_summary_pane", "build_plate_pane"] {
                assert_no_overlap(&rt, pane, &context);
            }
            for (key, label) in [
                ("toggle_pre_warp_btn", "Pre-warp"),
                ("toggle_mouse_ears_btn", "Mouse ears"),
                ("export_gcode_btn", "Export G-code"),
                ("export_drawing_pdf_btn", "Drawing PDF"),
            ] {
                assert!(says(&rt, key, label), "{label}: {context}");
                assert!(inside(&rt, key, "build_summary_pane"), "{key}: {context}");
                let ([x, _, w, _], _) = rt.presented(key).expect("on screen");
                let ([left, _, wide, _], _) = rt.presented("build_summary_pane").expect("summary");
                assert!(x >= left && x + w <= left + wide - 9.5, "{key}: {context}");
            }
            assert!(says(&rt, "toolpath_legend", "Mouse ear"), "{context}");
            state = rt.state;
        }
    }
}

#[test]
fn mouse_ears_show_on_the_plate_around_the_parts_they_hold() {
    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    state.set_tab(Tab::BuildIt);
    let ops = |st: &AppState| format!("{:?}", plate_shape(st, 512.0, &st.palette)).len();
    let bare = ops(&state);
    state.toggle_mouse_ears();
    assert!(ops(&state) > bare, "the switch draws its discs at once");
    let plate = state.plate_layout.as_ref().expect("a plate");
    for ear in &state.mouse_ear_disks {
        let [x, y] = ear.center_xy;
        let held = plate.placements.iter().any(|placed| {
            let [x0, y0, x1, y1] = placed.bounds_xy;
            (x0 - 1.0..=x1 + 1.0).contains(&x) && (y0 - 1.0..=y1 + 1.0).contains(&y)
        });
        assert!(held, "an ear at {x:.1}, {y:.1} holds nothing");
    }
    state.toggle_mouse_ears();
    assert_eq!(ops(&state), bare);
}

#[test]
fn chatter_is_a_warning_with_a_way_out() {
    let state = AppState::new_with_sample(4, ThemePreset::Graphite);
    let bundle = multiphysics::run_cam_suite(&state.doc, &state.mesh, None);
    let mut phys = bundle.milling_physics;
    let mut read = |margin: f32, rpm: u32, code: Option<&str>| {
        phys.chatter_margin = margin;
        phys.recommended_rpm = rpm;
        phys.critical_ap_lim_mm = 0.3759;
        phys.diagnostic = code.map(str::to_string);
        chatter_words(&phys)
    };
    let warn = |words: &str| (Severity::Warn, words.to_string());
    let code = Some("#CHATTER!");
    assert_eq!(
        read(0.125, 18_000, code),
        warn("#CHATTER! 0.1× · try 18k RPM")
    );
    assert_eq!(
        read(0.97, 17_950, code),
        warn("#CHATTER! 0.9× · try 17950 RPM")
    );
    // The solver found no stable speed, so none is made up.
    assert_eq!(read(0.125, 0, code), warn("#CHATTER! 0.1× · cut ≤ 0.37 mm"));
    assert_eq!(
        read(0.0, 0, Some("#APPROX!")),
        warn("#APPROX! chatter unknown")
    );
    assert_eq!(
        read(1.0, 12_000, None),
        (Severity::Pass, "Stable 1.0×".to_string())
    );
}

#[test]
fn the_rover_build_summary_is_never_clipped() {
    let mut state = AppState::new_with_sample(ROVER, ThemePreset::Graphite);
    state.set_tab(Tab::BuildIt);
    every_desk(state, |rt, size, context| {
        assert_no_overlap(rt, "build_summary_pane", context);
        let ([x, _, w, _], _) = rt.presented("build_summary_pane").expect("summary");
        for (word, [at, _, wide, _]) in ink(rt, "build_summary_pane") {
            assert!(
                at >= x && at + wide <= x + w - 17.5,
                "{word:?} leaves its column: {context}"
            );
        }
        for card in ["build_cam_section", "build_harness_section"] {
            let ([x, _, w, _], _) = rt.presented(card).expect(card);
            for (word, [at, _, wide, _]) in ink(rt, card) {
                assert!(
                    at >= x + 10.5 && at + wide <= x + w - 10.5,
                    "{word:?} leaves {card}: {context}"
                );
            }
            if size.1 >= 800.0 {
                assert!(inside(rt, card, "build_summary_pane"), "{card}: {context}");
            }
        }
        let badge = ink(rt, "cam_chatter_badge");
        assert!(badge[0].0.starts_with("#CHATTER! 0.1×"), "{badge:?}");
        for words in ["Export .nc", "Preview in 3D"] {
            assert!(says(rt, "build_cam_section", words), "{words}: {context}");
        }
        for wire in ["power_bus (16 AWG)", "can_bus (22 AWG)"] {
            assert!(says(rt, "build_harness_section", wire), "{wire}: {context}");
        }
    });
}

#[test]
fn only_formats_that_fit_the_model_are_offered() {
    let offered = |sample: usize| -> Vec<&'static str> {
        let state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        export_formats(&state).iter().map(|f| f.label).collect()
    };
    let plain = ["STEP", "3MF", "STL", "BOM", "Guide PDF"];
    let moving = ["STEP", "3MF", "STL", "URDF", "BOM", "Guide PDF"];
    let milled = ["STEP", "AP242", "3MF", "STL", "BOM", "Guide PDF"];
    assert_eq!(offered(0), plain, "a bearing block");
    assert_eq!(offered(1), moving, "a clip with a hinge");
    assert_eq!(offered(2), plain, "a box with a lid");
    assert_eq!(offered(3), moving, "a cam latch");
    assert_eq!(
        offered(4),
        [
            "STEP",
            "AP242",
            "3MF",
            "STL",
            "DXF",
            "1:1 PDF",
            "BOM",
            "Guide PDF"
        ],
        "a milled base with a bent gusset"
    );
    assert_eq!(offered(POD), milled, "a housing with a heatsink");
    assert_eq!(offered(ROVER), milled, "a milled actuator");

    // One part has nothing to assemble.
    let mut alone = AppState::new_with_sample(0, ThemePreset::Graphite);
    std::sync::Arc::make_mut(&mut alone.mesh).parts.truncate(1);
    assert!(
        export_formats(&alone)
            .iter()
            .all(|f| f.label != "Guide PDF")
    );
}

/// The machining and harness cards follow the model, and the two main exports are always there.
#[test]
fn the_build_summary_shows_only_the_shops_a_model_needs() {
    for sample in 0..7 {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.set_tab(Tab::BuildIt);
        for (theme, size) in THEMES.into_iter().zip(BRACKET_DESKS.into_iter().cycle()) {
            state.apply_theme(theme);
            let rt = window(state, size);
            let context = format!("sample {sample}, {}, {size:?}", theme.label());
            assert_no_overlap(&rt, "build_summary_pane", &context);
            for key in ["export_gcode_btn", "export_drawing_pdf_btn"] {
                assert!(inside(&rt, key, "build_summary_pane"), "{key}: {context}");
            }
            let cnc = matches!(sample, 4 | POD | ROVER);
            assert_eq!(gone(&rt, "build_cam_section"), !cnc, "{context}");
            let wired = sample == ROVER;
            assert_eq!(gone(&rt, "build_harness_section"), !wired, "{context}");
            for format in export_formats(&rt.state) {
                assert!(says(&rt, "export_formats", format.label), "{context}");
            }
            state = rt.state;
        }
    }
}
