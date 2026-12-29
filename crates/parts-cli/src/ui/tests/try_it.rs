//! The Try It tab: the bench, the solves and the proof audit.

use super::*;

#[test]
fn a_failing_bearing_fit_keeps_its_columns_apart() {
    for size in DESKS {
        let rt = desk(0, size, |st| {
            st.set_tab(Tab::TryIt);
            st.set_param_exact("bore_d", 21.95);
        });
        let mut checks = rt.state.proof.checks.iter();
        let fit = checks.find(|c| c.code == DiagnosticCode::Fit);
        assert_eq!(fit.expect("a fit check").severity, Severity::Fail);
        for pane in ["proof_audit_table", "sidebar_scroll"] {
            assert_no_overlap(&rt, pane, &format!("#FIT! at {size:?}"));
        }
        let audit = ink(&rt, "proof_audit_table");
        assert!(audit.iter().any(|(t, _)| t == "gap −0.21 to −0.16 mm"));
        assert!(audit.iter().any(|(t, _)| t == "+0.04 to +0.24 mm"));
    }
}

/// `geared-latch.parts` as it opens from disk, with its own pins, on the solved stress field.
fn latch_bench(size: (f32, f32), setup: impl Fn(&mut AppState)) -> Runtime<AppState> {
    desk(3, size, |st| {
        st.set_tab(Tab::TryIt);
        st.set_latch_angle(45.0);
        st.set_render_mode(RenderMode::FeaStress);
        assert!(st.fea_result.is_some(), "the bench shows a solved field");
        setup(st);
    })
}

#[test]
fn both_safety_factors_fit_the_bench() {
    for sample in 0..4 {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        state.set_tab(Tab::TryIt);
        state.set_render_mode(RenderMode::FeaStress);
        if sample == 3 {
            state.set_latch_angle(45.0);
        }
        assert!(state.fea_result.is_some() && state.try_it_suite.is_some());
        for theme in THEMES {
            for size in [(1160.0, 720.0), (1280.0, 800.0), (1720.0, 1040.0)] {
                state.apply_theme(theme);
                let rt = window(state, size);
                let context = format!("sample {sample}, {}, {size:?}", theme.label());
                for key in [
                    "try_stats",
                    "gauge_XY",
                    "gauge_Z",
                    "gauge_scale",
                    "try_physics",
                ] {
                    assert!(
                        inside(&rt, key, "try_bench_pane"),
                        "{key} is cut off: {context}"
                    );
                }
                assert_no_overlap(&rt, "try_bench_pane", &context);
                for title in ["Along layers", "Across layers"] {
                    assert!(says(&rt, "try_bench_pane", title), "{title}: {context}");
                }

                // Air under the last line, and the audit starts below the bench.
                let rect = |key: &str| rt.presented(key).expect("on screen").0;
                let ([_, top, _, h], [_, y, _, tall]) =
                    (rect("try_bench_pane"), rect("try_physics"));
                let air = top + h - (y + tall);
                assert!(air >= 11.5, "{air} points of air, {context}");
                assert!(rect("proof_audit_table")[1] >= top + h - 0.5, "{context}");
                state = rt.state;
            }
        }
    }
    // The smallest window still shows both bars and the physics under them.
    let rt = latch_bench((960.0, 640.0), |_| {});
    for key in ["gauge_XY", "gauge_Z", "try_physics"] {
        assert!(inside(&rt, key, "try_bench_pane"), "{key} at 960 × 640");
    }
}

#[test]
fn the_bench_verdict_follows_the_numbers_beside_it() {
    let verdict = |rt: &Runtime<AppState>| ink(rt, "bench_status")[0].0.clone();
    // FlatOnSideY aligns print layers with cam.hook bending so adaptive H8 FEA passes at 35 N
    // while the orientation-blind beam estimate still flags overload.
    let rt = latch_bench((1280.0, 800.0), |st| {
        st.set_fea_orientation(PrintOrientation::FlatOnSideY);
    });
    let fea = rt.state.fea_result.as_ref().expect("a stress field");
    assert!(fea.passed && fea.safety_factor_z > sim_target(&rt.state));
    assert!(!rt.state.sim.passed, "the beam estimate disagrees here");
    assert_eq!(verdict(&rt), "Within limits");

    // Every change starts from the same solved bench.
    let (fea, suite) = (rt.state.fea_result.clone(), rt.state.try_it_suite.clone());
    let mut kept = Some(rt.state);
    let mut judged = |change: fn(&mut AppState)| {
        let mut state = kept.take().expect("one bench");
        state.fea_result = fea.clone();
        state.try_it_suite = suite.clone();
        change(&mut state);
        let rt = window(state, (1280.0, 800.0));
        let word = verdict(&rt);
        kept = Some(rt.state);
        word
    };
    fn solve(st: &mut AppState, passed: bool, across_layers: f32) {
        let fea = st.fea_result.as_mut().expect("a stress field");
        (fea.passed, fea.safety_factor_z) = (passed, across_layers);
    }
    assert_eq!(judged(|st| solve(st, false, 1.2)), "Overloaded");
    assert_eq!(judged(|st| solve(st, true, 1.6)), "Below target");
    assert_eq!(
        judged(|st| st.try_it_suite.as_mut().expect("a motion run").passed = false),
        "Motion fails"
    );
    // Without a stress field the bench shows the estimate, and is judged on it.
    assert_eq!(judged(|st| st.fea_result = None), "Overloaded");
    assert_eq!(judged(|st| st.sim.swept_collision = true), "Collision");
}

#[test]
fn summaries_name_a_face_and_not_its_fragments() {
    let latch = AppState::new_with_sample(3, ThemePreset::Graphite);
    assert_eq!(face_title("cam.hook[0]", &latch), "cam.hook");
    assert_eq!(face_title("body.housing[670]", &latch), "body.housing");
    assert_eq!(face_title("cam.hook", &latch), "cam.hook");
    assert_eq!(face_title("", &latch), "");

    // Four bosses, and which one matters.
    let box_ = AppState::new_with_sample(2, ThemePreset::Graphite);
    assert_eq!(face_title("body.boss[0]", &box_), "body.boss[0]");
    assert_eq!(face_title("lid.vent[2][0]", &box_), "lid.vent[2]");
    let block = AppState::new_with_sample(0, ThemePreset::Graphite);
    let left = "housing.mounts[left]";
    assert_eq!(face_title(left, &block), left);

    let rt = latch_bench((1280.0, 800.0), |_| {});
    for pane in ["try_stats", "proof_audit_table"] {
        for (shown, _) in ink(&rt, pane) {
            assert!(!shown.contains('['), "{shown:?} in {pane}");
        }
    }
}

#[test]
fn the_servo_bench_opens_at_its_declared_load() {
    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    assert_eq!(state.sim_inputs.load_n, 120.0);
    assert_eq!(state.max_load_n(), 300.0);
    state.set_tab(Tab::TryIt);
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            assert!(says(&rt, "bench_load", "120"), "{context}");
            assert_no_overlap(&rt, "try_bench_pane", &context);
            assert_no_overlap(&rt, "proof_audit_table", &context);
            // The table gives the short name, or the full title where all of them fit.
            for (label, title) in [
                ("CNC 3+2 access", "CNC tool accessibility"),
                ("CNC pocket L/D", "CNC pocket depth aspect ratio (L/D)"),
            ] {
                let named = |name| says(&rt, "proof_audit_table", name);
                assert!(named(label) || named(title), "{label}, {context}");
            }
            if size.0 >= 1160.0 {
                // The face reads in full: nothing is taken out of its middle.
                for path in ["cnc_base.bearing_bore", "cnc_base.pocket_left"] {
                    assert!(says(&rt, "proof_audit_table", path), "{path}, {context}");
                }
            }
            state = rt.state;
        }
    }
    // Lighter rules keep the default push, and a model never inherits the last one's load.
    for sample in 0..4 {
        state.switch_model(sample);
        assert_eq!(state.sim_inputs.load_n, 35.0, "sample {sample}");
        assert_eq!(state.max_load_n(), 120.0, "sample {sample}");
    }
    state.switch_model(4);
    assert_eq!(state.sim_inputs.load_n, 120.0);
}

/// The pod's bench at every size and theme, then the field switcher, on one solved state.
#[test]
fn the_pod_bench_reads_out_its_physics_and_switches_fields() {
    let mut state = AppState::new_with_sample(POD, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    state.set_render_mode(RenderMode::Thermal);
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            for key in [
                "bench_load",
                "try_stats",
                "gauge_XY",
                "gauge_Z",
                "try_field_toggle",
                "try_physics_readouts",
                "try_top_lever",
            ] {
                assert!(inside(&rt, key, "try_bench_pane"), "{key}: {context}");
            }
            for pane in ["try_bench_pane", "proof_audit_table"] {
                assert_no_overlap(&rt, pane, &context);
            }
            // The bench ends in clear air, and its figures keep a gap between them.
            let rect = |key: &str| rt.presented(key).expect("on screen").0;
            let ([_, top, _, h], [_, y, _, tall]) = (rect("try_bench_pane"), rect("try_top_lever"));
            assert!(top + h - (y + tall) >= 9.5, "{context}");
            let mut columns = ink(&rt, "try_physics_readouts");
            assert_eq!(columns.len(), 15, "five figures: {columns:?}");
            columns.sort_by(|(_, a), (_, b)| (a[1], a[0]).partial_cmp(&(b[1], b[0])).unwrap());
            for pair in columns.windows(2) {
                let ((a, [ax, ay, aw, _]), (b, [bx, by, _, _])) = (&pair[0], &pair[1]);
                assert!(
                    (ay - by).abs() > 1.0 || bx - (ax + aw) >= 5.0,
                    "{a:?} crowds {b:?}: {context}"
                );
            }
            for figure in ["66.6 °C", "682 Hz", "3.66×", "7.6 N", "100.0%"] {
                assert!(
                    says(&rt, "try_physics_readouts", figure),
                    "{figure}: {context}"
                );
            }
            assert!(says(&rt, "try_top_lever", "wall +2.9 SF/mm"), "{context}");
            state = rt.state;
        }
    }

    let mut rt = window(state, (1280.0, 800.0));
    for (key, mode) in [
        ("btn_try_fea_stress", RenderMode::FeaStress),
        ("try_field_thermal", RenderMode::Thermal),
        ("try_field_flow", RenderMode::FlowVelocity),
        ("try_field_modal", RenderMode::ModalMode),
    ] {
        let at = center(&rt, key);
        drag(&mut rt, at, at);
        assert_eq!(rt.state.render_mode(), mode, "{key} colours the model");
        let field = rt
            .state
            .viewport
            .lock()
            .expect("viewport")
            .stress_values
            .clone();
        assert_eq!(
            field.expect("a field to colour by").len(),
            rt.state.mesh.vertices.len(),
            "{key}"
        );
    }
    let at = center(&rt, "try_field_modal");
    drag(&mut rt, at, at);
    assert_eq!(rt.state.render_mode(), RenderMode::Shaded);

    // The word at the top answers for the declared physics too.
    let mut state = rt.state;
    assert_eq!(bench_verdict(&state, 2.0).0, "Within limits");
    state
        .cht_report
        .as_mut()
        .expect("a thermal result")
        .max_soc_c = 91.0;
    assert_eq!(
        bench_verdict(&state, 2.0),
        ("Misses a rule", Severity::Fail)
    );
}

#[test]
fn a_bench_without_heat_or_magnets_does_not_invent_them() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    // Switching to Thermal or Flow on a non-thermal model must NEVER fabricate a fake 6 W heatmap.
    state.set_render_mode(RenderMode::Thermal);
    assert!(state.cht_report.is_none());
    assert!(state.cfd_report.is_none());
    assert!(
        state
            .viewport
            .lock()
            .expect("viewport")
            .stress_values
            .is_none()
    );
    let rt = window(state, (1280.0, 800.0));
    assert!(
        says(
            &rt,
            "mode_legend",
            "No heat source declared — add `heat 10 W on face`"
        ),
        "expected honest no-heat-source legend pill"
    );
    let shown = ink(&rt, "try_physics_readouts");
    for label in ["Thermal", "Magnet"] {
        assert!(!shown.iter().any(|(t, _)| t == label), "{label}: {shown:?}");
    }
    assert!(shown.iter().any(|(t, _)| t == "Modal f₁"));
}

#[test]
fn optimize_reads_out_its_result_and_hands_it_to_the_slicer() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    state.set_render_mode(RenderMode::TopoDensity);
    let summary = state.topo_summary().expect("a result");
    assert!(summary.starts_with('−') && summary.ends_with("% overhang"));
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            let docks = ["try_actions_dock", "topo_readout", "mode_legend"];
            assert_floats_apart(&rt, &docks, &context);
            assert_legend_clears_gizmo(&rt, &context);
            assert!(says(&rt, "topo_readout", &summary), "{context}");
            assert!(says(&rt, "topo_readout", "Apply to Build It"), "{context}");
            assert!(!says(&rt, "status_bar", &summary), "{context}");
            assert!(inside(&rt, "try_physics", "try_bench_pane"), "{context}");
            state = rt.state;
        }
    }

    let mut rt = window(state, (1280.0, 800.0));
    let at = center(&rt, "btn_topo_apply");
    drag(&mut rt, at, at);
    assert!(rt.state.tab == Tab::BuildIt && rt.state.topo_applied);
    assert!(rt.state.fea_reinforce_enabled);
    assert!(!rt.state.slice_options.stress_zones.is_empty());
    assert!(says(&rt, "toolpath_legend", "Reinforced"));
    rt.update(|st, _| st.set_tab(Tab::TryIt));
    rt.frame(0.016);
    assert!(says(&rt, "topo_readout", "Open in Build It"));
    let at = center(&rt, "btn_try_optimize");
    drag(&mut rt, at, at);
    assert_eq!(rt.state.render_mode(), RenderMode::Shaded);
    assert!(gone(&rt, "topo_readout"));
}

#[test]
fn toolpath_fea_reads_out_its_seam_and_lights_one_button() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    state.run_toolpath_fea();
    let summary = state.toolpath_fea_summary().expect("a result");
    assert!(summary.starts_with("Seam SF "));
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{}, {size:?}", theme.label());
            let docks = ["try_actions_dock", "toolpath_readout", "mode_legend"];
            assert_floats_apart(&rt, &docks, &context);
            assert_legend_clears_gizmo(&rt, &context);
            assert!(says(&rt, "toolpath_readout", &summary), "{context}");
            assert!(!says(&rt, "status_bar", &summary), "{context}");
            state = rt.state;
        }
    }

    // `Stress` is the bench's own field: pressing it swaps the colours, not the mode.
    let mut rt = window(state, (1280.0, 800.0));
    let at = center(&rt, "btn_try_fea_stress");
    drag(&mut rt, at, at);
    assert_eq!(rt.state.render_mode(), RenderMode::FeaStress);
    assert!(!rt.state.shows_toolpath_fea());
    assert!(gone(&rt, "toolpath_readout"));
    let at = center(&rt, "btn_try_toolpath_fea");
    for lit in [true, false] {
        drag(&mut rt, at, at);
        assert_eq!(rt.state.shows_toolpath_fea(), lit);
    }
    assert_eq!(rt.state.render_mode(), RenderMode::Shaded);
}

#[test]
fn play_and_pause_fit_the_dock_beside_the_cam_angle() {
    let mut state = AppState::new_with_sample(3, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    for theme in THEMES {
        state.apply_theme(theme);
        for size in BRACKET_DESKS {
            for (playing, word) in [(false, "Play"), (true, "Pause")] {
                state.joint_playing = playing;
                let rt = window(state, size);
                let context = format!("{word}, {}, {size:?}", theme.label());
                assert_floats_apart(&rt, &["try_actions_dock"], &context);
                assert!(says(&rt, "btn_joint_play", word), "{context}");
                assert!(says(&rt, "bench_swing", "Cam angle"), "{context}");
                assert_no_overlap(&rt, "try_bench_pane", &context);
                state = rt.state;
            }
        }
    }
    state.joint_playing = false;
    let mut rt = window(state, (1280.0, 800.0));
    for playing in [true, false] {
        let at = center(&rt, "btn_joint_play");
        drag(&mut rt, at, at);
        assert_eq!(rt.state.joint_playing, playing);
    }
}

#[test]
fn the_solve_card_shows_every_name_and_the_footer_stays_quiet() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_tab(Tab::TryIt);
    state.run_autonomous_solve();
    let summary = state.solve_summary().expect("a result");
    assert_eq!(state.status_toast.as_ref(), Some(&summary));
    every_desk(state, |rt, _, context| {
        // `ink` fails on any text that is cut.
        assert_floats_apart(rt, &["try_actions_dock", "solve_pareto_card"], context);
        let ([_, _, w, h], _) = rt.presented("solve_pareto_card").expect("the card");
        assert!(w <= 284.5 && h <= 215.0, "{w} × {h}: {context}");
        for spec in &rt.state.doc.params {
            assert!(
                says(rt, "solve_params", &spec.name),
                "{}: {context}",
                spec.name
            );
        }
        for words in ["Min SF", "Mass (g)"] {
            assert!(says(rt, "solve_plot", words), "{words}: {context}");
        }
        for (shown, _) in ink(rt, "status_bar") {
            assert!(!shown.contains("Converged"), "{shown:?}: {context}");
        }
    });

    // Elsewhere the footer is the only place that says it.
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.run_autonomous_solve();
    let mut rt = window(state, (1280.0, 800.0));
    assert!(says(&rt, "status_bar", &summary));
    rt.update(|st, _| st.set_tab(Tab::TryIt));
    rt.frame(0.016);
    let at = center(&rt, "btn_solve_dismiss");
    drag(&mut rt, at, at);
    assert!(rt.state.solve_report.is_none() && gone(&rt, "solve_pareto_card"));
}

#[test]
fn a_long_model_keeps_its_solve_card_short() {
    let state = AppState::new_with_sample(0, ThemePreset::Graphite);
    let mut rep =
        multiphysics::run_parametric_solve(&state.doc, state.solve_objective, 4).expect("a report");
    rep.best_param_map = (0..11)
        .map(|i| (format!("rib_fillet_start_{i}"), 1.5))
        .collect();
    rep.initial.params = vec![1.5; 11];
    rep.initial.params[9] = 2.0;
    let mut state = state;
    state.solve_report = Some(rep);
    state.set_tab(Tab::TryIt);
    let rt = window(state, (960.0, 640.0));
    let shown = ink(&rt, "solve_params");
    assert_eq!(shown[0].0, "rib_fillet_start_9", "what moved comes first");
    assert!(shown.iter().any(|(word, _)| word == "+5 more"));
    assert_floats_apart(&rt, &["try_actions_dock", "solve_pareto_card"], "eleven");
}
