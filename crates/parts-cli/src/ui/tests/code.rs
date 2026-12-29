//! The Code tab: rules answered beside the source, and faces that lead to their lines.

use super::*;

#[test]
fn rules_without_a_check_never_read_as_a_pass() {
    let state = AppState::new_with_sample(0, ThemePreset::Graphite);
    assert_eq!(must_result("must recycle(housing)", &state).severity, None);
    assert_eq!(
        must_result("must watertight(housing)", &state).severity,
        Some(Severity::Pass)
    );
}

#[test]
fn declared_safety_factor_is_read_from_the_rule() {
    assert_eq!(
        parse_safety_factor("must hold 18 N snap on latch.lip, safety_factor: 1.8"),
        Some(1.8)
    );
    assert_eq!(parse_safety_factor("must wall >= 1.6 mm"), None);
}

#[test]
fn a_named_face_leads_to_its_line_and_back() {
    // Short enough that both lists have to scroll.
    let mut rt = desk(2, (1160.0, 520.0), |st| st.tab = Tab::Code);
    let settle = |rt: &mut Runtime<AppState>| {
        for _ in 0..90 {
            rt.frame(0.016);
        }
    };

    let buy = rt.state.doc.bought.iter().find(|b| b.name == "screws");
    let buy = buy.expect("screws are declared").line;
    let at = center(&rt, &format!("code_ln_{}", rt.state.doc.params[0].line));
    drag(&mut rt, at, at);
    settle(&mut rt);
    assert!(rt.state.selected_face.is_some());

    rt.update(|st, tx| {
        st.select_code_line(buy);
        reveal_face_row(st, tx, true);
        reveal_code_line(st, tx, true);
    });
    settle(&mut rt);
    let row = rt
        .state
        .mesh
        .faces
        .iter()
        .position(|f| Some(f.face_id) == rt.state.selected_face);
    let row = format!("face_dir_{}", row.expect("a face answers the buy line"));
    assert!(
        inside(&rt, &row, "face_dir_scroll"),
        "the face row is in view"
    );
    assert!(inside(&rt, &format!("code_ln_{buy}"), "code_scroll"));

    // Clicking a face stays in the Code tab, and leaves the changes list to show its line.
    rt.update(|st, _| st.show_code_diff(true));
    rt.frame(0.016);
    let at = center(&rt, &row);
    drag(&mut rt, at, at);
    settle(&mut rt);
    assert!(rt.state.tab == Tab::Code && !rt.state.code_show_diff);
    let line = rt.state.highlighted_code_line.expect("a defining line");
    assert!(inside(&rt, &format!("code_ln_{line}"), "code_scroll"));
}

#[test]
fn a_changed_number_is_marked_whole() {
    let old = "param pitch  = 54.0 mm  in 32.0..72.0";
    let new = "param pitch  = 52.5 mm  in 32.0..72.0";
    let (was, is) = edited_range(old, new).expect("a small edit");
    assert_eq!((&old[was], &new[is]), ("54.0", "52.5"));
    assert_eq!(edited_range("name = \"Ø\"", "must wall >= 1.6 mm"), None);
}

#[test]
fn the_pods_physics_rules_are_answered_in_the_code() {
    let mut state = AppState::new_with_sample(POD, ThemePreset::Gruvbox);
    // Nothing is solved yet, and unknown never reads as a pass.
    let rule = "must resonate above 180 Hz";
    assert_eq!(must_result(rule, &state).severity, None);

    state.set_tab(Tab::Code);
    let expected = [
        ("must keep pcb_soc.die below 75 C", "66.6 °C"),
        ("must keep pod_housing.wall below 60 C", "31.0 °C"),
        ("must keep warp below 0.25 mm", "0.18 mm"),
        ("must resonate above 180 Hz", "682 Hz"),
        ("must survive drop 1.5 m onto concrete", "3.66×"),
        ("must pull 2.0 N on mag_lid.magnet", "7.6 N"),
        ("must assemble 99.5% across 15..55 C", "100.0%"),
    ];
    for (rule, figure) in expected {
        assert!(state.doc.source.contains(rule), "{rule} is in the sample");
        let result = must_result(rule, &state);
        assert_eq!(result.severity, Some(Severity::Pass), "{rule}");
        assert_eq!(result.evidence, figure, "{rule}");
    }
    for line in state.doc.source.lines().filter(|l| l.starts_with("must ")) {
        assert!(must_result(line, &state).severity.is_some(), "{line}");
    }

    // Limits are the line's own, and what no solver models stays unanswered.
    let judged = |rule: &str| must_result(rule, &state).severity;
    for rule in [
        "must keep pcb_soc.die below 50 C",
        "must keep pod_housing.wall below 30 C",
        "must keep warp below 0.1 mm",
        "must resonate above 900 Hz",
        "must pull 9 N on mag_lid.magnet",
    ] {
        assert_eq!(judged(rule), Some(Severity::Fail), "{rule}");
    }
    for rule in [
        "must keep pod_housing.wall below 340 K",
        "must keep intake_fan.hub below 60 C",
        "must survive drop 3 m onto concrete",
        "must survive drop 1.5 m onto gravel",
        "must pull 2.0 N on mag_lid.top",
        "must assemble 99.5% across -40..85 C",
    ] {
        assert_eq!(judged(rule), None, "{rule}");
    }

    // Tall enough to show every rule at once.
    let rt = window(state, (1280.0, 1200.0));
    let shown = ink(&rt, "code_scroll");
    for (rule, figure) in expected {
        assert!(shown.iter().any(|(t, _)| t == figure), "{rule}: {figure}");
    }
    assert!(!shown.iter().any(|(t, _)| t == "NOT CHECKED"));
    assert_no_overlap(&rt, "code_scroll", "the pod's rules");
}

#[test]
fn physics_declarations_and_units_are_highlighted() {
    let p = ThemePreset::Gruvbox.resolve();
    let keyword = blend(p.text_muted, p.info, 0.45);
    let ink_of = |line: &str, word: &str| {
        let at = line.find(word).expect("the word is on the line") as u32;
        tokenize_parts_line(line, &p)
            .into_iter()
            .find(|span| span.start == at && span.end == at + word.len() as u32)
            .and_then(|span| span.color)
    };
    for (line, word) in [
        ("heat   15 W on pcb_soc.die", "heat"),
        ("fan    4010 on pod_housing.intake, flow: 6.5 cfm", "fan"),
        ("magnet \"N52 6x3\" in mag_lid.magnet", "magnet"),
        ("motor  \"NEMA17-42mm\" on pod_housing.flange", "motor"),
    ] {
        assert_eq!(ink_of(line, word), Some(keyword), "{word}");
    }
    for (line, unit) in [
        ("heat   15 W on pcb_soc.die", "W"),
        ("fan 4010 on pod.intake, flow: 6.5 cfm", "cfm"),
        ("must resonate above 180 Hz", "Hz"),
        ("must keep pcb_soc.die below 75 C", "C"),
        ("motor \"NEMA17\" on pod.flange, torque: 0.45 N*m", "N*m"),
        ("must survive drop 1.5 m onto concrete", "m "),
        ("param fin_count = 6 fins in 3..12", "fins"),
    ] {
        let unit = unit.trim_end();
        let line = line.replace("must survive", "MUST");
        assert_eq!(ink_of(&line, unit), Some(p.text_dim), "{unit} in {line}");
    }
    // The same words as names stay at full strength.
    assert_eq!(ink_of("buy fan = \"sunon/mf40101v1\" x 1", "fan"), None);
    assert_eq!(ink_of("install magnet into lid", "magnet"), None);
    assert_eq!(ink_of("param m = 3 mm", "m "), None);
}

#[test]
fn the_code_tab_says_it_is_read_only() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    state.set_param("bore_d", 22.4);
    for changes in [false, true] {
        state.set_tab(Tab::Code);
        state.show_code_diff(changes);
        for theme in THEMES {
            state.apply_theme(theme);
            for size in BRACKET_DESKS {
                let rt = window(state, size);
                let context = format!("changes {changes}, {}, {size:?}", theme.label());
                let words = "Read-only · edited by your agent";
                assert!(says(&rt, "code_read_only", words), "{context}");
                assert!(!gone(&rt, "code_open_editor"), "{context}");
                state = rt.state;
            }
        }
    }
}
