#![forbid(unsafe_code)]

use super::*;
use crate::theme::ThemePreset;
use parts_geom::Vec3;
use parts_proof::Severity;
use std::process::Command;

#[test]
fn unified_diff_computes_and_parses_single_line_param_edit() {
    let old = parts_lang::sample_bearing_block_source();
    let new = parts_lang::rewrite_param_in_source(old, "pitch", 60.0).unwrap();
    let diff = compute_unified_diff(old, &new, 2);
    assert!(diff.iter().any(|l| l.kind == DiffLineKind::HunkHeader));
    assert_eq!(
        diff.iter()
            .filter(|l| l.kind == DiffLineKind::Removed)
            .count(),
        1
    );
    assert_eq!(
        diff.iter()
            .filter(|l| l.kind == DiffLineKind::Added)
            .count(),
        1
    );

    let raw =
        "@@ -10,3 +10,3 @@\n context\n-param pitch = 54.0 mm\n+param pitch = 60.0 mm\n after\n";
    let parsed = parse_unified_diff(raw);
    assert_eq!(parsed.len(), 5);
    assert_eq!(parsed[0].kind, DiffLineKind::HunkHeader);
    assert_eq!(parsed[2].old_line, Some(11));
    assert_eq!(parsed[3].new_line, Some(11));
}

#[test]
fn bidirectional_face_code_sync_and_third_sample_work() {
    let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
    st.select_face_by_path("housing.seat");
    let line = st
        .highlighted_code_line
        .expect("housing.seat maps to a line");
    assert!(line >= 1);

    // Reverse lookup: clicking the `pitch` param line selects a mount face.
    let pitch_line = st
        .doc
        .params
        .iter()
        .find(|p| p.name == "pitch")
        .unwrap()
        .line;
    st.select_code_line(pitch_line);
    let selected_path = st
        .selected_face
        .and_then(|id| st.mesh.face_by_id(id))
        .map(|f| f.path.clone())
        .unwrap_or_default();
    assert!(
        selected_path.starts_with("housing.mounts"),
        "expected mount face for pitch line, got {selected_path}"
    );

    // Switch to 3rd flagship sample (ESP32 Sensor Enclosure).
    st.switch_model(2);
    assert_eq!(st.active_sample, 2);
    assert!(!st.mesh.vertices.is_empty());
    assert!(st.mesh.watertight);
}

#[test]
fn reload_source_str_preserves_last_good_solid_on_error() {
    let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
    let good_verts = st.mesh.vertices.len();
    assert!(good_verts > 0);
    assert!(st.mesh.watertight);

    let err = st
        .reload_source_str("parts 1\nparam bore_d = 22.2 in 21..23 \"Missing mm\"\n")
        .unwrap_err();
    assert!(err.contains("#UNIT!"), "expected #UNIT! error, got: {err}");
    assert!(st.source_error.is_some());
    assert_eq!(st.mesh.vertices.len(), good_verts);
    assert!(st.mesh.watertight);
}

#[test]
fn changes_view_measures_the_same_diff_as_the_cli() {
    let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
    let kept = st.mesh.clone();
    st.set_param_exact("pitch", 62.0);
    assert!(
        st.changes.is_none(),
        "nothing is measured until it is shown"
    );

    st.set_render_mode(RenderMode::SpatialDiff);
    let cli = parts_geom::compute_spatial_diff(&st.mesh, &kept);
    let tag = |path: &str| st.mesh.face_by_path(path).map(|f| f.diff);
    for path in ["bolt_left.head", "bolt_right.shank", "housing.rib_left"] {
        assert_eq!(tag(path), Some(DiffTag::Shifted), "{path}");
    }
    for face in &cli.diff_mesh.faces {
        assert_eq!(tag(&face.path), Some(face.diff), "{}", face.path);
    }
    let shown = st.viewport.lock().unwrap().mesh.clone();
    assert!(
        Arc::ptr_eq(&shown, &st.mesh),
        "the viewport draws the measured solid"
    );

    let report = st.changes.as_ref().expect("measured");
    assert!((report.iou - cli.volumetric_iou).abs() < 1e-6);
    // Six cylinders move; four of them are bolts.
    assert_eq!((report.bores_shifted, report.bores_resized), (2, 0));
    assert_eq!(report.drifts.len(), 6);

    // Dragging on while the view is open keeps measuring; a resized seat is not a shift.
    st.reset_edits();
    assert!(st.changes.is_none());
    st.set_param_exact("bore_d", 22.6);
    let report = st.changes.as_ref().expect("measured on rebuild");
    assert_eq!((report.bores_shifted, report.bores_resized), (0, 1));
}

#[test]
fn kept_values_and_open_latches_are_not_changes() {
    let clean = |st: &AppState| st.mesh.faces.iter().all(|f| f.diff == DiffTag::Unchanged);

    let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
    st.doc.source_path = None;
    st.set_render_mode(RenderMode::SpatialDiff);
    st.set_param_exact("pitch", 62.0);
    assert!(!clean(&st));
    st.keep_edits();
    assert!(clean(&st), "a kept value is the new baseline");

    let mut st = AppState::new_with_sample(1, ThemePreset::Graphite);
    st.set_render_mode(RenderMode::SpatialDiff);
    st.set_param_exact("width", 20.0);
    let at_rest = st.changes.as_ref().expect("measured").drifts.len();
    st.set_latch_angle(40.0);
    let swung = st.changes.as_ref().expect("measured").drifts.len();
    assert_eq!(swung, at_rest, "the baseline swings with the latch");
}

#[test]
fn every_named_face_leads_to_a_source_line() {
    for sample in 0..3 {
        let st = AppState::new_with_sample(sample, ThemePreset::Graphite);
        for face in &st.mesh.faces {
            assert!(
                st.code_line_for_face(&face.path).is_some(),
                "{} has no source line",
                face.path
            );
        }
    }
    let st = AppState::new_with_sample(2, ThemePreset::Graphite);
    let line = |path: &str| st.code_line_for_face(path);
    assert_eq!(line("body.boss[0]_floor"), line("body.boss[0]"));
    assert_eq!(line("lid.mount[1]_cbore"), line("lid.mount[1]"));
    let screws = st
        .doc
        .bought
        .iter()
        .find(|b| b.name == "screws")
        .map(|b| b.line);
    assert_eq!(line("screw_fl.revolve[2]"), screws);
}

#[test]
fn a_file_without_a_commit_never_reads_as_unchanged() {
    let dir = std::env::temp_dir().join(format!("parts_untracked_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let git = |args: &[&str]| {
        let out = Command::new("git").current_dir(&dir).args(args).output();
        assert!(out.expect("git runs").status.success(), "git {args:?}");
    };
    let file = dir.join("block.parts");
    std::fs::write(&file, parts_lang::sample_bearing_block_source()).unwrap();
    git(&["init", "-q"]);
    git(&[
        "-c",
        "user.name=t",
        "-c",
        "user.email=t@example.invalid",
        "commit",
        "-q",
        "--allow-empty",
        "-m",
        "start",
    ]);

    let mut st =
        AppState::from_target(Some(file.to_str().unwrap()), ThemePreset::Graphite).unwrap();
    assert_eq!(st.code_diff_base, CodeDiffBase::KeptFile);
    git(&["add", "block.parts"]);
    git(&[
        "-c",
        "user.name=t",
        "-c",
        "user.email=t@example.invalid",
        "commit",
        "-q",
        "-m",
        "block",
    ]);
    st.refresh_code_diff();
    assert_eq!(st.code_diff_base, CodeDiffBase::GitHead);
    assert!(st.code_diff_lines.is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn grouped_parts_hide_and_show_together() {
    let mut st = AppState::new_with_sample(2, ThemePreset::Graphite);
    st.toggle_parts_visibility(&[2]);
    st.toggle_parts_visibility(&[2, 3, 4, 5]);
    assert!(
        (2..6).all(|i| st.is_part_hidden(i)),
        "a mixed group hides first"
    );
    st.toggle_parts_visibility(&[2, 3, 4, 5]);
    assert!((0..10).all(|i| !st.is_part_hidden(i)));
}

#[test]
fn build_errors_clear_with_the_next_good_solid_but_source_errors_stay() {
    let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
    let _ = st.reload_source_str("hello");
    st.set_param_exact("pitch", 60.0);
    assert!(
        st.source_error.is_some(),
        "the file on disk is still broken"
    );

    let mut st = AppState::new_with_sample(0, ThemePreset::Graphite);
    st.source_error = Some("#SOLID! wall is thicker than the block".into());
    st.build_failed = true;
    st.set_param_exact("pitch", 60.0);
    assert!(st.source_error.is_none());
}

#[test]
fn the_bench_load_follows_the_file_until_someone_moves_it() {
    let mut state = AppState::new_with_sample(4, ThemePreset::Graphite);
    let source = state.doc.source.clone();
    let heavier = source.replace("must hold 120 N", "must hold 160 N");
    state.reload_source_str(&heavier).expect("valid source");
    assert_eq!(
        (state.sim_inputs.load_n, state.max_load_n()),
        (160.0, 400.0)
    );

    state.set_load_n(90.0);
    state.reload_source_str(&source).expect("valid source");
    assert_eq!(state.sim_inputs.load_n, 90.0);

    // A load past the new end of the slider comes back onto it.
    state.set_load_n(300.0);
    let lighter = source.replace("must hold 120 N", "must hold 20 N");
    state.reload_source_str(&lighter).expect("valid source");
    assert_eq!(state.sim_inputs.load_n, 120.0);
}

#[test]
fn physics_rules_are_read_with_their_units() {
    let read = PhysicsRule::parse;
    assert_eq!(
        read("must keep pcb_soc.die below 75 C"),
        Some(PhysicsRule::Temperature {
            face: "pcb_soc.die".into(),
            max_c: 75.0
        })
    );
    assert_eq!(
        read("must keep warp below 0.25 mm  # after cooling"),
        Some(PhysicsRule::Warp { max_mm: 0.25 })
    );
    assert_eq!(
        read("must survive drop 150 cm"),
        Some(PhysicsRule::Drop { height_m: 1.5 })
    );
    assert_eq!(
        read("must assemble 99.5% across 15..55 C"),
        Some(PhysicsRule::Assembly {
            min_yield_pct: 99.5,
            range: Some("15..55".into())
        })
    );
    for unanswered in [
        "must wall >= 2.0 mm",
        "must keep pcb_soc.die below 348 K",
        "must resonate above 180",
        "must survive drop 40 m onto concrete",
        "must pull 2.0 kg on mag_lid.magnet",
        "must assemble most of the time",
    ] {
        assert_eq!(read(unanswered), None, "{unanswered}");
    }
    assert!(PhysicsRule::covers("must keep pcb_soc.die below 348 K"));
    assert!(!PhysicsRule::covers("must wall >= 2.0 mm"));
}

#[test]
fn physics_results_follow_the_model_and_the_load() {
    let mut state = AppState::new_with_sample(5, ThemePreset::Graphite);
    state.set_tab(Tab::Code);
    let die = PhysicsRule::parse("must keep pcb_soc.die below 75 C").expect("a rule");
    let (severity, cool) = state.judge_rule(&die).expect("solved for the Code tab");
    assert_eq!(severity, Severity::Pass);

    // Less air over fewer, shorter fins: the badge moves with the parameters.
    state.set_param_exact("fan_cfm", 2.0);
    state.set_param_exact("fin_count", 3.0);
    let (severity, hot) = state.judge_rule(&die).expect("solved again");
    assert_ne!(cool, hot);
    assert_ne!(severity, Severity::Pass, "{hot}");

    // Another model never inherits this one's results.
    state.set_tab(Tab::View);
    state.switch_model(0);
    assert!(state.cht_report.is_none() && state.warp_report.is_none());
    assert_eq!(state.judge_rule(&die), None);
}

#[test]
fn v22_caliper_joint_playback_topo_toolpath_and_editor_spec() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);

    // 1. Caliper mode 2-click flow & viewport sync
    state.toggle_caliper_mode();
    assert!(state.caliper_mode);
    let id_l = state
        .mesh
        .face_by_path("housing.mounts[left]")
        .unwrap()
        .face_id;
    let id_r = state
        .mesh
        .face_by_path("housing.mounts[right]")
        .unwrap()
        .face_id;
    state.select_face(Some(id_l));
    assert_eq!(state.caliper_anchor_face, Some(id_l));
    assert!(state.caliper_measurement.is_none());
    state.select_face(Some(id_r));
    let m = state
        .caliper_measurement
        .as_ref()
        .expect("caliper measurement computed on second click");
    assert!((m.primary_mm - 54.0).abs() < 0.05);
    assert!(state.viewport.lock().unwrap().caliper.is_some());
    state.copy_caliper_snippet();
    assert_eq!(state.status_toast.as_deref(), Some("Copied to clipboard"));
    state.poll_watchers(10.0);
    state.poll_watchers(12.0);
    assert!(state.status_toast.is_some(), "long enough to read");
    state.poll_watchers(13.5);
    assert!(
        state.status_toast.is_none(),
        "then the footer is quiet again"
    );
    state.clear_caliper();
    assert!(state.caliper_measurement.is_none());
    assert!(state.viewport.lock().unwrap().caliper.is_none());

    // 2. SIMP TopoDensity + apply to build + toolpath FEA + pre-warp / mouse-ears
    state.run_topo_optimize();
    assert!(state.topo_report.is_some());
    assert_eq!(state.render_mode(), RenderMode::TopoDensity);
    assert!(state.viewport.lock().unwrap().stress_values.is_some());
    state.apply_topo_to_build();
    assert!(state.fea_reinforce_enabled && state.topo_applied);
    // Another load solves the stress again, and leaves the applied load paths alone.
    let centers = |st: &AppState| -> Vec<Vec3> {
        let zones = &st.slice_options.stress_zones;
        zones.iter().map(|z| z.center).collect()
    };
    let applied = centers(&state);
    assert!(!applied.is_empty());
    state.set_load_n(60.0);
    assert_eq!(centers(&state), applied);
    state.toggle_fea_reinforce();
    assert!(!state.topo_applied && state.slice_options.stress_zones.is_empty());

    state.run_toolpath_fea();
    assert!(state.toolpath_fea_report.is_some());
    assert_eq!(state.render_mode(), RenderMode::FeaStress);
    assert!(state.shows_toolpath_fea());
    state.set_render_mode(RenderMode::FeaStress);
    assert!(
        !state.shows_toolpath_fea(),
        "the plain field is another one"
    );
    state.run_toolpath_fea();
    state.set_load_n(35.0);
    assert!(
        state.toolpath_fea_report.is_none(),
        "solved at the old load"
    );

    state.toggle_pre_warp();
    assert!(state.pre_warp_enabled);
    state.toggle_mouse_ears();
    assert!(state.mouse_ears_enabled);

    // 3. Joint playback on geared latch & declarative revolute joint articulation
    state.switch_model(3);
    assert!(state.has_articulated_joint());
    state.toggle_joint_playback();
    assert!(state.joint_playing);
    state.step_joint_playback(0.1);
    assert!(state.sim_inputs.latch_angle_deg > 0.0);

    let decl_src = r#"parts 1
name = "Hinge Demo"
part base {
  solid = box(40 mm, 20 mm, 6 mm)
}
part arm {
  solid = box(30 mm, 12 mm, 4 mm) |> translate(0 mm, 0 mm, 8 mm)
}
assembly hinge_asm {
  place base at (0 mm, 0 mm, 0 mm)
  place arm  at (0 mm, 0 mm, 0 mm)
  joint swing = revolute(base, arm, axis: z, origin: (0 mm, 0 mm, 8 mm), range: 0 deg..90 deg)
}
"#;
    state
        .reload_source_str(decl_src)
        .expect("parse hinged decl");
    assert!(state.has_articulated_joint());
    let before_c = state
        .mesh
        .parts
        .iter()
        .find(|p| p.name == "arm")
        .unwrap()
        .bounds
        .center();
    state.set_latch_angle(90.0);
    let after_c = state
        .mesh
        .parts
        .iter()
        .find(|p| p.name == "arm")
        .unwrap()
        .bounds
        .center();
    // Rotating a 30x12 box 90 deg around Z swaps X and Y extents!
    let before_sz = state
        .mesh
        .parts
        .iter()
        .find(|p| p.name == "arm")
        .unwrap()
        .bounds
        .size();
    assert!(
        (before_sz.y - 30.0).abs() < 0.5 && (before_sz.x - 12.0).abs() < 0.5,
        "expected arm rotated 90 deg around Z, got size {:?} (center {:?} -> {:?})",
        before_sz,
        before_c,
        after_c
    );

    // 4. Editor launch spec formatting
    let p = Path::new("/tmp/bracket.parts");
    assert_eq!(
        editor_launch_spec("code -r", p, Some(42)),
        Some((
            "code".into(),
            vec!["-r".into(), "--goto".into(), "/tmp/bracket.parts:42".into()]
        ))
    );
    assert_eq!(
        editor_launch_spec("nvim", p, Some(17)),
        Some((
            "nvim".into(),
            vec!["+17".into(), "/tmp/bracket.parts".into()]
        ))
    );
}

#[test]
fn agent_review_brief_and_set_command_reflect_pins_checks_caliper_and_sliders() {
    let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
    // No modified params yet -> None
    assert!(state.build_agent_set_command().is_none());
    assert!(state.copy_agent_set_command().is_none());

    // Drag a slider + select a face + measure caliper
    let orig_wall = state.param_value("wall");
    state.set_param("wall", orig_wall + 1.0);
    let set_cmd = state
        .build_agent_set_command()
        .expect("expected parts set command after slider edit");
    assert!(set_cmd.starts_with("parts set "), "got: {set_cmd}");
    assert!(set_cmd.contains("wall="), "got: {set_cmd}");
    assert!(set_cmd.ends_with(" --check"), "got: {set_cmd}");

    let copied_cmd = state.copy_agent_set_command();
    assert_eq!(copied_cmd.as_deref(), Some(set_cmd.as_str()));
    assert!(
        state
            .status_toast
            .as_deref()
            .is_some_and(|t| t.starts_with("Copied")),
        "expected copied toast, got {:?}",
        state.status_toast
    );

    let _ = state.measure_face_paths("housing.mounts[left]", "housing.mounts[right]");
    let brief = state.copy_agent_review_brief();
    assert!(brief.contains("# CAD Review Brief:"), "brief: {brief}");
    assert!(
        brief.contains("housing.seat"),
        "expected open pin in brief: {brief}"
    );
    assert!(
        brief.contains("Active Caliper Measurement"),
        "brief: {brief}"
    );
    assert!(
        brief.contains(&set_cmd),
        "expected previewed parts set command in brief: {brief}"
    );
    assert!(brief.contains("parts review "), "brief: {brief}");
}
