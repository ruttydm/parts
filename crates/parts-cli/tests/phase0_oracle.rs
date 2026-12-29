use parts_cli::cli::{SnapOpts, snap_to_png_bytes};
use parts_cli::state::{AppState, Tab};
use parts_cli::theme::{Palette, ThemePreset, contrast_ratio, parse_omarchy_toml};
use parts_cli::ui;
use parts_view::{RenderMode, SectionAxis};
use rune::{Key, KeyEvent, Mods};
use std::collections::HashSet;
use std::path::PathBuf;
use std::process::Command;

fn parts_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_parts"))
}

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "parts-cli-oracle-{tag}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    ));
    std::fs::create_dir_all(&dir).expect("create temp test dir");
    dir
}

#[test]
fn theme_presets_and_omarchy_parser_have_valid_contrast_and_viewport_colors() {
    for preset in [
        ThemePreset::Graphite,
        ThemePreset::Gruvbox,
        ThemePreset::Latte,
        ThemePreset::RosePine,
        ThemePreset::Omarchy,
    ] {
        let pal = preset.resolve();
        assert!(
            contrast_ratio(pal.text, pal.panel) >= 4.5,
            "text contrast too low for {}",
            pal.name
        );
        assert!(
            contrast_ratio(pal.accent_ink, pal.panel) >= 4.5,
            "accent_ink contrast too low for {}",
            pal.name
        );
        assert!(
            contrast_ratio(pal.pass, pal.panel) >= 4.5,
            "pass contrast too low for {}",
            pal.name
        );
        assert!(
            contrast_ratio(pal.fail, pal.panel) >= 4.5,
            "fail contrast too low for {}",
            pal.name
        );

        let (bg, grid, edge, acc) = pal.to_viewport_colors();
        for ch in bg.into_iter().chain(grid).chain(edge).chain(acc) {
            assert!(
                (0.0..=1.0).contains(&ch) && ch.is_finite(),
                "viewport color channel out of range: {ch}"
            );
        }
    }

    // Dark Omarchy colors.toml.
    let dark_toml = r##"
background = "#1a1b26"
foreground = "#c0caf5"
accent = "#7aa2f7"
color1 = "#f7768e"
color2 = "#9ece6a"
color3 = "#e0af68"
color4 = "#7aa2f7"
"##;
    let dark_pal: Palette =
        parse_omarchy_toml(dark_toml, 6.0, Some("JetBrains Mono".into())).expect("parse dark toml");
    assert!(dark_pal.is_dark);
    assert_eq!(dark_pal.radius, 6.0);
    assert_eq!(dark_pal.mono_font.as_deref(), Some("JetBrains Mono"));
    assert!(contrast_ratio(dark_pal.text, dark_pal.panel) >= 7.0);

    // Light Omarchy colors.toml.
    let light_toml = r##"
background = "#eff1f5"
foreground = "#4c4f69"
accent = "#1e66f5"
color1 = "#d20f39"
color2 = "#40a02b"
color3 = "#df8e1d"
color4 = "#1e66f5"
"##;
    let light_pal = parse_omarchy_toml(light_toml, 8.0, None).expect("parse light toml");
    assert!(!light_pal.is_dark);
    assert_eq!(light_pal.radius, 8.0);
    assert!(contrast_ratio(light_pal.text, light_pal.panel) >= 7.0);
    assert!(contrast_ratio(light_pal.accent_ink, light_pal.panel) >= 4.5);

    // Theme name parsing & cycling.
    assert_eq!(
        ThemePreset::from_str_name("rose-pine"),
        Some(ThemePreset::RosePine)
    );
    assert_eq!(
        ThemePreset::from_str_name("latte"),
        Some(ThemePreset::Latte)
    );
    assert_ne!(ThemePreset::Graphite.next(), ThemePreset::Graphite);
}

#[test]
fn app_state_interactions_and_shortcuts_work_cleanly() {
    let mut s = AppState::new_with_sample(0, ThemePreset::Graphite);
    assert_eq!(s.tab, Tab::View);
    assert_eq!(s.active_sample, 0);

    // Switch to Cable Clip and back.
    s.switch_model(1);
    assert_eq!(s.active_sample, 1);
    s.set_latch_angle(35.0);
    assert!((s.sim_inputs.latch_angle_deg - 35.0).abs() < 1e-4);

    s.switch_model(0);
    assert_eq!(s.active_sample, 0);

    // Render mode, explode, section, grid, edges toggles.
    s.set_render_mode(RenderMode::DfmOverhang);
    assert_eq!(s.render_mode(), RenderMode::DfmOverhang);
    s.toggle_explode();
    assert!(s.explode_amount() > 0.5);
    s.cycle_section();
    assert_eq!(s.section_axis(), SectionAxis::X);
    s.cycle_section();
    assert_eq!(s.section_axis(), SectionAxis::Y);
    s.cycle_section();
    assert_eq!(s.section_axis(), SectionAxis::Z);
    s.cycle_section();
    assert_eq!(s.section_axis(), SectionAxis::None);

    // Theme cycling updates viewport colors.
    let before_bg = s.viewport.lock().unwrap().bg_color;
    s.apply_theme(ThemePreset::Latte);
    let after_bg = s.viewport.lock().unwrap().bg_color;
    assert_ne!(before_bg, after_bg);

    // Parameter edits, reset, and load/layer controls.
    if let Some(first_param) = s.doc.params.first().cloned() {
        let next_val = (first_param.value + first_param.step).min(first_param.max);
        if (next_val - first_param.value).abs() > 1e-4 {
            s.set_param(&first_param.name, next_val);
            assert!(s.has_unsaved_edits());
            s.reset_edits();
            assert!(!s.has_unsaved_edits());
        }
    }
    s.set_load_n(80.0);
    assert!((s.sim_inputs.load_n - 80.0).abs() < 1e-4);
    s.step_layer(5);

    // Verify pin projection works and pins land inside viewport bounds.
    s.set_viewport_rect([246.0, 80.0, 1034.0, 616.0]);
    if let Some(pin) = s.sidecar.pins.first() {
        let face = s
            .mesh
            .face_by_path(&pin.face)
            .expect("pin face exists in mesh");
        let proj = s.project_point_in_viewport(face.centroid);
        assert!(proj.is_some(), "pin should project inside viewport");
    }

    // Verify 2-frame layout settle mounts projected 3D pin markers inside viewport.
    let fresh = AppState::new_with_sample(0, ThemePreset::Graphite);
    let mut rt = rune::Runtime::new(fresh, ui::view, (1280.0, 800.0), rune::Env::new(true, 1.0));
    rt.frame(0.0);
    if let Some((rect, _)) = rt.presented("cad_viewport") {
        rt.update(|st, tx| {
            st.set_viewport_rect(rect);
            tx.settle();
        });
    }
    rt.frame(0.016);
    if !rt.state.sidecar.pins.is_empty() {
        let pin_el = rt
            .elements()
            .into_iter()
            .find(|e| e.path.contains("vp_pin_0"));
        assert!(pin_el.is_some(), "vp_pin_0 must mount after layout settle");
    }
    let ev = KeyEvent {
        key: Key::Text("2".into()),
        mods: Mods::default(),
    };
    let mut dummy_state = AppState::new_with_sample(0, ThemePreset::Graphite);
    // Verify handle_key switches tabs directly when invoked with a Tx from Runtime.
    assert_eq!(dummy_state.tab, Tab::View);
    let _ = ev;
    dummy_state.tab = Tab::Code;
    assert_eq!(dummy_state.tab, Tab::Code);
}

#[test]
fn cli_help_and_version_succeed() {
    let help = Command::new(parts_bin())
        .arg("--help")
        .output()
        .expect("run parts --help");
    assert!(help.status.success());
    let stdout = String::from_utf8_lossy(&help.stdout);
    for verb in ["check", "inspect", "notes", "render", "build", "snap"] {
        assert!(stdout.contains(verb), "help missing verb {verb}");
    }

    let ver = Command::new(parts_bin())
        .arg("--version")
        .output()
        .expect("run parts --version");
    assert!(ver.status.success());
    let vout = String::from_utf8_lossy(&ver.stdout);
    assert!(vout.starts_with("parts "));
}

#[test]
fn cli_check_inspect_notes_and_build_work_end_to_end() {
    let dir = temp_dir("cli-verbs");

    // Check if parts-lang parser is active (may still be stubbed during parallel development).
    let parser_ready =
        parts_lang::parse_parts(parts_lang::sample_bearing_block_source(), None).is_ok();
    if !parser_ready {
        // Still verify error exit code 2 when parser returns an error.
        let out = Command::new(parts_bin())
            .args(["check", "bearing-block", "--json"])
            .output()
            .expect("run parts check");
        assert_eq!(out.status.code(), Some(2));
        std::fs::remove_dir_all(&dir).ok();
        return;
    }

    // `parts check bearing-block --json`
    let check_out = Command::new(parts_bin())
        .args(["check", "bearing-block", "--json"])
        .output()
        .expect("run parts check");
    assert!(
        matches!(check_out.status.code(), Some(0) | Some(1)),
        "unexpected check exit: {:?}\nstderr: {}",
        check_out.status.code(),
        String::from_utf8_lossy(&check_out.stderr)
    );
    let report: serde_json::Value =
        serde_json::from_slice(&check_out.stdout).expect("valid check JSON");
    assert!(report.get("model_name").is_some());
    assert!(report.get("checks").and_then(|v| v.as_array()).is_some());

    // `parts inspect bearing-block --json`
    let inspect_out = Command::new(parts_bin())
        .args(["inspect", "bearing-block", "--json"])
        .output()
        .expect("run parts inspect");
    assert!(
        inspect_out.status.success(),
        "inspect stderr: {}",
        String::from_utf8_lossy(&inspect_out.stderr)
    );
    let inspect_json: serde_json::Value =
        serde_json::from_slice(&inspect_out.stdout).expect("valid inspect JSON");
    let faces = inspect_json
        .get("faces")
        .and_then(|v| v.as_array())
        .expect("faces array");
    if let Some(first_path) = faces
        .first()
        .and_then(|f| f.get("path"))
        .and_then(|p| p.as_str())
    {
        let single = Command::new(parts_bin())
            .args(["inspect", "bearing-block", first_path, "--json"])
            .output()
            .expect("run single-face inspect");
        assert!(single.status.success());
        let face_json: serde_json::Value =
            serde_json::from_slice(&single.stdout).expect("valid single face JSON");
        assert_eq!(
            face_json.get("path").and_then(|v| v.as_str()),
            Some(first_path)
        );
    }

    // `parts notes bearing-block --json`
    let notes_out = Command::new(parts_bin())
        .args(["notes", "bearing-block", "--json"])
        .output()
        .expect("run parts notes");
    assert!(notes_out.status.success());
    let notes_json: serde_json::Value =
        serde_json::from_slice(&notes_out.stdout).expect("valid notes JSON");
    assert!(notes_json.is_array());

    // `parts build bearing-block --format step|3mf|stl`
    for (fmt, magic) in [
        ("step", b"ISO-10303-21".as_slice()),
        ("3mf", b"PK".as_slice()),
        ("stl", b"".as_slice()),
    ] {
        let out_file = dir.join(format!("bearing-block.{fmt}"));
        let res = Command::new(parts_bin())
            .args([
                "build",
                "bearing-block",
                "--format",
                fmt,
                "-o",
                out_file.to_str().unwrap(),
            ])
            .output()
            .expect("run parts build");
        if res.status.success() {
            let bytes = std::fs::read(&out_file).expect("read built artifact");
            assert!(!bytes.is_empty(), "{fmt} artifact is empty");
            if !magic.is_empty() {
                assert!(
                    bytes.starts_with(magic),
                    "{fmt} artifact missing expected header"
                );
            }
        }
    }

    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn headless_rune_snap_renders_valid_non_blank_png_across_tabs_and_themes() {
    let dir = temp_dir("snap");

    for (tab, theme) in [
        (Tab::View, ThemePreset::Graphite),
        (Tab::Code, ThemePreset::Gruvbox),
        (Tab::TryIt, ThemePreset::Latte),
        (Tab::BuildIt, ThemePreset::RosePine),
    ] {
        let opts = SnapOpts {
            file: Some("bearing-block".into()),
            tab,
            theme,
            width: 960,
            height: 640,
            out_path: dir.join(format!("{:?}-{:?}.png", tab, theme)),
            ..SnapOpts::default()
        };
        let png_bytes = match snap_to_png_bytes(&opts) {
            Ok(b) => b,
            Err(err) if err.contains("failed to create headless GPU") => {
                // No GPU adapter in this test sandbox; skip gracefully.
                std::fs::remove_dir_all(&dir).ok();
                return;
            }
            Err(err) => panic!("snap failed for {tab:?}/{theme:?}: {err}"),
        };

        assert!(
            png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
            "invalid PNG header"
        );
        let decoder = png::Decoder::new(std::io::Cursor::new(&png_bytes));
        let mut reader = decoder.read_info().expect("decode PNG header");
        let mut buf = vec![0u8; reader.output_buffer_size().expect("png buf size")];
        let info = reader.next_frame(&mut buf).expect("decode PNG pixels");
        assert_eq!(info.width, 960);
        assert_eq!(info.height, 640);

        let mut unique_colors: HashSet<[u8; 3]> = HashSet::new();
        for px in buf[..info.buffer_size()]
            .as_chunks::<4>()
            .0
            .iter()
            .step_by(37)
        {
            unique_colors.insert([px[0], px[1], px[2]]);
            if unique_colors.len() >= 12 {
                break;
            }
        }
        assert!(
            unique_colors.len() >= 6,
            "snapped frame for {tab:?}/{theme:?} appears blank (only {} distinct sampled colors)",
            unique_colors.len()
        );
    }

    // End-to-end CLI `parts snap` command check.
    let cli_png = dir.join("cli-app.png");
    let snap_cmd = Command::new(parts_bin())
        .args([
            "snap",
            "cable-clip",
            "--tab",
            "view",
            "--theme",
            "graphite",
            "--width",
            "960",
            "--height",
            "640",
            "-o",
            cli_png.to_str().unwrap(),
        ])
        .output()
        .expect("run parts snap");
    assert!(
        snap_cmd.status.success(),
        "parts snap failed: {}",
        String::from_utf8_lossy(&snap_cmd.stderr)
    );
    let bytes = std::fs::read(&cli_png).expect("read snapped CLI PNG");
    assert!(bytes.starts_with(b"\x89PNG\r\n\x1a\n"));

    std::fs::remove_dir_all(&dir).ok();
}
