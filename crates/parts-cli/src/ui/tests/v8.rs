//! The continuum and aerospace screens on the frontier assemblies: four more lenses, the row they
//! add to the bench, a long parts list, and that a screen on assumed inputs never passes.

use super::super::continuum::{
    bench_status, continuum_keys, flies_in_vacuum, has_contact, has_continuum, has_magnetics,
    supports,
};
use super::super::viewport::lenses;
use super::*;
use crate::theme::contrast_ratio;
use std::path::Path;

/// The smallest window, the default, and a common laptop.
const SIZES: [(f32, f32); 3] = [(960.0, 640.0), (1280.0, 800.0), (1440.0, 900.0)];

const CONTINUUM: [RenderMode; 4] = [
    RenderMode::BuckleWhirl,
    RenderMode::TribologyContact,
    RenderMode::OrbitalRadiation,
    RenderMode::MagneticPlasma,
];

const CUBESAT: &str = "cubesat-3u";
const FAN: &str = "vtol-fan-pod";
const TOKAMAK: &str = "tokamak-sector";
const HIP: &str = "exo-actuator";
const THRUSTER: &str = "ion-thruster";

fn frontier(name: &str) -> AppState {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../samples/frontiers")
        .join(format!("{name}.parts"));
    AppState::from_target(path.to_str(), ThemePreset::Graphite).expect("it opens")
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

fn rect(rt: &Runtime<AppState>, key: &str) -> [f32; 4] {
    rt.presented(key).unwrap_or_else(|| panic!("{key}")).0
}

/// The readout, the key and the docks of one lens, in every theme and at every size.
fn lens_stands_clear(mut state: AppState, mode: RenderMode, figures: &str, note: &str) {
    state.run_v8_overlay(mode);
    assert_eq!(state.preview_error, None, "{mode:?}");
    let readout = lab_readout(&state).expect("a readout");
    assert_eq!(readout.figures, figures);
    assert_eq!(readout.note.as_deref(), Some(note));
    assert_ne!(readout.severity, Some(Severity::Pass), "{mode:?}");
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
        assert!(says(rt, "lab_readout", figures), "{context}");
        assert!(says(rt, "lab_readout", note), "{context}");
        let keys = continuum_keys(&rt.state, &rt.state.palette).expect("a key");
        assert_eq!(keys.last().map(|key| key.0), Some("Not assessed"));
        for (word, ..) in keys {
            assert!(says(rt, "mode_legend", word), "{word}: {context}");
        }
        for pill in ["lab_readout", "mode_legend"] {
            assert!(rect(rt, pill)[3] <= 34.5, "{pill} is one line: {context}");
        }
    });
}

#[test]
fn the_radiation_lens_stands_clear() {
    lens_stands_clear(
        frontier(CUBESAT),
        RenderMode::OrbitalRadiation,
        "−82 to 32 °C in orbit · below the 0 °C limit",
        "Assumed orbit, coating and limits",
    );
}

#[test]
fn the_buckling_lens_stands_clear() {
    lens_stands_clear(
        frontier(FAN),
        RenderMode::BuckleWhirl,
        "Buckling margin 6.22× · Whirl margin 70%",
        "Assumed load, speed and shaft",
    );
}

#[test]
fn the_magnetics_lens_stands_clear() {
    lens_stands_clear(
        frontier(TOKAMAK),
        RenderMode::MagneticPlasma,
        "Peak field 0.035 T · Eddy loss 29 µW",
        "Assumed 1\u{202f}000 A-turns, 12 T limit",
    );
}

#[test]
fn the_tribology_lens_stands_clear() {
    lens_stands_clear(
        frontier(HIP),
        RenderMode::TribologyContact,
        "Bearing life 29\u{202f}200 h · Gear safety 2.53× · Oil film 1.5× roughness",
        "Assumed load, speed, oil and teeth",
    );
}

/// Beside the bench of a small window the key wraps, and still keeps off the axis gizmo.
fn key_fits_beside_the_bench(mode: RenderMode) {
    let mut state = frontier(HIP);
    state.run_v8_overlay(mode);
    state.set_tab(Tab::TryIt);
    every_size(state, |rt, _, context| {
        let context = format!("{mode:?}, {context}");
        assert_floats_apart(rt, &["try_actions_dock", "mode_legend"], &context);
        assert_legend_clears_gizmo(rt, &context);
    });
}

#[test]
fn the_buckling_key_fits_beside_the_bench() {
    key_fits_beside_the_bench(CONTINUUM[0]);
}

#[test]
fn the_tribology_key_fits_beside_the_bench() {
    key_fits_beside_the_bench(CONTINUUM[1]);
}

#[test]
fn the_radiation_key_fits_beside_the_bench() {
    key_fits_beside_the_bench(CONTINUUM[2]);
}

#[test]
fn the_magnetics_key_fits_beside_the_bench() {
    key_fits_beside_the_bench(CONTINUUM[3]);
}

fn menu_fits(mut state: AppState, count: usize) {
    state.lens_menu_open = true;
    assert_eq!(lenses(&state).len(), count);
    every_size(state, |rt, size, context| {
        let [x, y, w, h] = rect(rt, "lens_menu");
        assert!(
            x >= 0.0 && x + w <= size.0 && y + h <= size.1 - 6.0,
            "the menu leaves the window: {context}"
        );
        assert_no_overlap(rt, "lens_menu", context);
        for lens in lenses(&rt.state) {
            assert!(inside(rt, lens.key, "lens_menu"), "{}: {context}", lens.key);
            assert!(says(rt, lens.key, lens.label), "{}: {context}", lens.key);
            assert!(rect(rt, lens.key)[3] >= 20.0, "{}: {context}", lens.key);
        }
    });
}

#[test]
fn the_longest_menus_fit_the_smallest_window() {
    menu_fits(frontier(HIP), 19);
    menu_fits(frontier(THRUSTER), 19);
    // A lens the model gives no reason for still joins the list while it is on.
    let mut state = frontier(FAN);
    state.run_v8_overlay(RenderMode::OrbitalRadiation);
    menu_fits(state, 20);
    // All four, which takes the group names out of the smallest window.
    let mut state = frontier(FAN);
    state.doc.source += "\nradiation { orbit: \"geo\" }\ntribology { lubricant: \"iso_vg32\" }\n";
    menu_fits(state, 21);
}

#[test]
fn the_menu_switches_each_lens_on_and_off() {
    for (name, lit) in [
        (
            CUBESAT,
            [("mode_radiation", "Orbital radiation")].as_slice(),
        ),
        (
            HIP,
            &[
                ("mode_buckle", "Buckling & whirl"),
                ("mode_tribology", "Tribology & wear"),
                ("mode_magneto", "Magnetics & plasma"),
            ],
        ),
    ] {
        let mut rt = window(frontier(name), (960.0, 640.0));
        for (key, label) in lit {
            for on in [true, false] {
                press(&mut rt, "btn_overlay");
                press(&mut rt, key);
                assert_eq!(supports(rt.state.render_mode()), on, "{label}");
                assert_eq!(says(&rt, "btn_overlay", label), on, "{label}");
                assert_eq!(gone(&rt, "lab_readout"), !on, "{label}");
                assert_eq!(gone(&rt, "mode_legend"), !on, "{label}");
            }
        }
    }
}

/// A lens in the menu has an answer, and one that is left out would have had none that matters.
fn offers_what_it_can_answer(mut state: AppState, expected: &[RenderMode], context: &str) {
    let offered: Vec<_> = lenses(&state)
        .into_iter()
        .map(|lens| lens.mode)
        .filter(|mode| supports(*mode))
        .collect();
    assert_eq!(offered, expected, "{context}");
    for mode in CONTINUUM {
        state.run_v8_overlay(mode);
        let shown = state.preview_error.is_none();
        assert!(shown || !offered.contains(&mode), "{context}, {mode:?}");
        // The names the menu goes by are the names the solver goes by.
        if mode == RenderMode::TribologyContact {
            assert_eq!(shown, has_contact(&state), "{context}");
        }
        let readout = lab_readout(&state).expect("it says something");
        assert_ne!(
            readout.severity,
            Some(Severity::Pass),
            "{context}, {mode:?}"
        );
        assert!(!readout.figures.contains(['_', '#']), "{}", readout.figures);
        assert_eq!(
            continuum_keys(&state, &state.palette).is_some(),
            shown,
            "{context}, {mode:?}: a key explains a result"
        );
    }
}

#[test]
fn built_in_samples_offer_only_lenses_that_answer() {
    use RenderMode::{BuckleWhirl, MagneticPlasma, TribologyContact};
    for (sample, expected) in [
        (0, [TribologyContact].as_slice()),
        (1, &[]),
        (2, &[]),
        (3, &[TribologyContact]),
        (4, &[TribologyContact]),
        (POD, &[MagneticPlasma]),
        (ROVER, &[BuckleWhirl, TribologyContact]),
        (QUAD, &[BuckleWhirl, TribologyContact]),
        (EV, &[]),
        (SYNTH, &[]),
    ] {
        let state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        offers_what_it_can_answer(state, expected, &format!("sample {sample}"));
    }
}

#[test]
fn frontiers_offer_only_lenses_that_answer() {
    use RenderMode::{BuckleWhirl, MagneticPlasma, OrbitalRadiation, TribologyContact};
    for (name, expected) in [
        (CUBESAT, [BuckleWhirl, OrbitalRadiation].as_slice()),
        (FAN, &[BuckleWhirl, MagneticPlasma]),
        (HIP, &[BuckleWhirl, TribologyContact, MagneticPlasma]),
        (THRUSTER, &[BuckleWhirl, OrbitalRadiation, MagneticPlasma]),
    ] {
        offers_what_it_can_answer(frontier(name), expected, name);
    }
}

#[test]
fn a_lens_without_a_result_says_why_and_shows_no_key() {
    let mut state = desk(1, (960.0, 640.0), |_| {}).state;
    state.run_v8_overlay(RenderMode::MagneticPlasma);
    let readout = lab_readout(&state).expect("it says why");
    assert_eq!(
        readout.figures,
        "No magnet, coil pack or motor core to assess"
    );
    assert_eq!(readout.severity, Some(Severity::Warn));
    let rt = window(state, (960.0, 640.0));
    assert!(gone(&rt, "mode_legend"), "an empty pill explains nothing");
}

#[test]
fn a_declared_orbit_may_fail_but_never_pass() {
    let screen = |block: &str| {
        let mut state = frontier(CUBESAT);
        state.doc.source += block;
        state.run_v8_overlay(RenderMode::OrbitalRadiation);
        lab_readout(&state).expect("a readout")
    };
    let orbit = "\nradiation { orbit: \"leo_400\", coating: \"white_paint\"";
    let cold = screen(&format!("{orbit}, min_temp_c: 0, max_temp_c: 60 }}\n"));
    assert_eq!(cold.severity, Some(Severity::Fail));
    assert_eq!(cold.note.as_deref(), Some("Screening estimate"));

    let roomy = screen(&format!("{orbit}, min_temp_c: -120, max_temp_c: 90 }}\n"));
    assert_eq!(roomy.severity, None, "a screen has nothing to pass");
    assert_eq!(roomy.figures, "−82 to 32 °C in orbit");

    let ruled = screen(&format!(
        "{orbit}, min_temp_c: -120, max_temp_c: 90 }}\nmust rad_max <= 10 C\n"
    ));
    assert_eq!(ruled.severity, Some(Severity::Fail));
    assert_eq!(ruled.figures, "−82 to 32 °C in orbit · misses a rule");

    let half = screen(&format!("{orbit} }}\n"));
    assert_eq!(
        half.severity,
        Some(Severity::Warn),
        "its limits are assumed"
    );
    assert_eq!(half.note.as_deref(), Some("Assumed limits of 0 and 60 °C"));
}

/// The row stays inside the bench, and the bench above the audit.
fn bench_row_fits(mut state: AppState, facts: &[&str]) {
    state.set_tab(Tab::TryIt);
    let status = bench_status(&state).expect("a row");
    assert_eq!(status.facts, facts);
    assert!(status.assumed);
    assert_ne!(status.severity, Some(Severity::Pass));
    every_size(state, |rt, size, context| {
        for pane in ["try_bench_pane", "proof_audit_table"] {
            assert_no_overlap(rt, pane, context);
        }
        assert!(
            inside(rt, "try_continuum_row", "try_bench_pane"),
            "{context}"
        );
        let [x, _, w, _] = rect(rt, "try_bench_pane");
        let words = ink(rt, "try_continuum_row");
        for (word, [at, _, wide, _]) in &words {
            assert!(
                *at >= x + 9.5 && at + wide <= x + w - 9.5,
                "{word:?} leaves the bench: {context}"
            );
        }
        // A short window moves the caveat from the heading to the figures.
        let caveat = if size.1 > 700.0 {
            assert_eq!(words.len(), 2, "{context}");
            "Continuum & aerospace · assumed inputs"
        } else {
            assert_eq!(words.len(), 1, "{context}");
            "Assumed: "
        };
        assert!(words[0].0.starts_with(caveat), "{words:?}: {context}");
        let line = &words[words.len() - 1].0;
        assert!(line.contains(facts[0]), "{line:?}: {context}");
    });
}

#[test]
fn the_cubesat_bench_shows_orbit_and_vibration() {
    bench_row_fits(
        frontier(CUBESAT),
        &[
            "−82 to 32 °C in orbit",
            "below the 0 °C limit",
            "Vibration 16.7 g RMS",
        ],
    );
}

/// A stress solve that never balanced the load gives no figure, no face and no green.
#[test]
fn a_stress_solve_that_did_not_settle_shows_no_figures() {
    let mut state = frontier(CUBESAT);
    state.set_tab(Tab::TryIt);
    let fea = state.fea_result.as_ref().expect("a stress solve");
    assert!(fea.residual > 0.01, "the CubeSat settles now: pick another");
    let rt = window(state, (1280.0, 800.0));
    assert!(says(&rt, "bench_status", "Not solved"));
    assert!(says(&rt, "try_bench_pane", "FEA did not converge"));
    assert!(says(&rt, "crit_face_tile", "Unknown"));
    for pane in ["try_stats", "safety_gauges"] {
        assert!(says(&rt, pane, "—"), "{pane}");
        assert!(!says(&rt, pane, "MPa") && !says(&rt, pane, "×"), "{pane}");
    }
}

#[test]
fn the_fan_bench_shows_buckling_and_field() {
    bench_row_fits(
        frontier(FAN),
        &[
            "Buckling margin 6.22×",
            "Peak field 1.74 T",
            "core saturates",
            "Whirl margin 70%",
            "Eddy loss 8.2 mW",
        ],
    );
}

#[test]
fn the_tokamak_bench_shows_field_and_plasma() {
    bench_row_fits(
        frontier(TOKAMAK),
        &[
            "Peak field 0.035 T",
            "100% of test ions confined",
            "Eddy loss 29 µW",
        ],
    );
}

#[test]
fn the_bench_row_is_only_for_models_that_ask_for_it() {
    for sample in [1, 2, EV, SYNTH] {
        let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
        assert!(!has_continuum(&state), "sample {sample}");
        assert!(!flies_in_vacuum(&state) && !has_magnetics(&state));
        state.set_tab(Tab::TryIt);
        let rt = window(state, (1280.0, 800.0));
        assert!(gone(&rt, "try_continuum_row"), "sample {sample}");
    }
    // A block in the file is reason enough.
    let mut state = AppState::new_with_sample(1, ThemePreset::Graphite);
    state.doc.source += "\nvibro { profile: \"falcon9\" }\n";
    state.set_tab(Tab::TryIt);
    assert!(!bench_status(&state).expect("a row").assumed);
    let rt = window(state, (1280.0, 800.0));
    assert!(says(&rt, "try_continuum_row", "Continuum & aerospace"));
}

/// A hundred bodies fold into a list that ends above the calibration footer.
fn sidebar_folds(name: &str, parts: usize) {
    let state = frontier(name);
    assert_eq!(state.mesh.parts.len(), parts);
    every_size(state, |rt, size, context| {
        assert_no_overlap(rt, "sidebar_scroll", context);
        for row in ["parts_fold", "check_row_0"] {
            assert!(inside(rt, row, "sidebar_scroll"), "{row}: {context}");
        }
        let [x, y, w, h] = rect(rt, "sidebar_scroll");
        for (word, [at, _, wide, _]) in ink(rt, "sidebar_scroll") {
            assert!(
                at >= x + 7.5 && at + wide <= x + w - 7.5,
                "{word:?} leaves the sidebar: {context}"
            );
        }
        let footer = rect(rt, "calibration_card");
        assert!(y + h <= footer[1] + 0.5, "over the footer: {context}");
        assert!(footer[1] + footer[3] <= size.1, "footer cut: {context}");
    });
}

#[test]
fn the_cubesat_sidebar_folds() {
    sidebar_folds(CUBESAT, 146);
}

#[test]
fn the_fan_sidebar_folds() {
    sidebar_folds(FAN, 68);
}

#[test]
fn the_tokamak_sidebar_folds() {
    sidebar_folds(TOKAMAK, 169);
}

#[test]
fn the_screens_read_in_every_theme() {
    for theme in THEMES {
        let p = theme.resolve();
        for (what, ink, ground) in [
            ("a readout", p.text, p.panel),
            ("its assumption", p.text_muted, p.panel),
            ("a colour key", p.text, p.panel),
            ("the bench row", p.text, p.sidebar),
            ("its heading", p.text_dim, p.sidebar),
        ] {
            let ratio = contrast_ratio(ink, ground);
            assert!(ratio >= 4.5, "{}: {what} is {ratio:.2}:1", theme.label());
        }
    }
}
