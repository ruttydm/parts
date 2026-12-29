#![forbid(unsafe_code)]

//! Hand control: off until asked for, and out of the way of everything else once it is on.

use super::super::hand::{arc, caption, place_hands, reticle_box};
use super::super::handle_key;
use super::*;
use crate::hand::{
    HolosDeviceInfo, HolosGestureKind, HolosGestureState, HolosHandedness, HolosHandsSnapshot,
    HolosStateMessage, HolosTrackedHand, extract_tracked_hand_from_landmarks,
};
use crate::theme::contrast_ratio;
use rune::{Key, KeyEvent, Mods};

const WIDE: f32 = 228.0;
const DOCKS: [&str; 3] = ["viewport_toolbar", "hand_ghost", "camera_dock"];

fn demo(sample: usize) -> AppState {
    let mut state = AppState::new_with_sample(sample, ThemePreset::Graphite);
    state.set_hand_demo_pose();
    state
}

/// Hand control as a recorded frame leaves it: switched on, with no live client behind it.
fn tracking(hands: Vec<HolosTrackedHand>, kind: HolosGestureKind) -> HolosStateMessage {
    HolosStateMessage {
        v: 2,
        hands: HolosHandsSnapshot {
            enabled: true,
            active: true,
            models_ready: true,
            hands,
            gesture: HolosGestureState {
                kind,
                active: kind != HolosGestureKind::None,
                cursor: [0.4, 0.5],
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    }
}

fn demo_hand() -> HolosTrackedHand {
    demo(0).hand_snapshot.hands[0].clone()
}

fn moved(by: [f32; 2], scale: f32) -> HolosTrackedHand {
    let joints = demo_hand()
        .landmarks
        .map(|[x, y, z]| [x * scale + by[0], y * scale + by[1], z * scale]);
    extract_tracked_hand_from_landmarks(2, HolosHandedness::Left, 1.0, joints)
}

fn press_key(rt: &mut Runtime<AppState>, key: Key) -> bool {
    let event = KeyEvent {
        key,
        mods: Mods::default(),
    };
    let mut used = false;
    rt.update(|st, tx| used = handle_key(st, &event, tx));
    rt.frame(0.032);
    used
}

fn press(rt: &mut Runtime<AppState>, key: &str) {
    let at = center(rt, key);
    drag(rt, at, at);
    settle(rt);
}

/// Clear of the tray, the axis gizmo and the window, with nothing in the toolbar cut off.
fn assert_ghost_stands_clear(rt: &Runtime<AppState>, docks: &[&str], context: &str) {
    assert_floats_apart(rt, docks, context);
    let rect = |key: &str| {
        let found = rt.presented(key);
        found.unwrap_or_else(|| panic!("{key}: {context}")).0
    };
    let [gx, gy, _, gh] = rect("hand_ghost");
    let [vx, _, _, _] = rect("cad_viewport");
    assert!(
        gy + gh <= rect("params_dock")[1],
        "over the tray: {context}"
    );
    assert!(gx - vx >= 100.0, "over the axis gizmo: {context}");
    let [x, y, w, h] = rect("viewport_toolbar");
    for tool in [
        "toggle_explode",
        "toggle_section",
        "toggle_edges",
        "toggle_grid",
        "toggle_caliper",
        "tool_hand",
    ] {
        let [tx, ty, tw, th] = rect(tool);
        assert!(
            tx >= x && ty >= y && tx + tw <= x + w && ty + th <= y + h,
            "{tool} leaves the toolbar: {context}"
        );
    }
}

/// Switching on starts the real client, and a real daemon would open its camera for it. The test
/// runs again in a child process that can reach neither a daemon nor the shared relay port.
#[test]
fn hand_control_is_off_until_a_person_switches_it_on() {
    const CHILD: &str = "PARTS_TEST_HAND_TOGGLE";
    if std::env::var_os(CHILD).is_none() {
        let name = "ui::tests::hand::hand_control_is_off_until_a_person_switches_it_on";
        let out = std::process::Command::new(std::env::current_exe().expect("this test"))
            .args(["--exact", name])
            .env(CHILD, "1")
            .env("PARTS_HOLOS_SOCK", "/nonexistent/parts-test.sock")
            .env("PARTS_HAND_UDP", "127.0.0.1:0")
            .output()
            .expect("a child process");
        let said = String::from_utf8_lossy(&out.stdout);
        assert!(out.status.success() && said.contains("1 passed"), "{said}");
        return;
    }
    let mut rt = desk(0, (1280.0, 800.0), |_| {});
    assert!(!rt.state.hand_enabled);
    assert!(gone(&rt, "hand_ghost") && gone(&rt, "hand_reticle"));

    assert!(press_key(&mut rt, Key::Text("h".into())));
    assert!(rt.state.hand_enabled);
    assert!(says(
        &rt,
        "hand_caption",
        "Holos offline — run holos daemon"
    ));
    assert!(gone(&rt, "hand_wireframe"), "no hand is made up");
    assert!(press_key(&mut rt, Key::Text("H".into())));
    settle(&mut rt);
    assert!(!rt.state.hand_enabled && gone(&rt, "hand_ghost"));

    press(&mut rt, "tool_hand");
    assert!(rt.state.hand_enabled && !gone(&rt, "hand_ghost"));
    press(&mut rt, "tool_hand");
    assert!(!rt.state.hand_enabled && gone(&rt, "hand_ghost"));
}

#[test]
fn the_ghost_stands_clear_on_every_desk() {
    // Four parameters, then eleven in an open tray that leaves the stage at its shortest.
    for sample in [0, 4] {
        let mut state = demo(sample);
        state.params_expanded = Some(true);
        every_desk(state, |rt, _, context| {
            assert_ghost_stands_clear(rt, &DOCKS, context);
            assert!(rt.presented("hand_wireframe").is_some(), "{context}");
            assert!(
                says(rt, "hand_caption", "Holos · Pinch to orbit"),
                "{context}"
            );
        });
    }
}

#[test]
fn the_ghost_clears_the_colour_key_and_its_readout() {
    let mut state = demo(0);
    // The tallest key there is, and the widest words the caption has.
    state.set_param("pitch", 62.0);
    state.set_render_mode(RenderMode::SpatialDiff);
    state.hand_demo_active = false;
    let docks = [&DOCKS[..], &["mode_legend"]].concat();
    every_desk(state, |rt, size, context| {
        assert_ghost_stands_clear(rt, &docks, context);
        let words = if size.0 >= 1280.0 {
            "Holos offline — run holos daemon"
        } else {
            "Offline — run holos daemon"
        };
        assert!(says(rt, "hand_caption", words), "{context}");
    });

    let mut state = demo(EV);
    state.hand_glasses = Some(HolosDeviceInfo {
        brand: "Rayneo".into(),
        ..Default::default()
    });
    state.run_v6_overlay(RenderMode::BatteryThermal);
    let docks = [&DOCKS[..], &["mode_legend", "lab_readout"]].concat();
    every_desk(state, |rt, _, context| {
        assert_ghost_stands_clear(rt, &docks, context);
        assert!(says(rt, "hand_caption", "RAYNEO"), "{context}");
    });
}

#[test]
fn the_ghost_makes_room_for_the_face_sheet() {
    for sample in [0, 4] {
        let mut state = demo(sample);
        state.params_expanded = Some(true);
        let face = state.sidecar.pins[0].face.clone();
        state.select_face_by_path(&face);
        let docks = [&DOCKS[..], &["selected_face_card"]].concat();
        every_desk(state, |rt, _, context| {
            assert_ghost_stands_clear(rt, &docks, context);
        });
    }
}

#[test]
fn the_caption_reads_in_every_theme() {
    for theme in THEMES {
        let p = theme.resolve();
        // The sheet lets a little of the model through, so it is checked over the extremes.
        for behind in [Color::BLACK, Color::WHITE, p.bg, p.accent] {
            let sheet = blend(behind, p.panel, SOLID_ALPHA);
            for (what, ink) in [("the caption", p.text), ("the glasses", p.text_muted)] {
                let ratio = contrast_ratio(ink, sheet);
                assert!(ratio >= 4.5, "{}: {what} is {ratio:.2}:1", theme.label());
            }
        }
        // A mark rather than words, so 3:1 is what it needs.
        let ring = contrast_ratio(p.accent_ink, p.bg);
        assert!(ring >= 3.0, "{}: the ring is {ring:.2}:1", theme.label());
    }
}

#[test]
fn a_hand_never_leaves_its_box() {
    let size = [176.0, 148.0];
    let edge_on = {
        // The palm collapses to a point while the fingers stay long.
        let mut hand = demo_hand();
        hand.landmarks[9] = hand.landmarks[0];
        hand
    };
    let poses = [
        vec![demo_hand()],
        vec![edge_on],
        vec![moved([-3.0, 2.0], 0.2)],
        vec![demo_hand(), moved([-0.6, 0.0], 1.0)],
        vec![HolosTrackedHand::default()],
    ];
    for hands in poses {
        let placed = place_hands(&hands, size);
        assert_eq!(placed.len(), hands.len());
        for [x, y] in placed.iter().flatten() {
            assert!(
                (9.5..=size[0] - 9.5).contains(x) && (9.5..=size[1] - 9.5).contains(y),
                "[{x}, {y}]"
            );
        }
    }

    // Where the hand is in the picture, and how close, does not change its ghost.
    let [here, there] = [demo_hand(), moved([0.1, -0.2], 0.5)].map(|h| place_hands(&[h], size));
    for (a, b) in here[0].iter().zip(&there[0]) {
        assert!((a[0] - b[0]).abs() < 0.05 && (a[1] - b[1]).abs() < 0.05);
    }
    let joints = here[0];
    let apart = (joints[4][0] - joints[8][0]).hypot(joints[4][1] - joints[8][1]);
    assert!(apart < 4.0, "thumb and index touch: {apart}");
    assert!(joints[12][1] < joints[0][1], "fingers up");
}

#[test]
fn the_caption_says_what_the_hand_does() {
    let said = |hands: Vec<HolosTrackedHand>, kind, focus: Option<&str>| {
        let mut state = AppState::new_with_sample(0, ThemePreset::Graphite);
        state.hand_enabled = true;
        state.hand_focused_param = focus.map(str::to_string);
        // A pinch engages once it has been held for a moment.
        for step in 0..3 {
            let frame = tracking(hands.clone(), kind);
            state.apply_hand_frame(Some(frame), f64::from(step) * 0.05);
        }
        caption(&state, WIDE)
    };
    use HolosGestureKind as Kind;
    let hand = || vec![demo_hand()];
    assert_eq!(said(hand(), Kind::None, None), "Holos · Pinch to orbit");
    assert_eq!(said(hand(), Kind::PalmSweep, None), "Section cut");
    assert_eq!(said(hand(), Kind::TwoHandZoom, None), "Zoom");
    assert_eq!(said(hand(), Kind::TwoHandExplode, None), "Explode");
    assert_eq!(said(hand(), Kind::PointDwell, None), "Hold still to pick");
    let dialing = said(hand(), Kind::WristDial, Some("wall"));
    assert!(dialing.starts_with("Dialing "), "{dialing}");
    // A parameter from another file dials nothing.
    let other = said(hand(), Kind::WristDial, Some("not_here"));
    assert_eq!(other, "Holos · Pinch to orbit");
    assert_eq!(said(Vec::new(), Kind::None, None), "Waiting for hands");

    let mut state = demo(0);
    state.hand_sleeping = true;
    assert_eq!(caption(&state, WIDE), "Sleeping");
    state.hand_sleeping = false;
    state.hand_snapshot.error = Some("no palm model".into());
    assert_eq!(caption(&state, WIDE), "Models missing — parts hand setup");
}

/// Every parameter of every sample is named in the room its caption has.
#[test]
fn a_dialed_parameter_is_named_in_the_room_there_is() {
    for sample in [0, 4, POD, ROVER, QUAD, EV] {
        let mut state = demo(sample);
        state.hand_snapshot.gesture.kind = HolosGestureKind::WristDial;
        for spec in state.doc.params.clone() {
            state.hand_focused_param = Some(spec.name.clone());
            for room in [110.0, 156.0, WIDE] {
                let words = caption(&state, room);
                let wide = super::super::controls::sans_width(&words, META.size);
                assert!(
                    words.starts_with("Dialing ") && wide <= room,
                    "{}: {words:?} takes {wide:.0} of {room}",
                    spec.name
                );
            }
        }
    }
}

#[test]
fn touching_a_parameter_aims_the_wrist_at_it() {
    let mut rt = window(demo(0), (1280.0, 800.0));
    assert!(gone(&rt, "param_dial_mark"));
    let names: Vec<_> = rt.state.doc.params.iter().map(|p| p.name.clone()).collect();
    let aimed = |rt: &Runtime<AppState>| rt.state.hand_focused_param.clone();

    let ([x, y, w, h], _) = rt.presented("param_slider_1").expect("a slider");
    let mid = y + h * 0.5;
    drag(&mut rt, [x + w * 0.5, mid], [x + w * 0.7, mid]);
    assert_eq!(aimed(&rt).as_ref(), Some(&names[1]));
    press(&mut rt, "param_inc_0");
    assert_eq!(aimed(&rt).as_ref(), Some(&names[0]));
    let ([_, _, _, tall], _) = rt.presented("params_dock").expect("the tray");
    assert!(inside(&rt, "param_dial_mark", "params_dock"));

    // Pressing the name aims, and pressing it again lets go, as Escape does.
    press(&mut rt, "param_name_1");
    assert_eq!(aimed(&rt).as_ref(), Some(&names[1]));
    press(&mut rt, "param_name_1");
    assert_eq!(aimed(&rt), None);
    press(&mut rt, "param_name_1");
    assert!(press_key(&mut rt, Key::Escape));
    assert_eq!(aimed(&rt), None);
    settle(&mut rt);
    assert!(gone(&rt, "param_dial_mark"));
    let ([_, _, _, now], _) = rt.presented("params_dock").expect("the tray");
    assert!((now - tall).abs() < 0.5, "the mark moves nothing");

    // Without hand control the tray looks as it always did.
    let rt = desk(0, (1280.0, 800.0), |st| {
        st.hand_focused_param = Some(st.doc.params[0].name.clone());
    });
    assert!(gone(&rt, "param_dial_mark") && gone(&rt, "param_name_0"));
}

#[test]
fn a_dialed_parameter_keeps_its_label_and_value_apart() {
    let mut state = demo(4);
    state.params_expanded = Some(true);
    let names: Vec<_> = state.doc.params.iter().map(|p| p.name.clone()).collect();
    for name in names {
        state.hand_focused_param = Some(name.clone());
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            assert_no_overlap(&rt, "params_dock", &format!("{name}, {size:?}"));
            state = rt.state;
        }
    }
}

#[test]
fn the_mouse_takes_over_from_a_pointing_hand() {
    let mut rt = desk(0, (1280.0, 800.0), |st| st.hand_enabled = true);
    let point = |rt: &mut Runtime<AppState>| {
        rt.update(|st, _| {
            st.hand_cursor_norm = Some([0.5, 0.5]);
            st.hand_dwell_progress = 0.5;
        });
        rt.frame(0.016);
        assert!(!gone(rt, "hand_reticle"));
    };
    point(&mut rt);
    let stage = center(&rt, "cad_viewport");
    drag(&mut rt, stage, [stage[0] + 40.0, stage[1] + 20.0]);
    assert_eq!(rt.state.hand_cursor_norm, None);
    point(&mut rt);
    let at = center(&rt, "param_slider_1");
    drag(&mut rt, at, [at[0] + 20.0, at[1]]);
    assert_eq!(rt.state.hand_cursor_norm, None);
}

#[test]
fn the_wireframe_leaves_the_model_to_the_mouse() {
    let mut rt = window(demo(0), (1280.0, 800.0));
    let before = camera(&rt);
    let ghost = center(&rt, "hand_wireframe");
    drag(&mut rt, ghost, [ghost[0] - 60.0, ghost[1] - 20.0]);
    assert_ne!(camera(&rt), before, "a drag through the ghost orbits");
}

#[test]
fn the_reticle_stays_on_the_stage_and_on_its_point() {
    let mut state = demo(0);
    state.hand_dwell_progress = 0.6;
    for at in [[0.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.5, 0.4], [0.99, 0.02]] {
        state.hand_cursor_norm = Some(at);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let ([vx, vy, vw, vh], _) = rt.presented("cad_viewport").expect("the stage");
            let ([x, y, w, h], _) = rt.presented("hand_reticle").expect("the reticle");
            assert!(
                x >= vx - 0.5 && y >= vy - 0.5 && x + w <= vx + vw + 0.5 && y + h <= vy + vh + 0.5,
                "{at:?} at {size:?}"
            );
            // Its centre is the point that gets picked, right up to the edge.
            let ([left, top, _, _], [px, py]) = reticle_box(at, [vw, vh]).expect("a box");
            assert!((left + px - at[0] * vw).abs() < 0.01 && (top + py - at[1] * vh).abs() < 0.01);
            state = rt.state;
        }
    }
    for off in [[-0.1, 0.5], [0.5, 1.2], [f32::NAN, 0.5]] {
        assert!(reticle_box(off, [800.0, 600.0]).is_none(), "{off:?}");
    }
}

#[test]
fn the_dwell_ring_closes_as_the_finger_holds_still() {
    let end = |share: f32| *arc([0.0, 0.0], 10.0, share).last().expect("a point");
    let near = |[x, y]: [f32; 2], [a, b]: [f32; 2]| (x - a).abs() < 0.01 && (y - b).abs() < 0.01;
    assert!(near(arc([0.0, 0.0], 10.0, 0.25)[0], [0.0, -10.0]));
    assert!(near(end(0.25), [10.0, 0.0]));
    assert!(near(end(0.5), [0.0, 10.0]));
    assert!(near(end(0.75), [-10.0, 0.0]));
    assert_eq!(arc([0.0, 0.0], 10.0, 1.0).len(), 48);
}

#[test]
fn a_live_camera_is_mentioned_on_every_tab() {
    for tab in [Tab::Code, Tab::TryIt, Tab::BuildIt] {
        let mut state = demo(0);
        state.set_tab(tab);
        for size in BRACKET_DESKS {
            let rt = window(state, size);
            let context = format!("{tab:?}, {size:?}");
            assert!(says(&rt, "status_bar", "Hand control on (H)"), "{context}");
            assert_no_overlap(&rt, "status_bar", &context);
            assert!(gone(&rt, "hand_ghost"), "{context}");
            state = rt.state;
        }
    }
}
