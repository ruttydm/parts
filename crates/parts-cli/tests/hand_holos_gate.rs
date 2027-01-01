#![forbid(unsafe_code)]

//! M11 gesture and wire gates. No camera, daemon, network service or model
//! installation required. Environment overrides are scoped to child processes.
use parts_cli::{hand::*, state::AppState};
use parts_view::SectionAxis;
use serde_json::{Value, json};
use std::{
    net::UdpSocket,
    process::Command,
    thread,
    time::{Duration, Instant},
};

fn hand(x: f32, ratio: f32) -> HolosTrackedHand {
    HolosTrackedHand {
        id: 1,
        handedness: HolosHandedness::Right,
        confidence: 0.99,
        palm_width: 0.2,
        palm_center: [x, 0.5, 0.],
        pinch_ratio: ratio,
        ..Default::default()
    }
}
fn frame(hands: Vec<HolosTrackedHand>) -> HolosStateMessage {
    HolosStateMessage {
        kind: "state".into(),
        v: 2,
        hands: HolosHandsSnapshot {
            enabled: true,
            active: true,
            mode: HolosHandsMode::Spatial,
            hands,
            ..Default::default()
        },
        ..Default::default()
    }
}

fn studio() -> AppState {
    let mut s = AppState::new_default();
    assert!(!s.hand_enabled);
    // Recorded observations use the same path without starting a live worker.
    s.hand_enabled = true;
    s
}
fn yaw(s: &AppState) -> f32 {
    s.viewport.lock().unwrap().camera.yaw
}

#[test]
fn one_euro_rejects_jitter_and_tracks_a_ramp() {
    let mut f = OneEuroFilter1D::default();
    let mut ramp = OneEuroFilter3D::default();
    let mut power = [0f32; 2];
    for i in 0..240 {
        let t = i as f64 / 120.;
        let noise = (std::f64::consts::TAU * 15. * t).sin() as f32;
        let y = f.filter(noise, t);
        let x = 300. * t as f32;
        let xyz = ramp.filter([x, -x, 0.], t);
        if i >= 60 {
            power[0] += noise * noise;
            power[1] += y * y;
            assert!((xyz[0] - x).abs() < 4. && (xyz[1] + x).abs() < 4. && xyz[2] == 0.);
        }
    }
    assert!((power[1] / power[0]).sqrt() < 0.4);
}

#[test]
fn clutch_hysteresis_orbit_coast_and_pointer_priority() {
    let mut s = studio();
    let start = yaw(&s);
    let sample = |s: &mut AppState, t, x, r| {
        s.apply_hand_frame(Some(frame(vec![hand(x, r)])), t);
        yaw(s)
    };
    for (t, x, r) in [
        (0., 0.2, 0.4),
        (0.04, 0.4, 0.4),
        (0.049, 0.5, 0.8),
        (0.06, 0.4, 0.45),
        (0.139, 0.6, 0.45),
        (0.14, 0.65, 0.45),
    ] {
        assert_eq!(sample(&mut s, t, x, r), start);
    }
    let mut last = start;
    for i in 1..=6 {
        let current = sample(&mut s, 0.14 + 0.02 * i as f64, 0.65 + 0.01 * i as f32, 0.62);
        assert!(current < last);
        last = current;
    }
    let mut previous = f32::INFINITY;
    for i in 1..=80 {
        let current = sample(&mut s, 0.26 + 0.02 * i as f64, 0.71, 0.75);
        let delta = last - current;
        assert!(delta >= 0. && delta <= previous);
        if i <= 8 {
            assert!(delta > 0.);
        }
        previous = delta;
        last = current;
    }
    assert_eq!(previous, 0.);
    s.notify_pointer_activity(2.);
    for i in 0..75 {
        assert_eq!(
            sample(&mut s, 2. + i as f64 * 0.02, 0.2 + i as f32 * 0.005, 0.3),
            last
        );
    }
    sample(&mut s, 3.5, 0.3, 0.3);
    sample(&mut s, 3.58, 0.35, 0.3);
    assert!(sample(&mut s, 3.6, 0.4, 0.3) < last);
}

#[test]
fn wrist_dial_uses_live_surrogate_preview() {
    let mut s = studio();
    let src = include_str!("../../../samples/bearing-block.parts");
    s.reload_source_str(&format!(
        "{src}\nsurrogate {{ samples: 12, max_ood_radius: 0.95 }}\n"
    ))
    .unwrap();
    s.train_v6_surrogate().unwrap();
    s.hand_focused_param = Some("pitch".into());
    let before = s.param_value("pitch");
    let angle = yaw(&s);
    for (t, roll) in [(0., 0.), (0.08, 0.), (0.1, 5.), (0.12, 12.)] {
        let mut h = hand(0.5, 0.4);
        h.wrist_roll_deg = roll;
        s.apply_hand_frame(Some(frame(vec![h])), t);
    }
    assert_eq!(s.param_value("pitch"), before + 2.);
    assert_eq!(yaw(&s), angle);
    assert!(s.v6_drag_pending());
    assert!(s.v6_surrogate_pred.as_ref().unwrap().latency_us < 1000);
    s.apply_hand_frame(None, 0.13);
    assert_eq!(s.param_value("pitch"), before + 2.);
}

#[test]
fn two_hand_spread_and_palm_sweep_drive_the_viewport() {
    let mut s = studio();
    let distance = s.viewport.lock().unwrap().camera.distance;
    for (t, x, open) in [
        (0., 0.6, false),
        (0.08, 0.6, false),
        (0.12, 0.7, false),
        (0.15, 0.7, true),
        (0.18, 0.8, true),
    ] {
        let mut a = hand(0.3, if open { 1. } else { 0.4 });
        a.open_palm = open;
        let mut b = a.clone();
        b.id = 2;
        b.palm_center[0] = x;
        s.apply_hand_frame(Some(frame(vec![a, b])), t);
    }
    assert!(s.viewport.lock().unwrap().camera.distance < distance);
    assert!(s.explode_amount() > 0.15);
    let mut sweep = |x, t| {
        let mut a = hand(x, 1.);
        a.open_palm = true;
        s.apply_hand_frame(Some(frame(vec![a])), t);
        let vp = s.viewport.lock().unwrap();
        assert_eq!(vp.section_axis, SectionAxis::X);
        vp.section_plane().unwrap()
    };
    assert_ne!(sweep(0.2, 0.2), sweep(0.7, 0.25));
}

#[test]
fn dwell_commits_once_at_half_a_second_and_cancels_on_motion() {
    let mut s = studio();
    s.set_viewport_rect([0., 0., 800., 600.]);
    let xy = (1..10)
        .flat_map(|x| (1..10).map(move |y| [x as f32 / 10., y as f32 / 10.]))
        .find(|&[x, y]| {
            s.pick_at_local(x * 800., y * 600., 800., 600., false);
            s.hovered_face.is_some()
        })
        .unwrap();
    let face = s.hovered_face;
    let mut h = hand(0.5, 1.);
    h.pointing = true;
    h.landmarks[8] = [xy[0], xy[1], 0.];
    let obs = frame(vec![h]);
    for t in [0., 0.2, 0.4, 0.499] {
        s.apply_hand_frame(Some(obs.clone()), t);
        assert_eq!(s.selected_face, None);
    }
    s.apply_hand_frame(Some(obs.clone()), 0.5);
    assert_eq!(s.selected_face, face);
    assert_eq!(s.hand_dwell_progress, 1.);
    s.select_face(None);
    s.apply_hand_frame(Some(obs.clone()), 0.6);
    assert_eq!(s.selected_face, None);
    let mut moved = obs;
    moved.hands.hands[0].landmarks[8][0] += 0.06;
    s.apply_hand_frame(Some(moved), 0.7);
    assert_eq!(s.hand_dwell_progress, 0.);
    s.apply_hand_frame(None, 1.2);
    assert_eq!(s.hand_cursor_norm, None);
}

#[test]
fn parallax_is_relative_bounded_and_only_for_worn_glasses() {
    let mut s = studio();
    let home = yaw(&s);
    let mut state: HolosStateMessage =
        serde_json::from_value(json!({"type":"state","v":1,"connected":true,
        "worn":{"worn":true},"pose":{"relative_deg":{"yaw":80,"pitch":-60}},"future":true}))
        .unwrap();
    assert!(!state.hands.enabled);
    for i in 0..20 {
        s.apply_hand_frame(Some(state.clone()), i as f64 / 60.);
    }
    assert!(((yaw(&s) - home).to_degrees() - 18.).abs() < 0.1);
    state.worn = None;
    s.apply_hand_frame(Some(state.clone()), 0.4);
    assert!((yaw(&s) - home).abs() < 1e-5);
    s.hand_xr_parallax = false;
    state.worn = Some(HolosWornSnapshot { worn: true });
    s.apply_hand_frame(Some(state), 0.5);
    assert!((yaw(&s) - home).abs() < 1e-5);
    s.apply_hand_frame(None, 30.);
    assert!(s.hand_sleeping);
    s.apply_hand_frame(Some(frame(vec![hand(0.5, 1.)])), 30.1);
    assert!(!s.hand_sleeping);
}

#[test]
fn demo_pose_is_offline_and_udp_accepts_injected_landmarks() {
    let mut s = AppState::new_default();
    s.set_hand_demo_pose();
    assert!(s.hand_demo_active && s.hand_enabled);
    assert!(!s.poll_watchers(0.1));
    let demo = &s.hand_snapshot.hands[0];
    assert!(demo.pinched && demo.handedness == HolosHandedness::Right);
    let raw = HolosHandFrame {
        ts_ms: 123,
        hands: vec![HolosTrackedHand {
            landmarks: demo.landmarks,
            ..Default::default()
        }],
    };
    let packet = format!("{}\n", inject_hands(&raw));
    let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
    let address = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap();
    let client = HolosClient::with_udp(address.to_string());
    let start = Instant::now();
    loop {
        assert!(start.elapsed() < Duration::from_secs(3));
        sender.send_to(packet.as_bytes(), address).unwrap();
        thread::sleep(Duration::from_millis(5));
        if let Some(msg) = client.take_latest().latest {
            assert_eq!(msg.ts_ms, 123);
            assert!(msg.hands.hands[0].pinched);
            break;
        }
    }
    s.toggle_hand_control();
    assert!(!s.hand_enabled && s.hand_snapshot.hands.is_empty());
}

#[test]
fn setup_checks_models_without_downloading() {
    let dir = std::env::temp_dir().join(format!("parts-model-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join(PALM_MODEL), b"abc").unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_parts"))
        .args(["hand", "setup", "--json", "--dir"])
        .arg(&dir)
        .output()
        .unwrap();
    assert!(out.status.success());
    let data: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(data["models"][0]["status"], "invalid");
    assert_eq!(data["models"][1]["status"], "missing");
    assert_eq!(data["verified"], false);
    assert!(data["commands"][1].as_str().unwrap().contains(HAND_SHA256));
    assert!(!dir.join(HAND_MODEL).exists());
    std::fs::remove_dir_all(dir).unwrap();
}

#[cfg(unix)]
mod unix {
    use super::*;
    use std::{
        fs,
        io::{BufRead, BufReader, Write},
        os::unix::net::{UnixListener, UnixStream},
        path::{Path, PathBuf},
        process::Stdio,
    };

    struct Runtime(PathBuf);
    impl Runtime {
        fn new(tag: &str) -> Self {
            let path = std::env::temp_dir().join(format!("ph-{}-{tag}", std::process::id()));
            fs::create_dir(&path).unwrap();
            Self(path)
        }
        fn parts(&self) -> Command {
            let mut cmd = Command::new(env!("CARGO_BIN_EXE_parts"));
            cmd.env("HOME", &self.0)
                .env("XDG_RUNTIME_DIR", &self.0)
                .env_remove("PARTS_HOLOS_SOCK");
            cmd
        }
    }
    impl Drop for Runtime {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn accept(server: &UnixListener) -> BufReader<UnixStream> {
        server.set_nonblocking(true).unwrap();
        let start = Instant::now();
        loop {
            if let Ok((stream, _)) = server.accept() {
                stream.set_nonblocking(false).unwrap();
                stream
                    .set_read_timeout(Some(Duration::from_secs(3)))
                    .unwrap();
                return BufReader::new(stream);
            }
            assert!(
                start.elapsed() < Duration::from_secs(5),
                "missing Holos client"
            );
            thread::sleep(Duration::from_millis(2));
        }
    }

    fn line(stream: &mut BufReader<UnixStream>, expected: &str) {
        let mut line = String::new();
        stream.read_line(&mut line).unwrap();
        assert_eq!(line, format!("{expected}\n"));
    }

    const EXPECT_SUBSCRIBE: &str = r#"{"cmd":"subscribe","rate_hz":60,"events_only":false,"topics":["pose","hands","gestures"]}"#;
    const V2: &str = r#"{"type":"state","v":2,"ts_ms":42,"connected":true,"device":{"brand":"XREAL","imu_hz":120,"capabilities":["pose"]},"worn":{"worn":true},"pose":{"relative_deg":{"yaw":12.5}},"hands":{"enabled":true,"active":true,"mode":"spatial","source":"webcam","hands":[{"id":7,"handedness":"right","confidence":0.95}],"gesture":{"kind":"future_gesture"}}}"#;
    #[test]
    fn studio_toggle_polls_before_disk_throttle() {
        // The helper process gets a private environment without unsafe set_var.
        if std::env::var_os("PARTS_TEST_STUDIO_HOLOS").is_some() {
            let mut s = AppState::new_default();
            s.poll_watchers(1.);
            let home = yaw(&s);
            s.toggle_hand_control();
            let start = Instant::now();
            while s.hand_snapshot.hands.is_empty() {
                assert!(start.elapsed() < Duration::from_secs(2));
                s.poll_watchers(1.008);
                thread::sleep(Duration::from_millis(2));
            }
            assert_eq!(s.hand_snapshot.hands[0].id, 7);
            assert!(yaw(&s) > home);
            s.set_hand_control(false);
            assert!(!s.hand_enabled && s.hand_snapshot.hands.is_empty());
            assert!((yaw(&s) - home).abs() < 1e-5);
            return;
        }
        let runtime = Runtime::new("studio");
        let socket = runtime.0.join("holos.sock");
        let listener = UnixListener::bind(&socket).unwrap();
        let server = thread::spawn(move || {
            let mut stream = accept(&listener);
            line(&mut stream, EXPECT_SUBSCRIBE);
            line(&mut stream, SPATIAL);
            writeln!(stream.get_mut(), "{V2}").unwrap();
            line(&mut stream, OFF);
        });
        let result = Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "unix::studio_toggle_polls_before_disk_throttle"])
            .env("PARTS_TEST_STUDIO_HOLOS", "1")
            .env("PARTS_HOLOS_SOCK", socket)
            .output()
            .unwrap();
        assert!(result.status.success(), "{result:?}");
        server.join().unwrap();
    }

    #[test]
    fn spatial_handshake_fragmented_stream_recenter_and_restore() {
        let runtime = Runtime::new("live");
        let path = runtime.0.join("holos.sock");
        let listener = UnixListener::bind(&path).unwrap();
        let client = HolosClient::with_socket(path);
        let mut stream = accept(&listener);
        line(&mut stream, EXPECT_SUBSCRIBE);
        line(
            &mut stream,
            r#"{"cmd":"hands_set","enabled":true,"mode":"spatial"}"#,
        );
        write!(
            stream.get_mut(),
            "garbage\n{{\"type\":\"ack\"}}\n{}",
            &V2[..30]
        )
        .unwrap();
        thread::sleep(Duration::from_millis(35));
        writeln!(stream.get_mut(), "{}", &V2[30..]).unwrap();
        let start = Instant::now();
        let msg = loop {
            if let Some(msg) = client.take_latest().latest {
                break msg;
            }
            assert!(start.elapsed() < Duration::from_secs(3));
            thread::sleep(Duration::from_millis(2));
        };
        assert_eq!(msg.hands.hands[0].id, 7);
        assert_eq!(msg.hands.gesture.kind, HolosGestureKind::None);
        assert!(!msg.hands.models_ready);
        client.recenter();
        line(&mut stream, r#"{"cmd":"recenter"}"#);
        drop(client);
        line(
            &mut stream,
            r#"{"cmd":"hands_set","enabled":false,"mode":"desktop"}"#,
        );
    }

    fn serve_status(listener: &UnixListener, response: &str) {
        let mut stream = accept(listener);
        line(&mut stream, EXPECT_SUBSCRIBE);
        writeln!(stream.get_mut(), "{response}").unwrap();
        let mut extra = String::new();
        assert_eq!(
            stream.read_line(&mut extra).unwrap(),
            0,
            "unexpected mode change {extra}"
        );
    }

    fn status(runtime: &Runtime, verb: &str, path: Option<&Path>) -> Value {
        let mut cmd = runtime.parts();
        if let Some(path) = path {
            cmd.env("PARTS_HOLOS_SOCK", path);
        }
        let out = cmd.args([verb, "status", "--json"]).output().unwrap();
        assert!(out.status.success(), "{out:?}");
        serde_json::from_slice(&out.stdout).unwrap()
    }

    #[test]
    fn discovery_v1_and_v2_cli_and_mcp() {
        let runtime = Runtime::new("cli");
        let dir = &runtime.0;
        let old = dir.join("xreal-sense.sock");
        let new = dir.join("holos.sock");
        let legacy = UnixListener::bind(&old).unwrap();
        let current = UnixListener::bind(&new).unwrap();
        let server = thread::spawn(move || {
            serve_status(&current, V2);
            serve_status(&legacy, r#"{"type":"state","v":1,"connected":true}"#);
            serve_status(&current, V2);
            serve_status(&current, V2);
            serve_status(&current, V2);
            for expected in [SPATIAL, DESKTOP, OFF, RECENTER] {
                line(&mut accept(&current), expected);
            }
            fs::remove_file(current.local_addr().unwrap().as_pathname().unwrap()).unwrap();
            serve_status(&legacy, V2);
        });
        let holos = dir.join(".local/share/holos/models");
        fs::create_dir_all(&holos).unwrap();
        fs::write(holos.join(PALM_MODEL), b"test").unwrap();
        let hand = status(&runtime, "hand", None);
        assert_eq!(hand["socket"], json!(new));
        assert_eq!(hand["hands"]["hands"][0]["id"], 7);
        assert_eq!(hand["models"][0]["path"], json!(holos.join(PALM_MODEL)));
        let v1 = status(&runtime, "hand", Some(&old));
        assert_eq!(v1["v"], 1);
        assert_eq!(v1["hands"]["enabled"], false);
        let xr = status(&runtime, "xr", None);
        assert_eq!(xr["device"]["brand"], "XREAL");
        assert_eq!(xr["pose"]["relative_deg"]["yaw"], 12.5);
        let mut child = runtime
            .parts()
            .arg("mcp")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut input = child.stdin.take().unwrap();
        writeln!(
            input,
            "{}",
            json!({"jsonrpc":"2.0","id":1,"method":"tools/list"})
        )
        .unwrap();
        for (i, name) in ["parts_hand_status", "parts_xr_status"].iter().enumerate() {
            writeln!(input,"{}",json!({"jsonrpc":"2.0","id":i+2,"method":"tools/call","params":{"name":name,"arguments":{}}})).unwrap();
        }
        drop(input);
        let out = child.wait_with_output().unwrap();
        assert!(out.status.success());
        let replies: Vec<Value> = serde_json::Deserializer::from_slice(&out.stdout)
            .into_iter()
            .map(Result::unwrap)
            .collect();
        assert_eq!(replies.len(), 3);
        assert_eq!(replies[0]["result"]["tools"].as_array().unwrap().len(), 53);
        for reply in &replies[1..] {
            assert_eq!(reply["result"]["isError"], false);
            let payload: Value =
                serde_json::from_str(reply["result"]["content"][0]["text"].as_str().unwrap())
                    .unwrap();
            assert_eq!(payload["connected"], true);
            assert_eq!(payload["ts_ms"], 42);
        }
        for args in [
            "hand mode spatial",
            "hand mode desktop",
            "hand mode off",
            "xr recenter",
        ] {
            let out = runtime
                .parts()
                .args(args.split_whitespace())
                .arg("--json")
                .output()
                .unwrap();
            assert!(out.status.success());
            assert_eq!(
                serde_json::from_slice::<Value>(&out.stdout).unwrap()["sent"],
                true
            );
        }
        let start = Instant::now();
        while new.exists() {
            assert!(start.elapsed() < Duration::from_secs(3));
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(status(&runtime, "xr", None)["socket"], json!(old));
        server.join().unwrap();
    }
}
