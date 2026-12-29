#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};
use std::path::PathBuf;

pub const SUBSCRIBE: &str =
    r#"{"cmd":"subscribe","rate_hz":60,"events_only":false,"topics":["pose","hands","gestures"]}"#;
pub const SPATIAL: &str = r#"{"cmd":"hands_set","enabled":true,"mode":"spatial"}"#;
pub const DESKTOP: &str = r#"{"cmd":"hands_set","enabled":true,"mode":"desktop"}"#;
pub const OFF: &str = r#"{"cmd":"hands_set","enabled":false,"mode":"desktop"}"#;
pub const RECENTER: &str = r#"{"cmd":"recenter"}"#;

pub const PALM_MODEL: &str = "palm_detection_mediapipe_2023feb.onnx";
pub const PALM_SHA256: &str = "78ff51c38496b7fc8b8ebdb6cc8c1abb02fa6c38427c6848254cdaba57fcce7c";
pub const HAND_MODEL: &str = "handpose_estimation_mediapipe_2023feb.onnx";
pub const HAND_SHA256: &str = "db0898ae717b76b075d9bf563af315b29562e11f8df5027a1ef07b02bef6d81c";

pub fn model_dirs() -> Option<[PathBuf; 2]> {
    let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE"))?;
    let share = PathBuf::from(home).join(".local/share");
    Some([share.join("holos/models"), share.join("parts/models")])
}

pub fn discover_holos_socket() -> Option<PathBuf> {
    if let Some(path) = std::env::var_os("PARTS_HOLOS_SOCK").filter(|p| !p.is_empty()) {
        return Some(path.into());
    }
    let dir = PathBuf::from(std::env::var_os("XDG_RUNTIME_DIR").filter(|p| !p.is_empty())?);
    ["holos.sock", "xreal-sense.sock"]
        .map(|name| dir.join(name))
        .into_iter()
        .find(|p| p.exists())
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosDeviceInfo {
    pub brand: String,
    pub transport: String,
    pub product: String,
    pub driver: String,
    pub imu_hz: f32,
    pub capabilities: serde_json::Value,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosWornSnapshot {
    pub worn: bool,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosEuler {
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosPoseSnapshot {
    pub quat: [f64; 4],
    pub euler_deg: HolosEuler,
    pub relative_deg: HolosEuler,
    pub gyro_rad_s: [f64; 3],
    pub accel_m_s2: [f64; 3],
    pub temperature_c: f32,
    pub calibrated: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HolosHandsMode {
    #[default]
    Desktop,
    Spatial,
    #[serde(other)]
    Passthrough,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HolosHandedness {
    Left,
    Right,
    #[default]
    #[serde(other)]
    Unknown,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HolosGestureKind {
    PinchDrag,
    WristDial,
    TwoHandZoom,
    TwoHandExplode,
    PalmSweep,
    PointDwell,
    SwipeLeft,
    SwipeRight,
    SwipeUp,
    SwipeDown,
    OpenPalmHold,
    #[default]
    #[serde(other)]
    None,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosTrackedHand {
    pub id: u32,
    pub handedness: HolosHandedness,
    pub confidence: f32,
    pub landmarks: [[f32; 3]; 21],
    pub palm_center: [f32; 3],
    pub palm_width: f32,
    pub palm_normal: [f32; 3],
    pub wrist_roll_deg: f32,
    pub pinch_ratio: f32,
    pub pinched: bool,
    pub open_palm: bool,
    pub pointing: bool,
    pub velocity: [f32; 3],
}

impl Default for HolosTrackedHand {
    fn default() -> Self {
        Self {
            id: 0,
            handedness: Default::default(),
            confidence: 0.,
            landmarks: [[0.; 3]; 21],
            palm_center: [0.; 3],
            palm_width: 0.,
            palm_normal: [0.; 3],
            wrist_roll_deg: 0.,
            pinch_ratio: 1.,
            pinched: false,
            open_palm: false,
            pointing: false,
            velocity: [0.; 3],
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosGestureState {
    pub kind: HolosGestureKind,
    pub active: bool,
    pub delta: [f32; 3],
    pub roll_delta_deg: f32,
    pub cursor: [f32; 2],
    pub dwell_progress: f32,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosHandsSnapshot {
    pub enabled: bool,
    pub active: bool,
    pub mode: HolosHandsMode,
    pub source: String,
    pub fps: f32,
    pub sleeping: bool,
    pub models_ready: bool,
    pub error: Option<String>,
    pub hands: Vec<HolosTrackedHand>,
    pub gesture: HolosGestureState,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosStateMessage {
    #[serde(rename = "type")]
    pub kind: String,
    pub v: u32,
    pub ts_ms: u64,
    pub connected: bool,
    pub device: Option<HolosDeviceInfo>,
    pub worn: Option<HolosWornSnapshot>,
    pub pose: Option<HolosPoseSnapshot>,
    pub hands: HolosHandsSnapshot,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct HolosHandFrame {
    pub ts_ms: u64,
    pub hands: Vec<HolosTrackedHand>,
}

pub fn inject_hands(frame: &HolosHandFrame) -> String {
    serde_json::json!({"cmd":"inject_hands","frame":frame}).to_string()
}

pub(super) fn decode_state(line: &[u8]) -> Option<HolosStateMessage> {
    if let Ok(mut state) = serde_json::from_slice::<HolosStateMessage>(line)
        && state.kind == "state"
    {
        for hand in &mut state.hands.hands {
            derive_missing_geometry(hand);
        }
        return Some(state);
    }
    // UDP relays can forward the daemon's inject_hands command or just its frame.
    let value: serde_json::Value = serde_json::from_slice(line).ok()?;
    let frame = if value["cmd"] == "inject_hands" {
        &value["frame"]
    } else {
        &value
    };
    if !frame["hands"].is_array() {
        return None;
    }
    let mut raw = HolosHandFrame::deserialize(frame).ok()?;
    for hand in &mut raw.hands {
        derive_missing_geometry(hand);
    }
    Some(HolosStateMessage {
        kind: "state".into(),
        v: 2,
        ts_ms: raw.ts_ms,
        hands: HolosHandsSnapshot {
            enabled: true,
            active: true,
            mode: HolosHandsMode::Spatial,
            source: "external".into(),
            hands: raw.hands,
            ..Default::default()
        },
        ..Default::default()
    })
}

fn derive_missing_geometry(hand: &mut HolosTrackedHand) {
    if hand.palm_width <= 0. && hand.landmarks[0] != hand.landmarks[9] {
        let velocity = hand.velocity;
        *hand = super::filter::extract_tracked_hand_from_landmarks(
            hand.id,
            hand.handedness,
            hand.confidence,
            hand.landmarks,
        );
        hand.velocity = velocity;
    }
}
