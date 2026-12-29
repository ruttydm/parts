#![forbid(unsafe_code)]

//! What the app sees of a hand: a wireframe ghost with one line of words, and the reticle under a
//! pointing finger. There is never a camera picture, and nothing here shows until hand control is
//! switched on.

use super::controls::{divider, floating_solid, sans_width};
use super::viewport::fit_label;
use super::{Frame, META, META_STRONG};
use crate::hand::{HolosGestureKind, HolosTrackedHand};
use crate::state::AppState;
use crate::theme::Palette;
use rune::{Color, El, LineCap, LineJoin, Shape, StrokeStyle, canvas, canvas_with, col, row, text};
use std::f32::consts::{FRAC_PI_2, TAU};

type Joints = [[f32; 2]; 21];

/// MediaPipe's hand: the palm outline, then the thumb and the four fingers from their knuckles.
const PALM: [usize; 5] = [0, 5, 9, 13, 17];
const FINGERS: [&[usize]; 5] = [
    &[0, 1, 2, 3, 4],
    &[5, 6, 7, 8],
    &[9, 10, 11, 12],
    &[13, 14, 15, 16],
    &[17, 18, 19, 20],
];
const THUMB_TIP: usize = 4;
const INDEX_TIP: usize = 8;

/// As wide as the camera dock it stands on.
const GHOST_W: f32 = 176.0;
const GHOST_H: f32 = 148.0;
/// Smaller than this a hand is a scribble, and the words do better alone.
const GHOST_LEAST: f32 = 64.0;
const CAPTION_H: f32 = 26.0;
const CAPTION_PAD: f32 = 10.0;
/// Clears the camera dock: its margin, its height and a gap.
const ABOVE_DOCK: f32 = 14.0 + 34.0 + 8.0;
const GAP: f32 = 6.0;

/// The ghost and its caption, right above the camera dock.
pub(super) fn hand_ghost(s: &AppState, p: &Palette, frame: Frame) -> Option<El> {
    if !s.hand_enabled && !s.hand_demo_active {
        return None;
    }
    let mut ghost = col()
        .key("hand_ghost")
        .pin(None, None, Some(14.0), Some(ABOVE_DOCK))
        .min_w(GHOST_W)
        .gap(GAP)
        .items_center()
        .hover_passes_below()
        .wheel_passes_below();
    let hands = &s.hand_snapshot.hands;
    let tall = ghost_height(s);
    if !hands.is_empty() && !s.hand_sleeping && tall >= GHOST_LEAST {
        let shape = ghost_shape(hands, [GHOST_W, tall], p);
        ghost = ghost.child(
            canvas(shape.view_box(GHOST_W, tall))
                .size(GHOST_W, tall)
                .key("hand_wireframe"),
        );
    }
    Some(ghost.child(caption_pill(s, p, frame)))
}

/// The hand gives way to the toolbar's readouts, or to the face sheet where that is open.
fn ghost_height(s: &AppState) -> f32 {
    const READOUTS: f32 = 110.0;
    const FACE_SHEET: f32 = 260.0;
    let [_, stage] = s.active_viewport_size();
    if stage <= 1.0 {
        return GHOST_H;
    }
    let sheet = s.selected_face.is_some() && !s.caliper_mode;
    let above = if sheet { FACE_SHEET } else { READOUTS };
    (stage - above - ABOVE_DOCK - CAPTION_H - GAP).min(GHOST_H)
}

fn caption_pill(s: &AppState, p: &Palette, frame: Frame) -> El {
    // The colour key grows towards this corner in a narrow window.
    let mut room = if frame.content_w() < 1000.0 {
        GHOST_W
    } else {
        248.0
    } - CAPTION_PAD * 2.0;
    let glasses = s
        .hand_glasses
        .as_ref()
        .map(|dev| dev.brand.trim().to_uppercase())
        .filter(|brand| !brand.is_empty());
    if let Some(brand) = &glasses {
        room -= sans_width(brand, META.size) + 17.0;
    }
    let mut pill = row()
        .key("hand_caption")
        .h(CAPTION_H)
        .px(CAPTION_PAD)
        .gap(8.0)
        .items_center()
        .radius(p.rounded(1.4))
        .help(caption_help(s))
        .child(
            text(caption(s, room))
                .font(META_STRONG)
                .color(p.text)
                .max_w(room.max(40.0))
                .truncate(),
        );
    if let Some(brand) = glasses {
        pill = pill
            .child(divider(p))
            .child(text(brand).font(META).color(p.text_muted));
    }
    floating_solid(pill, p)
}

fn caption_help(s: &AppState) -> String {
    let error = s.hand_snapshot.error.as_deref();
    format!(
        "{}. Only joint positions reach this app, never a picture. H switches it off",
        error.unwrap_or(&s.hand_status_label)
    )
}

/// What the hand is doing, or what is in its way, in the longest words that fit in `room`.
pub(super) fn caption(s: &AppState, room: f32) -> String {
    let fits = |words: &str| sans_width(words, META_STRONG.size) <= room;
    let pick = |options: &[&str]| -> String {
        let found = options.iter().find(|words| fits(words));
        found.or(options.last()).copied().unwrap_or("").to_string()
    };
    if s.hand_offline() {
        return pick(&[
            "Holos offline — run holos daemon",
            "Offline — run holos daemon",
            "Holos offline",
        ]);
    }
    if s.hand_sleeping {
        return "Sleeping".into();
    }
    if s.hand_snapshot.error.is_some() {
        return if s.hand_snapshot.models_ready {
            "Holos reports an error".into()
        } else {
            pick(&["Models missing — parts hand setup", "Models missing"])
        };
    }
    // The parameter a turn of the wrist would change, in as many words as follow `verb`.
    let dial = |verb: &str| {
        let name = s.hand_focused_param.as_ref()?;
        let spec = s.doc.params.iter().find(|spec| &spec.name == name)?;
        let left = room - sans_width(verb, META_STRONG.size);
        let label = lower_first(&fit_label(&spec.label, META_STRONG.size, left));
        [format!("{verb}{label}"), format!("{verb}{}", spec.name)]
            .into_iter()
            .find(|words| fits(words))
            .or_else(|| Some(format!("{}parameter", verb)))
    };
    let orbit = || pick(&["Holos · Pinch to orbit", "Pinch to orbit"]);
    match s.hand_gesture() {
        HolosGestureKind::PinchDrag => orbit(),
        HolosGestureKind::WristDial => dial("Dialing ").unwrap_or_else(orbit),
        HolosGestureKind::TwoHandZoom => "Zoom".into(),
        HolosGestureKind::TwoHandExplode => "Explode".into(),
        HolosGestureKind::PalmSweep => "Section cut".into(),
        HolosGestureKind::PointDwell => "Hold still to pick".into(),
        _ if s.hand_snapshot.active && !s.hand_snapshot.hands.is_empty() => {
            dial("Twist to dial ").unwrap_or_else(orbit)
        }
        // Version 1 of the daemon sends the pose of the glasses and no hands.
        _ if !s.hand_snapshot.active && fits(&s.hand_status_label) => s.hand_status_label.clone(),
        _ => "Waiting for hands".into(),
    }
}

/// `Wall thickness` reads as `wall thickness` in a sentence; `EMI lid` stays as it is.
fn lower_first(label: &str) -> String {
    let mut chars = label.chars();
    match (chars.next(), chars.next()) {
        (Some(first), Some(second)) if second.is_lowercase() => {
            first.to_lowercase().chain(label.chars().skip(1)).collect()
        }
        _ => label.to_string(),
    }
}

/// Fits the hands into a box. One hand is held by its palm, so bending a finger does not make the
/// whole ghost breathe; two keep their distance from each other.
pub(super) fn place_hands(hands: &[HolosTrackedHand], [w, h]: [f32; 2]) -> Vec<Joints> {
    const MARGIN: f32 = 10.0;
    /// How far a hand reaches from its middle knuckle, in palm lengths.
    const REACH: f32 = 1.15;
    let raw: Vec<Joints> = hands
        .iter()
        .take(2)
        .map(|hand| hand.landmarks.map(|[x, y, _]| [x, y]))
        .filter(|joints| joints.iter().flatten().all(|v| v.is_finite()))
        .collect();
    let points = || raw.iter().flatten();
    let span = |axis: usize| {
        points().fold((f32::MAX, f32::MIN), |(lo, hi), at| {
            (lo.min(at[axis]), hi.max(at[axis]))
        })
    };
    let ((x0, x1), (y0, y1)) = (span(0), span(1));
    let (half_w, half_h) = (w * 0.5 - MARGIN, h * 0.5 - MARGIN);
    let whole = (half_w * 2.0 / (x1 - x0).max(1e-4)).min(half_h * 2.0 / (y1 - y0).max(1e-4));
    let (mut center, mut scale) = ([(x0 + x1) * 0.5, (y0 + y1) * 0.5], whole);
    if let [joints] = &raw[..] {
        let ([ax, ay], [bx, by]) = (joints[0], joints[9]);
        let palm = (bx - ax).hypot(by - ay).max(1e-4);
        // A palm seen edge on says little about the size of the hand; then the box decides.
        let steady = half_w.min(half_h) / (palm * REACH);
        if steady < whole {
            scale = steady;
            // Never past the point where a finger would leave the box.
            let keep = |mid: f32, lo: f32, hi: f32, half: f32| {
                let (least, most) = (hi - half / steady, lo + half / steady);
                mid.clamp(least.min(most), most.max(least))
            };
            center = [keep(bx, x0, x1, half_w), keep(by, y0, y1, half_h)];
        }
    }
    raw.iter()
        .map(|joints| {
            joints.map(|[x, y]| {
                [
                    w * 0.5 + (x - center[0]) * scale,
                    h * 0.5 + (y - center[1]) * scale,
                ]
            })
        })
        .collect()
}

fn ghost_shape(hands: &[HolosTrackedHand], size: [f32; 2], p: &Palette) -> Shape {
    let style = || {
        StrokeStyle::new()
            .with_cap(LineCap::Round)
            .with_join(LineJoin::Round)
    };
    // A breath of the stage colour lifts the lines off a model of any colour behind them.
    let halo = p.sidebar.alpha(if p.is_dark { 0.34 } else { 0.46 });
    let mut shape = Shape::new();
    for (joints, hand) in place_hands(hands, size).iter().zip(hands) {
        let line = |ids: &[usize]| ids.iter().map(|&id| joints[id]).collect::<Vec<_>>();
        let ink = p.text.alpha(if hand.pinched { 0.65 } else { 0.22 });
        for (width, ink) in [(4.5, halo), (1.5, ink)] {
            shape = shape.stroke_styled(line(&PALM), true, width, style(), ink);
            for finger in FINGERS {
                shape = shape.stroke_styled(line(finger), false, width, style(), ink);
            }
        }
        let dot_ink = p.text.alpha(if hand.pinched { 0.82 } else { 0.40 });
        for (id, at) in joints.iter().enumerate() {
            let tip = id >= THUMB_TIP && id % 4 == 0;
            shape = dot(shape, *at, if tip { 2.3 } else { 1.7 }, dot_ink);
        }
        if hand.pinched {
            let ([ax, ay], [bx, by]) = (joints[THUMB_TIP], joints[INDEX_TIP]);
            let radius = ((bx - ax).hypot(by - ay) * 0.5 + 5.0).clamp(7.0, 12.0);
            let mid = [(ax + bx) * 0.5, (ay + by) * 0.5];
            shape = shape.stroke_styled(arc(mid, radius, 1.0), true, 1.6, style(), p.accent_ink);
        }
    }
    shape
}

fn dot(shape: Shape, [x, y]: [f32; 2], r: f32, ink: Color) -> Shape {
    shape.rounded_rect([x - r, y - r, r * 2.0, r * 2.0], r, ink)
}

/// Points along a circle, clockwise from twelve o'clock. A whole turn leaves out the last point,
/// which is the first one again.
pub(super) fn arc([x, y]: [f32; 2], radius: f32, share: f32) -> Vec<[f32; 2]> {
    const STEPS: f32 = 48.0;
    let share = share.clamp(0.0, 1.0);
    let steps = (STEPS * share).ceil().max(1.0) as usize;
    let last = if share >= 1.0 { steps - 1 } else { steps };
    (0..=last)
        .map(|step| {
            let turn = TAU * share * step as f32 / steps as f32 - FRAC_PI_2;
            [x + radius * turn.cos(), y + radius * turn.sin()]
        })
        .collect()
}

/// The box a reticle takes on a stage of `size`, and where the finger points inside that box. The
/// box stops at the edge of the stage; the point is never moved, because that is what gets picked.
pub(super) fn reticle_box([nx, ny]: [f32; 2], [w, h]: [f32; 2]) -> Option<([f32; 4], [f32; 2])> {
    const HALF: f32 = 18.0;
    let on_stage = (0.0..=1.0).contains(&nx) && (0.0..=1.0).contains(&ny);
    if !on_stage || w <= 1.0 || h <= 1.0 {
        return None;
    }
    let (x, y) = (nx * w, ny * h);
    let (left, top) = ((x - HALF).max(0.0), (y - HALF).max(0.0));
    let (right, bottom) = ((x + HALF).min(w), (y + HALF).min(h));
    Some(([left, top, right - left, bottom - top], [x - left, y - top]))
}

/// Where the index finger points. The ring closes while it holds still, and then the face is
/// picked.
pub(super) fn dwell_reticle(s: &AppState, p: &Palette) -> Option<El> {
    const RADIUS: f32 = 13.0;
    let ([left, top, w, h], at) = reticle_box(s.hand_cursor_norm?, s.active_viewport_size())?;
    let progress = s.hand_dwell_progress;
    // Dense, because the accent has to stand out on a part of its own colour.
    let (halo, track) = (p.sidebar.alpha(0.66), p.text.alpha(0.50));
    let (point, accent) = (p.text, p.accent_ink);
    Some(
        canvas_with(move |_, _| {
            let style = || StrokeStyle::new().with_cap(LineCap::Round);
            let ring = |shape: Shape, width: f32, ink: Color| {
                shape.stroke_styled(arc(at, RADIUS, 1.0), true, width, style(), ink)
            };
            let mut shape = ring(ring(Shape::new(), 6.0, halo), 1.2, track);
            if progress > 0.0 {
                let whole = progress >= 1.0;
                shape = shape.stroke_styled(arc(at, RADIUS, progress), whole, 2.4, style(), accent);
            }
            dot(dot(shape, at, 3.6, halo), at, 1.8, point)
        })
        .key("hand_reticle")
        .absolute(left, top)
        .size(w, h),
    )
}
