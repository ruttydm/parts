#![forbid(unsafe_code)]

//! Gesture transitions run on fresh observations. Only inertia and expiry
//! timers advance between observations, even on high refresh rate displays.
use super::{filter::*, protocol::*};
use HolosGestureKind as Gesture;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CadHandAction {
    Orbit {
        dyaw: f32,
        dpitch: f32,
    },
    Zoom {
        factor: f32,
    },
    Explode {
        delta: f32,
    },
    SectionCut {
        enabled: bool,
        offset_frac: f32,
    },
    DialParam {
        delta_steps: f32,
    },
    PointHover {
        norm_xy: [f32; 2],
        dwell_progress: f32,
    },
    PointPick {
        norm_xy: [f32; 2],
    },
    GlassesParallax {
        yaw_rad: f32,
        pitch_rad: f32,
    },
}

#[derive(Default, Debug)]
struct Clutch {
    since: Option<f64>,
    engaged: bool,
}

impl Clutch {
    fn update(&mut self, ratio: f32, now: f64) -> bool {
        if ratio >= 0.75 {
            *self = Self::default();
        } else if !self.engaged {
            if ratio <= 0.45 {
                let start = *self.since.get_or_insert(now);
                self.engaged = now - start >= 0.080 - 1e-9;
            } else {
                self.since = None;
            }
        }
        self.engaged
    }
}

#[derive(Debug, Default)]
struct Motion {
    id: Option<u32>,
    clutch: Clutch,
    other: Clutch,
    kind: Gesture,
    center: OneEuroFilter3D,
    previous: [f32; 3],
    roll: f32,
    dial_remainder: f32,
    span: f32,
    dwell: Option<([f32; 2], f64, bool)>,
    inertia: OrbitInertia,
    coasting: bool,
}

#[derive(Debug, Default)]
pub struct HandCadController {
    motion: Motion,
    last_tick: Option<f64>,
    last_frame: Option<f64>,
    last_active: Option<f64>,
    yield_until: f64,
    pub sleeping: bool,
    parallax: [f32; 2],
}

impl HandCadController {
    pub fn notify_pointer_activity(&mut self, now_s: f64) {
        self.yield_until = now_s + 1.5;
        self.motion = Motion::default();
    }

    pub fn gesture(&self) -> HolosGestureKind {
        self.motion.kind
    }

    pub fn update(
        &mut self,
        state: Option<&HolosStateMessage>,
        now: f64,
        focused: bool,
        xr_parallax_enabled: bool,
    ) -> Vec<CadHandAction> {
        let mut out = Vec::new();
        let dt = (now - self.last_tick.replace(now).unwrap_or(now)) as f32;
        let idle = now - *self.last_active.get_or_insert(now);
        let stale = self.last_frame.is_some_and(|t| now - t > 0.3);
        if stale && !self.motion.coasting {
            self.motion = Motion::default();
        }
        if idle >= 30. {
            self.sleeping = true;
        }
        if now < self.yield_until {
            return out;
        }
        let pose = state
            .filter(|s| s.connected && s.worn.is_some_and(|w| w.worn))
            .and_then(|s| s.pose.as_ref());
        if state.is_some() || stale || !xr_parallax_enabled {
            let angles = pose.filter(|_| xr_parallax_enabled).map_or([0.; 2], |p| {
                [p.relative_deg.yaw, p.relative_deg.pitch]
                    .map(|d| (18. * (d / 18.).tanh()).to_radians() as f32)
            });
            if angles != self.parallax {
                self.parallax = angles;
                out.push(CadHandAction::GlassesParallax {
                    yaw_rad: angles[0],
                    pitch_rad: angles[1],
                });
            }
        }
        if let Some(state) = state {
            let sample_dt = (now - self.last_frame.replace(now).unwrap_or(now)) as f32;
            let hands = &state.hands;
            if hands.sleeping || !hands.enabled || !hands.active || hands.error.is_some() {
                self.motion = Motion::default();
                self.sleeping |= hands.sleeping;
            } else {
                if !hands.hands.is_empty() || hands.gesture.active {
                    self.last_active = Some(now);
                    self.sleeping = false;
                }
                if !self.sleeping {
                    self.motion
                        .observe(hands, now, sample_dt, focused, &mut out);
                }
            }
        }
        if self.motion.coasting && dt > 0. {
            if let Some([dyaw, dpitch]) = self.motion.inertia.coast(dt) {
                out.push(CadHandAction::Orbit { dyaw, dpitch });
            } else {
                self.motion.coasting = false;
            }
        }
        out
    }
}

impl Motion {
    fn observe(
        &mut self,
        hands: &HolosHandsSnapshot,
        now: f64,
        dt: f32,
        focused: bool,
        out: &mut Vec<CadHandAction>,
    ) {
        let signal = &hands.gesture;
        let hint = if signal.active {
            signal.kind
        } else {
            Gesture::None
        };
        let primary = hands.hands.first();
        let secondary = hands.hands.get(1);
        if self.id != primary.map(|h| h.id) {
            *self = Self {
                id: primary.map(|h| h.id),
                ..Default::default()
            };
        }
        let pinch = self
            .clutch
            .update(primary.map_or(1., |h| h.pinch_ratio), now);
        let second_pinch = self
            .other
            .update(secondary.map_or(1., |h| h.pinch_ratio), now);
        let pair = primary.zip(secondary);
        let kind = match hint {
            Gesture::TwoHandZoom
            | Gesture::TwoHandExplode
            | Gesture::PalmSweep
            | Gesture::PointDwell => hint,
            Gesture::WristDial if focused => Gesture::WristDial,
            _ if pinch && second_pinch => Gesture::TwoHandZoom,
            _ if pair.is_some_and(|(a, b)| a.open_palm && b.open_palm) => Gesture::TwoHandExplode,
            _ if pinch && focused => Gesture::WristDial,
            _ if pinch => Gesture::PinchDrag,
            _ if primary.is_some_and(|h| h.pointing) => Gesture::PointDwell,
            _ if primary.is_some_and(|h| h.open_palm) => Gesture::PalmSweep,
            _ => Gesture::None,
        };
        let entering = kind != self.kind;
        if entering {
            self.coasting = self.kind == Gesture::PinchDrag && kind == Gesture::None;
            if !self.coasting {
                self.inertia = OrbitInertia::default();
            }
            self.kind = kind;
            self.dwell = None;
            self.dial_remainder = 0.;
            self.center = OneEuroFilter3D::default();
        }
        // Filter in pixel units so beta responds to deliberate fast motion.
        let center = primary.map_or([signal.cursor[0], signal.cursor[1], 0.], |h| h.palm_center);
        let pos = self
            .center
            .filter(center.map(|x| x * 1000.), now)
            .map(|x| x / 1000.);
        match kind {
            Gesture::PinchDrag if !entering => {
                let dyaw = (self.previous[0] - pos[0]) * 4.;
                let dpitch = (pos[1] - self.previous[1]) * 3.;
                self.inertia.record([dyaw, dpitch], dt);
                out.push(CadHandAction::Orbit { dyaw, dpitch });
            }
            Gesture::WristDial => {
                let roll = primary.map_or(0., |h| h.wrist_roll_deg);
                let delta = if hint == Gesture::WristDial && signal.roll_delta_deg != 0. {
                    signal.roll_delta_deg
                } else if entering {
                    0.
                } else {
                    (roll - self.roll + 180.).rem_euclid(360.) - 180.
                };
                self.roll = roll;
                self.dial_remainder += delta / 6.;
                let delta_steps = self.dial_remainder.trunc();
                self.dial_remainder -= delta_steps;
                if delta_steps != 0. {
                    out.push(CadHandAction::DialParam { delta_steps });
                }
            }
            Gesture::TwoHandZoom | Gesture::TwoHandExplode => {
                let span = pair.map(|(a, b)| {
                    let [x, y, _] = a.palm_center;
                    (x - b.palm_center[0]).hypot(y - b.palm_center[1])
                });
                let delta = match span {
                    Some(s) if !entering => s - self.span,
                    _ if hint == kind => signal.delta[0],
                    _ => 0.,
                };
                self.span = span.unwrap_or_default();
                if delta != 0. {
                    if kind == Gesture::TwoHandZoom {
                        out.push(CadHandAction::Zoom {
                            factor: (-2. * delta).exp().clamp(0.5, 2.),
                        });
                    } else {
                        out.push(CadHandAction::Explode { delta: 2. * delta });
                    }
                }
            }
            Gesture::PalmSweep => {
                out.push(CadHandAction::SectionCut {
                    enabled: true,
                    offset_frac: pos[0].clamp(0., 1.),
                });
            }
            Gesture::PointDwell => {
                let xy = primary
                    .map_or(signal.cursor, |h| [h.landmarks[8][0], h.landmarks[8][1]])
                    .map(|x| x.clamp(0., 1.));
                let (anchor, start, picked) = self.dwell.get_or_insert((xy, now, false));
                if (xy[0] - anchor[0]).hypot(xy[1] - anchor[1]) > 0.025 {
                    *anchor = xy;
                    *start = now;
                    *picked = false;
                }
                let progress = (((now - *start) / 0.5) as f32).clamp(0., 1.);
                out.push(CadHandAction::PointHover {
                    norm_xy: xy,
                    dwell_progress: progress,
                });
                if progress >= 1. && !*picked {
                    *picked = true;
                    out.push(CadHandAction::PointPick { norm_xy: xy });
                }
            }
            _ => {}
        }
        self.previous = pos;
    }
}
