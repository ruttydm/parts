#![forbid(unsafe_code)]

use super::AppState;
use crate::hand::*;
use parts_view::SectionAxis;

impl AppState {
    pub fn toggle_hand_control(&mut self) {
        self.set_hand_control(!self.hand_enabled);
    }

    pub fn set_hand_control(&mut self, enabled: bool) {
        if self.hand_enabled == enabled && !self.hand_demo_active {
            return;
        }
        self.hand_client = None;
        self.hand_controller = HandCadController::default();
        self.apply_parallax([0.; 2]);
        self.clear_hand_cursor();
        self.hand_last_frame = None;
        self.hand_demo_active = false;
        self.hand_enabled = enabled;
        self.hand_snapshot = HolosHandsSnapshot::default();
        self.hand_glasses = None;
        self.hand_sleeping = false;
        if enabled {
            self.hand_client = Some(HolosClient::start());
            self.hand_status_label = "Waiting for Holos".into();
        } else {
            self.hand_status_label = "Hands off".into();
        }
    }

    pub fn notify_pointer_activity(&mut self, now_secs: f64) {
        if self.hand_enabled && !self.hand_demo_active {
            self.hand_controller.notify_pointer_activity(now_secs);
            self.clear_hand_cursor();
        }
    }

    /// Switched on, but no daemon or relay has sent a frame lately.
    pub fn hand_offline(&self) -> bool {
        self.hand_enabled && !self.hand_demo_active && self.hand_last_frame.is_none()
    }

    /// The gesture being acted on, which is not always the one the daemon hints at.
    pub fn hand_gesture(&self) -> HolosGestureKind {
        if self.hand_demo_active {
            self.hand_snapshot.gesture.kind
        } else {
            self.hand_controller.gesture()
        }
    }

    fn clear_hand_cursor(&mut self) {
        if self.hand_cursor_norm.take().is_some() {
            self.set_hovered_face(None);
        }
        self.hand_dwell_progress = 0.;
    }

    pub fn poll_hand_input(&mut self, now_secs: f64) -> bool {
        self.hand_poll_secs = now_secs;
        if !self.hand_enabled || self.hand_demo_active {
            return false;
        }
        let Some(client) = &self.hand_client else {
            return false;
        };
        let mailbox = client.take_latest();
        let mut changed = self.apply_hand_frame(mailbox.latest, now_secs);
        if let Some(error) = mailbox.error
            && self.hand_status_label != error
        {
            self.hand_status_label = error;
            changed = true;
        }
        changed
    }

    /// Accept a recorded observation or advance just the local display clock.
    pub fn apply_hand_frame(&mut self, frame: Option<HolosStateMessage>, now_secs: f64) -> bool {
        if !self.hand_enabled || self.hand_demo_active {
            return false;
        }
        let focused = self
            .hand_focused_param
            .as_ref()
            .is_some_and(|name| self.doc.params.iter().any(|p| &p.name == name));
        let actions =
            self.hand_controller
                .update(frame.as_ref(), now_secs, focused, self.hand_xr_parallax);
        let mut changed =
            !actions.is_empty() || self.hand_sleeping != self.hand_controller.sleeping;
        self.hand_sleeping = self.hand_controller.sleeping;
        if let Some(msg) = frame {
            self.hand_last_frame = Some(now_secs);
            self.hand_glasses = msg.device.filter(|_| msg.connected);
            self.hand_snapshot = msg.hands;
            self.hand_status_label = if let Some(error) = &self.hand_snapshot.error {
                error.clone()
            } else if self.hand_sleeping {
                "Hands asleep".into()
            } else if self.hand_snapshot.active {
                "Tracking".into()
            } else if msg.v == 1 {
                "Holos v1 · pose only".into()
            } else {
                "Waiting for hands".into()
            };
            changed = true;
        } else if self.hand_last_frame.is_some_and(|t| now_secs - t > 0.3) {
            self.hand_last_frame = None;
            self.hand_snapshot = HolosHandsSnapshot::default();
            self.hand_glasses = None;
            self.hand_status_label = "Waiting for Holos".into();
            changed = true;
        } else if self.hand_sleeping && changed {
            self.hand_status_label = "Hands asleep".into();
        }
        if self.hand_controller.gesture() != HolosGestureKind::PointDwell {
            self.clear_hand_cursor();
        }
        for action in actions {
            self.apply_hand_action(action);
        }
        changed
    }

    fn apply_hand_action(&mut self, action: CadHandAction) {
        use CadHandAction::*;
        match action {
            Orbit { dyaw, dpitch } => self.orbit_radians(dyaw, dpitch),
            Zoom { factor } => self.zoom_viewport(factor),
            Explode { delta } => {
                if let Ok(mut vp) = self.viewport.lock() {
                    vp.explode = (vp.explode + delta).clamp(0., 1.);
                    vp.dirty = true;
                }
            }
            SectionCut {
                enabled,
                offset_frac,
            } => {
                if let Ok(mut vp) = self.viewport.lock() {
                    if !enabled {
                        vp.section_axis = SectionAxis::None;
                    } else if vp.section_axis == SectionAxis::None {
                        vp.section_axis = SectionAxis::X;
                    }
                    vp.section_frac = offset_frac;
                    vp.dirty = true;
                }
            }
            DialParam { delta_steps } => {
                if let Some(name) = self.hand_focused_param.clone() {
                    self.step_param(&name, delta_steps);
                }
            }
            PointHover {
                norm_xy,
                dwell_progress,
            } => {
                self.hand_cursor_norm = Some(norm_xy);
                self.hand_dwell_progress = dwell_progress;
                self.pick_hand_at(norm_xy, false);
            }
            PointPick { norm_xy } => self.pick_hand_at(norm_xy, true),
            GlassesParallax { yaw_rad, pitch_rad } => self.apply_parallax([yaw_rad, pitch_rad]),
        }
    }

    fn pick_hand_at(&mut self, [x, y]: [f32; 2], commit: bool) {
        let [w, h] = self.active_viewport_size();
        self.pick_at_local(x * w, y * h, w, h, commit);
    }

    fn orbit_radians(&mut self, dyaw: f32, dpitch: f32) {
        if let Ok(mut vp) = self.viewport.lock() {
            vp.camera.yaw += dyaw;
            vp.camera.pitch = (vp.camera.pitch + dpitch).clamp(-1.48, 1.48);
            vp.dirty = true;
        }
    }

    fn apply_parallax(&mut self, angles: [f32; 2]) {
        if self.hand_parallax != angles
            && let Ok(mut vp) = self.viewport.lock()
        {
            // Remember only the offset that fit at the pitch limit. Removing
            // the glasses must restore the exact pre-parallax elevation.
            let base_pitch = vp.camera.pitch - self.hand_parallax[1];
            vp.camera.yaw += angles[0] - self.hand_parallax[0];
            vp.camera.pitch = (base_pitch + angles[1]).clamp(-1.48, 1.48);
            self.hand_parallax = [angles[0], vp.camera.pitch - base_pitch];
            vp.dirty = true;
        }
    }

    /// A fixed right hand, normalized to the viewport, with thumb and index
    /// touching and the three remaining fingers gently extended.
    pub fn set_hand_demo_pose(&mut self) {
        self.set_hand_control(false);
        let landmarks = [
            [0.78, 0.82, 0.],
            [0.73, 0.77, -0.01],
            [0.69, 0.71, -0.03],
            [0.66, 0.65, -0.05],
            [0.65, 0.59, -0.07],
            [0.71, 0.63, -0.02],
            [0.68, 0.55, -0.04],
            [0.65, 0.55, -0.06],
            [0.65, 0.585, -0.07],
            [0.76, 0.60, 0.],
            [0.75, 0.50, -0.01],
            [0.74, 0.44, -0.02],
            [0.73, 0.39, -0.04],
            [0.80, 0.61, 0.],
            [0.81, 0.52, -0.01],
            [0.81, 0.46, -0.02],
            [0.81, 0.42, -0.04],
            [0.84, 0.64, 0.],
            [0.87, 0.57, -0.01],
            [0.88, 0.53, -0.02],
            [0.89, 0.49, -0.03],
        ];
        let hand = extract_tracked_hand_from_landmarks(1, HolosHandedness::Right, 1., landmarks);
        self.hand_demo_active = true;
        self.hand_enabled = true;
        self.hand_status_label = "Pinch · orbit".into();
        self.hand_snapshot = HolosHandsSnapshot {
            enabled: true,
            active: true,
            mode: HolosHandsMode::Spatial,
            source: "demo".into(),
            hands: vec![hand],
            gesture: HolosGestureState {
                kind: HolosGestureKind::PinchDrag,
                active: true,
                cursor: [0.65, 0.585],
                ..Default::default()
            },
            ..Default::default()
        };
    }
}
