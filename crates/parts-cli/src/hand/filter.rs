#![forbid(unsafe_code)]

use super::protocol::{HolosHandedness, HolosTrackedHand};
use std::f32::consts::TAU;

#[derive(Clone, Copy, Debug)]
pub struct OneEuroFilter1D {
    min_cutoff: f32,
    beta: f32,
    d_cutoff: f32,
    last: Option<(f64, f32)>,
    filtered: f32,
    derivative: f32,
}

impl Default for OneEuroFilter1D {
    fn default() -> Self {
        Self::new(1.2, 0.04, 1.)
    }
}

impl OneEuroFilter1D {
    pub fn new(min_cutoff: f32, beta: f32, d_cutoff: f32) -> Self {
        Self {
            min_cutoff,
            beta,
            d_cutoff,
            last: None,
            filtered: 0.,
            derivative: 0.,
        }
    }

    /// Use the actual sample interval, including when a camera drops frames.
    pub fn filter(&mut self, value: f32, now_s: f64) -> f32 {
        if let Some((then, raw)) = self.last {
            let dt = (now_s - then) as f32;
            if dt <= 0. {
                return self.filtered;
            }
            let alpha = |hz: f32| 1. / (1. + 1. / (TAU * hz * dt));
            self.derivative += alpha(self.d_cutoff) * ((value - raw) / dt - self.derivative);
            let cutoff = self.min_cutoff + self.beta * self.derivative.abs();
            self.filtered += alpha(cutoff) * (value - self.filtered);
        } else {
            self.filtered = value;
        }
        self.last = Some((now_s, value));
        self.filtered
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct OneEuroFilter3D([OneEuroFilter1D; 3]);

impl OneEuroFilter3D {
    pub fn filter(&mut self, value: [f32; 3], now_s: f64) -> [f32; 3] {
        std::array::from_fn(|i| self.0[i].filter(value[i], now_s))
    }
}

#[derive(Debug, Default)]
pub struct OrbitInertia {
    velocity: [f32; 2],
}

impl OrbitInertia {
    pub fn record(&mut self, delta: [f32; 2], dt: f32) {
        if dt > 0. {
            self.velocity = delta.map(|d| (d / dt).clamp(-8., 8.));
        }
    }

    /// Integrate the exponential over the tick, independent of display rate.
    pub fn coast(&mut self, dt: f32) -> Option<[f32; 2]> {
        const TAU_S: f32 = 0.18;
        if dt <= 0. || self.velocity[0].hypot(self.velocity[1]) < 0.01 {
            return None;
        }
        let decay = (-dt / TAU_S).exp();
        let delta = self.velocity.map(|v| v * TAU_S * (1. - decay));
        self.velocity = self.velocity.map(|v| v * decay);
        Some(delta)
    }
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn length([x, y, z]: [f32; 3]) -> f32 {
    x.hypot(y).hypot(z)
}

/// MediaPipe order, normalized image coordinates (y down). A collapsed palm
/// cannot engage the clutch, even when both fingertips coincide.
pub fn extract_tracked_hand_from_landmarks(
    id: u32,
    handedness: HolosHandedness,
    confidence: f32,
    landmarks: [[f32; 3]; 21],
) -> HolosTrackedHand {
    let p = &landmarks;
    let palm_center =
        std::array::from_fn(|i| [0, 5, 9, 13, 17].iter().map(|&j| p[j][i]).sum::<f32>() / 5.);
    let axis = sub(p[9], p[0]);
    let palm_width = length(axis);
    let [a, b, c] = sub(p[5], p[0]);
    let [d, e, f] = sub(p[17], p[0]);
    let normal = [b * f - c * e, c * d - a * f, a * e - b * d];
    let norm = length(normal).max(1e-6);
    let sign = if handedness == HolosHandedness::Left {
        -1.
    } else {
        1.
    };
    let palm_normal = normal.map(|x| sign * x / norm);
    let valid = palm_width > 1e-6;
    let pinch_ratio = if valid {
        length(sub(p[4], p[8])) / palm_width
    } else {
        1.
    };
    let extended = [8, 12, 16, 20].map(|tip| {
        valid && length(sub(p[tip], p[0])) > length(sub(p[tip - 2], p[0])) + 0.12 * palm_width
    });
    let pinched = pinch_ratio <= 0.45;
    HolosTrackedHand {
        id,
        handedness,
        confidence,
        landmarks,
        palm_center,
        palm_width,
        palm_normal,
        wrist_roll_deg: if valid {
            axis[0].atan2(-axis[1]).to_degrees()
        } else {
            0.
        },
        pinch_ratio,
        pinched,
        open_palm: !pinched && extended.iter().all(|&x| x),
        pointing: !pinched && extended == [true, false, false, false],
        velocity: [0.; 3],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn geometry_is_scale_independent() {
        let mut p = [[0.; 3]; 21];
        p[5] = [-0.4, -1., 0.];
        p[9] = [0., -1., 0.];
        p[17] = [0.4, -1., 0.];
        p[8] = [0., -2., 0.];
        p[4] = [0.8, -2., 0.];
        let hand = extract_tracked_hand_from_landmarks(1, HolosHandedness::Right, 1., p);
        assert!(hand.pointing && !hand.pinched);
        assert_eq!(hand.palm_normal, [0., 0., 1.]);
        assert_eq!(hand.wrist_roll_deg, 0.);
        for i in [12, 16, 20] {
            p[i][1] = -2.;
        }
        let open = extract_tracked_hand_from_landmarks(
            1,
            HolosHandedness::Right,
            1.,
            p.map(|v| v.map(|x| x * 3.)),
        );
        assert!(open.open_palm);
        assert_eq!(open.palm_width, 3.);
        assert!((open.pinch_ratio - 0.8).abs() < 1e-6);
        assert!(
            !extract_tracked_hand_from_landmarks(1, HolosHandedness::Right, 1., [[0.; 3]; 21])
                .pinched
        );
    }

    #[test]
    fn fast_motion_increases_cutoff() {
        let mut f = OneEuroFilter1D::default();
        for i in 0..120 {
            let x = i as f32 * 10.;
            let y = f.filter(x, i as f64 / 60.);
            if i > 30 {
                assert!((x - y).abs() < 5.);
            }
        }
    }
}
