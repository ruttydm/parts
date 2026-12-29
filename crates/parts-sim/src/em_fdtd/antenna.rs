//! Resistively loaded gap excitation and frequency-domain port analysis.
use super::{Point, YeeGrid};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct Phasor {
    pub re: f64,
    pub im: f64,
}
impl Phasor {
    pub(super) fn phase(angle: f64) -> Self {
        let (im, re) = angle.sin_cos();
        Self { re, im }
    }
    pub fn magnitude(self) -> f64 {
        self.re.hypot(self.im)
    }
    pub(super) fn squared(self) -> f64 {
        self.re * self.re + self.im * self.im
    }
    pub(super) fn ratio(self, rhs: Self) -> Self {
        let denom = rhs.squared();
        Self {
            re: (self.re * rhs.re + self.im * rhs.im) / denom,
            im: (self.im * rhs.re - self.re * rhs.im) / denom,
        }
    }
}
impl std::ops::AddAssign for Phasor {
    fn add_assign(&mut self, v: Self) {
        self.re += v.re;
        self.im += v.im;
    }
}
impl std::ops::Mul<f64> for Phasor {
    type Output = Self;
    fn mul(self, v: f64) -> Self {
        Self {
            re: self.re * v,
            im: self.im * v,
        }
    }
}
impl std::ops::Mul for Phasor {
    type Output = Self;
    fn mul(self, v: Self) -> Self {
        Self {
            re: self.re * v.re - self.im * v.im,
            im: self.im * v.re + self.re * v.im,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct GapSource {
    pub edge: Point,
    pub axis: usize,
    pub impedance_ohm: f64,
    pub voltage_v: f64,
    pub width_s: f64,
    /// Zero selects a differentiated Gaussian. Otherwise use a Gaussian sine burst.
    pub carrier_hz: f64,
}
impl GapSource {
    pub(super) fn valid(&self, grid: &YeeGrid, steps: usize) -> bool {
        self.axis < 3
            && self.edge.iter().zip(grid.cells).all(|(&i, n)| i < n)
            && !grid.is_pec(self.edge, self.axis)
            && [self.impedance_ohm, self.width_s, self.voltage_v]
                .iter()
                .all(|v| v.is_finite() && *v > 0.)
            && self.carrier_hz >= 0.
            && self.carrier_hz < 0.5 / grid.dt
            && grid.step_index == 0
            && (steps as f64) * grid.dt >= 16. * self.width_s
    }
    pub fn pulse(&self, t: f64) -> f64 {
        let x = t / self.width_s - 5.;
        let modulation = if self.carrier_hz == 0. {
            std::f64::consts::E.sqrt() * 2_f64.sqrt() * x
        } else {
            (TAU * self.carrier_hz * x * self.width_s).sin()
        };
        self.voltage_v * modulation * (-x * x).exp()
    }
    pub(super) fn advance(&self, grid: &mut YeeGrid) -> (f64, f64, f64) {
        let vs = self.pulse(grid.time_s() + grid.dt / 2.);
        let (v, i) = grid.step_gap(self.edge, self.axis, vs, self.impedance_ohm);
        (vs, v, i)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PortSample {
    pub frequency_hz: f64,
    pub impedance_ohm: Phasor,
    pub gamma: Phasor,
    /// 20 log10 |Gamma| (negative of positive return loss).
    pub s11_db: f64,
    pub vswr: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AntennaSweep {
    pub samples: Vec<PortSample>,
    /// Minimum reflection on the specified grid.
    pub resonance: PortSample,
    /// Connected matched span, clipped to the sampled interval.
    pub bandwidth_10db_hz: f64,
    pub diagnostics: Vec<String>,
}

/// Run the pulse once. Reject unsupported frequencies rather than assigning
/// fictitious impedances to bins with no incident energy. Start with an
/// unexcited grid and record at least 16 Gaussian widths before analysis.
pub fn sweep_port(
    grid: &mut YeeGrid,
    source: GapSource,
    steps: usize,
    frequencies: &[f64],
) -> Result<AntennaSweep, String> {
    if frequencies.is_empty()
        || frequencies.windows(2).any(|p| p[1] <= p[0])
        || frequencies.iter().any(|&f| !(f > 0. && f < 0.5 / grid.dt))
        || !source.valid(grid, steps)
    {
        return Err("#REF! Invalid gap or frequency sweep".into());
    }
    let trace: Vec<_> = (0..steps)
        .map(|n| {
            let (drive, v, i) = source.advance(grid);
            let w = taper(n, steps);
            (drive * w, v * w, i * w)
        })
        .collect();
    from_trace(&trace, grid.dt, source, frequencies)
}

// Flat through half the record, cosine roll-off to avoid an abrupt cut in
// high-Q transients. The source must have decayed before the roll-off.
pub(super) fn taper(n: usize, steps: usize) -> f64 {
    let t = n as f64 / steps as f64;
    if t < 0.5 {
        1.
    } else {
        0.5 - 0.5 * (TAU * t).cos()
    }
}

pub(super) fn from_trace(
    trace: &[(f64, f64, f64)],
    dt: f64,
    source: GapSource,
    frequencies: &[f64],
) -> Result<AntennaSweep, String> {
    let mut samples = Vec::new();
    for &f in frequencies {
        let mut v = Phasor::default();
        let mut i = Phasor::default();
        let mut incident = Phasor::default();
        for (n, &(drive, volts, amps)) in trace.iter().enumerate() {
            let phase = Phasor::phase(-TAU * f * dt * (n as f64 + 0.5));
            v += phase * volts;
            i += phase * amps;
            incident += phase * drive;
        }
        if !(incident.magnitude() > source.voltage_v * 1e-6 && i.magnitude() > 0.) {
            return Err(format!("#APPROX! Unexcited port at {f} Hz"));
        }
        let impedance_ohm = v.ratio(i);
        let mut reflected = v;
        reflected += i * (-source.impedance_ohm);
        let gamma = reflected.ratio(incident);
        let r = gamma.magnitude();
        let s11_db = 20. * r.max(1e-15).log10();
        let vswr = (1. + r) / (1. - r).max(1e-15);
        samples.push(PortSample {
            frequency_hz: f,
            impedance_ohm,
            gamma,
            s11_db,
            vswr,
        });
    }
    let idx = (0..samples.len())
        .min_by(|&a, &b| samples[a].s11_db.total_cmp(&samples[b].s11_db))
        .unwrap();
    let resonance = samples[idx].clone();
    let mut diagnostics = vec![];
    let bandwidth_10db_hz = if resonance.s11_db > -10. {
        diagnostics.push(format!(
            "#VSWR! Best match {:.2} dB at {} Hz",
            resonance.s11_db, resonance.frequency_hz
        ));
        0.
    } else {
        let mut lo = idx;
        let mut hi = idx;
        while lo > 0 && samples[lo - 1].s11_db <= -10. {
            lo -= 1;
        }
        while hi + 1 < samples.len() && samples[hi + 1].s11_db <= -10. {
            hi += 1;
        }
        let crossing = |a: &PortSample, b: &PortSample| {
            a.frequency_hz
                + (b.frequency_hz - a.frequency_hz) * (-10. - a.s11_db) / (b.s11_db - a.s11_db)
        };
        let left = if lo == 0 {
            samples[lo].frequency_hz
        } else {
            crossing(&samples[lo], &samples[lo - 1])
        };
        let right = if hi + 1 == samples.len() {
            samples[hi].frequency_hz
        } else {
            crossing(&samples[hi], &samples[hi + 1])
        };
        right - left
    };
    if idx == 0 || idx + 1 == samples.len() {
        diagnostics.push("#APPROX! Match minimum at sweep boundary".into());
    }
    if samples.iter().any(|s| s.gamma.magnitude() > 1.0001) {
        diagnostics.push("#APPROX! Non-passive DFT bin, extend transient".into());
    }
    Ok(AntennaSweep {
        samples,
        resonance,
        bandwidth_10db_hz,
        diagnostics,
    })
}
