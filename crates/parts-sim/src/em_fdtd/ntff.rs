//! Surface equivalence with exp(+i omega t) phasors in free space.
use super::{C_0, ETA_0, GapSource, Phasor, Point, Vector, YeeGrid};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RadiationSample {
    pub theta_rad: f64,
    pub phi_rad: f64,
    /// Peak complex fields at 3 m, V/m, referenced to the source voltage.
    pub e_theta: Phasor,
    pub e_phi: Phasor,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RadiationPattern {
    pub frequency_hz: f64,
    pub samples: Vec<RadiationSample>,
    pub peak_directivity_dbi: f64,
    pub peak_gain_dbi: f64,
    pub radiation_efficiency: f64,
    pub radiated_w: f64,
    pub accepted_w: f64,
    pub peak_3m_dbuv_m: f64,
    pub diagnostics: Vec<String>,
}

struct Patch {
    index: usize,
    normal: usize,
    signed_area: f64,
    position: Vector,
    electric: [Phasor; 3],
    magnetic: [Phasor; 3],
}
impl Patch {
    fn accumulate(&mut self, g: &YeeGrid, pe: Phasor, ph: Phasor) {
        let n = self.normal;
        let i = self.index;
        let j = i - g.stride[n];
        for (a, b) in [((n + 1) % 3, (n + 2) % 3), ((n + 2) % 3, (n + 1) % 3)] {
            // Interpolate tangential E/H to the face centre in space.
            let e = (g.e[i][a] + g.e[i + g.stride[b]][a]) * 0.5;
            let h =
                (g.h[i][a] + g.h[i + g.stride[a]][a] + g.h[j][a] + g.h[j + g.stride[a]][a]) * 0.25;
            self.electric[a] += pe * e;
            self.magnetic[a] += ph * h;
        }
    }
}

fn patches(g: &YeeGrid, inset: Point) -> Vec<Patch> {
    let mut result = vec![];
    for n in 0..3 {
        let a = (n + 1) % 3;
        let b = (n + 2) % 3;
        for (plane, sign) in [(inset[n], -1.), (g.cells[n] - inset[n], 1.)] {
            for u in inset[a]..g.cells[a] - inset[a] {
                for v in inset[b]..g.cells[b] - inset[b] {
                    let mut p = [0; 3];
                    p[n] = plane;
                    p[a] = u;
                    p[b] = v;
                    let position = std::array::from_fn(|k| {
                        (p[k] as f64 + if k == n { 0. } else { 0.5 }) * g.dx[k]
                    });
                    result.push(Patch {
                        index: g.index(p),
                        normal: n,
                        position,
                        signed_area: sign * g.dx[a] * g.dx[b],
                        electric: Default::default(),
                        magnetic: Default::default(),
                    });
                }
            }
        }
    }
    result
}

fn direction(surface: &[Patch], wave: f64, theta: f64, phi: f64, scale: Phasor) -> RadiationSample {
    let (st, ct) = theta.sin_cos();
    let (sp, cp) = phi.sin_cos();
    let r = [st * cp, st * sp, ct];
    let t = [ct * cp, ct * sp, -st];
    let p = [-sp, cp, 0.];
    let mut e_theta = Phasor::default();
    let mut e_phi = Phasor::default();
    for patch in surface {
        let [x, y, z] = patch.position;
        let phase = Phasor::phase(wave * (r[0] * x + r[1] * y + r[2] * z)) * patch.signed_area;
        let n = patch.normal;
        let a = (n + 1) % 3;
        let b = (n + 2) % 3;
        // J_s=n x H, M_s=-n x E. Project -eta J_t + r x M.
        for (j, other, sign) in [(a, b, -1.), (b, a, 1.)] {
            let js = patch.magnetic[other] * (-ETA_0 * sign);
            let ms = patch.electric[other] * (-sign);
            e_theta += phase * js * t[j];
            e_theta += phase * ms * (-p[j]);
            e_phi += phase * js * p[j];
            e_phi += phase * ms * t[j];
        }
    }
    RadiationSample {
        theta_rad: theta,
        phi_rad: phi,
        e_theta: e_theta * scale,
        e_phi: e_phi * scale,
    }
}

/// Place the closed Huygens box one cell inside the PML interface.
/// The caller must keep all material and sources strictly inside this box.
/// Normalize to a sinusoidal open-circuit peak voltage source.voltage_v.
pub fn radiation_pattern(
    grid: &mut YeeGrid,
    source: GapSource,
    steps: usize,
    frequency_hz: f64,
) -> Result<RadiationPattern, String> {
    observe(grid, source, steps, frequency_hz, |_, _, _| {})
}

pub(super) fn observe(
    grid: &mut YeeGrid,
    source: GapSource,
    steps: usize,
    frequency_hz: f64,
    mut sample: impl FnMut(&YeeGrid, Phasor, (f64, f64, f64)),
) -> Result<RadiationPattern, String> {
    let inset = grid.inset.map(|m| m + 1);
    if !(frequency_hz > 0. && frequency_hz < 0.5 / grid.dt)
        || !source.valid(grid, steps)
        || (0..3).any(|a| source.edge[a] <= inset[a] || source.edge[a] >= grid.cells[a] - inset[a])
    {
        return Err("#REF! Invalid NTFF box, frequency or gap".into());
    }
    let mut surface = patches(grid, inset);
    let omega = TAU * frequency_hz;
    let wave = omega / C_0;
    let mut incident = Phasor::default();
    let mut v = Phasor::default();
    let mut i = Phasor::default();
    for n in 0..steps {
        let (vs, volts, amps) = source.advance(grid);
        let w = super::antenna::taper(n, steps);
        let pe = Phasor::phase(-omega * grid.time_s()) * w;
        let ph = Phasor::phase(-omega * (grid.time_s() - grid.dt / 2.)) * w;
        sample(grid, pe, (vs * w, volts * w, amps * w));
        incident += ph * vs;
        v += ph * volts;
        i += ph * amps;
        for patch in &mut surface {
            patch.accumulate(grid, pe, ph);
        }
    }
    if incident.magnitude() <= source.voltage_v * 1e-6 {
        return Err("#APPROX! Insufficient source spectrum".into());
    }
    let norm = source.voltage_v / incident.magnitude();
    let accepted_w = 0.5 * (v.re * i.re + v.im * i.im) * norm * norm;
    let scale = (Phasor::phase(PI * 0.5 - 3. * wave) * (source.voltage_v * wave / (12. * PI)))
        .ratio(incident);
    let mut samples = vec![];
    let mut peak: f64 = 0.;
    let mut integral = 0.;
    let da = PI / 18.;
    for m in 0..=18 {
        let theta = m as f64 * da;
        for l in 0..36 {
            let sample = direction(&surface, wave, theta, l as f64 * da, scale);
            let power = sample.e_theta.squared() + sample.e_phi.squared();
            integral += power * theta.sin() * da * da;
            peak = peak.max(power);
            samples.push(sample);
        }
    }
    if !integral.is_finite() || !accepted_w.is_finite() {
        return Err("#APPROX! Non-finite NTFF solution".into());
    }
    let radiated_w = integral * 9. / (2. * ETA_0);
    let db = |v: f64| 10. * v.max(1e-30).log10();
    let peak_3m_dbuv_m = db(peak * 1e12);
    let mut diagnostics = emi_diagnostics(frequency_hz, peak_3m_dbuv_m);
    if accepted_w <= 0. || integral == 0. || radiated_w > accepted_w * 1.02 {
        diagnostics.push(
            "#APPROX! Check transient convergence or zero radiation before using gain".into(),
        );
    }
    let radiation_efficiency = if accepted_w > 0. {
        radiated_w / accepted_w
    } else {
        0.
    };
    let directivity = if integral > 0. {
        4. * PI * peak / integral
    } else {
        0.
    };
    Ok(RadiationPattern {
        frequency_hz,
        samples,
        peak_directivity_dbi: db(directivity),
        peak_gain_dbi: db(directivity * radiation_efficiency),
        radiation_efficiency,
        radiated_w,
        accepted_w,
        peak_3m_dbuv_m,
        diagnostics,
    })
}

/// 3 m Class B screening envelopes, FCC 47 CFR 15.109(a,c) and CISPR 32
/// Tables A.4/A.5 (OATS/SAC quasi-peak, then average above 1 GHz).
/// Comparing the simulated CW peak to these limits is conservative. This
/// does not model a detector, test site, turntable, cabling or measurement RBW.
pub fn class_b_limits_dbuv_m(hz: f64) -> Option<[f64; 2]> {
    if !(30e6..=6e9).contains(&hz) {
        return None;
    }
    let fcc: f64 = if hz <= 88e6 {
        100.
    } else if hz <= 216e6 {
        150.
    } else if hz <= 960e6 {
        200.
    } else {
        500.
    };
    let cispr = if hz <= 230e6 {
        40.
    } else if hz <= 1e9 {
        47.
    } else if hz <= 3e9 {
        50.
    } else {
        54.
    };
    Some([20. * fcc.log10(), cispr])
}
pub fn emi_diagnostics(hz: f64, peak_dbuv_m: f64) -> Vec<String> {
    let Some(limits) = class_b_limits_dbuv_m(hz) else {
        return vec!["#APPROX! Outside 30 MHz to 6 GHz Class B screen".into()];
    };
    if !peak_dbuv_m.is_finite() {
        return vec!["#APPROX! Non-finite field".into()];
    }
    let mut messages = vec![];
    for (name, limit) in ["FCC Part 15", "CISPR 32"].into_iter().zip(limits) {
        if peak_dbuv_m > limit {
            messages.push(format!("#EMI_LEAK! {name} Class B at {hz} Hz, 3 m peak {peak_dbuv_m:.2} > {limit:.2} dBµV/m"));
        }
    }
    messages
}
