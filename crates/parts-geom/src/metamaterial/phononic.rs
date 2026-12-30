//! Plane-wave transfer matrices in pressure and volume velocity normalized
//! by the impedance of the wide duct. Rigid walls, lossless air and matched
//! leads. Neck end correction is an engineering estimate, not a CFD result.
use super::{positive, surface::Surface};
use crate::SceneMesh;
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhononicKind {
    /// Alternating quarter-wave sections plus a detuned side branch.
    Bragg,
    /// Uniform through duct, sub-wavelength side branch array.
    Helmholtz,
}

#[derive(Debug, Clone, Copy)]
pub struct PhononicSpec {
    pub kind: PhononicKind,
    pub target_hz: f64,
    pub sound_speed_m_s: f64,
    pub periods: usize,
    /// More than one lane adds transverse coupling ducts. The dispersion
    /// calculation then describes an infinite 2D array at the selected phase.
    pub lanes: usize,
    pub transverse_phase_rad: f64,
    pub duct_side_mm: f64,
    pub neck_side_mm: f64,
    pub neck_length_mm: f64,
    pub wall_mm: f64,
    /// Printed solid, used only for mass.
    pub density_g_cm3: f64,
}

impl Default for PhononicSpec {
    fn default() -> Self {
        Self {
            kind: PhononicKind::Bragg,
            target_hz: 1800.,
            sound_speed_m_s: 343.,
            periods: 5,
            lanes: 1,
            transverse_phase_rad: 0.,
            duct_side_mm: 12.,
            neck_side_mm: 6.,
            neck_length_mm: 3.,
            wall_mm: 2.,
            density_g_cm3: 1.2,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct AcousticSample {
    pub frequency_hz: f64,
    /// cos(k_x a). Absolute values above one give evanescent waves.
    pub half_trace: f64,
    pub attenuation_np_per_cell: f64,
    pub transmission_loss_db: f64,
}

#[derive(Debug, Clone)]
pub struct PhononicReport {
    pub mesh: SceneMesh,
    pub lattice_constant_mm: f64,
    pub helmholtz_hz: f64,
    pub cavity_volume_mm3: f64,
    pub band_gap_hz: [f64; 2],
    pub target: AcousticSample,
    pub sweep: Vec<AcousticSample>,
    cell: Cell,
}

impl PhononicReport {
    /// Evaluate away from lossless impedance poles.
    pub fn sample(&self, frequency_hz: f64) -> Result<AcousticSample, String> {
        positive(&[frequency_hz])?;
        self.cell.sample(frequency_hz)
    }
}

/// Matrix [[a, i b], [i c, d]] with real coefficients.
#[derive(Clone, Copy)]
struct Matrix(f64, f64, f64, f64);
impl Matrix {
    fn section(phase: f64, z: f64) -> Self {
        let (s, c) = phase.sin_cos();
        Self(c, z * s, s / z, c)
    }
    fn then(self, r: Self) -> Self {
        let Self(a, b, c, d) = self;
        let Self(e, f, g, h) = r;
        Self(a * e - b * g, a * f + b * h, c * e + d * g, d * h - c * f)
    }
}

#[derive(Debug, Clone, Copy)]
struct Cell {
    s: PhononicSpec,
    pitch: f64,
    length: f64,
    volume: f64,
    effective_neck: f64,
}

impl Cell {
    fn sample(&self, f: f64) -> Result<AcousticSample, String> {
        let s = self.s;
        let k = TAU * f / (1000. * s.sound_speed_m_s);
        let z = if s.kind == PhononicKind::Bragg {
            2.
        } else {
            1.
        };
        let end = Matrix::section(k * self.pitch / 4., z);
        let mid = Matrix::section(k * self.pitch / 4., 1.);
        let d = s.duct_side_mm;
        let n = s.neck_side_mm;
        // Branch impedance divided by i*rho*c/S_duct, with k in rad/mm.
        let reactance = d * d * (k * self.effective_neck / (n * n) - 1. / (k * self.volume));
        if reactance.abs() < 1e-12 {
            return Err("#APPROX! lossless Helmholtz pole".into());
        }
        let mut y = -1. / reactance;
        if s.lanes > 1 {
            // Eliminate the two transverse transmission lines with phase
            // shifts ±ky*b. Their net admittance is a parallel shunt.
            let (sin, cos) = (k * (d + 2. * s.wall_mm)).sin_cos();
            if sin.abs() < 1e-12 {
                return Err("#APPROX! transverse duct pole".into());
            }
            y += n / d * (s.transverse_phase_rad.cos() - cos) / sin;
        }
        let shunt = Matrix(1., 0., y, 1.);
        let Matrix(a, b, c, d) = end.then(mid).then(shunt).then(mid).then(end);
        let half_trace = 0.5 * (a + d);
        // Cayley-Hamilton gives the finite stack mismatch as the single
        // cell mismatch times U_(N-1)(Tr/2). Evaluate TL in log space.
        let x = half_trace.abs();
        let attenuation = if x > 1. { x.acosh() } else { 0. };
        let count = s.periods as f64;
        let ln_u = if x > 1. {
            let ln_sinh = |v: f64| v + (-(-2. * v).exp_m1()).ln() - std::f64::consts::LN_2;
            ln_sinh(count * attenuation) - ln_sinh(attenuation)
        } else if x == 1. {
            count.ln()
        } else {
            let phase = x.acos();
            ((count * phase).sin() / phase.sin()).abs().ln()
        };
        let ln_mismatch = (0.5 * (a - d).hypot(b - c)).ln() + ln_u;
        let loss = 10. / std::f64::consts::LN_10
            * (2. * ln_mismatch.max(0.) + (-2. * ln_mismatch.abs()).exp().ln_1p());
        if !half_trace.is_finite() || !loss.is_finite() {
            return Err("#APPROX! invalid transfer matrix".into());
        }
        Ok(AcousticSample {
            frequency_hz: f,
            half_trace,
            attenuation_np_per_cell: attenuation,
            transmission_loss_db: loss,
        })
    }

    fn edge(&self, sign: f64) -> Result<f64, String> {
        let target = self.s.target_hz;
        let mut inside = target;
        for i in 1..2048 {
            let mut outside = target * (1. + sign * i as f64 / 2048.);
            if self.sample(outside)?.half_trace.abs() <= 1. {
                for _ in 0..52 {
                    let mid = (outside + inside) * 0.5;
                    if self.sample(mid)?.half_trace.abs() > 1. {
                        inside = mid;
                    } else {
                        outside = mid;
                    }
                }
                return Ok((inside + outside) * 0.5);
            }
            inside = outside;
        }
        Err("#APPROX! gap edge outside sweep".into())
    }

    fn mesh(&self) -> Result<SceneMesh, String> {
        let s = self.s;
        let (a, d, w, n) = (self.pitch, s.duct_side_mm, s.wall_mm, s.neck_side_mm);
        let mut x = vec![0.];
        let mut y = vec![0.];
        for i in 0..s.periods {
            let center = (i as f64 + 0.5) * a;
            for delta in [
                -a / 4.,
                -self.length / 2.,
                -n / 2.,
                n / 2.,
                self.length / 2.,
                a / 4.,
                a / 2.,
            ] {
                x.push(center + delta);
            }
        }
        for i in 0..s.lanes {
            let center = (i as f64 + 0.5) * (d + 2. * w);
            for delta in [-d / 2., -n / 2., n / 2., d / 2., d / 2. + w] {
                y.push(center + delta);
            }
        }
        let base = w + d + s.neck_length_mm;
        let roof = base + self.volume / (self.length * d);
        let z = [0., w, w + d / 2., w + d, base, roof, roof + w];
        let surface = Surface::grid([&x, &y, &z], |[i, j, k]| {
            let (u, v) = (i % 7, j % 5);
            let lane = (1..=3).contains(&v);
            let wide = s.kind == PhononicKind::Helmholtz || (1..=5).contains(&u);
            let through = lane && (k == 1 || k == 2 && wide);
            let link = s.lanes > 1 && u == 3 && k == 1 && j > 0 && j + 2 < y.len();
            let port = u == 3 && v == 2 && k == 3;
            let chamber = (2..=4).contains(&u) && lane && k == 4;
            !(through || link || port || chamber)
        });
        surface.finish("phononic-duct", s.density_g_cm3)
    }
}

pub fn generate_phononic_muffler(s: &PhononicSpec) -> Result<PhononicReport, String> {
    let (d, w, n) = (s.duct_side_mm, s.wall_mm, s.neck_side_mm);
    positive(&[
        s.target_hz,
        s.sound_speed_m_s,
        d,
        n,
        w,
        s.neck_length_mm,
        s.density_g_cm3,
    ])?;
    if !(1..=64).contains(&s.periods)
        || !(1..=12).contains(&s.lanes)
        || !s.transverse_phase_rad.is_finite()
        || s.lanes == 1 && s.transverse_phase_rad != 0.
    {
        return Err("#UNIT! invalid period count, lane count or transverse phase".into());
    }
    // Place the compact design on the high side of the resonance, avoiding
    // infinite ideal-pole TL. The Bragg design uses a higher local resonance.
    let (fraction, detune) = match s.kind {
        PhononicKind::Bragg => (0.5, 1.65),
        PhononicKind::Helmholtz => (0.125, 0.94),
    };
    let wavelength = 1000. * s.sound_speed_m_s / s.target_hz;
    let pitch = wavelength * fraction;
    let length = (0.42 * pitch).min(1.5 * d);
    if n >= length || n >= d || pitch - length < 2. * w || d >= wavelength / 2. {
        return Err("#WALL! neck, cavity or duct does not fit the acoustic cell".into());
    }
    let effective_neck = s.neck_length_mm + 0.85 * n;
    let volume = (wavelength / (TAU * detune)).powi(2) * n * n / effective_neck;
    positive(&[volume, pitch])?;
    let cell = Cell {
        s: *s,
        pitch,
        length,
        volume,
        effective_neck,
    };
    let target = cell.sample(s.target_hz)?;
    if target.half_trace.abs() <= 1. {
        return Err("#APPROX! no stop band at target for this duct and phase".into());
    }
    let band_gap_hz = [cell.edge(-1.)?, cell.edge(1.)?];
    // An odd subdivision count avoids sampling either design's ideal pole.
    let sweep = (1..=512)
        .map(|i| cell.sample(s.target_hz * i as f64 / 257.))
        .collect::<Result<_, _>>()?;
    Ok(PhononicReport {
        mesh: cell.mesh()?,
        lattice_constant_mm: pitch,
        helmholtz_hz: s.target_hz * detune,
        cavity_volume_mm3: volume,
        band_gap_hz,
        target,
        sweep,
        cell,
    })
}
