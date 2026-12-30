//! Quasistatic displacement control. Forces on both branches use the same
//! positive pressing direction, so the signed loop area is work lost in mJ.
#![forbid(unsafe_code)]

use super::FeelSpec;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum MechanismFeelKind {
    #[default]
    SnapDome,
    CantileverButton,
    BallDetent,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct SnapDomeSpec {
    pub e_mpa: f64,
    pub poisson: f64,
    pub radius_mm: f64,
    pub thickness_mm: f64,
    /// Free cone height above the flat position, excluding stock thickness.
    pub height_mm: f64,
    /// Dimensionless membrane and bending geometry factors.
    pub c1: f64,
    pub c2: f64,
    /// Stiffness of the backing plate after full inversion.
    pub stop_n_per_mm: f64,
}

impl Default for SnapDomeSpec {
    fn default() -> Self {
        Self {
            e_mpa: 200_000.,
            poisson: 0.3,
            radius_mm: 7.,
            thickness_mm: 0.06,
            height_mm: 0.12,
            c1: 1.,
            c2: 1.,
            stop_n_per_mm: 500.,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct CantileverSpec {
    pub e_mpa: f64,
    pub length_mm: f64,
    pub width_mm: f64,
    pub thickness_mm: f64,
    pub travel_mm: f64,
    pub friction_mu: f64,
}

impl Default for CantileverSpec {
    fn default() -> Self {
        Self {
            e_mpa: 2100.,
            length_mm: 15.,
            width_mm: 5.,
            thickness_mm: 1.2,
            travel_mm: 1.5,
            friction_mu: 0.15,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct BallDetentSpec {
    /// Constant normal load approximation for a highly preloaded spring.
    pub preload_n: f64,
    /// Maximum ramp angle of a raised-cosine cam.
    pub ramp_angle_deg: f64,
    pub friction_mu: f64,
    /// Tangential travel from pocket floor to crest.
    pub travel_mm: f64,
}

impl Default for BallDetentSpec {
    fn default() -> Self {
        Self {
            preload_n: 4.,
            ramp_angle_deg: 30.,
            friction_mu: 0.1,
            travel_mm: 2.,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FeelClass {
    CrispClick,
    SoftTactile,
    LinearSmooth,
    Mushy,
    Stiff,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ForceTravelPoint {
    pub travel_mm: f64,
    pub force_n: f64,
    pub return_force_n: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TactileMetrics {
    pub peak_force_n: f64,
    pub valley_force_n: f64,
    pub snap_ratio: f64,
    pub pre_travel_mm: f64,
    pub total_travel_mm: f64,
    pub click_sharpness_n_per_mm2: f64,
    pub hysteresis_energy_mj: f64,
    pub classification: FeelClass,
}

fn positive(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v > 0.)
}

const STEPS: usize = 256;

fn sample(travel: f64, force: impl Fn(f64) -> (f64, f64)) -> Vec<ForceTravelPoint> {
    (0..=STEPS)
        .map(|i| {
            let x = travel * (i as f64 / STEPS as f64);
            let (force_n, return_force_n) = force(x);
            ForceTravelPoint {
                travel_mm: x,
                force_n,
                return_force_n,
            }
        })
        .collect()
}

fn dome(s: SnapDomeSpec) -> Result<Vec<ForceTravelPoint>, &'static str> {
    let t = s.thickness_mm;
    let h = s.height_mm / t;
    if !positive(&[t, h, s.radius_mm, s.e_mpa, s.c1, s.c2, s.stop_n_per_mm])
        || !(-1. < s.poisson && s.poisson < 0.5)
    {
        return Err("Invalid snap dome geometry, stiffness or Poisson ratio");
    }
    let scale = s.e_mpa * t.powi(3) / (s.radius_mm.powi(2) * (1. - s.poisson.powi(2)));
    let force = |x: f64| {
        let u = x / t;
        let f = scale * u * (s.c1 * (h - u) * (h - 0.5 * u) + s.c2);
        (f, f)
    };
    let end = 2. * s.height_mm;
    let mut curve = sample(end, force);
    // F'(u) ∝ 3(u-h)^2 - h^2 + 2 C2/C1. Include both roots even
    // when the entire negative-stiffness interval falls between grid points.
    let d2 = (h * h - 2. * s.c2 / s.c1) / 3.;
    if d2 > 0. {
        for u in [h - d2.sqrt(), h + d2.sqrt()] {
            let x = u * t;
            let f = force(x).0;
            curve.push(ForceTravelPoint {
                travel_mm: x,
                force_n: f,
                return_force_n: f,
            });
        }
        curve.sort_by(|a, b| a.travel_mm.total_cmp(&b.travel_mm));
        curve.dedup_by(|a, b| a.travel_mm == b.travel_mm);
    }
    // A final 5% overtravel sample shows the hard stop. Exclude its
    // reaction from the user's actuation and click curvature metrics.
    let dx = end * 0.05;
    let f = force(end).0 + s.stop_n_per_mm * dx;
    curve.push(ForceTravelPoint {
        travel_mm: end + dx,
        force_n: f,
        return_force_n: f,
    });
    Ok(curve)
}

fn cantilever(s: CantileverSpec) -> Result<Vec<ForceTravelPoint>, &'static str> {
    if !positive(&[
        s.e_mpa,
        s.length_mm,
        s.width_mm,
        s.thickness_mm,
        s.travel_mm,
    ]) || !(0.0..1.0).contains(&s.friction_mu)
    {
        return Err("Invalid cantilever dimensions, modulus or sliding friction");
    }
    // Rectangular beam loaded at the tip, k = 3EI/L³. A 1:1 sliding
    // follower bears the tip reaction, reversing friction on release.
    let k = 0.25 * s.e_mpa * s.width_mm * (s.thickness_mm / s.length_mm).powi(3);
    Ok(sample(s.travel_mm, |x| {
        (k * x * (1. + s.friction_mu), k * x * (1. - s.friction_mu))
    }))
}

fn detent(s: BallDetentSpec) -> Result<Vec<ForceTravelPoint>, &'static str> {
    let slope = s.ramp_angle_deg.to_radians().tan();
    let mu = s.friction_mu;
    if !positive(&[s.preload_n, s.travel_mm, s.ramp_angle_deg])
        || s.ramp_angle_deg >= 90.
        || !mu.is_finite()
        || mu < 0.
        || mu * slope >= 1.
    {
        return Err("Invalid or self-locking ball detent ramp");
    }
    Ok(sample(s.travel_mm, |x| {
        let tan = slope * (PI * (x / s.travel_mm)).sin();
        let force = |friction: f64| s.preload_n * (tan + friction) / (1. - friction * tan);
        (force(mu), force(-mu))
    }))
}

/// First actuation maximum and following minimum, before the backing stop.
/// A monotone mechanism has coincident peak and valley at full travel.
pub fn compile_force_travel(
    spec: &FeelSpec,
) -> Result<(Vec<ForceTravelPoint>, TactileMetrics), &'static str> {
    let curve = match spec.kind {
        MechanismFeelKind::SnapDome => dome(spec.snap_dome)?,
        MechanismFeelKind::CantileverButton => cantilever(spec.cantilever)?,
        MechanismFeelKind::BallDetent => detent(spec.ball_detent)?,
    };
    let stop = usize::from(spec.kind == MechanismFeelKind::SnapDome);
    let active = &curve[..curve.len() - stop];
    let peak_idx = active
        .windows(2)
        .position(|w| w[1].force_n < w[0].force_n)
        .unwrap_or(active.len() - 1);
    let peak = active[peak_idx];
    let valley = active[peak_idx..]
        .iter()
        .map(|p| p.force_n)
        .fold(peak.force_n, f64::min);
    let ratio = (peak.force_n - valley) / peak.force_n;
    let gap = |p: ForceTravelPoint| p.force_n - p.return_force_n;
    let work = curve
        .windows(2)
        .map(|w| 0.5 * (gap(w[0]) + gap(w[1])) * (w[1].travel_mm - w[0].travel_mm))
        .sum::<f64>();
    let sharpness = match spec.kind {
        MechanismFeelKind::SnapDome => {
            // The cubic's second derivative is linear with extrema at 0 and 2h.
            let s = spec.snap_dome;
            3. * s.c1 * s.e_mpa * s.height_mm / (s.radius_mm.powi(2) * (1. - s.poisson.powi(2)))
        }
        MechanismFeelKind::CantileverButton => 0.,
        MechanismFeelKind::BallDetent => {
            let dx = spec.ball_detent.travel_mm / STEPS as f64;
            active
                .windows(3)
                .map(|w| (w[2].force_n - 2. * w[1].force_n + w[0].force_n).abs() / dx.powi(2))
                .fold(0., f64::max)
        }
    };
    let travel = curve[curve.len() - 1].travel_mm;
    if !positive(&[peak.force_n, travel])
        || ![ratio, work, sharpness].iter().all(|v| v.is_finite())
        || curve
            .iter()
            .any(|p| !p.force_n.is_finite() || !p.return_force_n.is_finite())
    {
        return Err("Force or travel outside the numeric range");
    }
    // Illustrative fingertip screening thresholds, not a population survey.
    let classification = if peak.force_n > 8. {
        FeelClass::Stiff
    } else if ratio >= 0.35 {
        FeelClass::CrispClick
    } else if ratio >= 0.1 {
        FeelClass::SoftTactile
    } else if work > 0.2 * peak.force_n * travel || peak.force_n / travel < 0.2 {
        FeelClass::Mushy
    } else {
        FeelClass::LinearSmooth
    };
    Ok((
        curve,
        TactileMetrics {
            peak_force_n: peak.force_n,
            valley_force_n: valley,
            snap_ratio: ratio,
            pre_travel_mm: peak.travel_mm,
            total_travel_mm: travel,
            click_sharpness_n_per_mm2: sharpness,
            hysteresis_energy_mj: work,
            classification,
        },
    ))
}
