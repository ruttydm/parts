//! Archard sliding wear and ISO 281:2007 radial bearing rating life.
use super::positive;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum SlidingDuty {
    /// Continuous sliding for the specified fraction of target operating time.
    Hours { fraction: f64 },
    /// Total cycles in the target service interval, counting both strokes.
    Cycles {
        count: u64,
        sliding_m_per_cycle: f64,
    },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct WearSpec {
    pub k: f64,
    pub hardness_pa: f64,
    pub allowable_depth_m: f64,
    pub duty: SlidingDuty,
}

impl Default for WearSpec {
    fn default() -> Self {
        Self {
            k: 1e-10,
            hardness_pa: 7e9,
            allowable_depth_m: 50e-6,
            duty: SlidingDuty::Hours { fraction: 1. },
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct WearReport {
    pub distance_m: f64,
    pub depth_m: f64,
    pub utilization: f64,
    pub failed: bool,
}

pub fn archard_wear(
    s: &WearSpec,
    pressure_pa: f64,
    sliding_m_s: f64,
    target_hours: f64,
) -> Result<WearReport, &'static str> {
    if ![
        s.hardness_pa,
        s.allowable_depth_m,
        pressure_pa,
        target_hours,
    ]
    .into_iter()
    .all(positive)
        || !s.k.is_finite()
        || s.k < 0.
        || !sliding_m_s.is_finite()
    {
        return Err("Invalid wear properties, pressure or operating conditions");
    }
    let distance_m = match s.duty {
        SlidingDuty::Hours { fraction } if (0.0..=1.).contains(&fraction) => {
            3600. * target_hours * sliding_m_s.abs() * fraction
        }
        SlidingDuty::Cycles {
            count,
            sliding_m_per_cycle,
        } if positive(sliding_m_per_cycle) => count as f64 * sliding_m_per_cycle,
        _ => return Err("Invalid sliding duty"),
    };
    let depth_m = s.k * pressure_pa * distance_m / s.hardness_pa;
    let utilization = depth_m / s.allowable_depth_m;
    if !utilization.is_finite() {
        return Err("Unrepresentable wear depth");
    }
    Ok(WearReport {
        distance_m,
        depth_m,
        utilization,
        failed: utilization > 1.,
    })
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum BearingKind {
    Ball,
    Roller,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct BearingSpec {
    pub kind: BearingKind,
    pub dynamic_rating_n: f64,
    pub equivalent_load_n: f64,
    pub fatigue_limit_n: f64,
    pub contamination_factor: f64,
    pub pitch_diameter_mm: f64,
    pub rpm: f64,
    /// ISO reliability factor a1. Use 1 for 90 percent reliability.
    pub a1: f64,
}

impl Default for BearingSpec {
    /// Illustrative 608 operating point.
    fn default() -> Self {
        Self {
            kind: BearingKind::Ball,
            dynamic_rating_n: 3450.,
            equivalent_load_n: 250.,
            fatigue_limit_n: 57.,
            contamination_factor: 0.6,
            pitch_diameter_mm: 15.,
            rpm: 1500.,
            a1: 1.,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct BearingReport {
    pub l10_rev: f64,
    pub l10h: f64,
    pub reference_cst: f64,
    pub kappa: f64,
    /// ISO modification is undefined below kappa = 0.1.
    pub a_iso: Option<f64>,
    pub modified_rev: Option<f64>,
    pub modified_hours: Option<f64>,
    /// Both basic and modified life must cover the duty.
    pub failed: bool,
}

/// NTN Bearing Technical Calculation Tool manual, A.5-A.10 (radial only).
/// The rounded roller constants give a tiny negative term at kappa = 0.1.
pub fn a_iso(kind: BearingKind, kappa: f64, ec_cu_over_p: f64) -> Result<f64, &'static str> {
    if !kappa.is_finite() || kappa < 0.1 || !ec_cu_over_p.is_finite() || ec_cu_over_p < 0. {
        return Err("Require kappa >= 0.1 and nonnegative e_c Cu/P for ISO 281");
    }
    let k = kappa.min(4.);
    let power = if k < 0.4 {
        0.054381
    } else if k < 1. {
        0.19087
    } else {
        0.071739
    };
    let (term, n) = match kind {
        BearingKind::Ball => {
            let b = if k < 0.4 { 2.2649 } else { 1.9987 };
            (
                (2.5671 - b / k.powf(power)).powf(0.83) * ec_cu_over_p.cbrt(),
                9.3,
            )
        }
        BearingKind::Roller => {
            let b = if k < 0.4 { 1.3993 } else { 1.2348 };
            (
                (1.5859 - b / k.powf(power)).max(0.) * ec_cu_over_p.powf(0.4),
                9.185,
            )
        }
    };
    Ok(if term >= 1. {
        50.
    } else {
        (0.1 * (1. - term).powf(-n)).min(50.)
    })
}

pub fn iso281_life(
    s: &BearingSpec,
    operating_cst: f64,
    target_hours: f64,
) -> Result<BearingReport, &'static str> {
    let p = s.equivalent_load_n;
    if ![
        s.dynamic_rating_n,
        p,
        s.pitch_diameter_mm,
        s.rpm,
        s.a1,
        target_hours,
    ]
    .into_iter()
    .all(positive)
        || !(0.0..=1.).contains(&s.contamination_factor)
        || !s.fatigue_limit_n.is_finite()
        || s.fatigue_limit_n < 0.
        || !operating_cst.is_finite()
        || operating_cst < 0.
    {
        return Err("Invalid bearing rating, operating point or duty");
    }
    let power = match s.kind {
        BearingKind::Ball => 3.,
        BearingKind::Roller => 10. / 3.,
    };
    let l10_rev = 1e6 * (s.dynamic_rating_n / p).powf(power);
    let l10h = l10_rev / (60. * s.rpm);
    let reference_cst = if s.rpm < 1000. {
        45000. * s.rpm.powf(-0.83)
    } else {
        4500. / s.rpm.sqrt()
    } / s.pitch_diameter_mm.sqrt();
    let kappa = operating_cst / reference_cst;
    if ![l10_rev, l10h, reference_cst].into_iter().all(positive) || !kappa.is_finite() {
        return Err("Unrepresentable bearing life or viscosity ratio");
    }
    let a_iso = if kappa < 0.1 {
        None
    } else {
        Some(a_iso(
            s.kind,
            kappa,
            s.contamination_factor * s.fatigue_limit_n / p,
        )?)
    };
    let modified_rev = a_iso.map(|a| s.a1 * a * l10_rev);
    let modified_hours = modified_rev.map(|rev| rev / (60. * s.rpm));
    if modified_rev.is_some_and(|v| !positive(v)) || modified_hours.is_some_and(|v| !positive(v)) {
        return Err("Unrepresentable modified bearing life");
    }
    let failed = l10h < target_hours || modified_hours.is_none_or(|h| h < target_hours);
    Ok(BearingReport {
        l10_rev,
        l10h,
        reference_cst,
        kappa,
        a_iso,
        modified_rev,
        modified_hours,
        failed,
    })
}
