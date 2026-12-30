//! Small-strain, in-plane sizing models. Material defaults are illustrative
//! design inputs, not qualified endurance limits. Verify the stress amplitude
//! for the required life, surface finish, humidity and build direction.
use super::positive;
use std::f64::consts::{FRAC_1_SQRT_2, PI};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlexureKind {
    ParallelStage,
    CircularNotch,
    CrossAxis,
    Cartwheel,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlexureMaterial {
    Petg,
    Pa12,
    Ti6Al4V,
    Al7075T6,
}
impl FlexureMaterial {
    /// Nominal modulus, assumed fully reversed fatigue strength (MPa),
    /// minimum printable or cut web (mm).
    pub fn properties(self) -> (f64, f64, f64) {
        match self {
            Self::Petg => (2100., 12., 0.8),
            Self::Pa12 => (1700., 18., 0.6),
            Self::Ti6Al4V => (114000., 400., 0.15),
            Self::Al7075T6 => (71700., 140., 0.2),
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Petg => "PETG",
            Self::Pa12 => "PA12",
            Self::Ti6Al4V => "Ti-6Al-4V Titanium",
            Self::Al7075T6 => "7075-T6 Aluminum",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FlexureSpec {
    pub kind: FlexureKind,
    pub material: FlexureMaterial,
    /// One-sided translation (mm) or angle (radians), either sign.
    pub travel: f64,
    /// N/mm for translation or N mm/rad for rotation.
    pub target_stiffness: f64,
    /// Out-of-plane blade width, per blade for the crossed pair.
    pub width_mm: f64,
    pub min_safety_factor: f64,
    pub fatigue_strength_mpa: Option<f64>,
    pub max_length_mm: f64,
}
impl FlexureSpec {
    pub fn new(
        kind: FlexureKind,
        material: FlexureMaterial,
        travel: f64,
        target_stiffness: f64,
        width_mm: f64,
    ) -> Self {
        Self {
            kind,
            material,
            travel,
            target_stiffness,
            width_mm,
            min_safety_factor: 2.,
            fatigue_strength_mpa: None,
            max_length_mm: 500.,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Flexure {
    pub spec: FlexureSpec,
    /// Blade free length, or the notch diameter.
    pub length_mm: f64,
    pub thickness_mm: f64,
    pub stiffness: f64,
    pub peak_stress_mpa: f64,
    pub stress_concentration: f64,
    pub safety_factor: f64,
    /// Positive shortening or magnitude of the crossed pivot center drift.
    pub parasitic_shift_mm: f64,
    pub prbm: Option<GuidedPrbm>,
}

/// Howell fixed-guided approximation, two mirrored half beams per blade.
/// The two springs per blade rotate equally and oppositely.
#[derive(Clone, Copy, Debug)]
pub struct GuidedPrbm {
    pub rigid_length_mm: f64,
    pub angle_rad: f64,
    pub spring_nmm_per_rad: f64,
    pub stage_force_n: f64,
}
fn guided_prbm(l: f64, ei: f64, stroke: f64) -> GuidedPrbm {
    let gamma = 0.8517;
    let rigid_length_mm = gamma * l;
    let angle_rad = (stroke / rigid_length_mm).asin();
    let spring_nmm_per_rad = 2. * gamma * 2.67617 * ei / l;
    // d(4 K theta²/2)/d(stroke)
    let stage_force_n = 4. * spring_nmm_per_rad * angle_rad / (rigid_length_mm * angle_rad.cos());
    GuidedPrbm {
        rigid_length_mm,
        angle_rad,
        spring_nmm_per_rad,
        stage_force_n,
    }
}

/// Exact bisector displacement in the equal circular-arc chord model.
/// Each chord has length L sinc(h), h = angle/2. Its projection normal
/// to the bisector is L cos(h)/sqrt(2) for the symmetric 90° crossing.
pub fn cross_axis_shift_mm(length_mm: f64, angle_rad: f64) -> f64 {
    let h = angle_rad * 0.5;
    if h.abs() < 1e-4 {
        return length_mm * h * h / (3. * FRAC_1_SQRT_2);
    }
    let axial = h.cos() * FRAC_1_SQRT_2;
    length_mm * (((h.sin() / h).powi(2) - axial * axial).sqrt() - axial)
}

// Rigid square hub half-width / spoke length. Outer ends are clamped.
// Inner displacement -r theta and slope theta give the two end moments.
pub(super) const HUB_RATIO: f64 = 0.25;

fn size_at(spec: FlexureSpec, l: f64) -> Flexure {
    let (e, fatigue, _) = spec.material.properties();
    let b = spec.width_mm;
    let k = spec.target_stiffness;
    let delta = spec.travel.abs();
    let r = l / 2.;
    let h = HUB_RATIO;
    let cart_factor = 16. * (1. + 3. * h + 3. * h * h);
    // Invert the stiffness exactly at this free length.
    let t = match spec.kind {
        FlexureKind::ParallelStage => l * (k / (2. * e * b)).cbrt(),
        FlexureKind::CircularNotch => (9. * PI * k * r.sqrt() / (2. * e * b)).powf(0.4),
        FlexureKind::CrossAxis => (6. * l * k / (e * b)).cbrt(),
        FlexureKind::Cartwheel => (12. * l * k / (cart_factor * e * b)).cbrt(),
    };
    let ei = e * b * t.powi(3) / 12.;
    let (stiffness, nominal, stress_concentration, parasitic_shift_mm, prbm) = match spec.kind {
        FlexureKind::ParallelStage => (
            24. * ei / l.powi(3),
            3. * e * t * delta / l.powi(2),
            1.,
            0.6 * delta * delta / l,
            Some(guided_prbm(l, ei, spec.travel)),
        ),
        FlexureKind::CircularNotch => {
            let kt = 2. * e * b * t.powf(2.5) / (9. * PI * r.sqrt());
            // Smith bending concentration for a right-circular notch.
            let kb = (2.7 * t + 5.4 * r) / (8. * r + t) + 0.325;
            (kt, 6. * kt * delta / (b * t * t), kb, 0., None)
        }
        FlexureKind::CrossAxis => (
            2. * ei / l,
            e * t * delta / (2. * l),
            1.,
            cross_axis_shift_mm(l, delta),
            None,
        ),
        FlexureKind::Cartwheel => (
            cart_factor * ei / l,
            e * t * (2. + 3. * h) * delta / l,
            1.,
            0.,
            None,
        ),
    };
    let peak_stress_mpa = nominal * stress_concentration;
    Flexure {
        spec,
        length_mm: l,
        thickness_mm: t,
        stiffness,
        peak_stress_mpa,
        stress_concentration,
        safety_factor: spec.fatigue_strength_mpa.unwrap_or(fatigue) / peak_stress_mpa,
        parasitic_shift_mm,
        prbm,
    }
}

/// Shortest feasible solution. At fixed stiffness t increases monotonically
/// with length, while stress and t/L are nonincreasing. Restrict t/L to
/// 0.1, and stage travel to L/5 to stay within the beam model.
pub fn synthesize_flexure(spec: FlexureSpec) -> Result<Flexure, &'static str> {
    if ![
        spec.travel.abs(),
        spec.width_mm,
        spec.target_stiffness,
        spec.min_safety_factor,
        spec.max_length_mm,
    ]
    .into_iter()
    .all(positive)
        || spec.fatigue_strength_mpa.is_some_and(|v| !positive(v))
    {
        return Err("#REF! expected finite travel and positive flexure inputs");
    }
    let stage = spec.kind == FlexureKind::ParallelStage;
    if !stage && spec.travel.abs() > PI / 12. {
        return Err("#APPROX! rotary travel exceeds 15 degrees");
    }
    let (_, _, web) = spec.material.properties();
    let feasible = |v: &Flexure| {
        v.safety_factor.is_finite()
            && v.safety_factor >= spec.min_safety_factor.max(2.)
            && positive(v.stiffness)
            && v.thickness_mm >= web
            && v.thickness_mm <= 0.1 * v.length_mm
            && (!stage || spec.travel.abs() <= 0.2 * v.length_mm)
    };
    let mut lo = if stage { 5. * spec.travel.abs() } else { 0. };
    let mut hi = spec.max_length_mm;
    if hi < lo || !feasible(&size_at(spec, hi)) {
        return Err("#FIT! no fatigue-safe web within length limit");
    }
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if feasible(&size_at(spec, mid)) {
            hi = mid
        } else {
            lo = mid
        }
    }
    Ok(size_at(spec, hi))
}
