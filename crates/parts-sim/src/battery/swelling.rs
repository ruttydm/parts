//! Free thickness growth and equilibrium of a stack between two identical
//! clamped wall strips. Linear elastic predictions above yield are flags only.
use super::{chemistry::CellChemistry, electrochem::aging_factor};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum HousingMaterial {
    Aluminum6061T6,
    Petg,
}

impl HousingMaterial {
    /// Young's modulus and tensile yield strength in MPa at room temperature.
    pub fn properties(self) -> (f64, f64) {
        match self {
            Self::Aluminum6061T6 => (69000., 276.),
            Self::Petg => (2100., 38.),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SwellingSpec {
    pub cycles: u32,
    pub calendar_days: f64,
    pub aging_temp_c: f64,
    pub soc: f64,
    /// Free clearance for a fresh empty stack, after any pad is installed.
    pub gap_mm: f64,
    pub housing: HousingMaterial,
    pub wall_mm: f64,
    pub span_mm: f64,
    pub stack_modulus_mpa: f64,
    pub foam_mm: f64,
    pub foam_modulus_mpa: f64,
    pub foam_max_strain: f64,
}

impl Default for SwellingSpec {
    fn default() -> Self {
        Self {
            cycles: 1000,
            calendar_days: 0.,
            aging_temp_c: 25.,
            soc: 1.,
            gap_mm: 0.5,
            housing: HousingMaterial::Aluminum6061T6,
            wall_mm: 3.,
            span_mm: 45.,
            stack_modulus_mpa: 15.,
            foam_mm: 0.,
            foam_modulus_mpa: 0.20,
            foam_max_strain: 0.5,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SwellingReport {
    pub reversible_strain: f64,
    pub irreversible_strain: f64,
    pub cell_expansion_mm: f64,
    pub stack_expansion_mm: f64,
    /// Signed free clearance. Negative means interference before deformation.
    pub residual_gap_mm: f64,
    pub pressure_mpa: f64,
    pub preload_kn: f64,
    pub wall_deflection_mm: f64,
    pub bending_mpa: f64,
    pub membrane_mpa: f64,
    pub wall_stress_mpa: f64,
    /// None for zero load.
    pub wall_safety_factor: Option<f64>,
    pub required_free_gap_mm: f64,
    pub minimum_safe_gap_mm: f64,
    /// Total pad thickness for the specified gap and both allowable loads.
    /// The enclosure needs separate space for the uncompressed pad.
    pub required_foam_mm: f64,
    pub diagnostic: Option<String>,
}

fn bisect(upper: f64, above: impl Fn(f64) -> bool) -> f64 {
    let (mut lo, mut hi) = (0., upper);
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if above(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    lo
}

/// One column of cells loaded normal to the broad faces (x axis).
pub fn analyze_swelling(
    cell: CellChemistry,
    count: usize,
    s: &SwellingSpec,
) -> Result<SwellingReport, &'static str> {
    if !(1..=4096).contains(&count)
        || !(0.0..=1.).contains(&s.soc)
        || !(-40.0..=80.).contains(&s.aging_temp_c)
        || !(0.0..=36500.).contains(&s.calendar_days)
        || !(0.0..=10000.).contains(&s.gap_mm)
        || !(0.0..=10000.).contains(&s.foam_mm)
        || !(0.01..=0.95).contains(&s.foam_max_strain)
        || [
            s.wall_mm,
            s.span_mm,
            s.stack_modulus_mpa,
            s.foam_modulus_mpa,
        ]
        .iter()
        .any(|v| !(0.001..=10000.).contains(v))
    {
        return Err("invalid housing or swelling parameters");
    }
    let p = cell.properties();
    let [thickness, width, height] = p.size_mm;
    let length = count as f64 * thickness;
    let reversible = p.breathing_strain * s.soc;
    let irreversible = p.cycle_strain_1000
        * aging_factor(s.aging_temp_c)
        * ((s.cycles as f64 / 1000.).sqrt() + 0.12 * (s.calendar_days / 365.).sqrt());
    if irreversible > 0.4 {
        return Err("growth outside aging model range");
    }
    let expansion = length * (reversible + irreversible);
    let gap = s.gap_mm - expansion;
    let interference = (-gap).max(0.);
    let (e, yield_mpa) = s.housing.properties();
    let (l, t) = (s.span_mm, s.wall_mm);
    // Fixed-ended strip under uniform pressure. Mid-plane stretching
    // from the squared slope of w(x) = 16 w_max x²(1-x)², x in [0,1].
    let membrane = |w: f64| (256. / 105.) * e * (w / l).powi(2);
    let bending = |w: f64| 16. * e * t * w / l.powi(2);
    let load = |w: f64| 32. * e * t.powi(3) * w / l.powi(4) + 8. * membrane(w) * t * w / l.powi(2);
    let foam_strain = |pressure: f64| (pressure / s.foam_modulus_mpa).min(s.foam_max_strain);
    let closure = |w: f64| 2. * w + length * load(w) / s.stack_modulus_mpa;
    let w = bisect(interference / 2., |w| {
        closure(w) + s.foam_mm * foam_strain(load(w)) > interference
    });
    let pressure = load(w);
    let stress = bending(w) + membrane(w);
    let sf = (stress > 0.).then(|| yield_mpa / stress);
    let unsafe_stack = gap < 0. && (stress > yield_mpa / 1.5 || pressure > p.pressure_limit_mpa);
    let allowable_w = bisect(l, |w| {
        bending(w) + membrane(w) > yield_mpa / 1.5 || load(w) > p.pressure_limit_mpa
    });
    let allowable_closure = closure(allowable_w);
    let usable_strain = foam_strain(load(allowable_w));
    Ok(SwellingReport {
        reversible_strain: reversible,
        irreversible_strain: irreversible,
        cell_expansion_mm: thickness * (reversible + irreversible),
        stack_expansion_mm: expansion,
        residual_gap_mm: gap,
        pressure_mpa: pressure,
        preload_kn: pressure * width * height / 1000.,
        wall_deflection_mm: w,
        bending_mpa: bending(w),
        membrane_mpa: membrane(w),
        wall_stress_mpa: stress,
        wall_safety_factor: sf,
        required_free_gap_mm: expansion,
        minimum_safe_gap_mm: (expansion - allowable_closure - s.foam_mm * usable_strain).max(0.),
        required_foam_mm: (interference - allowable_closure).max(0.) / usable_strain,
        diagnostic: unsafe_stack.then(|| "#SWELL!".into()),
    })
}
