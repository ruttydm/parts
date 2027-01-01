//! Fully flooded, isothermal, hard EHL. E' here is twice the Hertz E*.
//! Hamrock & Dowson, NASA 19800019197, eq. 15 and the line comparison.
use super::{ContactGeometry, HertzReport, positive};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum Lubricant {
    IsoVg32,
    IsoVg68,
    IsoVg220,
    SyntheticPao46,
    DryUnlubricated,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct OilProperties {
    pub kinematic_cst: f64,
    pub dynamic_pa_s: f64,
    pub alpha_per_pa: f64,
    pub scuff_limit_c: f64,
    pub boundary_mu: f64,
}

impl Lubricant {
    /// Illustrative grade curves, not certified product data. Two-point Vogel
    /// fit with pole at -95 C and constant density. Roelands' zero-pressure
    /// slope uses a fixed viscosity-pressure index calibrated at 40 C.
    pub fn properties(self, temp_c: f64) -> Result<OilProperties, &'static str> {
        if !(-40.0..=200.).contains(&temp_c) {
            return Err("Oil temperature outside -40..200 C");
        }
        let (v40, v100, rho, alpha40, limit, mu): (f64, f64, f64, f64, f64, f64) = match self {
            Self::IsoVg32 => (32., 5.4, 870., 19e-9, 155., 0.12),
            Self::IsoVg68 => (68., 8.7, 880., 21e-9, 180., 0.11),
            Self::IsoVg220 => (220., 19., 895., 23e-9, 205., 0.105),
            Self::SyntheticPao46 => (46., 7.9, 840., 15e-9, 235., 0.085),
            Self::DryUnlubricated => {
                return Ok(OilProperties {
                    kinematic_cst: 0.,
                    dynamic_pa_s: 0.,
                    alpha_per_pa: 0.,
                    scuff_limit_c: 120.,
                    boundary_mu: 0.45,
                });
            }
        };
        let b = (v40 / v100).ln() / (1. / 135. - 1. / 195.);
        let v = v40 * (b * (1. / (temp_c + 95.) - 1. / 135.)).exp();
        let eta = v * rho * 1e-6;
        let alpha = alpha40 * (eta.ln() + 9.67) / ((v40 * rho * 1e-6).ln() + 9.67);
        Ok(OilProperties {
            kinematic_cst: v,
            dynamic_pa_s: eta,
            alpha_per_pa: alpha,
            scuff_limit_c: limit,
            boundary_mu: mu,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Regime {
    Boundary,
    Mixed,
    FullFilmEhl,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum PointFilm {
    /// Requested U^0.67 sensitivity variant; other factors held fixed.
    Speed067,
    /// Published minimum-film regression U^0.68.
    HamrockDowson,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FilmSpec {
    pub lubricant: Lubricant,
    pub bulk_c: f64,
    /// Signed surface velocities in a common frame aligned with rolling.
    pub speeds_m_s: [f64; 2],
    pub rq_m: [f64; 2],
    pub point_model: PointFilm,
}
impl Default for FilmSpec {
    fn default() -> Self {
        Self {
            lubricant: Lubricant::IsoVg68,
            bulk_c: 50.,
            speeds_m_s: [2., 1.95],
            rq_m: [0.1e-6; 2],
            point_model: PointFilm::Speed067,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FilmReport {
    pub oil: OilProperties,
    pub u: f64,
    pub g: f64,
    pub w: f64,
    pub h_min_m: f64,
    pub lambda: f64,
    pub regime: Regime,
    pub mu: f64,
}

/// Empirical smooth load sharing with an increasing viscous drag term.
pub fn stribeck(lambda: f64, boundary_mu: f64) -> Result<(Regime, f64), &'static str> {
    if !lambda.is_finite() || lambda < 0. || !positive(boundary_mu) {
        return Err("Invalid film ratio or friction");
    }
    let regime = if lambda < 1. {
        Regime::Boundary
    } else if lambda < 3. {
        Regime::Mixed
    } else {
        Regime::FullFilmEhl
    };
    let asperity = 1. / (1. + lambda.powi(3));
    let fluid = 0.012 + 0.003 * lambda.sqrt();
    Ok((regime, asperity * boundary_mu + (1. - asperity) * fluid))
}

pub fn ehl_film(h: &HertzReport, s: &FilmSpec) -> Result<FilmReport, &'static str> {
    let oil = s.lubricant.properties(s.bulk_c)?;
    let [v1, v2] = s.speeds_m_s;
    let [r1, r2] = s.rq_m;
    let roughness = r1.hypot(r2);
    if !positive(roughness) || r1 < 0. || r2 < 0. || !(v1 + v2).is_finite() {
        return Err("Require finite speeds and nonzero composite RMS roughness");
    }
    let e = 2. * h.reduced_modulus_pa;
    let f = h.input.load_n;
    let (rx, w) = match h.input.geometry {
        ContactGeometry::Line {
            radius_m: r,
            length_m: l,
        } => (r, f / (l * e * r)),
        ContactGeometry::Point { rx_m: r, .. } => (r, f / (e * r * r)),
    };
    let u = oil.dynamic_pa_s * (v1 + v2).abs() / (2. * e * rx);
    let g = oil.alpha_per_pa * e;
    if !positive(w) || !u.is_finite() || u < 0. || !g.is_finite() {
        return Err("Invalid EHL parameters");
    }
    let h_min_m = rx
        * match h.input.geometry {
            ContactGeometry::Line { .. } => 2.65 * u.powf(0.7) * g.powf(0.54) * w.powf(-0.13),
            ContactGeometry::Point { .. } => {
                let exponent = match s.point_model {
                    PointFilm::Speed067 => 0.67,
                    PointFilm::HamrockDowson => 0.68,
                };
                3.63 * u.powf(exponent)
                    * g.powf(0.49)
                    * w.powf(-0.073)
                    * (1. - (-0.68 * h.a_m / h.b_m).exp())
            }
        };
    let lambda = h_min_m / roughness;
    let (regime, mu) = stribeck(lambda, oil.boundary_mu)?;
    Ok(FilmReport {
        oil,
        u,
        g,
        w,
        h_min_m,
        lambda,
        regime,
        mu,
    })
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Thermal {
    pub conductivity_w_mk: f64,
    pub density_kg_m3: f64,
    pub specific_heat_j_kgk: f64,
}
impl Thermal {
    pub const STEEL: Self = Self {
        conductivity_w_mk: 46.,
        density_kg_m3: 7850.,
        specific_heat_j_kgk: 470.,
    };
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct FlashReport {
    pub rise_k: f64,
    pub contact_c: f64,
    pub scuff_limit_c: f64,
    pub scuff: bool,
}

/// Blok moving heat sources. Fn is normal force per unit transverse width
/// (N/m), b the Hertz half-width. Heat transport uses speed magnitudes.
pub fn blok_flash(
    line_load_n_m: f64,
    b_m: f64,
    speeds_m_s: [f64; 2],
    solids: [Thermal; 2],
    mu: f64,
    bulk_c: f64,
    limit_c: f64,
) -> Result<FlashReport, &'static str> {
    let [v1, v2] = speeds_m_s;
    if !positive(line_load_n_m)
        || !positive(b_m)
        || !mu.is_finite()
        || mu < 0.
        || !(v1 - v2).is_finite()
        || !limit_c.is_finite()
        || !bulk_c.is_finite()
    {
        return Err("Invalid Blok load, width, friction, speed or temperature");
    }
    let mut sink = 0.;
    for (m, v) in solids.into_iter().zip(speeds_m_s) {
        let [k, rho, c] = [m.conductivity_w_mk, m.density_kg_m3, m.specific_heat_j_kgk];
        if ![k, rho, c].into_iter().all(positive) {
            return Err("Invalid thermal properties");
        }
        sink += (k * rho * c * v.abs()).sqrt();
    }
    let rise_k = if v1 == v2 {
        0.
    } else {
        1.11 * mu * line_load_n_m * (v1 - v2).abs() / ((2. * b_m).sqrt() * sink)
    };
    let contact_c = bulk_c + rise_k;
    if !contact_c.is_finite() || !sink.is_finite() {
        return Err("Unrepresentable flash temperature");
    }
    Ok(FlashReport {
        rise_k,
        contact_c,
        scuff_limit_c: limit_c,
        scuff: contact_c > limit_c,
    })
}
