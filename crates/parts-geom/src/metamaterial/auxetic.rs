//! In-plane periodic mechanics of an extruded cellular pad.
use super::{frame, pad, positive};
use crate::SceneMesh;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuxeticKind {
    /// Negative angles give re-entrant cells. Positive angles give ordinary hexagons.
    Honeycomb,
    AntiTetrachiral,
}

#[derive(Debug, Clone, Copy)]
pub struct AuxeticSpec {
    pub kind: AuxeticKind,
    pub cells: [usize; 2],
    /// Vertical rib length for the honeycomb.
    pub height_mm: f64,
    /// Inclined rib length, or disk pitch for the anti-tetrachiral array.
    pub strut_length_mm: f64,
    /// Measured from the horizontal (honeycomb only).
    pub angle_deg: f64,
    pub wall_thickness_mm: f64,
    pub depth_mm: f64,
    pub hub_radius_mm: f64,
    pub youngs_modulus_mpa: f64,
    pub density_g_cm3: f64,
}

impl Default for AuxeticSpec {
    fn default() -> Self {
        Self {
            kind: AuxeticKind::Honeycomb,
            cells: [4, 4],
            height_mm: 30.,
            strut_length_mm: 10.,
            angle_deg: -25.,
            wall_thickness_mm: 0.8,
            depth_mm: 6.,
            hub_radius_mm: 2.5,
            youngs_modulus_mpa: 40.,
            density_g_cm3: 1.2,
        }
    }
}
impl AuxeticSpec {
    pub(super) fn hub(&self) -> (f64, f64) {
        // Ligament centerlines are tangent to a pitch circle inside the rim.
        let offset = self.hub_radius_mm - self.wall_thickness_mm * 0.5;
        (offset, (self.hub_radius_mm.powi(2) - offset.powi(2)).sqrt())
    }
}

#[derive(Debug, Clone)]
pub struct AuxeticReport {
    pub mesh: SceneMesh,
    /// Periodic frame FE, -epsilon_y/epsilon_x under uniaxial x stress.
    pub nu_xy: f64,
    pub effective_modulus_mpa: f64,
    /// Flexure + stretch with rigid joints, or counter-rotating rigid hubs.
    pub analytical_nu_xy: f64,
    pub analytical_modulus_mpa: f64,
    /// Infinitely slender, flexure-only Gibson–Ashby limit for honeycombs.
    pub bending_nu_xy: Option<f64>,
    pub bending_modulus_mpa: Option<f64>,
    /// Periodic nominal solid fraction, excluding finite pad edge effects.
    pub relative_density: f64,
    /// Isotropic indentation proxy only. Orthotropic ratios can exceed one,
    /// where this scalar approximation has no physical meaning.
    pub indentation_factor: Option<f64>,
}

impl AuxeticReport {
    /// Free lateral strain under small uniaxial x strain. A negative result
    /// under compression indicates inward motion at the sides of the pad.
    pub fn transverse_strain(&self, axial_strain: f64) -> f64 {
        -self.nu_xy * axial_strain
    }
}

pub fn generate_auxetic_pad(s: &AuxeticSpec) -> Result<AuxeticReport, String> {
    let (l, t, e) = (s.strut_length_mm, s.wall_thickness_mm, s.youngs_modulus_mpa);
    positive(&[l, t, e, s.depth_mm, s.density_g_cm3])?;
    if s.cells.iter().any(|&v| !(1..=64).contains(&v)) || t > 0.25 * l {
        return Err("#WALL! expected 1..64 cells per direction and t/l <= 0.25".into());
    }
    let (analytical_nu_xy, analytical_modulus_mpa, bending, relative_density) = match s.kind {
        AuxeticKind::Honeycomb => {
            positive(&[s.height_mm])?;
            let (sin, cos) = s.angle_deg.to_radians().sin_cos();
            let h = s.height_mm / l;
            let a = h + sin;
            if !(-65.0..=65.0).contains(&s.angle_deg)
                || s.height_mm + 2. * l * sin.min(0.) <= t * (1. + sin.abs()) / cos
            {
                return Err("#WALL! closed or intersecting honeycomb".into());
            }
            // Masters–Evans, no joint hinge compliance. Ratio of flexural
            // to axial force constants 12EI/(EA l²) = (t/l)².
            let r = t / l;
            let denom = sin * sin + r * r * cos * cos;
            let nu = cos * cos * sin * (1. - r * r) / (a * denom);
            let ex = e * r.powi(3) * cos / (a * denom);
            let bend =
                (sin != 0.).then(|| (cos * cos / (a * sin), e * r.powi(3) * cos / (a * sin * sin)));
            // Subtract the junction overlap from the thin-wall area.
            let joint = t * t * 0.25 * ((2. - sin) / cos);
            (
                nu,
                ex,
                bend,
                ((s.height_mm + 2. * l) * t - 2. * joint) / (2. * l * cos * a * l),
            )
        }
        AuxeticKind::AntiTetrachiral => {
            let radius = s.hub_radius_mm;
            positive(&[radius])?;
            if 2. * radius >= l || t >= radius {
                return Err("#WALL! anti-tetrachiral hubs need t < R < pitch/2".into());
            }
            let (r, b) = s.hub();
            // Minimize two axial spring energies plus the end-rotation
            // energy of both ligaments under alternating hub rotations.
            let nu = -r * r / (r * r + t * t / 6.);
            let ex = e * t / (l - 2. * b) * (1. + nu);
            let angle = ((radius - t) / radius).acos();
            let segment = radius.powi(2) * (angle - angle.sin() * angle.cos()) / 2.;
            let rho =
                (std::f64::consts::PI * radius.powi(2) + 2. * (t * l - 2. * segment)) / (l * l);
            (nu, ex, None, rho)
        }
    };
    let (nu_xy, effective_modulus_mpa) = frame::solve(s)?;
    positive(&[
        effective_modulus_mpa,
        analytical_modulus_mpa,
        relative_density,
    ])?;
    if !nu_xy.is_finite() || relative_density >= 1. {
        return Err("#APPROX! invalid cellular response".into());
    }
    Ok(AuxeticReport {
        mesh: pad::mesh(s)?,
        nu_xy,
        effective_modulus_mpa,
        analytical_nu_xy,
        analytical_modulus_mpa,
        bending_nu_xy: bending.map(|b| b.0),
        bending_modulus_mpa: bending.map(|b| b.1),
        relative_density,
        indentation_factor: (nu_xy.abs() < 1.).then(|| 1. / (1. - nu_xy * nu_xy)),
    })
}
