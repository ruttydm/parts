//! Classical laminate theory in N, mm and MPa. Engineering shear strains.
//! Presets are representative screening inputs. Replace with coupon data for
//! the actual resin, fiber fraction, print direction and conditioning.
use super::{DELAM, Diagnostic, positive};
use serde::{Deserialize, Serialize};

pub type Matrix3 = [[f64; 3]; 3];

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Lamina {
    pub e1_mpa: f64,
    pub e2_mpa: f64,
    pub nu12: f64,
    pub g12_mpa: f64,
    /// Positive magnitudes [Xt, Xc, Yt, Yc, S12].
    pub strengths_mpa: [f64; 5],
    /// Positive magnitudes [Zt, S13, S23].
    pub interface_mpa: [f64; 3],
}

impl Lamina {
    pub const CARBON_EPOXY: Self = Self {
        e1_mpa: 135000.,
        e2_mpa: 10000.,
        nu12: 0.3,
        g12_mpa: 5000.,
        strengths_mpa: [1500., 1200., 40., 200., 70.],
        interface_mpa: [35., 60., 50.],
    };
    pub const E_GLASS_EPOXY: Self = Self {
        e1_mpa: 45000.,
        e2_mpa: 12000.,
        nu12: 0.27,
        g12_mpa: 4500.,
        strengths_mpa: [1050., 610., 35., 130., 60.],
        interface_mpa: [30., 45., 40.],
    };
    pub const CONTINUOUS_PA12_CF: Self = Self {
        e1_mpa: 65000.,
        e2_mpa: 4200.,
        nu12: 0.32,
        g12_mpa: 2200.,
        strengths_mpa: [820., 450., 28., 85., 40.],
        interface_mpa: [18., 28., 22.],
    };
    pub const SHORT_PA12_CF: Self = Self {
        e1_mpa: 7500.,
        e2_mpa: 2900.,
        nu12: 0.34,
        g12_mpa: 1400.,
        strengths_mpa: [105., 90., 32., 60., 32.],
        interface_mpa: [17., 22., 19.],
    };

    fn reduced(self) -> Result<Matrix3, &'static str> {
        let d = 1. - self.nu12.powi(2) * self.e2_mpa / self.e1_mpa;
        if ![self.e1_mpa, self.e2_mpa, self.g12_mpa, d]
            .into_iter()
            .chain(self.strengths_mpa)
            .chain(self.interface_mpa)
            .all(positive)
        {
            return Err("Invalid lamina moduli, Poisson ratio or strength");
        }
        let q12 = self.nu12 * self.e2_mpa / d;
        Ok([
            [self.e1_mpa / d, q12, 0.],
            [q12, self.e2_mpa / d, 0.],
            [0., 0., self.g12_mpa],
        ])
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Ply {
    pub material: Lamina,
    pub thickness_mm: f64,
    pub angle_deg: f64,
}

impl Ply {
    fn rotation(self) -> Matrix3 {
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        [
            [c * c, s * s, s * c],
            [s * s, c * c, -s * c],
            [-2. * s * c, 2. * s * c, c * c - s * s],
        ]
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LaminateSpec {
    /// Bottom to top. Moments use the geometric mid-plane as origin.
    pub plies: Vec<Ply>,
    /// Nx, Ny, Nxy.
    pub membrane_n_per_mm: [f64; 3],
    /// Mx, My, Mxy.
    pub moments_n: [f64; 3],
    /// Qx, Qy, recovered as a parabolic transverse shear distribution.
    pub transverse_n_per_mm: [f64; 2],
    pub peel_mpa: f64,
    pub target_load_factor: f64,
}

impl LaminateSpec {
    pub fn quasi_isotropic(material: Lamina, thickness_mm: f64) -> Self {
        Self {
            plies: [0., 45., -45., 90., 90., -45., 45., 0.]
                .into_iter()
                .map(|angle_deg| Ply {
                    material,
                    thickness_mm,
                    angle_deg,
                })
                .collect(),
            membrane_n_per_mm: [100., 0., 0.],
            moments_n: [0.; 3],
            transverse_n_per_mm: [0.; 2],
            peel_mpa: 0.,
            target_load_factor: 1.,
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Abd {
    pub a: Matrix3,
    pub b: Matrix3,
    pub d: Matrix3,
    pub thickness_mm: f64,
}

fn mul(m: Matrix3, v: [f64; 3]) -> [f64; 3] {
    m.map(|row| row[0] * v[0] + row[1] * v[1] + row[2] * v[2])
}

pub fn assemble_abd(plies: &[Ply]) -> Result<Abd, &'static str> {
    let h = plies.iter().map(|p| p.thickness_mm).sum::<f64>();
    if !positive(h) {
        return Err("Empty or invalid laminate");
    }
    let mut abd = Abd {
        thickness_mm: h,
        ..Abd::default()
    };
    let mut z = -0.5 * h;
    for ply in plies {
        if !positive(ply.thickness_mm) || !ply.angle_deg.is_finite() {
            return Err("Invalid ply thickness or angle");
        }
        let top = z + ply.thickness_mm;
        let t = ply.rotation();
        let q = ply.material.reduced()?;
        // Qbar = T_strain^T Q T_strain by invariance of strain energy.
        let cols = std::array::from_fn::<_, 3, _>(|j| t.map(|row| row[j]));
        for (i, u) in cols.iter().enumerate() {
            for (j, v) in cols.iter().enumerate() {
                let qij: f64 = u.iter().zip(mul(q, *v)).map(|(a, b)| a * b).sum();
                abd.a[i][j] += qij * ply.thickness_mm;
                abd.b[i][j] += qij * (top * top - z * z) / 2.;
                abd.d[i][j] += qij * (top.powi(3) - z.powi(3)) / 3.;
            }
        }
        z = top;
    }
    Ok(abd)
}

fn solve(abd: &Abd, s: &LaminateSpec) -> Result<[f64; 6], &'static str> {
    let mut rows = [[0.; 7]; 6];
    for i in 0..3 {
        rows[i][..3].copy_from_slice(&abd.a[i]);
        rows[i][3..6].copy_from_slice(&abd.b[i]);
        rows[i][6] = s.membrane_n_per_mm[i];
        rows[i + 3][..3].copy_from_slice(&abd.b[i]);
        rows[i + 3][3..6].copy_from_slice(&abd.d[i]);
        rows[i + 3][6] = s.moments_n[i];
    }
    for k in 0..6 {
        let mut pivot = k;
        for i in k + 1..6 {
            if rows[i][k].abs() > rows[pivot][k].abs() {
                pivot = i;
            }
        }
        rows.swap(k, pivot);
        let d = rows[k][k];
        if !positive(d.abs()) {
            return Err("Singular ABD matrix");
        }
        let normalized = rows[k].map(|v| v / d);
        rows[k] = normalized;
        for (i, row) in rows.iter_mut().enumerate() {
            if i == k {
                continue;
            }
            let scale = row[k];
            for (v, w) in row.iter_mut().zip(normalized) {
                *v -= scale * w;
            }
        }
    }
    Ok(rows.map(|r| r[6]))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FailureMode {
    FiberTension,
    FiberCompression,
    MatrixTension,
    MatrixCompression,
    TsaiWu,
    Delamination,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PlyStress {
    pub ply: usize,
    pub z_mm: f64,
    /// sigma1, sigma2, tau12.
    pub local_mpa: [f64; 3],
    pub shear_xz_yz_mpa: [f64; 2],
    pub tsai_wu: f64,
    /// Fiber tension, fiber compression, matrix tension, matrix compression.
    pub hashin: [f64; 4],
    /// Opening plus shear, only evaluated on internal interfaces.
    pub delamination: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HashinOnset {
    pub ply: usize,
    pub mode: FailureMode,
    pub load_factor: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LaminateReport {
    pub abd: Abd,
    pub midplane_strain: [f64; 3],
    pub curvature_per_mm: [f64; 3],
    /// Both faces per ply, with both sides of each material interface.
    pub stresses: Vec<PlyStress>,
    /// Minimum over all criteria, None for zero effective load.
    pub first_ply_load_factor: Option<f64>,
    pub critical_ply: Option<usize>,
    pub critical_mode: Option<FailureMode>,
    /// Independent mode-specific result even when the Tsai-Wu envelope governs.
    pub hashin_first_ply: Option<HashinOnset>,
    pub diagnostics: Vec<Diagnostic>,
}

// Along a proportional loading ray, index(lambda) = l lambda + q lambda².
// Solve for inverse reserve so that zero load needs no infinity sentinel.
#[derive(Clone, Copy, Default)]
struct Index {
    l: f64,
    q: f64,
}
impl Index {
    fn value(self) -> f64 {
        self.l + self.q
    }
    fn inverse_reserve(self) -> f64 {
        let d = self.l.hypot(2. * self.q.sqrt());
        if self.l < 0. {
            2. * self.q / (d - self.l)
        } else {
            0.5 * (self.l + d)
        }
    }
}

fn in_plane(m: Lamina, [x, y, t]: [f64; 3]) -> [Index; 5] {
    let [xt, xc, yt, yc, s] = m.strengths_mpa;
    let st = m.interface_mpa[2];
    let shear = (t / s).powi(2);
    let mut f = [Index::default(); 5];
    if x >= 0. {
        f[0].q = (x / xt).powi(2) + shear;
    } else {
        f[1].q = (x / xc).powi(2);
    }
    if y >= 0. {
        f[2].q = (y / yt).powi(2) + shear;
    } else {
        f[3].l = ((yc / (2. * st)).powi(2) - 1.) * y / yc;
        f[3].q = (y / (2. * st)).powi(2) + shear;
    }
    // Tsai-Wu with F12 = -sqrt(F11 F22)/2 in absence of biaxial data.
    let a = x / (xt * xc).sqrt();
    let b = y / (yt * yc).sqrt();
    f[4] = Index {
        l: x * (1. / xt - 1. / xc) + y * (1. / yt - 1. / yc),
        q: a * a + b * b - a * b + shear,
    };
    f
}

pub fn analyze_laminate(spec: &LaminateSpec) -> Result<LaminateReport, &'static str> {
    use FailureMode::*;
    let abd = assemble_abd(&spec.plies)?;
    let h = abd.thickness_mm;
    let u = solve(&abd, spec)?;
    if !positive(spec.target_load_factor)
        || !u
            .into_iter()
            .chain(spec.transverse_n_per_mm)
            .chain([spec.peel_mpa])
            .all(f64::is_finite)
    {
        return Err("Invalid laminate loading or target");
    }
    let mut z = -0.5 * h;
    let mut critical = None;
    let mut worst = 0.;
    let mut hashin_first_ply = None;
    let mut hashin_worst = 0.;
    let mut stresses = Vec::new();
    for (i, p) in spec.plies.iter().enumerate() {
        let top = z + p.thickness_mm;
        let q = p.material.reduced()?;
        let (sin, cos) = p.angle_deg.to_radians().sin_cos();
        for (j, pos) in [z, top].into_iter().enumerate() {
            let global = std::array::from_fn(|k| u[k] + pos * u[k + 3]);
            let local = mul(q, mul(p.rotation(), global));
            let [tx, ty] = spec
                .transverse_n_per_mm
                .map(|v| 1.5 * v / h * (1. - (2. * pos / h).powi(2)).max(0.));
            let [zt, s13, s23] = p.material.interface_mpa;
            let internal = i + j > 0 && i + j < spec.plies.len();
            // Ye-style quadratic traction interaction; compression closes the interface.
            let delam = internal.then(|| {
                (spec.peel_mpa.max(0.) / zt).powi(2)
                    + ((cos * tx + sin * ty) / s13).powi(2)
                    + ((cos * ty - sin * tx) / s23).powi(2)
            });
            let indices = in_plane(p.material, local);
            let modes = [
                FiberTension,
                FiberCompression,
                MatrixTension,
                MatrixCompression,
                TsaiWu,
                Delamination,
            ];
            for (mode, index) in modes.into_iter().zip(indices.into_iter().chain([Index {
                l: 0.,
                q: delam.unwrap_or(0.),
            }])) {
                let risk = index.inverse_reserve();
                if !risk.is_finite() {
                    return Err("Non-finite failure index");
                }
                if !matches!(mode, TsaiWu | Delamination) && risk > hashin_worst {
                    hashin_worst = risk;
                    hashin_first_ply = Some(HashinOnset {
                        ply: i,
                        mode,
                        load_factor: 1. / risk,
                    });
                }
                if risk > worst {
                    worst = risk;
                    critical = Some((i, mode));
                }
            }
            stresses.push(PlyStress {
                ply: i,
                z_mm: pos,
                local_mpa: local,
                shear_xz_yz_mpa: [tx, ty],
                tsai_wu: indices[4].value(),
                hashin: std::array::from_fn(|k| indices[k].value()),
                delamination: delam,
            });
        }
        z = top;
    }
    let mut diagnostics = Vec::new();
    if let Some((i, mode)) = critical
        && worst * spec.target_load_factor > 1.
    {
        diagnostics.push(Diagnostic::new(
            DELAM,
            format!(
                "Ply {i} {mode:?} reserve {:.4} below target {}",
                1. / worst,
                spec.target_load_factor
            ),
        ));
    }
    Ok(LaminateReport {
        abd,
        midplane_strain: [u[0], u[1], u[2]],
        curvature_per_mm: [u[3], u[4], u[5]],
        stresses,
        first_ply_load_factor: critical.map(|_| 1. / worst),
        critical_ply: critical.map(|c| c.0),
        critical_mode: critical.map(|c| c.1),
        hashin_first_ply,
        diagnostics,
    })
}
