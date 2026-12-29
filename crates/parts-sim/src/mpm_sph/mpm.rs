//! Quadratic MLS transfers on a Cartesian background grid. Free surfaces
//! use a complete 3³ stencil, including ghost nodes outside contact planes.
use super::constitutive::*;
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use parts_lang::PartDoc;
use std::array::from_fn;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Contact {
    Sticky,
    Separating,
}
#[derive(Clone, Copy, Debug)]
pub struct MpmSpec {
    pub material: MpmMaterial,
    pub initial_velocity_m_s: Vector,
    pub gravity_m_s2: Vector,
    pub floor: Contact,
    /// Optional symmetric box about x=y=0. Top remains open.
    pub walls: Option<(f64, Contact)>,
    /// Horizontal hopper plate with a centered circular outlet. The tuple
    /// gives (height, radius) in metres. Zero radius closes the gate.
    pub hopper_m: Option<(f64, f64)>,
    /// Initial height above z=0 for mesh and block simulations.
    pub gap_m: f64,
    /// Samples along the longest mesh axis.
    pub resolution: usize,
    pub grid_spacing_m: f64,
    /// Steps are shortened to the acoustic CFL limit as needed.
    pub max_dt_s: f64,
    pub duration_s: f64,
    /// Uniform internal pressure (negative hydrostatic stress) for inflation.
    pub inflation_pa: f64,
    pub shatter_damage: f64,
    pub shatter_fraction: f64,
}
impl Default for MpmSpec {
    fn default() -> Self {
        Self {
            material: MpmMaterial::default(),
            initial_velocity_m_s: [0., 0., -8.],
            gravity_m_s2: [0., 0., -9.81],
            floor: Contact::Separating,
            walls: None,
            hopper_m: None,
            gap_m: 0.003,
            resolution: 10,
            grid_spacing_m: 0.005,
            max_dt_s: 0.0001,
            duration_s: 0.002,
            inflation_pa: 0.,
            shatter_damage: 0.85,
            shatter_fraction: 0.15,
        }
    }
}
#[derive(Clone, Debug)]
pub struct MpmParticle {
    pub reference_m: Vector,
    pub position_m: Vector,
    pub velocity_m_s: Vector,
    pub affine: Mat3,
    pub elastic_f: Mat3,
    pub damage: f64,
    pub peak_strain: f64,
}
#[derive(Debug, Default)]
pub struct MpmReport {
    pub particles: Vec<MpmParticle>,
    pub vertex_damage_01: Vec<f32>,
    pub peak_damage: f64,
    /// Particles with at least 75% tensile stiffness loss.
    pub fractured_particles: usize,
    pub fractured_fraction: f64,
    pub peak_upward_com_m_s: f64,
    pub final_rms_speed_m_s: f64,
    pub steps: usize,
    pub elapsed_s: f64,
    pub diagnostics: Vec<&'static str>,
}

#[derive(Default, Clone, Copy)]
struct Node {
    mass: f64,
    v: Vector,
}
#[derive(Clone, Copy)]
struct Stencil {
    base: [i32; 3],
    w: [Vector; 3],
    f: Vector,
}
impl Stencil {
    fn new(x: Vector, h: f64) -> Self {
        let base = x.map(|t| (t / h - 0.5).floor() as i32);
        let f: Vector = from_fn(|i| x[i] / h - f64::from(base[i]));
        let w = f.map(|d| {
            [
                0.5 * (1.5 - d).powi(2),
                0.75 - (d - 1.).powi(2),
                0.5 * (d - 0.5).powi(2),
            ]
        });
        Self { base, w, f }
    }
    fn visit(self, g: &Layout, mut fun: impl FnMut(usize, f64, Vector)) {
        let b = g.index(self.base);
        for z in 0..3 {
            for y in 0..3 {
                for x in 0..3 {
                    let i = b + x + g.n[0] * (y + g.n[1] * z);
                    let w = self.w[0][x] * self.w[1][y] * self.w[2][z];
                    let r = [
                        x as f64 - self.f[0],
                        y as f64 - self.f[1],
                        z as f64 - self.f[2],
                    ];
                    fun(i, w, r);
                }
            }
        }
    }
}
struct Layout {
    lo: [i32; 3],
    n: [usize; 3],
}
impl Layout {
    fn index(&self, x: [i32; 3]) -> usize {
        let [i, j, k]: [usize; 3] = from_fn(|d| (x[d] - self.lo[d]) as usize);
        i + self.n[0] * (j + self.n[1] * k)
    }
    fn coords(&self, i: usize) -> Vector {
        let [nx, ny, _] = self.n;
        let idx = [i % nx, (i / nx) % ny, i / (nx * ny)];
        from_fn(|k| idx[k] as f64 + f64::from(self.lo[k]))
    }
}

fn contact(v: &mut Vector, d: usize, sign: f64, law: Contact) {
    if law == Contact::Sticky {
        *v = [0.; 3]
    } else if v[d] * sign < 0. {
        v[d] = 0.
    }
}

#[derive(Default)]
struct Grid {
    nodes: Vec<Node>,
    stencils: Vec<Stencil>,
}
impl Grid {
    fn advance(
        &mut self,
        particles: &mut [MpmParticle],
        tau: &mut [Mat3],
        s: &MpmSpec,
        dt: f64,
        pitch: f64,
    ) -> Option<()> {
        let h = s.grid_spacing_m;
        let rho = s.material.density_kg_m3;
        let mass = rho * pitch.powi(3);
        let mut lo = [i32::MAX; 3];
        let mut hi = [i32::MIN; 3];
        self.stencils.clear();
        for p in particles.iter() {
            if p.position_m
                .iter()
                .any(|a| !(a / h).is_finite() || (a / h).abs() > 1e8)
            {
                return None;
            }
            let st = Stencil::new(p.position_m, h);
            for d in 0..3 {
                lo[d] = lo[d].min(st.base[d]);
                hi[d] = hi[d].max(st.base[d] + 2)
            }
            self.stencils.push(st);
        }
        let layout = Layout {
            lo,
            n: from_fn(|d| (hi[d] - lo[d] + 1) as usize),
        };
        let count = layout.n.into_iter().try_fold(1usize, usize::checked_mul)?;
        if count > 4_000_000 {
            return None;
        }
        self.nodes.clear();
        self.nodes.resize(count, Node::default());
        // P2G with Dp = h² I / 4. tau is P Fᵀ, r is measured in cells.
        for ((p, st), stress) in particles.iter().zip(&self.stencils).zip(tau.iter()) {
            let a: Mat3 =
                from_fn(|i| from_fn(|j| h * p.affine[i][j] - 4. * dt / (rho * h) * stress[i][j]));
            st.visit(&layout, |idx, w, r| {
                let node = &mut self.nodes[idx];
                node.mass += w * mass;
                for (i, row) in a.iter().enumerate() {
                    node.v[i] += w * mass * (p.velocity_m_s[i] + dot(*row, r))
                }
            });
        }
        for (i, node) in self.nodes.iter_mut().enumerate() {
            if node.mass <= 0. {
                continue;
            }
            for (v, g) in node.v.iter_mut().zip(s.gravity_m_s2) {
                *v = *v / node.mass + dt * g
            }
            let pos = layout.coords(i);
            if pos[2] <= 0. {
                contact(&mut node.v, 2, 1., s.floor)
            }
            // Rasterize the hopper plate onto two layers of grid nodes,
            // leaving an open path through the central aperture.
            if let Some((height, radius)) = s.hopper_m {
                let dz = height / h - pos[2];
                if (0.0..2.).contains(&dz) && pos[0].hypot(pos[1]) * h >= radius {
                    contact(&mut node.v, 2, 1., s.floor)
                }
            }
            if let Some((half, law)) = s.walls {
                for (d, x) in pos[..2].iter().enumerate() {
                    if x.abs() * h >= half {
                        contact(&mut node.v, d, -x.signum(), law)
                    }
                }
            }
        }
        for ((p, st), stress) in particles.iter_mut().zip(&self.stencils).zip(tau) {
            let mut v = [0.; 3];
            let mut c = [[0.; 3]; 3];
            st.visit(&layout, |idx, w, r| {
                for (d, vel) in self.nodes[idx].v.into_iter().enumerate() {
                    v[d] += w * vel;
                    for (entry, offset) in c[d].iter_mut().zip(r) {
                        *entry += 4. * w * vel * offset / h
                    }
                }
            });
            let inc = from_fn(|i| from_fn(|j| IDENTITY[i][j] + dt * c[i][j]));
            let f = mat_mul(inc, p.elastic_f);
            let state = constitutive_update(f, s.material, p.damage, pitch)?;
            p.elastic_f = state.elastic_f;
            p.damage = state.damage;
            p.peak_strain = p.peak_strain.max(state.equivalent_strain);
            let j = determinant(p.elastic_f);
            *stress = state.cauchy.map(|row| row.map(|x| x * j));
            for d in 0..3 {
                stress[d][d] -= s.inflation_pa * j;
                p.position_m[d] += dt * v[d];
            }
            p.affine = c;
            p.velocity_m_s = v;
        }
        Some(())
    }
}
fn valid(s: &MpmSpec) -> bool {
    let pos = |x: f64| x.is_finite() && x > 0.;
    s.material.valid()
        && pos(s.grid_spacing_m)
        && pos(s.max_dt_s)
        && pos(s.duration_s)
        && pos(s.shatter_damage)
        && s.shatter_damage <= 1.
        && pos(s.shatter_fraction)
        && s.shatter_fraction <= 1.
        && s.gap_m.is_finite()
        && s.gap_m >= 0.
        && s.inflation_pa.is_finite()
        && s.walls.is_none_or(|(w, _)| pos(w))
        && s.hopper_m
            .is_none_or(|(z, r)| pos(z) && r.is_finite() && r >= 0.)
        && s.gravity_m_s2
            .iter()
            .chain(&s.initial_velocity_m_s)
            .all(|x| x.is_finite())
}
fn error(code: &'static str) -> MpmReport {
    MpmReport {
        diagnostics: vec![code],
        ..Default::default()
    }
}
/// Equal-volume particles. Each input point represents pitch_m³ of material.
pub fn simulate_mpm_particles(points: &[Vector], pitch_m: f64, s: &MpmSpec) -> MpmReport {
    if points.is_empty()
        || !pitch_m.is_finite()
        || pitch_m <= 0.
        || !valid(s)
        || !points.iter().flatten().all(|x| x.is_finite())
    {
        return error("#INPUT!");
    }
    let mut report = MpmReport {
        particles: points
            .iter()
            .map(|&x| MpmParticle {
                reference_m: x,
                position_m: x,
                velocity_m_s: s.initial_velocity_m_s,
                affine: [[0.; 3]; 3],
                elastic_f: IDENTITY,
                damage: 0.,
                peak_strain: 0.,
            })
            .collect(),
        ..Default::default()
    };
    let mut grid = Grid::default();
    let mut tau = vec![diagonal([-s.inflation_pa; 3]); points.len()];
    let wave = ((s.material.lambda_pa + 2. * s.material.mu_pa + s.inflation_pa.abs())
        / s.material.density_kg_m3)
        .sqrt();
    let n = points.len() as f64;
    while report.elapsed_s < s.duration_s {
        let vmax = report
            .particles
            .iter()
            .map(|p| norm(p.velocity_m_s))
            .fold(0., f64::max);
        let dt = s
            .max_dt_s
            .min(0.35 * s.grid_spacing_m / (wave + vmax))
            .min(s.duration_s - report.elapsed_s);
        if report.steps >= 100_000
            || dt <= 0.
            || grid
                .advance(&mut report.particles, &mut tau, s, dt, pitch_m)
                .is_none()
        {
            report.diagnostics.push("#UNSTABLE!");
            break;
        }
        report.steps += 1;
        report.elapsed_s += dt;
        let up = report
            .particles
            .iter()
            .map(|p| p.velocity_m_s[2])
            .sum::<f64>()
            / n;
        report.peak_upward_com_m_s = report.peak_upward_com_m_s.max(up);
    }
    let mut v2 = 0.;
    for p in &report.particles {
        report.peak_damage = report.peak_damage.max(p.damage);
        report.fractured_particles += usize::from(p.damage >= 0.5);
        v2 += dot(p.velocity_m_s, p.velocity_m_s);
    }
    report.final_rms_speed_m_s = (v2 / n).sqrt();
    report.fractured_fraction = report.fractured_particles as f64 / n;
    if report.peak_damage >= s.shatter_damage || report.fractured_fraction >= s.shatter_fraction {
        report.diagnostics.push("#SHATTER!")
    }
    report
}
/// Uniform column or block centered above the floor.
pub fn simulate_mpm_block(counts: [usize; 3], pitch_m: f64, s: &MpmSpec) -> MpmReport {
    let [nx, ny, nz] = counts;
    if counts.contains(&0) || nx.saturating_mul(ny).saturating_mul(nz) > 1_000_000 {
        return error("#INPUT!");
    }
    let mut points = Vec::with_capacity(nx * ny * nz);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                points.push([
                    (i as f64 + 0.5 - nx as f64 / 2.) * pitch_m,
                    (j as f64 + 0.5 - ny as f64 / 2.) * pitch_m,
                    s.gap_m + (k as f64 + 0.5) * pitch_m,
                ])
            }
        }
    }
    simulate_mpm_particles(&points, pitch_m, s)
}

/// Sample the union of scene solids in millimeters, then solve in SI. The
/// explicit spec supplies one material for the whole assembly. Project onto
/// the undeformed mesh by nearest material point.
pub fn simulate_mpm_impact(_doc: &PartDoc, mesh: &SceneMesh, s: &MpmSpec) -> MpmReport {
    if !valid(s) || !mesh.bounds.is_valid() || !(1..=64).contains(&s.resolution) {
        return error("#INPUT!");
    }
    let bvhs: Vec<_> = mesh
        .parts
        .iter()
        .map(|p| MeshBvh::from_part(mesh, p.part_id))
        .filter(|b| !b.is_empty())
        .collect();
    let size = mesh.bounds.size().to_array().map(f64::from);
    let min = mesh.bounds.min.to_array().map(f64::from);
    let pitch = size.into_iter().fold(0., f64::max) / s.resolution as f64;
    if bvhs.is_empty() || !pitch.is_finite() || pitch <= 0. {
        return error("#SOLID!");
    }
    let counts = size.map(|x| (x / pitch).round().max(1.) as usize);
    let to_world = |a: Vector| {
        [
            (a[0] - min[0] - size[0] / 2.) * 0.001,
            (a[1] - min[1] - size[1] / 2.) * 0.001,
            (a[2] - min[2]) * 0.001 + s.gap_m,
        ]
    };
    let mut points = Vec::new();
    for z in 0..counts[2] {
        for y in 0..counts[1] {
            for x in 0..counts[0] {
                let a =
                    from_fn(|i| min[i] + ([x, y, z][i] as f64 + 0.5) * size[i] / counts[i] as f64);
                if bvhs
                    .iter()
                    .any(|b| b.point_inside(Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32)))
                {
                    points.push(to_world(a))
                }
            }
        }
    }
    if points.is_empty() {
        return error("#SOLID!");
    }
    let volume = (0..3).map(|i| size[i] / counts[i] as f64).product::<f64>();
    let mut report = simulate_mpm_particles(&points, volume.cbrt() * 0.001, s);
    for vertex in &mesh.vertices {
        let x = to_world(vertex.pos.map(f64::from));
        let mut nearest = f64::INFINITY;
        let mut field = 0.;
        for p in &report.particles {
            let dx = sub(x, p.reference_m);
            let d2 = dot(dx, dx);
            if d2 < nearest {
                nearest = d2;
                field = p.damage.max(p.peak_strain / 3.).clamp(0., 1.) as f32;
            }
        }
        report.vertex_damage_01.push(field);
    }
    report
}
