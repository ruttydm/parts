//! Directional conduction in a periodic solid, with adiabatic pores.
//! The network solves for a periodic temperature fluctuation on top of a
//! unit macroscopic gradient. Conductances use physical face area / length.
use super::{positive, surface::Surface};
use crate::{
    Aabb, SceneMesh, TpmsKind, TpmsSpec, Vec3, eval_tpms_field, generate_tpms_lattice_mesh,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalLatticeKind {
    FinStrut,
    Gyroid,
    SchwarzP,
}

#[derive(Debug, Clone, Copy)]
pub struct ThermalLatticeSpec {
    pub kind: ThermalLatticeKind,
    pub cells: [usize; 3],
    pub flux_axis: Vec3,
    pub cell_size_mm: f64,
    pub stretch: f64,
    /// Nominal sheet fraction for TPMS. Fin-strut uses fixed section ratios.
    pub sheet_density: f64,
    pub solid_conductivity_w_mk: f64,
    pub density_g_cm3: f64,
}

impl Default for ThermalLatticeSpec {
    fn default() -> Self {
        Self {
            kind: ThermalLatticeKind::FinStrut,
            cells: [2, 2, 2],
            flux_axis: Vec3::X,
            cell_size_mm: 10.,
            stretch: 4.,
            sheet_density: 0.35,
            solid_conductivity_w_mk: 200.,
            density_g_cm3: 2.7,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ThermalLatticeReport {
    pub mesh: SceneMesh,
    pub flux_axis: Vec3,
    pub k_parallel_w_mk: f64,
    pub k_perpendicular_w_mk: f64,
    /// World coordinates, K = k_perp I + (k_parallel-k_perp) d d^T.
    pub conductivity_w_mk: [[f64; 3]; 3],
    pub anisotropy_ratio: f64,
    /// Measured solid volume / oriented pad envelope volume.
    pub relative_density: f64,
    pub envelope_volume_mm3: f64,
}

const N: usize = 20;
const SIZE: f32 = 10.;

fn tpms_spec(s: &ThermalLatticeSpec) -> TpmsSpec {
    TpmsSpec {
        kind: if s.kind == ThermalLatticeKind::Gyroid {
            TpmsKind::Gyroid
        } else {
            TpmsKind::SchwarzP
        },
        cell_size_mm: SIZE,
        min_density: s.sheet_density as f32,
        max_density: s.sheet_density as f32,
        resolution_mm: SIZE / N as f32,
        skin_thickness_mm: 0.,
    }
}

// Longitudinal square fins occupy 40% of pitch on each transverse axis.
// Cross-ties are 10% wide. Keep every interface aligned with the network.
fn fin([x, y, z]: [usize; 3]) -> bool {
    let thin = |i: usize| (9..11).contains(&(i % N));
    let thick = |i: usize| (6..14).contains(&(i % N));
    thick(y) && thick(z) || thin(x) && (thin(y) || thin(z))
}

fn boundary(s: &ThermalLatticeSpec) -> Result<Surface, String> {
    if s.kind == ThermalLatticeKind::FinStrut {
        let planes = s.cells.map(|count| {
            (0..=N * count)
                .map(|i| i as f64 * SIZE as f64 / N as f64)
                .collect::<Vec<_>>()
        });
        return Ok(Surface::grid([&planes[0], &planes[1], &planes[2]], fin));
    }
    let bounds = Aabb {
        min: Vec3::ZERO,
        max: Vec3::from_array(s.cells.map(|v| v as f32 * SIZE)),
    };
    let (mesh, report) =
        generate_tpms_lattice_mesh(bounds, &tpms_spec(s), &[], None, "thermal-sheet");
    if !report.is_manifold {
        return Err("#SOLID! unresolved TPMS boundary".into());
    }
    Ok(Surface {
        points: mesh
            .vertices
            .iter()
            .map(|v| Vec3::from_array(v.pos))
            .collect(),
        triangles: mesh.indices.as_chunks::<3>().0.to_vec(),
    })
}

struct Link {
    a: usize,
    b: usize,
    axis: usize,
    g: f64,
}

struct Network {
    links: Vec<Link>,
    nodes: usize,
    spacing: [f64; 3],
}

impl Network {
    fn new(s: &ThermalLatticeSpec) -> Self {
        let mut ids = vec![usize::MAX; N * N * N];
        let index = |[i, j, k]: [usize; 3]| i % N + N * (j % N + N * (k % N));
        let spec = tpms_spec(s);
        let mut solids = vec![];
        let bounds = Aabb {
            min: Vec3::new(-SIZE, -SIZE, -SIZE),
            max: Vec3::new(2. * SIZE, 2. * SIZE, 2. * SIZE),
        };
        for i in 0..N {
            for j in 0..N {
                for k in 0..N {
                    let p = [i, j, k];
                    let solid = if s.kind == ThermalLatticeKind::FinStrut {
                        fin(p)
                    } else {
                        let center =
                            Vec3::from_array(p.map(|u| (u as f32 + 0.5) * SIZE / N as f32));
                        eval_tpms_field(center, bounds, &spec, &[], None) <= 0.
                    };
                    if solid {
                        ids[index(p)] = solids.len();
                        solids.push(p);
                    }
                }
            }
        }
        // Normalize the transverse voxel pitch and solid conductivity to one.
        let spacing = [s.stretch, 1., 1.];
        let mut links = vec![];
        for (a, &p) in solids.iter().enumerate() {
            for axis in 0..3 {
                let mut neighbor = p;
                neighbor[axis] += 1;
                let b = ids[index(neighbor)];
                if b != usize::MAX {
                    links.push(Link {
                        a,
                        b,
                        axis,
                        g: s.stretch / spacing[axis].powi(2),
                    });
                }
            }
        }
        Self {
            links,
            nodes: solids.len(),
            spacing,
        }
    }

    fn conductivity(&self, axis: usize) -> Result<f64, String> {
        let mut rhs = vec![0.; self.nodes];
        let delta = |link: &Link| {
            if axis == link.axis {
                self.spacing[axis]
            } else {
                0.
            }
        };
        for link in &self.links {
            let flux = link.g * delta(link);
            rhs[link.a] += flux;
            rhs[link.b] -= flux;
        }
        // CG starts in the zero-mean subspace of the graph Laplacian.
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let mut temp = vec![0.; self.nodes];
        let mut direction = rhs.clone();
        let mut product = vec![0.; self.nodes];
        let mut rr = dot(&rhs, &rhs);
        let tolerance = 1e-16 * rr;
        for _ in 0..1600 {
            if rr <= tolerance {
                break;
            }
            product.fill(0.);
            for e in &self.links {
                let v = e.g * (direction[e.a] - direction[e.b]);
                product[e.a] += v;
                product[e.b] -= v;
            }
            let alpha = rr / dot(&direction, &product);
            for i in 0..self.nodes {
                temp[i] += alpha * direction[i];
                rhs[i] -= alpha * product[i];
            }
            let next = dot(&rhs, &rhs);
            for i in 0..self.nodes {
                direction[i] = rhs[i] + next / rr * direction[i];
            }
            rr = next;
        }
        if !rr.is_finite() || rr > tolerance {
            return Err("#APPROX! thermal network failed to converge".into());
        }
        let energy = self
            .links
            .iter()
            .map(|e| e.g * (temp[e.b] - temp[e.a] + delta(e)).powi(2))
            .sum::<f64>();
        Ok(energy / (N.pow(3) as f64 * self.spacing[0]))
    }
}

pub fn generate_thermal_lattice(s: &ThermalLatticeSpec) -> Result<ThermalLatticeReport, String> {
    positive(&[s.cell_size_mm, s.solid_conductivity_w_mk, s.density_g_cm3])?;
    if !(1.0..=12.0).contains(&s.stretch)
        || !(0.25..=0.65).contains(&s.sheet_density)
        || s.cells.iter().any(|&v| !(1..=4).contains(&v))
        || s.cells.iter().product::<usize>() > 16
        || !s.flux_axis.len().is_finite()
        || s.flux_axis.len() <= 1e-7
    {
        return Err("#UNIT! invalid flux axis, sheet density, stretch or cell count".into());
    }
    let net = Network::new(s);
    let par = net.conductivity(0)? * s.solid_conductivity_w_mk;
    // Both transverse axes are equivalent by fourfold symmetry.
    let perp = net.conductivity(1)? * s.solid_conductivity_w_mk;
    positive(&[par, perp])?;
    let x = s.flux_axis.normalize();
    let reference = if x.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let y = reference.cross(x).normalize();
    let z = x.cross(y);
    let mut surface = boundary(s)?;
    for v in &mut surface.points {
        *v = x
            .scale(v.x * s.stretch as f32)
            .add(y.scale(v.y))
            .add(z.scale(v.z))
            .scale(s.cell_size_mm as f32 / SIZE);
    }
    let mesh = surface.finish("heat-spreader", s.density_g_cm3)?;
    let envelope = s.cell_size_mm.powi(3) * s.stretch * s.cells.iter().product::<usize>() as f64;
    let relative_density = mesh.parts[0].volume_mm3 as f64 / envelope;
    let d = x.to_array().map(f64::from);
    let conductivity_w_mk = std::array::from_fn(|i| {
        std::array::from_fn(|j| (if i == j { perp } else { 0. }) + (par - perp) * d[i] * d[j])
    });
    Ok(ThermalLatticeReport {
        mesh,
        flux_axis: x,
        k_parallel_w_mk: par,
        k_perpendicular_w_mk: perp,
        conductivity_w_mk,
        anisotropy_ratio: par / perp,
        relative_density,
        envelope_volume_mm3: envelope,
    })
}
