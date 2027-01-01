use parts_geom::{MeshBvh, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct TraceSpec {
    pub rays_per_part: usize,
    /// Number of area samples per part for each direct sunlight direction.
    pub sun_samples: usize,
    pub seed: u64,
}

impl Default for TraceSpec {
    fn default() -> Self {
        Self {
            rays_per_part: 4096,
            sun_samples: 64,
            seed: 5973,
        }
    }
}

/// 'space' includes all unobstructed directions, even those subtended by
/// a planet. The orbital boundary condition partitions these directions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ViewFactors {
    pub part_ids: Vec<u32>,
    pub areas_m2: Vec<f64>,
    pub f: Vec<Vec<f64>>,
    pub space: Vec<f64>,
}

impl ViewFactors {
    pub fn validate(&self) -> Result<(), String> {
        let n = self.f.len();
        if n == 0
            || self.areas_m2.len() != n
            || self.part_ids.len() != n
            || self.space.len() != n
            || self.f.iter().any(|r| r.len() != n)
            || self.areas_m2.iter().any(|&a| !a.is_finite() || a <= 0.)
        {
            return Err("invalid area or view-factor dimensions".into());
        }
        for (i, row) in self.f.iter().enumerate() {
            if row
                .iter()
                .chain([&self.space[i]])
                .any(|x| !(0. ..=1.).contains(x))
                || (row.iter().sum::<f64>() + self.space[i] - 1.).abs() > 1e-12
            {
                return Err(format!("view factor closure failed at row {i}"));
            }
            for (j, &f) in row.iter().enumerate() {
                let (a, b) = (self.areas_m2[i], self.areas_m2[j]);
                if (a * f - b * self.f[j][i]).abs() > 1e-12 * a.max(b) {
                    return Err(format!("nonreciprocal view factors {i}, {j}"));
                }
            }
        }
        Ok(())
    }

    // Work in exchange areas, so scaling either side of an overfilled
    // pair never breaks reciprocity. For a fully occluded patch place
    // residual sampling error in self-view, avoiding a fictitious sink.
    fn project(&mut self) {
        let a = &self.areas_m2;
        let f = &mut self.f;
        for i in 0..a.len() {
            for j in 0..=i {
                let pair = 0.5 * (a[i] * f[i][j] + a[j] * f[j][i]);
                f[i][j] = pair;
                f[j][i] = pair;
            }
        }
        let scale: Vec<_> = f
            .iter()
            .zip(a)
            .map(|(r, &area)| (area / r.iter().sum::<f64>()).min(1.))
            .collect();
        for (i, row) in f.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (*v * scale[i].min(scale[j]) / a[i]).min(1.);
            }
            let residual = (1. - row.iter().sum::<f64>()).max(0.);
            if self.space[i] == 0. {
                row[i] += residual;
            } else {
                self.space[i] = residual;
            }
        }
    }
}

struct Triangle {
    p: Vec3,
    u: Vec3,
    v: Vec3,
    normal: Vec3,
    cumulative_mm2: f64,
}

#[derive(Default)]
struct Patch {
    triangles: Vec<Triangle>,
    area_mm2: f64,
}

impl Patch {
    fn sample(&self, k: u64) -> (Vec3, Vec3) {
        let area = halton(k, 2) * self.area_mm2;
        let i = self.triangles.partition_point(|t| t.cumulative_mm2 < area);
        let t = &self.triangles[i];
        let r = halton(k, 3).sqrt() as f32;
        let s = halton(k, 5) as f32;
        (
            t.p.add(t.u.scale(r * (1. - s))).add(t.v.scale(r * s)),
            t.normal,
        )
    }
}

pub(super) struct Tracer {
    bvh: MeshBvh,
    patches: BTreeMap<u32, Patch>,
    offset_mm: f32,
    spec: TraceSpec,
}

/// One opaque patch per part. Triangle normals follow the CAD vertex
/// normals where supplied, otherwise the right-hand winding rule.
pub fn trace_view_factors(mesh: &SceneMesh, spec: TraceSpec) -> Result<ViewFactors, String> {
    Ok(Tracer::new(mesh, spec)?.trace(1.)?.0)
}

impl Tracer {
    pub fn new(mesh: &SceneMesh, spec: TraceSpec) -> Result<Self, String> {
        if spec.rays_per_part == 0
            || !mesh.indices.len().is_multiple_of(3)
            || mesh
                .vertices
                .iter()
                .any(|v| v.pos.iter().chain(&v.normal).any(|x| !x.is_finite()))
        {
            return Err("invalid mesh or zero radiation rays".into());
        }
        let mut patches = BTreeMap::<u32, Patch>::new();
        let mut extent = 1_f32;
        for tri in mesh.indices.as_chunks::<3>().0 {
            if tri.iter().any(|&i| i as usize >= mesh.vertices.len()) {
                return Err("vertex index out of bounds".into());
            }
            let [a, b, c] = tri.map(|i| mesh.vertices[i as usize]);
            if a.part_id != b.part_id || a.part_id != c.part_id {
                return Err("triangle spans different thermal nodes".into());
            }
            let [p, q, r] = [a, b, c].map(|v| Vec3::from_array(v.pos));
            let (u, v) = (q.sub(p), r.sub(p));
            let cross = u.cross(v);
            let len = cross.len();
            if !len.is_finite() {
                return Err("nonfinite triangle area".into());
            }
            if len < 1e-8 {
                continue;
            } // Match MeshBvh's degeneracy threshold.
            extent = extent.max(p.len()).max(q.len()).max(r.len());
            let mut normal = cross.scale(len.recip());
            if normal.dot(Vec3::from_array(a.normal)) < 0. {
                normal = normal.scale(-1.);
            }
            let patch = patches.entry(a.part_id).or_default();
            patch.area_mm2 += 0.5 * f64::from(len);
            patch.triangles.push(Triangle {
                p,
                u,
                v,
                normal,
                cumulative_mm2: patch.area_mm2,
            });
        }
        if patches.is_empty()
            || mesh
                .vertices
                .iter()
                .any(|v| !patches.contains_key(&v.part_id))
        {
            return Err("missing nondegenerate radiating geometry".into());
        }
        Ok(Self {
            bvh: MeshBvh::from_scene(mesh),
            patches,
            offset_mm: 8. * f32::EPSILON * extent,
            spec,
        })
    }

    fn hit(&self, p: Vec3, n: Vec3, dir: Vec3) -> Option<u32> {
        self.bvh
            .ray_cast(
                p.add(n.scale(self.offset_mm)),
                dir,
                self.offset_mm,
                f32::INFINITY,
            )
            .map(|h| h.part_id)
    }

    // Deterministic disjoint Halton subsequences for successive patches.
    fn start(&self, i: usize) -> u64 {
        1 + self.spec.seed % 1_000_003
            + (i as u64) * self.spec.rays_per_part.max(self.spec.sun_samples) as u64
    }

    pub fn trace(&self, nadir_cos: f64) -> Result<(ViewFactors, Vec<f64>), String> {
        let part_ids: Vec<_> = self.patches.keys().copied().collect();
        let n = part_ids.len();
        let mut view = ViewFactors {
            part_ids,
            areas_m2: self.patches.values().map(|p| p.area_mm2 * 1e-6).collect(),
            f: vec![vec![0.; n]; n],
            space: vec![0.; n],
        };
        let mut planet = vec![0.; n];
        let count = self.spec.rays_per_part;
        for (i, patch) in self.patches.values().enumerate() {
            for sample in 0..count {
                let k = self.start(i) + sample as u64;
                let (p, normal) = patch.sample(k);
                let dir = hemisphere(k, normal);
                if let Some(id) = self.hit(p, normal, dir) {
                    let j = view
                        .part_ids
                        .binary_search(&id)
                        .map_err(|_| "unknown BVH patch")?;
                    view.f[i][j] += 1.;
                } else {
                    view.space[i] += 1.;
                    if -f64::from(dir.z) > nadir_cos {
                        planet[i] += 1.;
                    }
                }
            }
            if view.space[i] > 0. {
                planet[i] /= view.space[i];
            }
            for f in &mut view.f[i] {
                *f /= count as f64;
            }
        }
        view.project();
        view.validate()?;
        for (p, s) in planet.iter_mut().zip(&view.space) {
            *p *= s;
        }
        Ok((view, planet))
    }

    /// Area mean of max(n·sun,0) with shadow rays and common sample
    /// locations across phases to reduce time-dependent sampling noise.
    pub fn sunlight(&self, sun: Vec3) -> Vec<f64> {
        self.patches
            .values()
            .enumerate()
            .map(|(i, patch)| {
                let mut sum = 0.;
                for sample in 0..self.spec.sun_samples {
                    let (p, n) = patch.sample(self.start(i) + sample as u64);
                    let cos = n.dot(sun);
                    if cos > 0. && self.hit(p, n, sun).is_none() {
                        sum += f64::from(cos.min(1.));
                    }
                }
                sum / self.spec.sun_samples as f64
            })
            .collect()
    }
}

fn halton(mut k: u64, base: u64) -> f64 {
    let inv = 1. / base as f64;
    let mut place = inv;
    let mut value = 0.;
    while k > 0 {
        value += (k % base) as f64 * place;
        place *= inv;
        k /= base;
    }
    value
}

fn hemisphere(k: u64, n: Vec3) -> Vec3 {
    let axis = if n.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let u = n.cross(axis).normalize();
    let v = n.cross(u);
    let r2 = halton(k, 7);
    let (sin, cos) = (TAU * halton(k, 11)).sin_cos();
    u.scale((r2.sqrt() * cos) as f32)
        .add(v.scale((r2.sqrt() * sin) as f32))
        .add(n.scale((1. - r2).sqrt() as f32))
}
