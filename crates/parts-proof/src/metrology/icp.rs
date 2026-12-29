//! Local rigid registration. A coarse Kabsch step captures tangential motion,
//! followed by linearized normal-distance minimization around the scan centroid.
#![forbid(unsafe_code)]
use super::{PointCloud, ScanDiffOptions};
use parts_geom::{Aabb, MeshBvh, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RigidTransform {
    /// Row-major proper rotation.
    pub rotation: [[f32; 3]; 3],
    pub translation: Vec3,
}
impl Default for RigidTransform {
    fn default() -> Self {
        Self {
            rotation: [Vec3::X, Vec3::Y, Vec3::Z].map(Vec3::to_array),
            translation: Vec3::ZERO,
        }
    }
}
impl RigidTransform {
    pub fn from_axis_angle(axis: Vec3, radians: f32, translation: Vec3) -> Self {
        let k = axis.normalize();
        let (s, c) = radians.sin_cos();
        let rotation = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| {
            v.scale(c)
                .add(v.cross(k).scale(s))
                .add(k.scale(v.dot(k) * (1. - c)))
                .to_array()
        });
        Self {
            rotation,
            translation,
        }
    }
    fn rotate(self, p: Vec3) -> Vec3 {
        Vec3::from_array(self.rotation.map(|row| Vec3::from_array(row).dot(p)))
    }
    pub fn apply(self, p: Vec3) -> Vec3 {
        self.rotate(p).add(self.translation)
    }
    pub fn inverse(self) -> Self {
        let mut inv = Self {
            rotation: std::array::from_fn(|i| self.rotation.map(|r| r[i])),
            translation: Vec3::ZERO,
        };
        inv.translation = inv.rotate(self.translation).scale(-1.);
        inv
    }
    fn after(self, prev: Self) -> Self {
        let transpose = prev.inverse();
        Self {
            rotation: self
                .rotation
                .map(|r| transpose.rotate(Vec3::from_array(r)).to_array()),
            translation: self.apply(prev.translation),
        }
    }
}

#[derive(Clone, Copy)]
struct Triangle {
    corners: [Vec3; 3],
    normal: Vec3,
    face: u32,
}

impl Triangle {
    fn project(self, p: Vec3) -> Vec3 {
        let [a, b, c] = self.corners;
        let mut nearest = a;
        let mut inside = true;
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let edge = v.sub(u);
            let d = p.sub(u);
            if edge.cross(d).dot(self.normal) < 0. {
                inside = false;
            }
            let q = u.add(edge.scale((d.dot(edge) / edge.len_sq()).clamp(0., 1.)));
            if q.sub(p).len_sq() < nearest.sub(p).len_sq() {
                nearest = q;
            }
        }
        if inside {
            p.sub(self.normal.scale(p.sub(a).dot(self.normal)))
        } else {
            nearest
        }
    }
}

struct Target {
    tree: MeshBvh,
    triangles: Vec<Triangle>,
}
#[derive(Clone, Copy)]
pub(super) struct Hit {
    pub p: Vec3,
    pub q: Vec3,
    pub normal: Vec3,
    pub face: u32,
}
impl Hit {
    fn sq(self) -> f32 {
        self.p.sub(self.q).len_sq()
    }
}

impl Target {
    fn new(mesh: &SceneMesh) -> Result<Self, String> {
        let mut filtered = SceneMesh {
            vertices: mesh.vertices.clone(),
            ..Default::default()
        };
        let mut triangles = vec![];
        if !mesh.indices.len().is_multiple_of(3) {
            return Err("incomplete nominal triangle".into());
        }
        // Build both arrays from identical non-degenerate triangles, preserving
        // MeshBvh's input order for query_aabb triangle indices.
        for idx in mesh.indices.as_chunks::<3>().0 {
            if idx.iter().any(|&i| i as usize >= mesh.vertices.len()) {
                return Err("invalid nominal index".into());
            }
            let face = mesh.vertices[idx[0] as usize].face_id;
            if mesh.face_by_id(face).is_some_and(|f| f.is_bought) {
                continue;
            }
            let corners = idx.map(|i| Vec3::from_array(mesh.vertices[i as usize].pos));
            let [a, b, c] = corners;
            let cross = b.sub(a).cross(c.sub(a));
            let len = cross.len();
            if !len.is_finite() {
                return Err("invalid nominal triangle".into());
            }
            if len < 1e-8 {
                continue;
            }
            triangles.push(Triangle {
                corners,
                normal: cross.scale(1. / len),
                face,
            });
            filtered.indices.extend(idx);
        }
        let tree = MeshBvh::from_scene(&filtered);
        if tree.is_empty() || tree.tri_count() != triangles.len() {
            return Err("missing or inconsistent nominal geometry".into());
        }
        Ok(Self { tree, triangles })
    }
    fn nearest(&self, p: Vec3) -> Hit {
        let mut radius = 0.125_f32;
        let mut best = Hit {
            p,
            q: self.triangles[0].corners[0],
            normal: self.triangles[0].normal,
            face: self.triangles[0].face,
        };
        // Once the sphere through the best point fits in the search box,
        // no triangle outside that box can improve the Euclidean distance.
        loop {
            let r = Vec3::new(radius, radius, radius);
            for i in self.tree.query_aabb(Aabb {
                min: p.sub(r),
                max: p.add(r),
            }) {
                let t = self.triangles[i];
                let q = t.project(p);
                if p.sub(q).len_sq() < best.sq() {
                    best = Hit {
                        p,
                        q,
                        normal: t.normal,
                        face: t.face,
                    };
                }
            }
            if best.sq() <= radius * radius {
                return best;
            }
            radius = (radius * 4.).min(best.sq().sqrt() * 1.001);
        }
    }
}

pub(super) fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for i in 0..N {
        let k = (i..N).max_by(|&j, &k| a[j][i].abs().total_cmp(&a[k][i].abs()))?;
        a.swap(i, k);
        b.swap(i, k);
        let d = a[i][i];
        if d.abs() < 1e-11 {
            return None;
        }
        for c in &mut a[i] {
            *c /= d
        }
        b[i] /= d;
        for j in 0..N {
            if i == j {
                continue;
            }
            let f = a[j][i];
            for k in i..N {
                a[j][k] -= f * a[i][k];
            }
            b[j] -= f * b[i];
        }
    }
    b.iter().all(|v| v.is_finite()).then_some(b)
}

pub(super) fn accumulate<const N: usize>(
    a: &mut [[f64; N]; N],
    b: &mut [f64; N],
    row: [f32; N],
    y: f32,
) {
    let row = row.map(f64::from);
    for i in 0..N {
        b[i] += row[i] * f64::from(y);
        for j in 0..N {
            a[i][j] += row[i] * row[j];
        }
    }
}

// Jacobi diagonalization, largest eigenvector first. Also used for PCA planes.
pub(super) fn principal(mut a: [[f64; 3]; 3]) -> [Vec3; 3] {
    let mut v = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..16 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-14 {
                continue;
            }
            let angle = 0.5 * (2. * a[p][q]).atan2(a[p][p] - a[q][q]);
            let (s, c) = angle.sin_cos();
            let rotate = |row: &mut [f64; 3]| {
                (row[p], row[q]) = (row[p] * c + row[q] * s, row[q] * c - row[p] * s);
            };
            for row in a.iter_mut().chain(v.iter_mut()) {
                rotate(row)
            }
            for j in 0..3 {
                (a[p][j], a[q][j]) = (a[p][j] * c + a[q][j] * s, a[q][j] * c - a[p][j] * s);
            }
        }
    }
    let mut order = [0, 1, 2];
    order.sort_by(|&i, &j| a[j][j].total_cmp(&a[i][i]));
    order.map(|i| Vec3::from_array(v.map(|r| r[i] as f32)))
}

pub(super) fn mean(points: impl Iterator<Item = Vec3>) -> Vec3 {
    let mut sum = [0_f64; 3];
    let mut n = 0;
    for p in points {
        n += 1;
        for (v, x) in sum.iter_mut().zip(p.to_array()) {
            *v += x as f64
        }
    }
    Vec3::from_array(sum.map(|x| (x / f64::from(n.max(1))) as f32))
}

// Kabsch SVD: H = sum(q p^T). V diagonalizes H^T H. Form the
// first two left singular vectors via H V and enforce det(R)=+1.
fn kabsch(pairs: &[Hit], p: Vec3) -> Option<RigidTransform> {
    let q = mean(pairs.iter().map(|h| h.q));
    let mut h = [[0_f64; 3]; 3];
    for hit in pairs {
        for (row, x) in h.iter_mut().zip(hit.q.sub(q).to_array()) {
            for (v, y) in row.iter_mut().zip(hit.p.sub(p).to_array()) {
                *v += f64::from(x) * f64::from(y);
            }
        }
    }
    let gram =
        std::array::from_fn(|i| std::array::from_fn(|j| h.iter().map(|r| r[i] * r[j]).sum()));
    let [a, b, _] = principal(gram);
    let mul =
        |x: Vec3| Vec3::from_array(h.map(|row| Vec3::from_array(row.map(|v| v as f32)).dot(x)));
    let u = mul(a);
    let w = u.normalize().cross(mul(b));
    if u.len() < 1e-7 || w.len() < 1e-7 {
        return None;
    }
    let u = u.normalize();
    let w = w.normalize();
    let v = w.cross(u);
    let mut step = RigidTransform {
        rotation: [Vec3::X, Vec3::Y, Vec3::Z].map(|e| {
            a.scale(e.dot(u))
                .add(b.scale(e.dot(v)))
                .add(a.cross(b).scale(e.dot(w)))
                .to_array()
        }),
        translation: Vec3::ZERO,
    };
    step.translation = q.sub(step.rotate(p));
    Some(step)
}

fn plane(pairs: &[Hit], center: Vec3) -> Option<RigidTransform> {
    let mut a = [[0.; 6]; 6];
    let mut b = [0.; 6];
    for h in pairs {
        let n = h.normal;
        let r = h.p.sub(center).cross(n);
        accumulate(
            &mut a,
            &mut b,
            [r.x, r.y, r.z, n.x, n.y, n.z],
            h.q.sub(h.p).dot(n),
        );
    }
    let [x, y, z, dx, dy, dz] = solve(a, b)?.map(|v| v as f32);
    let omega = Vec3::new(x, y, z);
    if omega.len() > 0.4 {
        return None;
    }
    let mut step = RigidTransform::from_axis_angle(omega, omega.len(), Vec3::ZERO);
    step.translation = center.sub(step.rotate(center)).add(Vec3::new(dx, dy, dz));
    Some(step)
}

pub(super) fn register(
    mesh: &SceneMesh,
    scan: &PointCloud,
    opts: &ScanDiffOptions,
) -> Result<(RigidTransform, usize, Vec<Hit>), String> {
    let n = scan.points.len();
    if n < 6
        || scan.points.iter().any(|p| !p.len_sq().is_finite())
        || !(0.0..0.5).contains(&opts.trim_fraction)
        || opts.max_iterations == 0
        || !opts.tolerance_mm.is_finite()
        || opts.tolerance_mm < 0.
    {
        return Err("invalid ICP options or insufficient finite samples".into());
    }
    let target = Target::new(mesh)?;
    let mut pose = opts.initial_pose.unwrap_or_else(|| {
        let cut = ((n as f32 * opts.trim_fraction * 0.05) as usize).min(n / 4);
        let center = Vec3::from_array(std::array::from_fn(|i| {
            let mut values: Vec<_> = scan.points.iter().map(|p| p.to_array()[i]).collect();
            values.sort_unstable_by(f32::total_cmp);
            (values[cut] + values[n - 1 - cut]) * 0.5
        }));
        RigidTransform {
            translation: target.tree.bounds().center().sub(center),
            ..Default::default()
        }
    });
    let axes = pose.rotation.map(Vec3::from_array);
    if !pose.translation.len_sq().is_finite()
        || axes
            .iter()
            .any(|a| !a.len_sq().is_finite() || (a.len_sq() - 1.).abs() > 1e-4)
        || axes[0].cross(axes[1]).sub(axes[2]).len() > 1e-4
        || axes[0].dot(axes[1]).abs() > 1e-4
    {
        return Err("invalid rigid transform".into());
    }
    let mut iterations = 0;
    for i in 0..opts.max_iterations {
        let mut pairs: Vec<_> = scan
            .points
            .iter()
            .step_by(n.div_ceil(6000))
            .map(|&p| target.nearest(pose.apply(p)))
            .collect();
        pairs.sort_by(|a, b| a.sq().total_cmp(&b.sq()));
        pairs.truncate(((pairs.len() as f32 * (1. - opts.trim_fraction)).ceil() as usize).max(6));
        let center = mean(pairs.iter().map(|h| h.p));
        let step = if i < 2 { None } else { plane(&pairs, center) }
            .or_else(|| kabsch(&pairs, center))
            .ok_or("degenerate registration samples")?;
        pose = step.after(pose);
        iterations += 1;
        if i >= 2
            && step.apply(center).sub(center).len() < 1e-5
            && step
                .rotation
                .iter()
                .zip(RigidTransform::default().rotation)
                .all(|(&x, y)| Vec3::from_array(x).sub(Vec3::from_array(y)).len() < 1e-6)
        {
            break;
        }
    }
    Ok((
        pose,
        iterations,
        scan.points
            .iter()
            .map(|&p| target.nearest(pose.apply(p)))
            .collect(),
    ))
}
