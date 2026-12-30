//! Powder egress via six-connected voids and a rolling drain gauge.
use super::grid::Grid;
use parts_geom::{SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};

const R: f32 = 1.5;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PowderTrap {
    pub enclosed: bool,
    pub volume_mm3: f64,
    pub mass_g: f64,
    pub center_mm: Vec3,
    /// Proposed vertical drill entry on the underside of the build.
    pub escape_port_mm: Vec3,
    pub minimum_diameter_mm: f32,
}

fn outside(grid: &Grid, d: &[f32], radius: f32) -> Vec<bool> {
    let mut reached = vec![false; d.len()];
    let mut queue = VecDeque::from([0]);
    reached[0] = true;
    while let Some(i) = queue.pop_front() {
        for j in grid.neighbors(i) {
            if !reached[j] && -d[j] >= radius {
                reached[j] = true;
                queue.push_back(j);
            }
        }
    }
    reached
}

// A gauge-sized drill can be centred between voxels. Recover the analytical
// bore axis from the common centres of its inward-facing surface normals.
// Correct only near-clear void cells on that axis, including its two mouths.
// Solid obstructions and blind ends still stop the flood.
fn resolve_bores(mesh: &SceneMesh, grid: &Grid, d: &mut [f32]) {
    let mut walls = BTreeMap::new();
    for face in &mesh.faces {
        if let SurfaceKind::Cylinder { radius, axis } = face.kind
            && radius >= R
            && radius <= R + 2. * grid.step
        {
            walls.insert(
                (face.part_id, face.face_id),
                (radius, axis.normalize(), Vec::new()),
            );
        }
    }
    for vertex in &mesh.vertices {
        if let Some((r, _, centers)) = walls.get_mut(&(vertex.part_id, vertex.face_id)) {
            centers
                .push(Vec3::from_array(vertex.pos).add(Vec3::from_array(vertex.normal).scale(*r)));
        }
    }
    for (_, axis, centers) in walls.into_values() {
        let Some(&origin) = centers.first() else {
            continue;
        };
        let (mut lo, mut hi) = (0_f32, 0_f32);
        let bore = centers.iter().all(|p| {
            let v = p.sub(origin);
            let z = v.dot(axis);
            lo = lo.min(z);
            hi = hi.max(z);
            v.sub(axis.scale(z)).len() < 1e-3
        });
        if !bore || hi <= lo {
            continue;
        }
        let steps = ((hi - lo + 2. * R) * 4. / grid.step).ceil() as usize;
        for k in 0..=steps {
            let p = origin.add(axis.scale(lo - R + k as f32 * grid.step / 4.));
            if let Some(i) = grid.nearest(p)
                && !grid.solid[i]
                && -d[i] >= R - 1.25 * grid.step
            {
                d[i] = d[i].min(-R);
            }
        }
    }
}

pub(super) fn audit(
    mesh: &SceneMesh,
    grid: &Grid,
    d: &mut [f32],
    bulk_g_cm3: f64,
) -> Vec<PowderTrap> {
    resolve_bores(mesh, grid, d);
    let open = outside(grid, d, 0.);
    let clear = outside(grid, d, R);
    // Closed cells are always counted, even in sub-gauge cavities. For
    // necked cavities assign the near-wall shell to the nearest core by
    // simultaneous growth from accessible and inaccessible gauge centres.
    let mut labels = vec![0u8; d.len()];
    let mut queue = VecDeque::new();
    let mut has_neck = false;
    for i in 0..d.len() {
        if grid.solid[i] {
            continue;
        }
        if !open[i] {
            labels[i] = 1;
        } else if -d[i] >= R {
            labels[i] = if clear[i] {
                2
            } else {
                has_neck = true;
                3
            };
            if grid.neighbors(i).any(|j| !grid.solid[j] && -d[j] < R) {
                queue.push_back(i);
            }
        }
    }
    if has_neck {
        while let Some(i) = queue.pop_front() {
            for j in grid.neighbors(i) {
                if !grid.solid[j] && labels[j] == 0 {
                    labels[j] = labels[i];
                    queue.push_back(j);
                }
            }
        }
    }
    queue.clear();
    let stride = grid.strides()[2];
    let mut traps = Vec::new();
    for seed in 0..d.len() {
        let label = labels[seed];
        if label != 1 && label != 3 {
            continue;
        }
        let mut deepest = seed;
        let mut count = 0;
        labels[seed] = 0;
        queue.push_back(seed);
        while let Some(i) = queue.pop_front() {
            count += 1;
            if d[i] < d[deepest] {
                deepest = i
            }
            for j in grid.neighbors(i) {
                if labels[j] == label {
                    labels[j] = 0;
                    queue.push_back(j);
                }
            }
        }
        let mut bottom = deepest;
        while bottom >= stride && !clear[bottom - stride] {
            bottom -= stride;
        }
        // Walk from exterior to the first metal surface along the drill axis.
        while bottom < deepest && !grid.solid[bottom] {
            bottom += stride;
        }
        let volume_mm3 = count as f64 * (grid.step as f64).powi(3);
        traps.push(PowderTrap {
            enclosed: label == 1,
            volume_mm3,
            mass_g: volume_mm3 * bulk_g_cm3 / 1000.,
            center_mm: grid.point(deepest),
            escape_port_mm: grid.point(bottom).sub(Vec3::Z.scale(grid.step / 2.)),
            minimum_diameter_mm: 2. * R,
        });
    }
    traps
}
