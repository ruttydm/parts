//! Isothermal screening model. Fixed 20 cm³/s shot rate, effective viscosities
//! in Pa·s. No packing, shear thinning, freeze-off or vent backpressure.
use super::{Frame, component};
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use serde::Serialize;
use std::{cmp::Reverse, collections::BinaryHeap};

#[derive(Clone, Copy, Debug, Serialize)]
pub enum MoldPolymer {
    ABS,
    PC,
    PA66,
    PP,
    POM,
    TPU,
}
impl MoldPolymer {
    // Effective viscosity, diffusivity (mm²/s), melt, mold, ejection (°C).
    pub(super) fn properties(self) -> (f32, f32, f32, f32, f32) {
        match self {
            Self::ABS => (240., 0.105, 240., 60., 95.),
            Self::PC => (380., 0.14, 300., 90., 135.),
            Self::PA66 => (125., 0.12, 285., 80., 145.),
            Self::PP => (145., 0.09, 220., 40., 85.),
            Self::POM => (185., 0.13, 205., 80., 120.),
            Self::TPU => (325., 0.1, 215., 35., 70.),
        }
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct MoldFillReport {
    pub voxel_mm: f32,
    pub nominal_wall_mm: f32,
    /// Parallel arrays, reachable cavity cells only. Coordinates are in world space.
    pub positions: Vec<Vec3>,
    pub arrival_s: Vec<f32>,
    pub fill_time_s: f32,
    pub fill_fraction: f32,
    pub pressure_mpa: f32,
    pub clamping_tonnes: f32,
    pub projected_area_mm2: f32,
    pub weld_lines: Vec<Vec3>,
    pub air_traps: Vec<Vec3>,
}
pub fn simulate_mold_fill(
    scene: &SceneMesh,
    gates: &[Vec3],
    polymer: MoldPolymer,
    voxel: f32,
    pull: Vec3,
) -> Result<MoldFillReport, String> {
    if gates.is_empty()
        || !voxel.is_finite()
        || voxel <= 0.
        || !pull.len().is_finite()
        || pull.len() < 1e-6
    {
        return Err("#REF! need gates, positive voxel pitch and pull".into());
    }
    let mesh = component(scene, None)?;
    let tree = MeshBvh::from_scene(&mesh);
    let frame = Frame::new(pull.normalize());
    let b = frame.bounds(&mesh);
    let [nx, ny, nz] = b
        .size()
        .to_array()
        .map(|d| ((d / voxel).ceil() as usize).saturating_add(2));
    let layer = nx.saturating_mul(ny);
    let count = layer.saturating_mul(nz);
    if count > 2_000_000 {
        return Err("#APPROX! increase voxel pitch (2M cells max)".into());
    }
    let pos = |i: usize| {
        frame.world(
            b.center().add(
                Vec3::new(
                    i.rem_euclid(nx) as f32 - (nx - 1) as f32 * 0.5,
                    (i / nx % ny) as f32 - (ny - 1) as f32 * 0.5,
                    (i / layer) as f32 - (nz - 1) as f32 * 0.5,
                )
                .scale(voxel),
            ),
        )
    };
    let mut inside = vec![false; count];
    let mut cells = vec![];
    let mut area = 0.;
    for y in 1..ny - 1 {
        for x in 1..nx - 1 {
            let i = x + y * nx;
            let mut hits = tree.ray_hits_all(pos(i), frame.2, 0., f32::INFINITY);
            hits.sort_by(|a, b| a.t.total_cmp(&b.t));
            hits.dedup_by(|a, b| (a.t - b.t).abs() < 0.0001);
            let start = cells.len();
            for z in 1..nz - 1 {
                let k = i + layer * z;
                let filled = if hits.len().is_multiple_of(2) {
                    hits.partition_point(|h| h.t < z as f32 * voxel) % 2 == 1
                } else {
                    tree.point_inside(pos(k))
                };
                if filled {
                    inside[k] = true;
                    cells.push(k);
                }
            }
            if start < cells.len() {
                area += voxel * voxel
            }
        }
    }
    if cells.is_empty() {
        return Err("#SOLID! empty cavity at this voxel pitch".into());
    }
    // Shortest full chord (not distance to the nearest wall skin).
    let mut gap = vec![f32::INFINITY; count];
    for stride in [1, nx, layer] {
        for &i in &cells {
            if inside[i - stride] {
                continue;
            }
            let mut end = i;
            while inside[end] {
                end += stride
            }
            let thickness = ((end - i) / stride) as f32 * voxel;
            for k in (i..end).step_by(stride) {
                gap[k] = gap[k].min(thickness)
            }
        }
    }
    let mut widths: Vec<_> = cells.iter().map(|&i| gap[i]).collect();
    widths.sort_by(f32::total_cmp);
    let nominal_wall_mm = widths[widths.len() / 2];
    let neighbors = |i: usize| [i - 1, i + 1, i - nx, i + nx, i - layer, i + layer];
    let mut time = vec![f32::INFINITY; count];
    let mut owner = vec![usize::MAX; count];
    let mut prev = vec![0; count];
    let mut queue = BinaryHeap::new();
    for (g, &p) in gates.iter().enumerate() {
        let distance = |i| pos(i).sub(p).len_sq();
        let &i = cells
            .iter()
            .min_by(|&&a, &&b| distance(a).total_cmp(&distance(b)))
            .unwrap();
        if !distance(i).is_finite() || distance(i) > 4. * voxel * voxel {
            return Err("#REF! gate outside cavity".into());
        }
        time[i] = 0.;
        owner[i] = g;
        prev[i] = i;
        queue.push(Reverse((0u32, i)));
    }
    // Hele-Shaw u = h² |grad p| / (12 mu). Solve the least hydraulic
    // travel cost using Dijkstra, then calibrate the gradient to the shot rate.
    while let Some(Reverse((bits, i))) = queue.pop() {
        if time[i].to_bits() != bits {
            continue;
        }
        for j in neighbors(i) {
            if !inside[j] {
                continue;
            }
            let t = time[i] + voxel / gap[i].min(gap[j]).powi(2);
            if t < time[j] {
                time[j] = t;
                owner[j] = owner[i];
                prev[j] = i;
                queue.push(Reverse((t.to_bits(), j)))
            }
        }
    }
    let reachable: Vec<_> = cells
        .iter()
        .copied()
        .filter(|&i| time[i].is_finite())
        .collect();
    let fill_time_s = reachable.len() as f32 * voxel.powi(3) / 20000.;
    let peak = reachable
        .iter()
        .map(|&i| time[i])
        .fold(0., f32::max)
        .max(1e-8);
    let mut path = vec![0.; count];
    let mut ordered = reachable.clone();
    ordered.sort_by(|&a, &b| time[a].total_cmp(&time[b]));
    let mut weld_lines = vec![];
    let mut air_traps = vec![];
    let mut pressure_mpa = 0f32;
    for &i in &ordered {
        path[i] = path[prev[i]] + voxel;
        pressure_mpa =
            pressure_mpa.max(12. * polymer.properties().0 * peak / fill_time_s * path[i] * 1e-6);
        let near = neighbors(i);
        if near.iter().all(|&j| !inside[j] || time[j] <= time[i])
            && near.iter().any(|&j| !inside[j])
        {
            air_traps.push(pos(i))
        }
        let incoming = pos(i).sub(pos(prev[i]));
        if near.into_iter().any(|j| {
            inside[j]
                && time[j].is_finite()
                && (time[i] - time[j]).abs() <= voxel / gap[i].min(gap[j]).powi(2) * 1.01
                && (owner[j] != owner[i]
                    || (prev[i] != j
                        && prev[j] != i
                        && incoming.dot(pos(j).sub(pos(prev[j]))) < -0.5 * voxel * voxel
                        && incoming.dot(pos(j).sub(pos(i))) > 0.))
        }) {
            weld_lines.push(pos(i))
        }
    }
    air_traps.reverse();
    Ok(MoldFillReport {
        voxel_mm: voxel,
        nominal_wall_mm,
        positions: reachable.iter().map(|&i| pos(i)).collect(),
        arrival_s: reachable
            .iter()
            .map(|&i| time[i] / peak * fill_time_s)
            .collect(),
        fill_time_s,
        fill_fraction: reachable.len() as f32 / cells.len() as f32,
        pressure_mpa,
        clamping_tonnes: 0.5 * pressure_mpa * area / 9806.65,
        projected_area_mm2: area,
        weld_lines,
        air_traps,
    })
}
