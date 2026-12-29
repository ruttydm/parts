//! One transient provides the broadband port sweep, one NTFF frequency
//! and the corresponding normalized E field at the scene vertices.
use super::*;
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct EmFdtdSpec {
    /// None selects 18 cells across the longest dimension.
    pub cell_mm: Option<f64>,
    pub pml_layers: usize,
    pub courant: f64,
    pub steps: usize,
    pub frequency_hz: f64,
    /// Empty selects 0.6 .. 1.4 times the operating frequency.
    pub sweep_hz: Vec<f64>,
    pub voltage_v: f64,
    pub impedance_ohm: f64,
    /// CAD coordinates. None selects the nearest non-PEC edge to the centre.
    pub feed_mm: Option<[f32; 3]>,
    pub feed_axis: usize,
    /// Optional slot in grid coordinates on an existing conductive sheet.
    pub seam: Option<SlotSeam>,
}
impl Default for EmFdtdSpec {
    fn default() -> Self {
        Self {
            cell_mm: None,
            pml_layers: 6,
            courant: 0.95,
            steps: 480,
            frequency_hz: 915e6,
            sweep_hz: vec![],
            voltage_v: 1.,
            impedance_ohm: 50.,
            feed_mm: None,
            feed_axis: 2,
            seam: None,
        }
    }
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct EmFdtdReport {
    pub grid_cells: Point,
    pub origin_mm: Vector,
    pub cell_mm: f64,
    pub dt_s: f64,
    pub feed_edge: Option<Point>,
    pub sweep: Option<AntennaSweep>,
    pub radiation: Option<RadiationPattern>,
    pub vertex_field_01: Vec<f32>,
    pub diagnostics: Vec<String>,
}

pub fn analyze_enclosure_emi(doc: &PartDoc, mesh: &SceneMesh, spec: &EmFdtdSpec) -> EmFdtdReport {
    let mut report = EmFdtdReport {
        vertex_field_01: vec![0.; mesh.vertices.len()],
        ..Default::default()
    };
    if let Err(message) = simulate(doc, mesh, spec, &mut report) {
        report.diagnostics.push(message);
    }
    report
}

fn simulate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    s: &EmFdtdSpec,
    out: &mut EmFdtdReport,
) -> Result<(), String> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        for k in 0..3 {
            let x = v.pos[k] as f64;
            if !x.is_finite() {
                return Err("#SOLID! Non-finite vertex".into());
            }
            lo[k] = lo[k].min(x);
            hi[k] = hi[k].max(x);
        }
    }
    let longest = (0..3).map(|k| hi[k] - lo[k]).fold(0., f64::max);
    let cell = s.cell_mm.unwrap_or(longest / 18.);
    if !(cell.is_finite()
        && cell > 0.
        && longest > 0.
        && s.courant > 0.
        && s.courant <= 0.98
        && s.frequency_hz.is_finite()
        && s.frequency_hz > 0.
        && s.feed_axis < 3
        && (1..=64).contains(&s.pml_layers)
        && s.steps > 0
        && s.impedance_ohm.is_finite()
        && s.voltage_v.is_finite())
    {
        return Err("#REF! Invalid mesh, grid or source".into());
    }
    let pad = s.pml_layers + 4;
    if longest / cell > 1024. {
        return Err("#APPROX! Reduce mesh resolution".into());
    }
    let cells: Point = std::array::from_fn(|k| ((hi[k] - lo[k]) / cell).ceil() as usize + 2 * pad);
    if cells.iter().product::<usize>() > 1_000_000 {
        return Err("#APPROX! Scene exceeds one million cells, increase cell_mm".into());
    }
    let origin = lo.map(|x| x - pad as f64 * cell);
    let mut grid = YeeGrid::new(
        cells,
        [cell * 0.001; 3],
        s.courant,
        Boundary::Open(Cpml::new(s.pml_layers)),
    );
    out.grid_cells = cells;
    out.cell_mm = cell;
    out.origin_mm = origin;
    out.dt_s = grid.dt;
    out.diagnostics
        .extend(voxelize_scene(&mut grid, doc, mesh, origin)?);
    if let Some(seam) = s.seam {
        grid.open_seam(seam)?;
    }
    let edge = if let Some(p) = s.feed_mm {
        if !p.iter().all(|v| v.is_finite()) {
            return Err("#REF! Invalid feed position".into());
        }
        voxel::nearest(p, origin, cell)
    } else {
        out.diagnostics
            .push("#APPROX! Auto-selected gap, specify feed_mm for a physical source".into());
        auto_gap(&grid, pad, s.feed_axis).ok_or("#REF! No available feed edge")?
    };
    out.feed_edge = Some(edge);
    let frequencies = if s.sweep_hz.is_empty() {
        (12..=28).map(|i| i as f64 * s.frequency_hz / 20.).collect()
    } else {
        s.sweep_hz.clone()
    };
    if frequencies.windows(2).any(|p| p[1] <= p[0])
        || frequencies.iter().any(|&f| !(f > 0. && f < 0.5 / grid.dt))
    {
        return Err("#REF! Sweep must increase below Nyquist".into());
    }
    let highest = frequencies.last().copied().unwrap().max(s.frequency_hz);
    if highest * grid.dx[0] * 15. > C_0 {
        out.diagnostics
            .push("#APPROX! Fewer than 15 cells per free-space wavelength".into());
    }
    let source = GapSource {
        edge,
        axis: s.feed_axis,
        impedance_ohm: s.impedance_ohm,
        voltage_v: s.voltage_v,
        width_s: 0.25 / highest,
        carrier_hz: 0.,
    };
    if grid.dt * (s.steps as f64) < 16. * source.width_s {
        return Err("#APPROX! Increase steps to capture the excitation before tapering".into());
    }
    let mut unique = BTreeMap::new();
    let mut indices = vec![];
    let mut vertex_ids = Vec::with_capacity(mesh.vertices.len());
    for v in &mesh.vertices {
        let id = grid.index(voxel::nearest(v.pos, origin, cell));
        vertex_ids.push(*unique.entry(id).or_insert_with(|| {
            indices.push(id);
            indices.len() - 1
        }));
    }
    let mut fields = vec![[Phasor::default(); 3]; indices.len()];
    let mut trace = vec![];
    let pattern = ntff::observe(
        &mut grid,
        source,
        s.steps,
        s.frequency_hz,
        |g, phase, port| {
            trace.push(port);
            for (&idx, field) in indices.iter().zip(&mut fields) {
                for (a, value) in field.iter_mut().enumerate() {
                    *value += phase * (0.5 * (g.e[idx][a] + g.e[idx - g.stride[a]][a]));
                }
            }
        },
    )?;
    let magnitude: Vec<_> = fields
        .iter()
        .map(|f| f.iter().map(|p| p.squared()).sum::<f64>().sqrt())
        .collect();
    let max = magnitude.iter().copied().fold(0., f64::max);
    if max > 0. && magnitude.iter().all(|v| v.is_finite()) {
        for (v, id) in out.vertex_field_01.iter_mut().zip(vertex_ids) {
            *v = (magnitude[id] / max) as f32;
        }
    } else {
        out.diagnostics
            .push("#APPROX! No resolved surface field".into());
    }
    out.diagnostics.extend(pattern.diagnostics.iter().cloned());
    out.radiation = Some(pattern);
    let sweep = antenna::from_trace(&trace, grid.dt, source, &frequencies)?;
    out.diagnostics.extend(sweep.diagnostics.iter().cloned());
    out.sweep = Some(sweep);
    Ok(())
}

fn auto_gap(grid: &YeeGrid, pad: usize, axis: usize) -> Option<Point> {
    let [nx, ny, nz] = grid.cells;
    let mut best = None;
    let mut distance = usize::MAX;
    for z in pad..=nz - pad {
        for y in pad..=ny - pad {
            for x in pad..=nx - pad {
                let p = [x, y, z];
                let d = (0..3)
                    .map(|k| p[k].abs_diff(grid.cells[k] / 2).pow(2))
                    .sum();
                if d < distance && !grid.is_pec(p, axis) {
                    best = Some(p);
                    distance = d;
                }
            }
        }
    }
    best
}
