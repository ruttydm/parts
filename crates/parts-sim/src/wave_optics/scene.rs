use super::{
    Coating, DiffractionReport, FilmResponse, LaserSpec, PupilSpec, ThermalLensReport, pupil,
    thermal_lens, thin_film,
};
use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};

#[derive(Default, Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct WaveOpticsSpec {
    pub pupil: PupilSpec,
    /// None selects the union of all projected triangles.
    pub part_id: Option<u32>,
    /// Defaults to the projected bounding-box center of the selected part.
    pub center_mm: Option<[f64; 2]>,
    /// A spatially uniform coating changes throughput, not the normalized PSF.
    /// Laser power is specified downstream of this interface.
    pub coating: Option<Coating>,
    pub laser: Option<LaserSpec>,
}

#[derive(Default, Clone, Debug, Serialize, Deserialize)]
pub struct WaveOpticsReport {
    pub diffraction: Option<DiffractionReport>,
    pub coating: Option<FilmResponse>,
    pub thermal: Option<ThermalLensReport>,
    pub center_mm: Option<[f64; 2]>,
    pub sampled_clear_area_mm2: f64,
    pub vertex_risk_01: Vec<f32>,
    pub diagnostics: Vec<String>,
}

/// Project a transmissive CAD footprint onto the clear circular stop.
/// A hole in the window blocks light. This is a thin screen, not a ray
/// trace through front/back surfaces or through multiple spaced elements.
pub fn analyze_wave_optics(mesh: &SceneMesh, spec: &WaveOpticsSpec) -> WaveOpticsReport {
    let mut out = WaveOpticsReport {
        vertex_risk_01: vec![0.; mesh.vertices.len()],
        ..Default::default()
    };
    if let Err(message) = analyze(mesh, spec, &mut out) {
        out.diagnostics.push(message.into());
    }
    out
}

fn analyze(
    mesh: &SceneMesh,
    spec: &WaveOpticsSpec,
    out: &mut WaveOpticsReport,
) -> Result<(), &'static str> {
    let pupil = &spec.pupil;
    pupil.validate()?;
    let selected = |id| spec.part_id.is_none_or(|part| part == id);
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for v in mesh.vertices.iter().filter(|v| selected(v.part_id)) {
        if !v.pos.iter().all(|c| c.is_finite()) {
            return Err("#SOLID! Non-finite window vertex");
        }
        for axis in 0..2 {
            lo[axis] = lo[axis].min(v.pos[axis] as f64);
            hi[axis] = hi[axis].max(v.pos[axis] as f64);
        }
    }
    if lo[0] >= hi[0] || lo[1] >= hi[1] || !mesh.indices.len().is_multiple_of(3) {
        return Err("#REF! Missing or degenerate window projection");
    }
    let center = spec
        .center_mm
        .unwrap_or([(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5]);
    if !center.iter().all(|v| v.is_finite()) {
        return Err("#REF! Invalid optical axis");
    }
    out.center_mm = Some(center);
    let n = pupil.grid_size;
    let radius = pupil.diameter_m * 0.5;
    let pitch_mm = pupil.diameter_m * 1000. / pupil.pupil_samples as f64;
    let project = |pos: [f32; 3]| -> [f64; 2] {
        std::array::from_fn(|i| (pos[i] as f64 - center[i]) / pitch_mm + n as f64 * 0.5)
    };
    let mut mask = vec![false; n * n];
    for tri in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = tri.map(|i| mesh.vertices.get(i as usize));
        let (Some(a), Some(b), Some(c)) = (a, b, c) else {
            return Err("#SOLID! Invalid window triangle");
        };
        if selected(a.part_id) && selected(b.part_id) && selected(c.part_id) {
            raster(
                &mut mask,
                n,
                [project(a.pos), project(b.pos), project(c.pos)],
            );
        }
    }
    if let Some(coating) = &spec.coating {
        out.coating = Some(thin_film(coating, pupil.wavelength_m)?);
    }
    if let Some(laser) = spec.laser {
        let thermal = thermal_lens(laser, pupil.wavelength_m, pupil.focal_length_m)?;
        out.diagnostics.extend(thermal.diagnostics.iter().cloned());
        out.thermal = Some(thermal);
    }
    let clear_radius = spec.laser.map_or(radius, |l| radius.min(l.window_radius_m));
    let samples = 1000. * clear_radius / pitch_mm;
    for (i, inside) in mask.iter_mut().enumerate() {
        let x = (i % n) as f64 + 0.5 - n as f64 / 2.;
        let y = (i / n) as f64 + 0.5 - n as f64 / 2.;
        *inside &= x * x + y * y <= samples * samples;
    }
    out.sampled_clear_area_mm2 = mask.iter().filter(|v| **v).count() as f64 * pitch_mm.powi(2);
    let illumination = |x: f64, y: f64| {
        if let Some(t) = &out.thermal {
            let r = radius * x.hypot(y);
            (
                (-(r / t.laser.waist_m).powi(2)).exp(),
                t.opd_m(r) / pupil.wavelength_m,
            )
        } else {
            (1., 0.)
        }
    };
    let result = pupil::evaluate(pupil, Some(&mask), illumination)?;
    out.diagnostics.extend(result.diagnostics.iter().cloned());
    // Local piston-free OPD in units of λ/14 and the global focus shift
    // in Rayleigh ranges. This overlay is a severity indicator, not probability.
    let shift = out
        .thermal
        .as_ref()
        .map_or(0., |t| t.focus_shift_m.abs() / t.rayleigh_range_m);
    for (risk, v) in out.vertex_risk_01.iter_mut().zip(&mesh.vertices) {
        if !selected(v.part_id) {
            continue;
        }
        let x = (v.pos[0] as f64 - center[0]) * 0.001 / radius;
        let y = (v.pos[1] as f64 - center[1]) * 0.001 / radius;
        if x.hypot(y) * radius <= clear_radius * (1. + 1e-6) {
            let waves = pupil.wavefront(x, y) + illumination(x, y).1;
            *risk = (14. * waves.abs()).max(shift).min(1.) as f32;
        }
    }
    out.diffraction = Some(result);
    Ok(())
}

fn raster(mask: &mut [bool], n: usize, tri: [[f64; 2]; 3]) {
    let edge = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| {
        (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
    };
    let [a, b, c] = tri;
    let area = edge(a, b, c);
    if area == 0. {
        return;
    }
    let range = |i: usize| {
        let low = a[i].min(b[i]).min(c[i]).floor() as usize;
        let high = a[i].max(b[i]).max(c[i]).ceil() as usize;
        low..high.min(n)
    };
    for y in range(1) {
        for x in range(0) {
            let p = [x as f64 + 0.5, y as f64 + 0.5];
            if [edge(a, b, p), edge(b, c, p), edge(c, a, p)]
                .iter()
                .all(|v| *v * area.signum() >= -1e-10)
            {
                mask[y * n + x] = true;
            }
        }
    }
}
