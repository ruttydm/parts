use super::{
    HopperReport, HopperSpec, WheelReport, WheelSpec, analyze_hopper, analyze_wheel, positive,
};
use parts_geom::{SceneMesh, SurfaceKind};
use serde::{Deserialize, Serialize};

/// Default mode measures a tread. Set hopper to select a circular outlet.
/// Explicit dimensions use wheel.radius_mm and wheel.width_mm or hopper.outlet_mm.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DemSpec {
    pub part_name: Option<String>,
    pub wheel: WheelSpec,
    pub hopper: Option<HopperSpec>,
    pub use_spec_dimensions: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DemReport {
    pub part_name: Option<String>,
    pub wheel: Option<WheelReport>,
    pub hopper: Option<HopperReport>,
    pub diagnostics: Vec<String>,
    pub vertex_risk_01: Vec<f32>,
}

fn select(mesh: &SceneMesh, spec: &DemSpec) -> Option<u32> {
    if let Some(name) = &spec.part_name {
        return mesh
            .parts
            .iter()
            .find(|p| p.name == *name)
            .map(|p| p.part_id);
    }
    let terms = if spec.hopper.is_some() {
        ["throat", "outlet", "hopper", "funnel"]
    } else {
        ["tread", "tire", "tyre", "wheel"]
    };
    for term in terms {
        let mut candidates = mesh
            .parts
            .iter()
            .filter(|p| p.name.to_ascii_lowercase().contains(term));
        if let Some(first) = candidates.next() {
            return candidates.next().is_none().then_some(first.part_id);
        }
    }
    if mesh.parts.len() == 1 {
        return Some(mesh.parts[0].part_id);
    }
    let id = mesh.vertices.first()?.part_id;
    (mesh.parts.is_empty() && mesh.vertices.iter().all(|v| v.part_id == id)).then_some(id)
}

/// Wheel axes must be aligned with a CAD axis. Hoppers discharge along -Z.
/// Risk is a local contact/constriction weight, independent of pass/fail.
pub fn analyze_granular_terramechanics(mesh: &SceneMesh, spec: &DemSpec) -> DemReport {
    let mut report = DemReport {
        vertex_risk_01: vec![-1.; mesh.vertices.len()],
        ..Default::default()
    };
    if let Err(code) = run(mesh, spec, &mut report) {
        report.diagnostics.push(code.into())
    }
    report
}

fn run(mesh: &SceneMesh, spec: &DemSpec, out: &mut DemReport) -> Result<(), &'static str> {
    let id = select(mesh, spec);
    if id.is_none() && (!spec.use_spec_dimensions || spec.part_name.is_some()) {
        return Err("#REF!");
    }
    out.part_name = mesh
        .parts
        .iter()
        .find(|p| Some(p.part_id) == id)
        .map(|p| p.name.clone());
    let vertices = mesh
        .vertices
        .iter()
        .enumerate()
        .filter(|(_, v)| Some(v.part_id) == id)
        .map(|(i, v)| (i, v.pos.map(f64::from)));
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for (_, p) in vertices.clone() {
        for a in 0..3 {
            if !p[a].is_finite() {
                return Err("#SOLID!");
            }
            lo[a] = lo[a].min(p[a]);
            hi[a] = hi[a].max(p[a]);
        }
    }
    let size = super::sub(hi, lo);
    if !positive(&size) && !spec.use_spec_dimensions {
        return Err("#SOLID!");
    }
    // Recover exact CAD radii when an analytic face agrees with the
    // tessellation. This avoids polygon chord error and ignores unrelated
    // features (e.g. a smaller bolt hole).
    let refine = |estimate: f64, axle: usize| {
        mesh.faces
            .iter()
            .filter(|f| Some(f.part_id) == id)
            .filter_map(|f| match f.kind {
                SurfaceKind::Cylinder { radius, axis }
                    if [axis.x, axis.y, axis.z][axle].abs() > 0.999 =>
                {
                    Some(f64::from(radius))
                }
                _ => None,
            })
            .filter(|r| (r - estimate).abs() < 0.02 * estimate)
            .min_by(|a, b| (a - estimate).abs().total_cmp(&(b - estimate).abs()))
            .unwrap_or(estimate)
    };
    if let Some(mut h) = spec.hopper {
        let centre = super::mul(super::add(lo, hi), 0.5);
        let radial = |p: [f64; 3]| (p[0] - centre[0]).hypot(p[1] - centre[1]);
        let throat = vertices
            .clone()
            .filter(|(_, p)| p[2] - lo[2] <= size[2] * 1e-4)
            .map(|(_, p)| radial(p))
            .fold(f64::INFINITY, f64::min);
        if !spec.use_spec_dimensions {
            if !positive(&[throat]) {
                return Err("#SOLID!");
            }
            if throat * 2. > size[0].min(size[1]) * 1.02 {
                return Err("#SOLID!");
            }
            h.outlet_mm = 2. * refine(throat, 2);
        }
        let result = analyze_hopper(&h)?;
        for (i, p) in vertices {
            let dist = (radial(p) - throat).hypot(p[2] - lo[2]);
            out.vertex_risk_01[i] = (1. - dist / (h.grain_mm * 2.)).clamp(0., 1.) as f32;
        }
        out.diagnostics.clone_from(&result.diagnostics);
        out.hopper = Some(result);
    } else {
        // Choose the closest pair of spans as the rolling plane. Prefer XY
        // for the conventional Z-axis wheel, even for an unusually wide tire.
        let (a, b, axle) = [(0, 1, 2), (0, 2, 1), (1, 2, 0)]
            .into_iter()
            .min_by(|&(a, b, _), &(c, d, _)| {
                (size[a] - size[b])
                    .abs()
                    .total_cmp(&(size[c] - size[d]).abs())
            })
            .unwrap();
        let mut w = spec.wheel;
        if !spec.use_spec_dimensions {
            if (size[a] - size[b]).abs() > 0.05 * size[a] {
                return Err("#SOLID!");
            }
            let radius = (size[a] + size[b]) * 0.25;
            let centre = super::mul(super::add(lo, hi), 0.5);
            let outer = vertices
                .clone()
                .map(|(_, p)| (p[a] - centre[a]).hypot(p[b] - centre[b]))
                .fold(0., f64::max);
            if (outer - radius).abs() > 0.05 * radius {
                return Err("#SOLID!");
            }
            w.radius_mm = refine(radius, axle);
            w.width_mm = size[axle];
        }
        let result = analyze_wheel(&w)?;
        let patch = result.sinkage_mm.max(0.01 * w.radius_mm);
        for (i, p) in vertices {
            out.vertex_risk_01[i] = (1. - (p[b] - lo[b]) / patch).clamp(0., 1.) as f32;
        }
        out.diagnostics.clone_from(&result.diagnostics);
        out.wheel = Some(result);
    }
    Ok(())
}
