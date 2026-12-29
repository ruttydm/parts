//! Feature-local analysis and visualization. A SceneMesh has no global
//! support/load model. Use its analytical face metadata to build a local
//! coupon, then project recovered stresses to vertices of that part only.
use super::{benchmarks::fillet_problem, hoop_stress, kirsch_problem};
use parts_geom::{FaceMeta, SceneMesh, SurfaceKind, Vec3};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct IgaSpec {
    pub young_mpa: f64,
    pub poisson: f64,
    pub nominal_stress_mpa: f64,
    pub spans: usize,
    /// Optional semantic face path. Otherwise prefer a named bore or fillet.
    pub face_path: Option<String>,
}
impl Default for IgaSpec {
    fn default() -> Self {
        Self {
            young_mpa: 2100.,
            poisson: 0.35,
            nominal_stress_mpa: 1.,
            spans: 8,
            face_path: None,
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IgaReport {
    pub face_path: Option<String>,
    pub kt_factor: f64,
    pub peak_von_mises_mpa: f64,
    pub vertex_stress_01: Vec<f32>,
    pub diagnostic: String,
}
fn feature<'a>(mesh: &'a SceneMesh, spec: &IgaSpec) -> Option<&'a FaceMeta> {
    mesh.faces
        .iter()
        .filter(|face| {
            !face.is_bought
                && spec
                    .face_path
                    .as_ref()
                    .is_none_or(|path| *path == face.path)
                && matches!(
                    face.kind,
                    SurfaceKind::Cylinder { .. } | SurfaceKind::Torus { .. }
                )
        })
        .max_by_key(|face| {
            let name = face.path.to_ascii_lowercase();
            if name.contains("seat") || name.contains("bore") {
                3
            } else if name.contains("fillet") || matches!(face.kind, SurfaceKind::Torus { .. }) {
                2
            } else if name.contains("hole") || name.contains("mount") {
                1
            } else {
                0
            }
        })
}
fn analyze(doc: &PartDoc, mesh: &SceneMesh, spec: &IgaSpec) -> Result<IgaReport, String> {
    let face = feature(mesh, spec).ok_or("no matching analytical cylinder or toroidal fillet")?;
    let (radius, axis, major) = match face.kind {
        SurfaceKind::Cylinder { radius, axis } => (radius, axis, None),
        SurfaceKind::Torus {
            minor_radius,
            axis,
            major_radius,
        } => (minor_radius, axis, Some(major_radius)),
        _ => unreachable!(),
    };
    let bend = major.is_some() || face.path.to_ascii_lowercase().contains("fillet");
    let params = doc.current_params();
    let wall = face
        .min_wall_mm
        .or_else(|| params.get("wall").copied())
        .ok_or("feature has no wall dimension")? as f64;
    let r = radius as f64;
    let n = spec.spans;
    let load = spec.nominal_stress_mpa;
    if !(1..=32).contains(&n)
        || !r.is_finite()
        || r <= 0.
        || !wall.is_finite()
        || wall <= 0.
        || !load.is_finite()
        || load == 0.
        || axis.len() < 1e-6
    {
        return Err("invalid feature, stress or span count (expected 1..=32)".into());
    }
    let model = if bend {
        fillet_problem(r, wall, load, n, spec.young_mpa, spec.poisson)?
    } else {
        kirsch_problem(r, r + wall, load, n, spec.young_mpa, spec.poisson)?
    };
    let solution = model.solve()?;
    let mut samples = model.greville_stresses(&solution)?;
    samples.extend(model.gauss_stresses(&solution)?);
    let mut kt = 0_f64;
    let mut peak = 0_f64;
    let field: Vec<_> = samples
        .iter()
        .map(|s| {
            kt = kt.max(hoop_stress(s).abs() / load.abs());
            peak = peak.max(s.von_mises);
            (s.point[0], s.point[1], s.von_mises)
        })
        .collect();
    if peak <= 0. || !peak.is_finite() {
        return Err("invalid recovered stress".into());
    }
    let axis = axis.normalize();
    let up = if axis.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let ey = axis.cross(up).normalize();
    let ex = ey.cross(axis);
    let mut center = face.centroid;
    if face.path == "housing.seat"
        && let Some(&height) = params.get("height")
    {
        center = Vec3::new(0., 0., height);
    }
    let vertex_stress_01 = mesh
        .vertices
        .iter()
        .map(|v| {
            if v.part_id != face.part_id {
                return 0.;
            }
            let [a, b, c] = v.pos;
            let delta = Vec3::new(a, b, c).sub(center);
            let x = delta.dot(ex);
            let y = delta.dot(ey);
            let (x, y) = if let Some(major) = major {
                ((x.hypot(y) - major).abs(), delta.dot(axis).abs())
            } else {
                (x.abs(), y.abs())
            };
            let mut distance = f64::INFINITY;
            let mut stress = 0.;
            for &(px, py, vm) in &field {
                let d = (px - x as f64).powi(2) + (py - y as f64).powi(2);
                if d < distance {
                    distance = d;
                    stress = vm;
                }
            }
            (stress / peak).clamp(0., 1.) as f32
        })
        .collect();
    let coupon = if bend {
        "quarter-bend in pure bending"
    } else {
        "finite square plate in tension"
    };
    Ok(IgaReport {
        face_path: Some(face.path.clone()),
        kt_factor: kt,
        peak_von_mises_mpa: peak,
        vertex_stress_01,
        diagnostic: format!(
            "#APPROX! Local {coupon}, r={r:.4} mm, wall={wall:.4} mm. Nearest stress samples projected to this part only."
        ),
    })
}

/// Unsupported features and failed solves carry a diagnostic and no stress field.
pub fn analyze_nurbs_iga(doc: &PartDoc, mesh: &SceneMesh, spec: &IgaSpec) -> IgaReport {
    analyze(doc, mesh, spec).unwrap_or_else(|e| IgaReport {
        face_path: None,
        kt_factor: 0.,
        peak_von_mises_mpa: 0.,
        vertex_stress_01: vec![],
        diagnostic: format!("#REF! {e}"),
    })
}
