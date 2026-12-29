use super::*;
use crate::{SceneMesh, SurfaceKind};

#[derive(Debug, Clone, Copy)]
pub struct DraftSpec {
    pub pull_dir: Vec3,
    /// Signed distance along the unit pull direction.
    pub z_neutral: f32,
    /// Positive angles narrow the part in the pull direction.
    pub deg: f32,
}

#[derive(Debug, Clone)]
pub struct DraftViolation {
    pub code: &'static str,
    pub face_path: String,
    pub area_mm2: f32,
    pub draft_deg: f32,
    pub undercut: bool,
}
#[derive(Debug, Clone, Default)]
pub struct DraftReport {
    pub violations: Vec<DraftViolation>,
    pub insufficient_area_mm2: f32,
    pub undercut_area_mm2: f32,
    pub error: Option<String>,
}
impl DraftReport {
    pub fn passes(&self) -> bool {
        self.error.is_none() && self.violations.is_empty()
    }
}

fn valid(dir: Vec3, deg: f32) -> bool {
    dir.len_sq().is_finite() && dir.len() > EPS && deg.is_finite() && deg.abs() < 90.
}

/// Audit signed wall angles. End caps normal to the pull axis are exempt.
/// Accumulate offending triangles by face and sign, so an undercut is never
/// cancelled by positive draft elsewhere on the same curved face.
pub fn audit_draft_angles(mesh: &SceneMesh, pull_dir: Vec3, min_draft_deg: f32) -> DraftReport {
    let mut report = DraftReport::default();
    if !valid(pull_dir, min_draft_deg)
        || min_draft_deg < 0.
        || mesh.indices.is_empty()
        || !mesh.indices.len().is_multiple_of(3)
    {
        report.error = Some("#DRAFT! invalid pull, minimum angle or empty mesh".into());
        return report;
    }
    let dir = pull_dir.normalize();
    let mut groups = BTreeMap::new();
    let mut audit = || -> Option<()> {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.vertices.get(tri[0] as usize)?;
            let b = mesh.vertices.get(tri[1] as usize)?;
            let c = mesh.vertices.get(tri[2] as usize)?;
            let f = mesh.face_by_id(a.face_id)?;
            let valid_normal = |n: Vec3| n.len_sq().is_finite() && n.len_sq() > EPS * EPS;
            if b.face_id != a.face_id
                || c.face_id != a.face_id
                || (if matches!(f.kind, SurfaceKind::Plane) {
                    !valid_normal(f.normal)
                } else {
                    [a, b, c]
                        .iter()
                        .any(|v| !valid_normal(Vec3::from_array(v.normal)))
                })
            {
                return None;
            }
            let p = Vec3::from_array(a.pos);
            let area = 0.5
                * Vec3::from_array(b.pos)
                    .sub(p)
                    .cross(Vec3::from_array(c.pos).sub(p))
                    .len();
            let dot = if matches!(f.kind, SurfaceKind::Plane) {
                f.normal.normalize().dot(dir)
            } else {
                [a, b, c]
                    .iter()
                    .map(|v| Vec3::from_array(v.normal).normalize().dot(dir))
                    .fold(1., f32::min)
            };
            if !area.is_finite() || !dot.is_finite() {
                return None;
            }
            if matches!(f.kind, SurfaceKind::Plane) && dot.abs() > 1. - 1e-6 {
                continue;
            }
            let angle = dot.clamp(-1., 1.).asin().to_degrees();
            if angle + 1e-4 >= min_draft_deg {
                continue;
            }
            let undercut = angle < -1e-4;
            let v = groups
                .entry((a.face_id, undercut))
                .or_insert_with(|| DraftViolation {
                    code: "#DRAFT!",
                    face_path: f.path.clone(),
                    area_mm2: 0.,
                    draft_deg: angle,
                    undercut,
                });
            v.area_mm2 += area;
            v.draft_deg = v.draft_deg.min(angle);
            if undercut {
                report.undercut_area_mm2 += area
            } else {
                report.insufficient_area_mm2 += area
            }
        }
        Some(())
    };
    if audit().is_none() {
        report.error = Some("#DRAFT! invalid mesh geometry or face reference".into())
    }
    report.violations = groups.into_values().collect();
    report
}

/// Rotate plane supports about their intersection with the neutral plane.
/// Coaxial cylinders become cones. Adjacent supports are re-intersected.
pub fn apply_draft_angles(
    src: &BRepSolid,
    spec: &DraftSpec,
    name: &str,
) -> Result<BRepSolid, String> {
    checked(src)?;
    if !valid(spec.pull_dir, spec.deg) || !spec.z_neutral.is_finite() {
        return Err("#DRAFT! invalid pull direction, angle or neutral height".into());
    }
    let dir = spec.pull_dir.normalize();
    let slope = spec.deg.to_radians().tan();
    let mut out = src.clone();
    out.name = name.into();
    for f in &mut out.faces {
        match f.surface {
            Surface::Plane { origin, normal, .. } => {
                let d = normal.dot(dir);
                if d.abs() > 1. - 1e-6 {
                    continue;
                }
                if d.abs() > std::f32::consts::FRAC_1_SQRT_2 {
                    return Err(format!("#DRAFT! ambiguous steep face {}", f.path));
                }
                let flat = normal.sub(dir.scale(d));
                let shift = spec.z_neutral - origin.dot(dir);
                let pivot = origin
                    .add(dir.scale(shift))
                    .sub(flat.scale(d * shift / flat.len_sq()));
                f.surface = Surface::Plane {
                    origin: pivot,
                    normal: flat.normalize().add(dir.scale(slope)).normalize(),
                    u_axis: dir.cross(flat).normalize(),
                };
            }
            Surface::Cylinder {
                origin,
                axis,
                inward,
                ..
            }
            | Surface::Cone {
                origin,
                axis,
                inward,
                ..
            } => {
                let axis = axis.normalize();
                if axis.cross(dir).len() > EPS {
                    return Err("#DRAFT! cylinder axis differs from pull".into());
                }
                let (r, k) = match f.surface {
                    Surface::Cylinder { radius, .. } => (radius, 0.),
                    Surface::Cone {
                        r_bottom,
                        r_top,
                        height,
                        ..
                    } => (r_bottom, (r_top - r_bottom) / height),
                    _ => unreachable!(),
                };
                let z = (spec.z_neutral - origin.dot(dir)) / axis.dot(dir);
                let new_slope = axis.dot(dir) * slope * if inward { 1. } else { -1. };
                let r0 = r + z * (k - new_slope);
                f.surface = Surface::Cone {
                    origin,
                    axis,
                    r_bottom: r0,
                    r_top: r0 + new_slope,
                    height: 1.,
                    inward,
                };
            }
            _ => return Err(format!("#DRAFT! unsupported support {}", f.path)),
        }
        let path = format!(
            "{name}.{}",
            f.path.split_once('.').map_or(&*f.path, |p| p.1)
        );
        rename(f, path);
    }
    retrim(src, &mut out)?;
    checked(&out)?;
    Ok(out)
}
