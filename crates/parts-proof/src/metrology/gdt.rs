//! Sampled least-squares inspection in the registered nominal frame. These are
//! geometric estimates, not minimum-zone certification or a full datum solver.
#![forbid(unsafe_code)]
use super::{
    ScanDiffOptions, ScanPoint, check_zone, failure,
    icp::{accumulate, mean, principal, solve},
};
use crate::{BoreOrientation, CheckItem, classify_bore_orientation, extract_printed_bores};
use parts_geom::{FaceMeta, SceneMesh, SurfaceKind, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PlaneInspection {
    pub face_id: u32,
    pub face_path: String,
    pub normal: Vec3,
    pub flatness_mm: f32,
    pub samples: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CylinderInspection {
    pub face_id: u32,
    pub face_path: String,
    pub is_bore: bool,
    pub orientation: BoreOrientation,
    pub nominal_axis: Vec3,
    pub measured_axis: Vec3,
    pub nominal_center: Vec3,
    pub measured_center: Vec3,
    pub nominal_diameter_mm: f32,
    pub measured_diameter_mm: f32,
    pub diameter_error_mm: f32,
    pub cylindricity_mm: f32,
    pub length_mm: f32,
    pub perpendicularity_mm: Option<f32>,
    pub true_position_mm: f32,
    pub samples: usize,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct GdtReport {
    pub datum_a: Option<u32>,
    pub planes: Vec<PlaneInspection>,
    pub cylinders: Vec<CylinderInspection>,
}

fn bounds(vals: impl Iterator<Item = f32>) -> (f32, f32) {
    vals.fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| {
        (lo.min(v), hi.max(v))
    })
}
fn plane(face: &FaceMeta, points: &[&ScanPoint]) -> Option<PlaneInspection> {
    if points.len() < 3 {
        return None;
    }
    let origin = mean(points.iter().map(|p| p.aligned));
    let mut cov = [[0.; 3]; 3];
    for p in points {
        accumulate(&mut cov, &mut [0.; 3], p.aligned.sub(origin).to_array(), 0.);
    }
    let [_, minor, normal] = principal(cov);
    if !points
        .iter()
        .any(|p| p.aligned.sub(origin).dot(minor).abs() > 1e-4)
    {
        return None;
    }
    let (lo, hi) = bounds(points.iter().map(|p| p.aligned.sub(origin).dot(normal)));
    Some(PlaneInspection {
        face_id: face.face_id,
        face_path: face.path.clone(),
        normal,
        flatness_mm: hi - lo,
        samples: points.len(),
    })
}
fn basis(axis: Vec3) -> (Vec3, Vec3) {
    let u = axis
        .cross(if axis.z.abs() < 0.8 { Vec3::Z } else { Vec3::X })
        .normalize();
    (u, axis.cross(u))
}
fn radial(d: Vec3, axis: Vec3) -> Vec3 {
    d.sub(axis.scale(d.dot(axis)))
}

// A semantic face can include shoulders, flats and counterbores. Vote for the
// known-radius circle through pairs of nominal vertices, then retain only its wall.
fn nominal_axis(vertices: &[Vec3], axis: Vec3, radius: f32) -> Option<(Vec3, f32)> {
    let samples: Vec<_> = vertices
        .iter()
        .step_by(vertices.len().div_ceil(48).max(1))
        .map(|&v| radial(v, axis))
        .collect();
    let mut best = Vec3::ZERO;
    let mut count = 0;
    for (i, &p) in samples.iter().enumerate() {
        for &q in &samples[..i] {
            let d = q.sub(p);
            let h2 = radius * radius - 0.25 * d.len_sq();
            if h2 < 0. || d.len() < radius * 0.1 {
                continue;
            }
            let off = axis.cross(d).normalize().scale(h2.sqrt());
            for center in [p.add(q).scale(0.5).add(off), p.add(q).scale(0.5).sub(off)] {
                let score = samples
                    .iter()
                    .filter(|v| (v.sub(center).len() - radius).abs() < 0.001)
                    .count();
                if score > count {
                    count = score;
                    best = center
                }
            }
        }
    }
    if count < 3 {
        return None;
    }
    let (lo, hi) = bounds(
        vertices
            .iter()
            .filter(|p| (radial(p.sub(best), axis).len() - radius).abs() < 0.002)
            .map(|p| p.dot(axis)),
    );
    (hi - lo > 1e-5).then_some((best.add(axis.scale((lo + hi) * 0.5)), hi - lo))
}

fn cylinder(
    face: &FaceMeta,
    vertices: &[Vec3],
    points: &[&ScanPoint],
    bore: bool,
) -> Option<CylinderInspection> {
    let SurfaceKind::Cylinder { radius, axis } = face.kind else {
        return None;
    };
    if radius <= 0. || axis.len() < 1e-6 {
        return None;
    }
    let axis = axis.normalize();
    let (origin, length) = nominal_axis(vertices, axis, radius)?;
    let wall: Vec<_> = points
        .iter()
        .filter(|p| {
            let r = radial(p.nominal.sub(origin), axis);
            r.len() <= radius + 0.001
                && r.len() > radius * 0.90
                && p.normal.dot(r.normalize()).abs() > 0.94
                && p.normal.dot(axis).abs() < 0.05
                && p.nominal.sub(origin).dot(axis).abs() <= length * 0.5 + 0.001
        })
        .map(|p| p.aligned)
        .collect();
    if wall.len() < 6 {
        return None;
    }
    let (u, v) = basis(axis);
    let mut center = origin;
    let mut direction = axis;
    let mut measured = radius;
    // Gauss-Newton on orthogonal radial residuals. Unknowns are the two
    // midplane offsets, two axis tilts and the mean radius.
    for _ in 0..10 {
        let mut a = [[0.; 5]; 5];
        let mut b = [0.; 5];
        for p in &wall {
            let d = p.sub(center);
            let h = d.dot(direction);
            let r = radial(d, direction);
            let [x, y] = [u, v].map(|e| r.normalize().dot(e));
            accumulate(&mut a, &mut b, [x, y, h * x, h * y, 1.], r.len() - measured);
        }
        let [dx, dy, tx, ty, dr] = solve(a, b)?.map(|x| x as f32);
        center = center.add(u.scale(dx)).add(v.scale(dy));
        direction = direction.add(u.scale(tx)).add(v.scale(ty)).normalize();
        measured += dr;
        if dx.abs() + dy.abs() + tx.abs() + ty.abs() + dr.abs() < 1e-6 {
            break;
        }
    }
    if measured <= 0. || !measured.is_finite() {
        return None;
    }
    let (lo, hi) = bounds(wall.iter().map(|p| radial(p.sub(center), direction).len()));
    Some(CylinderInspection {
        face_id: face.face_id,
        face_path: face.path.clone(),
        is_bore: bore,
        orientation: classify_bore_orientation(axis),
        nominal_axis: axis,
        measured_axis: direction,
        nominal_center: origin,
        measured_center: center,
        nominal_diameter_mm: radius * 2.,
        measured_diameter_mm: measured * 2.,
        diameter_error_mm: 2. * (measured - radius),
        cylindricity_mm: hi - lo,
        length_mm: length,
        perpendicularity_mm: None,
        true_position_mm: 2. * radial(center.sub(origin), axis).len(),
        samples: wall.len(),
    })
}

pub(super) fn inspect(
    mesh: &SceneMesh,
    points: &[ScanPoint],
    opts: &ScanDiffOptions,
    checks: &mut Vec<CheckItem>,
) -> GdtReport {
    let mut report = GdtReport::default();
    let mut groups = BTreeMap::<_, Vec<_>>::new();
    for p in points {
        groups.entry(p.face_id).or_default().push(p);
    }
    let bores = extract_printed_bores(mesh);
    let tol = opts.tolerance_mm;
    let mut datum = None;
    let mut area = 0.;
    for f in mesh.faces.iter().filter(|f| !f.is_bought) {
        let Some(samples) = groups.get(&f.face_id) else {
            if bores.iter().any(|b| b.face_id == f.face_id) {
                checks.push(failure(Some(f.path.clone()), "no bore samples"))
            }
            continue;
        };
        let verts: Vec<_> = mesh
            .vertices
            .iter()
            .filter(|v| v.face_id == f.face_id)
            .map(|v| Vec3::from_array(v.pos))
            .collect();
        match f.kind {
            SurfaceKind::Plane => {
                // Ignore compound face labels that span several nominal planes.
                if verts
                    .iter()
                    .any(|p| p.sub(f.centroid).dot(f.normal).abs() > 0.002)
                {
                    continue;
                }
                if let Some(p) = plane(f, samples) {
                    if opts.datum_a.map_or(f.area_mm2 > area, |id| id == f.face_id) {
                        area = f.area_mm2;
                        report.datum_a = Some(f.face_id);
                        datum = Some((f.normal, p.normal));
                    }
                    check_zone(checks, &f.path, "Flatness", p.flatness_mm, tol);
                    report.planes.push(p);
                }
            }
            SurfaceKind::Cylinder { .. } => {
                let bore = bores.iter().any(|b| b.face_id == f.face_id);
                if let Some(c) = cylinder(f, &verts, samples, bore) {
                    check_zone(checks, &f.path, "Diameter", c.diameter_error_mm, tol);
                    check_zone(checks, &f.path, "Cylindricity", c.cylindricity_mm, tol);
                    if bore {
                        check_zone(checks, &f.path, "True position ⌖", c.true_position_mm, tol);
                    }
                    report.cylinders.push(c);
                } else {
                    checks.push(failure(
                        Some(f.path.clone()),
                        "insufficient samples for cylinder fit",
                    ))
                }
            }
            _ => (),
        }
    }
    if let Some((nominal, normal)) = datum {
        for c in &mut report.cylinders {
            if c.is_bore && c.nominal_axis.dot(nominal).abs() > 0.9999 {
                let perp = c.measured_axis.cross(normal).len() * c.length_mm;
                c.perpendicularity_mm = Some(perp);
                check_zone(checks, &c.face_path, "Perpendicularity to A", perp, tol);
            }
        }
    } else if opts.datum_a.is_some() {
        checks.push(failure(None, "datum A unavailable or degenerate"))
    }
    report
}
