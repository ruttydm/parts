//! Register scans of manufactured bodies in nominal millimetres. Bought hardware is
//! excluded so that a bearing does not mask the seat being inspected.
#![forbid(unsafe_code)]
pub mod calibrate;
pub mod cloud;
pub mod gdt;
pub mod icp;
pub mod telemetry;

pub use calibrate::*;
pub use cloud::*;
pub use gdt::*;
pub use icp::*;
pub use telemetry::*;

use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::{SceneMesh, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ScanDiffOptions {
    pub tolerance_mm: f32,
    pub max_iterations: usize,
    /// Fraction excluded from pose estimation only. Inspection retains defects.
    pub trim_fraction: f32,
    /// Optional known approximate scan-to-CAD pose, useful for partial scans.
    pub initial_pose: Option<RigidTransform>,
    /// Defaults to the largest supported planar face.
    pub datum_a: Option<u32>,
}
impl Default for ScanDiffOptions {
    fn default() -> Self {
        Self {
            tolerance_mm: 0.1,
            max_iterations: 45,
            trim_fraction: 0.1,
            initial_pose: None,
            datum_a: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ScanPoint {
    pub aligned: Vec3,
    pub nominal: Vec3,
    pub normal: Vec3,
    pub face_id: u32,
    pub signed_dev_mm: f32,
    pub color: [f32; 3],
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ScanDiffReport {
    pub passed: bool,
    pub transform: RigidTransform,
    pub iterations: usize,
    pub points: Vec<ScanPoint>,
    pub rms_mm: f32,
    pub p95_mm: f32,
    pub p95_positive_mm: f32,
    pub p95_negative_mm: f32,
    pub max_positive_mm: f32,
    pub max_negative_mm: f32,
    /// Aligned with SceneMesh.vertices. Grey indicates no measured evidence.
    pub vertex_colors: Vec<[f32; 3]>,
    pub gdt: GdtReport,
    pub diagnostics: Vec<CheckItem>,
}

pub(super) fn failure(face: Option<String>, detail: impl Into<String>) -> CheckItem {
    CheckItem {
        code: DiagnosticCode::Metrology,
        severity: Severity::Fail,
        title: "Physical inspection".into(),
        face,
        detail: detail.into(),
        measured: String::new(),
        limit: String::new(),
        evidence: EvidenceKind::Measured,
        calibration: String::new(),
    }
}
pub(super) fn check_zone(
    checks: &mut Vec<CheckItem>,
    feature: &str,
    zone: &str,
    value: f32,
    tol: f32,
) {
    if !value.is_finite() || !tol.is_finite() || tol < 0. || value.abs() > tol {
        let mut item = failure(
            Some(feature.to_string()),
            format!("{feature} {zone}: {value:+.4} mm outside ±{tol:.4} mm"),
        );
        item.title = zone.into();
        item.measured = format!("{value:+.4} mm");
        item.limit = format!("{tol:.4} mm");
        checks.push(item);
    }
}
fn color(d: f32, tol: f32) -> [f32; 3] {
    if d < -tol {
        [0., 0.35, 1.]
    } else if d > tol {
        [1., 0.1, 0.]
    } else {
        [0., 0.8, 0.25]
    }
}

// Median-split spatial index per face. Avoid a full scan for every mesh vertex.
fn index_face(ids: &mut [usize], points: &[ScanPoint], depth: usize) {
    if ids.len() < 2 {
        return;
    }
    let coordinate = |id: usize| points[id].nominal.to_array()[depth % 3];
    let (left, _, right) = ids.select_nth_unstable_by(ids.len() / 2, |&a, &b| {
        coordinate(a).total_cmp(&coordinate(b)).then(a.cmp(&b))
    });
    index_face(left, points, depth + 1);
    index_face(right, points, depth + 1);
}

fn nearest_color(
    ids: &[usize],
    points: &[ScanPoint],
    p: Vec3,
    depth: usize,
    best: &mut (f32, [f32; 3]),
) {
    if ids.is_empty() {
        return;
    }
    let (left, right) = ids.split_at(ids.len() / 2);
    let sample = &points[right[0]];
    let delta = p.sub(sample.nominal);
    let d2 = delta.len_sq();
    if d2 < best.0 {
        *best = (d2, sample.color);
    }
    let offset = delta.to_array()[depth % 3];
    let (near, far) = if offset < 0. {
        (left, &right[1..])
    } else {
        (&right[1..], left)
    };
    nearest_color(near, points, p, depth + 1, best);
    if offset * offset < best.0 {
        nearest_color(far, points, p, depth + 1, best);
    }
}

fn p95(values: &mut [f32]) -> f32 {
    if values.is_empty() {
        return 0.;
    }
    let idx = (values.len() * 95).div_ceil(100) - 1;
    *values.select_nth_unstable_by(idx, f32::total_cmp).1
}

pub fn run_scan_diff(
    nominal: &SceneMesh,
    scan: &PointCloud,
    opts: &ScanDiffOptions,
) -> ScanDiffReport {
    let mut report = ScanDiffReport::default();
    let (pose, iters, hits) = match icp::register(nominal, scan, opts) {
        Ok(res) => res,
        Err(err) => {
            report.diagnostics.push(failure(None, err));
            return report;
        }
    };
    report.transform = pose;
    report.iterations = iters;
    let mut distances = Vec::with_capacity(hits.len());
    let mut sum = 0_f64;
    let mut by_face = std::collections::BTreeMap::<_, Vec<usize>>::new();
    for h in hits {
        let delta = h.p.sub(h.q);
        let d = delta.len().copysign(delta.dot(h.normal));
        report.max_positive_mm = report.max_positive_mm.max(d);
        report.max_negative_mm = report.max_negative_mm.min(d);
        distances.push(d.abs());
        sum += f64::from(d).powi(2);
        by_face.entry(h.face).or_default().push(report.points.len());
        report.points.push(ScanPoint {
            aligned: h.p,
            nominal: h.q,
            normal: h.normal,
            face_id: h.face,
            signed_dev_mm: d,
            color: color(d, opts.tolerance_mm),
        });
    }
    report.p95_mm = p95(&mut distances);
    let side = |sign: f32| {
        report
            .points
            .iter()
            .map(|p| sign * p.signed_dev_mm)
            .filter(|&v| v > 0.)
            .collect::<Vec<_>>()
    };
    report.p95_positive_mm = p95(&mut side(1.));
    report.p95_negative_mm = -p95(&mut side(-1.));
    report.rms_mm = (sum / distances.len() as f64).sqrt() as f32;
    check_zone(
        &mut report.diagnostics,
        "scan",
        "P95 surface deviation",
        report.p95_mm,
        opts.tolerance_mm,
    );
    for ids in by_face.values_mut() {
        index_face(ids, &report.points, 0);
    }
    for v in &nominal.vertices {
        let mut best = (f32::INFINITY, [0.5; 3]);
        if let Some(ids) = by_face.get(&v.face_id) {
            nearest_color(ids, &report.points, Vec3::from_array(v.pos), 0, &mut best);
        }
        report.vertex_colors.push(best.1);
    }
    report.gdt = gdt::inspect(nominal, &report.points, opts, &mut report.diagnostics);
    report.passed = report.diagnostics.is_empty();
    report
}
