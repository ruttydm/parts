//! Independent member screening. Geometry is inferred from axis-aligned
//! envelopes and end rings. No assembly load paths are inferred.
use super::{
    BalanceGrade, BoundaryCondition, ColumnSpec, PanelGeometry, PanelSpec, RotorReport, RotorSpec,
    ShellSpec, StabilityDiagnostic, WHIRL, check_load, positive,
};
use parts_geom::{PartInstance, PartKind, SceneMesh, SurfaceKind};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct StabilitySpec {
    /// Isotropic material override for all selected structural members.
    pub e_mpa: f64,
    pub poisson: f64,
    pub bc: BoundaryCondition,
    /// Reference force applied separately to each member.
    pub axial_load_n: f64,
    pub shell_knockdown: bool,
    pub rpm: f64,
    pub balance_grade: BalanceGrade,
    pub min_separation_pct: f64,
    /// Fallback shaft/disk properties and bearing parameters. Scene geometry
    /// overrides corresponding dimensions. rpm sets service speed.
    pub rotor: RotorSpec,
}

impl Default for StabilitySpec {
    fn default() -> Self {
        Self {
            e_mpa: 70000.,
            poisson: 0.33,
            bc: BoundaryCondition::PinnedPinned,
            axial_load_n: 1000.,
            shell_knockdown: true,
            rpm: 0.,
            balance_grade: BalanceGrade::G2_5,
            min_separation_pct: 15.,
            rotor: RotorSpec::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum MemberKind {
    Column,
    Shaft,
    Wall,
    Shell,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MemberResult {
    pub part_id: u32,
    pub kind: MemberKind,
    pub elastic_load_factor: f64,
    pub load_factor: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StabilityReport {
    pub members: Vec<MemberResult>,
    /// Minimum elastic load factor before shell knockdown.
    pub lambda_min: Option<f64>,
    /// Minimum adjusted capacity divided by reference load.
    pub buckle_sf: Option<f64>,
    /// buckle_sf - 1
    pub safety_margin: Option<f64>,
    pub whirl_margin_pct: Option<f64>,
    pub rotor: Option<RotorReport>,
    pub rotor_model: Option<RotorSpec>,
    pub shaft_part_id: Option<u32>,
    pub disk_part_id: Option<u32>,
    pub diagnostics: Vec<StabilityDiagnostic>,
    pub vertex_risk_01: Vec<f32>,
}

#[derive(Clone, Copy)]
struct Round {
    outer: f64,
    inner: f64,
    length: f64,
}

// Require two planar ends and one or two concentric vertex rings. Checking
// the actual radii excludes square boxes, patterned features and tori.
fn round_section(mesh: &SceneMesh, part: &PartInstance, points: &[[f32; 3]]) -> Option<Round> {
    let size = part.bounds.size().to_array().map(f64::from);
    let center = part.bounds.center().to_array().map(f64::from);
    for axis in 0..3 {
        let i = (axis + 1) % 3;
        let j = (axis + 2) % 3;
        let length = size[axis];
        // An odd tessellation need not include both extrema. Prefer the
        // analytic cylinder radius and area centroid when available.
        let analytic = mesh
            .faces
            .iter()
            .filter(|f| f.part_id == part.part_id)
            .filter_map(|f| match f.kind {
                SurfaceKind::Cylinder {
                    radius,
                    axis: direction,
                } if direction.to_array()[axis].abs() > 0.99999 => {
                    Some((f64::from(radius), f.centroid.to_array().map(f64::from)))
                }
                _ => None,
            })
            .max_by(|a, b| a.0.total_cmp(&b.0));
        let (outer, center) = analytic.unwrap_or((size[i] / 2., center));
        let tol = outer * 0.00002;
        if !positive(&[outer]) || (size[i] - size[j]).abs() > 0.05 * outer {
            continue;
        }
        let mut inner: Option<f64> = None;
        let mut ends = [0u16; 2];
        let ok = points.iter().all(|p| {
            let z = f64::from(p[axis]) - center[axis];
            if (z.abs() - length / 2.).abs() > 1e-4 * length {
                return false;
            }
            let x = f64::from(p[i]) - center[i];
            let y = f64::from(p[j]) - center[j];
            let radius = x.hypot(y);
            if (radius - outer).abs() <= tol {
                let sector = ((y.atan2(x) / PI + 1.) * 8.) as usize % 16;
                ends[usize::from(z > 0.)] |= 1 << sector;
                true
            } else if radius < outer {
                (radius - *inner.get_or_insert(radius)).abs() <= tol
            } else {
                false
            }
        });
        if ok && ends.iter().all(|e| e.count_ones() >= 8) {
            return Some(Round {
                outer,
                inner: inner.unwrap_or(0.),
                length,
            });
        }
    }
    None
}

fn member(
    part: &PartInstance,
    round: Option<Round>,
    spec: &StabilitySpec,
) -> Result<Option<MemberResult>, &'static str> {
    let part_id = part.part_id;
    let e_mpa = spec.e_mpa;
    let compression_n = spec.axial_load_n;
    let poisson = spec.poisson;
    let beam = |length_mm, inertia_mm4| -> Result<f64, &'static str> {
        let column = ColumnSpec {
            length_mm,
            e_mpa,
            inertia_mm4,
            compression_n,
            elements: 12,
            boundary: spec.bc,
        };
        Ok(column.assemble()?.modes(1)?[0].load_factor)
    };
    let (kind, elastic_load_factor, load_factor) = if let Some(r) = round {
        let t = r.outer - r.inner;
        let radius_mm = (r.outer + r.inner) / 2.;
        let inertia = PI / 4. * (r.outer.powi(4) - r.inner.powi(4));
        if radius_mm / t >= 10. {
            let shell = ShellSpec {
                radius_mm,
                thickness_mm: t,
                e_mpa,
                poisson,
                compression_n,
            }
            .solve()?;
            let global = beam(r.length, inertia)?;
            let raw = (shell.load_factor / shell.knockdown).min(global);
            let adjusted = if spec.shell_knockdown {
                shell.load_factor.min(global)
            } else {
                raw
            };
            return Ok(Some(MemberResult {
                part_id,
                kind: MemberKind::Shell,
                elastic_load_factor: raw,
                load_factor: adjusted,
            }));
        }
        if r.length < 5. * r.outer {
            return Ok(None);
        }
        let factor = beam(r.length, inertia)?;
        let kind = if r.inner <= 0.002 * r.outer {
            MemberKind::Shaft
        } else {
            MemberKind::Column
        };
        (kind, factor, factor)
    } else {
        let mut dims = part.bounds.size().to_array().map(f64::from);
        dims.sort_by(f64::total_cmp);
        let [t, w, l] = dims;
        // Reject sparse envelopes such as radial patterns.
        if l < 5. * t || f64::from(part.volume_mm3) < 0.65 * t * w * l {
            return Ok(None);
        }
        if w >= 5. * t {
            let panel = PanelSpec {
                geometry: PanelGeometry::Plate { width_mm: w },
                length_mm: l,
                thickness_mm: t,
                e_mpa,
                poisson,
                compression_n,
            };
            // For uniaxial compression n=1 minimizes the plate eigenvalue.
            let factor = panel.assemble((l / w).ceil() as usize, 1)?.modes(1)?[0].load_factor;
            (MemberKind::Wall, factor, factor)
        } else {
            let factor = beam(l, w * t.powi(3) / 12.)?;
            (MemberKind::Column, factor, factor)
        }
    };
    Ok(Some(MemberResult {
        part_id,
        kind,
        elastic_load_factor,
        load_factor,
    }))
}

fn attach(
    report: &mut StabilityReport,
    part_id: Option<u32>,
    diagnostics: Vec<StabilityDiagnostic>,
) {
    for mut d in diagnostics {
        d.part_id = part_id;
        report.diagnostics.push(d);
    }
}

fn issue(report: &mut StabilityReport, part_id: Option<u32>, message: &str) {
    attach(
        report,
        part_id,
        vec![StabilityDiagnostic::new("#APPROX!", message)],
    );
}

pub fn analyze_stability(mesh: &SceneMesh, spec: &StabilitySpec) -> StabilityReport {
    let mut report = StabilityReport {
        members: vec![],
        lambda_min: None,
        buckle_sf: None,
        safety_margin: None,
        whirl_margin_pct: None,
        rotor: None,
        rotor_model: None,
        shaft_part_id: None,
        disk_part_id: None,
        diagnostics: vec![],
        vertex_risk_01: vec![-1.; mesh.vertices.len()],
    };
    if !positive(&[spec.e_mpa, spec.axial_load_n])
        || !(spec.poisson > -1. && spec.poisson < 0.5)
        || !spec.rpm.is_finite()
        || spec.rpm < 0.
        || !(0.0..=100.).contains(&spec.min_separation_pct)
    {
        issue(
            &mut report,
            None,
            "Invalid material, compression, speed or separation target",
        );
        return report;
    }
    let mut vertices = BTreeMap::<u32, Vec<[f32; 3]>>::new();
    for v in &mesh.vertices {
        vertices.entry(v.part_id).or_default().push(v.pos);
    }
    let mut risks = BTreeMap::new();
    let mut model = spec.rotor;
    let mut longest = 0.;
    let mut heaviest = 0.;
    for p in &mesh.parts {
        let id = p.part_id;
        let Some(points) = vertices.get(&id) else {
            continue;
        };
        if !matches!(p.kind, PartKind::Printed) {
            continue;
        }
        if !positive(&p.bounds.size().to_array().map(f64::from))
            || !p.volume_mm3.is_finite()
            || points.iter().flatten().any(|v| !v.is_finite())
        {
            issue(&mut report, Some(id), "Invalid part geometry");
            continue;
        }
        let round = round_section(mesh, p, points);
        if spec.rpm > 0.
            && let Some(r) = round
        {
            // Longest solid shaft and heaviest named rotor disk.
            if r.inner <= 0.002 * r.outer && r.length >= 5. * r.outer && r.length > longest {
                model.shaft_length_mm = r.length;
                model.shaft_diameter_mm = 2. * r.outer;
                model.e_mpa = spec.e_mpa;
                report.shaft_part_id = Some(id);
                longest = r.length;
            }
            let name = p.name.to_ascii_lowercase();
            let mass = f64::from(p.mass_g) * 0.001;
            if (name.contains("rotor") || name.contains("disk"))
                && r.length < r.outer
                && mass.is_finite()
                && mass > heaviest
            {
                model.disk_mass_kg = mass;
                model.polar_inertia_kg_m2 = mass * (r.outer * r.outer + r.inner * r.inner) * 0.5e-6;
                model.diametral_inertia_kg_m2 =
                    model.polar_inertia_kg_m2 / 2. + mass * (r.length * 0.001).powi(2) / 12.;
                report.disk_part_id = Some(id);
                heaviest = mass;
            }
        }
        match member(p, round, spec) {
            Ok(Some(m)) => {
                attach(&mut report, Some(id), check_load(m.load_factor));
                if m.kind == MemberKind::Shell
                    && spec.shell_knockdown
                    && round
                        .is_some_and(|r| (r.outer + r.inner) / (2. * (r.outer - r.inner)) > 1500.)
                {
                    issue(
                        &mut report,
                        Some(id),
                        "SP-8007 curve extrapolated above R/t = 1500",
                    );
                }
                risks.insert(id, m.load_factor.recip().min(1.));
                report.members.push(m);
            }
            Ok(None) => {}
            Err(msg) => issue(&mut report, Some(id), msg),
        }
    }
    report.lambda_min = report
        .members
        .iter()
        .map(|m| m.elastic_load_factor)
        .reduce(f64::min);
    report.buckle_sf = report
        .members
        .iter()
        .map(|m| m.load_factor)
        .reduce(f64::min);
    report.safety_margin = report.buckle_sf.map(|sf| sf - 1.);
    if report.members.is_empty() {
        issue(&mut report, None, "No supported slender members found");
    }
    if spec.rpm > 0. {
        model.rated_rpm = spec.rpm;
        model.grade = spec.balance_grade;
        if report.shaft_part_id.is_none() {
            issue(
                &mut report,
                None,
                "No solid shaft identified. Using configured shaft geometry and modulus",
            );
        }
        if report.disk_part_id.is_none() {
            issue(
                &mut report,
                None,
                "No named rotor disk identified. Using configured disk mass and inertia",
            );
        }
        let speeds: Vec<_> = (0..=60).map(|i| spec.rpm * (i as f64 / 40.)).collect();
        match model.sweep(&speeds, spec.rpm) {
            Ok(mut rotor) => {
                let pct = rotor.separation_margin * 100.;
                report.whirl_margin_pct = Some(pct);
                if pct < spec.min_separation_pct && rotor.diagnostics.is_empty() {
                    rotor.diagnostics.push(StabilityDiagnostic::new(
                        WHIRL,
                        format!("Separation {pct:.2}% below requested margin"),
                    ));
                }
                let target = spec.min_separation_pct.max(15.);
                let risk = if pct <= target { 1. } else { target / pct };
                for id in [report.shaft_part_id, report.disk_part_id]
                    .into_iter()
                    .flatten()
                {
                    let v = risks.entry(id).or_default();
                    *v = v.max(risk);
                }
                let id = report.shaft_part_id.or(report.disk_part_id);
                attach(&mut report, id, rotor.diagnostics.clone());
                report.rotor_model = Some(model);
                report.rotor = Some(rotor);
            }
            Err(msg) => issue(&mut report, None, msg),
        }
    }
    for (v, r) in mesh.vertices.iter().zip(&mut report.vertex_risk_01) {
        if let Some(risk) = risks.get(&v.part_id) {
            *r = *risk as f32;
        }
    }
    report
}
