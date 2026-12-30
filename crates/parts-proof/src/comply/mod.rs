//! Design screening for declared hazards and the supplied, un-exploded assembly.
//! A pass is limited to enabled checks and supplied declarations. These estimates
//! do not replace physical tests, certification or a product-specific standards review.
#![forbid(unsafe_code)]

mod bom;
mod choke;
pub(crate) mod geometry;
mod motion;
mod probe;
mod touch;

pub use bom::MaterialDeclaration;
pub use choke::SmallPartMeasurement;
pub use motion::{GapSweep, PinchMeasurement};
pub use probe::{Aperture, Hazard, HazardKind, ProbeMeasurement};
pub use touch::{Touch, TouchDuration, TouchMeasurement, burn_limit_c, thermal_effusivity};

use crate::{CheckItem, DiagnosticCode as Code, EvidenceKind, Severity};
use geometry::Body;
use parts_geom::{PartInstance, PartKind, SceneMesh};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ComplianceSpec {
    pub apertures: Vec<Aperture>,
    pub hazards: Vec<Hazard>,
    /// Additional measured or simulated gaps. Document joints are checked automatically.
    pub gaps: Vec<GapSweep>,
    /// Part names. Bought hardware is included automatically.
    pub detachable: Vec<String>,
    /// Include fixed printed solids as potential loose parts as well.
    pub check_all_small_parts: bool,
    pub touches: Vec<Touch>,
    pub require_rohs: bool,
    pub require_ul94_v0: bool,
    pub mains: bool,
    pub li_ion: bool,
    /// Names of enclosure parts. Defaults to all printed parts.
    pub enclosures: Vec<String>,
    pub require_food_safe: bool,
    /// Names of food-contact parts. Defaults to the whole assembly.
    pub food_contact: Vec<String>,
    pub nozzle_material: Option<String>,
    /// Evidence keyed by part name or bought BOM alias.
    pub declarations: BTreeMap<String, MaterialDeclaration>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ComplianceReport {
    pub checks: Vec<CheckItem>,
    pub passed: bool,
    pub probes: Vec<ProbeMeasurement>,
    pub pinches: Vec<PinchMeasurement>,
    pub small_parts: Vec<SmallPartMeasurement>,
    pub touches: Vec<TouchMeasurement>,
    pub vertex_risk_01: Vec<f32>,
}

pub fn audit_compliance(
    doc: &PartDoc,
    mesh: &SceneMesh,
    spec: &ComplianceSpec,
) -> ComplianceReport {
    let mut audit = Audit::new(mesh);
    let mut report = ComplianceReport::default();
    if audit.valid {
        probe::run(&mut audit, spec, &mut report.probes);
        motion::run(&mut audit, doc, spec, &mut report.pinches);
        choke::run(&mut audit, spec, &mut report.small_parts);
        touch::run(&mut audit, doc, spec, &mut report.touches);
        bom::run(&mut audit, doc, spec);
    }
    report.passed = audit.passed();
    report.checks = audit.checks;
    report.vertex_risk_01 = audit.risk;
    report
}

pub(crate) fn material<'a>(doc: &'a PartDoc, p: &'a PartInstance) -> &'a str {
    if p.material.trim().is_empty() && p.kind == PartKind::Printed {
        &doc.material
    } else {
        &p.material
    }
}

pub(crate) struct Audit<'a> {
    pub mesh: &'a SceneMesh,
    pub bodies: BTreeMap<u32, Body>,
    pub checks: Vec<CheckItem>,
    pub risk: Vec<f32>,
    pub valid: bool,
}

impl<'a> Audit<'a> {
    pub fn new(mesh: &'a SceneMesh) -> Self {
        let mut audit = Self {
            mesh,
            checks: vec![],
            risk: vec![0.; mesh.vertices.len()],
            bodies: BTreeMap::new(),
            valid: false,
        };
        if mesh.parts.is_empty()
            || !mesh.indices.len().is_multiple_of(3)
            || mesh
                .indices
                .iter()
                .any(|&i| i as usize >= mesh.vertices.len())
            || mesh
                .vertices
                .iter()
                .any(|v| !v.pos.into_iter().all(f32::is_finite))
            || mesh.indices.as_chunks::<3>().0.iter().any(|tri| {
                let [a, b, c] = tri.map(|i| mesh.vertices[i as usize].part_id);
                a != b || b != c || !mesh.parts.iter().any(|p| p.part_id == a)
            })
        {
            audit.unknown(
                Code::Solid,
                "assembly",
                "Missing or invalid triangle geometry",
            );
            return audit;
        }
        for p in &mesh.parts {
            if audit.bodies.contains_key(&p.part_id)
                || mesh.parts.iter().filter(|q| q.name == p.name).count() != 1
            {
                audit.unknown(Code::Ref, &p.name, "Ambiguous part ID or name");
                return audit;
            }
            if let Some(body) = Body::new(mesh, p.part_id) {
                audit.bodies.insert(p.part_id, body);
            } else {
                audit.unknown(Code::Solid, &p.name, "Missing or degenerate part surface");
                return audit;
            }
        }
        audit.valid = true;
        audit
    }

    pub fn part(&mut self, name: &str) -> Option<&'a PartInstance> {
        let p = self.mesh.parts.iter().find(|p| p.name == name);
        if p.is_none() {
            self.unknown(Code::Ref, name, "Part not found");
        }
        p
    }

    pub fn passed(&self) -> bool {
        self.checks.iter().all(|c| c.severity == Severity::Pass)
    }

    pub fn mark(&mut self, id: u32, face: Option<u32>, risk: f32) {
        for (v, r) in self.mesh.vertices.iter().zip(&mut self.risk) {
            if v.part_id == id && face.is_none_or(|f| f == v.face_id) {
                *r = r.max(risk.clamp(0., 1.));
            }
        }
    }

    pub fn unknown(&mut self, code: Code, name: &str, reason: &str) {
        self.check(
            code,
            Severity::Fail,
            name,
            "Incomplete evidence",
            "unknown",
            "resolved input",
            reason,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn check(
        &mut self,
        code: Code,
        severity: Severity,
        name: &str,
        title: &str,
        measured: impl Into<String>,
        limit: impl Into<String>,
        detail: impl Into<String>,
    ) {
        self.checks.push(CheckItem {
            code,
            severity,
            title: title.into(),
            face: Some(name.into()),
            measured: measured.into(),
            limit: limit.into(),
            detail: detail.into(),
            evidence: EvidenceKind::Estimated,
            calibration: "design screen · supplied geometry and declarations".into(),
        });
    }
}
