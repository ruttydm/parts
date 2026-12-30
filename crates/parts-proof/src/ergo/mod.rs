//! Human ergonomics and tool access (P13.3). World coordinates in mm, Z up.
//! Checks are findings only. Successful measurements remain in the typed results.
#![forbid(unsafe_code)]

pub mod anthropometry;
mod collision;
mod discovery;
pub mod tools;

pub use anthropometry::{ANSUR_II, DutyCycle, GripResult, GripSpec, HandFit, HandProfile};
pub use tools::{
    DIN_911, DriverSpec, FastenerAccessResult, HexKey, SolderAccessResult, SolderSite,
};

use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::{SceneMesh, Vec3};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ErgoSpec {
    /// Omit for stationary assemblies.
    pub grip: Option<GripSpec>,
    pub driver: DriverSpec,
    /// Explicit sites take precedence over discovered sites of the same name.
    pub solder_sites: Vec<SolderSite>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ErgoReport {
    pub checks: Vec<CheckItem>,
    pub passed: bool,
    pub fasteners: Vec<FastenerAccessResult>,
    pub grip: Option<GripResult>,
    pub solder_sites: Vec<SolderAccessResult>,
    /// Maximum of blocking triangle, fastener and local wrist-load risks.
    pub vertex_risk_01: Vec<f32>,
}

impl ErgoReport {
    fn fail(
        &mut self,
        code: DiagnosticCode,
        name: &str,
        title: &str,
        measured: String,
        limit: &str,
    ) {
        self.passed = false;
        self.checks.push(CheckItem {
            code,
            severity: Severity::Fail,
            title: title.into(),
            face: Some(name.into()),
            detail: format!("{name} — {title}, {measured}"),
            measured,
            limit: limit.into(),
            evidence: if code == DiagnosticCode::ErgoTorque {
                EvidenceKind::Calculated
            } else {
                EvidenceKind::Estimated
            },
            calibration: "Static ergonomic screening / tessellated tool envelopes".into(),
        });
    }

    fn unknown(&mut self, name: &str, reason: &str) {
        self.fail(
            DiagnosticCode::Ref,
            name,
            "Access assessment incomplete",
            reason.into(),
            "resolved geometry and finite dimensions",
        );
    }
}

fn finite(v: Vec3) -> bool {
    v.to_array().iter().all(|x| x.is_finite())
}

/// Audit the assembled, unexploded mesh. The 1° wrench bins are conservative
/// swept bounds. The iron search samples 2° tilt and 5° azimuth increments.
/// These are design checks, not physical safety certification.
pub fn audit_ergo_and_tools(doc: &PartDoc, mesh: &SceneMesh, spec: &ErgoSpec) -> ErgoReport {
    let mut report = ErgoReport {
        passed: true,
        vertex_risk_01: vec![0.; mesh.vertices.len()],
        ..Default::default()
    };
    if !mesh.indices.len().is_multiple_of(3)
        || mesh
            .indices
            .iter()
            .any(|&i| i as usize >= mesh.vertices.len())
        || mesh
            .vertices
            .iter()
            .any(|v| !finite(Vec3::from_array(v.pos)))
    {
        report.unknown(&mesh.name, "invalid triangle data");
        return report;
    }
    if let Some(grip) = &spec.grip {
        report.grip = anthropometry::evaluate(mesh, grip, &mut report);
    }
    let sockets = discovery::sockets(mesh, &mut report);
    let sites = discovery::sites(doc, mesh, spec, &mut report);
    if sockets.is_empty() && sites.is_empty() {
        return report;
    }
    let obstacles = collision::Obstacles::new(mesh);
    if spec.driver.valid() {
        for socket in sockets {
            tools::fastener(&obstacles, socket, spec.driver, &mut report);
        }
    } else if !sockets.is_empty() {
        report.unknown("driver", "invalid driver dimensions");
    }
    for site in sites {
        tools::solder(&obstacles, site, &mut report);
    }
    report
}
