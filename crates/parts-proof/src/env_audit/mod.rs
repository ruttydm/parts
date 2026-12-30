//! Environmental design screening. Galvanic potentials, area weighting and
//! compatibility grades are engineering assumptions, not corrosion rates or
//! qualified service-life predictions. Confirm actual media, grades and coatings.
#![forbid(unsafe_code)]

mod galvanic;
mod polymer;

pub use galvanic::{Conductor, Environment, GalvanicPair, anodic_index_v};
pub use polymer::{Compatibility, Exposure, Polymer, PolymerVerdict, compatibility};

use crate::{
    CheckItem, DiagnosticCode as Code, Severity,
    comply::{Audit, material},
};
use parts_geom::SceneMesh;
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct EnvAuditSpec {
    pub environment: Environment,
    /// Explicit electrical connections, even when there is a geometric gap.
    pub bolted: Vec<(String, String)>,
    /// Confirmed electrical breaks, e.g. nylon washers with insulating sleeves.
    pub isolated: Vec<(String, String)>,
    /// Aluminum parts with verified continuous insulation at the interfaces.
    pub anodized: Vec<String>,
    /// Global service media. BrakeFluid means glycol-based DOT 3/4 fluid.
    pub exposures: Vec<Exposure>,
    /// Additional exposures restricted to a particular part.
    pub part_exposures: Vec<(String, Exposure)>,
    /// Qualified coating/liner for the specific medium and conditions of use.
    pub qualified_barriers: Vec<(String, Exposure)>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EnvAuditReport {
    pub checks: Vec<CheckItem>,
    pub passed: bool,
    pub pairs: Vec<GalvanicPair>,
    pub polymers: Vec<PolymerVerdict>,
    pub vertex_risk_01: Vec<f32>,
}

pub fn audit_environment(doc: &PartDoc, mesh: &SceneMesh, spec: &EnvAuditSpec) -> EnvAuditReport {
    let mut a = Audit::new(mesh);
    let mut report = EnvAuditReport::default();
    if a.valid {
        for (one, two) in spec.bolted.iter().chain(&spec.isolated) {
            a.part(one);
            a.part(two);
            if one == two {
                a.unknown(
                    Code::Ref,
                    one,
                    "Electrical connection requires distinct parts",
                );
            }
        }
        for name in &spec.anodized {
            if let Some(p) = a.part(name)
                && Conductor::parse(material(doc, p)) != Some(Conductor::Aluminum)
            {
                a.unknown(
                    Code::Ref,
                    name,
                    "Anodizing credit requires a supported aluminum alloy",
                );
            }
        }
        for (name, _) in spec.part_exposures.iter().chain(&spec.qualified_barriers) {
            a.part(name);
        }
        let mut metals = Vec::new();
        for p in &mesh.parts {
            let m = material(doc, p);
            let polymer = Polymer::parse(m);
            let conductor = Conductor::parse(m);
            if let Some(c) = conductor {
                metals.push((p, c));
            }
            if let Some(poly) = polymer {
                polymer::evaluate(&mut a, p, poly, spec, &mut report.polymers);
            } else if conductor.is_none() {
                a.unknown(
                    Code::Cal,
                    &p.name,
                    &format!("Unclassified material '{m}'. Supply a supported material grade."),
                );
                a.mark(p.part_id, None, 1.);
            }
        }
        galvanic::evaluate(&mut a, &metals, spec, &mut report.pairs);
    }
    report.passed = a.passed();
    report.checks = a.checks;
    report.vertex_risk_01 = a.risk;
    report
}
