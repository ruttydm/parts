//! Report sketch constraint solver status and remaining degrees of freedom.

use crate::{CheckItem, DiagnosticCode, EvidenceKind, Severity};
use parts_geom::SketchStatus;
use parts_lang::{PartDoc, evaluate_doc_sketches};

pub(super) fn evaluate(doc: &PartDoc, checks: &mut Vec<CheckItem>) {
    for (name, rep, profile_opt) in evaluate_doc_sketches(doc) {
        let (sev, detail, measured) = match &rep.status {
            SketchStatus::FullyConstrained => (
                Severity::Pass,
                format!(
                    "Sketch `{name}` is fully constrained (rank {}/{}, {} iters, rms {:.2e}{}).",
                    rep.jacobian_rank,
                    rep.variables,
                    rep.iterations,
                    rep.rms_residual,
                    if profile_opt.is_some() {
                        ", closed Profile2D extracted"
                    } else {
                        ""
                    }
                ),
                format!("0 free DOF (rank {}/{})", rep.jacobian_rank, rep.variables),
            ),
            SketchStatus::UnderConstrained { free_dof } => (
                Severity::Fail,
                format!(
                    "#SKETCH! Sketch `{name}` is under-constrained with {free_dof} free DOF (rank {}/{}).",
                    rep.jacobian_rank, rep.variables
                ),
                format!("{free_dof} free DOF"),
            ),
            SketchStatus::OverConstrained { conflicting } => (
                Severity::Fail,
                format!(
                    "#SKETCH! Sketch `{name}` is over-constrained (eqs {} > rank {}): [{}].",
                    rep.equations,
                    rep.jacobian_rank,
                    conflicting.join(", ")
                ),
                format!(
                    "{} conflicting/redundant",
                    rep.equations.saturating_sub(rep.jacobian_rank)
                ),
            ),
            SketchStatus::Unsolvable { residual } => (
                Severity::Fail,
                format!("#SKETCH! Sketch `{name}` is unsolvable (max residual {residual:.3e})."),
                format!("residual {residual:.2e}"),
            ),
        };
        checks.push(CheckItem {
            code: DiagnosticCode::SketchDof,
            severity: sev,
            title: format!("2D sketch constraint DOF ({name})"),
            face: Some(name),
            detail,
            measured,
            limit: "0 free DOF (fully constrained)".into(),
            evidence: EvidenceKind::Exact,
            calibration: "LM + Jacobi SVD".into(),
        });
    }
}
