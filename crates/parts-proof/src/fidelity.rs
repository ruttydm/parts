//! Distinguish exact imported surfaces from mesh approximations and freeform geometry.

use crate::{CheckItem, DiagnosticCode, EvidenceKind, ProofOptions, Severity};
use parts_geom::{SceneMesh, SurfaceKind};
use parts_lang::{ModelKind, PartDoc};

pub(super) fn evaluate(
    doc: &PartDoc,
    mesh: &SceneMesh,
    opts: &ProofOptions,
    cal_label: &str,
    checks: &mut Vec<CheckItem>,
) {
    if let ModelKind::External(ext_path) = &doc.model_kind {
        let cyl_count = mesh
            .faces
            .iter()
            .filter(|f| !f.is_bought && matches!(f.kind, SurfaceKind::Cylinder { .. }))
            .count();
        let analytic_count = mesh
            .faces
            .iter()
            .filter(|f| {
                !f.is_bought
                    && matches!(
                        f.kind,
                        SurfaceKind::Plane
                            | SurfaceKind::Cylinder { .. }
                            | SurfaceKind::Cone
                            | SurfaceKind::Sphere { .. }
                            | SurfaceKind::Torus { .. }
                    )
            })
            .count();
        let freeform_count = mesh
            .faces
            .iter()
            .filter(|f| !f.is_bought && matches!(f.kind, SurfaceKind::Freeform))
            .count();
        let brep_surface_count = analytic_count + freeform_count;
        let ext_lower = ext_path
            .extension()
            .and_then(|e| e.to_str())
            .map(|e| e.to_ascii_lowercase())
            .unwrap_or_default();
        let is_step_format = matches!(ext_lower.as_str(), "step" | "stp");
        let is_mesh_format = matches!(ext_lower.as_str(), "stl" | "3mf" | "obj");
        let is_triangle_soup_only =
            !mesh.faces.is_empty() && mesh.faces.iter().all(|f| f.path.ends_with(".surface"));
        let is_approx = if is_step_format && brep_surface_count > 0 && !is_triangle_soup_only {
            false
        } else {
            is_mesh_format || freeform_count > 0 || cyl_count == 0
        };
        let has_fit_rule = doc
            .must_rules
            .iter()
            .any(|r| r.raw.trim().starts_with("must fit("));

        let sev = if !is_approx {
            Severity::Pass
        } else if opts.require_exact_brep || has_fit_rule {
            Severity::Fail
        } else {
            Severity::Warn
        };

        checks.push(CheckItem {
            code: DiagnosticCode::Approx,
            severity: sev,
            title: "Imported geometry fidelity".into(),
            face: None,
            detail: if !is_approx {
                format!(
                    "Imported exact analytic/NURBS B-rep CAD ({} faces: {} analytic, {} cylinders, {} NURBS) from `{}`.",
                    mesh.faces.len(),
                    analytic_count,
                    cyl_count,
                    freeform_count,
                    ext_path.display()
                )
            } else {
                format!(
                    "Imported mesh-only / approximate geometry (`{}`: {} faces, {} analytic cylinders, {} freeform faces) cannot be certified as exact B-rep{}.",
                    ext_path.display(),
                    mesh.faces.len(),
                    cyl_count,
                    freeform_count,
                    if sev == Severity::Fail {
                        " under strict exact-fit/B-rep verification"
                    } else {
                        "; export STEP or rebuild natively for exact bore metrology"
                    }
                )
            },
            measured: if !is_approx {
                format!("{analytic_count} analytic · {freeform_count} NURBS")
            } else {
                format!("{cyl_count} analytic cyl · {freeform_count} freeform")
            },
            limit: if opts.require_exact_brep {
                "Exact analytic B-rep required".into()
            } else {
                "Analytic B-rep recommended".into()
            },
            evidence: if is_approx {
                EvidenceKind::Estimated
            } else {
                EvidenceKind::Exact
            },
            calibration: cal_label.to_owned(),
        });
    } else {
        let freeform_faces: Vec<&str> = mesh
            .faces
            .iter()
            .filter(|f| {
                !f.is_bought
                    && matches!(f.kind, SurfaceKind::Freeform)
                    && !f.path.ends_with(".tpms")
                    && !(matches!(doc.model_kind, ModelKind::ServoBracket)
                        && f.path.starts_with("nurbs_shroud."))
            })
            .map(|f| f.path.as_str())
            .collect();
        if !freeform_faces.is_empty() {
            checks.push(CheckItem {
                code: DiagnosticCode::Approx,
                severity: if opts.require_exact_brep {
                    Severity::Fail
                } else {
                    Severity::Warn
                },
                title: "Approximate freeform geometry".into(),
                face: freeform_faces.first().map(|s| (*s).to_string()),
                detail: format!(
                    "{} printed face(s) fell back to approximate mesh/freeform representation ({}); exact analytic B-rep precision is unavailable.",
                    freeform_faces.len(),
                    freeform_faces.iter().take(3).copied().collect::<Vec<_>>().join(", ")
                ),
                measured: format!("{} freeform face(s)", freeform_faces.len()),
                limit: "0 approximate faces".into(),
                evidence: EvidenceKind::Estimated,
                calibration: cal_label.to_owned(),
            });
        }
    }
}
