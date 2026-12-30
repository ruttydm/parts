//! Metal process screens in world mm. Assumes closed meshes, Z-up pouring /
//! building and no added supports. Use measured inputs for process planning.
#![forbid(unsafe_code)]
pub mod casting;
mod grid;
pub mod lpbf;
mod powder;
pub mod welding;
pub use casting::*;
pub use lpbf::*;
pub use welding::*;

use grid::Grid;
use parts_geom::{MeshBvh, SceneMesh, Vec3};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MetalFabSpec {
    pub voxel_mm: f32,
    pub casting: Option<CastingSpec>,
    pub welding: Option<WeldingSpec>,
    pub lpbf: Option<LpbfSpec>,
}

impl Default for MetalFabSpec {
    fn default() -> Self {
        Self {
            voxel_mm: 0.5,
            casting: Some(CastingSpec::default()),
            welding: None,
            lpbf: Some(LpbfSpec::default()),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MetalFabDiagnostic {
    pub code: String,
    pub message: String,
    pub position_mm: Option<Vec3>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct MetalFabReport {
    pub casting: Option<CastingReport>,
    pub welding: Option<WeldingReport>,
    pub lpbf: Option<LpbfReport>,
    pub diagnostics: Vec<MetalFabDiagnostic>,
    pub vertex_risk_01: Vec<f32>,
}

impl MetalFabReport {
    fn warn(&mut self, code: &str, message: impl Into<String>, position_mm: Option<Vec3>) {
        self.diagnostics.push(MetalFabDiagnostic {
            code: code.into(),
            message: message.into(),
            position_mm,
        });
    }

    // Distance falloff from a point or finite seam. Max blending preserves
    // individual warnings and does not depend on vertex density or order.
    fn paint(&mut self, mesh: &SceneMesh, a: Vec3, b: Vec3, radius: f32, risk: f32) {
        let v = b.sub(a);
        for (r, vertex) in self.vertex_risk_01.iter_mut().zip(&mesh.vertices) {
            let p = Vec3::from_array(vertex.pos).sub(a);
            let u = (p.dot(v) / v.len_sq().max(1e-12)).clamp(0., 1.);
            let d = p.sub(v.scale(u)).len() / radius.max(1e-6);
            *r = r.max(risk.clamp(0., 1.) / (1. + d * d));
        }
    }
}

pub fn analyze_metal_fab(doc: &PartDoc, mesh: &SceneMesh, spec: &MetalFabSpec) -> MetalFabReport {
    let mut report = MetalFabReport {
        vertex_risk_01: vec![0.; mesh.vertices.len()],
        ..Default::default()
    };
    if !doc.unit_errors.is_empty() || !doc.ref_errors.is_empty() {
        for error in &doc.unit_errors {
            report.warn("#UNIT!", error, None);
        }
        for error in &doc.ref_errors {
            report.warn("#REF!", error, None);
        }
        return report;
    }
    if let Some(w) = &spec.welding {
        match w.evaluate(w.sequence) {
            Err(message) => report.warn("#CAL!", message, None),
            Ok(result) => {
                if result.exceeds_tolerance {
                    report.warn(
                        "#WELD_WARP!",
                        format!(
                            "Predicted {:.3} mm warp exceeds {:.3} mm tolerance",
                            result.warpage_mm, w.tolerance_mm
                        ),
                        Some(result.schedule[0].start_mm),
                    );
                }
                for bead in &result.schedule {
                    report.paint(
                        mesh,
                        bead.start_mm,
                        bead.end_mm,
                        w.width_mm as f32 / 2.,
                        (result.warpage_mm / w.tolerance_mm) as f32,
                    );
                }
                report.welding = Some(result);
            }
        }
    }
    if spec.casting.is_none() && spec.lpbf.is_none() {
        if spec.welding.is_none() {
            report.warn("#CAL!", "select a fabrication process", None);
        }
        return report;
    }
    if mesh.indices.is_empty()
        || !mesh.indices.len().is_multiple_of(3)
        || mesh
            .indices
            .iter()
            .any(|&i| i as usize >= mesh.vertices.len())
        || mesh
            .vertices
            .iter()
            .any(|v| !v.pos.into_iter().all(f32::is_finite))
    {
        report.warn("#SOLID!", "missing or invalid triangle mesh", None);
        return report;
    }
    if !mesh.watertight {
        report.warn(
            "#SOLID!",
            "mesh marked open, voxel results are provisional",
            None,
        );
    }
    let tree = MeshBvh::from_scene(mesh);
    let grid = match Grid::new(&tree, spec.voxel_mm) {
        Ok(grid) => grid,
        Err(message) => {
            report.warn("#APPROX!", message, None);
            return report;
        }
    };
    let mut d = grid.signed_distance();
    if let Some(c) = spec.casting {
        if c.mold_constant().is_finite() && c.mold_constant() > 0. {
            let result = casting::analyze(&grid, &d, c);
            for h in &result.hotspots {
                report.warn(
                    "#HOTSPOT!",
                    format!(
                        "Local freeze {:.3} s, feed with Ø{:.2} mm riser",
                        h.freeze_s, h.riser.diameter_mm
                    ),
                    Some(h.center_mm),
                );
                report.paint(mesh, h.center_mm, h.center_mm, h.radius_mm as f32, 1.);
            }
            report.casting = Some(result);
        } else {
            report.warn("#CAL!", "invalid mold constant", None);
        }
    }
    if let Some(l) = &spec.lpbf {
        if grid.step > 0.75 {
            report.warn(
                "#APPROX!",
                "fewer than four cells across the powder gauge",
                None,
            );
        }
        match l.analyze(mesh, &tree, &grid, &mut d) {
            Err(message) => report.warn("#CAL!", message, None),
            Ok(result) => {
                for e in &result.edges {
                    let p = e.edge.tip_mm;
                    if e.recoater_crash {
                        report.warn(
                            "#RECOATER!",
                            format!(
                                "{:.1} µm curl, yaw {:.1}°, anchor spacing ≤ {:.2} mm",
                                e.curl_um, result.yaw_deg, e.max_anchor_spacing_mm
                            ),
                            Some(p),
                        );
                    }
                    report.paint(
                        mesh,
                        p,
                        p,
                        e.edge.width_mm as f32 * 0.5,
                        (e.curl_um / l.layer_um) as f32,
                    );
                }
                for t in &result.traps {
                    report.warn(
                        "#POWDER_TRAP!",
                        format!("{:.3} g trapped, add ≥3 mm drain", t.mass_g),
                        Some(t.escape_port_mm),
                    );
                    report.paint(
                        mesh,
                        t.center_mm,
                        t.escape_port_mm,
                        t.volume_mm3.cbrt() as f32 * 0.5,
                        1.,
                    );
                }
                report.lpbf = Some(result);
            }
        }
    }
    report
}
