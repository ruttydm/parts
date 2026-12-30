//! Reconstruct single, planar extrusions from millimetre scans (P13.10).
//! The scan must include the perimeter and bore walls. Results are geometric
//! estimates, not manufacturing tolerances or a structural certification.
#![forbid(unsafe_code)]

mod circles;
mod gear_recover;
mod ingest;
mod reinforce;
mod symmetry;

use crate::{BRepAssembly, SceneMesh, Vec2, Vec3};
pub use ingest::{AlignedScan, align_points, read_points};
pub use reinforce::Reinforcement;
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PartKind {
    SpurGear,
    SymmetricBracket,
}

#[derive(Clone, Debug)]
pub struct CloneRepairSpec {
    /// None selects by evidence for a periodic tooth profile.
    pub part_kind: Option<PartKind>,
    pub reinforce: bool,
    /// Required for flat silhouettes without any depth information.
    pub thickness_mm: Option<f32>,
    /// Optional point in the original scan on the mirror plane, for a
    /// featureless spine with no identifiable pair of shoulders.
    pub spine_center: Option<Vec3>,
    /// Reference load in N for comparing nominal bending stresses.
    pub load_n: f32,
}

impl Default for CloneRepairSpec {
    fn default() -> Self {
        Self {
            part_kind: None,
            reinforce: false,
            thickness_mm: None,
            spine_center: None,
            load_n: 1.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GearDimensions {
    pub center_mm: Vec2,
    pub teeth: u32,
    pub module_mm: f32,
    pub pitch_diameter_mm: f32,
    pub tip_diameter_mm: f32,
    pub root_diameter_mm: f32,
    pub bore_diameter_mm: f32,
    pub face_width_mm: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bore {
    pub center_mm: Vec2,
    pub diameter_mm: f32,
}

#[derive(Clone, Debug)]
pub struct BracketDimensions {
    /// Plane in original scan coordinates, dot(normal, p) = offset.
    pub mirror_normal: Vec3,
    pub mirror_offset_mm: f32,
    /// In the replacement frame, X points toward the missing ear.
    pub bores: Vec<Bore>,
    pub span_mm: f32,
    pub width_mm: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct MissingSector {
    /// CCW from the aligned scan's +X, wrapping through 360 if needed.
    pub start_deg: f32,
    pub sweep_deg: f32,
    pub missing_teeth: u32,
}

#[derive(Clone, Debug)]
pub struct Fracture {
    /// Position and outward normal in original scan coordinates.
    pub centroid_mm: Vec3,
    pub normal: Vec3,
    pub sector: Option<MissingSector>,
}

#[derive(Clone, Debug)]
pub struct CloneRepairReport {
    pub part_kind: PartKind,
    pub thickness_mm: f32,
    pub gear: Option<GearDimensions>,
    pub bracket: Option<BracketDimensions>,
    pub fracture: Fracture,
    pub reinforcement: Reinforcement,
    pub mesh: SceneMesh,
    pub parts_source: String,
}

pub fn clone_and_repair_file(
    path: &Path,
    spec: &CloneRepairSpec,
) -> Result<CloneRepairReport, String> {
    clone_and_repair_points(&read_points(path)?, spec)
}

pub fn clone_and_repair_mesh(
    mesh: &SceneMesh,
    spec: &CloneRepairSpec,
) -> Result<CloneRepairReport, String> {
    clone_and_repair_points(&ingest::vertices(mesh), spec)
}

pub fn clone_and_repair_points(
    points: &[Vec3],
    spec: &CloneRepairSpec,
) -> Result<CloneRepairReport, String> {
    if !spec.load_n.is_finite()
        || spec.load_n <= 0.0
        || spec.spine_center.is_some_and(|p| !p.len_sq().is_finite())
    {
        return Err("invalid spine reference or bending load".into());
    }
    let scan = align_points(points, spec.thickness_mm)?;
    let mut bores = circles::find_bores(&scan.points);
    if scan.wall_points.len() >= 16 {
        for bore in circles::find_bores(&scan.wall_points) {
            if !bores
                .iter()
                .any(|b| b.center_mm.dist(bore.center_mm) < 0.5 * b.diameter_mm)
                && scan
                    .points
                    .iter()
                    .all(|p| p.dist(bore.center_mm) >= 0.5 * bore.diameter_mm - 0.15)
            {
                bores.push(bore);
            }
        }
    }
    if spec.part_kind != Some(PartKind::SymmetricBracket) {
        if let Some((gear, fracture)) = gear_recover::recover(&scan, &bores) {
            return reinforce::gear(gear, fracture, spec);
        }
        if spec.part_kind.is_some() {
            return Err(
                "#FIT! no supported periodic gear with a shaft bore and 1–5 missing teeth".into(),
            );
        }
    }
    symmetry::repair(&scan, &bores, spec)
}

fn finish(solid: crate::BRepSolid, body: String) -> Result<(SceneMesh, String), String> {
    let mesh = BRepAssembly::to_scene_mesh("replacement", &[solid], 0.025);
    if !mesh.watertight || mesh.indices.is_empty() {
        return Err("#SOLID! reconstructed shell failed manifold verification".into());
    }
    let source = format!(
        "parts 3\npart \"Recovered replacement\"\nmaterial = \"PETG\"\n\npart replacement {{\n    process: print\n{body}}}\n\nmust watertight(replacement)\n"
    );
    Ok((mesh, source))
}
