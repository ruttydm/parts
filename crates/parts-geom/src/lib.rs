#![forbid(unsafe_code)]

pub mod advanced_ops;
pub mod boolean3d;
pub mod brep;
mod builder;
pub mod bvh;
pub mod clone_repair;
pub mod exact_brep;
pub mod harness;
mod io;
pub mod kicad;
pub mod metamaterial;
mod models;
pub mod nurbs;
pub mod ops;
pub mod profile2d;
pub mod sketch2d;
pub mod step_ap214;
pub mod step_ap242;
pub mod step_import;
pub mod tpms;

pub use advanced_ops::{
    LoftSection, ThreadSpec, draft_extrude, fillet_edges, fillet_top_bottom_edges, helical_thread,
    involute_gear_2d, loft, shell_solid, sweep_helix, variable_fillet, variable_fillet_extrude,
};
pub use boolean3d::{
    BooleanOp, boolean_intersect, boolean_op, boolean_scene_meshes, boolean_subtract, boolean_union,
};
pub use exact_brep::*;
pub use harness::{
    HarnessBomRow, HarnessReport, RoutedWire, WireGauge, WireSpec, harness_to_scene_mesh,
    min_menger_bend_radius, route_single_wire, route_wire_harness, wire_to_scene_mesh,
};
pub use kicad::{
    BoardEdge, BoardSide, ComponentKind, CreepageReport, CreepageViolation, KicadBoard,
    KicadComponent, KicadMountingHole, KicadPad, PortCutoutEnvelope, PortKind, SExpr,
    ThermalSourceSite, build_kicad_board_scene, check_pcb_creepage, parse_kicad_pcb, parse_sexpr,
    sample_foc_controller_kicad_pcb,
};
pub use sketch2d::{
    Arc2D, Circle2D, Line2D, NamedConstraint, Point2D, Sketch2D, SketchConstraint,
    SketchSolveReport, SketchStatus, sketch_to_profile2d,
};
pub use tpms::{
    StressFieldSample, TpmsKind, TpmsLatticeReport, TpmsSpec, eval_local_density, eval_tpms,
    eval_tpms_field, generate_tpms_lattice_mesh,
};

pub use brep::{
    AnalyticSurface, BRepAssembly, BRepEdge, BRepFace, BRepSolid, BRepVertex, CoEdge, EdgeCurve,
    FaceLineage, FaceLoop, PmiKind, RefError, StepPmiAnnotation, TopologyReport,
    adaptive_circle_segments,
};
pub use bvh::{
    BoreDrift, BvhRayHit, BvhTri, ClashHit, MeshBvh, SpatialDiffReport, check_part_interference,
    compute_spatial_diff, measure_part_min_wall,
};
pub use models::{ActuatorPodParams, ServoBracketParams};
pub use nurbs::{
    IntersectionCurve, NurbsCurve, NurbsSurface, RadiusLaw, SurfaceCurvature, TrimLoop2D,
    TrimmedNurbsFace, VariableFilletPatch, Vec3d, corner_blend_patch, intersect_surfaces,
    rolling_ball_variable_fillet,
};
pub use ops::{
    BoreSpec, MirrorAxis, add_bore, add_boss, box_solid, chamfer_top_bottom, combine_solids,
    cone_solid, cut_pocket, cut_pocket_on_face, cylinder_solid, extrude, fillet_vertical_corners,
    mirror, pattern_linear, pattern_radial, revolve, rotate_xyz, shell_open_top, sphere_solid,
    split_face_by_plane, torus_solid, translate,
};
pub use profile2d::{
    Contour2D, ContourKind, Profile2D, Vec2, intersect_2d, signed_area_2d, subtract_2d,
    triangulate_polygon_with_holes, union_2d,
};
pub use step_ap214::{brep_to_step_string, export_brep_step, export_scene_step};
pub use step_ap242::{
    StepAp242Document, StepStyleColor, brep_solids_from_scene_mesh, brep_to_ap242_string,
    export_ap242_step, import_ap242_step,
};
pub use step_import::{
    FeatureKind, RecognizedFeature, StepFeatureReport, inspect_step_features,
    load_universal_step_bytes, recognize_step_features,
};

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

/// 3D vector in millimeters (Z-up, right-handed CAD coordinate system).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    pub const X: Self = Self {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    };
    pub const Y: Self = Self {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    };
    pub const Z: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    #[inline]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub const fn from_array(a: [f32; 3]) -> Self {
        Self {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }

    #[inline]
    pub const fn to_array(self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }

    #[inline]
    pub fn scale(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    #[inline]
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    #[inline]
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    #[inline]
    pub fn len_sq(self) -> f32 {
        self.dot(self)
    }

    #[inline]
    pub fn len(self) -> f32 {
        self.len_sq().sqrt()
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let l = self.len();
        if l > 1e-7 {
            self.scale(1.0 / l)
        } else {
            Self::Z
        }
    }

    #[inline]
    pub fn min(self, o: Self) -> Self {
        Self::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }

    #[inline]
    pub fn max(self, o: Self) -> Self {
        Self::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
}

/// Column-major 4x4 matrix compatible with WGSL `mat4x4<f32>`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat4 {
    pub cols: [[f32; 4]; 4],
}

impl Mat4 {
    pub const IDENTITY: Self = Self {
        cols: [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    };

    pub fn look_at(eye: Vec3, target: Vec3, up: Vec3) -> Self {
        let f = target.sub(eye).normalize();
        let s = f.cross(up).normalize();
        let u = s.cross(f);
        Self {
            cols: [
                [s.x, u.x, -f.x, 0.0],
                [s.y, u.y, -f.y, 0.0],
                [s.z, u.z, -f.z, 0.0],
                [-s.dot(eye), -u.dot(eye), f.dot(eye), 1.0],
            ],
        }
    }

    /// Right-handed perspective projection mapping Z to WebGPU/Vulkan `[0, 1]`.
    pub fn perspective(fov_y_rad: f32, aspect: f32, near: f32, far: f32) -> Self {
        let f = 1.0 / (fov_y_rad * 0.5).tan();
        let a = aspect.max(0.01);
        let nf = 1.0 / (near - far);
        Self {
            cols: [
                [f / a, 0.0, 0.0, 0.0],
                [0.0, f, 0.0, 0.0],
                [0.0, 0.0, far * nf, -1.0],
                [0.0, 0.0, (far * near) * nf, 0.0],
            ],
        }
    }

    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        let mut out = [[0.0f32; 4]; 4];
        for c in 0..4 {
            for r in 0..4 {
                out[c][r] = self.cols[0][r] * rhs.cols[c][0]
                    + self.cols[1][r] * rhs.cols[c][1]
                    + self.cols[2][r] * rhs.cols[c][2]
                    + self.cols[3][r] * rhs.cols[c][3];
            }
        }
        Self { cols: out }
    }

    pub fn mul_vec4(self, v: [f32; 4]) -> [f32; 4] {
        let mut out = [0.0f32; 4];
        for r in 0..4 {
            out[r] = self.cols[0][r] * v[0]
                + self.cols[1][r] * v[1]
                + self.cols[2][r] * v[2]
                + self.cols[3][r] * v[3];
        }
        out
    }

    pub fn to_cols_array_2d(self) -> [[f32; 4]; 4] {
        self.cols
    }
}

/// Axis-aligned bounding box in mm.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Default for Aabb {
    fn default() -> Self {
        Self::EMPTY
    }
}

impl Aabb {
    pub const EMPTY: Self = Self {
        min: Vec3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY),
        max: Vec3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY),
    };

    pub fn include_point(&mut self, p: Vec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    pub fn include_aabb(&mut self, other: Aabb) {
        if other.is_valid() {
            self.include_point(other.min);
            self.include_point(other.max);
        }
    }

    pub fn is_valid(&self) -> bool {
        self.min.x <= self.max.x && self.min.y <= self.max.y && self.min.z <= self.max.z
    }

    pub fn center(&self) -> Vec3 {
        if !self.is_valid() {
            return Vec3::ZERO;
        }
        self.min.add(self.max).scale(0.5)
    }

    pub fn size(&self) -> Vec3 {
        if !self.is_valid() {
            return Vec3::ZERO;
        }
        self.max.sub(self.min)
    }

    pub fn radius(&self) -> f32 {
        (self.size().len() * 0.5).max(1.0)
    }

    pub fn intersects(&self, other: &Aabb) -> bool {
        self.is_valid()
            && other.is_valid()
            && self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
            && self.min.z <= other.max.z
            && self.max.z >= other.min.z
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum SurfaceKind {
    Plane,
    Cylinder {
        radius: f32,
        axis: Vec3,
    },
    Cone,
    Sphere {
        radius: f32,
    },
    Torus {
        major_radius: f32,
        minor_radius: f32,
        axis: Vec3,
    },
    Freeform,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum PartKind {
    Printed,
    Bought { sku: String },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DiffTag {
    Unchanged,
    Added,
    Removed,
    Shifted,
}

impl DiffTag {
    pub fn as_f32(self) -> f32 {
        match self {
            Self::Unchanged => 0.0,
            Self::Added => 1.0,
            Self::Removed => -1.0,
            Self::Shifted => 2.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceMeta {
    pub face_id: u32,
    pub path: String,
    pub part_id: u32,
    pub part_name: String,
    pub kind: SurfaceKind,
    pub area_mm2: f32,
    pub centroid: Vec3,
    pub normal: Vec3,
    pub overhang_deg: f32,
    pub min_wall_mm: Option<f32>,
    pub color: [f32; 3],
    pub is_bought: bool,
    pub diff: DiffTag,
}

impl FaceMeta {
    /// Analytic diameter in millimeters for cylindrical and spherical faces.
    pub fn diameter_mm(&self) -> Option<f32> {
        match self.kind {
            SurfaceKind::Cylinder { radius, .. } | SurfaceKind::Sphere { radius } => {
                Some(2.0 * radius)
            }
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
    pub face_id: u32,
    pub part_id: u32,
    pub overhang_deg: f32,
    pub diff_tag: f32,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct EdgeSegment {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub part_id: u32,
    pub face_id: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartInstance {
    pub part_id: u32,
    pub name: String,
    pub label: String,
    pub material: String,
    pub kind: PartKind,
    pub color: [f32; 3],
    pub explode_dir: Vec3,
    pub mass_g: f32,
    pub volume_mm3: f32,
    pub bounds: Aabb,
    pub watertight: bool,
    pub visible: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PickHit {
    pub face_id: u32,
    pub part_id: u32,
    pub path: String,
    pub point: Vec3,
    pub normal: Vec3,
    pub distance: f32,
}

/// Localized high-stress zone computed by `parts-sim` orthotropic FEA and consumed by
/// `parts-fab` for local wall/infill reinforcement and strength-optimal auto-orientation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StressZone {
    pub center: Vec3,
    pub radius_mm: f32,
    pub stress_mpa: f32,
    /// Ratio of tensile stress aligned with the print Z-axis (`0.0..1.0`).
    pub z_tension_ratio: f32,
    pub face_path: Option<String>,
}

/// Per-vertex normalized stress field (`0.0..1.0`) and discrete hotspot zones produced by FEA.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct StressField {
    pub vertex_stress_01: Vec<f32>,
    pub peak_mpa: f32,
    pub zones: Vec<StressZone>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SceneMesh {
    pub name: String,
    pub parts: Vec<PartInstance>,
    pub faces: Vec<FaceMeta>,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub edges: Vec<EdgeSegment>,
    pub bounds: Aabb,
    pub total_mass_g: f32,
    pub watertight: bool,
}

impl SceneMesh {
    pub fn face_by_id(&self, face_id: u32) -> Option<&FaceMeta> {
        self.faces.iter().find(|f| f.face_id == face_id)
    }

    pub fn face_by_path(&self, path: &str) -> Option<&FaceMeta> {
        self.faces.iter().find(|f| f.path == path)
    }

    pub fn part_explode_offset(&self, part_id: u32, explode: f32) -> Vec3 {
        if explode <= 1e-4 {
            return Vec3::ZERO;
        }
        self.parts
            .iter()
            .find(|p| p.part_id == part_id)
            .map(|p| p.explode_dir.scale(explode))
            .unwrap_or(Vec3::ZERO)
    }

    pub fn is_part_hidden(&self, part_id: u32, hidden_parts: &[bool]) -> bool {
        let Some(idx) = self.parts.iter().position(|p| p.part_id == part_id) else {
            return false;
        };
        hidden_parts.get(idx).copied().unwrap_or(false)
    }

    pub fn exploded_geometry(
        &self,
        explode: f32,
        hidden_parts: &[bool],
    ) -> (Vec<Vertex>, Vec<u32>, Vec<EdgeSegment>) {
        let mut verts = Vec::with_capacity(self.vertices.len());
        let mut indices = Vec::with_capacity(self.indices.len());
        let mut remap = vec![u32::MAX; self.vertices.len()];

        for tri in self.indices.as_chunks::<3>().0 {
            let v0 = self.vertices[tri[0] as usize];
            if self.is_part_hidden(v0.part_id, hidden_parts) {
                continue;
            }
            let off = self.part_explode_offset(v0.part_id, explode);
            for &idx in tri {
                let u = idx as usize;
                let mapped = if remap[u] != u32::MAX {
                    remap[u]
                } else {
                    let mut v = self.vertices[u];
                    v.pos[0] += off.x;
                    v.pos[1] += off.y;
                    v.pos[2] += off.z;
                    let new_i = verts.len() as u32;
                    verts.push(v);
                    remap[u] = new_i;
                    new_i
                };
                indices.push(mapped);
            }
        }

        let mut edges = Vec::with_capacity(self.edges.len());
        for e in &self.edges {
            if self.is_part_hidden(e.part_id, hidden_parts) {
                continue;
            }
            let off = self.part_explode_offset(e.part_id, explode);
            edges.push(EdgeSegment {
                a: [e.a[0] + off.x, e.a[1] + off.y, e.a[2] + off.z],
                b: [e.b[0] + off.x, e.b[1] + off.y, e.b[2] + off.z],
                part_id: e.part_id,
                face_id: e.face_id,
            });
        }

        (verts, indices, edges)
    }

    /// Möller–Trumbore ray-triangle exact face picking honoring explode, visibility, and section clip.
    pub fn ray_pick(
        &self,
        origin: Vec3,
        dir: Vec3,
        explode: f32,
        hidden_parts: &[bool],
        section_plane: Option<[f32; 4]>,
    ) -> Option<PickHit> {
        let dir = dir.normalize();
        let mut best: Option<PickHit> = None;
        let mut best_t = f32::INFINITY;

        for tri in self.indices.as_chunks::<3>().0 {
            let v0 = self.vertices[tri[0] as usize];
            if self.is_part_hidden(v0.part_id, hidden_parts) {
                continue;
            }
            let off = self.part_explode_offset(v0.part_id, explode);
            let p0 = Vec3::from_array(v0.pos).add(off);
            let p1 = Vec3::from_array(self.vertices[tri[1] as usize].pos).add(off);
            let p2 = Vec3::from_array(self.vertices[tri[2] as usize].pos).add(off);

            let e1 = p1.sub(p0);
            let e2 = p2.sub(p0);
            let h = dir.cross(e2);
            let a = e1.dot(h);
            if a.abs() < 1e-7 {
                continue;
            }
            let f = 1.0 / a;
            let s = origin.sub(p0);
            let u = f * s.dot(h);
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = s.cross(e1);
            let v = f * dir.dot(q);
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let t = f * e2.dot(q);
            if t <= 1e-4 || t >= best_t {
                continue;
            }
            let hit_pt = origin.add(dir.scale(t));
            if let Some(pl) = section_plane {
                let d = pl[0] * hit_pt.x + pl[1] * hit_pt.y + pl[2] * hit_pt.z + pl[3];
                if d > 0.0 {
                    continue;
                }
            }
            let normal = e1.cross(e2).normalize();
            best_t = t;
            let path = self
                .face_by_id(v0.face_id)
                .map(|fm| fm.path.clone())
                .unwrap_or_else(|| format!("face#{}", v0.face_id));
            best = Some(PickHit {
                face_id: v0.face_id,
                part_id: v0.part_id,
                path,
                point: hit_pt,
                normal,
                distance: t,
            });
        }

        best
    }
}

pub fn build_bearing_block(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    models::build_bearing_block(params, baseline)
}

pub fn build_cable_clip(
    params: &BTreeMap<String, f32>,
    latch_angle_deg: f32,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    models::build_cable_clip(params, latch_angle_deg, baseline)
}

pub fn build_electronics_enclosure(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    models::build_electronics_enclosure(params, baseline)
}

pub fn build_electronics_enclosure_brep(
    params: &BTreeMap<String, f32>,
    baseline: Option<&BTreeMap<String, f32>>,
) -> Vec<BRepSolid> {
    models::build_electronics_enclosure_brep(params, baseline)
}

pub fn build_geared_latch(
    params: &BTreeMap<String, f32>,
    latch_angle_deg: f32,
    baseline: Option<&BTreeMap<String, f32>>,
) -> SceneMesh {
    models::build_geared_latch(params, latch_angle_deg, baseline)
}

pub fn build_geared_latch_brep(
    params: &BTreeMap<String, f32>,
    latch_angle_deg: f32,
    baseline: Option<&BTreeMap<String, f32>>,
) -> Vec<BRepSolid> {
    models::build_geared_latch_brep(params, latch_angle_deg, baseline)
}

pub fn build_servo_bracket(params: &ServoBracketParams) -> SceneMesh {
    models::build_servo_bracket(params)
}

pub fn build_servo_bracket_brep(
    params: &ServoBracketParams,
) -> (
    Vec<BRepSolid>,
    Vec<TrimmedNurbsFace>,
    Vec<StepPmiAnnotation>,
) {
    models::build_servo_bracket_brep(params)
}

pub fn build_servo_bracket_ap242(
    params: &ServoBracketParams,
) -> (
    Vec<BRepSolid>,
    Vec<TrimmedNurbsFace>,
    Vec<StepPmiAnnotation>,
    Vec<StepStyleColor>,
) {
    models::build_servo_bracket_ap242(params)
}

pub fn build_actuator_pod(params: &ActuatorPodParams) -> SceneMesh {
    models::build_actuator_pod(params)
}

pub fn load_external_cad(path: &Path) -> Result<SceneMesh, String> {
    io::load_external_cad(path)
}

pub fn export_stl(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    io::export_stl(mesh, path)
}

pub fn export_3mf(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    io::export_3mf(mesh, path)
}

pub fn export_step(mesh: &SceneMesh, path: &Path) -> Result<(), String> {
    io::export_step(mesh, path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn tmp_path(name: &str) -> std::path::PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("parts_geom_test_{nanos}_{name}"))
    }

    #[test]
    fn bearing_block_is_watertight_with_faces_edges_and_picking() {
        let params = BTreeMap::new();
        let mesh = build_bearing_block(&params, None);
        assert_eq!(mesh.parts.len(), 4);
        for p in &mesh.parts {
            assert!(
                p.watertight,
                "part '{}' should be watertight (vol={})",
                p.name, p.volume_mm3
            );
            assert!(p.volume_mm3 > 10.0, "part '{}' volume too small", p.name);
        }
        assert!(
            mesh.watertight,
            "entire bearing block assembly must be watertight"
        );
        assert!(
            !mesh.edges.is_empty(),
            "sharp feature edges must be extracted"
        );
        assert!(mesh.total_mass_g > 30.0);

        // Verify key semantic faces exist
        for path in [
            "housing.seat",
            "housing.seat_rim_front",
            "housing.seat_rim_back",
            "housing.tower",
            "housing.rib_left",
            "housing.rib_right",
            "housing.mounts[left]",
            "housing.mounts[right]",
            "housing.base_top",
            "housing.base_bottom",
            "bearing.outer_race",
            "bearing.inner_race",
            "bearing.seal_front",
            "bearing.seal_back",
        ] {
            let f = mesh
                .face_by_path(path)
                .unwrap_or_else(|| panic!("missing face '{path}'"));
            assert!(f.area_mm2 > 0.1, "face '{path}' has zero area");
        }

        // Base sits squarely on Z = 0 build plate
        let housing = &mesh.parts[0];
        assert!(housing.bounds.min.z.abs() < 1e-4);
        let base_bot = mesh.face_by_path("housing.base_bottom").unwrap();
        assert_eq!(base_bot.overhang_deg, 0.0);

        // Ray pick straight down onto top arch of housing
        let hit = mesh
            .ray_pick(
                Vec3::new(0.0, 0.0, 120.0),
                Vec3::new(0.0, 0.0, -1.0),
                0.0,
                &[],
                None,
            )
            .expect("top-down ray should hit housing tower");
        assert_eq!(hit.path, "housing.tower");
        assert!(hit.point.z > 40.0);
    }

    #[test]
    fn bearing_block_clash_pitch_stays_watertight_and_diff_tags_work() {
        let mut base = BTreeMap::new();
        base.insert("bore_d".into(), 22.20);
        base.insert("pitch".into(), 54.0);
        base.insert("wall".into(), 5.0);

        let mut mod_p = base.clone();
        mod_p.insert("bore_d".into(), 22.60);
        mod_p.insert("pitch".into(), 34.0); // extreme narrow pitch!
        mod_p.insert("wall".into(), 6.5);

        let mesh = build_bearing_block(&mod_p, Some(&base));
        for p in &mesh.parts {
            assert!(
                p.watertight,
                "narrow pitch part '{}' must remain watertight",
                p.name
            );
        }
        assert_eq!(
            mesh.face_by_path("housing.seat").unwrap().diff,
            DiffTag::Added
        );
        assert_eq!(
            mesh.face_by_path("housing.tower").unwrap().diff,
            DiffTag::Added
        );
        assert_eq!(
            mesh.face_by_path("housing.base_top").unwrap().diff,
            DiffTag::Removed
        );
        assert_eq!(
            mesh.face_by_path("housing.mounts[left]").unwrap().diff,
            DiffTag::Shifted
        );
        assert_eq!(
            mesh.face_by_path("housing.mounts[right]").unwrap().diff,
            DiffTag::Shifted
        );
    }

    #[test]
    fn cable_clip_is_watertight_and_rotates_latch() {
        let params = BTreeMap::new();
        let closed = build_cable_clip(&params, 0.0, None);
        let open = build_cable_clip(&params, 60.0, None);

        assert_eq!(closed.parts.len(), 4);
        for p in &closed.parts {
            assert!(
                p.watertight,
                "cable clip closed part '{}' must be watertight (vol={})",
                p.name, p.volume_mm3
            );
        }
        assert!(closed.watertight);
        assert!(open.watertight);

        for path in [
            "clamp.neck",
            "clamp.top",
            "clamp.insert_bore",
            "clamp.cradle",
            "clamp.hinge_bore",
            "latch.pivot_bore",
            "latch.lip",
            "insert_m3.outer",
            "pin_m3.shaft",
        ] {
            assert!(
                closed.face_by_path(path).is_some(),
                "missing cable clip face '{path}'"
            );
        }

        // Opening latch swings latch.lip significantly upward in +Z!
        let lip_closed = closed.face_by_path("latch.lip").unwrap().centroid;
        let lip_open = open.face_by_path("latch.lip").unwrap().centroid;
        assert!(
            lip_open.z > lip_closed.z + 10.0,
            "expected latch lip to rise on 60 deg open: closed={} open={}",
            lip_closed.z,
            lip_open.z
        );
    }

    #[test]
    fn stl_3mf_step_export_and_reimport_roundtrip() {
        let mesh = build_bearing_block(&BTreeMap::new(), None);
        let orig_vol: f32 = mesh.parts.iter().map(|p| p.volume_mm3).sum();

        // 1. Binary STL round-trip
        let stl_path = tmp_path("bearing.stl");
        export_stl(&mesh, &stl_path).expect("export_stl");
        let from_stl = load_external_cad(&stl_path).expect("load stl");
        let _ = std::fs::remove_file(&stl_path);
        assert!(from_stl.watertight, "reimported STL must stay watertight");
        let stl_vol: f32 = from_stl.parts.iter().map(|p| p.volume_mm3).sum();
        assert!((stl_vol - orig_vol).abs() / orig_vol < 0.01);

        // 2. ASCII STL load check
        let ascii_path = tmp_path("tet.stl");
        let ascii_stl = "\
solid tet
facet normal 0 0 -1
  outer loop
    vertex 0 0 0
    vertex 0 10 0
    vertex 10 0 0
  endloop
endfacet
facet normal 0 -1 0
  outer loop
    vertex 0 0 0
    vertex 10 0 0
    vertex 0 0 10
  endloop
endfacet
facet normal -1 0 0
  outer loop
    vertex 0 0 0
    vertex 0 0 10
    vertex 0 10 0
  endloop
endfacet
facet normal 0.577 0.577 0.577
  outer loop
    vertex 10 0 0
    vertex 0 10 0
    vertex 0 0 10
  endloop
endfacet
endsolid tet
";
        std::fs::write(&ascii_path, ascii_stl).unwrap();
        let tet = load_external_cad(&ascii_path).expect("load ASCII STL");
        let _ = std::fs::remove_file(&ascii_path);
        assert!(tet.watertight);
        assert!((tet.parts[0].volume_mm3 - (1000.0 / 6.0)).abs() < 0.5);

        // 3. 3MF ZIP round-trip
        let tmf_path = tmp_path("bearing.3mf");
        export_3mf(&mesh, &tmf_path).expect("export_3mf");
        let from_3mf = load_external_cad(&tmf_path).expect("load 3mf");
        let _ = std::fs::remove_file(&tmf_path);
        assert_eq!(from_3mf.parts.len(), mesh.parts.len());
        assert!(from_3mf.watertight, "reimported 3MF must stay watertight");
        let tmf_vol: f32 = from_3mf.parts.iter().map(|p| p.volume_mm3).sum();
        assert!((tmf_vol - orig_vol).abs() / orig_vol < 0.01);

        // 4. STEP AP214 round-trip
        let step_path = tmp_path("bearing.step");
        export_step(&mesh, &step_path).expect("export_step");
        let from_step = load_external_cad(&step_path).expect("load step");
        let _ = std::fs::remove_file(&step_path);
        assert_eq!(from_step.parts.len(), mesh.parts.len());
        assert!(from_step.watertight, "reimported STEP must stay watertight");
        let step_vol: f32 = from_step.parts.iter().map(|p| p.volume_mm3).sum();
        assert!((step_vol - orig_vol).abs() / orig_vol < 0.01);

        // 5. Analytic STEP cylinder + plane fallback load check
        let cyl_step = "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('analytic cylinder'),'2;1');
FILE_NAME('cyl.step','2026-12-28',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = CARTESIAN_POINT('',(0.,0.,10.));
#3 = DIRECTION('',(0.,0.,1.));
#4 = DIRECTION('',(1.,0.,0.));
#5 = AXIS2_PLACEMENT_3D('',#1,#3,#4);
#6 = AXIS2_PLACEMENT_3D('',#2,#3,#4);
#7 = CIRCLE('',#5,5.);
#8 = CIRCLE('',#6,5.);
#9 = CARTESIAN_POINT('',(5.,0.,0.));
#10 = CARTESIAN_POINT('',(5.,0.,10.));
#11 = VERTEX_POINT('',#9);
#12 = VERTEX_POINT('',#10);
#13 = EDGE_CURVE('',#11,#11,#7,.T.);
#14 = EDGE_CURVE('',#12,#12,#8,.T.);
#15 = ORIENTED_EDGE('',*,*,#13,.T.);
#16 = ORIENTED_EDGE('',*,*,#14,.T.);
#17 = EDGE_LOOP('',(#15));
#18 = EDGE_LOOP('',(#16));
#19 = FACE_OUTER_BOUND('',#17,.T.);
#20 = FACE_OUTER_BOUND('',#18,.T.);
#21 = CYLINDRICAL_SURFACE('',#5,5.);
#22 = PLANE('',#5);
#23 = PLANE('',#6);
#24 = ADVANCED_FACE('',(#19,#20),#21,.T.);
#25 = ADVANCED_FACE('',(#19),#22,.F.);
#26 = ADVANCED_FACE('',(#20),#23,.T.);
#27 = CLOSED_SHELL('pin',(#24,#25,#26));
#28 = MANIFOLD_SOLID_BREP('pin',#27);
ENDSEC;
END-ISO-10303-21;
";
        let cyl_path = tmp_path("analytic_cyl.step");
        std::fs::write(&cyl_path, cyl_step).unwrap();
        let cyl = load_external_cad(&cyl_path).expect("load analytic cylinder STEP");
        let _ = std::fs::remove_file(&cyl_path);
        assert_eq!(cyl.parts.len(), 1);
        assert!(cyl.parts[0].volume_mm3 > 700.0);
    }

    #[test]
    fn brep_primitives_and_feature_ops_are_exact_and_watertight() {
        let bx = box_solid(40.0, 24.0, 12.0, "plate").unwrap();
        let rep = bx.validate_topology();
        assert!(rep.valid && rep.watertight, "box errors: {:?}", rep.errors);
        assert!((rep.volume_mm3 - 40.0 * 24.0 * 12.0).abs() < 1.0);

        let cyl = cylinder_solid(20.0, 30.0, "shaft").unwrap();
        let rep = cyl.validate_topology();
        assert!(rep.valid && rep.watertight, "cyl errors: {:?}", rep.errors);
        let exp_cyl_vol = std::f32::consts::PI * 100.0 * 30.0;
        assert!((rep.volume_mm3 - exp_cyl_vol).abs() / exp_cyl_vol < 0.01);

        let cone = cone_solid(20.0, 0.0, 18.0, "tip").unwrap();
        let rep = cone.validate_topology();
        assert!(rep.valid && rep.watertight, "cone errors: {:?}", rep.errors);
        let frustum = cone_solid(20.0, 10.0, 15.0, "frust").unwrap();
        let rep = frustum.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "frustum errors: {:?}",
            rep.errors
        );

        let sph = sphere_solid(24.0, "ball").unwrap();
        let rep = sph.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "sphere errors: {:?}",
            rep.errors
        );
        let exp_sph_vol = (4.0 / 3.0) * std::f32::consts::PI * 12.0_f32.powi(3);
        assert!((rep.volume_mm3 - exp_sph_vol).abs() / exp_sph_vol < 0.02);

        let tor = torus_solid(30.0, 8.0, "oring").unwrap();
        let rep = tor.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "torus errors: {:?}",
            rep.errors
        );
        let exp_tor_vol = 2.0 * std::f32::consts::PI.powi(2) * 15.0 * 16.0;
        assert!((rep.volume_mm3 - exp_tor_vol).abs() / exp_tor_vol < 0.03);

        // Partial 180-degree revolve
        let partial = revolve(
            &[(4.0, 0.0), (12.0, 0.0), (12.0, 10.0), (4.0, 10.0)],
            180.0,
            "half_ring",
        )
        .unwrap();
        let rep = partial.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "partial revolve errors: {:?}",
            rep.errors
        );

        // Add counterbored + chamfered through-bore & blind bore + shell + boss
        let mut spec = BoreSpec::through("mount_l", [-10.0, 0.0], 4.5);
        spec.counterbore = Some((8.0, 3.0));
        spec.chamfer = Some(0.5);
        let bored = add_bore(&bx, spec).unwrap();
        let bored = add_bore(&bored, BoreSpec::blind("pilot", [10.0, 0.0], 4.0, 6.0)).unwrap();
        let rep = bored.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "bored plate errors: {:?}",
            rep.errors
        );
        assert!(bored.resolve_face("plate.mount_l").is_ok());
        assert!(bored.resolve_face("pilot").is_ok());

        // Fillet + chamfer + mirror
        let filleted = fillet_vertical_corners(&bx, 4.0).unwrap();
        assert!(filleted.validate_topology().valid);
        let chamfered = chamfer_top_bottom(&bx, 1.5).unwrap();
        assert!(chamfered.validate_topology().valid);
        let mirrored = mirror(&bored, MirrorAxis::X);
        assert!(mirrored.validate_topology().valid);

        // Open-top shell + boss
        let shelled = shell_open_top(&filleted, 2.5, 2.5).unwrap();
        let with_boss = add_boss(&shelled, "standoff", [0.0, 0.0], 6.0, 2.5, 5.0).unwrap();
        let rep = with_boss.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "shell+boss errors: {:?}",
            rep.errors
        );
        assert!(with_boss.resolve_face("rim").is_ok());
        assert!(with_boss.resolve_face("floor").is_ok());
        assert!(with_boss.resolve_face("standoff").is_ok());
    }

    #[test]
    fn profile2d_booleans_preserve_analytic_circles_and_clip_overlaps() {
        // 1. Subtracting an interior circle preserves ContourKind::Circle -> exact Cylinder on extrude!
        let plate = Profile2D::rect(40.0, 30.0);
        let hole = Profile2D::circle(10.0).translate(5.0, 0.0);
        let sub = subtract_2d(&plate, &hole);
        assert_eq!(sub.holes.len(), 1);
        assert!(
            matches!(sub.holes[0].kind, ContourKind::Circle { radius, .. } if (radius - 5.0).abs() < 1e-4)
        );
        let solid = extrude(&sub, 8.0, "washer_plate").unwrap();
        assert!(solid.validate_topology().valid);
        let hole_fid = solid.resolve_face("washer_plate.hole[0]").unwrap();
        assert!(matches!(
            solid.face_by_id(hole_fid).unwrap().surface,
            AnalyticSurface::Cylinder { radius, inward: true, .. } if (radius - 5.0).abs() < 1e-4
        ));

        // 2. Overlapping union (`plate + ear`) & edge-notch subtraction (`rect - notch`) & intersect
        let ear = Profile2D::rect(20.0, 12.0).translate(22.0, 0.0);
        let u = union_2d(&plate, &ear);
        let u_area = u.area();
        // 40*30 + 20*12 - overlap(8*12) = 1200 + 240 - 96 = 1344
        assert!((u_area - 1344.0).abs() < 2.0, "union area={u_area}");
        assert!(
            extrude(&u, 6.0, "plate_with_ear")
                .unwrap()
                .validate_topology()
                .valid
        );

        let notch = Profile2D::rect(10.0, 10.0).translate(20.0, 0.0);
        let notched = subtract_2d(&plate, &notch);
        // 1200 - 50 = 1150
        assert!(
            (notched.area() - 1150.0).abs() < 2.0,
            "notched area={}",
            notched.area()
        );
        assert!(
            extrude(&notched, 6.0, "notched")
                .unwrap()
                .validate_topology()
                .valid
        );

        let inter = intersect_2d(&plate, &notch);
        assert!(
            (inter.area() - 50.0).abs() < 1.0,
            "intersect area={}",
            inter.area()
        );
    }

    #[test]
    fn split_face_triggers_ref_ambiguity_and_preserves_watertightness() {
        let plate = box_solid(40.0, 20.0, 8.0, "plate").unwrap();
        assert!(plate.resolve_face("plate.top").is_ok());
        assert!(plate.resolve_face("top").is_ok());

        let split = split_face_by_plane(&plate, "plate.top", Vec3::ZERO, Vec3::X).unwrap();
        let rep = split.validate_topology();
        assert!(
            rep.valid && rep.watertight,
            "split errors: {:?}",
            rep.errors
        );

        // Querying original path or role must now return RefError::Ambiguous!
        match split.resolve_face("plate.top") {
            Err(RefError::Ambiguous {
                selector,
                candidates,
            }) => {
                assert_eq!(selector, "plate.top");
                assert_eq!(candidates.len(), 2);
                assert!(candidates.contains(&"plate.top#0".to_string()));
                assert!(candidates.contains(&"plate.top#1".to_string()));
            }
            other => panic!("expected RefError::Ambiguous, got {other:?}"),
        }
        assert!(matches!(
            split.resolve_face("top"),
            Err(RefError::Ambiguous { .. })
        ));
        assert!(split.resolve_face("plate.top#0").is_ok());
        assert!(split.resolve_face("plate.top#1").is_ok());
        assert!(matches!(
            split.resolve_face("plate.nonexistent"),
            Err(RefError::NotFound { .. })
        ));
    }

    #[test]
    fn bvh_clash_detection_min_wall_and_spatial_diff() {
        // 1. Clean nominal bearing block -> ZERO false clashes!
        let nominal = build_bearing_block(&BTreeMap::new(), None);
        let nominal_clashes = check_part_interference(&nominal);
        assert!(
            nominal_clashes.is_empty(),
            "nominal bearing block should have 0 clashes, found: {nominal_clashes:?}"
        );

        // 2. Narrow pitch bearing block (pitch=34 mm) -> bolt heads crash into housing tower!
        let mut clash_p = BTreeMap::new();
        clash_p.insert("pitch".into(), 34.0);
        let clashing = build_bearing_block(&clash_p, None);
        let hits = check_part_interference(&clashing);
        assert!(!hits.is_empty(), "narrow pitch=34 mm must trigger #CLASH!");

        // 3. Geometric min-wall measurement on a 2.8 mm hollow shell
        let shell_box = box_solid(50.0, 40.0, 20.0, "box").unwrap();
        let shell = shell_open_top(&shell_box, 2.8, 2.8).unwrap();
        let shell_mesh = shell.tessellate(0.05);
        let (min_w, face) = measure_part_min_wall(&shell_mesh, 0).expect("min wall");
        assert!(
            (min_w - 2.8).abs() < 0.25,
            "expected ~2.8 mm wall, measured {min_w} mm on {face}"
        );

        // 4. 3D Spatial Diff detects shifted bolt mounts, bore diameter drift, and IoU < 1
        let mut mod_p = BTreeMap::new();
        mod_p.insert("bore_d".into(), 23.0);
        mod_p.insert("pitch".into(), 60.0);
        let modified = build_bearing_block(&mod_p, None);
        let diff = compute_spatial_diff(&modified, &nominal);
        assert!(diff.volumetric_iou > 0.5 && diff.volumetric_iou < 0.99);
        assert!(
            diff.shifted_faces
                .iter()
                .any(|f| f == "housing.mounts[left]"),
            "expected shifted left mount in {:?}",
            diff.shifted_faces
        );
        assert!(
            diff.bore_drifts
                .iter()
                .any(|b| b.face_path == "housing.seat" && (b.new_diameter_mm - 23.0).abs() < 0.05),
            "expected housing.seat bore drift in {:?}",
            diff.bore_drifts
        );
    }

    #[test]
    fn electronics_enclosure_is_watertight_clash_free_and_exports_analytic_step() {
        let params = BTreeMap::new();
        let solids = build_electronics_enclosure_brep(&params, None);
        assert_eq!(solids.len(), 10);
        for s in &solids {
            let rep = s.validate_topology();
            assert!(
                rep.valid && rep.watertight,
                "enclosure solid '{}' invalid: {:?}",
                s.name,
                rep.errors
            );
        }

        let mesh = build_electronics_enclosure(&params, None);
        assert_eq!(mesh.parts.len(), 10);
        assert!(
            mesh.watertight,
            "electronics enclosure assembly must be watertight"
        );
        assert!(
            mesh.parts[0].bounds.min.z.abs() < 1e-4,
            "body must sit on Z = 0"
        );

        // Verify key semantic faces exist
        for path in [
            "body.outer",
            "body.inner",
            "body.rim",
            "body.floor",
            "body.boss[0]",
            "body.boss[3]",
            "body.standoff[0]",
            "body.standoff[3]",
            "body.usbc_port",
            "lid.mount[0]",
            "lid.mount[3]",
        ] {
            assert!(
                mesh.face_by_path(path).is_some(),
                "missing enclosure face '{path}'"
            );
        }

        // Zero volumetric interference across all 10 assembly parts!
        let clashes = check_part_interference(&mesh);
        assert!(
            clashes.is_empty(),
            "nominal electronics enclosure should have 0 clashes, found: {clashes:?}"
        );

        // Exact analytic STEP AP214 round-trip!
        let step_path = tmp_path("enclosure.step");
        export_brep_step(&solids, &step_path).expect("export_brep_step");
        let reimported = load_external_cad(&step_path).expect("reimport analytic STEP");
        let _ = std::fs::remove_file(&step_path);
        assert_eq!(reimported.parts.len(), 10);
        assert!(
            reimported.watertight,
            "reimported analytic STEP enclosure must remain watertight"
        );
    }

    #[test]
    fn geared_latch_is_watertight_articulates_clash_free_and_exports_step() {
        let params = BTreeMap::new();
        let closed_solids = build_geared_latch_brep(&params, 0.0, None);
        assert_eq!(closed_solids.len(), 7);
        for s in &closed_solids {
            let rep = s.validate_topology();
            assert!(
                rep.valid && rep.watertight,
                "geared latch solid '{}' invalid: {:?}",
                s.name,
                rep.errors
            );
        }

        let closed = build_geared_latch(&params, 0.0, None);
        assert_eq!(closed.parts.len(), 7);
        assert!(
            closed.watertight,
            "geared latch assembly must be watertight"
        );
        assert!(
            closed.parts[0].bounds.min.z.abs() < 1e-3,
            "latch_body must sit on Z = 0, got {}",
            closed.parts[0].bounds.min.z
        );
        for p in &closed.parts {
            assert!(
                p.bounds.min.z >= -1e-3,
                "part '{}' extends below Z=0: {}",
                p.name,
                p.bounds.min.z
            );
        }

        // Verify all required semantic faces exist
        for path in [
            "body.pawl",
            "cam.hook",
            "cam.teeth",
            "cam.pivot_bore",
            "knob.teeth",
            "knob.grip",
            "knob.pivot_bore",
            "pin_cam.shaft",
            "pin_knob.shaft",
            "screw_l.head",
            "screw_r.head",
        ] {
            assert!(
                closed.face_by_path(path).is_some(),
                "missing geared latch face '{path}'"
            );
        }

        // Zero BVH volumetric interference across the entire actuation stroke 0° -> 95°!
        for ang in [0.0f32, 30.0, 60.0, 95.0] {
            let m = build_geared_latch(&params, ang, None);
            assert!(m.watertight, "geared latch at {ang}° must be watertight");
            let clashes = check_part_interference(&m);
            assert!(
                clashes.is_empty(),
                "geared latch at {ang}° should have 0 clashes, found: {clashes:?}"
            );
        }

        // Verify cam hook rises significantly in +Z when opening 0° -> 95° AND drive_knob rotates
        let open = build_geared_latch(&params, 95.0, None);
        let hook_closed = closed.face_by_path("cam.hook").unwrap().centroid;
        let hook_open = open.face_by_path("cam.hook").unwrap().centroid;
        assert!(
            hook_open.z > hook_closed.z + 4.0,
            "cam.hook should swing upward from locked ({}) to open ({})",
            hook_closed.z,
            hook_open.z
        );

        let grip_closed = closed.face_by_path("knob.grip").unwrap().centroid;
        let grip_open = open.face_by_path("knob.grip").unwrap().centroid;
        assert!(
            grip_open.sub(grip_closed).len() > 2.0,
            "drive_knob should visibly counter-rotate as latch opens"
        );

        // STEP AP214 export + reimport roundtrip!
        let step_path = tmp_path("geared_latch.step");
        export_brep_step(&closed_solids, &step_path).expect("export geared latch STEP");
        let reimported = load_external_cad(&step_path).expect("reimport geared latch STEP");
        let _ = std::fs::remove_file(&step_path);
        assert_eq!(reimported.parts.len(), 7);
        assert!(
            reimported.watertight,
            "reimported STEP geared latch must stay watertight"
        );
    }

    #[test]
    fn actuator_pod_is_watertight_clash_free_with_named_faces_across_params() {
        let def = ActuatorPodParams::default();
        let mesh = build_actuator_pod(&def);
        assert_eq!(mesh.parts.len(), 10);
        for p in &mesh.parts {
            assert!(
                p.watertight,
                "actuator pod part '{}' must be watertight (vol={})",
                p.name, p.volume_mm3
            );
            assert!(p.volume_mm3 > 10.0, "part '{}' volume too small", p.name);
        }
        assert!(mesh.watertight, "entire actuator pod must be watertight");
        let clashes = check_part_interference(&mesh);
        assert!(
            clashes.is_empty(),
            "actuator pod must have 0 BVH clashes, found: {clashes:?}"
        );
        for path in [
            "pod_housing.intake",
            "pod_housing.exhaust",
            "pod_housing.flange",
            "pod_housing.wall",
            "pod_housing.mount[fl]",
            "al_heatsink.fins",
            "al_heatsink.base",
            "pcb_soc.die",
            "intake_fan.shroud",
            "intake_fan.hub",
            "mag_lid.top",
            "mag_lid.snap_lip",
            "mag_lid.magnet",
            "lid_magnet.outer",
            "bolt_fl.head",
        ] {
            let f = mesh
                .face_by_path(path)
                .unwrap_or_else(|| panic!("missing actuator pod face '{path}'"));
            assert!(f.area_mm2 > 0.1, "face '{path}' has zero area");
        }

        // Sweep parameter extremes (thick wall, tall 12 fins, thick flange)
        let extreme = ActuatorPodParams {
            wall_mm: 5.5,
            fin_count: 12,
            fin_height_mm: 18.0,
            flange_t_mm: 8.0,
            ..def
        };
        let em = build_actuator_pod(&extreme);
        assert!(em.watertight, "extreme actuator pod must remain watertight");
        let eclashes = check_part_interference(&em);
        assert!(
            eclashes.is_empty(),
            "extreme actuator pod must have 0 BVH clashes, found: {eclashes:?}"
        );
    }
}
