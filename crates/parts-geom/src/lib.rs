#![forbid(unsafe_code)]

mod builder;
mod io;
mod models;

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
    pub const ZERO: Self = Self { x: 0.0, y: 0.0, z: 0.0 };
    pub const X: Self = Self { x: 1.0, y: 0.0, z: 0.0 };
    pub const Y: Self = Self { x: 0.0, y: 1.0, z: 0.0 };
    pub const Z: Self = Self { x: 0.0, y: 0.0, z: 1.0 };

    #[inline]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub const fn from_array(a: [f32; 3]) -> Self {
        Self { x: a[0], y: a[1], z: a[2] }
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
    Cylinder { radius: f32, axis: Vec3 },
    Cone,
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
}

impl DiffTag {
    pub fn as_f32(self) -> f32 {
        match self {
            Self::Unchanged => 0.0,
            Self::Added => 1.0,
            Self::Removed => -1.0,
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
        assert!(mesh.watertight, "entire bearing block assembly must be watertight");
        assert!(!mesh.edges.is_empty(), "sharp feature edges must be extracted");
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
            assert!(p.watertight, "narrow pitch part '{}' must remain watertight", p.name);
        }
        assert_eq!(mesh.face_by_path("housing.seat").unwrap().diff, DiffTag::Added);
        assert_eq!(mesh.face_by_path("housing.tower").unwrap().diff, DiffTag::Added);
        assert_eq!(mesh.face_by_path("housing.base_top").unwrap().diff, DiffTag::Removed);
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
}
