//! Indexed milling in millimetres. XYZ are absolute work coordinates, IJ are
//! incremental from the segment start. Each setup is a vertical dexel projection.
//! A height field cannot certify undercuts, holders or machine kinematics.
use crate::PlatePlacement;
use crate::slicer::{self, FaceLookup, SlicedLoop};
use parts_geom::{Aabb, MeshBvh, PartKind, SceneMesh, SurfaceKind, Vec3};
use parts_lang::PartDoc;
use serde::{Deserialize, Serialize};
use std::f32::consts::{PI, TAU};
use std::fmt::Write;
use std::path::Path;

type Point = [f32; 3];
type Xy = [f32; 2];
type Preview = (Vec<Point>, Vec<Point>, Vec<u32>);
const TOL: f32 = 0.08;
const ALLOWANCE: f32 = 0.2;
const RAPID: f32 = 6000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CncPostProcessor {
    Grbl,
    LinuxCnc,
    HaasNgc,
    Fanuc,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ToolKind {
    FlatEndmill,
    BallEndmill,
    Drill,
    ChamferMill,
    FaceMill,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CncTool {
    pub number: u8,
    pub name: String,
    pub kind: ToolKind,
    pub diameter_mm: f32,
    pub flute_length_mm: f32,
    pub flutes: u8,
    pub shank_diameter_mm: f32,
    pub max_rpm: u32,
    pub chipload_mm: f32,
    pub doc_mm: f32,
    pub woc_ratio: f32,
}

/// Nominal carbide tools. Confirm speeds, stickout and workholding on the machine.
pub fn aluminum_6061_tools() -> [CncTool; 5] {
    use ToolKind::*;
    [
        (
            1,
            "32 mm face mill",
            FaceMill,
            32.,
            5.,
            4,
            16.,
            4000,
            0.07,
            1.0,
            0.65,
        ),
        (
            2,
            "6 mm rougher",
            FlatEndmill,
            6.,
            25.,
            3,
            6.,
            12000,
            0.035,
            3.,
            0.30,
        ),
        (
            3,
            "3 mm finisher",
            FlatEndmill,
            3.,
            16.,
            3,
            3.,
            16000,
            0.015,
            2.,
            0.12,
        ),
        (
            4,
            "4.5 mm twist drill",
            Drill,
            4.5,
            30.,
            2,
            4.5,
            6000,
            0.035,
            3.,
            1.,
        ),
        (
            5,
            "6 mm 90 degree chamfer mill",
            ChamferMill,
            6.,
            6.,
            2,
            6.,
            10000,
            0.02,
            0.5,
            0.1,
        ),
    ]
    .map(
        |(
            number,
            name,
            kind,
            diameter_mm,
            flute_length_mm,
            flutes,
            shank_diameter_mm,
            max_rpm,
            chipload_mm,
            doc_mm,
            woc_ratio,
        )| CncTool {
            number,
            name: name.into(),
            kind,
            diameter_mm,
            flute_length_mm,
            flutes,
            shank_diameter_mm,
            max_rpm,
            chipload_mm,
            doc_mm,
            woc_ratio,
        },
    )
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StockSpec {
    pub margin_xy_mm: f32,
    pub margin_top_mm: f32,
    pub margin_bottom_mm: f32,
    /// Height from the billet bottom. The default assumes flush workholding.
    pub vise_jaw_height_mm: f32,
    pub material: String,
}
impl Default for StockSpec {
    fn default() -> Self {
        Self {
            margin_xy_mm: 4.,
            margin_top_mm: 1.,
            margin_bottom_mm: 0.,
            vise_jaw_height_mm: 0.,
            material: "6061-T6 Aluminum".into(),
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamOptions {
    pub post: CncPostProcessor,
    pub stock: StockSpec,
    /// Clearance distances above the setup's stock top.
    pub safe_z_mm: f32,
    pub retract_z_mm: f32,
    pub enable_trochoidal: bool,
    pub enable_helical_bores: bool,
    pub enable_spring_pass: bool,
    pub dexel_resolution_mm: f32,
    /// Rotate about X then Y at the work origin, in degrees.
    pub setup_angles_deg: Vec<Xy>,
}
impl Default for CamOptions {
    fn default() -> Self {
        Self {
            post: CncPostProcessor::LinuxCnc,
            stock: StockSpec::default(),
            safe_z_mm: 10.,
            retract_z_mm: 2.,
            enable_trochoidal: true,
            enable_helical_bores: true,
            enable_spring_pass: true,
            dexel_resolution_mm: 1.,
            setup_angles_deg: vec![[0., 0.]],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CamOpKind {
    Facing,
    AdaptivePocket,
    ContourFinish,
    HelicalBore,
    PeckDrill,
    EdgeChamfer,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CamMoveKind {
    Rapid,
    Plunge,
    CutLinear,
    CutArcCw,
    CutArcCcw,
    HelixCcw,
    PeckCycle,
}
use CamMoveKind::*;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamMove {
    pub kind: CamMoveKind,
    pub from: Point,
    pub to: Point,
    pub arc_ij: Option<Xy>,
    pub feed_mm_min: f32,
    pub rpm: u32,
    pub op_index: usize,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamOperation {
    pub index: usize,
    pub name: String,
    pub kind: CamOpKind,
    pub tool: CncTool,
    pub setup_label: String,
    pub rpm: u32,
    pub feed_mm_min: f32,
    pub plunge_mm_min: f32,
    pub mrr_cm3_min: f32,
    pub spindle_power_kw: f32,
    pub tool_deflection_um: f32,
    pub est_time_sec: f32,
    pub moves: Vec<CamMove>,
}
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CamVerification {
    pub gouge_free: bool,
    pub max_gouge_mm: f32,
    pub clamp_clear: bool,
    pub clamp_collisions: usize,
    pub max_deflection_um: f32,
    pub peak_spindle_kw: f32,
    pub diagnostics: Vec<String>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamProgram {
    pub part_title: String,
    pub post: CncPostProcessor,
    pub stock_bounds_min: Point,
    pub stock_bounds_max: Point,
    pub operations: Vec<CamOperation>,
    pub total_time_min: f32,
    pub total_removed_cm3: f32,
    /// Primary setup, with additional projections stored separately for playback.
    pub dexel: DexelGrid,
    pub verification: CamVerification,
    pub gcode: String,
    pub setup_sheet_md: String,
    indexed: Vec<DexelGrid>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DexelGrid {
    pub nx: usize,
    pub ny: usize,
    pub origin_xy: Xy,
    pub extent_xy: Xy,
    pub cell_mm: f32,
    pub initial_z_top: f32,
    pub z_bottom: f32,
    pub stock_z: Vec<f32>,
    pub target_z: Vec<f32>,
    pub gouge_points: Vec<Point>,
    pub clamp_collision_count: usize,
    pub jaw_z: f32,
    pub part_bounds_xy: [f32; 4],
    // Sparse height changes let a viewer scrub by move, including air moves.
    changes: Vec<(usize, usize, f32)>,
    steps: usize,
    first_op: usize,
    angles: Xy,
}

fn xyz([x, y]: Xy, z: f32) -> Point {
    [x, y, z]
}
fn xy([x, y, _]: Point) -> Xy {
    [x, y]
}
fn distance(a: Xy, b: Xy) -> f32 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

impl CamMove {
    // Signed sweep, including the coincident-endpoint full-circle convention.
    fn arc(&self) -> Option<(Xy, f32, f32, f32)> {
        let [i, j] = self.arc_ij?;
        let center = [self.from[0] + i, self.from[1] + j];
        let start = (-j).atan2(-i);
        let end = (self.to[1] - center[1]).atan2(self.to[0] - center[0]);
        let sign = if self.kind == CutArcCw { -1. } else { 1. };
        let angle = if xy(self.from) == xy(self.to) {
            TAU
        } else {
            ((end - start) * sign).rem_euclid(TAU)
        };
        Some((center, i.hypot(j), start, sign * angle))
    }

    fn length(&self) -> f32 {
        let horizontal = self.arc().map_or_else(
            || distance(xy(self.from), xy(self.to)),
            |(_, r, _, a)| r * a.abs(),
        );
        horizontal.hypot(self.to[2] - self.from[2])
    }

    fn chords(&self, error: f32, mut visit: impl FnMut(Point, Point)) {
        if let Some(([cx, cy], r, start, sweep)) = self.arc() {
            // Sagitta <= r * theta^2 / 8.
            let n = (sweep.abs() * (r / (8. * error)).sqrt()).ceil().max(8.) as usize;
            let mut last = self.from;
            for k in 1..=n {
                let t = k as f32 / n as f32;
                let (s, c) = (start + t * sweep).sin_cos();
                let next = if k == n {
                    self.to
                } else {
                    [
                        cx + r * c,
                        cy + r * s,
                        self.from[2] + t * (self.to[2] - self.from[2]),
                    ]
                };
                visit(last, next);
                last = next;
            }
        } else {
            visit(self.from, self.to);
        }
    }
}

impl DexelGrid {
    // The last row/column may be only partly inside the requested billet.
    fn cell_bounds(&self, k: usize) -> [f32; 4] {
        let i = (k % self.nx) as f32;
        let j = (k / self.nx) as f32;
        let [x, y] = self.origin_xy;
        let h = self.cell_mm;
        [
            x + i * h,
            y + j * h,
            x + ((i + 1.) * h).min(self.extent_xy[0]),
            y + ((j + 1.) * h).min(self.extent_xy[1]),
        ]
    }
    fn center(&self, k: usize) -> Xy {
        let [x, y, u, v] = self.cell_bounds(k);
        [(x + u) * 0.5, (y + v) * 0.5]
    }
    fn window(&self, a: Xy, b: Xy, r: f32) -> [usize; 4] {
        let idx = |v: f32, i: usize| ((v - self.origin_xy[i]) / self.cell_mm).floor() as usize;
        [
            idx(a[0].min(b[0]) - r, 0),
            idx(a[1].min(b[1]) - r, 1),
            idx(a[0].max(b[0]) + r, 0).saturating_add(1).min(self.nx),
            idx(a[1].max(b[1]) + r, 1).saturating_add(1).min(self.ny),
        ]
    }
    fn hits_jaw(&self, mut a: Point, mut b: Point, r: f32) -> bool {
        if a[2].min(b[2]) >= self.jaw_z {
            return false;
        }
        if a[2].max(b[2]) >= self.jaw_z {
            let t = (self.jaw_z - a[2]) / (b[2] - a[2]);
            let cross = std::array::from_fn(|i| a[i] + t * (b[i] - a[i]));
            if a[2] >= self.jaw_z {
                a = cross;
            } else {
                b = cross;
            }
        }
        let [x0, y0, x1, y1] = self.part_bounds_xy;
        [a, b]
            .iter()
            .any(|p| p[0] - r < x0 || p[0] + r > x1 || p[1] - r < y0 || p[1] + r > y1)
    }

    /// Apply a move prefix with a single tool. Rapids check clearance only.
    pub fn apply_moves(&mut self, tool: &CncTool, moves: &[CamMove]) {
        for m in moves {
            self.apply_move(tool, m);
        }
    }
    pub fn apply_move(&mut self, tool: &CncTool, m: &CamMove) {
        self.steps += 1;
        let r = tool.diameter_mm * 0.5;
        let mut hit = false;
        m.chords((self.cell_mm * 0.01).clamp(0.0001, 0.005), |a, b| {
            hit |= self.hits_jaw(a, b, r);
            if m.kind == Rapid {
                return;
            }
            let [x0, y0, x1, y1] = self.window(xy(a), xy(b), r);
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let dz = b[2] - a[2];
            let l2 = dx * dx + dy * dy;
            for y in y0..y1 {
                for x in x0..x1 {
                    let k = y * self.nx + x;
                    let p = self.center(k);
                    let u = p[0] - a[0];
                    let v = p[1] - a[1];
                    // Intersection interval of the moving disc with the column.
                    let t = if l2 > 0. { (dx * u + dy * v) / l2 } else { 0. };
                    let d2 = (u - t * dx).powi(2) + (v - t * dy).powi(2);
                    if d2 > r * r {
                        continue;
                    }
                    let span = if l2 > 0. {
                        ((r * r - d2) / l2).sqrt()
                    } else {
                        1.
                    };
                    let lo = (t - span).max(0.);
                    let hi = (t + span).min(1.);
                    if lo > hi {
                        continue;
                    }
                    // Minimise tip Z + cutter profile on that interval.
                    let flat_t = if dz < 0. { hi } else { lo };
                    let (at, lift) = match tool.kind {
                        ToolKind::BallEndmill if l2 > 0. => {
                            let at = (t - dz * span / (l2 + dz * dz).sqrt()).clamp(lo, hi);
                            (at, r - (r * r - d2 - l2 * (at - t).powi(2)).max(0.).sqrt())
                        }
                        ToolKind::BallEndmill => (flat_t, r - (r * r - d2).max(0.).sqrt()),
                        ToolKind::ChamferMill => {
                            let at = if l2 > dz * dz {
                                (t - dz * (d2 / (l2 * (l2 - dz * dz))).sqrt()).clamp(lo, hi)
                            } else {
                                flat_t
                            };
                            (at, (d2 + l2 * (at - t).powi(2)).sqrt())
                        }
                        _ => (flat_t, 0.),
                    };
                    let z = (a[2] + at * dz + lift).max(self.z_bottom);
                    if z < self.stock_z[k] {
                        if z < self.target_z[k] - TOL && self.stock_z[k] >= self.target_z[k] - TOL {
                            self.gouge_points.push(xyz(p, z));
                        }
                        self.stock_z[k] = z;
                        self.changes.push((self.steps, k, z));
                    }
                }
            }
        });
        self.clamp_collision_count += usize::from(hit);
    }
    fn volume(&self, height: impl Fn(usize, f32) -> f32) -> f32 {
        self.stock_z
            .iter()
            .enumerate()
            .map(|(k, &z)| {
                let [x, y, u, v] = self.cell_bounds(k);
                f64::from(height(k, z) * (u - x) * (v - y))
            })
            .sum::<f64>() as f32
            / 1000.
    }
    pub fn removed_volume_cm3(&self) -> f32 {
        self.volume(|_, z| self.initial_z_top - z)
    }
    pub fn rest_material_volume_cm3(&self) -> f32 {
        self.volume(|k, z| (z - self.target_z[k]).max(0.))
    }
    pub fn max_gouge_mm(&self) -> f32 {
        self.stock_z
            .iter()
            .zip(&self.target_z)
            .map(|(z, t)| t - z)
            .fold(0., f32::max)
    }
    pub fn verify(&self) -> CamVerification {
        let mut v = CamVerification::default();
        v.include(self);
        v
    }
    /// Top, bottom and exposed risers, with outward winding. The fraction is
    /// relative to the moves already applied to this grid.
    pub fn to_mesh_preview(&self, step_fraction: f32) -> Preview {
        let n = (step_fraction.clamp(0., 1.) * self.steps as f32).round() as usize;
        let mut heights = vec![self.initial_z_top; self.stock_z.len()];
        for &(step, k, z) in &self.changes {
            if step > n {
                break;
            }
            heights[k] = z;
        }
        let (mut pos, mut rgb, mut idx) = (Vec::new(), Vec::new(), Vec::new());
        let mut quad = |p: [Point; 4], color: Point| {
            let i = pos.len() as u32;
            pos.extend(p);
            rgb.extend([color; 4]);
            idx.extend([i, i + 1, i + 2, i, i + 2, i + 3]);
        };
        let bottom = self.z_bottom;
        for (k, &z) in heights.iter().enumerate() {
            if z <= bottom {
                continue;
            }
            let [x, y, u, v] = self.cell_bounds(k);
            let q = [[x, y], [u, y], [u, v], [x, v]];
            let color = if z < self.target_z[k] - TOL {
                [0.94, 0.12, 0.08]
            } else if z == self.initial_z_top {
                [0.47, 0.52, 0.57]
            } else if z > self.target_z[k] + TOL {
                [0.96, 0.61, 0.17]
            } else {
                [0.75, 0.83, 0.87]
            };
            quad(q.map(|p| xyz(p, z)), color);
            quad(
                [q[3], q[2], q[1], q[0]].map(|p| xyz(p, bottom)),
                [0.4, 0.43, 0.46],
            );
            let i = k % self.nx;
            let neighbors = [
                k.checked_sub(self.nx),
                (i + 1 < self.nx).then_some(k + 1),
                Some(k + self.nx),
                (i > 0).then(|| k - 1),
            ];
            for (j, nb) in neighbors.into_iter().enumerate() {
                let lower = nb.and_then(|m| heights.get(m)).copied().unwrap_or(bottom);
                if lower < z {
                    let (a, b) = (q[j], q[(j + 1) % 4]);
                    quad([xyz(a, lower), xyz(b, lower), xyz(b, z), xyz(a, z)], color);
                }
            }
        }
        (pos, rgb, idx)
    }
}
impl CamVerification {
    fn include(&mut self, grid: &DexelGrid) {
        let depth = grid.max_gouge_mm();
        if depth > TOL {
            self.diagnostics.push(format!(
                "#GOUGE! {:.3} mm below target at {} samples",
                depth,
                grid.gouge_points.len()
            ));
        }
        if grid.clamp_collision_count > 0 {
            self.diagnostics.push(format!(
                "#CLAMP! {} moves intersect the vise",
                grid.clamp_collision_count
            ));
        }
        self.max_gouge_mm = self.max_gouge_mm.max(depth);
        self.clamp_collisions += grid.clamp_collision_count;
        self.gouge_free = self.max_gouge_mm <= TOL;
        self.clamp_clear = self.clamp_collisions == 0;
    }
}

fn selected_mesh(mesh: &SceneMesh) -> SceneMesh {
    let mut m = mesh.clone();
    m.parts
        .retain(|p| matches!(p.kind, PartKind::Printed) && p.bounds.is_valid());
    let rank = |p: &parts_geom::PartInstance| {
        let name = format!("{} {}", p.name, p.label).to_ascii_lowercase();
        let mat = p.material.to_ascii_lowercase();
        if name.contains("cnc") || name.contains("machined") {
            2
        } else if !mat.contains("sheet")
            && [
                "alumin", "alumini", "steel", "brass", "titanium", "6061", "7075",
            ]
            .iter()
            .any(|s| mat.contains(s))
        {
            1
        } else {
            0
        }
    };
    let best = m.parts.iter().map(rank).max().unwrap_or(0);
    m.parts.retain(|p| rank(p) == best);
    let include = |id| m.parts.iter().any(|p| p.part_id == id);
    m.faces.retain(|f| include(f.part_id));
    m.indices = mesh
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .filter(|t| include(mesh.vertices[t[0] as usize].part_id))
        .flatten()
        .copied()
        .collect();
    m.bounds = Aabb::EMPTY;
    for p in &m.parts {
        m.bounds.include_aabb(p.bounds);
    }
    m
}

fn rotate(p: Vec3, [a, b]: Xy) -> Vec3 {
    // Keep exact quadrant rotations exact (ceil otherwise grows the stock).
    let trig = |angle: f32| match angle.rem_euclid(360.) {
        0. => (0., 1.),
        90. => (1., 0.),
        180. => (0., -1.),
        270. => (-1., 0.),
        _ => angle.to_radians().sin_cos(),
    };
    let (sa, ca) = trig(a);
    let (sb, cb) = trig(b);
    let z = sa * p.y + ca * p.z;
    Vec3::new(cb * p.x + sb * z, ca * p.y - sa * p.z, cb * z - sb * p.x)
}

fn orient(mesh: &SceneMesh, angles: Xy) -> SceneMesh {
    let mut m = mesh.clone();
    if angles == [0., 0.] {
        return m;
    }
    for v in &mut m.vertices {
        v.pos = rotate(Vec3::from_array(v.pos), angles).to_array();
        v.normal = rotate(Vec3::from_array(v.normal), angles).to_array();
    }
    for f in &mut m.faces {
        f.centroid = rotate(f.centroid, angles);
        f.normal = rotate(f.normal, angles);
        if let SurfaceKind::Cylinder { axis, .. } = &mut f.kind {
            *axis = rotate(*axis, angles);
        }
    }
    m.bounds = Aabb::EMPTY;
    for p in &mut m.parts {
        p.bounds = Aabb::EMPTY;
        for v in m.vertices.iter().filter(|v| v.part_id == p.part_id) {
            p.bounds.include_point(Vec3::from_array(v.pos));
        }
        m.bounds.include_aabb(p.bounds);
    }
    m
}

struct Bore {
    center: Xy,
    radius: f32,
    top: f32,
    bottom: f32,
    path: String,
    fit: Option<&'static str>,
}

fn bores(doc: &PartDoc, mesh: &SceneMesh, bvh: &MeshBvh) -> Vec<Bore> {
    let mut result = Vec::new();
    for f in &mesh.faces {
        let SurfaceKind::Cylinder { radius, axis } = f.kind else {
            continue;
        };
        if axis.z.abs() < 0.99999 || radius <= 0. {
            continue;
        }
        let mut bounds = Aabb::EMPTY;
        let mut inward = 0.;
        let c = xy(f.centroid.to_array());
        for v in mesh.vertices.iter().filter(|v| v.face_id == f.face_id) {
            bounds.include_point(Vec3::from_array(v.pos));
            inward += (c[0] - v.pos[0]) * v.normal[0] + (c[1] - v.pos[1]) * v.normal[1];
        }
        // Exclude partial cylinders (pocket corner fillets) and external bosses.
        if inward <= 0. || bounds.size().x.min(bounds.size().y) < 1.9 * radius {
            continue;
        }
        // An odd tessellation need not have opposing extreme vertices.
        // On the inward wall the axis is one radius along the normal.
        let Some(v) = mesh.vertices.iter().find(|v| v.face_id == f.face_id) else {
            continue;
        };
        let center = [
            v.pos[0] + radius * v.normal[0],
            v.pos[1] + radius * v.normal[1],
        ];
        let top = bounds.max.z;
        let bottom = bounds.min.z;
        let eye = Vec3::new(center[0], center[1], mesh.bounds.max.z + 1.);
        if bvh
            .ray_cast(eye, Vec3::new(0., 0., -1.), 0., eye.z - bottom - 0.001)
            .is_some()
        {
            continue;
        }
        let fit = ["H6", "H7"].into_iter().find(|code| {
            doc.source.lines().any(|l| {
                let line = l.split('#').next().unwrap_or("");
                (line.contains(&f.path) || (line.contains("bore_d ") && f.path.contains("bore")))
                    && line
                        .split(|c: char| !c.is_alphanumeric())
                        .any(|s| s == *code)
            })
        });
        result.push(Bore {
            center,
            radius,
            top,
            bottom,
            path: f.path.clone(),
            fit,
        });
    }
    result
}

fn grid_for(
    doc: &PartDoc,
    mesh: &SceneMesh,
    stock: Aabb,
    opts: &CamOptions,
    angles: Xy,
    first_op: usize,
) -> (DexelGrid, Vec<Bore>) {
    let b = mesh.bounds;
    let bvh = MeshBvh::from_scene(mesh);
    let holes = bores(doc, mesh, &bvh);
    let cell = opts.dexel_resolution_mm;
    let nx = (stock.size().x / cell).ceil() as usize;
    let ny = (stock.size().y / cell).ceil() as usize;
    let mut grid = DexelGrid {
        nx,
        ny,
        origin_xy: [stock.min.x, stock.min.y],
        extent_xy: [stock.size().x, stock.size().y],
        cell_mm: cell,
        initial_z_top: stock.max.z,
        z_bottom: stock.min.z,
        part_bounds_xy: [b.min.x, b.min.y, b.max.x, b.max.y],
        jaw_z: stock.min.z + opts.stock.vise_jaw_height_mm,
        stock_z: vec![stock.max.z; nx * ny],
        target_z: Vec::with_capacity(nx * ny),
        angles,
        first_op,
        ..Default::default()
    };
    for k in 0..nx * ny {
        let p = grid.center(k);
        let eye = Vec3::new(p[0], p[1], stock.max.z + 1.);
        let mut z = bvh
            .ray_cast(eye, Vec3::new(0., 0., -1.), 0., stock.size().z + 2.)
            .map_or(b.min.z, |h| h.point.z.max(b.min.z));
        // Recover the true circular boundary where triangle chords intrude.
        for h in &holes {
            if distance(p, h.center) <= h.radius && z <= h.top + 0.1 {
                z = h.bottom;
            }
        }
        grid.target_z.push(z);
    }
    (grid, holes)
}

impl CamOperation {
    fn new(index: usize, label: &str, kind: CamOpKind, tool: &CncTool, name: &str) -> Self {
        let rpm = tool.max_rpm;
        let feed = rpm as f32 * tool.flutes as f32 * tool.chipload_mm;
        let mut op = Self {
            index,
            name: name.into(),
            kind,
            tool: tool.clone(),
            setup_label: label.into(),
            rpm,
            feed_mm_min: feed,
            plunge_mm_min: if tool.kind == ToolKind::Drill {
                feed
            } else {
                feed * 0.25
            },
            mrr_cm3_min: 0.,
            spindle_power_kw: 0.,
            tool_deflection_um: 0.,
            est_time_sec: 0.,
            moves: Vec::new(),
        };
        op.engagement(tool.doc_mm, tool.diameter_mm * tool.woc_ratio);
        op
    }
    // Nominal steady-state cutting estimates, in mm, N and minutes. Use the
    // programmed radial pitch, not the full cutter diameter, for peripheral cuts.
    fn engagement(&mut self, ap: f32, ae: f32) {
        let t = &self.tool;
        let d = t.diameter_mm;
        let ratio = (ae / d).min(0.5);
        let sin_phi = 2. * (ratio * (1. - ratio)).sqrt();
        let boost = if self.kind == CamOpKind::AdaptivePocket {
            sin_phi.recip().min(1.6)
        } else {
            1.
        };
        self.feed_mm_min = self.rpm as f32 * t.flutes as f32 * t.chipload_mm * boost;
        self.mrr_cm3_min = if t.kind == ToolKind::Drill {
            PI * d * d / 4.
        } else {
            ap * ae
        } * self.feed_mm_min
            / 1000.;
        let chip = (t.chipload_mm * boost * sin_phi).max(0.001);
        let kc = 700. * chip.powf(-0.2);
        self.spindle_power_kw = kc * self.mrr_cm3_min / 60000.;
        let force = 1000. * self.spindle_power_kw / (PI * d * self.rpm as f32 / 60000.);
        let inertia = PI * d.min(t.shank_diameter_mm).powi(4) / 64.;
        self.tool_deflection_um =
            1000. * force * t.flute_length_mm.powi(3) / (3. * 600_000. * inertia);
    }
    fn push(&mut self, kind: CamMoveKind, to: Point, arc_ij: Option<Xy>) {
        let from = self.moves.last().map_or([0., 0., to[2]], |m| m.to);
        let feed_mm_min = match kind {
            Rapid => RAPID,
            Plunge | PeckCycle => self.plunge_mm_min,
            _ => self.feed_mm_min,
        };
        let m = CamMove {
            kind,
            from,
            to,
            arc_ij,
            feed_mm_min,
            rpm: self.rpm,
            op_index: self.index,
        };
        self.est_time_sec += 60. * m.length() / feed_mm_min;
        self.moves.push(m);
    }
    fn enter(&mut self, p: Xy, z: f32, clearance: f32) {
        self.push(Rapid, xyz(p, clearance), None);
        self.push(Plunge, xyz(p, z), None);
    }
    fn leave(&mut self, clearance: f32) {
        let p = self.moves.last().unwrap().to;
        self.push(Rapid, xyz(xy(p), clearance), None);
    }
    fn contour(&mut self, points: &[Xy], z: f32, clearance: f32) {
        self.enter(points[0], z, clearance);
        for &p in points[1..].iter().chain(&points[..1]) {
            self.push(CutLinear, xyz(p, z), None);
        }
        self.leave(clearance);
    }
}

fn facing(op: &mut CamOperation, stock: Aabb, top: f32, clear: f32) {
    let d = op.tool.diameter_mm;
    let rows = (stock.size().y / (d * op.tool.woc_ratio)).ceil().max(1.);
    let pitch = stock.size().y / rows;
    let n = ((stock.max.z - top) / op.tool.doc_mm).ceil().max(1.);
    let ap = (stock.max.z - top) / n;
    op.engagement(ap, pitch);
    if ap <= 0. {
        return;
    }
    let mut ends = [stock.min.x - d * 0.5, stock.max.x + d * 0.5];
    for pass in 1..=n as usize {
        let z = stock.max.z - pass as f32 * ap;
        for row in 0..rows as usize {
            let y = stock.min.y + (row as f32 + 0.5) * pitch;
            if row == 0 {
                op.enter([ends[0], y], z, clear);
            } else {
                op.push(CutLinear, [ends[0], y, z], None);
            }
            op.push(CutLinear, [ends[1], y, z], None);
            ends.swap(0, 1);
        }
        op.leave(clear);
    }
}

// Mid-wall cross sections come from the same analytic-aware slicer as the FDM
// planner. Horizontal plateaux break the stepdown sequence at actual floor Zs.
fn sections(mesh: &SceneMesh, doc: f32) -> Vec<(f32, Vec<SlicedLoop>)> {
    let parts = slicer::extract_part_triangles(mesh);
    let faces = FaceLookup::from_mesh(mesh);
    let mut floors = vec![mesh.bounds.min.z];
    for t in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos[2]);
        if (a - b).abs() < 0.0001 && (a - c).abs() < 0.0001 {
            floors.push(a);
        }
    }
    floors.sort_by(|a, b| b.total_cmp(a));
    floors.dedup_by(|a, b| (*a - *b).abs() < 0.001);
    let mut levels = Vec::new();
    let mut z = mesh.bounds.max.z;
    for floor in floors {
        while z > floor + 0.0001 {
            z = (z - doc).max(floor);
            let mut loops = Vec::new();
            for p in &mesh.parts {
                let pt = &parts[&p.part_id];
                if z < pt.z_min || z >= pt.z_max {
                    continue;
                }
                let pl = PlatePlacement {
                    part_id: p.part_id,
                    part_name: p.name.clone(),
                    plate_index: 0,
                    offset_xy: [0.; 2],
                    bounds_xy: [0.; 4],
                };
                loops.extend(
                    slicer::slice_placed_part_at_z(pt, &faces, &pl, 0, z - pt.z_min + 0.01).loops,
                );
            }
            levels.push((z, loops));
        }
    }
    levels
}

fn allowed(grid: &DexelGrid, path: &[Xy], r: f32, z: f32) -> bool {
    path.iter()
        .zip(path.iter().cycle().skip(1))
        .all(|(&a, &b)| {
            let [x0, y0, x1, y1] = grid.window(a, b, r);
            (y0..y1).all(|y| {
                (x0..x1).all(|x| {
                    let k = y * grid.nx + x;
                    grid.target_z[k] <= z + 0.001
                        || slicer::point_to_segment_dist_sq(grid.center(k), a, b) > r * r
                })
            })
        })
}

fn offset(wall: &SlicedLoop, r: f32) -> Option<Vec<Xy>> {
    // Cutter centre is on the void side (right), so invert the slicer's
    // material-side offset and its growth/shrinkage checks.
    slicer::offset_loop_into_solid(&wall.points, &wall.face_paths, -r, !wall.is_hole).map(|p| p.0)
}

fn clear_lane(op: &mut CamOperation, ends: [f32; 2], y: f32, z: f32, clear: f32, loop_r: f32) {
    let [start, end] = ends;
    if (end - start).abs() < 0.01 {
        return;
    }
    op.enter([start, y], z, clear);
    if loop_r > 0. {
        let step = 2. * loop_r * (end - start).signum();
        let count = ((end - start) / step).floor() as usize;
        for k in 0..count {
            let x = start + k as f32 * step;
            // Advancing circular sweeps with a tangent linear link.
            if k > 0 {
                op.push(CutLinear, [x, y, z], None);
            }
            op.push(CutArcCcw, [x, y, z], Some([0., loop_r]));
        }
    }
    op.push(CutLinear, [end, y, z], None);
    op.leave(clear);
}

// Project the dilated obstacles onto each scanline, union intervals, and mill
// the complement. Reserve the entire loop envelope for trochoidal entries.
fn rough_level(
    op: &mut CamOperation,
    grid: &DexelGrid,
    holes: &[Bore],
    z: f32,
    clear: f32,
    loops: bool,
) {
    let r = op.tool.diameter_mm / 2.;
    let [width, height] = grid.extent_xy;
    let rows = (height / (op.tool.diameter_mm * op.tool.woc_ratio)).ceil() as usize;
    let pitch = height / rows as f32;
    op.engagement(op.tool.doc_mm, pitch);
    let loop_r = if loops { pitch * 0.5 } else { 0. };
    let radius = r + ALLOWANCE + grid.cell_mm * 0.71 + loop_r;
    let xmin = grid.origin_xy[0];
    let xmax = xmin + width;
    let mut blocked = Vec::new();
    for row in 0..rows {
        let cy = grid.origin_xy[1] + (row as f32 + 0.5) * pitch;
        blocked.clear();
        let mut exclude = |p: Xy, rad: f32| {
            let dx2 = rad * rad - (p[1] - cy).powi(2);
            if dx2 >= 0. {
                let dx = dx2.sqrt();
                blocked.push((p[0] - dx, p[0] + dx));
            }
        };
        let [_, y0, _, y1] = grid.window([xmin, cy], [xmax, cy], radius);
        for k in y0 * grid.nx..y1 * grid.nx {
            if grid.target_z[k] > z + 0.001 {
                exclude(grid.center(k), radius);
            }
        }
        for h in holes {
            if h.top > z + 0.001 && h.radius <= 3.25 {
                exclude(h.center, h.radius + radius);
            }
        }
        blocked.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut x = xmin;
        for &(start, end) in blocked.iter().chain(&[(xmax, xmax)]) {
            if start > x {
                let mut lane = [x, start.min(xmax)];
                if row % 2 == 1 {
                    lane.reverse();
                }
                clear_lane(op, lane, cy - loop_r, z, clear, loop_r);
            }
            x = x.max(end);
            if x >= xmax {
                break;
            }
        }
    }
}

fn mill_walls(
    op: &mut CamOperation,
    grid: &DexelGrid,
    walls: &[SlicedLoop],
    z: f32,
    clear: f32,
    rough: bool,
) {
    let r = op.tool.diameter_mm * 0.5;
    for wall in walls {
        if wall.is_hole && wall.analytic_circle.is_some() {
            continue;
        }
        let extra = if rough { ALLOWANCE } else { 0. };
        if let Some(path) = offset(wall, r + extra)
            && allowed(grid, &path, r, z)
        {
            op.contour(&path, z, clear);
        }
    }
}

fn bore_path(op: &mut CamOperation, h: &Bore, clear: f32, spring: bool) {
    let r = h.radius - op.tool.diameter_mm * 0.5;
    let [x, y] = h.center;
    let start = h.top + 0.6;
    // Descend on concentric helices. Each successive track cuts at most
    // one radial stepover, and the final one runs at the actual bore radius.
    let mut rad = r.min(op.tool.diameter_mm * 0.4);
    let step = op.tool.diameter_mm * op.tool.woc_ratio;
    loop {
        let pitch = op.tool.doc_mm.min(0.1 * TAU * rad);
        let turns = ((start - h.bottom) / pitch).ceil() as usize;
        op.enter([x + rad, y], start, clear);
        for k in 1..=turns {
            let z = if k == turns {
                h.bottom
            } else {
                start - (start - h.bottom) * k as f32 / turns as f32
            };
            op.push(HelixCcw, [x + rad, y, z], Some([-rad, 0.]));
        }
        op.push(CutArcCcw, [x + rad, y, h.bottom], Some([-rad, 0.]));
        if rad >= r {
            break;
        }
        op.leave(clear);
        rad = (rad + step).min(r);
    }
    if spring {
        op.push(CutArcCcw, [x + r, y, h.bottom], Some([-r, 0.]));
    }
    op.leave(clear);
}

fn drill_path(op: &mut CamOperation, h: &Bore, clear: f32) {
    op.push(Rapid, xyz(h.center, clear), None);
    let retract = (h.top + 1.).min(clear);
    op.push(Rapid, xyz(h.center, retract), None);
    op.push(PeckCycle, xyz(h.center, h.bottom), None);
    // G83 returns to the initial R plane. Account for the rapid re-entries.
    let depth = retract - h.bottom;
    let n = (depth / op.tool.doc_mm).ceil();
    op.est_time_sec += 60. * (op.tool.doc_mm * n * (n - 1.)) / RAPID;
    op.leave(clear);
}

fn chamfer(op: &mut CamOperation, grid: &mut DexelGrid, wall: &SlicedLoop, z: f32, clear: f32) {
    let setout = 1.;
    let width = 0.5;
    let Some(path) = offset(wall, setout) else {
        return;
    };
    if !allowed(grid, &path, op.tool.diameter_mm / 2., z) {
        return;
    }
    // The requested 45-degree edge break is a design change to the sharp
    // silhouette. Derive its target directly from the original part boundary.
    for k in 0..grid.target_z.len() {
        if (grid.target_z[k] - z).abs() > 0.001 {
            continue;
        }
        let p = grid.center(k);
        let d = slicer::min_dist_to_loops(p, std::slice::from_ref(wall));
        if d < width {
            grid.target_z[k] = z - width + d;
        }
    }
    op.contour(&path, z - setout - width, clear);
}

fn plan_setup(
    doc: &PartDoc,
    mesh: &SceneMesh,
    stock: Aabb,
    opts: &CamOptions,
    angles: Xy,
    ops: &mut Vec<CamOperation>,
    v: &mut CamVerification,
) -> DexelGrid {
    use CamOpKind::*;
    let (mut grid, holes) = grid_for(doc, mesh, stock, opts, angles, ops.len());
    let label = format!("A{:.3} B{:.3}", angles[0], angles[1]);
    let [face, rough, finish, drill, edge] = aluminum_6061_tools();
    let clear = stock.max.z + opts.retract_z_mm;
    let top = mesh.bounds.max.z;
    if mesh.bounds.size().z > rough.flute_length_mm {
        v.diagnostics.push(format!(
            "#APPROX! {label} exceeds the T{} flute length. Check reach and holder clearance.",
            rough.number
        ));
    }
    let mut facing_op = CamOperation::new(ops.len(), &label, Facing, &face, "Face billet");
    facing(&mut facing_op, stock, top, clear);
    if !facing_op.moves.is_empty() {
        ops.push(facing_op);
    }
    let levels = sections(mesh, rough.doc_mm);
    let mut pocket = CamOperation::new(
        ops.len(),
        &label,
        AdaptivePocket,
        &rough,
        "Adaptive clearing",
    );
    for (z, walls) in &levels {
        rough_level(
            &mut pocket,
            &grid,
            &holes,
            *z,
            clear,
            opts.enable_trochoidal,
        );
        mill_walls(&mut pocket, &grid, walls, *z, clear, true);
    }
    if !pocket.moves.is_empty() {
        ops.push(pocket);
    }
    let mut contour = CamOperation::new(
        ops.len(),
        &label,
        ContourFinish,
        &finish,
        "Finish silhouette and pockets",
    );
    let mut deck = None;
    let mut upper = top;
    for (z, walls) in &levels {
        mill_walls(&mut contour, &grid, walls, *z, clear, false);
        for wall in walls.iter().filter(|l| !l.is_hole) {
            let area = slicer::signed_area_2d(&wall.points).abs();
            if deck.is_none_or(|(best, _, _)| area > best + 0.01) {
                deck = Some((area, wall, upper));
            }
        }
        upper = *z;
    }
    if !contour.moves.is_empty() {
        ops.push(contour);
    }
    for h in &holes {
        let diameter = 2. * h.radius;
        if diameter <= 6.5 && h.fit.is_none() {
            continue;
        }
        if opts.enable_helical_bores && diameter >= finish.diameter_mm + 0.8 {
            if h.top - h.bottom > finish.flute_length_mm {
                v.diagnostics.push(format!(
                    "#FIT! {} exceeds T{} flute length",
                    h.path, finish.number
                ));
            }
            let spring = opts.enable_spring_pass && h.fit.is_some();
            let name = format!(
                "Helical bore {} {}{}",
                h.path,
                h.fit.unwrap_or(""),
                if spring { " spring pass" } else { "" }
            );
            let mut bore = CamOperation::new(ops.len(), &label, HelicalBore, &finish, &name);
            bore_path(&mut bore, h, clear, spring);
            ops.push(bore);
        } else {
            v.diagnostics.push(format!(
                "#FIT! {} requires a separate boring operation",
                h.path
            ));
        }
    }
    // T4 is always the library drill. Other diameters need a distinct
    // station so one program can carry mixed mounting-hole sizes.
    let mut drills = vec![drill];
    for h in &holes {
        let d = 2. * h.radius;
        if d > 6.5 || h.fit.is_some() || drills.iter().any(|t| (t.diameter_mm - d).abs() < 0.001) {
            continue;
        }
        let existing = ops
            .iter()
            .find(|op| op.kind == PeckDrill && (op.tool.diameter_mm - d).abs() < 0.001);
        let mut t = drills[0].clone();
        t.number = if let Some(prev) = existing {
            prev.tool.number
        } else {
            let last = ops
                .iter()
                .map(|op| op.tool.number)
                .chain(drills.iter().map(|t| t.number))
                .max()
                .unwrap()
                .max(5);
            let Some(number) = last.checked_add(1) else {
                v.diagnostics
                    .push(format!("#FIT! No drill station for {}", h.path));
                continue;
            };
            number
        };
        t.name = format!("{d:.3} mm twist drill");
        t.diameter_mm = d;
        t.shank_diameter_mm = d;
        t.doc_mm = t.doc_mm.min(d);
        t.chipload_mm *= (d / 4.5).min(1.);
        drills.push(t);
    }
    for t in drills {
        let mut peck = CamOperation::new(ops.len(), &label, PeckDrill, &t, "Peck mounting holes");
        for h in &holes {
            if h.fit.is_none() && (2. * h.radius - t.diameter_mm).abs() < 0.001 {
                if h.top - h.bottom > t.flute_length_mm {
                    v.diagnostics.push(format!(
                        "#FIT! {} exceeds T{} flute length",
                        h.path, t.number
                    ));
                }
                drill_path(&mut peck, h, clear);
            }
        }
        if !peck.moves.is_empty() {
            ops.push(peck);
        }
    }
    if let Some((_, wall, z)) = deck {
        let mut deburr =
            CamOperation::new(ops.len(), &label, EdgeChamfer, &edge, "0.5 mm edge chamfer");
        chamfer(&mut deburr, &mut grid, wall, z, clear);
        if !deburr.moves.is_empty() {
            ops.push(deburr);
        }
    }
    for op in &ops[grid.first_op..] {
        grid.apply_moves(&op.tool, &op.moves);
        v.max_deflection_um = v.max_deflection_um.max(op.tool_deflection_um);
        v.peak_spindle_kw = v.peak_spindle_kw.max(op.spindle_power_kw);
    }
    v.include(&grid);
    grid
}

fn post_move(out: &mut String, m: &CamMove, op: &CamOperation, grbl: bool) {
    let [x, y, z] = m.to;
    let f = m.feed_mm_min;
    match m.kind {
        Rapid => {
            writeln!(out, "G0 X{x:.4} Y{y:.4} Z{z:.4}").unwrap();
        }
        CutLinear | Plunge => {
            writeln!(out, "G1 X{x:.4} Y{y:.4} Z{z:.4} F{f:.2}").unwrap();
        }
        CutArcCcw | CutArcCw | HelixCcw => {
            let [i, j] = m.arc_ij.unwrap();
            let g = if m.kind == CutArcCw { 2 } else { 3 };
            write!(out, "G{g}").unwrap();
            if grbl || xy(m.from) != xy(m.to) {
                write!(out, " X{x:.4} Y{y:.4}").unwrap();
            }
            if z != m.from[2] {
                write!(out, " Z{z:.4}").unwrap();
            }
            writeln!(out, " I{i:.4} J{j:.4} F{f:.2}").unwrap();
        }
        PeckCycle => {
            let r = m.from[2];
            let q = op.tool.doc_mm;
            if grbl {
                let mut last = r;
                while last > z {
                    if last < r {
                        writeln!(out, "G0 Z{:.4}", last + 0.3).unwrap();
                    }
                    last = (last - q).max(z);
                    writeln!(out, "G1 Z{last:.4} F{f:.2}\nG0 Z{r:.4}").unwrap();
                }
            } else {
                writeln!(
                    out,
                    "G83 X{x:.4} Y{y:.4} Z{z:.4} R{r:.4} Q{q:.4} F{f:.2}\nG80"
                )
                .unwrap();
            }
        }
    }
}

fn postprocess(p: &CamProgram, opts: &CamOptions) -> String {
    use CncPostProcessor::*;
    let grbl = p.post == Grbl;
    let mut out = String::new();
    if !grbl {
        out.push_str("%\n");
    }
    if matches!(p.post, HaasNgc | Fanuc) {
        out.push_str("O1001\n");
    }
    writeln!(out, "(PARTS {:?} MILL)\nG90 G94 G17 G21\nG54", p.post).unwrap();
    if !p.verification.gouge_free || !p.verification.clamp_clear {
        out.push_str("(WARNING - FAILED STOCK OR VISE CHECK - DO NOT RUN)\n");
    }
    if !grbl {
        out.push_str("G40 G49 G80\n");
    }
    if p.post == LinuxCnc {
        out.push_str("G91.1\n");
    }
    let mut safe = std::iter::once(&p.dexel)
        .chain(&p.indexed)
        .map(|g| g.initial_z_top)
        .fold(f32::NEG_INFINITY, f32::max)
        + opts.safe_z_mm;
    if !p.indexed.is_empty() || p.dexel.angles != [0., 0.] {
        // Clear the entire rotary envelope about G54, including intermediate angles.
        let reach = Vec3::from_array(std::array::from_fn(|i| {
            p.stock_bounds_min[i].abs().max(p.stock_bounds_max[i].abs())
        }))
        .len();
        safe = safe.max(reach + opts.safe_z_mm);
    }
    let mut tool = None;
    for op in &p.operations {
        if let Some(grid) = std::iter::once(&p.dexel)
            .chain(&p.indexed)
            .find(|g| g.first_op == op.index)
        {
            writeln!(out, "(SETUP {})\nG0 Z{safe:.4}", op.setup_label).unwrap();
            if !p.indexed.is_empty() || grid.angles != [0., 0.] {
                if grbl {
                    out.push_str("M0 (MANUALLY INDEX AND SET WORK ORIGIN)\n");
                } else {
                    writeln!(out, "G0 {}", op.setup_label).unwrap();
                }
            }
        }
        let name: String = op
            .name
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || " ._-".contains(*c))
            .collect();
        writeln!(out, "(OP {} {})", op.index + 1, name).unwrap();
        let t = op.tool.number;
        if tool != Some(t) {
            if grbl {
                writeln!(out, "M0 (LOAD T{t} AND SET Z)").unwrap();
            } else {
                writeln!(out, "T{t} M06\nG0 G43 H{t} Z{safe:.4}").unwrap();
            }
            tool = Some(t);
        }
        writeln!(out, "S{} M03\nM08", op.rpm).unwrap();
        // A Z-only approach prevents diagonal moves to the first XY point.
        let [x, y, _] = op.moves[0].to;
        writeln!(out, "G0 X{x:.4} Y{y:.4}").unwrap();
        for m in &op.moves {
            post_move(&mut out, m, op, grbl);
        }
        writeln!(out, "G0 Z{safe:.4}\nM09\nM05").unwrap();
    }
    out.push_str("M30\n");
    if !grbl {
        out.push_str("%\n");
    }
    out
}

fn stock_projection(b: Aabb, angles: Xy) -> Aabb {
    let mut bounds = Aabb::EMPTY;
    for x in [b.min.x, b.max.x] {
        for y in [b.min.y, b.max.y] {
            for z in [b.min.z, b.max.z] {
                bounds.include_point(rotate(Vec3::new(x, y, z), angles));
            }
        }
    }
    bounds
}

// Integrate the union of removed regions in original billet coordinates.
// A column removed from two different directions counts only once.
fn indexed_volume(p: &CamProgram, b: Aabb) -> f32 {
    let cell = p.dexel.cell_mm;
    let dims = b.size().to_array().map(|d| (d / cell).ceil() as usize);
    let [nx, ny, nz] = dims;
    let mut removed = 0_u64;
    let [dx, dy, dz] = b.size().to_array();
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                let v = b.min.add(Vec3::new(
                    (x as f32 + 0.5) * dx / nx as f32,
                    (y as f32 + 0.5) * dy / ny as f32,
                    (z as f32 + 0.5) * dz / nz as f32,
                ));
                if std::iter::once(&p.dexel).chain(&p.indexed).any(|g| {
                    let q = rotate(v, g.angles);
                    let i = ((q.x - g.origin_xy[0]) / cell) as usize;
                    let j = ((q.y - g.origin_xy[1]) / cell) as usize;
                    i < g.nx && j < g.ny && q.z > g.stock_z[j * g.nx + i]
                }) {
                    removed += 1;
                }
            }
        }
    }
    removed as f32 * dx * dy * dz / (nx * ny * nz) as f32 / 1000.
}

fn setup_sheet(p: &CamProgram, opts: &CamOptions) -> String {
    let mut s = format!(
        "# CNC setup — {}\n\n{:?} · {} · G54 at model origin · mm\n\nBillet {:?} to {:?}. Index about X then Y at G54. Confirm workholding, offsets, tool reach and rotary clearance before cutting.\n\n",
        p.part_title, p.post, opts.stock.material, p.stock_bounds_min, p.stock_bounds_max
    );
    s.push_str("| Setup | Operation | Tool | RPM | Feed mm/min | MRR cm³/min | kW | Deflection µm | Time s |\n|---|---|---|---:|---:|---:|---:|---:|---:|\n");
    for o in &p.operations {
        writeln!(
            s,
            "| {} | {} | T{} {} | {} | {:.0} | {:.2} | {:.3} | {:.2} | {:.1} |",
            o.setup_label,
            o.name,
            o.tool.number,
            o.tool.name,
            o.rpm,
            o.feed_mm_min,
            o.mrr_cm3_min,
            o.spindle_power_kw,
            o.tool_deflection_um,
            o.est_time_sec
        )
        .unwrap();
    }
    writeln!(s,
        "\nEstimated {:.2} min, {:.3} cm³ removed. Sample spacing {:.3} mm. Vise jaws {:.2} mm above the billet bottom.",
        p.total_time_min,p.total_removed_cm3,p.dexel.cell_mm,opts.stock.vise_jaw_height_mm
    ).unwrap();
    writeln!(s,
        "\nMaximum sampled gouge {:.3} mm. Vise collisions {}. Check residual stock and measure precision fits independently.",
        p.verification.max_gouge_mm,p.verification.clamp_collisions
    ).unwrap();
    if p.indexed.is_empty() {
        writeln!(
            s,
            "\nEstimated residual material {:.3} cm³.",
            p.dexel.rest_material_volume_cm3()
        )
        .unwrap();
    } else {
        s.push_str("\nEach setup previews a separate vertical stock projection. Total removal combines the cuts in billet coordinates.\n");
    }
    for d in &p.verification.diagnostics {
        writeln!(s, "\n- {d}").unwrap();
    }
    s
}

/// Plan vertical machining at each requested index. An invalid input returns
/// diagnostics and no NC output. Verification is against sampled work, not a
/// certificate of machine travel, fixture geometry or ISO dimensional fit.
pub fn plan_cnc_cam(doc: &PartDoc, mesh: &SceneMesh, opts: &CamOptions) -> CamProgram {
    let mut p = CamProgram {
        part_title: doc.title.clone(),
        post: opts.post,
        stock_bounds_min: [0.; 3],
        stock_bounds_max: [0.; 3],
        operations: vec![],
        total_time_min: 0.,
        total_removed_cm3: 0.,
        dexel: DexelGrid::default(),
        verification: CamVerification::default(),
        gcode: String::new(),
        setup_sheet_md: String::new(),
        indexed: vec![],
    };
    let m = selected_mesh(mesh);
    let s = &opts.stock;
    let cell = opts.dexel_resolution_mm;
    let mut angles = opts.setup_angles_deg.clone();
    if angles.is_empty() {
        angles.push([0., 0.]);
    }
    if m.indices.is_empty() || !m.bounds.is_valid() {
        p.verification
            .diagnostics
            .push("#SOLID! No machinable mesh".into());
        return p;
    }
    if ![
        s.margin_xy_mm,
        s.margin_top_mm,
        s.margin_bottom_mm,
        s.vise_jaw_height_mm,
        opts.safe_z_mm,
        opts.retract_z_mm,
        cell,
    ]
    .iter()
    .all(|n| n.is_finite() && *n >= 0.)
        || cell <= 0.
        || opts.retract_z_mm <= 0.
        || opts.safe_z_mm < opts.retract_z_mm
        || !angles.iter().flatten().all(|n| n.is_finite())
    {
        p.verification
            .diagnostics
            .push("#UNIT! Invalid stock, clearance, setup angle or resolution".into());
        return p;
    }
    if !s.material.contains("6061") {
        p.verification.diagnostics.push("#APPROX! Speeds and cutting loads assume 6061-T6 aluminum. Recalculate for the selected stock.".into());
    }
    let stock = Aabb {
        min: m.bounds.min.sub(Vec3::new(
            s.margin_xy_mm,
            s.margin_xy_mm,
            s.margin_bottom_mm,
        )),
        max: m
            .bounds
            .max
            .add(Vec3::new(s.margin_xy_mm, s.margin_xy_mm, s.margin_top_mm)),
    };
    p.stock_bounds_min = stock.min.to_array();
    p.stock_bounds_max = stock.max.to_array();
    for (i, &ab) in angles.iter().enumerate() {
        let projected = stock_projection(stock, ab);
        let size = projected.size();
        if !((size.x / cell).ceil() * (size.y / cell).ceil() <= 4_000_000.
            && size.z > 0.
            && size.z <= 10000.)
        {
            p.verification
                .diagnostics
                .push("#APPROX! Invalid or oversized stock projection".into());
            return p;
        }
        let setup = orient(&m, ab);
        let grid = plan_setup(
            doc,
            &setup,
            projected,
            opts,
            ab,
            &mut p.operations,
            &mut p.verification,
        );
        if i == 0 {
            p.dexel = grid;
        } else {
            p.indexed.push(grid);
        }
    }
    p.total_time_min = p.operations.iter().map(|op| op.est_time_sec).sum::<f32>() / 60.;
    p.total_removed_cm3 = if angles == [[0., 0.]] {
        p.dexel.removed_volume_cm3()
    } else {
        indexed_volume(&p, stock)
    };
    p.gcode = postprocess(&p, opts);
    p.setup_sheet_md = setup_sheet(&p, opts);
    p
}

/// Replay a prefix of the actual operations, including caller edits. For indexed
/// work the returned field is in the active setup's local projection.
pub fn simulate_dexel_stock(program: &CamProgram, progress_0_to_1: f32) -> DexelGrid {
    let total: usize = program.operations.iter().map(|op| op.moves.len()).sum();
    let mut remaining = (progress_0_to_1.clamp(0., 1.) * total as f32).round() as usize;
    // Resolve the active setup before replaying. Earlier projections need
    // neither cloning nor re-cutting during timeline scrubbing.
    let mut active = &program.dexel;
    let mut consumed = 0;
    for next in &program.indexed {
        consumed += program.operations[active.first_op..next.first_op]
            .iter()
            .map(|op| op.moves.len())
            .sum::<usize>();
        if remaining <= consumed {
            break;
        }
        active = next;
    }
    let start = active.first_op;
    remaining -= program.operations[..start]
        .iter()
        .map(|op| op.moves.len())
        .sum::<usize>();
    let mut grid = DexelGrid {
        nx: active.nx,
        ny: active.ny,
        origin_xy: active.origin_xy,
        extent_xy: active.extent_xy,
        cell_mm: active.cell_mm,
        initial_z_top: active.initial_z_top,
        z_bottom: active.z_bottom,
        stock_z: vec![active.initial_z_top; active.stock_z.len()],
        target_z: active.target_z.clone(),
        jaw_z: active.jaw_z,
        part_bounds_xy: active.part_bounds_xy,
        first_op: start,
        angles: active.angles,
        ..Default::default()
    };
    for op in &program.operations[start..] {
        let n = remaining.min(op.moves.len());
        grid.apply_moves(&op.tool, &op.moves[..n]);
        remaining -= n;
        if remaining == 0 {
            break;
        }
    }
    grid
}

pub fn write_cnc_gcode(path: &Path, program: &CamProgram) -> Result<(), String> {
    if program.gcode.is_empty() {
        return Err("No CNC program to write".into());
    }
    std::fs::write(path, &program.gcode).map_err(|e| format!("{}: {e}", path.display()))
}
